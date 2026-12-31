#!/usr/bin/env python3
"""Deterministic Mock VLA Action-Chunk HTTP Server for Actua Phase 2 (M2).

Aligned with PRD Section 1.3 (Phase 2 Gate #1) and Section 4.1–4.3 (Policy Bridge /
VLA HTTP Adapter / Action Chunking / Human Takeover `reset_action_chunk=true`).

Zero external dependencies (Python 3 stdlib only):
  - Runs on `http.server.ThreadingHTTPServer` (supports `--port 0` ephemeral port).
  - Endpoints:
      * `GET  /health`           — server liveness, protocol version, and config metadata.
      * `POST /act`              — primary VLA action-chunk endpoint (PRD Section 4.1).
      * `POST /predict`          — alias for `/act`.
      * `POST /v1/action-chunk`  — versioned alias for `/act`.
      * `POST /reset`            — acknowledge explicit episode / chunk reset.
  - Accepts RGB/Depth/proprioception observations (inline base64 or metadata digest,
    `qpos`, `qvel`, `ee_pose`, `gripper`, `target_pos`, `place_pos`, `step`,
    `reset_action_chunk`, `control_state`, `instruction`).
  - Produces a deterministic scripted grasping Action Chunk (`reach -> pre_grasp ->
    descend -> close_gripper -> lift -> transport`) with reproducible `chunk_id`,
    per-step joint targets, EE pose targets, gripper commands, and optional seeded
    inference latency simulation (`--latency-ms`, `--jitter-ms`, `--seed`).
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import math
import random
import sys
import threading
import time
import urllib.error
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

PROTOCOL_VERSION = 1
DEFAULT_CHUNK_SIZE = 16
DEFAULT_DOF = 7
DEFAULT_INSTRUCTION = "pick up the ceramic mug and place it in the target zone"

# Scenario C tabletop grasping reference waypoints (meters, world frame)
DEFAULT_HOME_QPOS = [0.0, -0.45, 0.0, -1.85, 0.0, 1.40, 0.0]
DEFAULT_MUG_POS = [0.12, -0.06, 0.805]
DEFAULT_PLACE_POS = [0.12, 0.18, 0.805]
DEFAULT_EE_QUAT_WXYZ = [0.0, 1.0, 0.0, 0.0]  # downward-pointing gripper


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def smoothstep(t: float) -> float:
    u = clamp(t, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def lerp(a: float, b: float, alpha: float) -> float:
    return a + (b - a) * alpha


def lerp_vec(a: list[float], b: list[float], alpha: float) -> list[float]:
    return [lerp(x, y, alpha) for x, y in zip(a, b)]


def canonical_json_bytes(obj: Any) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def normalize_qpos(raw: Any, dof: int) -> list[float]:
    if isinstance(raw, list) and raw and all(isinstance(v, (int, float)) for v in raw):
        vals = [float(v) for v in raw]
        if len(vals) >= dof:
            return vals[:dof]
        pad = DEFAULT_HOME_QPOS[len(vals) : dof] if dof <= len(DEFAULT_HOME_QPOS) else [0.0] * (dof - len(vals))
        return vals + pad
    if dof <= len(DEFAULT_HOME_QPOS):
        return list(DEFAULT_HOME_QPOS[:dof])
    return list(DEFAULT_HOME_QPOS) + [0.0] * (dof - len(DEFAULT_HOME_QPOS))


def normalize_vec3(raw: Any, default: list[float]) -> list[float]:
    if isinstance(raw, list) and len(raw) >= 3 and all(isinstance(v, (int, float)) for v in raw[:3]):
        return [float(raw[0]), float(raw[1]), float(raw[2])]
    return list(default)


def compute_observation_digest(payload: dict[str, Any]) -> tuple[str, dict[str, Any]]:
    """Compute a deterministic digest of camera/observation fields without heavy image libs."""
    cameras = payload.get("cameras")
    camera_summary: dict[str, Any] = {}
    if isinstance(cameras, dict):
        for cam_name in sorted(cameras.keys()):
            cam = cameras[cam_name]
            if not isinstance(cam, dict):
                camera_summary[cam_name] = {"raw_sha256": sha256_hex(canonical_json_bytes(cam))[:16]}
                continue
            entry: dict[str, Any] = {}
            for dim_key in ("width", "height", "encoding", "depth_format", "depth_scale_m"):
                if dim_key in cam:
                    entry[dim_key] = cam[dim_key]
            for blob_key, digest_key in (
                ("rgb_b64", "rgb_sha256"),
                ("depth_b64", "depth_sha256"),
                ("rgb_sha256", "rgb_sha256"),
                ("depth_sha256", "depth_sha256"),
                ("sha256", "sha256"),
            ):
                val = cam.get(blob_key)
                if isinstance(val, str):
                    if blob_key.endswith("_b64"):
                        try:
                            raw_bytes = base64.b64decode(val.encode("ascii"), validate=True)
                        except Exception:
                            raw_bytes = val.encode("utf-8")
                        entry[digest_key] = sha256_hex(raw_bytes)[:16]
                        entry[f"{blob_key[:-4]}_bytes"] = len(raw_bytes)
                    else:
                        entry[digest_key] = val[:16]
            camera_summary[cam_name] = entry

    obs_envelope = {
        "cameras": camera_summary,
        "instruction": str(payload.get("instruction", DEFAULT_INSTRUCTION)),
        "control_state": str(payload.get("control_state", "POLICY_AUTONOMOUS")),
    }
    return sha256_hex(canonical_json_bytes(obs_envelope))[:24], camera_summary


def ee_to_scripted_qpos(ee_pos: list[float], dof: int) -> list[float]:
    """Deterministic closed-form surrogate IK mapping tabletop EE target -> joint targets."""
    x, y, z = ee_pos
    dx = x - (-0.30)  # relative to arm mount at (-0.30, 0.0, 0.75) per PRD Scenario C
    dy = y
    dz = z - 0.75
    base_yaw = math.atan2(dy, max(0.05, dx))
    planar_r = math.hypot(dx, dy)
    shoulder_lift = clamp(-0.55 + (planar_r - 0.35) * 1.15 - dz * 1.10, -1.60, 1.20)
    elbow_flex = clamp(-1.75 - (planar_r - 0.35) * 0.90 + dz * 1.35, -2.50, -0.35)
    wrist_pitch = clamp(-(shoulder_lift + elbow_flex) - 0.95, -1.80, 1.80)
    wrist_roll = clamp(-base_yaw * 0.5, -1.50, 1.50)

    template = [
        round(base_yaw, 6),
        round(shoulder_lift, 6),
        0.0,
        round(elbow_flex, 6),
        0.0,
        round(wrist_pitch, 6),
        round(wrist_roll, 6),
    ]
    if dof <= len(template):
        return template[:dof]
    return template + [0.0] * (dof - len(template))


def scripted_phase_target(
    sim_step: int,
    mug_pos: list[float],
    place_pos: list[float],
    home_ee: list[float],
) -> tuple[str, list[float], float]:
    """Return (phase_name, ee_pos_xyz, gripper_open_0_to_1) for a Scenario C step."""
    pre_grasp = [mug_pos[0], mug_pos[1], mug_pos[2] + 0.14]
    grasp = [mug_pos[0], mug_pos[1], mug_pos[2] + 0.015]
    lifted = [mug_pos[0], mug_pos[1], mug_pos[2] + 0.175]
    above_place = [place_pos[0], place_pos[1], place_pos[2] + 0.175]
    place_down = [place_pos[0], place_pos[1], place_pos[2] + 0.02]

    if sim_step < 50:
        alpha = smoothstep(sim_step / 50.0)
        return "reach", lerp_vec(home_ee, pre_grasp, alpha), 1.0
    if sim_step < 80:
        alpha = smoothstep((sim_step - 50) / 30.0)
        return "pre_grasp", lerp_vec(pre_grasp, [mug_pos[0], mug_pos[1], mug_pos[2] + 0.11], alpha), 1.0
    if sim_step < 110:
        alpha = smoothstep((sim_step - 80) / 30.0)
        return "descend", lerp_vec([mug_pos[0], mug_pos[1], mug_pos[2] + 0.11], grasp, alpha), 1.0
    if sim_step < 135:
        alpha = smoothstep((sim_step - 110) / 25.0)
        return "close_gripper", list(grasp), round(1.0 - alpha, 6)
    if sim_step < 180:
        alpha = smoothstep((sim_step - 135) / 45.0)
        return "lift", lerp_vec(grasp, lifted, alpha), 0.0
    if sim_step < 230:
        alpha = smoothstep((sim_step - 180) / 50.0)
        return "transport", lerp_vec(lifted, above_place, alpha), 0.0
    if sim_step < 260:
        alpha = smoothstep((sim_step - 230) / 30.0)
        return "place_descend", lerp_vec(above_place, place_down, alpha), 0.0
    alpha = smoothstep((sim_step - 260) / 20.0)
    return "release", list(place_down), round(alpha, 6)


def generate_deterministic_action_chunk(
    payload: dict[str, Any],
    default_chunk_size: int = DEFAULT_CHUNK_SIZE,
    default_dof: int = DEFAULT_DOF,
) -> dict[str, Any]:
    """Generate a deterministic Scenario C grasping Action Chunk from an observation payload."""
    proprio = payload.get("proprio") if isinstance(payload.get("proprio"), dict) else {}

    step_raw = payload.get("step", payload.get("sim_step", 0))
    step = int(step_raw) if isinstance(step_raw, (int, float)) else 0
    if step < 0:
        step = 0

    chunk_raw = payload.get("chunk_size", payload.get("horizon", default_chunk_size))
    chunk_size = int(chunk_raw) if isinstance(chunk_raw, (int, float)) else default_chunk_size
    chunk_size = int(clamp(chunk_size, 1, 128))

    raw_qpos = proprio.get("qpos", payload.get("qpos"))
    dof = len(raw_qpos) if isinstance(raw_qpos, list) and len(raw_qpos) > 0 else default_dof
    qpos = normalize_qpos(raw_qpos, dof)

    control_mode = str(payload.get("control_mode", "joint_pos"))
    control_state = str(payload.get("control_state", "POLICY_AUTONOMOUS"))
    reset_requested = bool(payload.get("reset_action_chunk", False))
    instruction = str(payload.get("instruction", DEFAULT_INSTRUCTION))

    mug_pos = normalize_vec3(
        proprio.get("target_pos", payload.get("target_pos")),
        DEFAULT_MUG_POS,
    )
    place_pos = normalize_vec3(
        proprio.get("place_pos", payload.get("place_pos")),
        DEFAULT_PLACE_POS,
    )
    ee_pose_raw = proprio.get("ee_pose", payload.get("ee_pose"))
    home_ee = normalize_vec3(ee_pose_raw, [-0.05, 0.0, 1.02])

    obs_digest, camera_summary = compute_observation_digest(payload)

    actions: list[list[float]] = []
    ee_targets: list[list[float]] = []
    grippers: list[float] = []
    phases: list[str] = []

    prev_ee = list(home_ee)
    blend_steps = 4 if reset_requested else 0

    for h in range(chunk_size):
        target_step = step + h
        phase, ee_xyz, grip = scripted_phase_target(target_step, mug_pos, place_pos, home_ee)
        q_target = ee_to_scripted_qpos(ee_xyz, dof)

        # When reset_action_chunk=True (e.g. exiting HUMAN_TAKEOVER / HANDOFF_BLENDING),
        # smoothly anchor the start of the fresh chunk to current qpos so there is zero jump.
        if blend_steps > 0 and h < blend_steps:
            blend_alpha = smoothstep((h + 1) / float(blend_steps))
            q_target = [round(lerp(qc, qt, blend_alpha), 6) for qc, qt in zip(qpos, q_target)]
            ee_xyz = [round(lerp(ec, et, blend_alpha), 6) for ec, et in zip(home_ee, ee_xyz)]
        else:
            ee_xyz = [round(v, 6) for v in ee_xyz]

        if control_mode == "ee_delta":
            delta = [round(ee_xyz[i] - prev_ee[i], 6) for i in range(3)] + [0.0, 0.0, 0.0]
            actions.append(delta)
        else:
            actions.append(q_target)

        ee_targets.append(ee_xyz + list(DEFAULT_EE_QUAT_WXYZ))
        grippers.append(round(grip, 6))
        phases.append(phase)
        prev_ee = ee_xyz

    deterministic_core = {
        "protocol_version": PROTOCOL_VERSION,
        "step": step,
        "control_mode": control_mode,
        "control_state": control_state,
        "chunk_size": chunk_size,
        "dof": len(actions[0]) if actions else dof,
        "instruction": instruction,
        "obs_digest": obs_digest,
        "reset_acknowledged": reset_requested,
        "phase": phases[0],
        "phases": phases,
        "actions": actions,
        "ee_targets": ee_targets,
        "gripper": grippers,
    }
    chunk_id = f"chk_{sha256_hex(canonical_json_bytes(deterministic_core))[:16]}"
    return {
        "chunk_id": chunk_id,
        **deterministic_core,
        "cameras_seen": sorted(camera_summary.keys()),
    }


class MockVLAServer(ThreadingHTTPServer):
    """ThreadingHTTPServer holding deterministic Mock VLA configuration."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        *,
        chunk_size: int = DEFAULT_CHUNK_SIZE,
        dof: int = DEFAULT_DOF,
        latency_ms: float = 0.0,
        jitter_ms: float = 0.0,
        seed: int = 2026,
    ) -> None:
        self.chunk_size = chunk_size
        self.dof = dof
        self.latency_ms = max(0.0, float(latency_ms))
        self.jitter_ms = max(0.0, float(jitter_ms))
        self.seed = int(seed)
        self.requests_served = 0
        self.reset_count = 0
        self._lock = threading.Lock()
        super().__init__(server_address, MockVLARequestHandler)

    @property
    def bound_url(self) -> str:
        host, port = self.server_address[:2]
        return f"http://{host}:{port}"

    def compute_simulated_latency_ms(self, step: int, chunk_id: str) -> float:
        if self.latency_ms <= 0.0 and self.jitter_ms <= 0.0:
            return 0.0
        seed_material = f"{self.seed}:{step}:{chunk_id}".encode("utf-8")
        derived_seed = int.from_bytes(hashlib.sha256(seed_material).digest()[:8], "little")
        rng = random.Random(derived_seed)
        delta = rng.uniform(-self.jitter_ms, self.jitter_ms) if self.jitter_ms > 0.0 else 0.0
        return round(max(0.0, self.latency_ms + delta), 4)


class MockVLARequestHandler(BaseHTTPRequestHandler):
    server: MockVLAServer  # type: ignore[assignment]

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        # Suppress noisy per-request stderr logs during benchmarks and self-tests.
        return

    def _send_json(self, status: int, body: dict[str, Any]) -> None:
        raw = json.dumps(body, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:  # noqa: N802
        route = self.path.split("?", 1)[0]
        if route == "/health":
            with self.server._lock:
                served = self.server.requests_served
                resets = self.server.reset_count
            self._send_json(
                HTTPStatus.OK,
                {
                    "status": "ok",
                    "service": "actua-mock-vla",
                    "protocol_version": PROTOCOL_VERSION,
                    "endpoints": ["/health", "/act", "/predict", "/v1/action-chunk", "/reset"],
                    "chunk_size": self.server.chunk_size,
                    "dof": self.server.dof,
                    "latency_ms": self.server.latency_ms,
                    "jitter_ms": self.server.jitter_ms,
                    "seed": self.server.seed,
                    "requests_served": served,
                    "reset_count": resets,
                },
            )
            return
        self._send_json(
            HTTPStatus.NOT_FOUND,
            {"error": "not_found", "path": route, "supported_get": ["/health"]},
        )

    def do_POST(self) -> None:  # noqa: N802
        route = self.path.split("?", 1)[0]
        if route == "/reset":
            with self.server._lock:
                self.server.reset_count += 1
                resets = self.server.reset_count
            self._send_json(
                HTTPStatus.OK,
                {"status": "reset", "reset_acknowledged": True, "reset_count": resets},
            )
            return

        if route not in ("/act", "/predict", "/v1/action-chunk"):
            self._send_json(
                HTTPStatus.NOT_FOUND,
                {
                    "error": "not_found",
                    "path": route,
                    "supported_post": ["/act", "/predict", "/v1/action-chunk", "/reset"],
                },
            )
            return

        t0 = time.perf_counter()
        content_len_raw = self.headers.get("Content-Length", "0")
        try:
            content_len = int(content_len_raw)
            if content_len < 0 or content_len > 16 * 1024 * 1024:
                raise ValueError("content length out of bounds")
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid_content_length", "detail": str(exc)})
            return

        raw_body = self.rfile.read(content_len) if content_len > 0 else b""
        if not raw_body:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "empty_body", "detail": "Expected JSON object"})
            return

        try:
            payload = json.loads(raw_body.decode("utf-8"))
        except Exception as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid_json", "detail": str(exc)})
            return

        if not isinstance(payload, dict):
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {"error": "invalid_payload_type", "detail": "Top-level JSON body must be an object"},
            )
            return

        chunk = generate_deterministic_action_chunk(
            payload,
            default_chunk_size=self.server.chunk_size,
            default_dof=self.server.dof,
        )
        sim_latency_ms = self.server.compute_simulated_latency_ms(chunk["step"], chunk["chunk_id"])
        if sim_latency_ms > 0.0:
            time.sleep(sim_latency_ms / 1000.0)

        inference_ms = round((time.perf_counter() - t0) * 1000.0, 4)
        with self.server._lock:
            self.server.requests_served += 1
            if chunk["reset_acknowledged"]:
                self.server.reset_count += 1

        response = {
            **chunk,
            "simulated_latency_ms": sim_latency_ms,
            "inference_ms": inference_ms,
        }
        self._send_json(HTTPStatus.OK, response)


def http_json_request(
    url: str,
    *,
    method: str = "GET",
    body_bytes: bytes | None = None,
    timeout_s: float = 5.0,
) -> tuple[int, dict[str, Any]]:
    headers = {"Accept": "application/json"}
    if body_bytes is not None:
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=body_bytes, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        raw = err.read().decode("utf-8", errors="replace")
        try:
            parsed = json.loads(raw)
        except Exception:
            parsed = {"raw": raw}
        return err.code, parsed


def start_background_server(
    *,
    host: str = "127.0.0.1",
    port: int = 0,
    chunk_size: int = DEFAULT_CHUNK_SIZE,
    dof: int = DEFAULT_DOF,
    latency_ms: float = 0.0,
    jitter_ms: float = 0.0,
    seed: int = 2026,
) -> tuple[MockVLAServer, threading.Thread]:
    srv = MockVLAServer(
        (host, port),
        chunk_size=chunk_size,
        dof=dof,
        latency_ms=latency_ms,
        jitter_ms=jitter_ms,
        seed=seed,
    )
    thread = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
    thread.start()
    return srv, thread


def stop_background_server(srv: MockVLAServer, thread: threading.Thread) -> None:
    srv.shutdown()
    srv.server_close()
    thread.join(timeout=3.0)


def strip_timing_fields(resp: dict[str, Any]) -> dict[str, Any]:
    return {k: v for k, v in resp.items() if k != "inference_ms"}


def run_self_test() -> tuple[dict[str, Any], int]:
    checks: list[dict[str, Any]] = []
    srv, thread = start_background_server(host="127.0.0.1", port=0, chunk_size=16, dof=7, latency_ms=0.0)
    try:
        base_url = srv.bound_url

        # 1. Health endpoint
        status, health = http_json_request(f"{base_url}/health")
        health_ok = status == 200 and health.get("status") == "ok" and health.get("chunk_size") == 16
        checks.append({"name": "health_endpoint", "passed": health_ok, "status": status})

        # 2. Deterministic action chunk equality across repeated calls and route aliases
        obs_payload = {
            "step": 20,
            "instruction": DEFAULT_INSTRUCTION,
            "control_state": "POLICY_AUTONOMOUS",
            "proprio": {
                "qpos": list(DEFAULT_HOME_QPOS),
                "qvel": [0.0] * 7,
                "ee_pose": [-0.05, 0.0, 1.02, 0.0, 1.0, 0.0, 0.0],
                "gripper": 1.0,
                "target_pos": list(DEFAULT_MUG_POS),
                "place_pos": list(DEFAULT_PLACE_POS),
            },
            "cameras": {
                "cam_wrist": {
                    "width": 224,
                    "height": 224,
                    "rgb_b64": base64.b64encode(b"\x10\x20\x30" * 64).decode("ascii"),
                    "depth_format": "Depth16",
                    "depth_scale_m": 0.001,
                    "depth_sha256": sha256_hex(b"wrist-depth-frame-20"),
                },
                "cam_front": {
                    "width": 224,
                    "height": 224,
                    "rgb_sha256": sha256_hex(b"front-rgb-frame-20"),
                    "depth_sha256": sha256_hex(b"front-depth-frame-20"),
                },
            },
        }
        obs_bytes = canonical_json_bytes(obs_payload)
        st1, r1 = http_json_request(f"{base_url}/act", method="POST", body_bytes=obs_bytes)
        st2, r2 = http_json_request(f"{base_url}/act", method="POST", body_bytes=obs_bytes)
        st3, r3 = http_json_request(f"{base_url}/predict", method="POST", body_bytes=obs_bytes)
        st4, r4 = http_json_request(f"{base_url}/v1/action-chunk", method="POST", body_bytes=obs_bytes)

        det_ok = (
            st1 == st2 == st3 == st4 == 200
            and strip_timing_fields(r1) == strip_timing_fields(r2)
            and strip_timing_fields(r1) == strip_timing_fields(r3)
            and strip_timing_fields(r1) == strip_timing_fields(r4)
            and len(r1.get("actions", [])) == 16
            and len(r1["actions"][0]) == 7
        )
        checks.append(
            {
                "name": "deterministic_action_chunk_and_aliases",
                "passed": det_ok,
                "chunk_id": r1.get("chunk_id"),
                "chunk_size": len(r1.get("actions", [])),
                "dof": len(r1["actions"][0]) if r1.get("actions") else 0,
            }
        )

        # 3. Full pick-and-place phase progression
        phase_steps = [0, 60, 95, 125, 155, 200, 245, 280]
        seen_phases: list[str] = []
        seen_grippers: list[float] = []
        for s in phase_steps:
            p = dict(obs_payload, step=s)
            st, r = http_json_request(f"{base_url}/act", method="POST", body_bytes=canonical_json_bytes(p))
            if st == 200:
                seen_phases.append(r["phase"])
                seen_grippers.append(r["gripper"][0])
        phases_ok = (
            seen_phases == ["reach", "pre_grasp", "descend", "close_gripper", "lift", "transport", "place_descend", "release"]
            and seen_grippers[0] == 1.0
            and seen_grippers[4] == 0.0
            and seen_grippers[-1] == 1.0
        )
        checks.append(
            {
                "name": "grasp_phase_progression",
                "passed": phases_ok,
                "phases": seen_phases,
            }
        )

        # 4. reset_action_chunk=true acknowledgement and smooth re-anchoring
        reset_payload = dict(obs_payload, step=120, reset_action_chunk=True, control_state="HANDOFF_BLENDING")
        st_rst, r_rst = http_json_request(
            f"{base_url}/act", method="POST", body_bytes=canonical_json_bytes(reset_payload)
        )
        normal_120_payload = dict(obs_payload, step=120, reset_action_chunk=False)
        _, r_norm = http_json_request(
            f"{base_url}/act", method="POST", body_bytes=canonical_json_bytes(normal_120_payload)
        )
        dist_reset = max(abs(a - b) for a, b in zip(r_rst["actions"][0], DEFAULT_HOME_QPOS))
        dist_norm = max(abs(a - b) for a, b in zip(r_norm["actions"][0], DEFAULT_HOME_QPOS))
        reset_ok = (
            st_rst == 200
            and r_rst.get("reset_acknowledged") is True
            and r_norm.get("reset_acknowledged") is False
            and dist_reset < dist_norm
        )
        checks.append(
            {
                "name": "reset_action_chunk_handoff",
                "passed": reset_ok,
                "reset_step0_max_delta_rad": round(dist_reset, 6),
                "unblended_step0_max_delta_rad": round(dist_norm, 6),
            }
        )

        # 5. Malformed JSON & wrong type negative tests -> HTTP 400
        st_bad_json, _ = http_json_request(f"{base_url}/act", method="POST", body_bytes=b"{malformed json")
        st_bad_type, _ = http_json_request(f"{base_url}/act", method="POST", body_bytes=b"[1, 2, 3]")
        st_404, _ = http_json_request(f"{base_url}/nonexistent", method="POST", body_bytes=b"{}")
        bad_ok = st_bad_json == 400 and st_bad_type == 400 and st_404 == 404
        checks.append(
            {
                "name": "malformed_json_returns_400",
                "passed": bad_ok,
                "bad_json_status": st_bad_json,
                "bad_type_status": st_bad_type,
                "unknown_route_status": st_404,
            }
        )
    finally:
        stop_background_server(srv, thread)

    # 6. Seeded inference latency simulation test on second ephemeral server
    srv_lat, thread_lat = start_background_server(
        host="127.0.0.1", port=0, chunk_size=8, dof=7, latency_ms=6.0, jitter_ms=1.0, seed=2026
    )
    try:
        lat_url = srv_lat.bound_url
        lat_req = canonical_json_bytes({"step": 10, "proprio": {"qpos": list(DEFAULT_HOME_QPOS)}})
        t0 = time.perf_counter()
        st_l1, r_l1 = http_json_request(f"{lat_url}/act", method="POST", body_bytes=lat_req)
        elapsed_l1_ms = (time.perf_counter() - t0) * 1000.0
        st_l2, r_l2 = http_json_request(f"{lat_url}/act", method="POST", body_bytes=lat_req)
        lat_ok = (
            st_l1 == 200
            and st_l2 == 200
            and r_l1["simulated_latency_ms"] == r_l2["simulated_latency_ms"]
            and 5.0 <= r_l1["simulated_latency_ms"] <= 7.0
            and elapsed_l1_ms >= 4.0
        )
        checks.append(
            {
                "name": "seeded_latency_simulation",
                "passed": lat_ok,
                "simulated_latency_ms": r_l1.get("simulated_latency_ms"),
                "measured_wall_ms": round(elapsed_l1_ms, 3),
            }
        )
    finally:
        stop_background_server(srv_lat, thread_lat)

    all_passed = all(c["passed"] for c in checks)
    report = {
        "tool": "mock_vla_server",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "passed": all_passed,
        "checks_passed": sum(1 for c in checks if c["passed"]),
        "checks_total": len(checks),
        "checks": checks,
    }
    for c in checks:
        tag = "PASS" if c["passed"] else "FAIL"
        print(f"  [{tag}] {c['name']}")
    print(f"{'PASS' if all_passed else 'FAIL'}: Mock VLA server self-test ({report['checks_passed']}/{report['checks_total']} checks passed).")
    return report, (0 if all_passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [
        f"### Mock VLA Server Self-Test — **{verdict}**",
        "",
        f"- **Checks**: `{report['checks_passed']}/{report['checks_total']}` passed",
        f"- **Timestamp (UTC)**: `{report['timestamp_utc']}`",
        "",
        "| Check | Status | Details |",
        "| :--- | :---: | :--- |",
    ]
    for c in report["checks"]:
        details = ", ".join(f"{k}={v}" for k, v in c.items() if k not in ("name", "passed"))
        lines.append(f"| `{c['name']}` | `{'PASS' if c['passed'] else 'FAIL'}` | {details} |")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Deterministic Mock VLA Action-Chunk HTTP server for Actua M2."
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1).")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000; 0 for ephemeral).")
    parser.add_argument("--chunk-size", type=int, default=DEFAULT_CHUNK_SIZE, help="Action chunk horizon H (default: 16).")
    parser.add_argument("--dof", type=int, default=DEFAULT_DOF, help="Default robot DOF (default: 7).")
    parser.add_argument("--latency-ms", type=float, default=0.0, help="Simulated inference latency in ms (default: 0).")
    parser.add_argument("--jitter-ms", type=float, default=0.0, help="Simulated seeded jitter +/- ms (default: 0).")
    parser.add_argument("--seed", type=int, default=2026, help="Deterministic PRNG seed (default: 2026).")
    parser.add_argument("--self-test", action="store_true", help="Run built-in ephemeral HTTP self-tests and exit.")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON self-test report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown self-test report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test()
        if args.json_out:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if args.markdown_out:
            args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
            args.markdown_out.write_text(render_markdown(report), encoding="utf-8")
        return rc

    srv = MockVLAServer(
        (args.host, args.port),
        chunk_size=args.chunk_size,
        dof=args.dof,
        latency_ms=args.latency_ms,
        jitter_ms=args.jitter_ms,
        seed=args.seed,
    )
    print(
        f"Actua Mock VLA server listening on {srv.bound_url} "
        f"(chunk_size={srv.chunk_size}, dof={srv.dof}, latency_ms={srv.latency_ms}, jitter_ms={srv.jitter_ms})",
        flush=True,
    )
    try:
        srv.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
