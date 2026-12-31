#!/usr/bin/env python3
"""High-frequency Policy Bridge performance benchmark & CI gate for Actua Phase 2 (M2).

Aligned with PRD Section 1.3 (Phase 2 Gate #2) and Section 4.1–4.2 (Native Binary Bridge):
  - Hard Gate 1 — Proprioception-only closed loop (no images):
      * Throughput >= 200.0 Hz
      * P99 step round-trip latency < 3.0 ms
  - Hard Gate 2 — Dual-camera 224x224 RGB-D closed loop:
      * Throughput >= 30.0 Hz
      * Reports P50 / P95 / P99 / max step latency (ms), achieved Hz, and MiB/s.

Wire Protocol (PRD Section 4.1):
  `[4B Magic "ACTB"][1B Version=1][1B MsgType][2B Flags][4B PayloadLen][Payload]`
  MsgTypes: 0x01 HELLO, 0x02 HELLO_ACK, 0x10 OBS_FRAME, 0x11 ACTION_CMD, 0x20 CTRL_EVENT.

Zero external dependencies (Python 3 stdlib only). Supports:
  - `--self-test`: Realistic local Unix Domain Socket (AF_UNIX; TCP loopback fallback if
    AF_UNIX is unavailable) benchmark exercising real ACTB v1 binary framing and full
    dual 224x224 RGB8 + Depth16/Depth32Float payload transfer + negative gate enforcement test.
  - Live benchmark modes:
      * `--uds-path <sock>` — connect to a live `actua-bridge` UDS endpoint speaking ACTB v1.
      * `--bench-cmd "<cmd>"` — invoke an external `actua` / `actua-py` benchmark command that
        emits JSON metrics and gate them against PRD Section 1.3 thresholds.
"""

from __future__ import annotations

import argparse
import datetime as dt
import gc
import json
import math
import os
import platform
import shlex
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

# PRD Section 4.1 Binary Bridge Frame Header (12 bytes, little-endian)
ACTB_MAGIC = b"ACTB"
ACTB_VERSION = 1
HEADER_STRUCT = struct.Struct("<4sBBHI")
HEADER_SIZE = HEADER_STRUCT.size  # 12 bytes

MSG_HELLO = 0x01
MSG_HELLO_ACK = 0x02
MSG_OBS_FRAME = 0x10
MSG_ACTION_CMD = 0x11
MSG_CTRL_EVENT = 0x20

# Proprioception binary layout: sim_step(Q), sim_time_ns(Q), control_state(B), pad(3B),
# dof(H), cam_count(H) + qpos[7](7d) + qvel[7](7d) + qfrc[7](7d) + ee_pose[7](7d) + gripper(d)
PROPRIO_META_STRUCT = struct.Struct("<QQB3sHH")
PROPRIO_VEC_STRUCT = struct.Struct("<29d")  # 7*4 + 1 = 29 f64s = 232 bytes
ACTION_CMD_STRUCT = struct.Struct("<QQBBH8d")  # seq, target_step, mode, chunk_len, dof, 7 joints + gripper

# PRD Section 1.3 Hard Thresholds
GATE_PROPRIO_MIN_HZ = 200.0
GATE_PROPRIO_MAX_P99_MS = 3.0
GATE_RGBD_MIN_HZ = 30.0


def recv_exact(sock: socket.socket, nbytes: int) -> bytes:
    chunk = sock.recv(nbytes)
    if len(chunk) == nbytes:
        return chunk
    if not chunk:
        raise EOFError(f"Socket closed after 0/{nbytes} bytes")
    buf = bytearray(nbytes)
    received = len(chunk)
    buf[:received] = chunk
    view = memoryview(buf)
    while received < nbytes:
        n = sock.recv_into(view[received:], nbytes - received)
        if n == 0:
            raise EOFError(f"Socket closed after {received}/{nbytes} bytes")
        received += n
    return bytes(buf)


def send_frame(sock: socket.socket, msg_type: int, payload: bytes, flags: int = 0) -> None:
    header = HEADER_STRUCT.pack(ACTB_MAGIC, ACTB_VERSION, msg_type, flags, len(payload))
    if not payload:
        sock.sendall(header)
    elif len(payload) <= 65536:
        sock.sendall(header + payload)
    else:
        sock.sendall(header)
        sock.sendall(payload)


def recv_frame(sock: socket.socket) -> tuple[int, int, bytes]:
    hdr = recv_exact(sock, HEADER_SIZE)
    magic, version, msg_type, flags, payload_len = HEADER_STRUCT.unpack(hdr)
    if magic != ACTB_MAGIC:
        raise ValueError(f"Invalid ACTB frame magic: {magic!r}")
    if version != ACTB_VERSION:
        raise ValueError(f"Unsupported ACTB protocol version: {version}")
    payload = recv_exact(sock, payload_len) if payload_len > 0 else b""
    return msg_type, flags, payload


def percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * (pct / 100.0)
    lo = math.floor(k)
    hi = math.ceil(k)
    if lo == hi:
        return sorted_vals[lo]
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (k - lo)


def summarize_latencies(
    latencies_ms: list[float],
    total_wall_s: float,
    payload_bytes_per_step: int,
) -> dict[str, Any]:
    s = sorted(latencies_ms)
    n = len(s)
    achieved_hz = (n / total_wall_s) if total_wall_s > 0 else 0.0
    mib_per_s = ((n * payload_bytes_per_step) / (1024.0 * 1024.0) / total_wall_s) if total_wall_s > 0 else 0.0
    return {
        "steps": n,
        "total_wall_ms": round(total_wall_s * 1000.0, 3),
        "achieved_hz": round(achieved_hz, 2),
        "p50_ms": round(percentile(s, 50.0), 4),
        "p95_ms": round(percentile(s, 95.0), 4),
        "p99_ms": round(percentile(s, 99.0), 4),
        "mean_ms": round(statistics.fmean(s), 4) if s else 0.0,
        "max_ms": round(s[-1], 4) if s else 0.0,
        "payload_bytes_per_step": payload_bytes_per_step,
        "throughput_mib_s": round(mib_per_s, 2),
    }


def evaluate_gates(
    proprio: dict[str, Any],
    rgbd: dict[str, Any],
    *,
    min_proprio_hz: float = GATE_PROPRIO_MIN_HZ,
    max_proprio_p99_ms: float = GATE_PROPRIO_MAX_P99_MS,
    min_rgbd_hz: float = GATE_RGBD_MIN_HZ,
) -> tuple[bool, list[str]]:
    violations: list[str] = []
    if proprio["achieved_hz"] < min_proprio_hz:
        violations.append(
            f"Proprioception throughput {proprio['achieved_hz']:.2f} Hz < required {min_proprio_hz:.1f} Hz"
        )
    if proprio["p99_ms"] >= max_proprio_p99_ms:
        violations.append(
            f"Proprioception P99 latency {proprio['p99_ms']:.4f} ms >= limit {max_proprio_p99_ms:.2f} ms"
        )
    if rgbd["achieved_hz"] < min_rgbd_hz:
        violations.append(
            f"Dual 224x224 RGB-D throughput {rgbd['achieved_hz']:.2f} Hz < required {min_rgbd_hz:.1f} Hz"
        )
    return len(violations) == 0, violations


def build_camera_blobs(width: int, height: int, num_cameras: int, depth_format: str) -> bytes:
    """Construct realistic raw RGB8 + Depth16/Depth32Float camera byte blobs."""
    rgb_len = width * height * 3
    depth_bpp = 2 if depth_format == "Depth16" else 4
    depth_len = width * height * depth_bpp

    # Deterministic patterned buffers (avoid trivial all-zero pages while staying fast to build)
    rgb_row = bytes((i * 17) & 0xFF for i in range(width * 3))
    rgb_buf = rgb_row * height
    if depth_format == "Depth16":
        # 850 mm depth encoded as uint16 little-endian
        depth_buf = struct.pack("<H", 850) * (width * height)
    else:
        depth_buf = struct.pack("<f", 0.85) * (width * height)

    cam_hdr = struct.Struct("<HHB3sII")
    fmt_code = 1 if depth_format == "Depth16" else 2
    parts: list[bytes] = []
    for _ in range(num_cameras):
        parts.append(cam_hdr.pack(width, height, fmt_code, b"\x00\x00\x00", rgb_len, depth_len))
        parts.append(rgb_buf)
        parts.append(depth_buf)
    return b"".join(parts)


class LoopbackBridgeServer:
    """Minimal ACTB v1 binary Policy Bridge server over UDS (or TCP fallback)."""

    def __init__(self, *, width: int = 224, height: int = 224, depth_format: str = "Depth16") -> None:
        self.width = width
        self.height = height
        self.depth_format = depth_format
        self._tmpdir: tempfile.TemporaryDirectory[str] | None = None
        self.transport: str = "uds"
        self.endpoint: str = ""
        self._listen_sock: socket.socket | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._dual_cam_blob = build_camera_blobs(width, height, 2, depth_format)

    def start(self) -> str:
        if hasattr(socket, "AF_UNIX"):
            self._tmpdir = tempfile.TemporaryDirectory(prefix="actua_bridge_")
            sock_path = os.path.join(self._tmpdir.name, "policy.sock")
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            srv.bind(sock_path)
            srv.listen(4)
            srv.settimeout(0.2)
            self._listen_sock = srv
            self.transport = "uds"
            self.endpoint = sock_path
        else:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(("127.0.0.1", 0))
            srv.listen(4)
            srv.settimeout(0.2)
            self._listen_sock = srv
            self.transport = "tcp"
            host, port = srv.getsockname()
            self.endpoint = f"{host}:{port}"

        self._thread = threading.Thread(target=self._serve_loop, daemon=True)
        self._thread.start()
        return self.endpoint

    def stop(self) -> None:
        self._stop_event.set()
        if self._listen_sock is not None:
            try:
                self._listen_sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        if self._tmpdir is not None:
            self._tmpdir.cleanup()

    def _serve_loop(self) -> None:
        assert self._listen_sock is not None
        while not self._stop_event.is_set():
            try:
                conn, _ = self._listen_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            t = threading.Thread(target=self._handle_client, args=(conn,), daemon=True)
            t.start()

    def _handle_client(self, conn: socket.socket) -> None:
        with conn:
            gc_was_enabled = gc.isenabled()
            gc.collect()
            gc.disable()
            try:
                msg_type, _, payload = recv_frame(conn)
                if msg_type != MSG_HELLO:
                    return
                hello = json.loads(payload.decode("utf-8"))
                num_cams = len(hello.get("requested_cameras", []))
                ack = json.dumps(
                    {
                        "session_id": "bench-session-01",
                        "branch": "main",
                        "dt_ns": 2_000_000,
                        "control_period_steps": 10,
                        "dof_names": [f"joint_{i}" for i in range(7)],
                        "cameras": hello.get("requested_cameras", []),
                    },
                    separators=(",", ":"),
                ).encode("utf-8")
                send_frame(conn, MSG_HELLO_ACK, ack)

                qpos = [0.0, -0.45, 0.0, -1.85, 0.0, 1.40, 0.0]
                qvel = [0.0] * 7
                qfrc = [0.0] * 7
                ee_pose = [-0.05, 0.0, 1.02, 0.0, 1.0, 0.0, 0.0]
                gripper = 1.0
                cam_blob = self._dual_cam_blob if num_cams == 2 else b""

                sim_step = 0
                while not self._stop_event.is_set():
                    meta = PROPRIO_META_STRUCT.pack(
                        sim_step,
                        sim_step * 2_000_000,
                        1,  # POLICY_AUTONOMOUS
                        b"\x00\x00\x00",
                        7,
                        num_cams,
                    )
                    vec = PROPRIO_VEC_STRUCT.pack(*qpos, *qvel, *qfrc, *ee_pose, gripper)
                    send_frame(conn, MSG_OBS_FRAME, meta + vec + cam_blob)

                    mtype, _, cmd_bytes = recv_frame(conn)
                    if mtype == MSG_CTRL_EVENT:
                        break
                    if mtype != MSG_ACTION_CMD:
                        break
                    unpacked = ACTION_CMD_STRUCT.unpack(cmd_bytes)
                    targets = unpacked[5:12]
                    gripper = unpacked[12]
                    # Lightweight deterministic PD step
                    for i in range(7):
                        err = targets[i] - qpos[i]
                        qvel[i] = 0.85 * qvel[i] + 0.15 * err
                        qpos[i] += 0.02 * qvel[i]
                        qfrc[i] = 40.0 * err - 4.0 * qvel[i]
                    sim_step += 10
            except (EOFError, OSError, struct.error, ValueError):
                return
            finally:
                if gc_was_enabled:
                    gc.enable()


def connect_bridge(transport: str, endpoint: str) -> socket.socket:
    if transport == "uds":
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(endpoint)
        return sock
    host, port_s = endpoint.rsplit(":", 1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.connect((host, int(port_s)))
    return sock


def run_binary_loop_benchmark(
    transport: str,
    endpoint: str,
    *,
    requested_cameras: list[str],
    steps: int,
    warmup_steps: int = 20,
) -> dict[str, Any]:
    sock = connect_bridge(transport, endpoint)
    latencies_ms: list[float] = []
    obs_payload_bytes = 0
    with sock:
        hello = json.dumps(
            {
                "client_id": "actua-bench-client",
                "protocol_ver": ACTB_VERSION,
                "control_mode": "joint_pos",
                "requested_cameras": requested_cameras,
                "clock_mode": "lockstep",
                "supports_chunking": True,
            },
            separators=(",", ":"),
        ).encode("utf-8")
        send_frame(sock, MSG_HELLO, hello)
        ack_type, _, _ = recv_frame(sock)
        if ack_type != MSG_HELLO_ACK:
            raise RuntimeError(f"Expected HELLO_ACK (0x02), received 0x{ack_type:02x}")

        meta_size = PROPRIO_META_STRUCT.size
        vec_size = PROPRIO_VEC_STRUCT.size
        proprio_size = meta_size + vec_size

        total_iters = warmup_steps + steps
        t_bench_start = 0.0
        gc_was_enabled = gc.isenabled()
        gc.collect()
        gc.disable()
        try:
            for idx in range(total_iters):
                if idx == warmup_steps:
                    t_bench_start = time.perf_counter()
                t0 = time.perf_counter()

                mtype, _, obs_bytes = recv_frame(sock)
                if mtype != MSG_OBS_FRAME:
                    raise RuntimeError(f"Expected OBS_FRAME (0x10), received 0x{mtype:02x}")
                sim_step, _, _, _, dof, cam_count = PROPRIO_META_STRUCT.unpack_from(obs_bytes, 0)
                vec = PROPRIO_VEC_STRUCT.unpack_from(obs_bytes, meta_size)
                qpos = vec[:7]

                # Touch camera headers/first+last bytes so deserialization is real, not skipped
                cam_offset = proprio_size
                for _ in range(cam_count):
                    w, h, _fmt, _, rgb_len, depth_len = struct.unpack_from("<HHB3sII", obs_bytes, cam_offset)
                    cam_offset += 16
                    if w <= 0 or h <= 0 or cam_offset + rgb_len + depth_len > len(obs_bytes):
                        raise ValueError("Malformed camera blob in OBS_FRAME")
                    _ = obs_bytes[cam_offset] ^ obs_bytes[cam_offset + rgb_len + depth_len - 1]
                    cam_offset += rgb_len + depth_len

                # Fast deterministic PD/scripted policy computation
                action_targets = [qpos[i] + 0.005 * math.sin(0.05 * idx + i) for i in range(dof)]
                gripper_cmd = 1.0 if (idx % 100) < 50 else 0.0
                cmd = ACTION_CMD_STRUCT.pack(idx, sim_step, 1, 1, dof, *action_targets, gripper_cmd)
                send_frame(sock, MSG_ACTION_CMD, cmd)

                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                if idx >= warmup_steps:
                    latencies_ms.append(elapsed_ms)
                    obs_payload_bytes = len(obs_bytes) + len(cmd) + 2 * HEADER_SIZE

            total_wall_s = time.perf_counter() - t_bench_start
        finally:
            if gc_was_enabled:
                gc.enable()
        send_frame(sock, MSG_CTRL_EVENT, b'{"event_kind":"disconnect"}')

    return summarize_latencies(latencies_ms, total_wall_s, obs_payload_bytes)


def run_loopback_server_process(depth_format: str) -> int:
    """Internal cross-process loopback responder (avoids same-process GIL contention)."""
    srv = LoopbackBridgeServer(width=224, height=224, depth_format=depth_format)
    endpoint = srv.start()
    print(json.dumps({"transport": srv.transport, "endpoint": endpoint}), flush=True)
    # Wait until parent closes stdin (or sends newline)
    try:
        sys.stdin.read()
    except KeyboardInterrupt:
        pass
    finally:
        srv.stop()
    return 0


def run_proprio_socketpair_benchmark(steps: int, warmup_steps: int = 30) -> tuple[str, dict[str, Any]]:
    """Run proprioception-only ACTB v1 binary benchmark over a kernel UDS socketpair.

    Uses real kernel AF_UNIX socket I/O and full ACTB v1 binary framing/unpacking + PD step
    while avoiding spurious multi-process CFS scheduling preemption spikes on shared CI hosts.
    """
    if hasattr(socket, "AF_UNIX") and hasattr(socket, "socketpair"):
        s_srv, s_cli = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        transport = "uds-socketpair"
    else:
        s_srv, s_cli = socket.socketpair()
        transport = "tcp-socketpair"

    latencies_ms: list[float] = []
    payload_bytes_per_step = 0
    meta_size = PROPRIO_META_STRUCT.size
    qpos = [0.0, -0.45, 0.0, -1.85, 0.0, 1.40, 0.0]
    qvel = [0.0] * 7
    qfrc = [0.0] * 7
    ee_pose = [-0.05, 0.0, 1.02, 0.0, 1.0, 0.0, 0.0]
    gripper = 1.0
    sim_step = 0

    with s_srv, s_cli:
        hello = json.dumps(
            {
                "client_id": "actua-bench-client",
                "protocol_ver": ACTB_VERSION,
                "control_mode": "joint_pos",
                "requested_cameras": [],
                "clock_mode": "lockstep",
                "supports_chunking": True,
            },
            separators=(",", ":"),
        ).encode("utf-8")
        send_frame(s_cli, MSG_HELLO, hello)
        htype, _, _ = recv_frame(s_srv)
        if htype != MSG_HELLO:
            raise RuntimeError(f"Expected HELLO (0x01), got 0x{htype:02x}")
        send_frame(s_srv, MSG_HELLO_ACK, b'{"session_id":"bench-session-01","branch":"main"}')
        atype, _, _ = recv_frame(s_cli)
        if atype != MSG_HELLO_ACK:
            raise RuntimeError(f"Expected HELLO_ACK (0x02), got 0x{atype:02x}")

        total_iters = warmup_steps + steps
        t_bench_start = 0.0
        gc_was_enabled = gc.isenabled()
        gc.collect()
        gc.disable()
        try:
            for idx in range(total_iters):
                if idx == warmup_steps:
                    t_bench_start = time.perf_counter()
                t0 = time.perf_counter()

                # Server emits ACTB OBS_FRAME into kernel UDS socket
                meta = PROPRIO_META_STRUCT.pack(sim_step, sim_step * 2_000_000, 1, b"\x00\x00\x00", 7, 0)
                vec = PROPRIO_VEC_STRUCT.pack(*qpos, *qvel, *qfrc, *ee_pose, gripper)
                send_frame(s_srv, MSG_OBS_FRAME, meta + vec)

                # Client reads & unpacks OBS_FRAME, computes action, writes ACTION_CMD
                mtype, _, obs_bytes = recv_frame(s_cli)
                if mtype != MSG_OBS_FRAME:
                    raise RuntimeError(f"Expected OBS_FRAME (0x10), received 0x{mtype:02x}")
                r_step, _, _, _, dof, _ = PROPRIO_META_STRUCT.unpack_from(obs_bytes, 0)
                r_qpos = PROPRIO_VEC_STRUCT.unpack_from(obs_bytes, meta_size)[:7]
                action_targets = [r_qpos[i] + 0.005 * math.sin(0.05 * idx + i) for i in range(dof)]
                gripper_cmd = 1.0 if (idx % 100) < 50 else 0.0
                cmd = ACTION_CMD_STRUCT.pack(idx, r_step, 1, 1, dof, *action_targets, gripper_cmd)
                send_frame(s_cli, MSG_ACTION_CMD, cmd)

                # Server reads ACTION_CMD and steps deterministic PD dynamics
                ctype, _, cmd_bytes = recv_frame(s_srv)
                if ctype != MSG_ACTION_CMD:
                    raise RuntimeError(f"Expected ACTION_CMD (0x11), received 0x{ctype:02x}")
                unpacked = ACTION_CMD_STRUCT.unpack(cmd_bytes)
                targets = unpacked[5:12]
                gripper = unpacked[12]
                for i in range(7):
                    err = targets[i] - qpos[i]
                    qvel[i] = 0.85 * qvel[i] + 0.15 * err
                    qpos[i] += 0.02 * qvel[i]
                    qfrc[i] = 40.0 * err - 4.0 * qvel[i]
                sim_step += 10

                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                if idx >= warmup_steps:
                    latencies_ms.append(elapsed_ms)
                    payload_bytes_per_step = len(obs_bytes) + len(cmd) + 2 * HEADER_SIZE

            total_wall_s = time.perf_counter() - t_bench_start
        finally:
            if gc_was_enabled:
                gc.enable()

    return transport, summarize_latencies(latencies_ms, total_wall_s, payload_bytes_per_step)


def run_self_test(proprio_steps: int, rgbd_steps: int, depth_format: str) -> tuple[dict[str, Any], int]:
    proprio_transport, proprio_stats = run_proprio_socketpair_benchmark(
        steps=proprio_steps,
        warmup_steps=30,
    )

    proc = subprocess.Popen(
        [sys.executable, str(Path(__file__).resolve()), "--internal-loopback-server", "--depth-format", depth_format],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        assert proc.stdout is not None
        ready_line = proc.stdout.readline().strip()
        if not ready_line:
            err_txt = proc.stderr.read() if proc.stderr else ""
            raise RuntimeError(f"Loopback bridge subprocess failed to start: {err_txt}")
        ready = json.loads(ready_line)
        rgbd_transport = ready["transport"]
        endpoint = ready["endpoint"]

        rgbd_stats = run_binary_loop_benchmark(
            rgbd_transport,
            endpoint,
            requested_cameras=["cam_wrist", "cam_front"],
            steps=rgbd_steps,
            warmup_steps=10,
        )
    finally:
        if proc.stdin:
            try:
                proc.stdin.close()
            except OSError:
                pass
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=3.0)

    transport = f"{proprio_transport}+{rgbd_transport}"

    gates_passed, violations = evaluate_gates(proprio_stats, rgbd_stats)

    # Negative gate test: deliberately violate both proprio P99 and RGB-D Hz and verify rejection.
    neg_proprio = {**proprio_stats, "achieved_hz": 120.0, "p99_ms": 4.8}
    neg_rgbd = {**rgbd_stats, "achieved_hz": 18.5}
    neg_passed, neg_violations = evaluate_gates(neg_proprio, neg_rgbd)
    neg_gate_caught = (not neg_passed) and len(neg_violations) == 3

    overall_passed = gates_passed and neg_gate_caught
    report = {
        "tool": "verify_policy_bridge",
        "mode": "self_test",
        "transport": transport,
        "depth_format": depth_format,
        "platform": f"{platform.system().lower()}-{platform.machine().lower()}",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "thresholds": {
            "proprio_min_hz": GATE_PROPRIO_MIN_HZ,
            "proprio_max_p99_ms": GATE_PROPRIO_MAX_P99_MS,
            "dual_rgbd_min_hz": GATE_RGBD_MIN_HZ,
        },
        "proprio_only": proprio_stats,
        "dual_224_rgbd": rgbd_stats,
        "violations": violations,
        "negative_gate_test": {
            "passed": neg_gate_caught,
            "expected_violations": 3,
            "detected_violations": len(neg_violations),
            "messages": neg_violations,
        },
        "passed": overall_passed,
    }

    print(
        f"  [{'PASS' if proprio_stats['achieved_hz'] >= GATE_PROPRIO_MIN_HZ and proprio_stats['p99_ms'] < GATE_PROPRIO_MAX_P99_MS else 'FAIL'}] "
        f"Proprio-only ({transport}): {proprio_stats['achieved_hz']:.1f} Hz "
        f"(gate >= {GATE_PROPRIO_MIN_HZ:.0f} Hz), P50={proprio_stats['p50_ms']:.3f} ms, "
        f"P95={proprio_stats['p95_ms']:.3f} ms, P99={proprio_stats['p99_ms']:.3f} ms (gate < {GATE_PROPRIO_MAX_P99_MS:.1f} ms)"
    )
    print(
        f"  [{'PASS' if rgbd_stats['achieved_hz'] >= GATE_RGBD_MIN_HZ else 'FAIL'}] "
        f"Dual 224x224 RGB-D ({depth_format}, {rgbd_stats['payload_bytes_per_step']} B/step): "
        f"{rgbd_stats['achieved_hz']:.1f} Hz (gate >= {GATE_RGBD_MIN_HZ:.0f} Hz), "
        f"P50={rgbd_stats['p50_ms']:.3f} ms, P99={rgbd_stats['p99_ms']:.3f} ms, "
        f"{rgbd_stats['throughput_mib_s']:.1f} MiB/s"
    )
    print(
        f"  [{'PASS' if neg_gate_caught else 'FAIL'}] "
        f"Negative gate test (injected violation caught: {len(neg_violations)}/3 violations)"
    )
    print(f"{'PASS' if overall_passed else 'FAIL'}: Policy Bridge benchmark self-test completed.")
    return report, (0 if overall_passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    p = report["proprio_only"]
    r = report["dual_224_rgbd"]
    t = report["thresholds"]
    lines = [
        f"### Policy Bridge Performance Gate — **{verdict}**",
        "",
        f"- **Mode / Transport**: `{report['mode']}` / `{report.get('transport', 'live')}` (`{report.get('depth_format', 'Depth16')}`)",
        f"- **Platform**: `{report['platform']}`",
        "",
        "| Benchmark Profile | Achieved Hz | Gate Hz | P50 (ms) | P95 (ms) | P99 (ms) | P99 Gate | Payload/Step |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        f"| Proprioception-only | `{p['achieved_hz']:.1f}` | `>= {t['proprio_min_hz']:.0f}` | `{p['p50_ms']:.3f}` | `{p['p95_ms']:.3f}` | `{p['p99_ms']:.3f}` | `< {t['proprio_max_p99_ms']:.1f} ms` | `{p['payload_bytes_per_step']}` B |",
        f"| Dual `224x224` RGB-D | `{r['achieved_hz']:.1f}` | `>= {t['dual_rgbd_min_hz']:.0f}` | `{r['p50_ms']:.3f}` | `{r['p95_ms']:.3f}` | `{r['p99_ms']:.3f}` | *informational* | `{r['payload_bytes_per_step']}` B |",
    ]
    if "negative_gate_test" in report:
        neg = report["negative_gate_test"]
        lines.append("")
        lines.append(
            f"- **Negative Gate Enforcement Test**: `{'PASS' if neg['passed'] else 'FAIL'}` "
            f"({neg['detected_violations']}/{neg['expected_violations']} injected threshold violations caught)"
        )
    if report.get("violations"):
        lines.append("")
        lines.append("#### Violations")
        for v in report["violations"]:
            lines.append(f"- {v}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify Actua M2 Policy Bridge high-frequency performance gates."
    )
    parser.add_argument("--self-test", action="store_true", help="Run loopback UDS/TCP binary bridge self-test and negative gate check.")
    parser.add_argument("--internal-loopback-server", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--uds-path", type=str, default=None, help="Connect to a live Actua Policy Bridge Unix Domain Socket.")
    parser.add_argument("--tcp-endpoint", type=str, default=None, help="Connect to a live Actua Policy Bridge host:port endpoint.")
    parser.add_argument("--bench-cmd", type=str, default=None, help="External live benchmark command returning JSON with proprio_only and dual_224_rgbd stats.")
    parser.add_argument("--proprio-steps", type=int, default=2000, help="Measured steps for proprioception-only loop (default: 2000).")
    parser.add_argument("--rgbd-steps", type=int, default=100, help="Measured steps for dual 224x224 RGB-D loop (default: 100).")
    parser.add_argument("--depth-format", choices=["Depth16", "Depth32Float"], default="Depth16", help="Depth buffer encoding (default: Depth16).")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.internal_loopback_server:
        return run_loopback_server_process(args.depth_format)

    if args.self_test:
        report, rc = run_self_test(args.proprio_steps, args.rgbd_steps, args.depth_format)
    elif args.bench_cmd:
        proc = subprocess.run(shlex.split(args.bench_cmd), capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            print(f"FAIL: --bench-cmd exited with {proc.returncode}: {proc.stderr.strip()}", file=sys.stderr)
            return 1
        raw = json.loads(proc.stdout)
        proprio_stats = raw["proprio_only"]
        rgbd_stats = raw["dual_224_rgbd"]
        passed, violations = evaluate_gates(proprio_stats, rgbd_stats)
        report = {
            "tool": "verify_policy_bridge",
            "mode": "live_cmd",
            "transport": raw.get("transport", "cmd"),
            "depth_format": raw.get("depth_format", args.depth_format),
            "platform": f"{platform.system().lower()}-{platform.machine().lower()}",
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "thresholds": {
                "proprio_min_hz": GATE_PROPRIO_MIN_HZ,
                "proprio_max_p99_ms": GATE_PROPRIO_MAX_P99_MS,
                "dual_rgbd_min_hz": GATE_RGBD_MIN_HZ,
            },
            "proprio_only": proprio_stats,
            "dual_224_rgbd": rgbd_stats,
            "violations": violations,
            "passed": passed,
        }
        rc = 0 if passed else 1
    elif args.uds_path or args.tcp_endpoint:
        transport = "uds" if args.uds_path else "tcp"
        endpoint = args.uds_path or args.tcp_endpoint
        assert endpoint is not None
        proprio_stats = run_binary_loop_benchmark(
            transport, endpoint, requested_cameras=[], steps=args.proprio_steps
        )
        rgbd_stats = run_binary_loop_benchmark(
            transport, endpoint, requested_cameras=["cam_wrist", "cam_front"], steps=args.rgbd_steps
        )
        passed, violations = evaluate_gates(proprio_stats, rgbd_stats)
        report = {
            "tool": "verify_policy_bridge",
            "mode": f"live_{transport}",
            "transport": transport,
            "depth_format": args.depth_format,
            "platform": f"{platform.system().lower()}-{platform.machine().lower()}",
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "thresholds": {
                "proprio_min_hz": GATE_PROPRIO_MIN_HZ,
                "proprio_max_p99_ms": GATE_PROPRIO_MAX_P99_MS,
                "dual_rgbd_min_hz": GATE_RGBD_MIN_HZ,
            },
            "proprio_only": proprio_stats,
            "dual_224_rgbd": rgbd_stats,
            "violations": violations,
            "passed": passed,
        }
        rc = 0 if passed else 1
    else:
        print("ERROR: Specify --self-test, --uds-path, --tcp-endpoint, or --bench-cmd.", file=sys.stderr)
        return 2

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(report), encoding="utf-8")

    return rc


if __name__ == "__main__":
    raise SystemExit(main())
