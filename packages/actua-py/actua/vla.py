# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Action-chunking HTTP VLA client (zero heavy deps, Python stdlib urllib)."""

from __future__ import annotations

import base64
import json
import math
import urllib.parse
import urllib.request
from dataclasses import dataclass
from typing import Any, Sequence


@dataclass(slots=True)
class VlaActionChunk:
    chunk_id: str
    step: int
    chunk_size: int
    dof: int
    control_mode: str
    control_state: str
    reset_acknowledged: bool
    phase: str
    phases: list[str]
    actions: list[list[float]]
    gripper: list[float]
    simulated_latency_ms: float = 0.0


class VlaClient:
    """HTTP client speaking to `/health`, `/act` (`/predict`, `/v1/action-chunk`), `/reset`.

    Implements receding-horizon action chunking with explicit `reset_action_chunk=True`
    invalidation on human takeover / handoff (PRD Section 4.1–4.3).
    """

    def __init__(
        self,
        base_url: str,
        *,
        act_path: str = "/act",
        chunk_size: int = 16,
        control_mode: str = "joint_pos",
        instruction: str = "pick up the ceramic mug and place it in the target zone",
        timeout_s: float = 10.0,
    ) -> None:
        cleaned = base_url.strip().rstrip("/")
        parsed = urllib.parse.urlparse(cleaned)
        if parsed.scheme not in ("http", "https") or not parsed.hostname:
            raise ValueError(
                f"Invalid VLA base_url {base_url!r}: only http:// and https:// URLs with a host are allowed"
            )
        self.base_url = cleaned
        self.act_path = act_path if act_path.startswith("/") else f"/{act_path}"
        self.chunk_size = max(1, int(chunk_size))
        self.control_mode = control_mode
        self.instruction = instruction
        self.timeout_s = timeout_s

        self._chunk_actions: list[list[float]] = []
        self._chunk_grippers: list[float] = []
        self._chunk_idx: int = 0
        self._pending_reset_chunk: bool = False
        self.calls: int = 0
        self.reset_count: int = 0
        self.last_chunk: VlaActionChunk | None = None

    @property
    def action_chunk_len(self) -> int:
        return max(1, len(self._chunk_actions))

    @property
    def action_chunk_idx(self) -> int:
        return self._chunk_idx

    def _request_json(self, method: str, path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        url = f"{self.base_url}{path}"
        data = (
            json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
            if body is not None
            else None
        )
        headers = {"Accept": "application/json"}
        if data is not None:
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            raw = resp.read()
            return json.loads(raw.decode("utf-8"))

    def health(self) -> dict[str, Any]:
        return self._request_json("GET", "/health")

    def reset(self, *, notify_server: bool = True) -> dict[str, Any]:
        """Flush local action chunk and mark `reset_action_chunk=True` for next `/act`."""
        self._chunk_actions = []
        self._chunk_grippers = []
        self._chunk_idx = 0
        self._pending_reset_chunk = True
        self.reset_count += 1
        if notify_server:
            return self._request_json("POST", "/reset", {})
        return {"status": "reset_local", "reset_acknowledged": True}

    def act(
        self,
        *,
        step: int,
        qpos: Sequence[float],
        qvel: Sequence[float] | None = None,
        ee_pose: Sequence[float] | None = None,
        gripper: float = 1.0,
        target_pos: Sequence[float] | None = None,
        cameras: dict[str, Any] | None = None,
        control_state: str = "POLICY_AUTONOMOUS",
        reset_action_chunk: bool = False,
        endpoint_override: str | None = None,
    ) -> VlaActionChunk:
        proprio: dict[str, Any] = {
            "qpos": [float(x) for x in qpos],
            "gripper": float(gripper),
        }
        if qvel is not None:
            proprio["qvel"] = [float(x) for x in qvel]
        if ee_pose is not None:
            proprio["ee_pose"] = [float(x) for x in ee_pose]
        if target_pos is not None:
            proprio["target_pos"] = [float(x) for x in target_pos]

        payload: dict[str, Any] = {
            "step": int(step),
            "chunk_size": self.chunk_size,
            "control_mode": self.control_mode,
            "control_state": control_state,
            "reset_action_chunk": bool(reset_action_chunk),
            "instruction": self.instruction,
            "proprio": proprio,
        }
        if cameras:
            cam_wire: dict[str, Any] = {}
            for cname, cdata in cameras.items():
                if not isinstance(cdata, dict):
                    continue
                entry: dict[str, Any] = {}
                for k in ("width", "height", "encoding", "depth_format", "depth_scale_m"):
                    if k in cdata:
                        entry[k] = cdata[k]
                if "rgb_bytes" in cdata and isinstance(cdata["rgb_bytes"], (bytes, bytearray)):
                    entry["rgb_b64"] = base64.b64encode(cdata["rgb_bytes"]).decode("ascii")
                elif "rgb_b64" in cdata:
                    entry["rgb_b64"] = cdata["rgb_b64"]
                if "depth_bytes" in cdata and isinstance(cdata["depth_bytes"], (bytes, bytearray)):
                    entry["depth_b64"] = base64.b64encode(cdata["depth_bytes"]).decode("ascii")
                elif "depth_b64" in cdata:
                    entry["depth_b64"] = cdata["depth_b64"]
                cam_wire[cname] = entry
            if cam_wire:
                payload["cameras"] = cam_wire

        path = endpoint_override or self.act_path
        raw = self._request_json("POST", path, payload)

        raw_actions = raw.get("actions")
        if not isinstance(raw_actions, list) or len(raw_actions) == 0:
            raise ValueError("VLA server returned empty or non-list 'actions'")
        actions: list[list[float]] = []
        expected_dof: int | None = None
        for idx, row in enumerate(raw_actions):
            if not isinstance(row, list) or len(row) == 0:
                raise ValueError(f"VLA server returned empty or non-list action row at index {idx}")
            parsed_row: list[float] = []
            for j, v in enumerate(row):
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                    raise ValueError(f"VLA server returned non-finite action value at [{idx}][{j}]: {v!r}")
                parsed_row.append(float(v))
            if expected_dof is None:
                expected_dof = len(parsed_row)
            elif len(parsed_row) != expected_dof:
                raise ValueError(
                    f"VLA server returned inconsistent action DOF at row {idx}: "
                    f"got {len(parsed_row)}, expected {expected_dof}"
                )
            actions.append(parsed_row)

        raw_gripper = raw.get("gripper")
        if not isinstance(raw_gripper, list) or len(raw_gripper) == 0:
            raise ValueError("VLA server returned empty or non-list 'gripper'")
        if len(raw_gripper) != len(actions):
            raise ValueError(
                f"VLA server returned mismatched lengths: len(actions)={len(actions)} != len(gripper)={len(raw_gripper)}"
            )
        gripper_vals: list[float] = []
        for idx, g in enumerate(raw_gripper):
            if isinstance(g, bool) or not isinstance(g, (int, float)) or not math.isfinite(float(g)):
                raise ValueError(f"VLA server returned non-finite gripper value at [{idx}]: {g!r}")
            gripper_vals.append(float(g))

        dof_val = int(raw.get("dof", expected_dof or 0))
        if expected_dof is not None and dof_val != expected_dof:
            raise ValueError(
                f"VLA server 'dof' ({dof_val}) does not match action width ({expected_dof})"
            )

        chunk = VlaActionChunk(
            chunk_id=str(raw["chunk_id"]),
            step=int(raw["step"]),
            chunk_size=int(raw.get("chunk_size", len(actions))),
            dof=dof_val,
            control_mode=str(raw.get("control_mode", self.control_mode)),
            control_state=str(raw.get("control_state", control_state)),
            reset_acknowledged=bool(raw.get("reset_acknowledged", False)),
            phase=str(raw.get("phase", "")),
            phases=[str(p) for p in raw.get("phases", [])],
            actions=actions,
            gripper=gripper_vals,
            simulated_latency_ms=float(raw.get("simulated_latency_ms", 0.0)),
        )
        self.calls += 1
        self.last_chunk = chunk
        return chunk

    def predict_next(
        self,
        obs: dict[str, Any],
        *,
        step: int,
        control_state: str = "POLICY_AUTONOMOUS",
        include_cameras: bool = False,
    ) -> tuple[list[float], float]:
        """Return `(q_target, gripper)` from the receding-horizon chunk queue."""
        if control_state == "HUMAN_TAKEOVER":
            self.reset(notify_server=False)
            proprio = obs.get("proprio", {})
            q = [float(v) for v in proprio.get("qpos", [])]
            return q, float(proprio.get("gripper", 1.0))

        if self._pending_reset_chunk or self._chunk_idx >= len(self._chunk_actions):
            reset_flag = self._pending_reset_chunk
            proprio = obs.get("proprio", {})
            chunk = self.act(
                step=step,
                qpos=proprio.get("qpos", []),
                qvel=proprio.get("qvel"),
                ee_pose=proprio.get("ee_pose"),
                gripper=float(proprio.get("gripper", 1.0)),
                cameras=obs.get("cameras") if include_cameras else None,
                control_state=control_state,
                reset_action_chunk=reset_flag,
            )
            if reset_flag and not chunk.reset_acknowledged:
                raise RuntimeError("VLA server did not acknowledge reset_action_chunk=True")
            self._chunk_actions = chunk.actions
            self._chunk_grippers = chunk.gripper
            self._chunk_idx = 0
            self._pending_reset_chunk = False

        q_target = list(self._chunk_actions[self._chunk_idx])
        grip = float(self._chunk_grippers[self._chunk_idx])
        self._chunk_idx += 1
        return q_target, grip
