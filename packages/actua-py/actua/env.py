# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Gymnasium-style `ActuaEnv` wrapper over `ActuaBridgeClient` (zero heavy deps)."""

from __future__ import annotations

import array
from dataclasses import dataclass
from typing import Any, Sequence

from actua.client import ActuaBridgeClient
from actua.protocol import CameraObservation, ObsFrame

try:  # Optional numpy acceleration when available; pure stdlib fallback otherwise
    import numpy as _np  # type: ignore[import-not-found]
except Exception:  # pragma: no cover
    _np = None


@dataclass(frozen=True)
class BoxSpace:
    """Lightweight Gymnasium-compatible continuous/image Box space descriptor."""

    low: float | list[float]
    high: float | list[float]
    shape: tuple[int, ...]
    dtype: str = "float64"


@dataclass(frozen=True)
class DictSpace:
    """Lightweight Gymnasium-compatible nested Dict space descriptor."""

    spaces: dict[str, Any]


def _maybe_np_f64(vals: list[float]) -> Any:
    if _np is not None:
        return _np.asarray(vals, dtype=_np.float64)
    return list(vals)


def _format_camera(cam: CameraObservation) -> dict[str, Any]:
    if _np is not None:
        rgb = _np.frombuffer(cam.rgb_bytes, dtype=_np.uint8).reshape((cam.height, cam.width, 3))
        if cam.depth_format == "Depth16":
            depth = _np.frombuffer(cam.depth_bytes, dtype="<u2").reshape((cam.height, cam.width))
        else:
            depth = _np.frombuffer(cam.depth_bytes, dtype="<f4").reshape((cam.height, cam.width))
        return {
            "width": cam.width,
            "height": cam.height,
            "depth_format": cam.depth_format,
            "rgb": rgb,
            "depth": depth,
            "rgb_bytes": cam.rgb_bytes,
            "depth_bytes": cam.depth_bytes,
        }

    depth_arr = array.array("H" if cam.depth_format == "Depth16" else "f")
    depth_arr.frombytes(cam.depth_bytes)
    return {
        "width": cam.width,
        "height": cam.height,
        "depth_format": cam.depth_format,
        "rgb": cam.rgb_bytes,
        "depth": depth_arr,
        "rgb_bytes": cam.rgb_bytes,
        "depth_bytes": cam.depth_bytes,
    }


class ActuaEnv:
    """Gymnasium-compatible environment connected to a live `actua-bridge` server."""

    def __init__(
        self,
        endpoint: str,
        *,
        branch: str = "main",
        clock: str = "lockstep",
        cameras: Sequence[str] = (),
        depth_format: str = "Depth16",
        control_mode: str = "joint_pos",
        max_steps: int | None = None,
        timeout_s: float = 10.0,
    ) -> None:
        self.endpoint = endpoint
        self.branch = branch
        self.clock = clock
        self.max_steps = max_steps
        self._client = ActuaBridgeClient(
            endpoint,
            cameras=cameras,
            clock_mode=clock,
            depth_format=depth_format,
            control_mode=control_mode,
            timeout_s=timeout_s,
        )
        self._ack = self._client.connect()
        self._dof = len(self._ack.get("dof_names", [])) or 7
        self.dt_ns: int = int(self._ack.get("dt_ns", 2_000_000))
        self.dt_s: float = self.dt_ns / 1e9
        self.control_period_steps: int = int(self._ack.get("control_period_steps", 10))
        self._has_pending_obs = False
        self._last_obs_frame: ObsFrame | None = None
        self._step_count = 0

        limits = self._ack.get("action_limits") or [[-3.14159, 3.14159]] * self._dof
        low = [float(pair[0]) for pair in limits] + [0.0]
        high = [float(pair[1]) for pair in limits] + [1.0]
        self.action_space = BoxSpace(low=low, high=high, shape=(self._dof + 1,), dtype="float64")

        cam_spaces = {
            cname: DictSpace(
                {
                    "rgb": BoxSpace(low=0.0, high=255.0, shape=(224, 224, 3), dtype="uint8"),
                    "depth": BoxSpace(
                        low=0.0,
                        high=65535.0 if depth_format == "Depth16" else 100.0,
                        shape=(224, 224),
                        dtype="uint16" if depth_format == "Depth16" else "float32",
                    ),
                }
            )
            for cname in self._ack.get("cameras", list(cameras))
        }
        self.observation_space = DictSpace(
            {
                "proprio": DictSpace(
                    {
                        "qpos": BoxSpace(low=-10.0, high=10.0, shape=(self._dof,), dtype="float64"),
                        "qvel": BoxSpace(low=-100.0, high=100.0, shape=(self._dof,), dtype="float64"),
                        "qfrc": BoxSpace(low=-1000.0, high=1000.0, shape=(self._dof,), dtype="float64"),
                        "ee_pose": BoxSpace(low=-10.0, high=10.0, shape=(7,), dtype="float64"),
                        "gripper": BoxSpace(low=0.0, high=1.0, shape=(1,), dtype="float64"),
                    }
                ),
                "cameras": DictSpace(cam_spaces),
            }
        )

    def _frame_to_obs(self, frame: ObsFrame) -> tuple[dict[str, Any], dict[str, Any]]:
        obs = {
            "proprio": {
                "qpos": _maybe_np_f64(frame.qpos),
                "qvel": _maybe_np_f64(frame.qvel),
                "qfrc": _maybe_np_f64(frame.qfrc),
                "ee_pose": _maybe_np_f64(frame.ee_pose),
                "gripper": frame.gripper,
            },
            "cameras": {cam.name: _format_camera(cam) for cam in frame.cameras},
        }
        info = {
            "sim_step": frame.sim_step,
            "sim_time_ns": frame.sim_time_ns,
            "control_owner": frame.control_state,
            "control_state": frame.control_state,
            "branch": self.branch,
        }
        return obs, info

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        del options
        # Server always emits an OBS_FRAME at the start of each cycle; read initial frame if not yet read.
        if not self._has_pending_obs:
            first_obs = self._client.recv_obs()
            self._last_obs_frame = first_obs
            self._has_pending_obs = True
            if seed is None and first_obs.sim_step == 0:
                self._step_count = 0
                return self._frame_to_obs(first_obs)

        ack = self._client.reset(seed=seed, branch=self.branch)
        obs_frame = self._client.recv_obs()
        self._last_obs_frame = obs_frame
        self._has_pending_obs = True
        self._step_count = 0
        obs, info = self._frame_to_obs(obs_frame)
        info["reset_state_sha256"] = ack.get("state_sha256")
        return obs, info

    def step(
        self,
        action: Sequence[float] | dict[str, Any],
    ) -> tuple[dict[str, Any], float, bool, bool, dict[str, Any]]:
        if not self._has_pending_obs:
            self.reset()
        assert self._last_obs_frame is not None

        if isinstance(action, dict):
            q_target = list(action.get("q_target", action.get("actions", self._last_obs_frame.qpos)))
            gripper = float(action.get("gripper", self._last_obs_frame.gripper))
        else:
            raw = [float(v) for v in action]
            if len(raw) == self._dof + 1:
                q_target = raw[: self._dof]
                gripper = raw[self._dof]
            else:
                q_target = (raw + [0.0] * self._dof)[: self._dof]
                gripper = self._last_obs_frame.gripper

        self._client.send_action(q_target, gripper, target_step=self._last_obs_frame.sim_step)
        next_frame = self._client.recv_obs()
        self._last_obs_frame = next_frame
        self._step_count += 1

        obs, info = self._frame_to_obs(next_frame)
        reward = 0.0
        terminated = next_frame.control_state == "FAULT_ESTOP"
        truncated = self.max_steps is not None and self._step_count >= self.max_steps
        return obs, reward, terminated, truncated, info

    def render(self, camera: str | None = None) -> dict[str, Any] | None:
        if self._last_obs_frame is None or not self._last_obs_frame.cameras:
            return None
        if camera is None:
            return _format_camera(self._last_obs_frame.cameras[0])
        for cam in self._last_obs_frame.cameras:
            if cam.name == camera:
                return _format_camera(cam)
        return None

    def close(self) -> None:
        self._client.close()
        self._has_pending_obs = False

    def __enter__(self) -> ActuaEnv:
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def connect(
    endpoint: str,
    *,
    branch: str = "main",
    clock: str = "lockstep",
    cameras: Sequence[str] = (),
    depth_format: str = "Depth16",
    max_steps: int | None = None,
) -> ActuaEnv:
    """Connect to a live Actua Policy Bridge and return a Gymnasium-style `ActuaEnv`."""
    return ActuaEnv(
        endpoint,
        branch=branch,
        clock=clock,
        cameras=cameras,
        depth_format=depth_format,
        max_steps=max_steps,
    )
