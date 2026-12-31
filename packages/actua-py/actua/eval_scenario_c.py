# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Scenario C evaluation entrypoint (`python -m actua_py.eval_scenario_c`).

Supports both built-in scripted PD grasp control and external VLA HTTP servers
(e.g. `tests/embodied_bench/mock_vla_server.py`), producing deterministic rollout
logs verifiable by `tests/embodied_bench/verify_rollout_replay.py`.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

from actua.env import ActuaEnv
from actua.vla import VlaClient


def _canonical_bytes(obj: Any) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def _sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _scripted_grasp_step(control_step: int, dof: int) -> tuple[list[float], float]:
    home = [0.0, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0]
    pre_grasp = [-0.10, 0.62, 1.18, 1.34, 0.0, 0.0, 0.0]
    grasp = [-0.10, 0.78, 1.22, 1.14, 0.0, 0.0, 0.0]
    lift = [-0.10, 0.48, 1.05, 1.55, 0.0, 0.0, 0.0]

    def _lerp(a: list[float], b: list[float], alpha: float) -> list[float]:
        t = max(0.0, min(1.0, alpha))
        return [a[i] + (b[i] - a[i]) * t for i in range(dof)]

    if control_step < 25:
        return _lerp(home, pre_grasp, control_step / 25.0), 1.0
    if control_step < 50:
        return _lerp(pre_grasp, grasp, (control_step - 25) / 25.0), 1.0
    if control_step < 70:
        return grasp[:dof], max(0.0, min(1.0, 1.0 - (control_step - 50) / 20.0))
    return _lerp(grasp, lift, (control_step - 70) / 30.0), 0.0


def evaluate_scenario_c(
    endpoint: str,
    *,
    steps: int = 80,
    seed: int = 2026,
    cameras: tuple[str, ...] = ("cam_wrist", "cam_front"),
    vla_url: str | None = None,
    chunk_size: int = 16,
    simulate_reset_at_step: int | None = None,
    rollout_out: Path | None = None,
) -> dict[str, Any]:
    """Run closed-loop Scenario C evaluation over `ActuaEnv` + scripted or VLA policy."""
    vla = VlaClient(vla_url, chunk_size=chunk_size) if vla_url else None
    if vla is not None:
        vla.health()

    events: list[dict[str, Any]] = []
    step_digests: list[dict[str, Any]] = []
    dt_s = 0.002
    control_period_steps = 10

    with ActuaEnv(endpoint, cameras=cameras, clock="lockstep", max_steps=steps) as env:
        dt_s = env.dt_s
        control_period_steps = env.control_period_steps
        obs, info = env.reset(seed=seed)
        dof = len(obs["proprio"]["qpos"])

        for c_step in range(steps):
            sim_step_before = int(info["sim_step"])
            if vla is not None:
                if simulate_reset_at_step is not None and c_step == simulate_reset_at_step:
                    vla.reset(notify_server=True)
                q_cmd, grip_cmd = vla.predict_next(
                    obs,
                    step=c_step,
                    control_state=str(info["control_state"]),
                    include_cameras=False,
                )
                actor = "policy:vla"
            else:
                q_cmd, grip_cmd = _scripted_grasp_step(c_step, dof)
                actor = "policy:scripted"

            obs, _reward, terminated, truncated, info = env.step(
                {"q_target": q_cmd[:dof], "gripper": grip_cmd}
            )
            proprio = obs["proprio"]
            state_core = {
                "sim_step": int(info["sim_step"]),
                "qpos": [float(x) for x in proprio["qpos"]],
                "qvel": [float(x) for x in proprio["qvel"]],
                "ee_pose": [float(x) for x in proprio["ee_pose"]],
                "gripper": float(proprio["gripper"]),
            }
            events.append(
                {
                    "control_step": c_step,
                    "sim_step_before": sim_step_before,
                    "actor": actor,
                    "control_state": str(info["control_state"]),
                    "q_target": [float(x) for x in q_cmd[:dof]],
                    "gripper_target": float(grip_cmd),
                }
            )
            step_digests.append(
                {
                    "sim_step": int(info["sim_step"]),
                    "control_state": str(info["control_state"]),
                    "state_sha256": _sha256_hex(_canonical_bytes(state_core)),
                }
            )
            if terminated or truncated:
                break

    trajectory_sha256 = _sha256_hex(_canonical_bytes(step_digests))
    report = {
        "schema_version": 1,
        "seed": seed,
        "dt_s": dt_s,
        "control_period_steps": control_period_steps,
        "control_steps": len(events),
        "controller": "vla" if vla is not None else "scripted",
        "vla_calls": vla.calls if vla is not None else 0,
        "reset_action_chunk_events": vla.reset_count if vla is not None else 0,
        "events": events,
        "step_digests": step_digests,
        "trajectory_sha256": trajectory_sha256,
    }
    if rollout_out is not None:
        rollout_out.parent.mkdir(parents=True, exist_ok=True)
        rollout_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate Scenario C via Actua Policy Bridge.")
    parser.add_argument("--endpoint", required=True, help="Bridge endpoint (unix:///... or tcp://127.0.0.1:7320)")
    parser.add_argument("--steps", type=int, default=80, help="Control steps to run (default: 80)")
    parser.add_argument("--seed", type=int, default=2026, help="Deterministic reset seed")
    parser.add_argument("--vla-url", type=str, default=None, help="Optional HTTP VLA server base URL")
    parser.add_argument("--chunk-size", type=int, default=16, help="VLA action chunk size")
    parser.add_argument("--cameras", type=str, default="cam_wrist,cam_front", help="Comma-separated camera names")
    parser.add_argument("--rollout-out", type=Path, default=None, help="Optional JSON rollout log output path")
    args = parser.parse_args()

    cams = tuple(c.strip() for c in args.cameras.split(",") if c.strip())
    report = evaluate_scenario_c(
        args.endpoint,
        steps=args.steps,
        seed=args.seed,
        cameras=cams,
        vla_url=args.vla_url,
        chunk_size=args.chunk_size,
        rollout_out=args.rollout_out,
    )
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
