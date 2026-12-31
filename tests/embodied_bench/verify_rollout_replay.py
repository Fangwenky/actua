#!/usr/bin/env python3
"""Deterministic Detached Rollout Replay validator for Actua Phase 2 (M2).

Aligned with PRD Section 1.3 (Phase 2 Gate #4), Section 4.3 (Human Perturbation /
HUMAN_TAKEOVER / 200ms HANDOFF_BLENDING / reset_action_chunk=true), and Section 5.1:
  - Records an external policy's action stream + quantized human intervention events
    during a live closed-loop rollout into an InterventionLog JSON artifact.
  - Detaches completely from the external policy server (shuts down Mock VLA server and
    verifies connection refusal).
  - Replays the recorded InterventionLog offline without any policy running and asserts
    100% bit-exact `state_sha256` equality across every control step and final trajectory!
  - Negative test flips 1 ULP in a single recorded action to verify exact divergence
    step detection and non-zero exit.

Zero external dependencies (Python 3 stdlib only). Supports:
  - `--self-test`: End-to-end live Mock VLA rollout -> server shutdown -> detached replay
    -> bit-exact check + 1-ULP tamper negative test.
  - Live hooks: `--record-cmd` & `--replay-cmd` for native `actua` / `actua-py` rollouts.
"""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import hashlib
import json
import math
import shlex
import subprocess
import sys
import tempfile
import urllib.error
from pathlib import Path
from typing import Any

# Ensure sibling import of mock_vla_server works whether invoked from repo root or script dir.
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import mock_vla_server as mvs  # noqa: E402


def canonical_bytes(obj: Any) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


class DeterministicGraspPlant:
    """Pure-Python deterministic Scenario C arm + mug physics plant for self-testing replay."""

    def __init__(self, seed: int = 2026, dt_s: float = 0.002, control_period_steps: int = 10) -> None:
        self.seed = seed
        self.dt_s = dt_s
        self.control_period_steps = control_period_steps
        self.sim_step = 0
        self.qpos = list(mvs.DEFAULT_HOME_QPOS)
        self.qvel = [0.0] * 7
        self.gripper = 1.0
        self.mug_pos = list(mvs.DEFAULT_MUG_POS)
        self.mug_vel = [0.0, 0.0, 0.0]
        self.grasped = False
        self.control_state = "POLICY_AUTONOMOUS"

    def ee_pos(self) -> list[float]:
        # Deterministic forward-kinematics surrogate matching Scenario C arm mount (-0.30, 0, 0.75)
        yaw, lift, _, elbow, _, pitch, _ = self.qpos
        reach = 0.35 + 0.28 * math.cos(lift) + 0.24 * math.cos(lift + elbow)
        z = 0.75 + 0.30 + 0.28 * math.sin(lift) + 0.24 * math.sin(lift + elbow) + 0.05 * math.sin(pitch)
        x = -0.30 + reach * math.cos(yaw)
        y = reach * math.sin(yaw)
        return [x, y, max(0.76, z)]

    def step_control(
        self,
        q_target: list[float],
        gripper_target: float,
        *,
        control_state: str,
        human_drag_force: list[float] | None = None,
    ) -> dict[str, Any]:
        """Advance `control_period_steps` physics substeps deterministically."""
        self.control_state = control_state
        kp = 80.0
        kd = 8.0
        max_torque = 12.0
        mug_mass = 0.28

        for _ in range(self.control_period_steps):
            self.sim_step += 1
            for i in range(7):
                tau = kp * (q_target[i] - self.qpos[i]) - kd * self.qvel[i]
                tau = max(-max_torque, min(max_torque, tau))
                self.qvel[i] += (tau - 0.5 * self.qvel[i]) * self.dt_s
                self.qpos[i] += self.qvel[i] * self.dt_s

            self.gripper += max(-0.08, min(0.08, gripper_target - self.gripper))
            ee = self.ee_pos()

            # Check grasp attachment vs free mug dynamics + optional quantized human drag force
            dist_ee_mug = math.sqrt(sum((ee[k] - self.mug_pos[k]) ** 2 for k in range(3)))
            if self.gripper < 0.25 and dist_ee_mug < 0.12:
                self.grasped = True
            elif self.gripper > 0.65:
                self.grasped = False

            if self.grasped:
                self.mug_pos = [ee[0], ee[1], max(0.805, ee[2] - 0.015)]
                self.mug_vel = [0.0, 0.0, 0.0]
            else:
                fx, fy, fz = human_drag_force if human_drag_force is not None else (0.0, 0.0, 0.0)
                # Table Coulomb damping
                ax = (fx - 1.8 * self.mug_vel[0]) / mug_mass
                ay = (fy - 1.8 * self.mug_vel[1]) / mug_mass
                az = (fz - 9.81 * mug_mass) / mug_mass
                self.mug_vel[0] += ax * self.dt_s
                self.mug_vel[1] += ay * self.dt_s
                self.mug_vel[2] += az * self.dt_s
                self.mug_pos[0] += self.mug_vel[0] * self.dt_s
                self.mug_pos[1] += self.mug_vel[1] * self.dt_s
                self.mug_pos[2] += self.mug_vel[2] * self.dt_s
                if self.mug_pos[2] < 0.805:
                    self.mug_pos[2] = 0.805
                    if self.mug_vel[2] < 0.0:
                        self.mug_vel[2] = 0.0

        return self.state_record()

    def state_record(self) -> dict[str, Any]:
        core = {
            "sim_step": self.sim_step,
            "control_state": self.control_state,
            "qpos": list(self.qpos),
            "qvel": list(self.qvel),
            "gripper": self.gripper,
            "mug_pos": list(self.mug_pos),
            "mug_vel": list(self.mug_vel),
            "grasped": self.grasped,
        }
        return {
            "sim_step": self.sim_step,
            "control_state": self.control_state,
            "state_sha256": sha256_hex(canonical_bytes(core)),
        }


def record_live_vla_rollout(
    vla_url: str,
    *,
    control_steps: int = 120,
    seed: int = 2026,
    chunk_size: int = 16,
) -> dict[str, Any]:
    """Run closed-loop rollout against live Mock VLA HTTP server and record InterventionLog."""
    plant = DeterministicGraspPlant(seed=seed)
    chunk_actions: list[list[float]] = []
    chunk_grippers: list[float] = []
    chunk_idx = 0
    vla_calls = 0
    reset_events = 0

    events: list[dict[str, Any]] = []
    step_digests: list[dict[str, Any]] = []
    handoff_start_qpos: list[float] | None = None
    handoff_steps_total = 10  # 200ms at 50Hz control_rate (PRD alignment.md)

    for c_step in range(control_steps):
        # Quantized arbitration & human intervention schedule (PRD Section 4.3)
        human_drag: list[float] | None = None
        if 35 <= c_step < 45:
            state = "POLICY_UNDER_PERTURBATION"
            human_drag = [0.65, 0.35, 0.0]  # quantized spring-damper push on mug
        elif 55 <= c_step < 65:
            state = "HUMAN_TAKEOVER"
        elif 65 <= c_step < 65 + handoff_steps_total:
            state = "HANDOFF_BLENDING"
        else:
            state = "POLICY_AUTONOMOUS"

        if state == "HUMAN_TAKEOVER":
            # Teleop corrective target; policy action chunk is invalidated
            chunk_actions = []
            chunk_grippers = []
            chunk_idx = 0
            handoff_start_qpos = list(plant.qpos)
            q_cmd = mvs.ee_to_scripted_qpos(
                [plant.mug_pos[0], plant.mug_pos[1], plant.mug_pos[2] + 0.05], 7
            )
            grip_cmd = 0.2
            actor = "human:teleop"
        else:
            need_reset_chunk = c_step == 65  # first step entering HANDOFF_BLENDING
            if need_reset_chunk or chunk_idx >= len(chunk_actions):
                req_payload = {
                    "step": c_step,
                    "chunk_size": chunk_size,
                    "control_state": state,
                    "reset_action_chunk": need_reset_chunk,
                    "proprio": {
                        "qpos": list(plant.qpos),
                        "qvel": list(plant.qvel),
                        "ee_pose": plant.ee_pos() + list(mvs.DEFAULT_EE_QUAT_WXYZ),
                        "gripper": plant.gripper,
                        "target_pos": list(plant.mug_pos),
                    },
                }
                status, resp = mvs.http_json_request(
                    f"{vla_url}/act",
                    method="POST",
                    body_bytes=canonical_bytes(req_payload),
                )
                if status != 200:
                    raise RuntimeError(f"VLA server returned HTTP {status} at control step {c_step}: {resp}")
                if need_reset_chunk:
                    if not resp.get("reset_acknowledged"):
                        raise RuntimeError("VLA server failed to acknowledge reset_action_chunk=true")
                    reset_events += 1
                chunk_actions = resp["actions"]
                chunk_grippers = resp["gripper"]
                chunk_idx = 0
                vla_calls += 1

            q_policy = chunk_actions[chunk_idx]
            grip_cmd = chunk_grippers[chunk_idx]
            chunk_idx += 1

            if state == "HANDOFF_BLENDING" and handoff_start_qpos is not None:
                alpha = (c_step - 65 + 1) / float(handoff_steps_total)
                q_cmd = [mvs.lerp(qh, qp, alpha) for qh, qp in zip(handoff_start_qpos, q_policy)]
                actor = "arbiter:handoff_blend"
            else:
                q_cmd = list(q_policy)
                actor = "policy:vla"

        events.append(
            {
                "control_step": c_step,
                "sim_step_before": plant.sim_step,
                "actor": actor,
                "control_state": state,
                "q_target": q_cmd,
                "gripper_target": grip_cmd,
                "human_drag_force": human_drag,
            }
        )
        rec = plant.step_control(
            q_cmd,
            grip_cmd,
            control_state=state,
            human_drag_force=human_drag,
        )
        step_digests.append(rec)

    trajectory_sha256 = sha256_hex(canonical_bytes(step_digests))
    return {
        "schema_version": 1,
        "seed": seed,
        "dt_s": plant.dt_s,
        "control_period_steps": plant.control_period_steps,
        "control_steps": control_steps,
        "vla_calls": vla_calls,
        "reset_action_chunk_events": reset_events,
        "events": events,
        "step_digests": step_digests,
        "trajectory_sha256": trajectory_sha256,
    }


def replay_detached(action_log: dict[str, Any]) -> dict[str, Any]:
    """Replay recorded InterventionLog completely offline without any external VLA server."""
    plant = DeterministicGraspPlant(
        seed=int(action_log["seed"]),
        dt_s=float(action_log["dt_s"]),
        control_period_steps=int(action_log["control_period_steps"]),
    )
    step_digests: list[dict[str, Any]] = []
    for ev in action_log["events"]:
        rec = plant.step_control(
            ev["q_target"],
            ev["gripper_target"],
            control_state=ev["control_state"],
            human_drag_force=ev.get("human_drag_force"),
        )
        step_digests.append(rec)

    return {
        "step_digests": step_digests,
        "trajectory_sha256": sha256_hex(canonical_bytes(step_digests)),
    }


def compare_rollouts(
    recorded_digests: list[dict[str, Any]],
    recorded_traj_sha: str,
    replayed_digests: list[dict[str, Any]],
    replayed_traj_sha: str,
) -> dict[str, Any]:
    if len(recorded_digests) != len(replayed_digests):
        return {
            "bit_exact": False,
            "steps_compared": min(len(recorded_digests), len(replayed_digests)),
            "first_divergent_index": min(len(recorded_digests), len(replayed_digests)),
            "first_divergent_sim_step": None,
            "reason": f"step_count_mismatch ({len(recorded_digests)} vs {len(replayed_digests)})",
            "recorded_trajectory_sha256": recorded_traj_sha,
            "replayed_trajectory_sha256": replayed_traj_sha,
        }

    for idx, (rec, rep) in enumerate(zip(recorded_digests, replayed_digests)):
        if rec.get("state_sha256") != rep.get("state_sha256") or rec.get("sim_step") != rep.get("sim_step"):
            return {
                "bit_exact": False,
                "steps_compared": idx + 1,
                "first_divergent_index": idx,
                "first_divergent_sim_step": rec.get("sim_step"),
                "recorded_step_sha256": rec.get("state_sha256"),
                "replayed_step_sha256": rep.get("state_sha256"),
                "reason": "state_sha256_mismatch",
                "recorded_trajectory_sha256": recorded_traj_sha,
                "replayed_trajectory_sha256": replayed_traj_sha,
            }

    exact = recorded_traj_sha == replayed_traj_sha
    return {
        "bit_exact": exact,
        "steps_compared": len(recorded_digests),
        "first_divergent_index": None,
        "first_divergent_sim_step": None,
        "reason": None if exact else "trajectory_sha256_mismatch",
        "recorded_trajectory_sha256": recorded_traj_sha,
        "replayed_trajectory_sha256": replayed_traj_sha,
    }


def verify_server_detached(vla_url: str) -> bool:
    """Confirm the Mock VLA server is truly shut down before detached replay."""
    try:
        mvs.http_json_request(f"{vla_url}/health", timeout_s=0.5)
        return False
    except (urllib.error.URLError, OSError):
        return True


def run_self_test(control_steps: int = 120) -> tuple[dict[str, Any], int]:
    # 1. Start Mock VLA server and record live closed-loop rollout to temp InterventionLog
    srv, thread = mvs.start_background_server(host="127.0.0.1", port=0, chunk_size=16, dof=7)
    vla_url = srv.bound_url
    try:
        recorded = record_live_vla_rollout(vla_url, control_steps=control_steps, seed=2026)
    finally:
        mvs.stop_background_server(srv, thread)

    # 2. Prove server is completely stopped / unreachable before detached replay
    detached_confirmed = verify_server_detached(vla_url)

    # 3. Persist to temporary JSON log and reload (verifies serialization round-trip fidelity)
    with tempfile.TemporaryDirectory(prefix="actua_replay_") as tmpdir:
        log_path = Path(tmpdir) / "rollout_action_log.json"
        log_path.write_text(json.dumps(recorded, separators=(",", ":")), encoding="utf-8")
        reloaded_log = json.loads(log_path.read_text(encoding="utf-8"))

    # 4. Detached offline replay
    replayed = replay_detached(reloaded_log)
    exact_cmp = compare_rollouts(
        recorded["step_digests"],
        recorded["trajectory_sha256"],
        replayed["step_digests"],
        replayed["trajectory_sha256"],
    )

    # 5. Negative test: flip 1 ULP in a single action at control step 45 -> must detect exact step
    tamper_idx = min(45, control_steps - 1)
    tampered_log = copy.deepcopy(reloaded_log)
    orig_val = tampered_log["events"][tamper_idx]["q_target"][0]
    tampered_log["events"][tamper_idx]["q_target"][0] = math.nextafter(orig_val, math.inf)
    tampered_replay = replay_detached(tampered_log)
    neg_cmp = compare_rollouts(
        recorded["step_digests"],
        recorded["trajectory_sha256"],
        tampered_replay["step_digests"],
        tampered_replay["trajectory_sha256"],
    )
    expected_sim_step = recorded["step_digests"][tamper_idx]["sim_step"]
    neg_caught = (
        (not neg_cmp["bit_exact"])
        and neg_cmp["first_divergent_index"] == tamper_idx
        and neg_cmp["first_divergent_sim_step"] == expected_sim_step
    )

    overall_passed = detached_confirmed and exact_cmp["bit_exact"] and neg_caught
    report = {
        "tool": "verify_rollout_replay",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "control_steps": control_steps,
        "vla_calls_during_record": recorded["vla_calls"],
        "reset_action_chunk_events": recorded["reset_action_chunk_events"],
        "policy_detached_verified": detached_confirmed,
        "detached_replay": exact_cmp,
        "negative_1ulp_tamper": {
            "passed": neg_caught,
            "injected_control_step": tamper_idx,
            "expected_sim_step": expected_sim_step,
            "detected_control_step": neg_cmp["first_divergent_index"],
            "detected_sim_step": neg_cmp["first_divergent_sim_step"],
        },
        "passed": overall_passed,
    }

    print(
        f"  [{'PASS' if detached_confirmed else 'FAIL'}] Policy server detachment verified "
        f"(vla_calls={recorded['vla_calls']}, reset_action_chunk_events={recorded['reset_action_chunk_events']})"
    )
    print(
        f"  [{'PASS' if exact_cmp['bit_exact'] else 'FAIL'}] Detached offline replay: "
        f"{exact_cmp['steps_compared']}/{control_steps} steps 100% bit-exact "
        f"(trajectory_sha256={exact_cmp['recorded_trajectory_sha256'][:16]}...)"
    )
    print(
        f"  [{'PASS' if neg_caught else 'FAIL'}] Negative 1-ULP action tamper test: "
        f"caught at control_step={neg_cmp['first_divergent_index']} (sim_step={neg_cmp['first_divergent_sim_step']})"
    )
    print(f"{'PASS' if overall_passed else 'FAIL'}: Rollout replay verification self-test completed.")
    return report, (0 if overall_passed else 1)


def extract_digests_from_cli(raw_stdout: str) -> tuple[list[dict[str, Any]], str]:
    parsed = json.loads(raw_stdout)
    if "step_digests" in parsed:
        digests = parsed["step_digests"]
        traj = parsed.get("trajectory_sha256") or sha256_hex(canonical_bytes(digests))
        return digests, traj
    if "state_sha256" in parsed:
        digests = [{"sim_step": parsed.get("sim_step", 0), "state_sha256": parsed["state_sha256"]}]
        return digests, parsed["state_sha256"]
    raise ValueError("CLI JSON output must include 'step_digests' or 'state_sha256'")


def run_live_cmds(record_cmd: str, replay_cmd: str, log_path: Path, seed: int, steps: int) -> tuple[dict[str, Any], int]:
    fmt_vars = {"log": str(log_path), "seed": seed, "steps": steps}
    rec_argv = shlex.split(record_cmd.format(**fmt_vars))
    rep_argv = shlex.split(replay_cmd.format(**fmt_vars))

    p_rec = subprocess.run(rec_argv, capture_output=True, text=True, check=False)
    if p_rec.returncode != 0:
        raise RuntimeError(f"--record-cmd failed (rc={p_rec.returncode}): {p_rec.stderr.strip()}")
    rec_digests, rec_traj = extract_digests_from_cli(p_rec.stdout)

    p_rep = subprocess.run(rep_argv, capture_output=True, text=True, check=False)
    if p_rep.returncode != 0:
        raise RuntimeError(f"--replay-cmd failed (rc={p_rep.returncode}): {p_rep.stderr.strip()}")
    rep_digests, rep_traj = extract_digests_from_cli(p_rep.stdout)

    cmp_res = compare_rollouts(rec_digests, rec_traj, rep_digests, rep_traj)
    report = {
        "tool": "verify_rollout_replay",
        "mode": "live_cmd",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "log_path": str(log_path),
        "detached_replay": cmp_res,
        "passed": cmp_res["bit_exact"],
    }
    print(
        f"{'PASS' if cmp_res['bit_exact'] else 'FAIL'}: Live detached replay comparison "
        f"(steps={cmp_res['steps_compared']}, traj_sha256={cmp_res['recorded_trajectory_sha256'][:16]}...)."
    )
    return report, (0 if cmp_res["bit_exact"] else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    rep = report["detached_replay"]
    lines = [
        f"### Deterministic Detached Rollout Replay Gate — **{verdict}**",
        "",
        f"- **Mode**: `{report['mode']}`",
        f"- **Steps Verified Bit-Exact**: `{rep['steps_compared']}` (`bit_exact={rep['bit_exact']}`)",
        f"- **Recorded `trajectory_sha256`**: `{rep['recorded_trajectory_sha256']}`",
        f"- **Replayed `trajectory_sha256`**: `{rep['replayed_trajectory_sha256']}`",
    ]
    if report["mode"] == "self_test":
        neg = report["negative_1ulp_tamper"]
        lines.extend(
            [
                f"- **Policy Server Detached Verified**: `{report['policy_detached_verified']}` "
                f"(live record used `{report['vla_calls_during_record']}` VLA calls, "
                f"`{report['reset_action_chunk_events']}` `reset_action_chunk=true` handoff)",
                f"- **Negative 1-ULP Action Tamper Test**: `{'PASS' if neg['passed'] else 'FAIL'}` "
                f"(caught at control step `{neg['detected_control_step']}`, `sim_step={neg['detected_sim_step']}`)",
            ]
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify 100% bit-exact detached rollout replay for Actua Phase 2 (M2)."
    )
    parser.add_argument("--self-test", action="store_true", help="Run live Mock VLA record -> shutdown -> detached replay + 1-ULP tamper test.")
    parser.add_argument("--steps", type=int, default=120, help="Number of control steps in rollout (default: 120).")
    parser.add_argument("--seed", type=int, default=2026, help="Deterministic rollout seed (default: 2026).")
    parser.add_argument("--record-cmd", type=str, default=None, help="Live record command template supporting {log}, {seed}, {steps}.")
    parser.add_argument("--replay-cmd", type=str, default=None, help="Live detached replay command template supporting {log}, {seed}, {steps}.")
    parser.add_argument("--log-path", type=Path, default=None, help="Action log file path for live --record-cmd/--replay-cmd.")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test(control_steps=args.steps)
    elif args.record_cmd and args.replay_cmd:
        if args.log_path:
            report, rc = run_live_cmds(args.record_cmd, args.replay_cmd, args.log_path, args.seed, args.steps)
        else:
            with tempfile.TemporaryDirectory(prefix="actua_live_replay_") as tmpdir:
                report, rc = run_live_cmds(
                    args.record_cmd, args.replay_cmd, Path(tmpdir) / "action_log.json", args.seed, args.steps
                )
    else:
        print("ERROR: Specify --self-test or both --record-cmd and --replay-cmd.", file=sys.stderr)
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
