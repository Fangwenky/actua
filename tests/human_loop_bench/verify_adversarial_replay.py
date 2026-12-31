#!/usr/bin/env python3
"""Adversarial Human-in-the-Loop Replay Determinism validator for Actua Phase 3 (M3 Gate 1).

Aligned with PRD Section 1.3 (Phase 3 Gate #1), Section 4.3 (Virtual Spring-Damper
Drag Perturbation & Step-Quantized Arbitration Queue), and Section 5.1 (Event-Sourced
Deterministic Timeline):
  - Injects virtual spring-damper drag (`F = clamp(kp*(x_target - x) - kd*v, max_force_n)`)
    and directional impulse perturbations during a live closed-loop rollout.
  - Exports an `.actuabundle` ZIP archive containing scene DSL, manifest with member
    SHA-256 digests, step-aligned quantized `InterventionLog`, action stream, and
    trajectory hashes.
  - Validates `.actuabundle` archive safety (zero zip-slip/traversal paths, valid
    manifest checksums, strict integer `sim_step` alignment on all human events).
  - Replays offline strictly from the `.actuabundle` and asserts 100% bit-exact
    `state_sha256`, `trajectory_sha256`, and `0.0` L-infinity state error across
    every step!
  - Negative tests:
      1. 1-step perturbation `sim_step` index shift -> exact first divergent step caught.
      2. 1-ULP spring-force parameter tamper -> exact first divergent step caught.

Zero external dependencies (Python 3 stdlib only). Supports:
  - `--self-test`: Synthetic spring-damper drag + impulse episode -> `.actuabundle`
    export -> integrity & offline bit-exact replay + 2 negative tamper tests.
  - `--bundle <path>`: Verify an existing `.actuabundle` ZIP (or JSON) archive.
  - `--record-cmd` / `--replay-cmd`: Live SimCore M3 `actua` CLI / `actua-py` hooks.
"""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import hashlib
import io
import json
import math
import shlex
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from typing import Any

REQUIRED_BUNDLE_MEMBERS = (
    "manifest.json",
    "scene.actua",
    "intervention_log.json",
    "actions.json",
    "trajectory_hashes.json",
)

SCENARIO_C_DSL_SNIPPET = """# Actua M3 Scenario C Adversarial Perturbation Reference
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  control_rate: 50Hz
  seed: 2026
}
arm = robot("builtin://so_arm100", format="mjcf") | pose("home")
cup = box(0.08m, 0.08m, 0.10m) | mat("ceramic", mu=0.65) | mass(0.28kg)
"""


def canonical_bytes(obj: Any) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def vec_norm(v: list[float]) -> float:
    return math.sqrt(sum(c * c for c in v))


class DeterministicAdversarialPlant:
    """Pure-Python deterministic 6-DOF arm + table mug plant with spring-damper drag & impulse."""

    DOF = 6

    def __init__(self, seed: int = 2026, dt_s: float = 0.002, control_period_steps: int = 10) -> None:
        self.seed = seed
        self.dt_s = dt_s
        self.control_period_steps = control_period_steps
        self.sim_step = 0
        self.qpos = [0.0, 0.42, -0.78, 0.0, 0.36, 0.0]
        self.qvel = [0.0] * self.DOF
        self.gripper = 1.0
        self.cup_pos = [0.12, -0.06, 0.805]
        self.cup_vel = [0.0, 0.0, 0.0]
        self.cup_mass = 0.28
        self.table_z = 0.805
        self.control_state = "POLICY_AUTONOMOUS"
        self.grasped = False

    def ee_pos(self) -> list[float]:
        j0, j1, j2, _j3, j4, _j5 = self.qpos
        reach = 0.34 + 0.28 * math.cos(j1) + 0.24 * math.cos(j1 + j2)
        z = 0.75 + 0.28 + 0.28 * math.sin(j1) + 0.24 * math.sin(j1 + j2) + 0.05 * math.sin(j4)
        return [-0.30 + reach * math.cos(j0), reach * math.sin(j0), max(0.76, z)]

    def _compute_spring_damper_force(self, ev: dict[str, Any]) -> list[float]:
        """PRD §4.3 virtual spring-damper drag applicator: F = clamp(kp*(x_t - x) - kd*v, max_f)."""
        p = ev["payload"]
        target = p["target_pos"]
        kp = float(p["kp"])
        kd = float(p["kd"])
        max_f = float(p["max_force_n"])
        raw = [
            kp * (float(target[k]) - self.cup_pos[k]) - kd * self.cup_vel[k]
            for k in range(3)
        ]
        mag = vec_norm(raw)
        if mag > max_f and mag > 0.0:
            scale = max_f / mag
            raw = [c * scale for c in raw]
        return raw

    def step_physics(
        self,
        q_target: list[float],
        gripper_target: float,
        step_interventions: list[dict[str, Any]],
    ) -> dict[str, Any]:
        """Advance exactly 1 physics step (`dt_s`) applying step-quantized interventions."""
        self.sim_step += 1

        kp_arm = 80.0
        kd_arm = 8.0
        max_torque = 12.0

        for i in range(self.DOF):
            tau = clamp(kp_arm * (q_target[i] - self.qpos[i]) - kd_arm * self.qvel[i], -max_torque, max_torque)
            self.qvel[i] += (tau - 0.45 * self.qvel[i]) * self.dt_s
            self.qpos[i] += self.qvel[i] * self.dt_s

        self.gripper += clamp(gripper_target - self.gripper, -0.05, 0.05)

        ext_force = [0.0, 0.0, 0.0]
        ext_impulse = [0.0, 0.0, 0.0]
        under_perturb = False

        for ev in step_interventions:
            kind = ev["kind"]
            if kind == "drag_perturb":
                under_perturb = True
                f_drag = self._compute_spring_damper_force(ev)
                for k in range(3):
                    ext_force[k] += f_drag[k]
            elif kind == "apply_impulse":
                under_perturb = True
                imp = ev["payload"]["impulse_ns"]
                for k in range(3):
                    ext_impulse[k] += float(imp[k])

        self.control_state = "POLICY_UNDER_PERTURBATION" if under_perturb else "POLICY_AUTONOMOUS"

        ee = self.ee_pos()
        dist = vec_norm([ee[k] - self.cup_pos[k] for k in range(3)])
        if self.gripper < 0.25 and dist < 0.11 and not under_perturb:
            self.grasped = True
        elif self.gripper > 0.65 or vec_norm(ext_impulse) > 0.05:
            self.grasped = False

        if self.grasped:
            self.cup_pos = [ee[0], ee[1], max(self.table_z, ee[2] - 0.015)]
            self.cup_vel = [0.0, 0.0, 0.0]
        else:
            # Apply impulse instantaneously at step boundary, then semi-implicit Euler
            for k in range(3):
                self.cup_vel[k] += ext_impulse[k] / self.cup_mass
            ax = (ext_force[0] - 1.85 * self.cup_vel[0]) / self.cup_mass
            ay = (ext_force[1] - 1.85 * self.cup_vel[1]) / self.cup_mass
            az = (ext_force[2] - 9.81 * self.cup_mass) / self.cup_mass
            self.cup_vel[0] += ax * self.dt_s
            self.cup_vel[1] += ay * self.dt_s
            self.cup_vel[2] += az * self.dt_s
            self.cup_pos[0] += self.cup_vel[0] * self.dt_s
            self.cup_pos[1] += self.cup_vel[1] * self.dt_s
            self.cup_pos[2] += self.cup_vel[2] * self.dt_s
            if self.cup_pos[2] < self.table_z:
                self.cup_pos[2] = self.table_z
                if self.cup_vel[2] < 0.0:
                    self.cup_vel[2] = 0.0

        return self.state_record()

    def state_vec(self) -> list[float]:
        return list(self.qpos) + list(self.qvel) + [self.gripper] + list(self.cup_pos) + list(self.cup_vel)

    def state_record(self) -> dict[str, Any]:
        core = {
            "sim_step": self.sim_step,
            "control_state": self.control_state,
            "qpos": list(self.qpos),
            "qvel": list(self.qvel),
            "gripper": self.gripper,
            "cup_pos": list(self.cup_pos),
            "cup_vel": list(self.cup_vel),
            "grasped": self.grasped,
        }
        return {
            "sim_step": self.sim_step,
            "control_state": self.control_state,
            "state_sha256": sha256_hex(canonical_bytes(core)),
            "state_vec": self.state_vec(),
        }


def closed_loop_policy(cup_pos: list[float], control_step: int) -> tuple[list[float], float]:
    """Deterministic closed-loop reaching/grasping policy that reacts to perturbed cup pose."""
    dx = cup_pos[0] + 0.30
    dy = cup_pos[1]
    yaw = clamp(math.atan2(dy, max(0.05, dx)), -1.2, 1.2)
    phase = clamp(control_step / 90.0, 0.0, 1.0)
    j1 = 0.42 - 0.55 * phase
    j2 = -0.78 + 0.35 * phase
    j3 = 0.12 * math.sin(0.08 * control_step)
    j4 = 0.36 - 0.20 * phase
    j5 = 0.05 * yaw
    gripper = 1.0 if control_step < 75 else 0.15
    return [yaw, j1, j2, j3, j4, j5], gripper


def record_adversarial_episode(
    *,
    control_steps: int = 100,
    seed: int = 2026,
    dt_s: float = 0.002,
    control_period_steps: int = 10,
) -> dict[str, Any]:
    """Run online closed-loop episode with virtual spring-damper drag + impulse perturbations."""
    plant = DeterministicAdversarialPlant(seed=seed, dt_s=dt_s, control_period_steps=control_period_steps)
    total_sim_steps = control_steps * control_period_steps

    # Build step-aligned human perturbation schedule (quantized strictly to integer sim_step)
    interventions: list[dict[str, Any]] = []
    event_id = 1
    drag_start = min(300, max(20, total_sim_steps // 4))
    drag_end = min(drag_start + 80, total_sim_steps - 20)
    for s in range(drag_start, drag_end):
        u = (s - drag_start) / float(max(1, drag_end - drag_start - 1))
        interventions.append(
            {
                "event_id": f"evt_{event_id:04d}",
                "sim_step": s,
                "actor": "human:web_viewport",
                "kind": "drag_perturb",
                "entity": "cup",
                "payload": {
                    "target_pos": [0.12 + 0.075 * u, -0.06 + 0.045 * u, 0.805],
                    "kp": 38.0,
                    "kd": 4.2,
                    "max_force_n": 6.0,
                },
            }
        )
        event_id += 1

    impulse_step = min(drag_end + 45, total_sim_steps - 5)
    interventions.append(
        {
            "event_id": f"evt_{event_id:04d}",
            "sim_step": impulse_step,
            "actor": "human:web_viewport",
            "kind": "apply_impulse",
            "entity": "cup",
            "payload": {
                "impulse_ns": [-0.045, 0.065, 0.0],
            },
        }
    )

    by_step: dict[int, list[dict[str, Any]]] = {}
    for ev in interventions:
        by_step.setdefault(int(ev["sim_step"]), []).append(ev)

    actions: list[dict[str, Any]] = []
    step_digests: list[dict[str, Any]] = []

    for c_step in range(control_steps):
        q_target, grip_target = closed_loop_policy(plant.cup_pos, c_step)
        actions.append(
            {
                "control_step": c_step,
                "sim_step_start": plant.sim_step + 1,
                "q_target": q_target,
                "gripper_target": grip_target,
            }
        )
        for _ in range(control_period_steps):
            next_sim_step = plant.sim_step + 1
            rec = plant.step_physics(q_target, grip_target, by_step.get(next_sim_step, []))
            step_digests.append(rec)

    compact_hashes = [
        {"sim_step": r["sim_step"], "state_sha256": r["state_sha256"]}
        for r in step_digests
    ]
    trajectory_sha256 = sha256_hex(canonical_bytes(compact_hashes))

    return {
        "seed": seed,
        "dt_s": dt_s,
        "control_period_steps": control_period_steps,
        "control_steps": control_steps,
        "total_sim_steps": total_sim_steps,
        "drag_step_range": [drag_start, drag_end - 1],
        "impulse_step": impulse_step,
        "scene_dsl": SCENARIO_C_DSL_SNIPPET,
        "intervention_log": interventions,
        "actions": actions,
        "step_digests": step_digests,
        "trajectory_sha256": trajectory_sha256,
    }


def write_actuabundle(bundle_path: Path, episode: dict[str, Any]) -> dict[str, Any]:
    """Write a deterministic `.actuabundle` ZIP archive with SHA-256 member checksums."""
    members: dict[str, bytes] = {
        "scene.actua": episode["scene_dsl"].encode("utf-8"),
        "intervention_log.json": canonical_bytes(
            {
                "schema_version": 1,
                "events": episode["intervention_log"],
            }
        ),
        "actions.json": canonical_bytes(
            {
                "schema_version": 1,
                "control_period_steps": episode["control_period_steps"],
                "actions": episode["actions"],
            }
        ),
        "trajectory_hashes.json": canonical_bytes(
            {
                "schema_version": 1,
                "trajectory_sha256": episode["trajectory_sha256"],
                "step_digests": episode["step_digests"],
            }
        ),
    }

    manifest = {
        "format": "actuabundle",
        "format_version": "1.0",
        "seed": episode["seed"],
        "dt_s": episode["dt_s"],
        "control_period_steps": episode["control_period_steps"],
        "control_steps": episode["control_steps"],
        "total_sim_steps": episode["total_sim_steps"],
        "platform_provenance": "python-stdlib-ref-m3",
        "kernel_abi_hash": sha256_hex(b"actua-m3-adversarial-ref-v1"),
        "files": {name: sha256_hex(data) for name, data in sorted(members.items())},
    }
    members["manifest.json"] = canonical_bytes(manifest)

    bundle_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(bundle_path, mode="w", compression=zipfile.ZIP_DEFLATED) as zf:
        for name in sorted(members.keys()):
            info = zipfile.ZipInfo(filename=name, date_time=(2026, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(info, members[name])

    return manifest


def validate_and_load_bundle(bundle_path: Path) -> tuple[dict[str, Any], list[str]]:
    """Verify `.actuabundle` ZIP (or JSON) archive integrity, zip-slip safety, and step quantization."""
    errors: list[str] = []
    loaded: dict[str, Any] = {"bundle_path": str(bundle_path), "format": None}

    if not bundle_path.exists():
        return loaded, [f"Bundle file does not exist: {bundle_path}"]

    raw = bundle_path.read_bytes()
    if zipfile.is_zipfile(io.BytesIO(raw)):
        loaded["format"] = "zip"
        with zipfile.ZipFile(io.BytesIO(raw), mode="r") as zf:
            names = zf.namelist()
            for name in names:
                p = Path(name)
                if name.startswith("/") or name.startswith("\\") or ".." in p.parts:
                    errors.append(f"Unsafe archive entry path (zip-slip): {name!r}")

            for req in REQUIRED_BUNDLE_MEMBERS:
                if req not in names:
                    errors.append(f"Missing required .actuabundle member: {req}")

            if errors:
                return loaded, errors

            manifest = json.loads(zf.read("manifest.json").decode("utf-8"))
            loaded["manifest"] = manifest

            file_hashes = manifest.get("files", {})
            if not isinstance(file_hashes, dict) or not file_hashes:
                errors.append("manifest.json missing non-empty 'files' SHA-256 table")
            else:
                for fname, expected_sha in file_hashes.items():
                    if fname not in names:
                        errors.append(f"Manifest references missing member: {fname}")
                        continue
                    actual_sha = sha256_hex(zf.read(fname))
                    if actual_sha != expected_sha:
                        errors.append(
                            f"Member SHA-256 mismatch for {fname}: expected {expected_sha}, got {actual_sha}"
                        )

            loaded["scene_dsl"] = zf.read("scene.actua").decode("utf-8")
            loaded["intervention_log"] = json.loads(zf.read("intervention_log.json").decode("utf-8"))
            loaded["actions"] = json.loads(zf.read("actions.json").decode("utf-8"))
            loaded["trajectory_hashes"] = json.loads(zf.read("trajectory_hashes.json").decode("utf-8"))
    else:
        # Support JSON-serialized bundle representation as fallback for live tooling
        loaded["format"] = "json"
        try:
            doc = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            return loaded, [f"Bundle is neither a valid ZIP nor valid JSON: {exc}"]
        loaded["manifest"] = doc.get("manifest", doc)
        loaded["scene_dsl"] = doc.get("scene_dsl", "")
        loaded["intervention_log"] = {"events": doc.get("intervention_log", doc.get("events", []))}
        loaded["actions"] = {"actions": doc.get("actions", [])}
        loaded["trajectory_hashes"] = {
            "step_digests": doc.get("step_digests", []),
            "trajectory_sha256": doc.get("trajectory_sha256", ""),
        }

    # Validate strict integer sim_step quantization on all human interventions
    events = loaded.get("intervention_log", {}).get("events", [])
    if not isinstance(events, list):
        errors.append("intervention_log.events must be a list")
    else:
        prev_step = -1
        for idx, ev in enumerate(events):
            step_val = ev.get("sim_step", ev.get("step"))
            if isinstance(step_val, bool) or not isinstance(step_val, int) or step_val < 0:
                errors.append(f"Intervention[{idx}] has non-integer or negative sim_step: {step_val!r}")
                continue
            if step_val < prev_step:
                errors.append(f"Intervention[{idx}] sim_step {step_val} is out of monotonic order (< {prev_step})")
            prev_step = step_val
            if not ev.get("kind"):
                errors.append(f"Intervention[{idx}] missing 'kind'")
            if not ev.get("entity"):
                errors.append(f"Intervention[{idx}] missing 'entity'")

    return loaded, errors


def replay_from_bundle(loaded_bundle: dict[str, Any]) -> dict[str, Any]:
    """Deterministically replay episode strictly from loaded `.actuabundle` contents."""
    manifest = loaded_bundle["manifest"]
    plant = DeterministicAdversarialPlant(
        seed=int(manifest["seed"]),
        dt_s=float(manifest["dt_s"]),
        control_period_steps=int(manifest["control_period_steps"]),
    )
    events = loaded_bundle["intervention_log"]["events"]
    actions = loaded_bundle["actions"]["actions"]

    by_step: dict[int, list[dict[str, Any]]] = {}
    for ev in events:
        by_step.setdefault(int(ev["sim_step"]), []).append(ev)

    step_digests: list[dict[str, Any]] = []
    for act in actions:
        q_target = act["q_target"]
        grip_target = float(act["gripper_target"])
        for _ in range(plant.control_period_steps):
            next_sim_step = plant.sim_step + 1
            rec = plant.step_physics(q_target, grip_target, by_step.get(next_sim_step, []))
            step_digests.append(rec)

    compact_hashes = [
        {"sim_step": r["sim_step"], "state_sha256": r["state_sha256"]}
        for r in step_digests
    ]
    return {
        "step_digests": step_digests,
        "trajectory_sha256": sha256_hex(canonical_bytes(compact_hashes)),
    }


def compare_trajectories(
    recorded_digests: list[dict[str, Any]],
    recorded_traj_sha: str,
    replayed_digests: list[dict[str, Any]],
    replayed_traj_sha: str,
) -> dict[str, Any]:
    if len(recorded_digests) != len(replayed_digests):
        return {
            "bit_exact": False,
            "steps_compared": min(len(recorded_digests), len(replayed_digests)),
            "first_divergent_sim_step": min(len(recorded_digests), len(replayed_digests)) + 1,
            "max_linf_error": math.inf,
            "reason": f"step_count_mismatch ({len(recorded_digests)} vs {len(replayed_digests)})",
            "recorded_trajectory_sha256": recorded_traj_sha,
            "replayed_trajectory_sha256": replayed_traj_sha,
        }

    max_linf = 0.0
    first_div_step: int | None = None
    reason: str | None = None

    for rec, rep in zip(recorded_digests, replayed_digests):
        rec_vec = rec.get("state_vec")
        rep_vec = rep.get("state_vec")
        if isinstance(rec_vec, list) and isinstance(rep_vec, list) and len(rec_vec) == len(rep_vec):
            step_err = max((abs(float(a) - float(b)) for a, b in zip(rec_vec, rep_vec)), default=0.0)
            if step_err > max_linf:
                max_linf = step_err

        if first_div_step is None and (
            rec.get("state_sha256") != rep.get("state_sha256")
            or rec.get("sim_step") != rep.get("sim_step")
        ):
            first_div_step = int(rec.get("sim_step", 0))
            reason = "state_sha256_mismatch"

    bit_exact = (first_div_step is None) and (recorded_traj_sha == replayed_traj_sha) and (max_linf == 0.0)
    if not bit_exact and reason is None:
        reason = "trajectory_sha256_mismatch" if recorded_traj_sha != replayed_traj_sha else "nonzero_linf_error"

    return {
        "bit_exact": bit_exact,
        "steps_compared": len(recorded_digests),
        "first_divergent_sim_step": first_div_step,
        "max_linf_error": max_linf,
        "reason": reason,
        "recorded_trajectory_sha256": recorded_traj_sha,
        "replayed_trajectory_sha256": replayed_traj_sha,
    }


def run_self_test(control_steps: int = 100, seed: int = 2026) -> tuple[dict[str, Any], int]:
    episode = record_adversarial_episode(control_steps=control_steps, seed=seed)

    with tempfile.TemporaryDirectory(prefix="actua_m3_bundle_") as tmpdir:
        bundle_path = Path(tmpdir) / "adversarial_episode.actuabundle"
        write_actuabundle(bundle_path, episode)
        bundle_bytes = bundle_path.stat().st_size

        loaded, bundle_errors = validate_and_load_bundle(bundle_path)
        integrity_ok = len(bundle_errors) == 0

        replayed = replay_from_bundle(loaded)
        pos_cmp = compare_trajectories(
            loaded["trajectory_hashes"]["step_digests"],
            loaded["trajectory_hashes"]["trajectory_sha256"],
            replayed["step_digests"],
            replayed["trajectory_sha256"],
        )

        # Negative test 1: shift first drag perturbation sim_step by +1
        shift_bundle = copy.deepcopy(loaded)
        orig_drag_step = int(shift_bundle["intervention_log"]["events"][0]["sim_step"])
        shift_bundle["intervention_log"]["events"][0]["sim_step"] = orig_drag_step + 1
        shift_replay = replay_from_bundle(shift_bundle)
        shift_cmp = compare_trajectories(
            loaded["trajectory_hashes"]["step_digests"],
            loaded["trajectory_hashes"]["trajectory_sha256"],
            shift_replay["step_digests"],
            shift_replay["trajectory_sha256"],
        )
        neg_shift_caught = (
            (not shift_cmp["bit_exact"])
            and shift_cmp["first_divergent_sim_step"] == orig_drag_step
        )

        # Negative test 2: 1-ULP tamper on spring-damper kp at a later drag step
        ulp_bundle = copy.deepcopy(loaded)
        target_ev_idx = min(25, len(ulp_bundle["intervention_log"]["events"]) - 2)
        target_ev = ulp_bundle["intervention_log"]["events"][target_ev_idx]
        ulp_expected_step = int(target_ev["sim_step"])
        target_ev["payload"]["kp"] = math.nextafter(float(target_ev["payload"]["kp"]), math.inf)
        ulp_replay = replay_from_bundle(ulp_bundle)
        ulp_cmp = compare_trajectories(
            loaded["trajectory_hashes"]["step_digests"],
            loaded["trajectory_hashes"]["trajectory_sha256"],
            ulp_replay["step_digests"],
            ulp_replay["trajectory_sha256"],
        )
        neg_ulp_caught = (
            (not ulp_cmp["bit_exact"])
            and ulp_cmp["first_divergent_sim_step"] == ulp_expected_step
        )

    overall_passed = integrity_ok and pos_cmp["bit_exact"] and neg_shift_caught and neg_ulp_caught
    report = {
        "tool": "verify_adversarial_replay",
        "gate": "M3 Gate 1 (Adversarial Human-in-the-Loop Determinism)",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "seed": seed,
        "total_sim_steps": episode["total_sim_steps"],
        "intervention_events": len(episode["intervention_log"]),
        "drag_step_range": episode["drag_step_range"],
        "impulse_step": episode["impulse_step"],
        "bundle_size_bytes": bundle_bytes,
        "bundle_integrity_ok": integrity_ok,
        "bundle_errors": bundle_errors,
        "positive_replay": pos_cmp,
        "negative_step_shift": {
            "passed": neg_shift_caught,
            "expected_divergent_sim_step": orig_drag_step,
            "detected_divergent_sim_step": shift_cmp["first_divergent_sim_step"],
            "max_linf_error": shift_cmp["max_linf_error"],
        },
        "negative_1ulp_spring_tamper": {
            "passed": neg_ulp_caught,
            "expected_divergent_sim_step": ulp_expected_step,
            "detected_divergent_sim_step": ulp_cmp["first_divergent_sim_step"],
            "max_linf_error": ulp_cmp["max_linf_error"],
        },
        "passed": overall_passed,
    }

    print(
        f"  [{'PASS' if integrity_ok else 'FAIL'}] .actuabundle integrity & step-quantization "
        f"({bundle_bytes} B, {len(episode['intervention_log'])} events)"
    )
    print(
        f"  [{'PASS' if pos_cmp['bit_exact'] else 'FAIL'}] Offline .actuabundle replay: "
        f"{pos_cmp['steps_compared']}/{episode['total_sim_steps']} steps 100% bit-exact, "
        f"max L-inf error={pos_cmp['max_linf_error']:.1f} "
        f"(traj_sha256={pos_cmp['recorded_trajectory_sha256'][:16]}...)"
    )
    print(
        f"  [{'PASS' if neg_shift_caught else 'FAIL'}] Negative 1-step perturbation shift: "
        f"caught at sim_step={shift_cmp['first_divergent_sim_step']} (expected {orig_drag_step})"
    )
    print(
        f"  [{'PASS' if neg_ulp_caught else 'FAIL'}] Negative 1-ULP spring-force tamper: "
        f"caught at sim_step={ulp_cmp['first_divergent_sim_step']} (expected {ulp_expected_step})"
    )
    print(f"{'PASS' if overall_passed else 'FAIL'}: Adversarial replay determinism self-test completed.")
    return report, (0 if overall_passed else 1)


def extract_digests_from_cli(raw_stdout: str) -> tuple[list[dict[str, Any]], str]:
    parsed = json.loads(raw_stdout)
    if "step_digests" in parsed:
        digests = parsed["step_digests"]
        traj = parsed.get("trajectory_sha256") or sha256_hex(
            canonical_bytes([{"sim_step": r["sim_step"], "state_sha256": r["state_sha256"]} for r in digests])
        )
        return digests, traj
    if "state_sha256" in parsed:
        digests = [{"sim_step": parsed.get("sim_step", 0), "state_sha256": parsed["state_sha256"]}]
        return digests, parsed["state_sha256"]
    raise ValueError("CLI JSON output must include 'step_digests' or 'state_sha256'")


def run_live_mode(
    *,
    bundle_path: Path | None,
    record_cmd: str | None,
    replay_cmd: str | None,
    seed: int,
    steps: int,
) -> tuple[dict[str, Any], int]:
    with tempfile.TemporaryDirectory(prefix="actua_live_m3_bundle_") as tmpdir:
        active_bundle = bundle_path or (Path(tmpdir) / "live_adversarial.actuabundle")
        fmt_vars = {"bundle": str(active_bundle), "seed": seed, "steps": steps}

        rec_digests: list[dict[str, Any]] | None = None
        rec_traj: str | None = None

        if record_cmd:
            p_rec = subprocess.run(shlex.split(record_cmd.format(**fmt_vars)), capture_output=True, text=True, check=False)
            if p_rec.returncode != 0:
                raise RuntimeError(f"--record-cmd failed (rc={p_rec.returncode}): {p_rec.stderr.strip()}")
            if p_rec.stdout.strip():
                rec_digests, rec_traj = extract_digests_from_cli(p_rec.stdout)

        loaded, bundle_errors = validate_and_load_bundle(active_bundle)
        integrity_ok = len(bundle_errors) == 0

        if rec_digests is None:
            th = loaded.get("trajectory_hashes", {})
            rec_digests = th.get("step_digests", [])
            rec_traj = th.get("trajectory_sha256", "")

        cmp_res: dict[str, Any] | None = None
        if replay_cmd:
            p_rep = subprocess.run(shlex.split(replay_cmd.format(**fmt_vars)), capture_output=True, text=True, check=False)
            if p_rep.returncode != 0:
                raise RuntimeError(f"--replay-cmd failed (rc={p_rep.returncode}): {p_rep.stderr.strip()}")
            rep_digests, rep_traj = extract_digests_from_cli(p_rep.stdout)
            cmp_res = compare_trajectories(rec_digests or [], rec_traj or "", rep_digests, rep_traj)

        passed = integrity_ok and (cmp_res["bit_exact"] if cmp_res is not None else True)
        report = {
            "tool": "verify_adversarial_replay",
            "gate": "M3 Gate 1 (Adversarial Human-in-the-Loop Determinism)",
            "mode": "live",
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "bundle_path": str(active_bundle),
            "bundle_integrity_ok": integrity_ok,
            "bundle_errors": bundle_errors,
            "intervention_events": len(loaded.get("intervention_log", {}).get("events", [])),
            "positive_replay": cmp_res,
            "passed": passed,
        }
        print(
            f"{'PASS' if passed else 'FAIL'}: Live .actuabundle verification "
            f"(integrity_ok={integrity_ok}, events={report['intervention_events']})."
        )
        return report, (0 if passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [
        f"### M3 Gate 1 — Adversarial `.actuabundle` Replay Determinism — **{verdict}**",
        "",
        f"- **Mode**: `{report['mode']}`",
        f"- **Bundle Integrity & Step-Quantization**: `{'PASS' if report['bundle_integrity_ok'] else 'FAIL'}` "
        f"(`{report['intervention_events']}` quantized events)",
    ]
    pos = report.get("positive_replay")
    if pos:
        lines.extend(
            [
                f"- **Offline Replay Bit-Exact**: `{pos['bit_exact']}` "
                f"(`{pos['steps_compared']}` steps, max L-inf error=`{pos['max_linf_error']}`)",
                f"- **`trajectory_sha256`**: `{pos['recorded_trajectory_sha256']}`",
            ]
        )
    if report["mode"] == "self_test":
        s_neg = report["negative_step_shift"]
        u_neg = report["negative_1ulp_spring_tamper"]
        lines.extend(
            [
                f"- **Negative 1-Step Perturbation Shift**: `{'PASS' if s_neg['passed'] else 'FAIL'}` "
                f"(caught at `sim_step={s_neg['detected_divergent_sim_step']}`)",
                f"- **Negative 1-ULP Spring-Force Tamper**: `{'PASS' if u_neg['passed'] else 'FAIL'}` "
                f"(caught at `sim_step={u_neg['detected_divergent_sim_step']}`)",
            ]
        )
    if report.get("bundle_errors"):
        lines.append("- **Errors**:")
        for err in report["bundle_errors"]:
            lines.append(f"  - {err}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify M3 Gate 1: 100% bit-exact adversarial perturbation .actuabundle offline replay."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run synthetic spring-damper drag + impulse episode, .actuabundle export/replay, and 2 negative tamper tests.",
    )
    parser.add_argument("--bundle", type=Path, default=None, help="Path to an existing .actuabundle ZIP or JSON archive.")
    parser.add_argument(
        "--record-cmd",
        type=str,
        default=None,
        help="Live record command template supporting {bundle}, {seed}, {steps}.",
    )
    parser.add_argument(
        "--replay-cmd",
        type=str,
        default=None,
        help="Live offline replay command template supporting {bundle}, {seed}, {steps}.",
    )
    parser.add_argument("--steps", type=int, default=100, help="Control steps for self-test / live templates (default: 100).")
    parser.add_argument("--seed", type=int, default=2026, help="Deterministic seed (default: 2026).")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test(control_steps=args.steps, seed=args.seed)
    elif args.bundle or args.record_cmd or args.replay_cmd:
        report, rc = run_live_mode(
            bundle_path=args.bundle,
            record_cmd=args.record_cmd,
            replay_cmd=args.replay_cmd,
            seed=args.seed,
            steps=args.steps,
        )
    else:
        print("ERROR: Specify --self-test, --bundle <path>, or --record-cmd/--replay-cmd.", file=sys.stderr)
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
