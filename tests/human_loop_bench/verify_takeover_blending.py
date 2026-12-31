#!/usr/bin/env python3
"""Zero-Jump Takeover & Smooth Handoff Blending validator for Actua Phase 3 (M3 Gate 2).

Aligned with docs/alignment.md (`HANDOFF_BLENDING` default 200ms, configurable 100-500ms,
mandatory `reset_action_chunk=true`) and PRD Section 1.3 (Phase 3 Gate #2) & Section 4.3
(7-State Arbitration State Machine):
  - Validates the required takeover & handoff arbitration sequence:
      POLICY_AUTONOMOUS -> HUMAN_TAKEOVER -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS
  - Enforces 3 explicit hard sub-gates:
      1. Velocity / acceleration continuity (zero NaN/Inf, adjacent-step `max |Δqvel|`
         and `max |qacc|` strictly within configured thresholds across all transitions).
      2. Shadow Observe during `HUMAN_TAKEOVER` (external policy continues receiving
         observations tagged `HUMAN_TAKEOVER`, while 0 stale policy actions are applied).
      3. Mandatory `reset_action_chunk=true` flush on takeover/handoff, 100% replacement
         of stale pre-takeover Action Chunk IDs with a freshly anchored chunk, and
         `blend_duration_ms` strictly within `[100.0, 500.0]` ms (default `200.0 ms`).
  - `--self-test` includes:
      - Positive smooth 6-DOF arm trace (`dt = 2ms`, 200ms cosine smoothstep handoff).
      - Negative test 1: omits `reset_action_chunk=true` and reuses stale pre-takeover chunk.
      - Negative test 2: injects a step-jump discontinuity (`Δqvel` / `qacc` spike) at
        the handoff boundary, catching the exact step and joint index.

Zero external dependencies (Python 3 stdlib only). Supports:
  - `--self-test`
  - `--trace <path>` (validate a recorded trace JSON)
  - `--run-cmd "<cmd>"` (run live SimCore M3 trace producer supporting `{trace}`)
"""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import json
import math
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

VALID_ARBITER_STATES = frozenset(
    {
        "IDLE",
        "POLICY_AUTONOMOUS",
        "POLICY_UNDER_PERTURBATION",
        "HUMAN_PAUSED_EDIT",
        "HUMAN_TAKEOVER",
        "HANDOFF_BLENDING",
        "FAULT_ESTOP",
    }
)

REQUIRED_TRANSITION_SEQUENCE = (
    "POLICY_AUTONOMOUS",
    "HUMAN_TAKEOVER",
    "HANDOFF_BLENDING",
    "POLICY_AUTONOMOUS",
)


def is_finite_list(vals: list[Any]) -> bool:
    return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x)) for x in vals)


def simulate_smooth_takeover_trace(
    *,
    dt_s: float = 0.002,
    control_period_steps: int = 10,
    blend_duration_ms: float = 200.0,
    dof: int = 6,
) -> dict[str, Any]:
    """Generate a physically smooth 6-DOF arm takeover + 200ms cosine handoff trace."""
    blend_steps = max(1, int(round((blend_duration_ms / 1000.0) / dt_s)))
    # Phases in physics steps (dt = 2ms):
    #   [0..199]:   POLICY_AUTONOMOUS (0.40s)
    #   [200..399]: HUMAN_TAKEOVER    (0.40s)
    #   [400..400+blend_steps-1]: HANDOFF_BLENDING (default 200ms = 100 steps)
    #   [500..699]: POLICY_AUTONOMOUS (0.40s)
    takeover_start = 200
    handoff_start = 400
    resume_start = handoff_start + blend_steps
    total_steps = resume_start + 200

    qpos = [0.0, 0.35, -0.70, 0.05, 0.30, 0.0]
    qvel = [0.0] * dof
    qacc = [0.0] * dof
    q_handoff_anchor = list(qpos)
    q_human_start = list(qpos)

    kp = 55.0
    kd = 15.0  # critically damped-like smooth PD gains for 6-DOF arm
    max_acc = 28.0

    ctrl_events: list[dict[str, Any]] = []
    steps: list[dict[str, Any]] = []

    pre_chunk_id = "chunk_pre_001"
    post_chunk_id = "chunk_post_002"

    for s in range(total_steps):
        t_s = s * dt_s
        is_control_tick = (s % control_period_steps) == 0

        if s < takeover_start:
            state = "POLICY_AUTONOMOUS"
            actor = "policy:vla"
            applied_chunk_id: str | None = pre_chunk_id
            policy_obs_delivered = is_control_tick
            policy_cmd_discarded = False
            # Smooth policy trajectory
            q_cmd = [
                0.25 * math.sin(1.2 * t_s),
                0.35 + 0.15 * math.sin(1.0 * t_s),
                -0.70 + 0.18 * math.cos(1.0 * t_s) - 0.18,
                0.05 + 0.10 * math.sin(1.4 * t_s),
                0.30 - 0.10 * math.sin(0.9 * t_s),
                0.08 * math.sin(1.1 * t_s),
            ]
        elif s < handoff_start:
            state = "HUMAN_TAKEOVER"
            actor = "human:teleop_ik"
            applied_chunk_id = None
            policy_obs_delivered = is_control_tick  # Shadow Observe active!
            policy_cmd_discarded = is_control_tick  # Stale policy commands dropped!
            if s == takeover_start:
                q_human_start = list(qpos)
                ctrl_events.append(
                    {
                        "sim_step": s,
                        "event_kind": "CONTROL_STATE_CHANGE",
                        "prev_state": "POLICY_AUTONOMOUS",
                        "new_state": "HUMAN_TAKEOVER",
                        "reset_action_chunk": True,
                        "current_qpos": list(qpos),
                    }
                )
            u = (s - takeover_start) / float(max(1, handoff_start - takeover_start - 1))
            # Smooth C1 cubic ease for human corrective teleop motion
            ease = 3.0 * u * u - 2.0 * u * u * u
            human_delta = [0.22, -0.14, 0.18, -0.08, 0.12, -0.06]
            q_cmd = [q_human_start[i] + human_delta[i] * ease for i in range(dof)]
            if s == handoff_start - 1:
                q_handoff_anchor = list(qpos)
        elif s < resume_start:
            state = "HANDOFF_BLENDING"
            actor = "arbiter:handoff_blend"
            applied_chunk_id = post_chunk_id
            policy_obs_delivered = is_control_tick
            policy_cmd_discarded = False
            if s == handoff_start:
                q_handoff_anchor = list(qpos)
                ctrl_events.append(
                    {
                        "sim_step": s,
                        "event_kind": "HANDOFF_READY",
                        "prev_state": "HUMAN_TAKEOVER",
                        "new_state": "HANDOFF_BLENDING",
                        "reset_action_chunk": True,
                        "blend_duration_ms": blend_duration_ms,
                        "current_qpos": list(q_handoff_anchor),
                        "fresh_chunk_id": post_chunk_id,
                    }
                )
            u = (s - handoff_start + 1) / float(blend_steps)
            # Cosine smoothstep blend: zero slope at u=0 and u=1
            alpha = 0.5 * (1.0 - math.cos(math.pi * u))
            dt_rel = (s - handoff_start) * dt_s
            # Fresh policy chunk anchored at q_handoff_anchor
            q_policy_fresh = [
                q_handoff_anchor[i] + 0.16 * math.sin(1.1 * dt_rel + 0.25 * i)
                for i in range(dof)
            ]
            q_cmd = [(1.0 - alpha) * q_handoff_anchor[i] + alpha * q_policy_fresh[i] for i in range(dof)]
        else:
            state = "POLICY_AUTONOMOUS"
            actor = "policy:vla"
            applied_chunk_id = post_chunk_id
            policy_obs_delivered = is_control_tick
            policy_cmd_discarded = False
            if s == resume_start:
                ctrl_events.append(
                    {
                        "sim_step": s,
                        "event_kind": "HANDOFF_COMPLETE",
                        "prev_state": "HANDOFF_BLENDING",
                        "new_state": "POLICY_AUTONOMOUS",
                        "reset_action_chunk": False,
                        "current_qpos": list(qpos),
                    }
                )
            dt_rel = (s - handoff_start) * dt_s
            q_cmd = [
                q_handoff_anchor[i] + 0.16 * math.sin(1.1 * dt_rel + 0.25 * i)
                for i in range(dof)
            ]

        prev_qvel = list(qvel)
        for i in range(dof):
            acc = kp * (q_cmd[i] - qpos[i]) - kd * qvel[i]
            acc = max(-max_acc, min(max_acc, acc))
            qacc[i] = acc
            qvel[i] = prev_qvel[i] + acc * dt_s
            qpos[i] = qpos[i] + qvel[i] * dt_s

        steps.append(
            {
                "sim_step": s,
                "time_s": round(t_s, 6),
                "control_state": state,
                "active_actor": actor,
                "qpos": list(qpos),
                "qvel": list(qvel),
                "qacc": list(qacc),
                "q_cmd": list(q_cmd),
                "applied_chunk_id": applied_chunk_id,
                "policy_obs_delivered": policy_obs_delivered,
                "policy_cmd_discarded": policy_cmd_discarded,
            }
        )

    return {
        "schema_version": 1,
        "dt_s": dt_s,
        "control_period_steps": control_period_steps,
        "dof": dof,
        "handoff_config": {
            "blend_duration_ms": blend_duration_ms,
            "default_blend_duration_ms": 200.0,
            "valid_range_ms": [100.0, 500.0],
        },
        "ctrl_events": ctrl_events,
        "steps": steps,
    }


def validate_takeover_trace(
    trace: dict[str, Any],
    *,
    max_delta_qvel: float = 0.15,
    max_qacc: float = 60.0,
    min_blend_ms: float = 100.0,
    max_blend_ms: float = 500.0,
) -> dict[str, Any]:
    """Validate all 3 M3 Gate 2 sub-gates on a takeover/handoff trace."""
    steps: list[dict[str, Any]] = trace.get("steps", [])
    ctrl_events: list[dict[str, Any]] = trace.get("ctrl_events", [])
    dt_s = float(trace.get("dt_s", 0.002))
    control_period_steps = int(trace.get("control_period_steps", 10))

    errors: list[str] = []
    if not steps:
        return {
            "passed": False,
            "errors": ["Trace contains zero steps."],
            "subgates": {},
        }

    # --- State sequence & vocabulary check ---
    invalid_states: list[str] = []
    observed_transitions: list[str] = []
    for st in steps:
        cs = st.get("control_state", "")
        if cs not in VALID_ARBITER_STATES:
            invalid_states.append(str(cs))
        if not observed_transitions or observed_transitions[-1] != cs:
            observed_transitions.append(cs)

    if invalid_states:
        errors.append(f"Unknown arbitration states encountered: {sorted(set(invalid_states))}")

    # Check required subsequence POLICY_AUTONOMOUS -> HUMAN_TAKEOVER -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS
    seq_idx = 0
    for st_name in observed_transitions:
        if seq_idx < len(REQUIRED_TRANSITION_SEQUENCE) and st_name == REQUIRED_TRANSITION_SEQUENCE[seq_idx]:
            seq_idx += 1
    sequence_ok = (seq_idx == len(REQUIRED_TRANSITION_SEQUENCE)) and not invalid_states
    if not sequence_ok:
        errors.append(
            f"Required transition sequence {list(REQUIRED_TRANSITION_SEQUENCE)} not satisfied; "
            f"observed={observed_transitions}"
        )

    # --- Sub-gate 1: Velocity / acceleration continuity & finiteness ---
    non_finite_steps: list[int] = []
    peak_delta_qvel = 0.0
    peak_delta_qvel_step: int | None = None
    peak_delta_qvel_joint: int | None = None
    peak_qacc = 0.0
    peak_qacc_step: int | None = None
    peak_qacc_joint: int | None = None
    continuity_violations: list[dict[str, Any]] = []

    prev_qvel: list[float] | None = None
    for st in steps:
        sim_step = int(st["sim_step"])
        qpos = st.get("qpos", [])
        qvel = st.get("qvel", [])
        qacc_raw = st.get("qacc")

        if not (is_finite_list(qpos) and is_finite_list(qvel)):
            non_finite_steps.append(sim_step)
            prev_qvel = None
            continue
        if qacc_raw is not None and not is_finite_list(qacc_raw):
            non_finite_steps.append(sim_step)
            prev_qvel = None
            continue

        if prev_qvel is not None and len(prev_qvel) == len(qvel):
            for j, (v_prev, v_cur) in enumerate(zip(prev_qvel, qvel)):
                dv = abs(float(v_cur) - float(v_prev))
                if dv > peak_delta_qvel:
                    peak_delta_qvel = dv
                    peak_delta_qvel_step = sim_step
                    peak_delta_qvel_joint = j
                if dv > max_delta_qvel:
                    continuity_violations.append(
                        {
                            "kind": "delta_qvel_spike",
                            "sim_step": sim_step,
                            "joint": j,
                            "control_state": st.get("control_state"),
                            "measured": dv,
                            "limit": max_delta_qvel,
                        }
                    )
                derived_acc = dv / dt_s if dt_s > 0 else math.inf
                reported_acc = abs(float(qacc_raw[j])) if (qacc_raw is not None and j < len(qacc_raw)) else 0.0
                eff_acc = max(derived_acc, reported_acc)
                if eff_acc > peak_qacc:
                    peak_qacc = eff_acc
                    peak_qacc_step = sim_step
                    peak_qacc_joint = j
                if eff_acc > max_qacc:
                    continuity_violations.append(
                        {
                            "kind": "qacc_spike",
                            "sim_step": sim_step,
                            "joint": j,
                            "control_state": st.get("control_state"),
                            "measured": eff_acc,
                            "limit": max_qacc,
                        }
                    )
        elif qacc_raw is not None:
            for j, acc_val in enumerate(qacc_raw):
                a_abs = abs(float(acc_val))
                if a_abs > peak_qacc:
                    peak_qacc = a_abs
                    peak_qacc_step = sim_step
                    peak_qacc_joint = j
                if a_abs > max_qacc:
                    continuity_violations.append(
                        {
                            "kind": "qacc_spike",
                            "sim_step": sim_step,
                            "joint": j,
                            "control_state": st.get("control_state"),
                            "measured": a_abs,
                            "limit": max_qacc,
                        }
                    )

        prev_qvel = [float(x) for x in qvel]

    continuity_ok = (len(non_finite_steps) == 0) and (len(continuity_violations) == 0)
    if non_finite_steps:
        errors.append(f"Non-finite (NaN/Inf) joint state at sim_steps: {non_finite_steps[:5]}")
    if continuity_violations:
        first_v = continuity_violations[0]
        errors.append(
            f"Continuity violation ({first_v['kind']}) at sim_step={first_v['sim_step']}, "
            f"joint={first_v['joint']} ({first_v['control_state']}): "
            f"{first_v['measured']:.4f} > {first_v['limit']:.4f}"
        )

    # --- Sub-gate 2: Shadow Observe during HUMAN_TAKEOVER ---
    takeover_steps = [st for st in steps if st.get("control_state") == "HUMAN_TAKEOVER"]
    expected_shadow_ticks = max(1, len(takeover_steps) // max(1, control_period_steps)) if takeover_steps else 0
    shadow_obs_count = sum(1 for st in takeover_steps if st.get("policy_obs_delivered") is True)
    policy_cmds_discarded = sum(1 for st in takeover_steps if st.get("policy_cmd_discarded") is True)
    stale_policy_applied = [
        int(st["sim_step"])
        for st in takeover_steps
        if str(st.get("active_actor", "")).startswith("policy")
        or st.get("applied_chunk_id") is not None
    ]
    shadow_observe_ok = (
        len(takeover_steps) > 0
        and shadow_obs_count >= expected_shadow_ticks
        and len(stale_policy_applied) == 0
    )
    if len(takeover_steps) == 0:
        errors.append("No HUMAN_TAKEOVER steps found in trace.")
    elif shadow_obs_count < expected_shadow_ticks:
        errors.append(
            f"Shadow Observe under-delivered during HUMAN_TAKEOVER: "
            f"got {shadow_obs_count}, expected >= {expected_shadow_ticks}"
        )
    if stale_policy_applied:
        errors.append(
            f"Policy actions leaked onto actuators during HUMAN_TAKEOVER at sim_steps {stale_policy_applied[:5]}"
        )

    # --- Sub-gate 3: Mandatory reset_action_chunk=true & [100, 500]ms blend window ---
    blend_steps = [st for st in steps if st.get("control_state") == "HANDOFF_BLENDING"]
    measured_blend_ms = len(blend_steps) * dt_s * 1000.0
    configured_blend_ms = float(trace.get("handoff_config", {}).get("blend_duration_ms", measured_blend_ms))

    blend_window_ok = (
        len(blend_steps) > 0
        and (min_blend_ms <= measured_blend_ms <= max_blend_ms)
        and (min_blend_ms <= configured_blend_ms <= max_blend_ms)
    )
    if not blend_window_ok:
        errors.append(
            f"HANDOFF_BLENDING duration out of [{min_blend_ms}, {max_blend_ms}] ms: "
            f"measured={measured_blend_ms:.1f}ms, configured={configured_blend_ms:.1f}ms"
        )

    # Collect pre-takeover chunk IDs vs post-handoff chunk IDs
    first_takeover_step = int(takeover_steps[0]["sim_step"]) if takeover_steps else -1
    first_handoff_step = int(blend_steps[0]["sim_step"]) if blend_steps else -1

    pre_chunks = {
        str(st["applied_chunk_id"])
        for st in steps
        if int(st["sim_step"]) < first_takeover_step and st.get("applied_chunk_id") is not None
    }
    post_chunks = {
        str(st["applied_chunk_id"])
        for st in steps
        if first_handoff_step >= 0 and int(st["sim_step"]) >= first_handoff_step and st.get("applied_chunk_id") is not None
    }
    reused_stale_chunks = sorted(pre_chunks & post_chunks)

    handoff_reset_events = [
        ev
        for ev in ctrl_events
        if ev.get("reset_action_chunk") is True
        and ev.get("new_state") in {"HUMAN_TAKEOVER", "HANDOFF_BLENDING"}
    ]
    handoff_boundary_reset = any(
        ev.get("reset_action_chunk") is True and ev.get("new_state") == "HANDOFF_BLENDING"
        for ev in ctrl_events
    )

    reset_chunk_ok = (
        handoff_boundary_reset
        and len(post_chunks) > 0
        and len(reused_stale_chunks) == 0
    )
    if not handoff_boundary_reset:
        errors.append("Missing mandatory CTRL_EVENT(new_state=HANDOFF_BLENDING, reset_action_chunk=true).")
    if reused_stale_chunks:
        errors.append(f"Stale pre-takeover Action Chunk ID(s) reused after handoff: {reused_stale_chunks}")
    if not post_chunks:
        errors.append("No fresh post-handoff Action Chunk ID observed in HANDOFF_BLENDING / POLICY_AUTONOMOUS.")

    overall_passed = sequence_ok and continuity_ok and shadow_observe_ok and blend_window_ok and reset_chunk_ok

    return {
        "passed": overall_passed,
        "errors": errors,
        "observed_transitions": observed_transitions,
        "subgates": {
            "transition_sequence": {
                "passed": sequence_ok,
                "required": list(REQUIRED_TRANSITION_SEQUENCE),
                "observed": observed_transitions,
            },
            "continuity": {
                "passed": continuity_ok,
                "non_finite_steps": len(non_finite_steps),
                "peak_delta_qvel": round(peak_delta_qvel, 6),
                "peak_delta_qvel_step": peak_delta_qvel_step,
                "peak_delta_qvel_joint": peak_delta_qvel_joint,
                "max_delta_qvel_limit": max_delta_qvel,
                "peak_qacc": round(peak_qacc, 4),
                "peak_qacc_step": peak_qacc_step,
                "peak_qacc_joint": peak_qacc_joint,
                "max_qacc_limit": max_qacc,
                "violation_count": len(continuity_violations),
                "first_violation": continuity_violations[0] if continuity_violations else None,
            },
            "shadow_observe": {
                "passed": shadow_observe_ok,
                "takeover_physics_steps": len(takeover_steps),
                "shadow_obs_delivered": shadow_obs_count,
                "expected_min_shadow_obs": expected_shadow_ticks,
                "policy_cmds_discarded": policy_cmds_discarded,
                "stale_policy_actions_applied": len(stale_policy_applied),
            },
            "reset_and_blending": {
                "passed": blend_window_ok and reset_chunk_ok,
                "blend_duration_ms_measured": round(measured_blend_ms, 2),
                "blend_duration_ms_configured": round(configured_blend_ms, 2),
                "valid_blend_range_ms": [min_blend_ms, max_blend_ms],
                "reset_events_emitted": len(handoff_reset_events),
                "handoff_reset_emitted": handoff_boundary_reset,
                "pre_takeover_chunks": sorted(pre_chunks),
                "post_handoff_chunks": sorted(post_chunks),
                "reused_stale_chunks": reused_stale_chunks,
            },
        },
    }


def run_self_test(
    *,
    max_delta_qvel: float = 0.15,
    max_qacc: float = 60.0,
    min_blend_ms: float = 100.0,
    max_blend_ms: float = 500.0,
) -> tuple[dict[str, Any], int]:
    # 1. Positive test: smooth 200ms cosine/smoothstep handoff
    good_trace = simulate_smooth_takeover_trace(blend_duration_ms=200.0)
    pos_res = validate_takeover_trace(
        good_trace,
        max_delta_qvel=max_delta_qvel,
        max_qacc=max_qacc,
        min_blend_ms=min_blend_ms,
        max_blend_ms=max_blend_ms,
    )

    # 2. Negative test 1: omit reset_action_chunk=true and reuse stale pre-takeover chunk_pre_001
    stale_trace = copy.deepcopy(good_trace)
    for ev in stale_trace["ctrl_events"]:
        if ev.get("new_state") == "HANDOFF_BLENDING":
            ev["reset_action_chunk"] = False
    for st in stale_trace["steps"]:
        if st.get("applied_chunk_id") == "chunk_post_002":
            st["applied_chunk_id"] = "chunk_pre_001"
    neg_stale_res = validate_takeover_trace(
        stale_trace,
        max_delta_qvel=max_delta_qvel,
        max_qacc=max_qacc,
        min_blend_ms=min_blend_ms,
        max_blend_ms=max_blend_ms,
    )
    neg_stale_caught = (not neg_stale_res["passed"]) and (
        not neg_stale_res["subgates"]["reset_and_blending"]["passed"]
    )

    # 3. Negative test 2: inject velocity/acceleration discontinuity at handoff boundary on joint 2
    jump_trace = copy.deepcopy(good_trace)
    handoff_step_idx = next(
        idx for idx, st in enumerate(jump_trace["steps"]) if st["control_state"] == "HANDOFF_BLENDING"
    )
    injected_step = int(jump_trace["steps"][handoff_step_idx]["sim_step"])
    injected_joint = 2
    jump_trace["steps"][handoff_step_idx]["qvel"][injected_joint] += 0.45  # +225 rad/s^2 spike over 2ms!
    jump_trace["steps"][handoff_step_idx]["qacc"][injected_joint] = 225.0
    neg_jump_res = validate_takeover_trace(
        jump_trace,
        max_delta_qvel=max_delta_qvel,
        max_qacc=max_qacc,
        min_blend_ms=min_blend_ms,
        max_blend_ms=max_blend_ms,
    )
    first_viol = neg_jump_res["subgates"]["continuity"]["first_violation"]
    neg_jump_caught = (
        (not neg_jump_res["passed"])
        and (not neg_jump_res["subgates"]["continuity"]["passed"])
        and first_viol is not None
        and first_viol["sim_step"] == injected_step
        and first_viol["joint"] == injected_joint
    )

    overall_passed = pos_res["passed"] and neg_stale_caught and neg_jump_caught
    report = {
        "tool": "verify_takeover_blending",
        "gate": "M3 Gate 2 (Zero-Jump Takeover & Smooth Handoff)",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "positive_smooth_handoff": pos_res,
        "negative_stale_chunk_no_reset": {
            "passed": neg_stale_caught,
            "errors_detected": neg_stale_res["errors"],
        },
        "negative_handoff_jump_spike": {
            "passed": neg_jump_caught,
            "injected_sim_step": injected_step,
            "injected_joint": injected_joint,
            "first_violation": first_viol,
        },
        "passed": overall_passed,
    }

    c = pos_res["subgates"]["continuity"]
    s = pos_res["subgates"]["shadow_observe"]
    r = pos_res["subgates"]["reset_and_blending"]
    print(
        f"  [{'PASS' if pos_res['passed'] else 'FAIL'}] Smooth takeover & 200ms handoff: "
        f"peak |dqvel|={c['peak_delta_qvel']:.4f} (<{max_delta_qvel}), "
        f"peak |qacc|={c['peak_qacc']:.2f} (<{max_qacc}), "
        f"shadow_obs={s['shadow_obs_delivered']}, blend={r['blend_duration_ms_measured']:.0f}ms"
    )
    print(
        f"  [{'PASS' if neg_stale_caught else 'FAIL'}] Negative missing reset_action_chunk / stale chunk: "
        f"rejected ({len(neg_stale_res['errors'])} gate violation(s))"
    )
    print(
        f"  [{'PASS' if neg_jump_caught else 'FAIL'}] Negative handoff jump discontinuity: "
        f"caught exact sim_step={first_viol['sim_step'] if first_viol else None}, "
        f"joint={first_viol['joint'] if first_viol else None}"
    )
    print(f"{'PASS' if overall_passed else 'FAIL'}: Takeover & handoff blending self-test completed.")
    return report, (0 if overall_passed else 1)


def run_live_trace(
    *,
    trace_path: Path | None,
    run_cmd: str | None,
    max_delta_qvel: float,
    max_qacc: float,
    min_blend_ms: float,
    max_blend_ms: float,
) -> tuple[dict[str, Any], int]:
    with tempfile.TemporaryDirectory(prefix="actua_m3_takeover_") as tmpdir:
        target_trace = trace_path or (Path(tmpdir) / "takeover_trace.json")
        if run_cmd:
            cmd_str = run_cmd.format(trace=str(target_trace))
            proc = subprocess.run(shlex.split(cmd_str), capture_output=True, text=True, check=False)
            if proc.returncode != 0:
                raise RuntimeError(f"--run-cmd failed (rc={proc.returncode}): {proc.stderr.strip()}")
            if target_trace.exists():
                trace = json.loads(target_trace.read_text(encoding="utf-8"))
            else:
                trace = json.loads(proc.stdout)
        else:
            assert trace_path is not None
            trace = json.loads(trace_path.read_text(encoding="utf-8"))

    res = validate_takeover_trace(
        trace,
        max_delta_qvel=max_delta_qvel,
        max_qacc=max_qacc,
        min_blend_ms=min_blend_ms,
        max_blend_ms=max_blend_ms,
    )
    report = {
        "tool": "verify_takeover_blending",
        "gate": "M3 Gate 2 (Zero-Jump Takeover & Smooth Handoff)",
        "mode": "live",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "source": run_cmd or str(trace_path),
        "positive_smooth_handoff": res,
        "passed": res["passed"],
    }
    print(f"{'PASS' if res['passed'] else 'FAIL'}: Live takeover blending validation completed.")
    return report, (0 if res["passed"] else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    pos = report["positive_smooth_handoff"]
    sg = pos["subgates"]
    c = sg["continuity"]
    s = sg["shadow_observe"]
    r = sg["reset_and_blending"]
    lines = [
        f"### M3 Gate 2 — Zero-Jump Takeover & Smooth Handoff Blending — **{verdict}**",
        "",
        f"- **Mode**: `{report['mode']}`",
        f"- **Arbitration Sequence**: `{' -> '.join(pos['observed_transitions'])}`",
        f"- **Continuity Sub-Gate**: `{'PASS' if c['passed'] else 'FAIL'}` "
        f"(peak `|Δqvel|={c['peak_delta_qvel']}` < `{c['max_delta_qvel_limit']}`, "
        f"peak `|qacc|={c['peak_qacc']}` < `{c['max_qacc_limit']}`, `non_finite={c['non_finite_steps']}`)",
        f"- **Shadow Observe Sub-Gate**: `{'PASS' if s['passed'] else 'FAIL'}` "
        f"(`shadow_obs={s['shadow_obs_delivered']}`, `stale_policy_applied={s['stale_policy_actions_applied']}`)",
        f"- **Reset & Blending Sub-Gate**: `{'PASS' if r['passed'] else 'FAIL'}` "
        f"(`blend={r['blend_duration_ms_measured']} ms` in `{r['valid_blend_range_ms']} ms`, "
        f"`reset_action_chunk=true`: `{r['handoff_reset_emitted']}`, `reused_stale_chunks={r['reused_stale_chunks']}`)",
    ]
    if report["mode"] == "self_test":
        ns = report["negative_stale_chunk_no_reset"]
        nj = report["negative_handoff_jump_spike"]
        fv = nj["first_violation"] or {}
        lines.extend(
            [
                f"- **Negative Stale Chunk (Missing Reset)**: `{'PASS' if ns['passed'] else 'FAIL'}`",
                f"- **Negative Handoff Jump Discontinuity**: `{'PASS' if nj['passed'] else 'FAIL'}` "
                f"(caught `sim_step={fv.get('sim_step')}`, `joint={fv.get('joint')}`)",
            ]
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify M3 Gate 2: Zero-jump HUMAN_TAKEOVER -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run smooth 200ms handoff positive test + missing-reset and jump-spike negative tests.",
    )
    parser.add_argument("--trace", type=Path, default=None, help="Path to a takeover trace JSON file.")
    parser.add_argument(
        "--run-cmd",
        type=str,
        default=None,
        help="Live command producing takeover trace JSON (supports {trace} template placeholder).",
    )
    parser.add_argument("--max-delta-qvel", type=float, default=0.15, help="Max allowed |Δqvel| per step (rad/s).")
    parser.add_argument("--max-qacc", type=float, default=60.0, help="Max allowed |qacc| (rad/s^2).")
    parser.add_argument("--min-blend-ms", type=float, default=100.0, help="Min valid HANDOFF_BLENDING duration (ms).")
    parser.add_argument("--max-blend-ms", type=float, default=500.0, help="Max valid HANDOFF_BLENDING duration (ms).")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test(
            max_delta_qvel=args.max_delta_qvel,
            max_qacc=args.max_qacc,
            min_blend_ms=args.min_blend_ms,
            max_blend_ms=args.max_blend_ms,
        )
    elif args.trace or args.run_cmd:
        report, rc = run_live_trace(
            trace_path=args.trace,
            run_cmd=args.run_cmd,
            max_delta_qvel=args.max_delta_qvel,
            max_qacc=args.max_qacc,
            min_blend_ms=args.min_blend_ms,
            max_blend_ms=args.max_blend_ms,
        )
    else:
        print("ERROR: Specify --self-test, --trace <path>, or --run-cmd '<cmd>'.", file=sys.stderr)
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
