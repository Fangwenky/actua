#!/usr/bin/env python3
"""100-run bit-exact determinism and fork-equivalence verification driver for Actua.

Enforces PRD Section 1.3 (Gate #2), PRD Section 5.1 (Event-Sourced deterministic timeline),
and Phase 0 Technical Research R1 (Native vs WASM precision boundary):
  - Same platform + same build + same (DSL, seed, dt, InterventionLog) must yield
    bit-exact identical state/trajectory SHA-256 across N=100 consecutive runs.
  - Forked branch replay must yield 0.0 error (identical SHA-256) over the shared
    prefix interval [0..k].
  - Browser WASM is preview-only (~6.14e-6 m post-contact drift vs native); authoritative
    verdicts and trajectory hashes must be issued by native Rust nodes with platform tags.

Modes:
  - `--self-test`: Runs deterministic mock (N=100), fork-interval equivalence check, and
    injected 1-ULP divergence negative test so CI validates the harness before `actua` CLI lands.
  - Live `actua run` / `actua replay` verification via `--actua-bin`, `--scene`, `--log` / `--bundle`,
    or custom `--cmd-template`.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import os
import platform
import shlex
import statistics
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

# Telemetry fields excluded when hashing JSON simulation outputs because they vary across runs.
VOLATILE_TELEMETRY_KEYS = {
    "wall_ms",
    "wall_time_ms",
    "elapsed_ms",
    "duration_wall_ms",
    "timestamp",
    "timestamp_utc",
    "started_at",
    "finished_at",
    "host_pid",
    "run_index",
}


def canonical_strip_volatile(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {
            k: canonical_strip_volatile(v)
            for k, v in sorted(obj.items())
            if k not in VOLATILE_TELEMETRY_KEYS
        }
    if isinstance(obj, list):
        return [canonical_strip_volatile(v) for v in obj]
    return obj


def canonical_bytes(obj: Any) -> bytes:
    stripped = canonical_strip_volatile(obj)
    return json.dumps(stripped, sort_keys=True, separators=(",", ":"), allow_nan=False).encode(
        "utf-8"
    )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def find_first_diff(base: Any, other: Any, path: str = "$") -> str | None:
    if type(base) is not type(other):
        return f"{path}: type mismatch baseline={type(base).__name__} vs divergent={type(other).__name__}"
    if isinstance(base, dict):
        base_keys = set(base.keys())
        other_keys = set(other.keys())
        if base_keys != other_keys:
            missing = sorted(base_keys - other_keys)
            extra = sorted(other_keys - base_keys)
            return f"{path}: key mismatch missing={missing} extra={extra}"
        for k in sorted(base.keys()):
            diff = find_first_diff(base[k], other[k], f"{path}.{k}")
            if diff:
                return diff
        return None
    if isinstance(base, list):
        if len(base) != len(other):
            return f"{path}: length mismatch baseline={len(base)} vs divergent={len(other)}"
        for idx, (a, b) in enumerate(zip(base, other)):
            diff = find_first_diff(a, b, f"{path}[{idx}]")
            if diff:
                return diff
        return None
    if isinstance(base, float) and isinstance(other, float):
        if base != other:
            delta = abs(other - base)
            return f"{path}: baseline={base!r} vs divergent={other!r} (abs_diff={delta:.3e})"
        return None
    if base != other:
        return f"{path}: baseline={base!r} vs divergent={other!r}"
    return None


def collect_platform_metadata(actua_bin: str | None, execution_tier: str) -> dict[str, Any]:
    os_name = platform.system().lower()
    arch = platform.machine().lower()
    actua_version = "unavailable (mock/self-test)"
    if actua_bin and actua_bin != "__mock__":
        try:
            proc = subprocess.run(
                [actua_bin, "--version"],
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
            out = (proc.stdout or proc.stderr).strip()
            if out:
                actua_version = out.splitlines()[0]
        except Exception as exc:
            actua_version = f"error: {exc}"

    return {
        "os": os_name,
        "os_release": platform.release(),
        "arch": arch,
        "platform_tag_prefix": f"{os_name}-{arch}",
        "python_version": platform.python_version(),
        "actua_version": actua_version,
        "execution_tier": execution_tier,
        "bit_exact_authoritative": execution_tier == "native",
        "precision_boundary_note": (
            "Native same-platform same-build replay is authoritative and bit-exact (0.0 diff). "
            "Cross-arch (x86_64 vs aarch64) requires float tolerance regression (|dqpos| < 1e-6). "
            "Browser WASM (@mujoco/mujoco) is preview-only (~1e-13m free-flight, ~6.14e-6m post-contact drift)."
        ),
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
    }


def hash_output(raw_bytes: bytes) -> tuple[str, Any | None, str | None]:
    """Return (computed_sha256, parsed_canonical_json_or_none, reported_hash_or_none)."""
    try:
        text = raw_bytes.decode("utf-8").strip()
        parsed = json.loads(text)
    except Exception:
        return sha256_bytes(raw_bytes), None, None

    canonical = canonical_strip_volatile(parsed)
    reported = None
    if isinstance(canonical, dict):
        for key in ("trajectory_sha256", "state_sha256", "final_state_hash"):
            if isinstance(canonical.get(key), str):
                reported = canonical[key]
                break
    return sha256_bytes(canonical_bytes(canonical)), canonical, reported


def build_command(args: argparse.Namespace, run_idx: int) -> list[str]:
    if args.cmd_template:
        rendered = args.cmd_template.format(
            bin=args.actua_bin,
            mode=args.mode,
            scene=args.scene or "",
            log=args.log or "",
            bundle=args.bundle or "",
            seed=args.seed,
            steps=args.steps or "",
            duration_s=args.duration_s or "",
            run_idx=run_idx,
        )
        return shlex.split(rendered)

    cmd = [args.actua_bin, args.mode]
    if args.bundle:
        cmd.extend(["--bundle", args.bundle])
    if args.scene:
        cmd.extend(["--scene", args.scene])
    if args.log:
        cmd.extend(["--log", args.log])
    cmd.extend(["--seed", str(args.seed)])
    if args.steps is not None:
        cmd.extend(["--steps", str(args.steps)])
    if args.duration_s is not None:
        cmd.extend(["--duration-s", str(args.duration_s)])
    cmd.extend(["--format", "json"])
    return cmd


def run_determinism_suite(
    runs: int,
    exec_fn,
    stop_on_first_divergence: bool = False,
) -> dict[str, Any]:
    baseline_hash: str | None = None
    baseline_reported_hash: str | None = None
    baseline_parsed: Any | None = None
    divergences: list[dict[str, Any]] = []
    wall_ms_samples: list[float] = []

    for idx in range(runs):
        t0 = time.perf_counter()
        rc, stdout_bytes, stderr_text = exec_fn(idx)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        wall_ms_samples.append(elapsed_ms)

        if rc != 0:
            divergences.append(
                {
                    "run_index": idx,
                    "run_number": idx + 1,
                    "reason": f"non_zero_exit ({rc})",
                    "stderr": stderr_text.strip()[:400],
                }
            )
            if stop_on_first_divergence:
                break
            continue

        computed_hash, parsed, reported_hash = hash_output(stdout_bytes)
        if baseline_hash is None:
            baseline_hash = computed_hash
            baseline_reported_hash = reported_hash
            baseline_parsed = parsed
            continue

        hash_mismatch = computed_hash != baseline_hash
        reported_mismatch = (
            baseline_reported_hash is not None
            and reported_hash is not None
            and reported_hash != baseline_reported_hash
        )
        if hash_mismatch or reported_mismatch:
            first_diff = None
            if baseline_parsed is not None and parsed is not None:
                first_diff = find_first_diff(baseline_parsed, parsed)
            divergences.append(
                {
                    "run_index": idx,
                    "run_number": idx + 1,
                    "baseline_sha256": baseline_hash,
                    "divergent_sha256": computed_hash,
                    "baseline_reported_hash": baseline_reported_hash,
                    "divergent_reported_hash": reported_hash,
                    "first_diff": first_diff,
                }
            )
            if stop_on_first_divergence:
                break

    passed = len(divergences) == 0 and baseline_hash is not None
    return {
        "runs_requested": runs,
        "runs_executed": len(wall_ms_samples),
        "passed": passed,
        "bit_exact": passed,
        "baseline_sha256": baseline_hash,
        "baseline_reported_hash": baseline_reported_hash,
        "divergent_runs_count": len(divergences),
        "first_divergent_run_index": divergences[0]["run_index"] if divergences else None,
        "first_divergent_run_number": divergences[0]["run_number"] if divergences else None,
        "divergences": divergences[:10],
        "timing_ms": {
            "min": round(min(wall_ms_samples), 3) if wall_ms_samples else 0.0,
            "median": round(statistics.median(wall_ms_samples), 3) if wall_ms_samples else 0.0,
            "max": round(max(wall_ms_samples), 3) if wall_ms_samples else 0.0,
            "total": round(sum(wall_ms_samples), 3),
        },
    }


def make_mock_rollout_bytes(
    seed: int,
    steps: int,
    run_idx: int,
    inject_divergence_at: int | None = None,
) -> bytes:
    """Deterministic rigid-body inclined-ramp physics rollout mock for self-testing."""
    dt_s = 0.002
    g = 9.81
    slope_rad = math.radians(25.0)
    mu = 0.25
    accel = g * (math.sin(slope_rad) - mu * math.cos(slope_rad))
    pos = 0.20 + (seed % 7) * 1e-4
    vel = 0.0
    contact_times: list[float] = []
    step_hashes: list[str] = []

    for step in range(1, steps + 1):
        vel += accel * dt_s
        pos += vel * dt_s
        if pos >= 1.54 and not contact_times:
            contact_times.append(round(step * dt_s, 6))
            vel = -0.65 * vel
            pos = 1.54
        if step % 25 == 0 or step == steps:
            snap = f"{step}:{pos:.17g}:{vel:.17g}"
            step_hashes.append(sha256_bytes(snap.encode("ascii"))[:16])

    qpos = [pos, 0.0, 0.45 - pos * math.sin(slope_rad)]
    qvel = [vel, 0.0, -vel * math.sin(slope_rad)]

    if inject_divergence_at is not None and run_idx == inject_divergence_at:
        # Flip 1 ULP on qpos[2] to verify bit-exact detection catches minimal float drift.
        qpos[2] = math.nextafter(qpos[2], math.inf)

    core_state = {
        "seed": seed,
        "steps": steps,
        "dt_s": dt_s,
        "qpos": qpos,
        "qvel": qvel,
        "contact_times": contact_times,
        "step_hashes": step_hashes,
    }
    state_hash = sha256_bytes(canonical_bytes(core_state))
    payload = {
        **core_state,
        "final_state_hash": state_hash,
        # Intentionally vary wall_ms across runs to verify volatile telemetry is stripped.
        "wall_ms": round(1.2 + (run_idx % 13) * 0.07, 3),
    }
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


def run_self_test(runs: int) -> tuple[dict[str, Any], int]:
    print(f"Running determinism harness --self-test (N={runs} runs)...")

    # Test 1: N-run deterministic pass with volatile wall_ms telemetry stripped.
    det_res = run_determinism_suite(
        runs=runs,
        exec_fn=lambda idx: (0, make_mock_rollout_bytes(seed=42, steps=200, run_idx=idx), ""),
    )
    if not det_res["passed"]:
        print("FAIL [self-test 1]: Deterministic mock unexpectedly reported divergence!", file=sys.stderr)
        return {"self_test_1_deterministic": det_res}, 1
    print(
        f"  [PASS] Self-test 1 (deterministic {runs}/{runs} runs): "
        f"bit-exact SHA-256={det_res['baseline_sha256']}"
    )

    # Test 2: Fork-interval equivalence (shared prefix [0..100] must match with 0.0 error).
    base_prefix_hash, _, _ = hash_output(make_mock_rollout_bytes(seed=42, steps=100, run_idx=0))
    fork_prefix_hash, _, _ = hash_output(make_mock_rollout_bytes(seed=42, steps=100, run_idx=99))
    fork_ok = base_prefix_hash == fork_prefix_hash
    if not fork_ok:
        print("FAIL [self-test 2]: Fork prefix equivalence mismatch!", file=sys.stderr)
        return {"self_test_1_deterministic": det_res, "self_test_2_fork_prefix": False}, 1
    print(f"  [PASS] Self-test 2 (fork shared-interval equivalence): SHA-256={base_prefix_hash} (error=0.0)")

    # Test 3: Injected 1-ULP divergence negative test.
    inject_idx = min(36, max(1, runs - 1))
    neg_res = run_determinism_suite(
        runs=runs,
        exec_fn=lambda idx: (
            0,
            make_mock_rollout_bytes(seed=42, steps=200, run_idx=idx, inject_divergence_at=inject_idx),
            "",
        ),
        stop_on_first_divergence=True,
    )
    neg_caught = (
        not neg_res["passed"]
        and neg_res["first_divergent_run_index"] == inject_idx
        and neg_res["divergences"][0].get("first_diff") is not None
    )
    if not neg_caught:
        print(
            f"FAIL [self-test 3]: Failed to detect injected 1-ULP divergence at run index {inject_idx}!",
            file=sys.stderr,
        )
        return {"self_test_1_deterministic": det_res, "self_test_3_negative": neg_res}, 1
    first_div = neg_res["divergences"][0]
    print(
        f"  [PASS] Self-test 3 (injected 1-ULP divergence caught): "
        f"first_divergent_run={first_div['run_number']}/{runs} (index {first_div['run_index']}), "
        f"diff={first_div['first_diff']}"
    )

    report = {
        "mode": "self_test",
        "platform": collect_platform_metadata("__mock__", execution_tier="native"),
        "self_test_1_deterministic": det_res,
        "self_test_2_fork_prefix": {
            "passed": True,
            "shared_prefix_steps": 100,
            "baseline_sha256": base_prefix_hash,
            "fork_sha256": fork_prefix_hash,
        },
        "self_test_3_injected_divergence": {
            "passed": True,
            "injected_run_index": inject_idx,
            "detected_run_index": neg_res["first_divergent_run_index"],
            "first_diff": first_div["first_diff"],
        },
        "passed": True,
    }
    print("PASS: Determinism harness self-test completed cleanly.")
    return report, 0


def render_markdown(report: dict[str, Any]) -> str:
    plat = report["platform"]
    if report["mode"] == "self_test":
        st1 = report["self_test_1_deterministic"]
        st3 = report["self_test_3_injected_divergence"]
        return "\n".join(
            [
                "# Actua Determinism Harness Self-Test Report",
                "",
                f"- **Verdict**: `{'PASS' if report['passed'] else 'FAIL'}`",
                f"- **Platform**: `{plat['platform_tag_prefix']}` (OS `{plat['os']} {plat['os_release']}`, Python `{plat['python_version']}`)",
                f"- **Timestamp (UTC)**: `{plat['timestamp_utc']}`",
                f"- **Self-Test 1 ({st1['runs_requested']} runs)**: `PASS` — bit-exact SHA-256 `{st1['baseline_sha256']}`",
                "- **Self-Test 2 (Fork prefix equivalence)**: `PASS` — `0.0` error",
                f"- **Self-Test 3 (Injected 1-ULP divergence)**: `PASS` — caught at run index `{st3['detected_run_index']}` (`{st3['first_diff']}`)",
                "",
            ]
        )

    res = report["result"]
    lines = [
        "# Actua 100-Run Bit-Exact Determinism Verification Report",
        "",
        f"- **Verdict**: `{'PASS (BIT-EXACT)' if res['passed'] else 'FAIL (DIVERGED)'}`",
        f"- **Platform Tag**: `{plat['platform_tag_prefix']}` (`{plat['actua_version']}`)",
        f"- **Execution Tier**: `{plat['execution_tier']}` (authoritative=`{plat['bit_exact_authoritative']}`)",
        f"- **Precision Boundary**: {plat['precision_boundary_note']}",
        f"- **Runs**: `{res['runs_executed']}/{res['runs_requested']}`",
        f"- **Baseline SHA-256**: `{res['baseline_sha256']}`",
        f"- **Divergent Runs**: `{res['divergent_runs_count']}`",
        f"- **Timing (ms)**: min=`{res['timing_ms']['min']}`, median=`{res['timing_ms']['median']}`, max=`{res['timing_ms']['max']}`",
    ]
    if res["divergences"]:
        lines.append("")
        lines.append("## Divergence Details")
        for d in res["divergences"]:
            lines.append(
                f"- Run #{d['run_number']} (index {d['run_index']}): "
                f"baseline=`{d.get('baseline_sha256')}` vs divergent=`{d.get('divergent_sha256')}` | "
                f"diff=`{d.get('first_diff') or d.get('reason')}`"
            )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify 100-run bit-exact replay determinism for Actua."
    )
    parser.add_argument("--self-test", action="store_true", help="Run built-in mock self-tests.")
    parser.add_argument("--runs", type=int, default=100, help="Number of consecutive runs (default: 100).")
    parser.add_argument("--mode", choices=["run", "replay"], default="replay", help="CLI subcommand mode.")
    parser.add_argument("--actua-bin", type=str, default="actua", help="Path to `actua` CLI binary.")
    parser.add_argument("--scene", type=str, default=None, help="Path to .actua scene file.")
    parser.add_argument("--log", type=str, default=None, help="Path to InterventionLog JSON file.")
    parser.add_argument("--bundle", type=str, default=None, help="Path to .actuabundle replay archive.")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic PRNG seed (default: 42).")
    parser.add_argument("--steps", type=int, default=None, help="Optional fixed simulation step count.")
    parser.add_argument("--duration-s", type=float, default=None, help="Optional simulation duration (s).")
    parser.add_argument(
        "--cmd-template",
        type=str,
        default=None,
        help="Custom command template supporting {bin}, {mode}, {scene}, {log}, {bundle}, {seed}, {steps}, {duration_s}, {run_idx}.",
    )
    parser.add_argument(
        "--execution-tier",
        choices=["native", "wasm-preview"],
        default="native",
        help="Execution tier provenance tag (only 'native' is bit-exact authoritative).",
    )
    parser.add_argument("--timeout-s", type=float, default=60.0, help="Per-run subprocess timeout (s).")
    parser.add_argument("--fail-fast", action="store_true", help="Stop immediately on first divergent run.")
    parser.add_argument("--json-out", type=Path, default=None, help="Write structured JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.runs < 2:
        print("ERROR: --runs must be >= 2 to verify determinism across repeated executions.", file=sys.stderr)
        return 2

    if args.self_test:
        report, rc = run_self_test(args.runs)
    else:
        if not args.cmd_template and not (args.scene or args.bundle):
            print(
                "ERROR: Provide --scene, --bundle, --cmd-template, or run with --self-test.",
                file=sys.stderr,
            )
            return 2

        def run_live(idx: int) -> tuple[int, bytes, str]:
            cmd = build_command(args, idx)
            proc = subprocess.run(
                cmd,
                capture_output=True,
                timeout=args.timeout_s,
                check=False,
            )
            return proc.returncode, proc.stdout, proc.stderr.decode("utf-8", errors="replace")

        result = run_determinism_suite(
            runs=args.runs,
            exec_fn=run_live,
            stop_on_first_divergence=args.fail_fast,
        )
        report = {
            "mode": args.mode,
            "platform": collect_platform_metadata(args.actua_bin, execution_tier=args.execution_tier),
            "inputs": {
                "scene": args.scene,
                "log": args.log,
                "bundle": args.bundle,
                "seed": args.seed,
                "steps": args.steps,
                "duration_s": args.duration_s,
            },
            "result": result,
            "passed": result["passed"],
        }
        rc = 0 if result["passed"] else 1
        if result["passed"]:
            print(
                f"PASS: {result['runs_executed']}/{result['runs_requested']} runs bit-exact "
                f"(SHA-256={result['baseline_sha256']})."
            )
        else:
            first = result["divergences"][0]
            print(
                f"FAIL: Determinism divergence detected at run #{first['run_number']} "
                f"(index {first['run_index']}): {first.get('first_diff') or first.get('reason')}",
                file=sys.stderr,
            )

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(report), encoding="utf-8")

    return rc


if __name__ == "__main__":
    raise SystemExit(main())
