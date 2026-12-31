#!/usr/bin/env python3
"""Human Diff Token Budget & Semantic Completeness validator for Actua Phase 3 (M3 Gate 3).

Aligned with PRD Section 1.3 (Phase 3 Gate #3) and Section 3.2 (`intervene(action="poll_human")`):
  - Enforces strict hard token budget: **`< 300` `o200k_base` tokens** on compact wire JSON
    (exact `tiktoken.get_encoding("o200k_base")` with `--strict-tokenizer`, plus clear
    conservative fallback warning when `tiktoken` is absent locally; CI always enforces
    `--strict-tokenizer`).
  - Asserts all 4 required semantic dimensions on every reported human intervention:
      1. Intervention type (`drag_perturb`, `apply_impulse`, `set_param`, `human_takeover`,
         `handoff_blending`, `set_pose`, `human_paused_edit`, etc.).
      2. Target entity / body / joint identifier(s).
      3. Displacement / impulse / parameter Delta (`pos_m`, `delta_pos_m`, `ee_displacement_m`,
         `impulse_ns`, `peak_applied_force_N`, `param_delta`, `takeover_span`, etc.).
      4. Pre- vs. post-intervention task metric Delta (`goals_changed`, `goal_delta`,
         `ee_pos_err_delta_m`, `success_delta`, `contact_force_delta_n`, etc.).
  - Supports:
      - `--input <json_path|->` for file or stdin payloads.
      - `--cmd "<actua mcp command>"` for live stdio JSON-RPC 2.0 MCP probing
        (`initialize` + `notifications/initialized` + `tools/call` `intervene(action="poll_human")`).
      - `--self-test`: positive compact payload + live stdio `--cmd` inline mock probe +
        negative oversized payload (`>= 300` tokens) + negative incomplete semantics test.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import re
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Any, Callable

DEFAULT_TOKEN_LIMIT = 300

KNOWN_INTERVENTION_TYPES = frozenset(
    {
        "drag_perturb",
        "apply_impulse",
        "set_param",
        "set_pose",
        "human_takeover",
        "handoff_blending",
        "human_paused_edit",
        "drag_force",
        "control_takeover",
    }
)

MAGNITUDE_DELTA_KEYS = (
    "pos_m",
    "delta_pos_m",
    "displacement_m",
    "ee_displacement_m",
    "impulse_ns",
    "peak_applied_force_N",
    "peak_force_n",
    "param_delta",
    "takeover_span",
    "yaw_deg",
    "delta_qpos",
)

TASK_METRIC_DELTA_KEYS = (
    "goals_changed",
    "goal_delta",
    "ee_pos_err_delta_m",
    "success_delta",
    "contact_force_delta_n",
    "task_metric_delta",
    "metric_delta",
)


def compact_json(obj: Any) -> str:
    return json.dumps(obj, separators=(",", ":"), ensure_ascii=False)


def build_tokenizer(strict: bool) -> tuple[Callable[[str], int], str, bool]:
    """Return (count_fn, encoding_label, is_exact_o200k)."""
    try:
        import tiktoken  # type: ignore

        enc = tiktoken.get_encoding("o200k_base")
        return (lambda s: len(enc.encode(s))), "o200k_base (tiktoken)", True
    except ImportError:
        if strict:
            print(
                "ERROR: `tiktoken` is required for exact `o200k_base` token counting under --strict-tokenizer.\n"
                "Install it with `pip install tiktoken` or run via `uv run --with tiktoken python3 ...`.",
                file=sys.stderr,
            )
            raise SystemExit(2)

        def approx_count(text: str) -> int:
            pieces = re.findall(r"[A-Za-z0-9_]+|[^\sA-Za-z0-9_]", text)
            return max(len(pieces), math.ceil(len(text.encode("utf-8")) / 3.5))

        print(
            "WARNING: `tiktoken` is not installed; using approximate local fallback tokenizer "
            "(NOT authoritative o200k_base). Pass `--strict-tokenizer` with tiktoken installed for exact gating.",
            file=sys.stderr,
        )
        return approx_count, "approx_fallback (install tiktoken for exact o200k_base)", False


def unwrap_mcp_payload(raw: Any) -> dict[str, Any]:
    """Accept raw poll_human dict, MCP tools/call result envelope, or JSON-RPC 2.0 response."""
    obj = raw
    if isinstance(obj, dict) and "jsonrpc" in obj and "result" in obj:
        obj = obj["result"]
    if isinstance(obj, dict) and "structuredContent" in obj and isinstance(obj["structuredContent"], dict):
        return obj["structuredContent"]
    if isinstance(obj, dict) and "content" in obj and isinstance(obj["content"], list):
        for item in obj["content"]:
            if isinstance(item, dict) and item.get("type") == "text" and isinstance(item.get("text"), str):
                parsed = json.loads(item["text"])
                if isinstance(parsed, dict):
                    return parsed
    if isinstance(obj, dict):
        return obj
    raise ValueError("Unsupported poll_human JSON payload; expected object or MCP tools/call result.")


def probe_live_poll_human(
    cmd: str,
    *,
    branch: str | None = None,
    since_event_id: str | None = None,
    timeout_s: float = 10.0,
) -> dict[str, Any]:
    """Probe a live stdio JSON-RPC 2.0 MCP server via initialize + tools/call intervene(poll_human)."""
    argv = shlex.split(cmd)
    call_args: dict[str, Any] = {"action": "poll_human"}
    if branch:
        call_args["branch"] = branch
    if since_event_id:
        call_args["since_event_id"] = since_event_id

    requests = [
        {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "actua-m3-human-diff-gate", "version": "1.0.0"},
            },
        },
        {
            "jsonrpc": "2.0",
            "method": "notifications/initialized",
            "params": {},
        },
        {
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "intervene",
                "arguments": call_args,
            },
        },
    ]
    stdin_payload = "\n".join(compact_json(r) for r in requests) + "\n"
    proc = subprocess.run(
        argv,
        input=stdin_payload,
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    if proc.returncode != 0 and not proc.stdout.strip():
        raise RuntimeError(f"Live MCP command exited with code {proc.returncode}: {proc.stderr.strip()}")

    for line in proc.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and msg.get("id") == 2:
            if "error" in msg:
                raise RuntimeError(f"MCP tools/call returned error: {msg['error']}")
            if "result" in msg:
                return unwrap_mcp_payload(msg["result"])

    raise RuntimeError(
        f"Did not receive tools/call response (id=2) from MCP server. stdout={proc.stdout[:400]!r}"
    )


def _has_nonempty_delta(ev: dict[str, Any]) -> bool:
    delta = ev.get("delta")
    if isinstance(delta, dict):
        for k in MAGNITUDE_DELTA_KEYS:
            val = delta.get(k)
            if val is not None and val != "" and val != [] and val != {}:
                return True
    for k in MAGNITUDE_DELTA_KEYS:
        val = ev.get(k)
        if val is not None and val != "" and val != [] and val != {}:
            return True
    return False


def _has_task_metric_delta(ev: dict[str, Any], root: dict[str, Any]) -> bool:
    containers = [ev, ev.get("causal_impact"), ev.get("task_metric_delta"), root, root.get("task_metric_delta")]
    for box in containers:
        if not isinstance(box, dict):
            continue
        for key in TASK_METRIC_DELTA_KEYS:
            if key not in box:
                continue
            val = box[key]
            if key == "goals_changed" and isinstance(val, list) and len(val) > 0:
                if all(isinstance(g, dict) and "before" in g and "after" in g for g in val):
                    return True
            elif isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val)):
                return True
            elif isinstance(val, dict) and len(val) > 0:
                return True
    return False


def validate_poll_human_payload(
    payload: dict[str, Any],
    *,
    count_tokens: Callable[[str], int],
    limit: int = DEFAULT_TOKEN_LIMIT,
) -> dict[str, Any]:
    """Validate token budget (< 300 o200k_base tokens) and all 4 semantic dimensions."""
    wire = compact_json(payload)
    total_tokens = count_tokens(wire)
    total_bytes = len(wire.encode("utf-8"))

    errors: list[str] = []
    budget_ok = total_tokens < limit
    if not budget_ok:
        errors.append(f"Token budget exceeded: {total_tokens} >= {limit} tokens")

    interventions = payload.get("human_interventions", payload.get("interventions", []))
    if not isinstance(interventions, list) or len(interventions) == 0:
        errors.append("Payload must contain non-empty 'human_interventions' list.")
        interventions = []

    has_types = len(interventions) > 0
    has_targets = len(interventions) > 0
    has_magnitude_deltas = len(interventions) > 0
    has_task_metric_deltas = len(interventions) > 0

    detected_types: list[str] = []
    detected_targets: list[str] = []

    for idx, ev in enumerate(interventions):
        if not isinstance(ev, dict):
            errors.append(f"Intervention[{idx}] is not a JSON object.")
            has_types = has_targets = has_magnitude_deltas = has_task_metric_deltas = False
            continue

        # 1. Intervention type
        kind = ev.get("kind") or ev.get("type")
        if not isinstance(kind, str) or not kind.strip():
            has_types = False
            errors.append(f"Intervention[{idx}] missing intervention type ('kind'/'type').")
        else:
            kind_norm = kind.strip().lower()
            detected_types.append(kind_norm)
            if kind_norm not in KNOWN_INTERVENTION_TYPES:
                has_types = False
                errors.append(f"Intervention[{idx}] unrecognized intervention type: {kind!r}")

        # 2. Target entity / body / joint identifier
        target = ev.get("entity") or ev.get("target") or ev.get("body") or ev.get("joint")
        if isinstance(target, str) and target.strip():
            detected_targets.append(target.strip())
        elif isinstance(target, list) and target and all(isinstance(t, str) and t.strip() for t in target):
            detected_targets.extend(t.strip() for t in target)
        else:
            has_targets = False
            errors.append(f"Intervention[{idx}] missing target entity/body/joint identifier.")

        # 3. Displacement / impulse / parameter Delta
        if not _has_nonempty_delta(ev):
            has_magnitude_deltas = False
            errors.append(
                f"Intervention[{idx}] missing displacement/impulse/parameter Delta "
                f"(expected one of {', '.join(MAGNITUDE_DELTA_KEYS[:6])})."
            )

        # 4. Pre- vs post-intervention task metric Delta
        if not _has_task_metric_delta(ev, payload):
            has_task_metric_deltas = False
            errors.append(
                f"Intervention[{idx}] missing pre- vs post-intervention task metric Delta "
                f"(e.g. goals_changed, goal_delta, ee_pos_err_delta_m, success_delta)."
            )

    semantics_ok = has_types and has_targets and has_magnitude_deltas and has_task_metric_deltas
    passed = budget_ok and semantics_ok and len(errors) == 0

    return {
        "passed": passed,
        "limit": limit,
        "total_tokens": total_tokens,
        "remaining_margin": limit - total_tokens,
        "budget_utilization_pct": round((total_tokens / float(limit)) * 100.0, 2),
        "total_bytes": total_bytes,
        "budget_ok": budget_ok,
        "intervention_count": len(interventions),
        "detected_types": detected_types,
        "detected_targets": detected_targets,
        "semantic_checks": {
            "intervention_types": has_types,
            "target_entities": has_targets,
            "displacement_or_param_delta": has_magnitude_deltas,
            "task_metric_delta": has_task_metric_deltas,
        },
        "errors": errors,
    }


def make_compact_positive_payload() -> dict[str, Any]:
    """Realistic PRD §3.2 `poll_human` payload covering drag_perturb + human_takeover (< 300 tokens)."""
    return {
        "branch": "main",
        "human_interventions": [
            {
                "event_id": "evt_0089",
                "kind": "drag_perturb",
                "step_range": [620, 695],
                "entity": "cup",
                "delta": {"pos_m": [0.062, 0.038, 0.0], "peak_applied_force_N": 4.8},
                "causal_impact": {
                    "goals_changed": [{"goal": "lifted", "before": True, "after": False}],
                    "ee_pos_err_delta_m": 0.073,
                },
            },
            {
                "event_id": "evt_0104",
                "kind": "human_takeover",
                "step_range": [750, 980],
                "entity": "arm",
                "delta": {
                    "ee_displacement_m": [0.058, 0.041, -0.025],
                    "takeover_span": {"handoff_ms": 200, "reset_chunk": True},
                },
                "causal_impact": {
                    "goals_changed": [{"goal": "grasped", "before": False, "after": True}],
                    "ee_pos_err_delta_m": -0.069,
                },
            },
        ],
    }


def run_self_test(
    *,
    count_tokens: Callable[[str], int],
    tokenizer_label: str,
    exact_tok: bool,
    limit: int = DEFAULT_TOKEN_LIMIT,
) -> tuple[dict[str, Any], int]:
    # 1. Positive direct payload
    pos_payload = make_compact_positive_payload()
    pos_res = validate_poll_human_payload(pos_payload, count_tokens=count_tokens, limit=limit)

    # 2. Positive live stdio JSON-RPC 2.0 probe against tiny inline mock MCP server
    mock_server_code = (
        "import json, sys\n"
        f"PAYLOAD = json.loads({json.dumps(compact_json(pos_payload))})\n"
        "for line in sys.stdin:\n"
        "    line = line.strip()\n"
        "    if not line: continue\n"
        "    req = json.loads(line)\n"
        "    m = req.get('method')\n"
        "    if m == 'initialize':\n"
        "        print(json.dumps({'jsonrpc':'2.0','id':req['id'],'result':{'protocolVersion':'2024-11-05','capabilities':{}}}), flush=True)\n"
        "    elif m == 'tools/call':\n"
        "        print(json.dumps({'jsonrpc':'2.0','id':req['id'],'result':{'content':[{'type':'text','text':json.dumps(PAYLOAD)}]}}), flush=True)\n"
    )
    mock_cmd = f"{shlex.quote(sys.executable)} -c {shlex.quote(mock_server_code)}"
    probed_payload = probe_live_poll_human(mock_cmd)
    stdio_res = validate_poll_human_payload(probed_payload, count_tokens=count_tokens, limit=limit)

    # 3. Negative test 1: oversized verbose payload (>= 300 tokens)
    oversized_payload = make_compact_positive_payload()
    oversized_payload["human_interventions"][0]["verbose_trace_dump"] = [
        {
            "sim_step": 620 + k,
            "qpos_debug": [round(0.01 * k, 4), round(-0.02 * k, 4), 0.31415],
            "note": "raw per-frame debug dump that violates Actua low-token semantic summary budget",
        }
        for k in range(18)
    ]
    neg_over_res = validate_poll_human_payload(oversized_payload, count_tokens=count_tokens, limit=limit)
    neg_over_caught = (not neg_over_res["passed"]) and (not neg_over_res["budget_ok"])

    # 4. Negative test 2: missing target entity & missing task metric delta
    incomplete_payload = {
        "branch": "main",
        "human_interventions": [
            {
                "event_id": "evt_bad_1",
                "kind": "drag_perturb",
                "step_range": [100, 120],
                "delta": {"pos_m": [0.05, 0.0, 0.0]},
            }
        ],
    }
    neg_inc_res = validate_poll_human_payload(incomplete_payload, count_tokens=count_tokens, limit=limit)
    sem = neg_inc_res["semantic_checks"]
    neg_inc_caught = (
        (not neg_inc_res["passed"])
        and (not sem["target_entities"])
        and (not sem["task_metric_delta"])
    )

    overall_passed = pos_res["passed"] and stdio_res["passed"] and neg_over_caught and neg_inc_caught
    report = {
        "tool": "verify_human_diff_budget",
        "gate": "M3 Gate 3 (Human Diff < 300 Token Budget & Semantic Completeness)",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "tokenizer": tokenizer_label,
        "exact_o200k_base": exact_tok,
        "limit": limit,
        "positive_payload": pos_res,
        "positive_stdio_probe": stdio_res,
        "negative_oversized_payload": {
            "passed": neg_over_caught,
            "total_tokens": neg_over_res["total_tokens"],
            "limit": limit,
        },
        "negative_missing_semantics": {
            "passed": neg_inc_caught,
            "semantic_checks": sem,
            "errors": neg_inc_res["errors"],
        },
        "passed": overall_passed,
    }

    print(
        f"  [{'PASS' if pos_res['passed'] else 'FAIL'}] Compact poll_human payload: "
        f"{pos_res['total_tokens']}/{limit} tokens ({tokenizer_label}, margin={pos_res['remaining_margin']}), "
        f"types={pos_res['detected_types']}, targets={pos_res['detected_targets']}"
    )
    print(
        f"  [{'PASS' if stdio_res['passed'] else 'FAIL'}] Live MCP stdio JSON-RPC 2.0 --cmd probe: "
        f"{stdio_res['total_tokens']}/{limit} tokens"
    )
    print(
        f"  [{'PASS' if neg_over_caught else 'FAIL'}] Negative oversized payload: "
        f"rejected ({neg_over_res['total_tokens']} >= {limit} tokens)"
    )
    print(
        f"  [{'PASS' if neg_inc_caught else 'FAIL'}] Negative missing target/metric-delta payload: "
        f"rejected ({len(neg_inc_res['errors'])} semantic violations)"
    )
    print(f"{'PASS' if overall_passed else 'FAIL'}: Human Diff token budget self-test completed.")
    return report, (0 if overall_passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    pos = report["positive_payload"]
    sem = pos["semantic_checks"]
    lines = [
        f"### M3 Gate 3 — `intervene(action=\"poll_human\")` Token Budget & Semantics — **{verdict}**",
        "",
        f"- **Mode**: `{report['mode']}`",
        f"- **Tokenizer**: `{report['tokenizer']}`",
        f"- **Hard Token Budget**: **`{pos['total_tokens']}`** / `{pos['limit']}` tokens "
        f"(margin: `{pos['remaining_margin']}`, `{pos['budget_utilization_pct']:.1f}%` used, `{pos['total_bytes']}` B)",
        f"- **Semantic Completeness**: types=`{sem['intervention_types']}` (`{pos['detected_types']}`), "
        f"targets=`{sem['target_entities']}` (`{pos['detected_targets']}`), "
        f"displacement/param_delta=`{sem['displacement_or_param_delta']}`, "
        f"task_metric_delta=`{sem['task_metric_delta']}`",
    ]
    if report["mode"] == "self_test":
        lines.extend(
            [
                f"- **Stdio JSON-RPC 2.0 Probe**: `{'PASS' if report['positive_stdio_probe']['passed'] else 'FAIL'}` "
                f"(`{report['positive_stdio_probe']['total_tokens']}` tokens)",
                f"- **Negative Oversized Payload**: `{'PASS' if report['negative_oversized_payload']['passed'] else 'FAIL'}` "
                f"(`{report['negative_oversized_payload']['total_tokens']}` >= `{report['limit']}` tokens rejected)",
                f"- **Negative Missing Semantics**: `{'PASS' if report['negative_missing_semantics']['passed'] else 'FAIL'}`",
            ]
        )
    if pos.get("errors"):
        lines.append("- **Violations**:")
        for err in pos["errors"]:
            lines.append(f"  - {err}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify M3 Gate 3: intervene(action='poll_human') < 300 o200k_base tokens & semantic completeness."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Validate compact positive payload, inline stdio MCP probe, oversized payload, and missing semantics.",
    )
    parser.add_argument("--input", type=str, default=None, help="Path to poll_human JSON file, or '-' for stdin.")
    parser.add_argument(
        "--cmd",
        type=str,
        default=None,
        help="Live MCP stdio server command to probe via tools/call intervene(action='poll_human').",
    )
    parser.add_argument("--branch", type=str, default=None, help="Optional branch argument for --cmd poll_human.")
    parser.add_argument("--since-event-id", type=str, default=None, help="Optional cursor for --cmd poll_human.")
    parser.add_argument("--timeout-s", type=float, default=10.0, help="Timeout in seconds for --cmd probe.")
    parser.add_argument("--limit", type=int, default=DEFAULT_TOKEN_LIMIT, help="Strict token limit (< limit; default: 300).")
    parser.add_argument(
        "--strict-tokenizer",
        action="store_true",
        help="Require exact tiktoken o200k_base encoding (fail with exit code 2 if unavailable; enforced in CI).",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    count_tokens, tokenizer_label, exact_tok = build_tokenizer(strict=args.strict_tokenizer)

    if args.self_test:
        report, rc = run_self_test(
            count_tokens=count_tokens,
            tokenizer_label=tokenizer_label,
            exact_tok=exact_tok,
            limit=args.limit,
        )
    elif args.cmd or args.input is not None:
        if args.cmd:
            source = f"live-mcp:{args.cmd}"
            payload = probe_live_poll_human(
                args.cmd,
                branch=args.branch,
                since_event_id=args.since_event_id,
                timeout_s=args.timeout_s,
            )
        elif args.input == "-":
            source = "stdin"
            payload = unwrap_mcp_payload(json.load(sys.stdin))
        else:
            in_path = Path(args.input)
            source = str(in_path)
            payload = unwrap_mcp_payload(json.loads(in_path.read_text(encoding="utf-8")))

        res = validate_poll_human_payload(payload, count_tokens=count_tokens, limit=args.limit)
        report = {
            "tool": "verify_human_diff_budget",
            "gate": "M3 Gate 3 (Human Diff < 300 Token Budget & Semantic Completeness)",
            "mode": "live",
            "source": source,
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "tokenizer": tokenizer_label,
            "exact_o200k_base": exact_tok,
            "limit": args.limit,
            "positive_payload": res,
            "passed": res["passed"],
        }
        print(
            f"{'PASS' if res['passed'] else 'FAIL'}: poll_human validation "
            f"({res['total_tokens']}/{args.limit} tokens, {tokenizer_label})."
        )
        rc = 0 if res["passed"] else 1
    else:
        print("ERROR: Specify --self-test, --input <path|->, or --cmd '<actua mcp cmd>'.", file=sys.stderr)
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
