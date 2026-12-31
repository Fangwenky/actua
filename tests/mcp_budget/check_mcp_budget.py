#!/usr/bin/env python3
"""Enforce Actua MCP tools/list o200k_base token budget (< 1,000 tokens).

Supports:
  - Baseline or exported JSON file via `--input <path>` (or `-` for stdin).
  - Live MCP stdio server probing via `--cmd "actua mcp --root ."` (sends MCP 2024-11-05
    `initialize`, `notifications/initialized`, and `tools/list` JSON-RPC 2.0 frames).
  - Exact `tiktoken.get_encoding("o200k_base")` counting (enforced in CI via `--strict-tokenizer`).
  - Optional `--json-out` and `--markdown-out` reports.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Any, Callable

DEFAULT_EXPECTED_TOOLS = ["define", "simulate", "observe", "intervene", "export"]
DEFAULT_LIMIT = 1000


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
                "ERROR: `tiktoken` is required for exact `o200k_base` token counting.\n"
                "Install it with `pip install tiktoken` or run via `uv run --with tiktoken python3 ...`.\n"
                "For local non-authoritative inspection only, pass `--allow-fallback`.",
                file=sys.stderr,
            )
            raise SystemExit(2)

        # Conservative local fallback approximation when tiktoken is unavailable offline.
        def approx_count(text: str) -> int:
            pieces = re.findall(r"[A-Za-z0-9_]+|[^\sA-Za-z0-9_]", text)
            return max(len(pieces), math.ceil(len(text.encode("utf-8")) / 3.5))

        print(
            "WARNING: `tiktoken` is not installed; using approximate local fallback tokenizer "
            "(NOT authoritative o200k_base). Install `tiktoken` for exact gating.",
            file=sys.stderr,
        )
        return approx_count, "approx_fallback (install tiktoken for exact o200k_base)", False


def probe_live_mcp(cmd: str, timeout_s: float) -> dict[str, Any]:
    argv = shlex.split(cmd)
    requests = [
        {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "actua-mcp-budget-gate", "version": "1.0.0"},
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
            "method": "tools/list",
            "params": {},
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
        raise RuntimeError(
            f"Live MCP command exited with code {proc.returncode}: {proc.stderr.strip()}"
        )
    for line in proc.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and msg.get("id") == 2 and "result" in msg:
            return msg["result"]
    raise RuntimeError(
        f"Did not receive tools/list response (id=2) from MCP server. stdout={proc.stdout[:400]!r}"
    )


def normalize_tools_payload(raw: Any) -> dict[str, Any]:
    if isinstance(raw, list):
        return {"tools": raw}
    if isinstance(raw, dict):
        if "result" in raw and isinstance(raw["result"], dict) and "tools" in raw["result"]:
            return {"tools": raw["result"]["tools"]}
        if "tools" in raw and isinstance(raw["tools"], list):
            return {"tools": raw["tools"]}
    raise ValueError(
        "Unsupported MCP tools/list JSON payload; expected `{\"tools\": [...]}` or JSON-RPC response."
    )


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [
        f"## Actua MCP `tools/list` Token Budget Report — **{verdict}**",
        "",
        f"- **Source**: `{report['source']}`",
        f"- **Tokenizer**: `{report['tokenizer']}`",
        f"- **Hard Gate**: `< {report['limit']}` tokens (compact wire JSON)",
        f"- **Total Tokens**: **`{report['total_tokens']}`** / `{report['limit']}` "
        f"(margin: `{report['remaining_margin']}` tokens, `{report['budget_utilization_pct']:.1f}%` used)",
        f"- **Total Bytes (UTF-8 compact)**: `{report['total_bytes']}` B",
        f"- **Tool Set Check**: `{report['tool_set_status']}`",
        "",
        "| Tool | Tokens (`o200k`) | Bytes (UTF-8) | Share of Budget |",
        "| :--- | ---: | ---: | ---: |",
    ]
    for item in report["per_tool"]:
        lines.append(
            f"| `{item['name']}` | {item['tokens']} | {item['bytes']} | {item['pct_of_limit']:.1f}% |"
        )
    lines.append(
        f"| *(JSON envelope & separators overhead)* | {report['overhead_tokens']} | "
        f"{report['overhead_bytes']} | {report['overhead_pct_of_limit']:.1f}% |"
    )
    lines.append(
        f"| **Total (`tools/list`)** | **{report['total_tokens']}** | **{report['total_bytes']}** | "
        f"**{report['budget_utilization_pct']:.1f}%** |"
    )
    if report["errors"]:
        lines.append("")
        lines.append("### Gate Violations")
        for err in report["errors"]:
            lines.append(f"- {err}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Gate Actua MCP tools/list schema token budget (< 1,000 o200k_base tokens)."
    )
    parser.add_argument(
        "--input",
        type=str,
        default=str(Path(__file__).resolve().parent / "tools_list_baseline.json"),
        help="Path to tools/list JSON file, or '-' for stdin.",
    )
    parser.add_argument(
        "--cmd",
        type=str,
        default=None,
        help="Optional live MCP stdio server command to probe (e.g., 'actua mcp --root .').",
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=10.0,
        help="Timeout in seconds for --cmd live MCP probing.",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=DEFAULT_LIMIT,
        help="Strict upper bound (gate passes iff total_tokens < limit; default: 1000).",
    )
    parser.add_argument(
        "--expected-tools",
        type=str,
        default=",".join(DEFAULT_EXPECTED_TOOLS),
        help="Comma-separated exact tool names required by docs/alignment.md.",
    )
    parser.add_argument(
        "--no-tool-check",
        action="store_true",
        help="Skip verifying exact 5-primitive tool names.",
    )
    parser.add_argument(
        "--strict-tokenizer",
        action="store_true",
        help="Fail if tiktoken is unavailable (enforced in CI).",
    )
    parser.add_argument(
        "--allow-fallback",
        action="store_true",
        help="Allow approximate local fallback if tiktoken is missing.",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON breakdown report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown breakdown report.")
    args = parser.parse_args()

    strict_tok = args.strict_tokenizer or not args.allow_fallback
    count_tokens, tokenizer_label, exact_tok = build_tokenizer(strict=strict_tok)

    if args.cmd:
        source_label = f"live-mcp:{args.cmd}"
        raw_payload = probe_live_mcp(args.cmd, args.timeout_s)
    elif args.input == "-":
        source_label = "stdin"
        raw_payload = json.load(sys.stdin)
    else:
        in_path = Path(args.input)
        source_label = str(in_path)
        raw_payload = json.loads(in_path.read_text(encoding="utf-8"))

    payload = normalize_tools_payload(raw_payload)
    tools: list[dict[str, Any]] = payload["tools"]

    wire_text = compact_json(payload)
    total_tokens = count_tokens(wire_text)
    total_bytes = len(wire_text.encode("utf-8"))

    per_tool = []
    sum_tool_tokens = 0
    sum_tool_bytes = 0
    for tool in tools:
        t_wire = compact_json(tool)
        t_tokens = count_tokens(t_wire)
        t_bytes = len(t_wire.encode("utf-8"))
        sum_tool_tokens += t_tokens
        sum_tool_bytes += t_bytes
        per_tool.append(
            {
                "name": tool.get("name", "<unnamed>"),
                "tokens": t_tokens,
                "bytes": t_bytes,
                "pct_of_limit": (t_tokens / args.limit) * 100.0,
            }
        )

    overhead_tokens = total_tokens - sum_tool_tokens
    overhead_bytes = total_bytes - sum_tool_bytes

    errors: list[str] = []
    tool_names = [t.get("name") for t in tools]
    tool_set_status = "skipped"
    if not args.no_tool_check:
        expected = [x.strip() for x in args.expected_tools.split(",") if x.strip()]
        if set(tool_names) != set(expected) or len(tool_names) != len(expected):
            tool_set_status = f"MISMATCH (got {tool_names}, expected {expected})"
            errors.append(
                f"MCP tool set mismatch per docs/alignment.md: got {tool_names}, expected {expected}"
            )
        else:
            tool_set_status = f"OK ({', '.join(tool_names)})"

    if total_tokens >= args.limit:
        errors.append(
            f"MCP tools/list token budget exceeded: {total_tokens} >= {args.limit} ({tokenizer_label})"
        )

    report = {
        "source": source_label,
        "tokenizer": tokenizer_label,
        "exact_o200k_base": exact_tok,
        "limit": args.limit,
        "total_tokens": total_tokens,
        "remaining_margin": args.limit - total_tokens,
        "budget_utilization_pct": (total_tokens / args.limit) * 100.0,
        "total_bytes": total_bytes,
        "overhead_tokens": overhead_tokens,
        "overhead_bytes": overhead_bytes,
        "overhead_pct_of_limit": (overhead_tokens / args.limit) * 100.0,
        "per_tool": per_tool,
        "tool_set_status": tool_set_status,
        "passed": len(errors) == 0,
        "errors": errors,
    }

    md = render_markdown(report)
    print(md)

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(md, encoding="utf-8")

    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
