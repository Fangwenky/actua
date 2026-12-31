#!/usr/bin/env python3
"""Validate Actua DSL v0.1 Physics Lint negative fixtures and manifest.

Modes:
  1. Manifest & fixture self-validation (default):
     - Verifies the 13-rule PRD Section 2.4 Physics Lint registry in manifest.json.
     - Verifies all 4 mandatory M1 failure categories have fixtures on disk.
     - Runs lightweight static AST/geometry checks on each .actua fixture to confirm
       it cleanly encodes the intended fault without syntax defects.
  2. Live CLI verification (--actua-bin <path> or --auto-detect when binary exists):
     - Invokes `actua lint --strict --format json <fixture>` on every negative fixture.
     - Asserts non-zero exit status, strict rollback semantics (if envelope present),
       and emission of every expected Diagnostic (code, severity, entity, message, hint).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

EXPECTED_REGISTRY_CODES = [
    "PHY-E001",
    "PHY-E002",
    "PHY-E003",
    "PHY-E004",
    "PHY-E005",
    "PHY-E006",
    "PHY-E007",
    "PHY-W001",
    "PHY-W002",
    "PHY-W003",
    "PHY-W004",
    "PHY-W005",
    "PHY-W006",
]

MANDATORY_CATEGORIES = {
    "initial_penetration": "PHY-E001",
    "negative_mass_or_invalid_inertia": "PHY-E002",
    "joint_limit_conflict": "PHY-E003",
    "oversized_timestep_instability": "PHY-E005",
}


def parse_length_m(token: str) -> float:
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*(mm|cm|m)?", token.strip())
    if not m:
        raise ValueError(f"Unsupported length token: {token!r}")
    val = float(m.group(1))
    unit = m.group(2) or "m"
    scale = {"m": 1.0, "cm": 0.01, "mm": 0.001}[unit]
    return val * scale


def parse_time_s(token: str) -> float:
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*(ms|us|s)?", token.strip())
    if not m:
        raise ValueError(f"Unsupported time token: {token!r}")
    val = float(m.group(1))
    unit = m.group(2) or "s"
    scale = {"s": 1.0, "ms": 1e-3, "us": 1e-6}[unit]
    return val * scale


def parse_angle_deg(token: str) -> float:
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*(deg|rad)?", token.strip())
    if not m:
        raise ValueError(f"Unsupported angle token: {token!r}")
    val = float(m.group(1))
    unit = m.group(2) or "deg"
    return val if unit == "deg" else math.degrees(val)


def parse_mass_kg(token: str) -> float:
    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?)\s*(kg|g)?", token.strip())
    if not m:
        raise ValueError(f"Unsupported mass token: {token!r}")
    val = float(m.group(1))
    unit = m.group(2) or "kg"
    return val if unit == "kg" else val * 1e-3


def strip_comments(source: str) -> str:
    lines = []
    for line in source.splitlines():
        if "#" in line:
            line = line.split("#", 1)[0]
        lines.append(line)
    return "\n".join(lines)


def validate_fixture_source(fixture_path: Path, expected_code: str) -> list[str]:
    """Perform structural DSL v0.1 checks and verify the intended defect is present."""
    errors: list[str] = []
    if not fixture_path.is_file():
        return [f"Missing fixture file: {fixture_path}"]
    if fixture_path.suffix != ".actua":
        errors.append(f"Fixture {fixture_path.name} must use .actua extension per PRD Section 2.3")

    raw = fixture_path.read_text(encoding="utf-8")
    cleaned = strip_comments(raw)

    # Check balanced braces and parentheses.
    for open_ch, close_ch in (("{", "}"), ("(", ")"), ("[", "]")):
        if cleaned.count(open_ch) != cleaned.count(close_ch):
            errors.append(
                f"{fixture_path.name}: unbalanced delimiters {open_ch!r}/{close_ch!r}"
            )

    world_match = re.search(r"\bworld\s*\{([^}]*)\}", cleaned, re.DOTALL)
    if not world_match:
        errors.append(f"{fixture_path.name}: missing required `world {{ ... }}` block")
        return errors

    world_body = world_match.group(1)
    dt_match = re.search(r"\bdt\s*:\s*([0-9.eE+-]+\s*(?:ms|us|s)?)", world_body)
    if not dt_match:
        errors.append(f"{fixture_path.name}: missing `dt` in world block")
    if not re.search(r"\bseed\s*:\s*\d+", world_body):
        errors.append(f"{fixture_path.name}: missing deterministic `seed` in world block")

    # Fault-specific structural verification to guarantee each negative fixture truly encodes its bug.
    if expected_code == "PHY-E001":
        # Verify at least two box entities with explicit at(...) coordinates overlap along Z by > 2mm.
        boxes: dict[str, tuple[float, float]] = {}
        entity_blocks = re.finditer(
            r"^\s*([a-zA-Z_]\w*)\s*=\s*box\(([^)]+)\)(.*?)(?=\n\s*(?:[a-zA-Z_]\w*\s*=|joint\b|goal\b|param\b)|\Z)",
            cleaned,
            re.MULTILINE | re.DOTALL,
        )
        for em in entity_blocks:
            name = em.group(1)
            dims = [d.strip() for d in em.group(2).split(",")]
            rest = em.group(3)
            at_m = re.search(r"\|\s*at\(([^)]+)\)", rest)
            if len(dims) == 3 and at_m:
                hz = parse_length_m(dims[2]) / 2.0
                coords = [c.strip() for c in at_m.group(1).split(",")]
                if len(coords) == 3:
                    cz = parse_length_m(coords[2])
                    boxes[name] = (cz - hz, cz + hz)
        max_pen = 0.0
        box_names = list(boxes.keys())
        for i in range(len(box_names)):
            for j in range(i + 1, len(box_names)):
                lo_a, hi_a = boxes[box_names[i]]
                lo_b, hi_b = boxes[box_names[j]]
                overlap = min(hi_a, hi_b) - max(lo_a, lo_b)
                if overlap > max_pen:
                    max_pen = overlap
        if max_pen <= 0.002:
            errors.append(
                f"{fixture_path.name}: expected Z interpenetration > 2mm for PHY-E001, found {max_pen * 1000:.2f}mm"
            )

    elif expected_code == "PHY-E002":
        mass_matches = re.findall(r"\|\s*mass\(([^)]+)\)", cleaned)
        if not mass_matches:
            errors.append(f"{fixture_path.name}: expected `mass(...)` modifier for PHY-E002")
        else:
            masses = [parse_mass_kg(m) for m in mass_matches]
            if not any(val <= 0.0 for val in masses):
                errors.append(
                    f"{fixture_path.name}: expected non-positive mass <= 0 for PHY-E002, got {masses}"
                )

    elif expected_code == "PHY-E003":
        joint_match = re.search(r"\bjoint\s+([a-zA-Z_]\w*)\s*:\s*([a-zA-Z_]\w*)\(([^;]+)\)", cleaned)
        if not joint_match:
            errors.append(f"{fixture_path.name}: expected `joint <name>: <type>(...)` for PHY-E003")
        else:
            jargs = joint_match.group(3)
            lim_m = re.search(r"limit\s*=\s*\(\s*([^,]+)\s*,\s*([^)]+)\s*\)", jargs)
            q0_m = re.search(r"q0\s*=\s*([+-]?[0-9.]+\s*(?:deg|rad)?)", jargs)
            if not lim_m:
                errors.append(f"{fixture_path.name}: joint missing `limit=(min, max)` for PHY-E003")
            else:
                lmin = parse_angle_deg(lim_m.group(1))
                lmax = parse_angle_deg(lim_m.group(2))
                q0_bad = False
                if q0_m:
                    q0 = parse_angle_deg(q0_m.group(1))
                    q0_bad = q0 < min(lmin, lmax) or q0 > max(lmin, lmax)
                if not (lmin >= lmax or q0_bad):
                    errors.append(
                        f"{fixture_path.name}: expected limit_min >= limit_max or q0 out of range for PHY-E003"
                    )

    elif expected_code == "PHY-E005":
        if dt_match:
            dt_s = parse_time_s(dt_match.group(1))
            kp_m = re.search(r"\bkp\s*=\s*([0-9.eE+-]+)", cleaned)
            mass_m = re.search(r"\|\s*mass\(([^)]+)\)", cleaned)
            cfl_ok = False
            if kp_m and mass_m:
                kp = float(kp_m.group(1))
                m_kg = parse_mass_kg(mass_m.group(1))
                if m_kg > 0:
                    omega = math.sqrt(kp / m_kg)
                    if omega * dt_s > 1.2:
                        cfl_ok = True
            if not (dt_s >= 0.05 or cfl_ok):
                errors.append(
                    f"{fixture_path.name}: expected oversized dt or omega_max*dt > 1.2 for PHY-E005 (dt={dt_s}s)"
                )

    return errors


def validate_manifest(manifest_path: Path) -> tuple[dict[str, Any], list[str]]:
    errors: list[str] = []
    data = json.loads(manifest_path.read_text(encoding="utf-8"))

    # 1. Verify 13-rule Physics Lint registry completeness.
    registry = data.get("physics_lint_registry", [])
    registry_by_code = {entry["code"]: entry for entry in registry if "code" in entry}
    if len(registry) != 13:
        errors.append(f"Expected exactly 13 Physics Lint rules in registry, found {len(registry)}")
    for code in EXPECTED_REGISTRY_CODES:
        if code not in registry_by_code:
            errors.append(f"Missing PRD Section 2.4 Physics Lint rule {code} from manifest registry")
        else:
            expected_sev = "error" if code.startswith("PHY-E") else "warn"
            if registry_by_code[code].get("severity") != expected_sev:
                errors.append(
                    f"Rule {code} severity mismatch: expected {expected_sev!r}, got {registry_by_code[code].get('severity')!r}"
                )

    # 2. Verify Diagnostic contract required fields per PRD Section 3.3.
    contract = data.get("diagnostic_contract", {})
    req_fields = set(contract.get("required_fields", []))
    for field in ("code", "severity", "category", "entity", "message", "hint"):
        if field not in req_fields:
            errors.append(f"Diagnostic contract missing required field {field!r}")

    # 3. Verify all 4 mandatory negative failure categories and fixtures.
    fixtures = data.get("fixtures", [])
    seen_categories: dict[str, str] = {}
    base_dir = manifest_path.parent
    for fx in fixtures:
        cat = fx.get("mandatory_category")
        fx_file = base_dir / fx.get("file", "")
        diags = fx.get("expected_diagnostics", [])
        if not diags:
            errors.append(f"Fixture {fx.get('id')} has empty expected_diagnostics")
            continue

        if fx.get("strict") is not True or fx.get("expected_exit_nonzero") is not True:
            errors.append(f"Fixture {fx.get('id')} must enforce strict=true and expected_exit_nonzero=true")
        if fx.get("expected_committed") is not False or fx.get("expected_rolled_back") is not True:
            errors.append(
                f"Fixture {fx.get('id')} must expect committed=false and rolled_back=true"
            )

        primary = diags[0]
        code = primary.get("code")
        if code not in registry_by_code:
            errors.append(f"Fixture {fx.get('id')} references unknown lint code {code!r}")
        else:
            if primary.get("severity") != registry_by_code[code]["severity"]:
                errors.append(f"Fixture {fx.get('id')} severity does not match registry for {code}")
            if primary.get("category") != registry_by_code[code]["category"]:
                errors.append(f"Fixture {fx.get('id')} category does not match registry for {code}")

        if cat in MANDATORY_CATEGORIES:
            seen_categories[cat] = code
            if code != MANDATORY_CATEGORIES[cat]:
                errors.append(
                    f"Mandatory category {cat!r} expected code {MANDATORY_CATEGORIES[cat]!r}, got {code!r}"
                )

        errors.extend(validate_fixture_source(fx_file, code))

    for cat, expected_code in MANDATORY_CATEGORIES.items():
        if cat not in seen_categories:
            errors.append(
                f"Missing mandatory M1 negative fixture category {cat!r} (expected {expected_code})"
            )

    return data, errors


def detect_actua_binary(explicit: str | None, auto_detect: bool) -> Path | None:
    if explicit:
        p = Path(explicit)
        if p.is_file():
            return p
        resolved = shutil.which(explicit)
        if resolved:
            return Path(resolved)
        return p  # caller will report missing explicit binary

    env_bin = os.environ.get("ACTUA_BIN")
    if env_bin:
        p = Path(env_bin)
        if p.is_file():
            return p

    if not auto_detect:
        return None

    repo_root = Path(__file__).resolve().parents[2]
    candidates = [
        repo_root / "target" / "release" / "actua",
        repo_root / "target" / "debug" / "actua",
    ]
    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which("actua")
    return Path(found) if found else None


def extract_diagnostics(payload: Any) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
    if isinstance(payload, list):
        return [d for d in payload if isinstance(d, dict)], None
    if isinstance(payload, dict):
        for key in ("lints", "diagnostics", "errors"):
            if isinstance(payload.get(key), list):
                return payload[key], payload
    raise ValueError("Unsupported lint JSON output structure; expected array or object with 'lints'/'diagnostics'")


def run_live_binary(
    actua_bin: Path,
    manifest: dict[str, Any],
    manifest_dir: Path,
    lint_args: list[str],
) -> tuple[list[dict[str, Any]], list[str]]:
    errors: list[str] = []
    results: list[dict[str, Any]] = []

    if not actua_bin.is_file():
        return results, [f"Configured actua binary not found: {actua_bin}"]

    for fx in manifest["fixtures"]:
        fx_path = manifest_dir / fx["file"]
        cmd = [str(actua_bin), *lint_args, str(fx_path)]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
        fx_errors: list[str] = []

        if fx.get("expected_exit_nonzero", True) and proc.returncode == 0:
            fx_errors.append(f"Expected non-zero exit code under strict lint, got 0 (cmd={' '.join(cmd)})")

        raw_out = proc.stdout.strip() or proc.stderr.strip()
        diagnostics: list[dict[str, Any]] = []
        envelope: dict[str, Any] | None = None
        try:
            parsed = json.loads(raw_out)
            diagnostics, envelope = extract_diagnostics(parsed)
        except Exception as exc:
            fx_errors.append(f"Failed to parse JSON diagnostic output: {exc} | raw={raw_out[:300]!r}")

        if envelope is not None:
            if "committed" in envelope and envelope["committed"] is not False:
                fx_errors.append(f"Expected committed=false, got {envelope['committed']!r}")
            if "rolled_back" in envelope and envelope["rolled_back"] is not True:
                fx_errors.append(f"Expected rolled_back=true, got {envelope['rolled_back']!r}")

        for exp in fx["expected_diagnostics"]:
            acceptable_entities = set(exp.get("acceptable_entities", [exp["entity"]]))
            matching = [
                d
                for d in diagnostics
                if d.get("code") == exp["code"]
                and str(d.get("severity", "")).lower() == exp["severity"].lower()
            ]
            if not matching:
                fx_errors.append(
                    f"Missing expected diagnostic code={exp['code']} severity={exp['severity']}; "
                    f"observed={[ (d.get('code'), d.get('severity')) for d in diagnostics ]}"
                )
                continue
            matched = matching[0]
            if matched.get("entity") and matched.get("entity") not in acceptable_entities:
                fx_errors.append(
                    f"Diagnostic {exp['code']} entity mismatch: got {matched.get('entity')!r}, "
                    f"expected one of {sorted(acceptable_entities)}"
                )
            for req in ("message", "hint"):
                if not isinstance(matched.get(req), str) or not matched[req].strip():
                    fx_errors.append(f"Diagnostic {exp['code']} missing non-empty '{req}' field")

        results.append(
            {
                "id": fx["id"],
                "file": fx["file"],
                "returncode": proc.returncode,
                "diagnostics_count": len(diagnostics),
                "passed": len(fx_errors) == 0,
                "errors": fx_errors,
            }
        )
        errors.extend(f"[{fx['id']}] {e}" for e in fx_errors)

    return results, errors


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate Actua DSL Physics Lint negative fixtures.")
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path(__file__).resolve().parent / "manifest.json",
        help="Path to manifest.json",
    )
    parser.add_argument(
        "--actua-bin",
        type=str,
        default=None,
        help="Path to compiled actua CLI binary for live lint execution.",
    )
    parser.add_argument(
        "--auto-detect",
        action="store_true",
        help="Auto-detect actua binary in ACTUA_BIN, target/{release,debug}/actua, or PATH; skip live check cleanly if absent.",
    )
    parser.add_argument(
        "--lint-args",
        type=str,
        default="lint --strict --format json",
        help="Subcommand arguments passed before fixture path (default: 'lint --strict --format json').",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Optional path to write JSON summary report.")
    args = parser.parse_args()

    manifest, manifest_errors = validate_manifest(args.manifest)
    if manifest_errors:
        print("FAIL: DSL Lint manifest & fixture self-validation failed:", file=sys.stderr)
        for err in manifest_errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print(
        f"PASS: Manifest & fixture self-validation succeeded "
        f"({len(manifest['physics_lint_registry'])} registry rules, "
        f"{len(manifest['fixtures'])}/4 mandatory negative fixtures verified)."
    )
    for fx in manifest["fixtures"]:
        primary = fx["expected_diagnostics"][0]
        print(
            f"  - {fx['file']}: expects {primary['code']} ({primary['severity']}, "
            f"category={primary['category']}, entity={primary['entity']})"
        )

    actua_bin = detect_actua_binary(args.actua_bin, args.auto_detect)
    live_results: list[dict[str, Any]] = []
    live_mode = "skipped"

    if actua_bin is not None:
        live_mode = "executed"
        print(f"\nRunning live Physics Lint verification with binary: {actua_bin}")
        live_results, live_errors = run_live_binary(
            actua_bin=actua_bin,
            manifest=manifest,
            manifest_dir=args.manifest.parent,
            lint_args=shlex.split(args.lint_args),
        )
        if live_errors:
            print("FAIL: Live Physics Lint verification failed:", file=sys.stderr)
            for err in live_errors:
                print(f"  - {err}", file=sys.stderr)
            if args.json_out:
                args.json_out.write_text(
                    json.dumps(
                        {
                            "manifest_valid": True,
                            "live_mode": live_mode,
                            "actua_bin": str(actua_bin),
                            "results": live_results,
                            "errors": live_errors,
                        },
                        indent=2,
                    ),
                    encoding="utf-8",
                )
            return 1
        print(f"PASS: Live Physics Lint verification passed ({len(live_results)}/4 fixtures rejected with expected diagnostics).")
    else:
        print(
            "\nINFO: No `actua` CLI binary detected yet (pending SimCore actua-cli); "
            "manifest & fixture self-validation passed, live binary execution deferred."
        )

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(
            json.dumps(
                {
                    "manifest_valid": True,
                    "registry_rules": len(manifest["physics_lint_registry"]),
                    "fixtures_verified": len(manifest["fixtures"]),
                    "live_mode": live_mode,
                    "actua_bin": str(actua_bin) if actua_bin else None,
                    "results": live_results,
                },
                indent=2,
            ),
            encoding="utf-8",
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
