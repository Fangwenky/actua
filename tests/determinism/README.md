# Actua 100-Run Bit-Exact Determinism Harness (`tests/determinism/`)

Enforces the **Phase 1 (M1) Determinism exit gate** from [`docs/prd/actua-v1-prd-and-protocols.md`](../../docs/prd/actua-v1-prd-and-protocols.md) (Sections 1.3 & 5.1) and precision boundaries from [`docs/research/actua-phase0-tech-research.md`](../../docs/research/actua-phase0-tech-research.md) (Risk R1).

## Files

- `verify_determinism.py`: Python 3 stdlib driver supporting 100-run bit-exact SHA-256 verification, volatile telemetry stripping (`wall_ms`, timestamps), exact first-divergent-run & field-diff diagnostics, and `--self-test` mode.
- `report_template.md`: Human-readable determinism report template with platform/build provenance and Native vs. WASM boundary documentation.
- `report_schema.json`: JSON Schema for machine-readable `--json-out` reports.

## Usage

### 1. Harness Self-Test (CI default before `actua` binary exists)

Verifies (a) 100/100 bit-exact mock runs, (b) fork shared-prefix equivalence (`0.0` error), and (c) injected 1-ULP float divergence detection:

```bash
python3 tests/determinism/verify_determinism.py --self-test --runs 100
```

### 2. Live 100-Run Verification against `actua replay` / `actua run`

```bash
python3 tests/determinism/verify_determinism.py \
  --mode replay \
  --actua-bin ./target/release/actua \
  --scene examples/scenario_a_ramp.actua \
  --seed 42 \
  --runs 100 \
  --json-out /tmp/det_report.json \
  --markdown-out /tmp/det_report.md
```

### 3. Custom CLI Flag Template (if CLI flags differ during bring-up)

```bash
python3 tests/determinism/verify_determinism.py \
  --runs 100 \
  --cmd-template "./target/release/actua run examples/scenario_a_ramp.actua --seed {seed} --steps 500 --json"
```
