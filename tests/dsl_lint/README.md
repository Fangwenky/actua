# Actua DSL Physics Lint Negative Fixtures (`tests/dsl_lint/`)

This suite enforces the **Phase 1 (M1) Physics Lint exit gate** defined in [`docs/prd/actua-v1-prd-and-protocols.md`](../../docs/prd/actua-v1-prd-and-protocols.md) (Sections 1.3, 2.4, and 3.3).

## Covered Mandatory Failure Fixtures

| Fixture | Category | Expected Rule | Severity | Expected Strict Behavior |
| :--- | :--- | :--- | :--- | :--- |
| `fixtures/01_initial_penetration.actua` | Initial penetration (初始穿模) | `PHY-E001` | `error` | Non-zero exit, `committed=false`, `rolled_back=true` |
| `fixtures/02_negative_mass.actua` | Negative mass / invalid inertia (负质量/非法惯量) | `PHY-E002` | `error` | Non-zero exit, `committed=false`, `rolled_back=true` |
| `fixtures/03_joint_limit_conflict.actua` | Joint limit conflict (关节限位冲突) | `PHY-E003` | `error` | Non-zero exit, `committed=false`, `rolled_back=true` |
| `fixtures/04_oversized_timestep.actua` | Oversized timestep / numerical instability (超大时间步数值失稳) | `PHY-E005` | `error` | Non-zero exit, `committed=false`, `rolled_back=true` |

`manifest.json` also registers all 13 PRD Section 2.4 Physics Lint rules (`PHY-E001`–`PHY-E007` and `PHY-W001`–`PHY-W006`) and the `Diagnostic` JSON contract (`code`, `severity`, `category`, `entity`, `message`, `hint`, plus optional `related_entity`, `span`, `measured`, `limit`).

## Usage

### 1. Manifest & Fixture Self-Validation (no binary required)

```bash
python3 tests/dsl_lint/validate_lint_fixtures.py
```

### 2. Auto-Detect `actua` Binary (CI mode)

Runs self-validation and automatically executes live CLI lint checks if `ACTUA_BIN`, `target/release/actua`, `target/debug/actua`, or `actua` in `PATH` is available:

```bash
python3 tests/dsl_lint/validate_lint_fixtures.py --auto-detect
```

### 3. Explicit Live Binary Verification

```bash
python3 tests/dsl_lint/validate_lint_fixtures.py \
  --actua-bin ./target/release/actua \
  --lint-args "lint --strict --format json"
```
