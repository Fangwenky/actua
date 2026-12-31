# Actua 100-Run Bit-Exact Determinism Report Template

> Reference: `docs/prd/actua-v1-prd-and-protocols.md` (Sections 1.3 & 5.1) and `docs/research/actua-phase0-tech-research.md` (Section 1.2 #5 & Risk R1).

## 1. Platform & Build Provenance

| Field | Value |
| :--- | :--- |
| **Platform Tag** | `e.g. linux-x86_64-mj4.2.0` / `darwin-arm64-mj4.2.0` / `windows-x86_64-mj4.2.0` |
| **Execution Tier** | `native` *(authoritative)* / `wasm-preview` *(non-authoritative preview only)* |
| **OS / Kernel** | `<os> <kernel_release>` |
| **CPU Architecture** | `<x86_64 | aarch64>` |
| **Actua Commit SHA** | `<git_sha>` |
| **Kernel ABI Hash** | `<kernel_abi_hash>` (MuJoCo version + compiler/target fingerprint) |
| **Rust Toolchain & Target** | `<rustc --version>` / `<target_triple>` |
| **Timestamp (UTC)** | `<ISO-8601 UTC>` |

## 2. Native vs. WASM Precision Boundaries (Phase 0 Ruling R1)

- **Same-platform, same-build Native (`actua-mj` + MuJoCo 4.2.x)**: **MUST be 100% bit-exact** (`0.0` numerical diff, identical SHA-256 across all 100 consecutive replays and identical SHA-256 over shared prefix `[0..k]` after timeline `fork`).
- **Cross-architecture Native (`x86_64` vs `aarch64`)**: Floating-point FMA / libm differences are expected; gate via tolerance regression (`|Δqpos| < 1e-6`), not bit-exact SHA-256 equality.
- **Browser WASM (`@mujoco/mujoco` 4.2.x Emscripten)**: Designated **`preview` only**. Free-flight error vs native is `~1e-13 m`, amplifying to `~6.14e-6 m` or trajectory bifurcation after multi-body contact. Never issue authoritative engineering verdicts or benchmark trajectory hashes from browser WASM.

## 3. Input Four-Tuple (`WorldState = F(DSL_AST, Seed, dt, InterventionLog)`)

- **Scene / Bundle**: `<path_to_scene.actua or .actuabundle>`
- **DSL SHA-256**: `<sha256>`
- **Seed**: `<seed>`
- **Timestep (`dt`)**: `<dt_ms> ms`
- **InterventionLog SHA-256**: `<sha256 or none>`

## 4. 100-Run Replay Results

| Metric | Result | Gate |
| :--- | :--- | :--- |
| **Runs Executed** | `100 / 100` | `100` |
| **Baseline State/Trajectory SHA-256** | `<64-hex-char sha256>` | Fixed across all runs |
| **Divergent Runs** | `0` | `0` (bit-exact) |
| **First Divergent Run Index** | `null` | `null` |
| **Fork Shared-Prefix `[0..k]` Error** | `0.0` (matching SHA-256) | `0.0` |
| **Run Wall Time (min / median / max)** | `<min> / <med> / <max> ms` | Informational |
| **Overall Verdict** | `PASS` / `FAIL` | `PASS` |

## 5. Divergence Diagnostics (populate on FAIL)

- **First Divergent Run**: `#<run_number>` (0-based index `<run_index>`)
- **Baseline SHA-256**: `<baseline_sha256>`
- **Divergent SHA-256**: `<divergent_sha256>`
- **First Differing Field & Delta**: `<json_path: baseline vs divergent>`
- **Suspected Root Cause**: e.g., non-deterministic thread reduction order, unseeded PRNG, uninitialized `mjData` warmstart/buffer, or HashMap iteration order.
