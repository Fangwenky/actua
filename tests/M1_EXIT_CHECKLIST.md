# Actua Phase 1 (M1) Exit Acceptance Checklist

> **Frozen Baselines**:
> - [`docs/alignment.md`](../docs/alignment.md)
> - [`docs/prd/actua-v1-prd-and-protocols.md`](../docs/prd/actua-v1-prd-and-protocols.md) (Sections 1.3, 2.4, 3.1–3.3, 5.1–5.3)
> - [`docs/research/actua-phase0-tech-research.md`](../docs/research/actua-phase0-tech-research.md) (Risks R1–R5)
> - [`docs/design/actua-ui-ux-spec.md`](../docs/design/actua-ui-ux-spec.md)

Every item is tagged as **`[CI Auto]`** (automatically gated in GitHub Actions) or **`[PR Review / Manual]`** (verified during PR review / M1 sign-off) with its exact workflow job or verification script path.

---

## 1. PRD Section 1.3 — Core M1 Exit Gates

### Gate 1: End-to-End Benchmark Scenarios (A & B) via Pure MCP
- [ ] `[PR Review / Manual]` **Scenario A (Inclined Ramp Slider Collision)** (`examples/`): Created, simulated (`until=["hit_bumper","settled"]`), observed (`detail="summary"`), parameter-swept, and exported solely via `actua-mcp` 5 primitives.
- [ ] `[PR Review / Manual]` **Scenario B (STL Bracket CoM & Drop Stability)** (`examples/`): Imports STL (`unit="mm"`, `repair="auto"`), computes exact signed-tetrahedron mass/CoM/inertia, runs CoACD/VHACD convex decomposition cached in `.actua-cache/`, evaluates `landed_stable` / `upright_ok` / `impact_safe`, and exports report solely via `actua-mcp`.

### Gate 2: 100-Run Bit-Exact Determinism & Fork Zero-Error Replay
- [ ] `[CI Auto]` Determinism harness self-test passes (100/100 deterministic mock runs, fork prefix equivalence, and injected 1-ULP divergence detection) — `.github/workflows/ci.yml` (`m1-gates`) / `tests/determinism/verify_determinism.py --self-test --runs 100`.
- [ ] `[PR Review / Manual]` Same-platform, same-build native `actua replay` on Scenario A and Scenario B achieves **100/100 bit-exact SHA-256 identity** across `qpos`, `qvel`, and contact timestamps — `tests/determinism/verify_determinism.py --mode replay --runs 100`.
- [ ] `[PR Review / Manual]` Forked timeline branch (`intervene(action="fork", at_step=k)`) reproduces parent trajectory over shared prefix `[0..k]` with **`0.0` error** (identical SHA-256) — `tests/determinism/verify_determinism.py` + `tests/determinism/report_template.md`.
- [ ] `[PR Review / Manual]` `TimelineNode` records `kernel_abi_hash` and platform provenance tag (e.g., `linux-x86_64-mj4.2.0`), uses `ChaCha8Rng` keyed by `(branch, step_index)`, and disables non-deterministic parallel reductions in `SimKernel`.

### Gate 3: Physics Lint Registry (13 Rules) & Mandatory 4 Negative Fixtures
- [ ] `[CI Auto]` Manifest & 4 mandatory negative DSL fixtures pass structural and Diagnostic-contract self-validation — `.github/workflows/ci.yml` (`m1-gates`) / `tests/dsl_lint/validate_lint_fixtures.py --auto-detect`.
- [ ] `[CI Auto]` **Mandatory Failure #1 — Initial Penetration (`PHY-E001`, ERROR)**: `tests/dsl_lint/fixtures/01_initial_penetration.actua` rejected under `strict: true` with `committed: false, rolled_back: true`, entity `slider`, related `table`, and actionable `hint` — `tests/dsl_lint/validate_lint_fixtures.py --actua-bin <bin>`.
- [ ] `[CI Auto]` **Mandatory Failure #2 — Negative Mass / Invalid Inertia (`PHY-E002`, ERROR)**: `tests/dsl_lint/fixtures/02_negative_mass.actua` rejected under `strict: true` with `committed: false, rolled_back: true`, entity `bad_block`, and actionable `hint` — `tests/dsl_lint/validate_lint_fixtures.py --actua-bin <bin>`.
- [ ] `[CI Auto]` **Mandatory Failure #3 — Joint Limit Conflict (`PHY-E003`, ERROR)**: `tests/dsl_lint/fixtures/03_joint_limit_conflict.actua` rejected under `strict: true` with `committed: false, rolled_back: true`, entity `elbow`, and actionable `hint` — `tests/dsl_lint/validate_lint_fixtures.py --actua-bin <bin>`.
- [ ] `[CI Auto]` **Mandatory Failure #4 — Oversized Timestep / CFL Instability (`PHY-E005`, ERROR)**: `tests/dsl_lint/fixtures/04_oversized_timestep.actua` rejected under `strict: true` with `committed: false, rolled_back: true` and `dt`/`kp` fix `hint` — `tests/dsl_lint/validate_lint_fixtures.py --actua-bin <bin>`.
- [ ] `[PR Review / Manual]` Remaining ERROR rules verified in `crates/actua-kernel` unit tests (`cargo test --workspace` via `ci.yml` / `rust-check`):
  - `PHY-E004` (`degenerate_geometry`: dimension `<= 0`, zero-volume or non-finite mesh)
  - `PHY-E006` (`dangling_reference`: unresolved `mount`/`on`/`facing` anchor or path outside `--root`, with Top-3 fuzzy suggestions)
  - `PHY-E007` (`control_rate_mismatch`: `(1 / control_rate) % world.dt != 0`)
- [ ] `[PR Review / Manual]` All 6 WARN rules allow commit while emitting structured `Diagnostic` warnings (`cargo test --workspace` via `ci.yml` / `rust-check`):
  - `PHY-W001` (`minor_interpenetration`: `0.2mm < pen <= 2mm`)
  - `PHY-W002` (`extreme_mass_ratio`: `> 500:1`)
  - `PHY-W003` (`concave_hull_distortion`: `collider("hull")` volume inflation `> 25%`)
  - `PHY-W004` (`non_watertight_repaired`: open boundary edges auto-repaired)
  - `PHY-W005` (`actuator_overgain`: damping ratio `zeta < 0.2`)
  - `PHY-W006` (`camera_occlusion_or_clip`: near-plane clip or `> 80%` self-occlusion)
- [ ] `[PR Review / Manual]` Transactional CoW rollback verified: failed `define(strict=true)` leaves active branch `SceneAST`, `CompiledModel`, and `TimelineHead` completely unchanged; `strict: false` allows non-fatal physics lints to commit when requested.

### Gate 4: Minimal 5-Primitive MCP & Strict Token Budget
- [ ] `[CI Auto]` Exact 5-primitive MCP tool set (`define`, `simulate`, `observe`, `intervene`, `export`) and compact `tools/list` schema strictly **`< 1,000` `o200k_base` tokens** — `.github/workflows/ci.yml` (`m1-gates`) / `tests/mcp_budget/check_mcp_budget.py --strict-tokenizer`.
- [ ] `[PR Review / Manual]` Live `actua mcp` stdio server passes the same `< 1,000` `o200k_base` gate — `tests/mcp_budget/check_mcp_budget.py --cmd "./target/release/actua mcp --root ." --strict-tokenizer`.
- [ ] `[PR Review / Manual]` `observe(detail="summary")` JSON output stays within `150–350` `o200k_base` tokens (event aggregation + force/energy/health digests, no raw frame array dumps).
- [ ] `[PR Review / Manual]` MCP transport & security invariants: newline-delimited JSON-RPC 2.0 (`2024-11-05`), `16 MiB` single-frame cap returning `-32600` without crashing the session, and canonicalized `--root` / `ACTUA_MCP_ROOT` symlink-resolved path sandbox rejecting `..` escapes on all imports and exports.

### Gate 5: Performance Baselines
- [ ] `[PR Review / Manual]` 20-rigid-body scene: `define` compile + full Physics Lint `< 50 ms` (excluding first-time heavy mesh convex decomposition).
- [ ] `[PR Review / Manual]` Single-core headless simulation throughput `>= 5x` real-time at `dt = 2 ms`.
- [ ] `[PR Review / Manual]` Web Studio 3D viewport real-time synchronization `>= 60 fps` under live WebSocket pose stream.

---

## 2. SimCore Integration Gates (`Cargo.toml`, `crates/`)

- [ ] `[CI Auto]` Rust formatting passes (`cargo fmt --check`) — `.github/workflows/ci.yml` (`rust-check`).
- [ ] `[CI Auto]` Rust Clippy passes with zero warnings (`cargo clippy --workspace --all-targets -- -D warnings`) — `.github/workflows/ci.yml` (`rust-check`).
- [ ] `[CI Auto]` Full Rust workspace test suite passes (`cargo test --workspace`) — `.github/workflows/ci.yml` (`rust-check`).
- [ ] `[PR Review / Manual]` **License & FFI compliance**: Uses MuJoCo 4.2.x (Apache-2.0) via pure Apache-2.0 `actua-mujoco-sys` (~80 core C API symbols); **zero dependency on `mujoco-rs`** (avoids 3.17 lag, private fork, and AI/ML TDM clause).
- [ ] `[PR Review / Manual]` **`SimKernel` trait decoupling**: `actua-core` / `actua-kernel` defines backend-agnostic `SimKernel` trait cleanly separated from `actua-mj` (preserves V2 Rapier3D / Jolt pluggability).
- [ ] `[PR Review / Manual]` **Update routing discipline**: Forces, friction, mass tweaks, and weld toggling execute via `< 10 µs` in-place `mjModel`/`mjData` updates; only coalesced structural edits invoke `mjSpec` + `mj_recompile` while preserving stable semantic Handle -> index mapping.
- [ ] `[PR Review / Manual]` **Convex decomposition cache**: STL/GLB/OBJ import executes manifold check + signed-tetrahedron exact volume/CoM/inertia + VHACD/CoACD convex decomposition cached by asset SHA-256 in `.actua-cache/`.
- [ ] `[PR Review / Manual]` **Zero-OSMesa headless rendering**: No `libosmesa` dependency; Phase 1 `observe` multi-view PNG fallback runs via `< 100 KB` zero-dependency pure-Rust CPU rasterizer inside GPU-less/Vulkan-less containers.

---

## 3. SimWeb Integration Gates (`apps/studio/`)

- [ ] `[CI Auto]` TypeScript strict type-check passes (`npx tsc --noEmit`) — `.github/workflows/ci.yml` (`web-studio`).
- [ ] `[CI Auto]` Production bundle builds cleanly (`npm run build`) — `.github/workflows/ci.yml` (`web-studio`).
- [ ] `[CI Auto]` Frontend test suite passes (`npm test` when defined in `apps/studio/package.json`) — `.github/workflows/ci.yml` (`web-studio`).
- [ ] `[PR Review / Manual]` **Dual-track WASM architecture**: Pure-Rust `actua-dsl-wasm` (`wasm32-unknown-unknown`, `< 500 KB`) handles DSL/Lint/transactions; browser Web Worker runs official `@mujoco/mujoco` 4.2.x (~2.79 MB gzip) with explicit **`preview`** provenance badge (never presented as authoritative engineering verdict).
- [ ] `[PR Review / Manual]` **UI/UX design compliance** (`docs/design/actua-ui-ux-spec.md`):
  - Central 3D viewport occupies `>= 60%` net area with dark/light CSS tokens (`--bg-app`, `--bg-panel`, strict semantic accents: Cyan=Human, Violet=Agent/Policy, Amber=Force, Crimson=Alert).
  - All real-time numeric telemetry and timeline clocks enforce `font-variant-numeric: tabular-nums`.
  - No frosted-glass `backdrop-filter` on dense fixed sidebars or bottom timeline (opaque `--bg-panel` only).
  - Supports WebSocket rigid-body pose sync, timeline scrubbing/forking, Ghost A/B comparison overlay, CoM/contact-force/AABB debug overlays, and live telemetry sparklines.

---

## 4. Phase 0 Technical Risk Guardrails (`docs/research/actua-phase0-tech-research.md`)

- [ ] `[PR Review / Manual]` **R1 (Native vs. WASM post-contact drift)**: Browser WASM runs labeled `preview`; all exported engineering verdicts and trajectory hashes carry native platform provenance tags (`<os>-<arch>-mj<ver>`).
- [ ] `[PR Review / Manual]` **R2 (MuJoCo 4.2 C++20 static build complexity)**: `actua-mujoco-sys` binds only core C API symbols and uses prebuilt SHA-256-verified static archives (disabling simulate/studio/examples/tests/filament).
- [ ] `[PR Review / Manual]` **R3 (Headless container missing Vulkan ICD)**: Phase 1 CPU rasterizer works without GPU/Vulkan/OSMesa; `actua doctor` planned/available to inspect Vulkan/Lavapipe ICD for Phase 2 `wgpu`.
- [ ] `[PR Review / Manual]` **R4 (Concave mesh hull distortion & `mj_recompile` stalls)**: `PHY-W003` warns when `collider("hull")` inflates concave volume `> 25%`; high-frequency edits never trigger `mj_recompile`.
- [ ] `[PR Review / Manual]` **R5 (200+ rigid-body stacking wall)**: `SimKernel` trait remains backend-agnostic and lint/diagnostics advise solver tuning for large rigid-body stacks.
