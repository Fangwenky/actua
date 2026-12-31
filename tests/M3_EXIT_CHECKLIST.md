# Actua Phase 3 (M3) Exit Acceptance Checklist

> **Frozen Baselines**:
> - [`docs/alignment.md`](../docs/alignment.md) (`HANDOFF_BLENDING` default `200 ms`, configurable `100–500 ms`, mandatory `reset_action_chunk=true`, 5-primitive MCP `< 1,000` tokens, Apache-2.0 / zero `mujoco-rs` / zero `libosmesa`)
> - [`docs/prd/actua-v1-prd-and-protocols.md`](../docs/prd/actua-v1-prd-and-protocols.md) (Sections 1.3 Phase 3, 3.2 `intervene(action="poll_human")` & `export`, 4.3 7-State Arbitration, 5.1 Event-Sourced Timeline)
> - [`tests/M1_EXIT_CHECKLIST.md`](./M1_EXIT_CHECKLIST.md) (Zero-regression M1 baseline)
> - [`tests/M2_EXIT_CHECKLIST.md`](./M2_EXIT_CHECKLIST.md) (Zero-regression M2 baseline)

Every item is tagged as **`[CI Auto]`** (automatically gated in GitHub Actions) or **`[PR Review / Manual]`** (verified during PR review / M3 sign-off) with its exact workflow job (`rust-check`, `web-studio`, `m1-gates`, `python-sdk`, `m2-gates`, `m3-gates`) and verification script path.

---

## 1. PRD Section 1.3 — Core Phase 3 (M3) Exit Gates

### Gate 1: Adversarial Human-in-the-Loop `.actuabundle` Determinism (`0.0` Error / 100% Bit-Exact)
- [ ] `[CI Auto]` Adversarial `.actuabundle` replay harness self-test passes (virtual spring-damper drag + directional impulse perturbations quantized to integer `sim_step` boundaries, ZIP archive integrity & zip-slip safety, `100%` bit-exact `state_sha256` & `trajectory_sha256` with `0.0` L-infinity error, plus 1-step perturbation shift & 1-ULP spring-force tamper negative tests) — `.github/workflows/ci.yml` (`m3-gates`) / `tests/human_loop_bench/verify_adversarial_replay.py --self-test`.
- [ ] `[PR Review / Manual]` **Live Web-to-Kernel adversarial perturbation replay**: Dragging the target cup via Web Studio virtual spring-damper applicator (`F = clamp(kp*(x_target - x) - kd*v, max_force_n)`, zero teleportation) or applying directional impulses quantizes every event to integer `sim_step` in the Arbitration Queue; exporting `.actuabundle` and running offline `actua replay` reproduces **`100%` bit-exact** (`0.0` error) perturbation trajectory & robot response — `tests/human_loop_bench/verify_adversarial_replay.py --bundle <path>` / `--record-cmd ... --replay-cmd ...`.
- [ ] `[PR Review / Manual]` **`.actuabundle` security & provenance**: ZIP archive extraction enforces canonical path checks (zero zip-slip `..` / absolute paths, bounded decompression ratio, `--root` sandbox enforcement) and records native platform provenance tag (`<os>-<arch>-mj4.2.x`) + `kernel_abi_hash`.

### Gate 2: Zero-Jump `HUMAN_TAKEOVER` -> `HANDOFF_BLENDING` -> `POLICY_AUTONOMOUS`
- [ ] `[CI Auto]` Takeover & smooth handoff blending validator self-test passes (7-state arbitration transition sequence, finite continuous `|Δqvel|` & `|qacc|`, Shadow Observe during `HUMAN_TAKEOVER` with `0` stale policy commands applied, `200 ms` `HANDOFF_BLENDING` within `[100, 500] ms`, mandatory `reset_action_chunk=true` & fresh post-handoff chunk ID, plus missing-reset and handoff-jump negative tests) — `.github/workflows/ci.yml` (`m3-gates`) / `tests/human_loop_bench/verify_takeover_blending.py --self-test`.
- [ ] `[PR Review / Manual]` **Live 7-state arbitration & smooth handoff** (`docs/alignment.md` & PRD §4.3): Transitioning `POLICY_AUTONOMOUS -> HUMAN_TAKEOVER -> HANDOFF_BLENDING (default 200 ms, configurable 100–500 ms) -> POLICY_AUTONOMOUS` via Web Drag-IK / keyboard / gamepad exhibits zero velocity/acceleration spikes or divergence — `tests/human_loop_bench/verify_takeover_blending.py --trace <path>` / `--run-cmd ...`.
- [ ] `[PR Review / Manual]` **Shadow Observe & `reset_action_chunk=true` enforcement**: During `HUMAN_TAKEOVER`, clock switches to Human-Paced `1.0x`, external policy continues receiving `OBS_FRAME(control_state=HUMAN_TAKEOVER)` while its `ACTION_CMD` packets are discarded, and handoff emits `CTRL_EVENT(..., reset_action_chunk=true, current_qpos=...)` flushing `100%` of stale VLA Action Chunks before blending into a fresh anchored chunk.
- [ ] `[PR Review / Manual]` **Web Studio 4-state visual & timeline contract** (`docs/alignment.md` & `docs/design/actua-ui-ux-spec.md`): Strict visual mapping (`POLICY_AUTONOMOUS` emerald / `POLICY_UNDER_PERTURBATION` amber / `HUMAN_TAKEOVER` 2px cyan viewport border / `HANDOFF_BLENDING` cyan-violet transition), human intervention spans highlighted on the timeline, and dual-track WASM / Standalone Viewer clearly marked `preview` / read-only safe.

### Gate 3: Agent Closed-Loop Understanding (`intervene(action="poll_human")` `< 300` Tokens)
- [ ] `[CI Auto]` Human Diff token budget & semantic completeness self-test passes with exact `tiktoken` `o200k_base` (`< 300` tokens, live inline stdio JSON-RPC 2.0 `--cmd` probe, all 4 semantic dimensions present, plus oversized payload `>= 300` tokens & missing-semantics negative tests) — `.github/workflows/ci.yml` (`m3-gates`) / `tests/human_loop_bench/verify_human_diff_budget.py --self-test --strict-tokenizer`.
- [ ] `[CI Auto]` Minimal 5-primitive MCP tool set (`define`, `simulate`, `observe`, `intervene`, `export`) and total `tools/list` JSON Schema remain strictly **`< 1,000` `o200k_base` tokens** (zero 6th MCP tool added for M3!) — `.github/workflows/ci.yml` (`m1-gates`) / `tests/mcp_budget/check_mcp_budget.py --strict-tokenizer`.
- [ ] `[PR Review / Manual]` **Live `actua mcp` `poll_human` probe**: Calling `intervene(action="poll_human")` on live `actua mcp` returns **`< 300` `o200k_base` tokens** accurately identifying (1) intervention type(s), (2) target entity/body/joint, (3) displacement/impulse/parameter Delta, and (4) pre- vs. post-intervention task metric Delta — `tests/human_loop_bench/verify_human_diff_budget.py --cmd "./target/release/actua mcp --root ." --strict-tokenizer`.

### Gate 4: LeRobot v2 & RLDS Demonstration Dataset Export
- [ ] `[CI Auto]` LeRobot v2 & RLDS dataset validator self-test passes (complete metadata & Parquet `PAR1`/Thrift `FileMetaData` + optional `pyarrow` deep schema checks, camera media alignment, RLDS step-level `is_first`/`is_last`/`is_terminal`/`is_human_intervention` & monotonic timestamps, plus missing-mask, row/timestamp-misalignment, and corrupted-Parquet-footer negative tests) — `.github/workflows/ci.yml` (`m3-gates`) / `tests/human_loop_bench/verify_dataset_export.py --self-test`.
- [ ] `[PR Review / Manual]` **Live LeRobot v2 export validation**: Dataset exported via `export(format="lerobot", include_human_mask=true)` passes `verify_dataset_export.py --lerobot-dir <dir>` (with `pyarrow` installed) and loads cleanly in standard LeRobot v2 dataset loaders with aligned camera images/videos, `observation.state`, `action`, `timestamp`, and boolean `is_human_intervention` mask.
- [ ] `[PR Review / Manual]` **Live RLDS export validation**: Dataset exported via `export(format="rlds", include_human_mask=true)` passes `verify_dataset_export.py --rlds-dir <dir>` with valid `dataset_info.json`, `features.json`, per-step `is_first`/`is_last`/`is_terminal`/`is_human_intervention`, aligned camera references, and strictly monotonic timestamps.

---

## 2. M1 + M2 Full Zero-Regression Guards (All 5 Existing CI Jobs Must Stay 100% Green)

### CI Auto Workflow Guards
- [ ] `[CI Auto]` **Rust Workspace (`rust-check`)**: `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, and `cargo test --workspace` pass — `.github/workflows/ci.yml` (`rust-check`).
- [ ] `[CI Auto]` **Web Studio (`web-studio`)**: `npx tsc --noEmit`, `npm run build`, and `npm test` pass — `.github/workflows/ci.yml` (`web-studio`).
- [ ] `[CI Auto]` **M1 QA Gates (`m1-gates`)**:
  - Workflow YAML syntax valid.
  - Physics Lint Registry (13 rules) & 4 mandatory negative fixtures pass — `tests/dsl_lint/validate_lint_fixtures.py --auto-detect`.
  - Exact 5-primitive MCP `tools/list` strictly `< 1,000` `o200k_base` tokens — `tests/mcp_budget/check_mcp_budget.py --strict-tokenizer`.
  - 100-run bit-exact determinism & fork zero-error harness passes — `tests/determinism/verify_determinism.py --self-test --runs 100`.
- [ ] `[CI Auto]` **Python SDK (`python-sdk`)**: `packages/actua-py` installs cleanly, imports `actua`, and passes its `pytest` suite — `.github/workflows/ci.yml` (`python-sdk`).
- [ ] `[CI Auto]` **M2 QA Gates (`m2-gates`)**:
  - Mock VLA HTTP server self-test passes — `tests/embodied_bench/mock_vla_server.py --self-test`.
  - Policy Bridge performance gate self-test (`>= 200 Hz` proprio / `P99 < 3.0 ms`, `>= 30 Hz` dual `224x224` RGB-D) passes — `tests/embodied_bench/verify_policy_bridge.py --self-test`.
  - Multi-view depth reprojection `< 2.0 mm` self-test passes — `tests/embodied_bench/verify_depth_reprojection.py --self-test`.
  - Detached rollout replay bit-exact self-test passes — `tests/embodied_bench/verify_rollout_replay.py --self-test`.

### Architectural, Performance & Hygiene Zero-Regression Guards
- [ ] `[PR Review / Manual]` **M2 Policy Bridge Throughput Unregressed**: Proprioception-only loop remains `>= 200 Hz` (`P99 < 3.0 ms`) and dual `224x224` RGB-D loop remains `>= 30 Hz` with arbitration queue polling enabled in the hot loop.
- [ ] `[PR Review / Manual]` **M2 Multi-View Depth & Detached Replay Unregressed**: Depth reprojection stays `< 2.0 mm` (`actua-render`) and detached replay without live VLA remains `100%` bit-exact.
- [ ] `[PR Review / Manual]` **Studio WebSocket Protocol Interop**: Web Studio WS `0.2.0`+ backward-compatible pose/telemetry/PiP streaming remains green (`>= 60 fps`) alongside M3 drag-perturb, Drag-IK takeover, and Human Diff panel events.
- [ ] `[PR Review / Manual]` **License, Dependency & Provenance Hygiene**: Pure Apache-2.0 `actua-mujoco-sys` (**zero `mujoco-rs`**), **zero `libosmesa`**, `--root` symlink-resolved path sandbox enforced on all `.actuabundle` / LeRobot / RLDS export paths, and browser WASM strictly labeled `preview`.
