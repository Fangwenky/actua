# Actua Phase 2 (M2) Exit Acceptance Checklist

> **Frozen Baselines**:
> - [`docs/alignment.md`](../docs/alignment.md)
> - [`docs/prd/actua-v1-prd-and-protocols.md`](../docs/prd/actua-v1-prd-and-protocols.md) (Sections 1.3 Phase 2, 2.3 Scenario C, 4.1–4.3, 5.1–5.3)
> - [`docs/research/actua-phase0-tech-research.md`](../docs/research/actua-phase0-tech-research.md) (Section 2 headless `wgpu`/Lavapipe RGB-D, Risks R1–R5)
> - [`tests/M1_EXIT_CHECKLIST.md`](./M1_EXIT_CHECKLIST.md) (Zero-regression M1 baseline)

Every item is tagged as **`[CI Auto]`** (automatically gated in GitHub Actions) or **`[PR Review / Manual]`** (verified during PR review / M2 sign-off) with its exact workflow job (`rust-check`, `web-studio`, `python-sdk`, `m1-gates`, `m2-gates`) and script path.

---

## 1. PRD Section 1.3 — Core Phase 2 (M2) Exit Gates

### Gate 1: High-Frequency Policy Bridge Data Plane (`actua-bridge`)
- [ ] `[CI Auto]` Policy Bridge performance gate harness self-test passes (ACTB v1 binary UDS framing, proprioception-only `>= 200 Hz` & `P99 < 3.0 ms`, dual `224x224` RGB-D `>= 30 Hz`, plus injected threshold-violation negative gate test) — `.github/workflows/ci.yml` (`m2-gates`) / `tests/embodied_bench/verify_policy_bridge.py --self-test`.
- [ ] `[PR Review / Manual]` **Live proprioception-only closed loop** (no images) on native `actua-bridge` UDS/SHM achieves **`>= 200 Hz`** with **`P99` round-trip step latency `< 3.0 ms`** — `tests/embodied_bench/verify_policy_bridge.py --uds-path <sock>`.
- [ ] `[PR Review / Manual]` **Live dual-camera `224x224` RGB-D closed loop** (`cam_wrist` + `cam_front`) achieves **`>= 30 Hz`** end-to-end with raw binary frames (zero Base64 inflation on the native UDS/Binary WS data plane) — `tests/embodied_bench/verify_policy_bridge.py --uds-path <sock>`.
- [ ] `[PR Review / Manual]` Binary wire framing matches PRD §4.1 (`[4B "ACTB"][1B Ver=1][1B MsgType][2B Flags][4B PayloadLen][Payload]`) across `HELLO`/`HELLO_ACK`/`OBS_FRAME`/`ACTION_CMD`/`CTRL_EVENT`/`RESET_REQ`, supports both `lockstep` and `paced` clock modes, and supports optional POSIX SHM ring-buffer negotiation.

### Gate 2: Multi-Camera Headless RGB-D Rendering & `< 2.0 mm` Depth Consistency (`actua-render`)
- [ ] `[CI Auto]` Multi-view depth reprojection validator self-test passes (`Depth32Float` `< 1e-3 mm`, `Depth16` at `1.0 mm` and `0.1 mm` scales `< 2.0 mm`, `opengl_mujoco` & `opencv` conventions, plus `+5 mm` extrinsic offset & flipped-Y readback negative tests) — `.github/workflows/ci.yml` (`m2-gates`) / `tests/embodied_bench/verify_depth_reprojection.py --self-test`.
- [ ] `[PR Review / Manual]` **Live multi-view depth reprojection accuracy `< 2.0 mm`** (`0.002 m`) between back-projected 3D world points from `cam_wrist` (link-mounted, dynamically updated each step) and `cam_front` (fixed third-person) against MuJoCo physical collider surfaces — `tests/embodied_bench/verify_depth_reprojection.py --scene-fixture <exported_rgbd.json>`.
- [ ] `[PR Review / Manual]` **Headless `wgpu` rendering pipeline**: outputs `Rgba8UnormSrgb` + planar optical-axis `Depth32Float` (and `Depth16` conversion) + optional instance segmentation ID in a single headless pass with single-frame render `< 12 ms` at `224x224`, verified on both GPU (Vulkan/Metal/DX12) and CPU fallback (Mesa **Lavapipe** `VK_ICD_FILENAMES`), with **zero `libosmesa` dependency** and WGSL shader reuse with WebGPU.
- [ ] `[PR Review / Manual]` **Coordinate & readback invariants**: Verified planar optical-axis Z depth (not radial ray distance), non-inverted Y texture readback, and exact `quat_wxyz` / `opengl_mujoco` `-Z` forward extrinsic synchronization with `mjData.cam_xpos`/`cam_xmat`.

### Gate 3: Embodied Scenario C Closed-Loop Grasping, `actua-py` & Arbitration Readiness
- [ ] `[CI Auto]` Deterministic Mock VLA HTTP Action-Chunk server self-test passes (`/health`, `/act`, `/predict`, `/v1/action-chunk`, deterministic grasp phases, `reset_action_chunk=true` re-anchoring, seeded latency simulation, HTTP `400` on malformed JSON) — `.github/workflows/ci.yml` (`m2-gates`) / `tests/embodied_bench/mock_vla_server.py --self-test`.
- [ ] `[CI Auto]` Python SDK (`packages/actua-py`) installs cleanly, imports `actua`, and passes its `pytest` suite once landed — `.github/workflows/ci.yml` (`python-sdk`).
- [ ] `[PR Review / Manual]` **Scenario C end-to-end grasping benchmark**: Tabletop 7-DOF / SO-ARM100 URDF/MJCF arm + gripper + `cam_wrist` + `cam_front` + ceramic mug (`examples/`) completes reach -> grasp -> lift -> place closed loop via `actua-py` Gymnasium API (`reset`/`step`/`render`) against both a scripted/RL policy and `tests/embodied_bench/mock_vla_server.py` (or open-source VLA HTTP server).
- [ ] `[PR Review / Manual]` **Embodied `observe` semantic metrics**: `observe` reports grasp slip (`grasp_slip`, `max_tangential_slip_mm`), EE tracking error, joint torque saturation ratio, and staged goal milestones (`grasped`, `lifted`, `placed`) within compact low-token JSON summaries.
- [ ] `[PR Review / Manual]` **Human perturbation & takeover arbitration contract** (`docs/alignment.md` & PRD §4.3):
  - All Web/human inputs quantize to integer `sim_step` boundaries in the Arbitration Queue.
  - Entering `HUMAN_TAKEOVER` or exiting to `HANDOFF_BLENDING` (default **`200 ms`**, configurable `100–500 ms`) broadcasts `CTRL_EVENT(..., reset_action_chunk=true)` and flushes stale VLA chunks cleanly.
  - Web Studio displays Robot Camera PiP (RGB + Depth), Joint Telemetry panel, and exact 4-state visual badges (`POLICY_AUTONOMOUS` emerald / `POLICY_UNDER_PERTURBATION` amber / `HUMAN_TAKEOVER` 2px cyan border / `HANDOFF_BLENDING` cyan-violet transition).

### Gate 4: Deterministic Detached Rollout Replay
- [ ] `[CI Auto]` Detached rollout replay harness self-test passes (live Mock VLA closed-loop record with perturbation + `HUMAN_TAKEOVER` + `200 ms` `HANDOFF_BLENDING` + `reset_action_chunk=true`, confirmed server shutdown, `100%` bit-exact offline replay `state_sha256` & `trajectory_sha256`, plus 1-ULP action tamper negative test) — `.github/workflows/ci.yml` (`m2-gates`) / `tests/embodied_bench/verify_rollout_replay.py --self-test`.
- [ ] `[PR Review / Manual]` **Live detached Scenario C replay**: Recording external policy actions into `InterventionLog` / `.actuabundle`, shutting down the external VLA / Python policy completely, and running `actua replay` reproduces **`100%` bit-exact `state_sha256`** across every step and supports offline multi-camera video re-rendering — `tests/embodied_bench/verify_rollout_replay.py --record-cmd ... --replay-cmd ...`.

---

## 2. M1 Zero-Regression Guards (Must Remain 100% Green Throughout M2)

- [ ] `[CI Auto]` **Rust Workspace Integrity**: `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, and `cargo test --workspace` pass — `.github/workflows/ci.yml` (`rust-check`).
- [ ] `[CI Auto]` **Web Studio Integrity**: `npx tsc --noEmit`, `npm run build`, and `npm test` (when defined) pass — `.github/workflows/ci.yml` (`web-studio`).
- [ ] `[CI Auto]` **Physics Lint Registry (13 rules) & 4 Negative Fixtures**: `PHY-E001`..`PHY-E007` and `PHY-W001`..`PHY-W006` manifest and all 4 mandatory negative fixtures (`01_initial_penetration`, `02_negative_mass`, `03_joint_limit_conflict`, `04_oversized_timestep`) remain intact and enforced — `.github/workflows/ci.yml` (`m1-gates`) / `tests/dsl_lint/validate_lint_fixtures.py --auto-detect`.
- [ ] `[CI Auto]` **Minimal 5-Primitive MCP & `< 1,000` `o200k_base` Token Budget**: Exact tool set (`define`, `simulate`, `observe`, `intervene`, `export`) remains strictly `< 1,000` `o200k_base` tokens (embodied extensions live inside existing schemas without adding a 6th MCP tool) — `.github/workflows/ci.yml` (`m1-gates`) / `tests/mcp_budget/check_mcp_budget.py --strict-tokenizer`.
- [ ] `[CI Auto]` **100-Run Bit-Exact Determinism & Fork Zero-Error Replay**: Determinism regression harness passes 100/100 runs + fork prefix equivalence + 1-ULP negative test — `.github/workflows/ci.yml` (`m1-gates`) / `tests/determinism/verify_determinism.py --self-test --runs 100`.
- [ ] `[PR Review / Manual]` **Dual-Track WASM & Honest Provenance**: Browser WASM (`actua-dsl-wasm` `< 500 KB` + `@mujoco/mujoco` 4.2.x) remains explicitly labeled `preview`; authoritative M2 embodied benchmarks and trajectory hashes are signed by native Rust nodes with platform tags (`<os>-<arch>-mj4.2.x`).
- [ ] `[PR Review / Manual]` **License & Clean Dependency Hygiene**: Pure Apache-2.0 `actua-mujoco-sys` (zero `mujoco-rs`), zero `libosmesa`, and feature-trimmed `wgpu` binary size delta within target (`+3–6 MB` stripped on Linux).
