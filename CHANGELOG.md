# Changelog

All notable changes to **Actua** will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.0] - 2026-12-31

First open-source release of **Actua** — an agent-native, lightweight, deterministic real-world physics & embodied AI simulation platform under the **Apache License 2.0** (MuJoCo 4.2.0 via pure Apache-2.0 `actua-mujoco-sys`, zero `mujoco-rs`, zero `libosmesa`).

### Added

#### Phase 1 (M1) — Deterministic Core, Actua DSL v0.1, Scenarios A & B, MCP & Web Studio
- **Native MuJoCo 4.2.0 Kernel (`actua-mujoco-sys`, `actua-kernel`, `actua-mj`)**:
  - Pure Apache-2.0 thin C FFI bindings (`actua-mujoco-sys`) with automatic SHA-256-verified MuJoCo 4.2.0 archive caching (`~/.cache/actua/mujoco-4.2.0`), embedded `rpath`, and `MUJOCO_DIR` / `MUJOCO_STATIC_DIR` overrides.
  - Pluggable `SimKernel` trait decoupled from the MuJoCo implementation (`actua-mj`), sub-10 µs (`~0.47 µs` avg) in-place perturbations, and coalesced `mjSpec` recompilation with stable semantic handles.
- **Actua DSL v0.1 & Physics Lint (`actua-dsl`, `actua-kernel`)**:
  - Declarative pipe-oriented scene language with semantic anchors (`on()`, `at()`, `mount()`, `facing()`), degree-first rotations, **18 calibrated built-in materials**, and embedded `actua.gbnf` grammar.
  - **13-rule Physics Lint gate** (`PHY-E001`..`PHY-E007` ERROR + `PHY-W001`..`PHY-W006` WARN) with Copy-on-Write (CoW) transactional rollback on strict failure.
  - **`STL` / `OBJ` / `GLB` CAD mesh pipeline** with manifold checks & auto-repair, exact signed-tetrahedron volume / CoM / 3×3 inertia tensor integration, and pure-Rust `VHACD`/`CoACD` convex decomposition cached by asset SHA-256 in `.actua-cache/`.
- **Event-Sourced Timeline & Headless Render (`actua-timeline`, `actua-render`)**:
  - Bit-exact deterministic timeline DAG (`100/100` replay identity) with `ChaCha8Rng`, keyframe snapshots, branch forking (`0.0` shared-prefix error), A/B diff, and compact `observe(detail="summary")` digests (`268–302` `o200k_base` tokens).
  - Zero-dependency pure-Rust CPU 4-view debug PNG rasterizer for GPU-less/OSMesa-free headless containers.
- **Minimal 5-Primitive MCP Server & CLI (`actua-mcp`, `actua-cli`)**:
  - Stdio JSON-RPC 2.0 MCP server exposing exactly **5 primitives** (`define`, `simulate`, `observe`, `intervene`, `export`) in **`670 / 1,000` `o200k_base` tokens** plus `actua://spec/dsl`.
  - Unified `actua` CLI (`eval`, `lint`, `run`, `replay`, `serve`, `mcp`) and benchmark examples (`examples/scenario_a_ramp.actua`, `examples/scenario_b_drop.actua`).
- **Web 3D Studio M1 (`actua-server`, `apps/studio`)**:
  - Vite + TypeScript + Three.js interactive 3D viewport, Event-Sourced timeline DAG, ghost A/B trajectory overlay, dual-source offline `preview` vs. native authority handoff, and zero-chrome Standalone Viewer with self-contained HTML export.

#### Phase 2 (M2) — Embodied AI Closed-Loop (Scenario C), Headless `wgpu` RGB-D & Policy Bridge
- **URDF / MJCF Robot Import & Scenario C (`actua-kernel`, `actua-mj`, `examples/scenario_c_grasp.actua`)**:
  - Semantic joint groups, end-effector anchors, gripper abstractions, PD/position actuators, and embodied semantic metrics (`grasp_slip`, EE tracking error, joint torque saturation, staged grasp goals).
- **Headless `wgpu` + CPU Metric RGB-D Renderer (`actua-render`)**:
  - Offscreen `wgpu` RGB-D + instance segmentation pipeline with accurate pure-Rust CPU metric-depth fallback (`Depth32Float` max error `0.31 mm`, `Depth16` max error `0.73 mm`, `< 2.0 mm` gate; wrist camera extrinsic sync `6.4e-17 m`).
- **High-Frequency Policy Bridge & Python SDK (`actua-bridge`, `packages/actua-py`, `actua-cli`)**:
  - Binary `ACTB` v1 framing over UDS/TCP supporting `lockstep` and `paced` clocks (`2,392–5,845 Hz` proprioceptive `P99 < 0.8 ms`; `187–211 Hz` dual `224×224` RGB-D on pure-Rust CPU fallback).
  - Receding-horizon HTTP VLA client (`/health`, `/act`, `/predict`, `/v1/action-chunk`, `/reset`) with `reset_action_chunk=true` flush and bit-exact detached rollout replay (`actua bridge`, `actua rollout`, `actua depth-fixture`).
  - Zero-heavy-dependency Python 3.10+ SDK (`packages/actua-py`: `ActuaBridgeClient`, Gymnasium-style `ActuaEnv`, `VlaClient`, `actua_py.eval_scenario_c`).
- **Web Studio M2 (`actua-server` WS `0.2.0`, `apps/studio`)**:
  - Live Robot Camera PiP (wrist & third-person RGB + Turbo/Viridis Depth), Joint & Grasp Telemetry panel, and policy status badges.

#### Phase 3 (M3) — Human-in-the-Loop Adversarial Perturbation, Drag-IK Takeover & Dataset Export
- **Adversarial Perturbation & 6-DoF DLS Drag-IK Takeover (`actua-mj`, `actua-bridge`, `actua-server`)**:
  - Virtual spring-damper object dragging (`F = clamp(kp*(x_target - x) - kd*v, max_force_n)`) and directional impulses quantized strictly to integer `sim_step` boundaries.
  - 7-state control arbitration (`IDLE`, `POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_PAUSED_EDIT`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING`, `FAULT_ESTOP`) with 6-DoF Damped Least Squares Drag-IK via `mj_jacSite`, Shadow Observe (`0` leaked policy actions), and `200 ms` (configurable `100–500 ms`) smoothstep `HANDOFF_BLENDING` (peak `|Δqvel| = 0.0301 rad/s`, peak `|qacc| = 16.20 rad/s²`, mandatory `reset_action_chunk=true`).
- **Agent Causal Diff (`actua-timeline`, `actua-mcp`, `actua-server`)**:
  - Structured `intervene(action="poll_human")` and WS `0.3.0` `human_diff_ready` payload in **`114–115 / 300` `o200k_base` tokens** reporting intervention kind, target entity, displacement/force/param delta, and pre/post task metric impact.
- **Deterministic Replay & Demonstration Dataset Exporters (`actua-timeline`, `actua-cli`, `packages/actua-py`)**:
  - Self-contained `.actuabundle` STORE-only ZIP archive with inlined VFS assets and `0.0` L∞ error offline replay (`actua export --format actuabundle`, `actua replay --bundle`).
  - **LeRobot v2** exporter powered by a zero-extra-dependency pure-Rust Parquet v1 writer (verified with `pyarrow.parquet.read_table()`) and **RLDS** exporter (`actua export --format lerobot|rlds`), both carrying boolean `is_human_intervention` masks.
  - `actua.datasets` Python SDK (`validate_lerobot`, `load_lerobot`, `validate_rlds`, `load_rlds`, `validate_actuabundle`, `load_actuabundle`, `extract_dagger_interventions`).
- **Web Studio M3 (`actua-server` WS `0.3.0`, `apps/studio`)**:
  - Interactive spring-drag & 6-DoF Drag-IK gizmo/keyboard/gamepad takeover, 4-state viewport visual indicators, Human Diff inspector, and one-click `.actuabundle` / LeRobot v2 / RLDS export.

### Security
- **Canonicalized `--root` Symlink Sandbox**: Enforced across `actua-mcp` and `actua-server` (`export_dataset`), rejecting `..` traversals and dangling file/directory symlinks escaping configured roots.
- **Recursive URDF/MJCF XML Sanitization & `mjVFS` Preloading**: Rejects `<!DOCTYPE`, `<!ENTITY`, oversized (> 16 MiB) XMLs, and escaping `<include>`/`<mesh>`/`<texture>`/`<hfield>`/`<skin>`/`<flexcomp>`/`<model>`/`package://` paths; preloads verified assets into MuJoCo `mjVFS` so MuJoCo never invokes host `fopen()`.
- **Hardened `.actuabundle` & Parquet Parsing**: Rejects UNIX symlinks, duplicate ZIP entries, unsigned extra members, absolute/drive-prefixed paths, zip-slip, and zip-bombs; bounds `ACTB` frame lengths and Parquet Thrift footer recursion/element budgets.
- **Localhost IPC & WebSocket Protection**: Localhost-only WebSocket `Origin` validation (anti-CSWSH) with explicit `WebSocketConfig` frame/message caps (`1 MiB` / `4 MiB`), and `0o600` + `is_socket()` UDS socket protection.

### Verified Test Suite Summary (`v0.1.0`)
- **Rust workspace (`cargo test --workspace`)**: **103 passed, 0 failed** (`cargo fmt --check` clean, `cargo clippy --workspace --all-targets -- -D warnings` 0 warnings).
- **Web Studio (`apps/studio`, Vitest)**: **67 passed, 0 failed** across 7 test files (`tsc --noEmit` & `vite build` clean).
- **Python SDK (`packages/actua-py`, pytest)**: **23 passed, 0 failed** across 4 test files (`actua.__version__ == "0.1.0"`).
- **CI QA Gates (`.github/workflows/ci.yml`)**: All 6 jobs (`rust-check`, `web-studio`, `m1-gates`, `python-sdk`, `m2-gates`, `m3-gates`) enforced on every PR.

[0.1.0]: https://github.com/Fangwenky/actua/releases/tag/v0.1.0
