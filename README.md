# Actua

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Status: Phase 0 Baseline](https://img.shields.io/badge/Status-Phase_0_Baseline-06B6D4.svg)](docs/alignment.md)

> **Actual** (real-world physics) + **Actuate** (embodied control)  
> An **agent-native, lightweight, deterministic real-world physics & embodied AI simulation platform**.

Actua brings the declarative, low-token, transactional workflow to physical experimentation, CAD/mechanism validation, and closed-loop embodied AI (VLA/RL) evaluation—without multi-GB installs, brittle hand-written XML/quaternions, or bloated 50-tool MCP schemas.

---

## One Engine, Three Unified Scenarios

Actua converges three traditionally fragmented workflows onto a single `World -> SimKernel -> Timeline` pipeline:

| Scenario | Focus | Capabilities |
| :--- | :--- | :--- |
| **A — Interactive Physics Lab** | Scientific & educational experimentation | Built-in geometric primitives (`box`, `sphere`, `cyl`, `ramp`), preset material library, probes, event breakpoints, parameter sweeps, and energy/force verification. |
| **B — CAD / Mechanism Verification** | Fast structural & mechanical validation | External mesh import (`STL`/`GLB`/`OBJ`) with manifold checks, signed-tetrahedron mass/CoM/inertia integration, support-polygon static stability, cached automatic convex decomposition (`VHACD`/`CoACD` under `.actua-cache/`), and multi-pose drop/mechanism tests. |
| **C — Embodied AI / VLA Closed-Loop & Human-in-the-Loop Perturbation** | Policy evaluation, adversarial stress-testing & DAgger data loops | URDF/MJCF robots, headless wrist & third-person RGB-D cameras, high-frequency Policy Bridge, real-time human dragging/impulse perturbations, zero-jump human takeover (`HANDOFF_BLENDING`), structured `Human Diff` feedback to agents, and dataset export. |

---

## Core Architecture Pillars

- **MuJoCo 4.2 Native Kernel + Dual-Track WASM**
  - Pluggable Rust `SimKernel` backed by **MuJoCo 4.2.x (Apache-2.0)** via a minimal pure Apache-2.0 **`actua-mujoco-sys`** FFI layer (~80 core C API symbols, statically linked for single-binary distribution).
  - Sub-10 µs in-place `mjModel`/`mjData` updates for forces, friction, and constraint toggling; coalesced `mjSpec` + `mj_recompile` for structural edits with stable semantic handle mapping.
  - **Dual-track WASM**: lightweight pure-Rust `actua-dsl-wasm` (`< 500 KB`) for DSL/Lint/transactions alongside official DeepMind `@mujoco/mujoco` 4.2.x (`~2.79 MB` gzip) in a browser Web Worker for zero-latency `preview` interaction, while authoritative engineering verdicts and trajectory hashes are signed by native Rust nodes with platform provenance tags (e.g., `linux-x86_64-mj4.2.0`).
- **Actua DSL v0.1 + Physics Lint**
  - Pipe-oriented declarative scene language designed for high first-pass LLM reliability: semantic path addressing (zero raw indices), degree-first rotations (`rot(rx, ry, rz)`), and relative spatial anchors (`on(surface)`, `at(...)`, `mount(parent.anchor)`).
  - Pre-commit **Physics Lint** catches interpenetration, invalid mass/inertia, joint limit violations, and unstable timesteps—automatically rolling back via Copy-on-Write (CoW) transactions with entity-level fix suggestions.
- **Minimal 5-Primitive MCP (`actua-mcp`)**
  - Control plane compressed into exactly 5 composable tools: **`define`**, **`simulate`**, **`observe`**, **`intervene`**, and **`export`**—keeping the total `tools/list` JSON schema strictly **`< 1,000` `o200k` tokens**.
  - CoW commits, timeline branching/rollback, and structured `Human Diff` polling live cleanly inside `define` and `intervene`.
- **High-Frequency Policy Bridge + Headless `wgpu` RGB-D**
  - Strict control-plane / data-plane separation: binary UDS/WebSocket Policy Bridge (`20–500 Hz`) plus HTTP/gRPC VLA adapters and a Gymnasium-compatible Python SDK (`actua-py`), supporting both deterministic lockstep and paced real-time clocks.
  - **Zero-OSMesa headless rendering**: Phase 1 ships an embedded `< 100 KB` zero-dependency pure-Rust CPU rasterizer so `observe` produces multi-view diagnostic renders in any headless container; Phase 2 adds trimmed Rust **`wgpu`** (Vulkan/Metal/DX12 or Mesa Lavapipe software fallback at `120–500 FPS` for `224×224`) outputting synchronized `Rgba8UnormSrgb` + `Depth32Float` + instance segmentation IDs while sharing WGSL shaders with the WebGPU viewport.
- **Event-Sourced Deterministic Timeline & Human-in-the-Loop Arbitration**
  - Bit-exact same-platform replay from `(DSL, seed, InterventionLog)`, keyframe snapshots, Git-like timeline forks, and ghost A/B trajectory comparison.
  - 7-state control arbitration mapped 1:1 to semantic viewport indicators (`POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING` defaulting to `200 ms` with mandatory `reset_action_chunk=true` to flush stale VLA action chunks).

---

## Architecture & Phase 0 Baseline Docs

All frozen Phase 0 specifications, architectural rulings, technology benchmarks, and UI/UX designs live in [`docs/`](docs/):

- [**Phase 0 Cross-Team Alignment & Frozen Baseline**](docs/alignment.md) — Cross-team architectural decisions (MuJoCo 4.2 FFI & dual-track WASM, 5-primitive MCP naming, OSMesa-free rendering tiers, takeover arbitration parameters, and convex decomposition caching).
- [**V1 PRD & Core Protocols (`Actua DSL v0.1`, MCP, Policy Bridge, Timeline)**](docs/prd/actua-v1-prd-and-protocols.md) — Complete product specification, acceptance criteria (`V1`–`V3`), DSL grammar & examples, MCP schema, Policy Bridge protocol, and Event-Sourced timeline data model.
- [**Phase 0 Technical & Competitive Research**](docs/research/actua-phase0-tech-research.md) — Deep-dive benchmarks comparing MuJoCo 4.2, Rapier3D, Jolt, Avian, headless `wgpu`/Lavapipe rendering, WASM feasibility, and existing simulation/MCP ecosystems.
- [**Web 3D Viewport UI/UX & Design Specification**](docs/design/actua-ui-ux-spec.md) — *Precision Kinetic Instrument* design system, semantic color coding, dark/light tokens, A/B/C mode layouts, and human-in-the-loop interaction flows.
- [**Interactive Web Viewport Concept Prototype**](docs/design/actua-viewport-concept.html) — Standalone single-file interactive HTML concept demonstrating dark/light themes, A/B/C modes, perturbation controls, and export views.

---

## Roadmap

### Phase 1 (V1) — Deterministic Core + Scenarios A & B
- `SimKernel` trait + native MuJoCo 4.2 backend (`actua-mujoco-sys` / `actua-mj`) and `actua-dsl-wasm`.
- Actua DSL v0.1 parser, spatial layout solver, 15+ preset materials, Physics Lint gate, and CoW transaction rollback.
- `STL`/`GLB`/`OBJ` import pipeline with exact inertia integration and `.actua-cache/` SHA-256 convex decomposition cache.
- 5-primitive stdio MCP server (`define`, `simulate`, `observe`, `intervene`, `export`) + zero-dependency CPU multi-view debug renderer.
- Event-Sourced timeline (record, keyframe, fork, replay, A/B diff) and initial Web 3D Studio viewport.

### Phase 2 (V2) — Embodied AI Closed-Loop (Scenario C)
- URDF/MJCF robot assembly importer with semantic joint groups, end-effector anchors, and actuator abstractions.
- Headless `wgpu` RGB-D + instance segmentation pipeline (`actua-render`) for wrist and fixed cameras.
- High-frequency Policy Bridge (`actua-bridge`: `>= 200 Hz` proprioceptive, `>= 30 Hz` dual `224×224` RGB-D) and Gymnasium Python SDK (`actua-py`).
- Embodied semantic metrics in `observe` (grasp slip, EE tracking error, torque saturation) and Studio PiP camera + joint telemetry panels.

### Phase 3 (V3) — Human-in-the-Loop Adversarial Perturbation & Data Loop
- Real-time spring-damper object dragging, directed impulse forces, and live friction/mass hot-edits logged at exact `sim_step` boundaries.
- Smooth human takeover (`Drag-IK` / keyboard / gamepad / SpaceMouse) and `HANDOFF_BLENDING` return-to-policy with VLA chunk flushing.
- Structured `Human Diff` (`intervene`) feeding failure attribution back to MCP agents in `< 300` tokens.
- Standard **LeRobot** (Parquet + MP4), **RLDS**, and **HDF5** episode/demonstration export with `is_human_intervention` masks for DAgger fine-tuning.

---

## License

Actua is licensed under the **Apache License, Version 2.0**. See [LICENSE](LICENSE) for the full text.
