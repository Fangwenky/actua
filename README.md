# Actua

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Release: v0.1.0](https://img.shields.io/badge/Release-v0.1.0-06B6D4.svg)](CHANGELOG.md)
[![Rust 1.87+](https://img.shields.io/badge/Rust-1.87%2B-orange.svg)](Cargo.toml)
[![MuJoCo 4.2.0](https://img.shields.io/badge/MuJoCo-4.2.0_Apache--2.0-22C55E.svg)](crates/actua-mujoco-sys/build.rs)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)](packages/actua-py/pyproject.toml)
[![Web Studio](https://img.shields.io/badge/Studio-Vite_%2B_Three.js_%2B_WS_0.3.0-8B5CF6.svg)](apps/studio/package.json)

**English** | [简体中文](README.zh-CN.md)

> **Actual** (real-world physics) + **Actuate** (embodied control)  
> An **agent-native, lightweight, deterministic real-world physics & embodied AI simulation platform** built in Rust on Apache-2.0 MuJoCo 4.2.0.

Actua converges interactive physics experimentation, CAD/mechanism validation, and closed-loop embodied AI (VLA/RL) with human-in-the-loop demonstration capture onto a single deterministic `DSL -> SimKernel -> Event-Sourced DAG` pipeline—without multi-GB installs, `libosmesa`, hand-written XML/quaternions, or bloated 50-tool MCP schemas.

---

## Visual Showcase

Every screenshot, 4-view render, metric RGB-D collage, animation, and standalone HTML replay below was generated directly from the compiled release `actua` binary (`MuJoCo 4.2.0`) and a real Headless Chromium browser connected live to `actua serve` over WebSocket Protocol `0.3.0`.

### Live Web 3D Studio (`Native · linux-x86_64-mj4.2.0`)

| Dark Engineering Viewport (Live `actua serve` + 3rd-Person PiP + 8-DoF Telemetry) | Light Paper Viewport (Live Theme Toggle + Branch Timeline DAG) |
| :---: | :---: |
| ![Actua Studio Live Dark](docs/showcase/studio_live_dark.png) | ![Actua Studio Live Light](docs/showcase/studio_live_light.png) |

#### `HUMAN_TAKEOVER` (2px Cyan Frame · 6-DoF Drag-IK Gizmo · Live Depth16 PiP · `< 300`-Token `Intervention Diff`)

![Actua Studio Human Takeover & 6-DoF Drag-IK](docs/showcase/studio_takeover_ik.png)

### Real Physics Animations & Metric RGB-D Sensors

| Scenario A — Inclined Ramp Slider Collision (`actua run --render`) | Scenario C — 6-DoF Arm Motion, Takeover & 200 ms Handoff (`actua export --simulate-handoff`) |
| :---: | :---: |
| ![Scenario A Ramp Motion](docs/showcase/scenario_a_motion.gif) | ![Scenario C Grasp & Takeover](docs/showcase/scenario_c_grasp.gif) |

| Scenario C — Real Dual Metric RGB-D (`cam_front` + `cam_wrist` RGB8 & Depth16 Turbo) |
| :---: |
| ![Scenario C Metric RGB-D Collage](docs/showcase/scenario_c_rgbd_collage.png) |

### Official Benchmark Scenarios — 4-View Renders (`ISO / TOP / FRONT / SIDE`)

| Scenario A · Ramp Slider (`scenario_a_ramp.actua`) | Scenario B · Concave STL L-Bracket (`scenario_b_drop.actua`) | Scenario C · 6-DoF Arm + Mug (`scenario_c_grasp.actua`) |
| :---: | :---: | :---: |
| ![Scenario A 4-View](docs/showcase/scenario_a_4view.png) | ![Scenario B 4-View](docs/showcase/scenario_b_4view.png) | ![Scenario C 4-View](docs/showcase/scenario_c_4view.png) |

### Interactive Standalone HTML Replay & Live Browser E2E

- **Zero-Dependency Standalone Replay Viewer**: Open [`docs/showcase/demo_standalone_viewer.html`](docs/showcase/demo_standalone_viewer.html) locally in any browser (exported directly from Web Studio while connected to `Native · linux-x86_64-mj4.2.0`) to orbit the 3D scene, scrub playback, toggle Dark/Light theme, and compare `Main Baseline` vs. forked branch with Ghost overlay—zero servers or external assets required.
- **Reproducible Real-Browser E2E (`apps/studio/e2e/live-studio.mjs`)**: Spawns native `actua serve` + Vite preview and verifies live WS `0.3.0` authority (`Native · <platform_tag>`), WebGL 3D rendering, PiP RGB/Depth switching, branch fork, parameter commit, `HUMAN_TAKEOVER` + 6-DoF Drag-IK + live `HumanDiffReady`, and standalone HTML export in real Headless Chromium:
  ```bash
  cargo build --release -p actua-cli
  cd apps/studio && npm ci && npm run build && npm run e2e:live
  ```

---

## One Engine, Three Unified Pillars

| Pillar | Workflow | Shipped Capabilities (`v0.1.0`) |
| :--- | :--- | :--- |
| **Scenario A — Interactive Physics Workbench** | Scientific experimentation, sweeps & agent iteration | Declarative **Actua DSL v0.1** (degree-first rotations, semantic spatial anchors `on()`/`at()`/`mount()`, embedded GBNF grammar), **18 built-in materials**, **7 ERROR + 6 WARN Physics Lint** with Copy-on-Write (CoW) transactional rollback, and an **Event-Sourced DAG timeline** with keyframe snapshots, branch forking, and A/B diff. |
| **Scenario B — Structural & CAD Mesh Validation** | Rapid mechanical, drop & stability verification | External **`STL` / `OBJ` / `GLB`** mesh import with manifold checks & auto-repair, exact signed-tetrahedron volume / CoM / 3×3 inertia tensor integration, pure-Rust convex decomposition (`VHACD`/`CoACD`) cached by asset SHA-256 in `.actua-cache/`, and multi-pose goal verification. |
| **Scenario C — Embodied Closed-Loop & Human-in-the-Loop Data** | VLA/RL evaluation, adversarial stress-testing & DAgger datasets | **URDF / MJCF** robot import with semantic joint groups & grippers, headless **`wgpu`** + pure-Rust CPU metric **RGB-D + segmentation** cameras, high-frequency **`ACTB` v1 Policy Bridge** + HTTP VLA adapter + Python SDK (`actua-py`), virtual spring-damper perturbation, **6-DoF DLS Drag-IK takeover** + **200 ms smoothstep `HANDOFF_BLENDING`** + **Shadow Observe**, `.actuabundle` deterministic offline replay, and **LeRobot v2** (zero-extra-dep pure-Rust Parquet v1 writer) & **RLDS** export. |

---

## Architecture

```mermaid
flowchart LR
    Inputs["Actua DSL v0.1 / URDF / MJCF / STL-OBJ-GLB"] --> DSL["actua-dsl & actua-kernel (18 Materials, 13-Rule Physics Lint, CoW Rollback, CoACD Cache)"]
    DSL --> MJ["actua-mj (MuJoCo 4.2.0 via pure Apache-2.0 actua-mujoco-sys)"]
    MJ --> DAG["actua-timeline (Event-Sourced DAG, Fork / A-B Diff, Deterministic Replay)"]

    DAG --> MCP["actua-mcp (5 Primitives, 670 o200k Tokens, --root Sandbox)"]
    DAG --> Server["actua-server (WS 0.3.0, Spring Drag, 6-DoF DLS Drag-IK)"]
    Server --> Studio["apps/studio (Three.js 3D Viewport, Timeline DAG, PiP RGB-D)"]
    DAG --> Bridge["actua-bridge (ACTB v1 UDS/TCP + VLA HTTP Chunk Client)"]
    Bridge --> PySDK["packages/actua-py (ActuaEnv, VlaClient, actua.datasets DAgger)"]
    MJ --> Render["actua-render (Headless wgpu / CPU Metric RGB-D & Seg)"]
    DAG --> Export["Exporters (.actuabundle ZIP, LeRobot v2 Parquet, RLDS)"]
```

---

## Verified Benchmarks

All measurements below are real, reproducible results from Actua's verification suites (no synthetic estimates):

| Benchmark / Gate | Measured Result | Acceptance Gate |
| :--- | :--- | :--- |
| **MCP `tools/list` Schema Budget** (`5` primitives: `define`, `simulate`, `observe`, `intervene`, `export`) | **`670 / 1,000`** `o200k_base` tokens | `< 1,000` tokens |
| **`intervene(action="poll_human")` Human Diff** | **`114–115 / 300`** `o200k_base` tokens | `< 300` tokens |
| **`observe(detail="summary")` Digest** | **`268–302`** `o200k_base` tokens | `150–350` tokens |
| **Policy Bridge — Proprioceptive Closed-Loop** (`--release` UDS) | **`2,392–5,845 Hz`** (`P99 < 0.8 ms`) | `>= 200 Hz`, `P99 < 3.0 ms` |
| **Policy Bridge — Dual `224×224` RGB-D Closed-Loop** (`--release` UDS, pure-Rust CPU fallback) | **`187–211 Hz`** | `>= 30 Hz` |
| **Multi-View Metric Depth Reprojection Error** | **`<= 0.73 mm`** (`Depth32Float` max `0.31 mm`, `Depth16` max `0.73 mm`) | `< 2.0 mm` |
| **Wrist Camera Extrinsic Sync vs. `mjData`** | **`6.4e-17 m`** | Sub-millimeter |
| **Takeover & `200 ms` `HANDOFF_BLENDING` Smoothness** | Peak `\|Δqvel\| = 0.0301 rad/s`, peak `\|qacc\| = 16.20 rad/s²` | `< 0.15 rad/s`, `< 60.0 rad/s²` |
| **Shadow Observe & Stale Chunk Flush** | **`0`** leaked policy actions during takeover; **`100%`** chunk flush (`reset_action_chunk=true`) | `0` leaks, `100%` flush |
| **Bit-Exact Determinism & Offline Replay** | **`100/100`** bit-exact replay; `.actuabundle` offline replay **`0.0`** L∞ error | `100/100`, `0.0` error |
| **Zero-Dep Pure-Rust Parquet v1 Writer** (LeRobot v2) | Verified by `pyarrow.parquet.read_table()` | Valid PAR1 + schema |
| **In-Place Perturbation Latency** (`20,000` ops avg) | **`~0.47 µs`** | `< 10 µs` |

---

## 5-Minute Quickstart

### Step 1: Prerequisites & Build

- **Rust `1.87+`** (`cargo`, `rustc`) and a C11 compiler (`cc`)
- **Python `3.10+`** (for `packages/actua-py` and benchmark harnesses; stdlib-only core)
- **Node.js `22+`** (optional, for `apps/studio` Web 3D Studio)

Build the release CLI binary:

```bash
cargo build --release -p actua-cli
./target/release/actua --version
```

> **Automatic MuJoCo 4.2.0 Resolution**: On first build, `crates/actua-mujoco-sys/build.rs` automatically downloads the official Apache-2.0 **MuJoCo 4.2.0** prebuilt archive, verifies its pinned **SHA-256** digest, caches it in `~/.cache/actua/mujoco-4.2.0` (overridable via `ACTUA_MUJOCO_CACHE_DIR`), and embeds the shared-library `rpath` so `./target/release/actua` runs out-of-the-box without setting `LD_LIBRARY_PATH`.  
> For air-gapped or single-binary builds, set `MUJOCO_DIR=/path/to/mujoco-4.2.0` (dynamic) or `MUJOCO_STATIC_DIR=/path/to/mujoco-static` (static).

---

### Step 2: Run Scenarios A, B, and C via CLI

```bash
# Scenario A — Inclined ramp slider collision: evaluate, run with summary + 4-view PNGs
./target/release/actua eval examples/scenario_a_ramp.actua
./target/release/actua run examples/scenario_a_ramp.actua --duration-s 2.0 --summary --render /tmp/actua-demo/views

# Scenario B — Concave STL L-bracket: strict Physics Lint (JSON) + 5-run bit-exact replay
./target/release/actua lint --strict --format json examples/scenario_b_drop.actua
./target/release/actua replay examples/scenario_b_drop.actua --duration-s 1.0 --determinism-runs 5

# Scenario C — 6-DOF URDF arm + dual RGB-D cameras + ceramic mug grasp
./target/release/actua eval examples/scenario_c_grasp.actua
./target/release/actua run examples/scenario_c_grasp.actua --steps 200 --summary
```

---

### Step 3: Connect to AI Agents (MCP)

Actua exposes a newline-delimited JSON-RPC 2.0 stdio MCP server (`actua mcp`) with exactly **5 primitives** (`define`, `simulate`, `observe`, `intervene`, `export` — `670` `o200k_base` tokens total) plus the read-only `actua://spec/dsl` grammar resource, strictly confined to `--root` (or `ACTUA_MCP_ROOT`).

Add Actua to **Claude Code**, **Cursor**, or **Codex** MCP settings:

```json
{
  "mcpServers": {
    "actua": {
      "command": "/absolute/path/to/actua/target/release/actua",
      "args": ["mcp", "--root", "/absolute/path/to/actua"]
    }
  }
}
```

Quick stdio smoke test:

```bash
printf '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"cli","version":"0.1.0"}}}\n{"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}}\n' \
  | ./target/release/actua mcp --root .
```

---

### Step 4: Launch Live Web 3D Studio

Terminal 1 — start `actua-server` (WebSocket Protocol **`0.3.0`** on `ws://127.0.0.1:7310/ws/studio`, backward-compatible with `0.1.0` & `0.2.0`):

```bash
./target/release/actua serve examples/scenario_c_grasp.actua --port 7310 --root .
```

Terminal 2 — start `apps/studio`:

```bash
cd apps/studio
npm ci
npm run dev
```

Open `http://localhost:5173/`. Studio supports dual-source **Offline Preview** and **Native Authority** handoff, timeline branching & ghost A/B overlays, live **Robot Camera PiP** (`RGB` + metric `Depth`), virtual spring-damper object dragging, **6-DoF DLS Drag-IK** human takeover with `200 ms` smoothstep `HANDOFF_BLENDING`, `< 300`-token `Human Diff` inspection, and one-click `.actuabundle` / LeRobot v2 / RLDS export.

---

### Step 5: Embodied Policy Bridge & Demonstration Dataset Export

#### A. Closed-Loop Policy Bridge (`ACTB` v1 + `actua-py` + Mock VLA HTTP)

Terminal 1 — start the native `ACTB` v1 Policy Bridge:

```bash
./target/release/actua bridge examples/scenario_c_grasp.actua \
  --uds /tmp/actua-bridge.sock \
  --clock lockstep \
  --hz 50 \
  --depth-format Depth16
```

Terminal 2 (optional) — start the deterministic Mock VLA HTTP action-chunk server:

```bash
python3 tests/embodied_bench/mock_vla_server.py \
  --host 127.0.0.1 --port 8000 --chunk-size 16 --dof 7
```

Terminal 3 — install `actua-py` and run closed-loop Scenario C evaluation (or connect directly via `ActuaEnv`):

```bash
python3 -m pip install -e packages/actua-py
python3 -m actua_py.eval_scenario_c \
  --endpoint unix:///tmp/actua-bridge.sock \
  --vla-url http://127.0.0.1:8000 \
  --steps 40 \
  --rollout-out /tmp/actua-rollout.json
```

Minimal Gymnasium-style Python loop using `actua.connect`:

```python
import actua

with actua.connect("unix:///tmp/actua-bridge.sock", cameras=["cam_wrist", "cam_front"]) as env:
    obs, info = env.reset(seed=2026)
    for _ in range(20):
        obs, reward, terminated, truncated, info = env.step(obs["proprio"]["qpos"])
        if terminated or truncated:
            break
```

#### B. Export `.actuabundle`, LeRobot v2 (Parquet), and RLDS + Extract DAgger Corrections

```bash
mkdir -p /tmp/actua-demo

# Deterministic offline replay archive (.actuabundle) with adversarial spring-drag demo
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --adversarial-demo --format actuabundle \
  --out /tmp/actua-demo/scenario_c.actuabundle
./target/release/actua replay --bundle /tmp/actua-demo/scenario_c.actuabundle

# LeRobot v2 (pure-Rust Parquet v1) & RLDS demonstration datasets with human-takeover handoff masks
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --simulate-handoff --format lerobot \
  --out /tmp/actua-demo/lerobot_v2
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --simulate-handoff --format rlds \
  --out /tmp/actua-demo/rlds
```

Validate all three artifacts and extract contiguous human-correction segments for DAgger fine-tuning in Python:

```python
from actua.datasets import (
    extract_dagger_interventions,
    load_rlds,
    validate_actuabundle,
    validate_lerobot,
    validate_rlds,
)

assert validate_actuabundle("/tmp/actua-demo/scenario_c.actuabundle").passed
assert validate_lerobot("/tmp/actua-demo/lerobot_v2").passed
assert validate_rlds("/tmp/actua-demo/rlds").passed

dataset = load_rlds("/tmp/actua-demo/rlds")
segments = extract_dagger_interventions(dataset, context_before=2, context_after=2)
print(f"Extracted {len(segments)} DAgger segment(s); first span={segments[0].start_frame}..{segments[0].end_frame}")
```

---

## Workspace Layout & Crates Overview

| Path | Component | Role |
| :--- | :--- | :--- |
| [`crates/actua-mujoco-sys`](crates/actua-mujoco-sys) | `actua-mujoco-sys` | Pure Apache-2.0 thin C FFI bindings to MuJoCo 4.2.0 core C API with SHA-256 prebuilt cache & `MUJOCO_DIR`/`MUJOCO_STATIC_DIR` overrides. |
| [`crates/actua-kernel`](crates/actua-kernel) | `actua-kernel` | Backend-agnostic `SimKernel` trait, 13-rule Physics Lint gate (`7` ERROR + `6` WARN), STL/OBJ/GLB exact tetrahedral inertia + CoACD cache, and recursive URDF/MJCF XML sanitizer. |
| [`crates/actua-mj`](crates/actua-mj) | `actua-mj` | MuJoCo 4.2.0 `SimKernel` implementation: `mjVFS` asset preloading, `< 10 µs` in-place perturbations, `mjSpec` coalesced recompilation, and 6-DoF DLS Drag-IK via `mj_jacSite`. |
| [`crates/actua-dsl`](crates/actua-dsl) | `actua-dsl` | Actua DSL v0.1 lexer, parser, semantic anchor layout solver, 18 calibrated physical materials, and embedded `actua.gbnf` grammar. |
| [`crates/actua-timeline`](crates/actua-timeline) | `actua-timeline` | Event-Sourced deterministic timeline DAG, keyframe snapshots, fork/A-B diff, `< 300`-token `Human Diff`, `.actuabundle` ZIP archive, zero-dep pure-Rust Parquet v1 writer, and LeRobot v2 / RLDS exporters. |
| [`crates/actua-render`](crates/actua-render) | `actua-render` | Headless `wgpu` offscreen RGB-D + segmentation renderer (zero `libosmesa`) with metric-depth pure-Rust CPU fallback and 4-view debug PNG sheets. |
| [`crates/actua-bridge`](crates/actua-bridge) | `actua-bridge` | High-frequency `ACTB` v1 binary Policy Bridge (UDS/TCP), lockstep/paced clocks, Shadow Observe + 200 ms `HANDOFF_BLENDING` arbitration, VLA HTTP client, and detached rollout replay. |
| [`crates/actua-mcp`](crates/actua-mcp) | `actua-mcp` | Minimal 5-primitive stdio MCP server (`define`, `simulate`, `observe`, `intervene`, `export`), `16 MiB` frame cap, and canonicalized `--root` symlink sandbox. |
| [`crates/actua-server`](crates/actua-server) | `actua-server` | Local HTTP + WebSocket (`0.3.0`) simulation server backing Actua Web Studio with pose streaming, spring drag, Drag-IK, `human_diff_ready`, and sandboxed dataset export. |
| [`crates/actua-cli`](crates/actua-cli) | `actua` CLI | Unified binary: `eval`, `lint`, `run`, `replay`, `export`, `serve`, `mcp`, `bridge`, `rollout`, and `depth-fixture`. |
| [`packages/actua-py`](packages/actua-py) | `actua-py` | Zero-heavy-dependency Python 3.10+ SDK: `ActuaBridgeClient`, Gymnasium `ActuaEnv`, `VlaClient`, `eval_scenario_c`, and `actua.datasets` (LeRobot/RLDS/`.actuabundle` validators & DAgger extractor). |
| [`apps/studio`](apps/studio) | `@actua/studio` | Vite + TypeScript + Three.js Web 3D interactive studio: timeline DAG, ghost A/B overlay, PiP RGB-D cameras, joint telemetry, Drag-IK takeover, and zero-chrome Standalone Viewer. |
| [`examples/`](examples/) | Benchmark Scenes | Official Scenarios A (`scenario_a_ramp.actua`), B (`scenario_b_drop.actua`), and C (`scenario_c_grasp.actua`) with Apache-2.0 meshes and URDF assets. |

---

## Security Highlights

Actua treats scenes, meshes, robot XMLs, bundles, and local IPC as untrusted inputs by default:

- **Canonicalized `--root` Symlink Sandbox**: All MCP file reads/exports and Studio `export_dataset` outputs canonicalize against configured `--root` directories, blocking `..` traversals as well as dangling file and directory symlinks pointing outside allowed roots.
- **Recursive URDF/MJCF XML Sanitization & `mjVFS` Preloading**: Rejects `<!DOCTYPE`, `<!ENTITY`, oversized (> 16 MiB) or deeply nested XMLs, and host-escaping `<include>`/`<mesh>`/`<texture>`/`<hfield>`/`<skin>`/`<flexcomp>`/`<model>`/`package://` paths before preloading every verified asset into MuJoCo's in-memory `mjVFS` so MuJoCo never falls back to host `fopen()`.
- **Hardened Deterministic `.actuabundle` Archives**: STORE-only ZIP archives with a SHA-256 `manifest.json` verified on load; strictly rejects UNIX symlinks, duplicate member names, unsigned/smuggled extra members, absolute paths / Windows drive prefixes, `..` zip-slip paths, and zip-bomb size ratios.
- **Localhost IPC & WebSocket Hardening**: `actua-server` enforces localhost-only WebSocket `Origin` validation against CSWSH (`localhost`, `127.0.0.1`, `[::1]`) and explicit `WebSocketConfig` frame/message caps (`1 MiB` / `4 MiB`); `actua-bridge` secures UDS listeners with `0o600` permissions and `is_socket()` verification before unlinking stale paths, while `actua-py` bounds `ACTB` header payload sizes and Thrift metadata recursion/element budgets.

---

## Documentation & Specifications

- [Changelog (`v0.1.0`)](CHANGELOG.md)
- [Cross-Team Architecture Alignment](docs/alignment.md)
- [V1 PRD & Core Protocols (DSL v0.1, MCP, Policy Bridge, Timeline)](docs/prd/actua-v1-prd-and-protocols.md)
- [Technical Research & Benchmarks](docs/research/actua-phase0-tech-research.md)
- [Web 3D Viewport UI/UX Specification](docs/design/actua-ui-ux-spec.md)
- [Exit Checklists: M1](tests/M1_EXIT_CHECKLIST.md) · [M2](tests/M2_EXIT_CHECKLIST.md) · [M3](tests/M3_EXIT_CHECKLIST.md)

---

## License

Actua is licensed exclusively under the **Apache License, Version 2.0** ([LICENSE](LICENSE)) — zero `mujoco-rs`, zero `libosmesa`, and zero copyleft dependencies.
