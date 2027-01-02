# Actua

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Release: v0.2.0](https://img.shields.io/badge/Release-v0.2.0-06B6D4.svg)](CHANGELOG.md)
[![Platforms: Linux | macOS Metal | Windows DX12](https://img.shields.io/badge/Platforms-Linux_%7C_macOS_Metal_%7C_Windows_DX12-0EA5E9.svg)](crates/actua-render/Cargo.toml)
[![Rust 1.87+](https://img.shields.io/badge/Rust-1.87%2B-orange.svg)](Cargo.toml)
[![MuJoCo 4.2.0](https://img.shields.io/badge/MuJoCo-4.2.0_Apache--2.0-22C55E.svg)](crates/actua-mujoco-sys/build.rs)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)](packages/actua-py/pyproject.toml)
[![Web Studio](https://img.shields.io/badge/Studio-PBR_%2B_Three.js_%2B_WS_0.4.0-8B5CF6.svg)](apps/studio/package.json)

**English** | [简体中文](README.zh-CN.md)

> **Actual** (real-world physics) + **Actuate** (embodied control)  
> An **agent-native, lightweight, deterministic real-world physics & embodied AI simulation platform** built in Rust on Apache-2.0 MuJoCo 4.2.0 — supporting **Linux (`x86_64`)**, **macOS (`Apple Silicon` Metal)**, and **Windows (`x64` DX12)**.

Actua converges interactive physics experimentation, CAD/mechanism validation, and closed-loop embodied AI (VLA/RL) with human-in-the-loop demonstration capture onto a single deterministic `DSL v0.2 / MJCF / URDF / CAD -> SimKernel -> Event-Sourced DAG` pipeline—without multi-GB installs, `libosmesa`, hand-written XML/quaternions, or bloated 50-tool MCP schemas.

---

## Visual Showcase

Every screenshot, `1280×960` full-mesh 4-view studio sheet, `512×512` metric RGB-D collage, physics animation, and standalone HTML replay below was generated directly from the compiled release `actua` binary (`MuJoCo 4.2.0`) and a real Headless Chromium browser connected live to `actua serve` over WebSocket Protocol `0.4.0` + `GET /api/scene-graph`.

### 1. Live Web Studio v0.2 Real-Time PBR Viewport (`Native · linux-x86_64-mj4.2.0`)

Real-time PBR + studio IBL + soft PCF shadows + universal MuJoCo Z-up `SceneGraphRenderer` rendering full 55k–61k-triangle robot meshes, dynamic N-DoF joint sliders, interactive Scene Tree hierarchy, and live `actua-render` PiP cameras:

| 7-DoF Franka Emika Panda — Dark Studio PBR + 9-DoF Live Controls | 6-DoF SO-ARM100 — Light Lab PBR + Expanded Scene Tree |
| :---: | :---: |
| ![Actua Studio v0.2 Live Dark — Franka Panda](docs/showcase/studio_live_dark.png) | ![Actua Studio v0.2 Live Light — SO-ARM100](docs/showcase/studio_live_light.png) |

#### `HUMAN_TAKEOVER` (2px Cyan Frame · 6-DoF Drag-IK Gizmo · Live Wrist RGB PiP · Real `Intervention Diff · Live WS`)

![Actua Studio v0.2 Human Takeover & 6-DoF Drag-IK](docs/showcase/studio_takeover_ik.png)

### 2. Out-of-the-Box Real Open-Source Robots & Precision CAD (`1280×960` 4-View Renders)

Drop any `.xml` (MJCF), `.urdf` (ROS URDF with automatic adjacent-link collision exclusion), `.stl`, `.obj`, `.glb`, or `.actua` file directly into `actua serve` or `actua render`—zero boilerplate wrappers required—or fetch upstream Menagerie robots with `actua fetch-robot`:

| Franka Emika Panda 7-DoF MJCF (`panda.xml` · 57.5k tris) | SO-ARM100 6-DoF MJCF (`so_arm100.xml` · 61.6k tris) |
| :---: | :---: |
| ![Franka Panda 4-View](docs/showcase/franka_panda_4view.png) | ![SO-ARM100 MJCF 4-View](docs/showcase/so_arm100_4view.png) |
| **SO-100 Official ROS URDF (`so100.urdf` · 60.7k tris)** | **ISO-9409-1 Precision Flange CAD (`iso_flange_bracket.stl`)** |
| ![SO-100 ROS URDF 4-View](docs/showcase/so100_urdf_4view.png) | ![ISO-9409-1 Flange 4-View](docs/showcase/iso_flange_4view.png) |

```bash
# Zero-boilerplate universal viewer & offline studio renderer for any robot or CAD asset
./target/release/actua serve examples/robots/franka_emika_panda/panda.xml --port 7310
./target/release/actua serve examples/robots/trs_so_arm100/so100.urdf --port 7310
./target/release/actua serve examples/assets/iso_flange_bracket.stl --port 7310
./target/release/actua render examples/robots/franka_emika_panda/panda.xml --output panda_4view.png --width 1280 --height 960 --view 4view

# Fetch pinned Apache-2.0 / BSD-3-Clause upstream robots (Franka Panda, UR5e, SO-101, SO-ARM100)
./target/release/actua fetch-robot --list
./target/release/actua fetch-robot universal_robots_ur5e
```

### 3. Official Benchmark Scenarios — 4-View Renders, `512×512` RGB-D & Real Physics Animations

| Scenario A · Inclined Ramp (`scenario_a_ramp.actua`) | Scenario B · ISO Flange Drop (`scenario_b_bracket.actua`) | Scenario C · 7-DoF Franka Panda Grasp (`scenario_c_grasp.actua`) |
| :---: | :---: | :---: |
| ![Scenario A 4-View](docs/showcase/scenario_a_4view.png) | ![Scenario B 4-View](docs/showcase/scenario_b_4view.png) | ![Scenario C 4-View](docs/showcase/scenario_c_4view.png) |

| Scenario A — Real MuJoCo Ramp Slide & Bumper Rebound | Scenario C — Live 7-DoF Franka Panda Multi-Joint PBR Motion |
| :---: | :---: |
| ![Scenario A Ramp Motion](docs/showcase/scenario_a_motion.gif) | ![Scenario C Franka Panda Motion](docs/showcase/scenario_c_grasp.gif) |

| Scenario C — Real Dual `512×512` Metric RGB-D (`cam_front` + `cam_wrist` RGB8 & Depth16 Turbo) |
| :---: |
| ![Scenario C Metric RGB-D Collage](docs/showcase/scenario_c_rgbd_collage.png) |

### 4. Interactive Standalone HTML Replay & Full Live Browser E2E

- **Zero-Dependency Standalone Replay Viewer**: Open [`docs/showcase/demo_standalone_viewer.html`](docs/showcase/demo_standalone_viewer.html) locally in any browser (exported directly from live 7-DoF Franka Panda Studio v0.2 with honest `Native · linux-x86_64-mj4.2.0` provenance) to orbit the 3D scene, scrub playback, toggle Dark/Light theme, and compare branches—zero servers or external assets required.
- **Reproducible Real-Browser E2E (`apps/studio/e2e/live-studio.mjs`)**: Spawns native `actua serve` (`WS 0.4.0`) + Vite preview and verifies live Franka Panda `57,822`-triangle SceneGraph loading, 9-DoF `set_joint_targets` & `reset_home`, SceneTree highlight & Focus, Viewport inspect layers (`Visual`/`Collision`/`Wire`/`Joints`/`Fit`), live `POST /api/load` + `scene_graph_invalidated` hot-swapping (`so_arm100` -> `so100_urdf` -> `iso_flange_cad` -> `franka_panda`), `HUMAN_TAKEOVER` (`T`) + 6-DoF Drag-IK + PiP Wrist/3rd/Depth + real `HumanDiffReady`, and Standalone HTML export/replay in real Headless Chromium with `0 console.error`, `0 pageerror`, and `0 dropped WS frames`:
  ```bash
  cargo build --release -p actua-cli
  cd apps/studio && npm ci && npm run build && npm run e2e:live
  ```

---

## One Engine, Three Unified Pillars

| Pillar | Workflow | Shipped Capabilities (`v0.2`) |
| :--- | :--- | :--- |
| **Scenario A — Interactive Physics Workbench** | Scientific experimentation, sweeps & agent iteration | Declarative **Actua DSL v0.2** (`on_top_of()` / `resting_on()` / `mount_on()` `< 0.5 mm` surface seating, `robot` & `assembly` composite blocks, `weld`/`hinge`/`slide` constraints, embedded `actua.gbnf`), **18 built-in materials**, **13-rule Physics Lint** with CoW transactional rollback, `observe.measure` millimeter clearance reporting, and an **Event-Sourced DAG timeline**. |
| **Scenario B — Structural & CAD Mesh Validation** | Rapid mechanical, drop & stability verification | Universal **`STL` / `OBJ` / `GLB`** direct loading (`actua serve` / `actua render`), manifold checks & auto-repair, exact signed-tetrahedron volume / CoM / 3×3 inertia integration, pure-Rust convex decomposition (`VHACD`/`CoACD`) cached by SHA-256 in `.actua-cache/`, and full triangle-mesh 4-view studio renders. |
| **Scenario C — Embodied Closed-Loop & Human-in-the-Loop Data** | VLA/RL evaluation, adversarial stress-testing & DAgger datasets | Out-of-the-box real open-source robots (**Franka Emika Panda**, **SO-ARM100 MJCF**, **SO-100 ROS URDF** with automatic adjacent-link collision exclusion, plus `actua fetch-robot`), headless **`wgpu` (Vulkan/Metal/DX12)** + pure-Rust CPU metric **RGB-D + segmentation** cameras, **`ACTB` v1 Policy Bridge** + Python SDK (`actua-py`), **Studio v0.2 PBR + WS `0.4.0` + `/api/scene-graph`**, **6-DoF DLS Drag-IK takeover** + **200 ms `HANDOFF_BLENDING`** + **Shadow Observe**, `.actuabundle`, and **LeRobot v2** (pure-Rust Parquet v1) & **RLDS** export. |

---

## Architecture

```mermaid
flowchart LR
    Inputs["Actua DSL v0.2 / MJCF / ROS URDF / STL-OBJ-GLB"] --> DSL["actua-dsl & actua-kernel (on_top_of / assembly, 18 Materials, 13-Rule Lint, CoW Rollback, CoACD)"]
    DSL --> MJ["actua-mj (MuJoCo 4.2.0 via pure Apache-2.0 actua-mujoco-sys + mjVFS)"]
    MJ --> DAG["actua-timeline (Event-Sourced DAG, Fork / A-B Diff, Deterministic Replay)"]

    DAG --> MCP["actua-mcp (Strict 5 Primitives, 710 o200k Tokens, observe.measure, --root Sandbox)"]
    DAG --> Server["actua-server (WS 0.4.0, /api/scene-graph, /api/load, 6-DoF DLS Drag-IK)"]
    Server --> Studio["apps/studio (Universal PBR SceneGraphRenderer, IBL, Shadows, SceneTree, N-DoF Controls)"]
    DAG --> Bridge["actua-bridge (ACTB v1 UDS/TCP + VLA HTTP Chunk Client)"]
    Bridge --> PySDK["packages/actua-py (ActuaEnv, VlaClient, actua.datasets DAgger)"]
    MJ --> Render["actua-render (Full-Mesh 1280x960 4-View + Headless wgpu Metal/DX12/Vulkan & CPU Metric RGB-D)"]
    DAG --> Export["Exporters (.actuabundle ZIP, LeRobot v2 Parquet, RLDS, SceneGraph JSON)"]
```

---

## Verified Benchmarks & Test Coverage

All measurements below are real, reproducible results from Actua v0.2 verification suites running on live 7-DoF Franka Emika Panda (`examples/scenario_c_grasp.actua`) and across our CI matrix (**Linux `x86_64`**, **macOS `Apple Silicon` Metal**, **Windows `x64` DX12**):

| Benchmark / Gate | Measured Result | Acceptance Gate |
| :--- | :--- | :--- |
| **Automated Test Suites** | **`139`** Rust workspace tests (`29` suites) · **`97`** Studio Vitest tests (`10` suites) · **`25`** `actua-py` pytest tests + **Live Headless Chromium Playwright E2E** | 100% green across Linux / macOS / Windows |
| **MCP `tools/list` Schema Budget** (strict `5` primitives: `define`, `simulate`, `observe`, `intervene`, `export`) | **`710 / 1,000`** `o200k_base` tokens | `< 1,000` tokens |
| **`observe(detail="summary", measure=true)` Precision Assembly Digest** | **`223`** `o200k_base` tokens | `150–350` tokens |
| **`intervene(action="poll_human")` Human Diff** | **`195 / 300`** `o200k_base` tokens (live empty poll `22` tokens) | `< 300` tokens |
| **Policy Bridge — Proprioceptive Closed-Loop** (`--release` UDS, live 7-DoF Franka Panda) | **`2,372.8 Hz`** (`P99 = 0.63 ms`) | `>= 200 Hz`, `P99 < 3.0 ms` |
| **Policy Bridge — Dual `224×224` RGB-D Closed-Loop** (`--release` UDS, pure-Rust CPU fallback, live Franka Panda) | **`132.2 Hz`** | `>= 30 Hz` |
| **Multi-View Metric Depth Reprojection Error** (live 7-DoF Franka Panda) | **`0.0099 mm`** (`Depth16` max `<= 0.73 mm`) | `< 2.0 mm` |
| **Wrist Camera Extrinsic Sync vs. `mjData`** | **`6.4e-17 m`** | Sub-millimeter |
| **DSL v0.2 `on_top_of` / `mount_on` Surface Seating** | **`< 0.5 mm`** clearance (zero hover / zero interpenetration) | `< 0.5 mm` |
| **Takeover & `200 ms` `HANDOFF_BLENDING` Smoothness** (live 7-DoF Franka Panda) | Peak `\|Δqvel\| = 0.0215 rad/s`, peak `\|qacc\| = 10.73 rad/s²` | `< 0.15 rad/s`, `< 60.0 rad/s²` |
| **Shadow Observe & Stale Chunk Flush** | **`0`** leaked policy actions during takeover; **`100%`** chunk flush (`reset_action_chunk=true`) | `0` leaks, `100%` flush |
| **Bit-Exact Determinism & Offline Replay** | **`100/100`** bit-exact replay; `.actuabundle` offline replay **`0.0`** L∞ error | `100/100`, `0.0` error |
| **Zero-Dep Pure-Rust Parquet v1 Writer** (LeRobot v2) | Verified by `pyarrow.parquet.read_table()` | Valid PAR1 + schema |
| **In-Place Perturbation Latency** (`20,000` ops avg) | **`~0.47 µs`** | `< 10 µs` |

---

## 5-Minute Quickstart

### Step 1: Prerequisites & Build (Linux / macOS / Windows)

- **Rust `1.87+`** (`cargo`, `rustc`) and a C11 compiler (`cc` / Clang / MSVC)
- **Python `3.10+`** (for `packages/actua-py` and benchmark harnesses; stdlib-only core)
- **Node.js `22+`** (optional, for `apps/studio` Web 3D Studio)

Build the release CLI binary:

```bash
cargo build --release -p actua-cli
./target/release/actua --version
```

> **Automatic MuJoCo 4.2.0 Resolution**: On first build, `crates/actua-mujoco-sys/build.rs` automatically downloads the official Apache-2.0 **MuJoCo 4.2.0** prebuilt archive for your platform (Linux `x86_64`, macOS `arm64`, or Windows `x64`), verifies its pinned **SHA-256** digest, caches it in `~/.cache/actua/mujoco-4.2.0` (overridable via `ACTUA_MUJOCO_CACHE_DIR`), and embeds the shared-library `rpath` so `./target/release/actua` runs out-of-the-box without setting `LD_LIBRARY_PATH`.  
> For air-gapped or single-binary builds, set `MUJOCO_DIR=/path/to/mujoco-4.2.0` (dynamic) or `MUJOCO_STATIC_DIR=/path/to/mujoco-static` (static).

---

### Step 2: Run Scenarios A, B, C & Studio Renders via CLI

```bash
# Scenario A — Inclined ramp slider collision: evaluate, run with summary + 4-view PNGs
./target/release/actua eval examples/scenario_a_ramp.actua
./target/release/actua run examples/scenario_a_ramp.actua --duration-s 2.0 --summary
./target/release/actua render examples/scenario_a_ramp.actua --output /tmp/actua-demo/scenario_a_4view.png --steps 350

# Scenario B — ISO-9409-1 CNC flange bracket drop: strict Physics Lint + 5-run bit-exact replay
./target/release/actua lint --strict --format json examples/scenario_b_bracket.actua
./target/release/actua replay examples/scenario_b_bracket.actua --duration-s 1.0 --determinism-runs 5

# Scenario C — Real 7-DoF Franka Emika Panda + dual 512x512 RGB-D cameras + ceramic mug
./target/release/actua eval examples/scenario_c_grasp.actua
./target/release/actua render examples/scenario_c_grasp.actua --rgbd --output /tmp/actua-demo/rgbd

# Direct zero-boilerplate render of any MJCF, URDF, STL, OBJ, or GLB asset
./target/release/actua render examples/robots/trs_so_arm100/so100.urdf --output /tmp/actua-demo/so100_urdf.png
```

---

### Step 3: Connect to AI Agents (MCP)

Actua exposes a newline-delimited JSON-RPC 2.0 stdio MCP server (`actua mcp`) with strictly **5 canonical primitives** (`define`, `simulate`, `observe`, `intervene`, `export` — **`710 / 1,000`** `o200k_base` tokens total), including `define.source_file` (universal MJCF/URDF/CAD import), `observe.measure` (millimeter clearance & stability audit via `mj_geomDistance`), `observe.render` (full-mesh PNG up to `2048×2048`), and the read-only `actua://spec/dsl` grammar resource, strictly confined to `--root` (or `ACTUA_MCP_ROOT`).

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

### Step 4: Launch Live Web 3D Studio v0.2

Terminal 1 — start `actua-server` (WebSocket Protocol **`0.4.0`** + `GET /api/scene-graph` + `POST /api/load` on `ws://127.0.0.1:7310/ws/studio`, backward-compatible with `0.1.0`–`0.3.0`):

```bash
./target/release/actua serve examples/scenario_c_grasp.actua --port 7310 --root .
# Or inspect ANY robot/CAD file directly:
# ./target/release/actua serve examples/robots/trs_so_arm100/so_arm100.xml --port 7310 --root .
```

Terminal 2 — start `apps/studio`:

```bash
cd apps/studio
npm ci
npm run dev
```

Open `http://localhost:5173/`. Studio v0.2 features a universal PBR `SceneGraphRenderer` (IBL + soft shadows + `Visual`/`Collision`/`Wire`/`Joints` overlays), live preset hot-swapping & drag-and-drop model upload, dynamic N-DoF joint sliders (`set_joint_targets` / `reset_home`), collapsible Scene Tree with smooth `Focus`, dual-source **Offline Preview** and **Native Authority** badges, timeline branching & ghost A/B overlays, live **Robot Camera PiP** (`Wrist RGB` / `3rd View` / `Depth16 Turbo`), **6-DoF DLS Drag-IK** human takeover with `200 ms` smoothstep `HANDOFF_BLENDING`, `< 300`-token `Human Diff` inspection, and one-click `.actuabundle` / LeRobot v2 / RLDS / Standalone HTML export.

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
  --host 127.0.0.1 --port 8000 --chunk-size 16 --dof 8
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
| [`crates/actua-mujoco-sys`](crates/actua-mujoco-sys) | `actua-mujoco-sys` | Pure Apache-2.0 thin C FFI bindings to MuJoCo 4.2.0 core C API (Linux/macOS/Windows) with SHA-256 prebuilt cache, `mjSpec` helpers, and `MUJOCO_DIR`/`MUJOCO_STATIC_DIR` overrides. |
| [`crates/actua-kernel`](crates/actua-kernel) | `actua-kernel` | Backend-agnostic `SimKernel` trait, universal model loader (`.actua`/MJCF/URDF/STL/OBJ/GLB), `SceneGraph` + `RenderSnapshot` types, 13-rule Physics Lint gate, exact tetrahedral inertia + CoACD cache, and recursive XML sanitizer. |
| [`crates/actua-mj`](crates/actua-mj) | `actua-mj` | MuJoCo 4.2.0 `SimKernel` implementation: `mjVFS` asset preloading, automatic URDF adjacent-link collision exclusion, `< 10 µs` in-place perturbations, `mj_geomDistance` clearance audits, and 6-DoF DLS Drag-IK via `mj_jacSite`. |
| [`crates/actua-dsl`](crates/actua-dsl) | `actua-dsl` | Actua DSL v0.2 lexer, parser, `on_top_of()`/`resting_on()`/`mount_on()` precision seating solver, `robot` & `assembly` composite blocks, 18 calibrated physical materials, and embedded `actua.gbnf` grammar. |
| [`crates/actua-timeline`](crates/actua-timeline) | `actua-timeline` | Event-Sourced deterministic timeline DAG, keyframe snapshots, fork/A-B diff, `< 300`-token `Human Diff`, `.actuabundle` ZIP archive, zero-dep pure-Rust Parquet v1 writer, and LeRobot v2 / RLDS exporters. |
| [`crates/actua-render`](crates/actua-render) | `actua-render` | Full triangle-mesh 3-point studio 4-view renderer (`1280×960` default) + headless `wgpu` (Vulkan/Metal/DX12) & pure-Rust CPU metric RGB-D + segmentation renderer (zero `libosmesa`). |
| [`crates/actua-bridge`](crates/actua-bridge) | `actua-bridge` | High-frequency `ACTB` v1 binary Policy Bridge (UDS/TCP), lockstep/paced clocks, Shadow Observe + 200 ms `HANDOFF_BLENDING` arbitration, VLA HTTP client, and detached rollout replay. |
| [`crates/actua-mcp`](crates/actua-mcp) | `actua-mcp` | Strict 5-primitive stdio MCP server (`define`, `simulate`, `observe`, `intervene`, `export` — `710 / 1,000` tokens), `observe.measure` millimeter clearance, `16 MiB` frame cap, and canonicalized `--root` symlink sandbox. |
| [`crates/actua-server`](crates/actua-server) | `actua-server` | Local HTTP + WebSocket (`0.4.0`) simulation server backing Actua Web Studio with `GET /api/scene-graph`, `GET /api/presets`, `POST /api/load`, binary pose streaming, Drag-IK, `human_diff_ready`, and sandboxed export. |
| [`crates/actua-cli`](crates/actua-cli) | `actua` CLI | Unified binary: `eval`, `lint`, `run`, `replay`, `export`, `serve`, `render`, `fetch-robot`, `mcp`, `bridge`, `rollout`, and `depth-fixture`. |
| [`packages/actua-py`](packages/actua-py) | `actua-py` | Zero-heavy-dependency Python 3.10+ SDK: `ActuaBridgeClient`, Gymnasium `ActuaEnv`, `VlaClient`, `eval_scenario_c`, and `actua.datasets` (LeRobot/RLDS/`.actuabundle` validators & DAgger extractor). |
| [`apps/studio`](apps/studio) | `@actua/studio` | Vite + TypeScript + Three.js Web Studio v0.2: Universal PBR `SceneGraphRenderer`, SceneTree, N-DoF Joint Controls, Timeline DAG, Ghost A/B overlay, PiP RGB-D cameras, Drag-IK takeover, and zero-chrome Standalone Viewer. |
| [`examples/`](examples/) | Real Robots & Scenes | Real Apache-2.0 **Franka Emika Panda** (`panda.xml`), **SO-ARM100** (`so_arm100.xml` + `so100.urdf`), **ISO-9409-1 CNC flange** (`iso_flange_bracket.stl`), and Scenarios A/B/C (`scenario_a_ramp.actua`, `scenario_b_bracket.actua`, `scenario_c_grasp.actua`, `scenario_c_so_arm100.actua`, `scenario_c_so100_urdf.actua`). |

---

## Security Highlights

Actua treats scenes, meshes, robot XMLs, bundles, and local IPC as untrusted inputs by default:

- **Canonicalized `--root` Symlink Sandbox**: All MCP file reads/exports and Studio `export_dataset` outputs canonicalize against configured `--root` directories, blocking `..` traversals as well as dangling file and directory symlinks pointing outside allowed roots.
- **Recursive URDF/MJCF XML Sanitization & `mjVFS` Preloading**: Rejects `<!DOCTYPE`, `<!ENTITY`, oversized (> 16 MiB) or deeply nested XMLs, and host-escaping `<include>`/`<mesh>`/`<texture>`/`<hfield>`/`<skin>`/`<flexcomp>`/`<model>`/`package://` paths before preloading every verified asset into MuJoCo's in-memory `mjVFS` so MuJoCo never falls back to host `fopen()`.
- **Hardened Deterministic `.actuabundle` Archives**: STORE-only ZIP archives with a SHA-256 `manifest.json` verified on load; strictly rejects UNIX symlinks, duplicate member names, unsigned/smuggled extra members, absolute paths / Windows drive prefixes, `..` zip-slip paths, and zip-bomb size ratios.
- **Localhost IPC & WebSocket Hardening**: `actua-server` enforces localhost-only WebSocket `Origin` validation against CSWSH (`localhost`, `127.0.0.1`, `[::1]`) and explicit `WebSocketConfig` frame/message caps (`1 MiB` / `4 MiB`); `actua-bridge` secures UDS listeners with `0o600` permissions and `is_socket()` verification before unlinking stale paths, while `actua-py` bounds `ACTB` header payload sizes and Thrift metadata recursion/element budgets.

---

## Documentation & Specifications

- [Changelog](CHANGELOG.md)
- [Cross-Team Architecture Alignment](docs/alignment.md)
- [V1 PRD & Core Protocols (DSL, MCP, Policy Bridge, Timeline)](docs/prd/actua-v1-prd-and-protocols.md)
- [Technical Research & Benchmarks](docs/research/actua-phase0-tech-research.md)
- [Web 3D Viewport UI/UX Specification](docs/design/actua-ui-ux-spec.md)
- [Exit Checklists: M1](tests/M1_EXIT_CHECKLIST.md) · [M2](tests/M2_EXIT_CHECKLIST.md) · [M3](tests/M3_EXIT_CHECKLIST.md)

---

## License

Actua is licensed exclusively under the **Apache License, Version 2.0** ([LICENSE](LICENSE)) — zero `mujoco-rs`, zero `libosmesa`, and zero copyleft dependencies.
