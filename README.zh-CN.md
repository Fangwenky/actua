# Actua

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Release: v0.1.0](https://img.shields.io/badge/Release-v0.1.0-06B6D4.svg)](CHANGELOG.md)
[![Rust 1.87+](https://img.shields.io/badge/Rust-1.87%2B-orange.svg)](Cargo.toml)
[![MuJoCo 4.2.0](https://img.shields.io/badge/MuJoCo-4.2.0_Apache--2.0-22C55E.svg)](crates/actua-mujoco-sys/build.rs)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)](packages/actua-py/pyproject.toml)
[![Web Studio](https://img.shields.io/badge/Studio-Vite_%2B_Three.js_%2B_WS_0.3.0-8B5CF6.svg)](apps/studio/package.json)

[English](README.md) | **简体中文**

> **Actual**（真实物理）+ **Actuate**（具身控制）  
> 基于 Rust 与 Apache-2.0 许可的 MuJoCo 4.2.0 构建的 **Agent 原生、轻量级、确定性真实物理与具身智能仿真平台**。

Actua 将交互式物理实验、CAD / 机构验证、具身智能（VLA / RL）闭环评测与人在回路（Human-in-the-Loop）示教采集统一到单一确定性 `DSL -> SimKernel -> Event-Sourced DAG` 管线中——无需动辄数 GB 的庞大安装、无需 `libosmesa`、无需手写 XML 与四元数，也无需包含数十个工具的臃肿 MCP Schema。

---

## 真实运行效果展示（Visual Showcase）

以下所有截图、四视图渲染、度量级 RGB-D 拼图、物理动图与独立 HTML 回放文件均由真实编译的 Release 版 `actua` 二进制（`MuJoCo 4.2.0`）以及真实 Headless Chromium 浏览器直连 `actua serve`（WebSocket 协议 `0.3.0`）实测生成。

### 实时 Web 3D Studio（`Native · linux-x86_64-mj4.2.0`）

| 深色工程视口（实连 `actua serve` + 第三视角画中画 + 8-DoF 关节遥测） | 浅色实验白纸主题（实时主题切换 + 分支时间轴 DAG） |
| :---: | :---: |
| ![Actua Studio 深色实连视口](docs/showcase/studio_live_dark.png) | ![Actua Studio 浅色实连视口](docs/showcase/studio_live_light.png) |

#### `HUMAN_TAKEOVER`（2px 青色边框 · 6-DoF Drag-IK 操控环 · 实时 Depth16 画中画 · `< 300` Token `Intervention Diff`）

![Actua Studio 人工接管与 6-DoF Drag-IK](docs/showcase/studio_takeover_ik.png)

### 真实物理动图与度量级 RGB-D 传感器输出

| 场景 A — 斜面滑块碰撞与弹性反弹（`actua run --render`） | 场景 C — 6-DoF 机械臂运动、人工接管与 200 ms 平滑交还（`actua export --simulate-handoff`） |
| :---: | :---: |
| ![场景 A 物理动图](docs/showcase/scenario_a_motion.gif) | ![场景 C 抓取与接管动图](docs/showcase/scenario_c_grasp.gif) |

| 场景 C — 真实双路度量级 RGB-D 输出（`cam_front` + `cam_wrist` RGB8 与 Depth16 Turbo 伪彩） |
| :---: |
| ![场景 C 度量级 RGB-D 拼图](docs/showcase/scenario_c_rgbd_collage.png) |

### 官方基准场景 — 真实四视图渲染（`ISO / TOP / FRONT / SIDE`）

| 场景 A · 斜面滑块（`scenario_a_ramp.actua`） | 场景 B · 凹形 STL 支架跌落（`scenario_b_drop.actua`） | 场景 C · 6-DoF 机械臂与陶瓷杯（`scenario_c_grasp.actua`） |
| :---: | :---: | :---: |
| ![场景 A 四视图](docs/showcase/scenario_a_4view.png) | ![场景 B 四视图](docs/showcase/scenario_b_4view.png) | ![场景 C 四视图](docs/showcase/scenario_c_4view.png) |

### 独立可交互 HTML 回放与真浏览器 E2E 联调

- **零依赖独立交互回放页**：在本地浏览器中直接打开 [`docs/showcase/demo_standalone_viewer.html`](docs/showcase/demo_standalone_viewer.html)（由 Web Studio 实连 `Native · linux-x86_64-mj4.2.0` 直接导出），无需启动任何后端服务即可自由旋转 3D 视角、拖动时间轴、切换深浅主题并开启幽灵（Ghost）分支对比。
- **可复现真浏览器 E2E 联调脚本（`apps/studio/e2e/live-studio.mjs`）**：自动拉起原生 `actua serve` 与 Vite preview，并在真实 Headless Chromium 中全链路验证 `Native · <platform_tag>` 权威来源、WebGL 3D 非空白渲染、画中画 RGB/Depth 切换、分支派生、参数提交、`HUMAN_TAKEOVER` + 6-DoF Drag-IK + 实时 `HumanDiffReady` 以及独立 HTML 导出与回放：
  ```bash
  cargo build --release -p actua-cli
  cd apps/studio && npm ci && npm run build && npm run e2e:live
  ```

---

## 一套引擎，三大统一场景

| 核心场景 | 典型工作流 | 已交付能力（`v0.1.0`） |
| :--- | :--- | :--- |
| **场景 A — 交互式物理实验台** | 科学实验、参数扫描与 Agent 迭代 | 声明式 **Actua DSL v0.1**（角度制优先旋转、语义空间锚点 `on()` / `at()` / `mount()`、内嵌 GBNF 语法）、**18 种内置物理材质**、**7 条 ERROR + 6 条 WARN 物理检查（Physics Lint）** 与写时复制（CoW）事务回滚，以及支持关键帧快照、分支派生与 A/B Diff 的**事件溯源 DAG 时间轴**。 |
| **场景 B — 结构与 CAD 网格验证** | 快速机械结构、跌落与稳定性验证 | 外部 **`STL` / `OBJ` / `GLB`** 网格导入（含流形检查与自动修复）、基于有向四面体（Signed-Tetrahedron）的精确体积 / 质心（CoM）/ 3×3 惯性张量积分、按资产 SHA-256 缓存在 `.actua-cache/` 中的纯 Rust 凸分解（`VHACD` / `CoACD`），以及多姿态目标验证。 |
| **场景 C — 具身闭环与人在回路数据采集** | VLA / RL 评测、对抗压力测试与 DAgger 数据集 | **URDF / MJCF** 机器人导入（支持语义关节组与夹爪）、无头 **`wgpu`** + 纯 Rust CPU 度量级 **RGB-D 与语义分割**相机、高频 **`ACTB` v1 Policy Bridge** + HTTP VLA 适配器 + Python SDK（`actua-py`）、虚拟弹簧阻尼扰动、**6-DoF DLS Drag-IK 人工接管** + **200 ms 平滑阶跃 `HANDOFF_BLENDING`** + **Shadow Observe**、`.actuabundle` 确定性离线回放，以及 **LeRobot v2**（零额外依赖的纯 Rust Parquet v1 写入器）与 **RLDS** 导出。 |

---

## 系统架构

```mermaid
flowchart LR
    Inputs["Actua DSL v0.1 / URDF / MJCF / STL-OBJ-GLB"] --> DSL["actua-dsl & actua-kernel (18 种材质, 13 条 Physics Lint, CoW 回滚, CoACD 缓存)"]
    DSL --> MJ["actua-mj (经纯 Apache-2.0 actua-mujoco-sys 调用 MuJoCo 4.2.0)"]
    MJ --> DAG["actua-timeline (事件溯源 DAG, 分支派生 / A-B Diff, 确定性回放)"]

    DAG --> MCP["actua-mcp (5 原语, 670 o200k Tokens, --root 沙箱)"]
    DAG --> Server["actua-server (WS 0.3.0, 弹簧拖拽, 6-DoF DLS Drag-IK)"]
    Server --> Studio["apps/studio (Three.js 3D 视口, 时间轴 DAG, 画中画 RGB-D)"]
    DAG --> Bridge["actua-bridge (ACTB v1 UDS/TCP + VLA HTTP 动作块客户端)"]
    Bridge --> PySDK["packages/actua-py (ActuaEnv, VlaClient, actua.datasets DAgger)"]
    MJ --> Render["actua-render (无头 wgpu / CPU 度量级 RGB-D 与分割渲染)"]
    DAG --> Export["数据导出器 (.actuabundle ZIP, LeRobot v2 Parquet, RLDS)"]
```

---

## 实测基准数据

以下全部指标均来自 Actua 验证测试套件的真实可复现测量结果（无任何估算值）：

| 基准项 / 验收门禁 | 实测结果 | 验收标准 |
| :--- | :--- | :--- |
| **MCP `tools/list` Schema 预算**（`5` 个原语：`define`、`simulate`、`observe`、`intervene`、`export`） | **`670 / 1,000`** `o200k_base` tokens | `< 1,000` tokens |
| **`intervene(action="poll_human")` 人工操作 Diff** | **`114–115 / 300`** `o200k_base` tokens | `< 300` tokens |
| **`observe(detail="summary")` 状态摘要** | **`268–302`** `o200k_base` tokens | `150–350` tokens |
| **Policy Bridge — 本体感知闭环**（`--release` UDS） | **`2,392–5,845 Hz`**（`P99 < 0.8 ms`） | `>= 200 Hz`，`P99 < 3.0 ms` |
| **Policy Bridge — 双路 `224×224` RGB-D 闭环**（`--release` UDS，纯 Rust CPU 回退渲染） | **`187–211 Hz`** | `>= 30 Hz` |
| **多视角度量深度重投影误差** | **`<= 0.73 mm`**（`Depth32Float` 最大 `0.31 mm`，`Depth16` 最大 `0.73 mm`） | `< 2.0 mm` |
| **腕部相机外参与 `mjData` 同步误差** | **`6.4e-17 m`** | 亚毫米级 |
| **人工接管与 `200 ms` `HANDOFF_BLENDING` 平滑度** | 峰值 `\|Δqvel\| = 0.0301 rad/s`，峰值 `\|qacc\| = 16.20 rad/s²` | `< 0.15 rad/s`，`< 60.0 rad/s²` |
| **Shadow Observe 与过期动作块刷新** | 接管期间策略动作泄漏 **`0`** 次；动作块刷新率 **`100%`**（`reset_action_chunk=true`） | `0` 泄漏，`100%` 刷新 |
| **比特级确定性与离线回放** | **`100/100`** 比特级一致回放；`.actuabundle` 离线回放 L∞ 误差 **`0.0`** | `100/100`，`0.0` 误差 |
| **零额外依赖纯 Rust Parquet v1 写入器**（LeRobot v2） | 通过 `pyarrow.parquet.read_table()` 校验 | 合法 PAR1 与 Schema |
| **原地扰动延迟**（`20,000` 次操作均值） | **`~0.47 µs`** | `< 10 µs` |

---

## 5 分钟快速上手

### 第一步：环境准备与构建

- **Rust `1.87+`**（`cargo`、`rustc`）与 C11 编译器（`cc`）
- **Python `3.10+`**（用于 `packages/actua-py` 与基准测试套件；核心仅依赖标准库）
- **Node.js `22+`**（可选，用于 `apps/studio` Web 3D Studio）

构建 Release 版 CLI 二进制文件：

```bash
cargo build --release -p actua-cli
./target/release/actua --version
```

> **自动获取 MuJoCo 4.2.0**：首次构建时，`crates/actua-mujoco-sys/build.rs` 会自动下载官方 Apache-2.0 **MuJoCo 4.2.0** 预编译归档、校验固定的 **SHA-256** 摘要、缓存至 `~/.cache/actua/mujoco-4.2.0`（可通过 `ACTUA_MUJOCO_CACHE_DIR` 覆盖），并内嵌共享库 `rpath`，因此 `./target/release/actua` 无需配置 `LD_LIBRARY_PATH` 即可开箱运行。  
> 如需离线环境或单二进制构建，请设置 `MUJOCO_DIR=/path/to/mujoco-4.2.0`（动态链接）或 `MUJOCO_STATIC_DIR=/path/to/mujoco-static`（静态链接）。

---

### 第二步：通过 CLI 运行场景 A、B、C

```bash
# 场景 A — 斜面滑块碰撞：求值校验、运行并输出摘要与四视图 PNG
./target/release/actua eval examples/scenario_a_ramp.actua
./target/release/actua run examples/scenario_a_ramp.actua --duration-s 2.0 --summary --render /tmp/actua-demo/views

# 场景 B — 凹形 STL L 型支架：严格 Physics Lint（JSON 输出）与 5 次比特级确定性回放
./target/release/actua lint --strict --format json examples/scenario_b_drop.actua
./target/release/actua replay examples/scenario_b_drop.actua --duration-s 1.0 --determinism-runs 5

# 场景 C — 6-DOF URDF 机械臂 + 双路 RGB-D 相机 + 陶瓷杯抓取
./target/release/actua eval examples/scenario_c_grasp.actua
./target/release/actua run examples/scenario_c_grasp.actua --steps 200 --summary
```

---

### 第三步：接入 AI Agent（MCP）

Actua 提供基于换行分隔 JSON-RPC 2.0 的 stdio MCP 服务（`actua mcp`），仅暴露 **5 个核心原语**（`define`、`simulate`、`observe`、`intervene`、`export`——总计仅 `670` 个 `o200k_base` tokens）以及只读语法资源 `actua://spec/dsl`，所有文件访问均严格限制在 `--root`（或 `ACTUA_MCP_ROOT`）目录沙箱内。

将 Actua 添加到 **Claude Code**、**Cursor** 或 **Codex** 的 MCP 配置中：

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

快速 stdio 冒烟测试：

```bash
printf '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"cli","version":"0.1.0"}}}\n{"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}}\n' \
  | ./target/release/actua mcp --root .
```

---

### 第四步：启动实时 Web 3D Studio

终端 1 — 启动 `actua-server`（WebSocket 协议 **`0.3.0`**，监听 `ws://127.0.0.1:7310/ws/studio`，向后兼容 `0.1.0` 与 `0.2.0`）：

```bash
./target/release/actua serve examples/scenario_c_grasp.actua --port 7310 --root .
```

终端 2 — 启动 `apps/studio`：

```bash
cd apps/studio
npm ci
npm run dev
```

在浏览器中打开 `http://localhost:5173/`。Studio 支持 **离线预览（Offline Preview）** 与 **原生权威引擎（Native Authority）** 双源切换、时间轴分支派生与幽灵 A/B 对比叠加、实时 **机器人相机画中画（PiP）**（`RGB` + 度量级 `Depth`）、虚拟弹簧阻尼物体拖拽、支持 `200 ms` 平滑阶跃 `HANDOFF_BLENDING` 的 **6-DoF DLS Drag-IK** 人工接管、`< 300` tokens 的 `Human Diff` 检视，以及一键导出 `.actuabundle` / LeRobot v2 / RLDS 数据集。

---

### 第五步：具身 Policy Bridge 与示教数据集导出

#### A. 闭环 Policy Bridge（`ACTB` v1 + `actua-py` + Mock VLA HTTP）

终端 1 — 启动原生 `ACTB` v1 Policy Bridge：

```bash
./target/release/actua bridge examples/scenario_c_grasp.actua \
  --uds /tmp/actua-bridge.sock \
  --clock lockstep \
  --hz 50 \
  --depth-format Depth16
```

终端 2（可选）— 启动确定性 Mock VLA HTTP 动作块推理服务：

```bash
python3 tests/embodied_bench/mock_vla_server.py \
  --host 127.0.0.1 --port 8000 --chunk-size 16 --dof 7
```

终端 3 — 安装 `actua-py` 并运行场景 C 闭环评测（或直接通过 `ActuaEnv` 连接）：

```bash
python3 -m pip install -e packages/actua-py
python3 -m actua_py.eval_scenario_c \
  --endpoint unix:///tmp/actua-bridge.sock \
  --vla-url http://127.0.0.1:8000 \
  --steps 40 \
  --rollout-out /tmp/actua-rollout.json
```

使用 `actua.connect` 编写极简 Gymnasium 风格 Python 控制循环：

```python
import actua

with actua.connect("unix:///tmp/actua-bridge.sock", cameras=["cam_wrist", "cam_front"]) as env:
    obs, info = env.reset(seed=2026)
    for _ in range(20):
        obs, reward, terminated, truncated, info = env.step(obs["proprio"]["qpos"])
        if terminated or truncated:
            break
```

#### B. 导出 `.actuabundle`、LeRobot v2（Parquet）与 RLDS，并提取 DAgger 纠偏片段

```bash
mkdir -p /tmp/actua-demo

# 含对抗弹簧拖拽演示的确定性离线回放归档（.actuabundle）
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --adversarial-demo --format actuabundle \
  --out /tmp/actua-demo/scenario_c.actuabundle
./target/release/actua replay --bundle /tmp/actua-demo/scenario_c.actuabundle

# 含人工接管切换掩码的 LeRobot v2（纯 Rust Parquet v1）与 RLDS 示教数据集
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --simulate-handoff --format lerobot \
  --out /tmp/actua-demo/lerobot_v2
./target/release/actua export examples/scenario_c_grasp.actua \
  --steps 200 --simulate-handoff --format rlds \
  --out /tmp/actua-demo/rlds
```

在 Python 中校验上述三类产物，并提取连续的人工纠偏片段用于 DAgger 微调：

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

## 工作区结构与 Crate 总览

| 路径 | 组件 | 职责说明 |
| :--- | :--- | :--- |
| [`crates/actua-mujoco-sys`](crates/actua-mujoco-sys) | `actua-mujoco-sys` | 纯 Apache-2.0 的 MuJoCo 4.2.0 核心 C API 薄层 FFI 绑定，支持 SHA-256 预编译缓存与 `MUJOCO_DIR` / `MUJOCO_STATIC_DIR` 覆盖。 |
| [`crates/actua-kernel`](crates/actua-kernel) | `actua-kernel` | 后端无关的 `SimKernel` Trait、13 条 Physics Lint 校验门禁（`7` 条 ERROR + `6` 条 WARN）、STL/OBJ/GLB 精确四面体惯性积分与 CoACD 缓存，以及递归 URDF/MJCF XML 净化器。 |
| [`crates/actua-mj`](crates/actua-mj) | `actua-mj` | MuJoCo 4.2.0 `SimKernel` 实现：支持 `mjVFS` 资产预加载、`< 10 µs` 原地扰动、`mjSpec` 合并重编译，以及基于 `mj_jacSite` 的 6-DoF DLS Drag-IK。 |
| [`crates/actua-dsl`](crates/actua-dsl) | `actua-dsl` | Actua DSL v0.1 词法/语法解析器、语义锚点布局求解器、18 种校准物理材质与内嵌 `actua.gbnf` 语法文件。 |
| [`crates/actua-timeline`](crates/actua-timeline) | `actua-timeline` | 事件溯源确定性时间轴 DAG、关键帧快照、分支派生与 A/B Diff、`< 300` tokens 的 `Human Diff`、`.actuabundle` ZIP 归档、零额外依赖纯 Rust Parquet v1 写入器，以及 LeRobot v2 / RLDS 导出器。 |
| [`crates/actua-render`](crates/actua-render) | `actua-render` | 无头 `wgpu` 离屏 RGB-D 与分割渲染器（零 `libosmesa` 依赖），内置度量级深度纯 Rust CPU 回退渲染与四视图调试 PNG 拼图输出。 |
| [`crates/actua-bridge`](crates/actua-bridge) | `actua-bridge` | 高频 `ACTB` v1 二进制 Policy Bridge（UDS/TCP）、锁步/定频时钟、Shadow Observe + 200 ms `HANDOFF_BLENDING` 控制仲裁、VLA HTTP 客户端与离线 Rollout 回放。 |
| [`crates/actua-mcp`](crates/actua-mcp) | `actua-mcp` | 极简 5 原语 stdio MCP 服务（`define`、`simulate`、`observe`、`intervene`、`export`），内置 `16 MiB` 帧大小上限与规范化 `--root` 符号链接沙箱。 |
| [`crates/actua-server`](crates/actua-server) | `actua-server` | 为 Actua Web Studio 提供后端支持的本地 HTTP + WebSocket（`0.3.0`）仿真服务，涵盖位姿流推送、弹簧拖拽、Drag-IK、`human_diff_ready` 事件与沙箱化数据集导出。 |
| [`crates/actua-cli`](crates/actua-cli) | `actua` CLI | 统一命令行工具，提供 `eval`、`lint`、`run`、`replay`、`export`、`serve`、`mcp`、`bridge`、`rollout` 与 `depth-fixture` 子命令。 |
| [`packages/actua-py`](packages/actua-py) | `actua-py` | 无重型依赖的 Python 3.10+ SDK：包含 `ActuaBridgeClient`、Gymnasium 风格 `ActuaEnv`、`VlaClient`、`eval_scenario_c` 与 `actua.datasets`（LeRobot / RLDS / `.actuabundle` 校验器与 DAgger 提取器）。 |
| [`apps/studio`](apps/studio) | `@actua/studio` | 基于 Vite + TypeScript + Three.js 的 Web 3D 交互式 Studio：提供时间轴 DAG、幽灵 A/B 对比叠加、画中画 RGB-D 相机、关节遥测、Drag-IK 接管与无边框独立查看器。 |
| [`examples/`](examples/) | 基准场景 | 官方场景 A（`scenario_a_ramp.actua`）、场景 B（`scenario_b_drop.actua`）与场景 C（`scenario_c_grasp.actua`），附带 Apache-2.0 网格与 URDF 资产。 |

---

## 安全特性

Actua 默认将所有场景、网格、机器人 XML、归档包与本地 IPC 视作不可信输入：

- **规范化 `--root` 符号链接沙箱**：所有 MCP 文件读取/导出及 Studio `export_dataset` 输出路径均会针对已配置的 `--root` 目录进行路径规范化校验，阻断 `..` 路径穿越以及指向允许根目录之外的悬空文件/目录符号链接。
- **递归 URDF/MJCF XML 净化与 `mjVFS` 预加载**：拒绝 `<!DOCTYPE`、`<!ENTITY`、超大（`> 16 MiB`）或嵌套过深的 XML，并拦截逃逸宿主机路径的 `<include>` / `<mesh>` / `<texture>` / `<hfield>` / `<skin>` / `<flexcomp>` / `<model>` / `package://` 引用；全部校验通过的资产均预加载至 MuJoCo 内存虚拟文件系统 `mjVFS`，确保 MuJoCo 永不回退到宿主机 `fopen()`。
- **加固的确定性 `.actuabundle` 归档**：采用仅存储（STORE-only）ZIP 归档格式，加载时基于 SHA-256 校验 `manifest.json`；严格拒绝 UNIX 符号链接、重复成员名、未签名或夹带的额外成员、绝对路径 / Windows 盘符前缀、`..` Zip-Slip 路径以及 Zip 炸弹膨胀比。
- **本地 IPC 与 WebSocket 安全加固**：`actua-server` 强制校验仅限本地回环的 WebSocket `Origin`（`localhost`、`127.0.0.1`、`[::1]`）以防御 CSWSH，并通过 `WebSocketConfig` 显式限制帧/消息大小上限（`1 MiB` / `4 MiB`）；`actua-bridge` 以 `0o600` 权限保护 UDS 监听套接字，并在清理旧路径前执行 `is_socket()` 校验；`actua-py` 则对 `ACTB` 头部负载大小及 Thrift 元数据的递归深度与元素数量设置上限。

---

## 文档与规范

- [更新日志（`v0.1.0`）](CHANGELOG.md)
- [跨团队架构对齐文档](docs/alignment.md)
- [V1 PRD 与核心协议规范（DSL v0.1、MCP、Policy Bridge、Timeline）](docs/prd/actua-v1-prd-and-protocols.md)
- [技术调研与基准测试报告](docs/research/actua-phase0-tech-research.md)
- [Web 3D 视口 UI/UX 设计规范](docs/design/actua-ui-ux-spec.md)
- [里程碑退出检查清单：M1](tests/M1_EXIT_CHECKLIST.md) · [M2](tests/M2_EXIT_CHECKLIST.md) · [M3](tests/M3_EXIT_CHECKLIST.md)

---

## 开源许可

Actua 仅基于 **Apache License, Version 2.0**（[LICENSE](LICENSE)）开源许可发布——零 `mujoco-rs`、零 `libosmesa`、零 Copyleft 依赖。
