# Actua Phase 0 三方交叉审校与统一基线纪要

> 审校人：Emily（总项目负责人）  
> 日期：2026-12-31  
> 仓库：https://github.com/Fangwenky/actua

## Phase 0 原始交付物索引
1. **底层技术与竞品选型报告（SimResearcher）**：`/home/ubuntu/.orca/bots/simresearcher/reports/actua-phase0-tech-research.md`
2. **V1 产品规格与核心协议草案（SimArchitect）**：`/home/ubuntu/.orca/bots/simarchitect/memory/actua-v1-prd-and-protocols.md`
3. **Web 3D 视口 UI/UX 与视觉规范（SimDesigner）**：`/home/ubuntu/.orca/bots/simdesigner/docs/phase0/actua-ui-ux-spec.md`
4. **独立可交互 HTML 视口概念稿（SimDesigner）**：`/home/ubuntu/.orca/bots/simdesigner/docs/phase0/actua-viewport-concept.html`

---

## 跨团队冲突裁决与统一基线（冻结给 Phase 1 使用）

### 1. 物理内核与 WASM 架构（采纳 SimResearcher 实测结论，更新 SimArchitect 方案）
- **原生端（Rust `actua-mj`）**：绑定 **MuJoCo 4.2.x（Apache-2.0）**，通过自建极简纯 Apache-2.0 **`actua-mujoco-sys`**（约 80 个核心 C API 符号 + CI 4 平台静态归档预编译）实现单二进制分发；**不采用**社区 `mujoco-rs`（避免 3.17 滞后、AI/ML TDM 限制条款与个人 fork 风险）。
- **高频更新与重编译路由**：力/摩擦/焊点断开走 `< 10 µs` 原位 `mjModel`/`mjData` 修改；仅拓扑增删经合并后走 `mjSpec` + `mj_recompile`，并在 Rust 层维护稳定语义 Handle → 当前索引映射。
- **双轨 WASM 架构**：`actua-dsl-wasm`（纯 Rust `wasm32-unknown-unknown`，<500KB）负责 DSL/Lint/事务；浏览器 Web Worker 加载 DeepMind 官方 `@mujoco/mujoco` 4.2.x（~2.79MB gzip）。
- **权威判定边界**：浏览器 WASM 标明 `preview` 用于零延迟交互预览；所有工程判定、具身评测与轨迹哈希由原生 Rust 节点签发并带平台标签（如 `linux-x86_64-mj4.2.0`）。

### 2. 极简 5 原语 MCP 工具命名统一
- 解决 SimArchitect（`define/simulate/observe/intervene/export`）与 SimResearcher（`actua_eval/actua_step/actua_inspect/actua_tx/actua_export`）命名差异。
- **统一裁决**：采用 **`define` / `simulate` / `observe` / `intervene` / `export`**，总 Schema 严格控制在 **< 1,000 `o200k` tokens**；事务提交/回滚内聚于 `define`（CoW）与 `intervene`（分支/回滚/人类 Diff）。

### 3. 无头离屏渲染分层（彻底弃用 OSMesa）
- 鉴于 Mesa 25.1 已移除 `libosmesa`，彻底放弃 MuJoCo 传统 OSMesa/OpenGL 路线。
- **Phase 1**：`actua-render` 内置 **<100KB 零依赖纯 Rust CPU 简易光栅化器**，确保任意无 GPU/无 Vulkan 容器均可给 `observe` 秒出 4 视图调试 PNG。
- **Phase 2**：接入裁剪版 Rust **`wgpu`**（Linux 无头走 Mesa Lavapipe，224×224 达 120–500 FPS，体积增量 +3~6MB）同步输出 `Rgba8UnormSrgb` + `Depth32Float` + 实例分割 ID，与前端 WebGPU 复用 WGSL 着色器。

### 4. 人机接管交还与状态机参数统一
- 解决 SimArchitect（`HANDOFF_BLENDING` 默认 200ms）与 SimDesigner（150ms）细微差异。
- **统一裁决**：`HANDOFF_BLENDING` 默认 **200ms**（可配置 100–500ms），交还时强制广播 `reset_action_chunk=true` 刷新 VLA 旧动作块。
- SimArchitect 的 7 态仲裁状态机与 SimDesigner 的 4 态强视觉标识（`POLICY_AUTONOMOUS` 翠绿 / `POLICY_UNDER_PERTURBATION` 琥珀 / `HUMAN_TAKEOVER` 视口 2px 青色边框 / `HANDOFF_BLENDING` 青紫过渡）保持严格一一映射。

### 5. 凸分解与资产缓存策略
- 采纳 SimArchitect + SimResearcher 建议：导入 STL/GLB/OBJ 时默认执行流形检查 + 有符号四面体精确质心/惯量积分 + 自动凸分解（VHACD/CoACD 可切换），并按文件 SHA-256 缓存于 `.actua-cache/`，避免重复分解耗时。
