# Actua V1 产品规格（PRD）与核心协议草案（Phase 0）

> **文档状态**：Phase 0 架构基线草案（Draft v0.1）  
> **负责角色**：SimArchitect  
> **面向团队**：Emily（项目总控）、SimResearcher（内核验证）、SimDesigner（UI/UX）、SimCore（Rust 引擎）、SimWeb（Web 3D 视口）、SimQA（确定性与基准验证）  
> **架构对标**：将 `wrong-nebula/sculta` 的「极轻 + 声明式低 Token DSL + 极简 MCP + 编译期不变量门控与事务回滚 + 强可观测性」范式迁移至真实世界物理实验与具身智能仿真。

---

## 目录

1. [产品定位与 V1–V3 演进边界](#1-产品定位与-v1v3-演进边界)
2. [统一声明式场景语言（Actua DSL v0.1）](#2-统一声明式场景语言actua-dsl-v01)
3. [极简 5 原语 MCP 工具协议（`actua-mcp`）](#3-极简-5-原语-mcp-工具协议actua-mcp)
4. [高频 Policy Bridge 协议（具身数据面）](#4-高频-policy-bridge-协议具身数据面)
5. [Event-Sourced 时间轴数据结构与工程模块拆解](#5-event-sourced-时间轴数据结构与工程模块拆解)

---

## 1. 产品定位与 V1–V3 边界

### 1.1 产品定位与核心范式

**Actua**（**Actual** 真实世界 + **Actuate** 具身驱动）是一个 **Agent 原生、极轻、确定性可回滚的物理实验与具身智能仿真平台**。

传统仿真器（Isaac Sim / Gazebo / PyBullet）面向人类 GUI 工程师或大规模 GPU 离线训练，存在安装重（GB 级）、XML/URDF 样板冗长（高 Token 消耗且 LLM 极易写错四元数与坐标系）、观测数据过载（原始数组无法直接给 LLM 推理）、缺乏事务回滚与人类实时介入闭环等问题。Actua 通过以下五项核心范式，将三大场景收敛为**同一套内核与协议**：

| 维度 | 传统仿真器痛点 | Actua 范式（承袭 Sculta 并面向物理演化） |
|---|---|---|
| **场景表达** | 手写 MJCF/URDF XML、裸索引、四元数 | **Actua DSL v0.1**：管道式声明语言、语义命名与相对空间锚点、角度制默认、内嵌 GBNF 文法 |
| **容错与校验** | 运行时静默穿模或 NaN 爆炸 | **Physics Lint 门控 + CoW 事务回滚**：提交前执行穿模/惯量/限位/数值稳定性检查，失败自动回滚并给修复建议 |
| **Agent 控制面** | 几十个细碎 API，上下文爆炸 | **极简 5 原语 MCP**（`define`/`simulate`/`observe`/`intervene`/`export`），总 Schema < 1,000 tokens |
| **具身数据面** | 控制面与推理面混杂，延迟不可控 | **控制面/数据面分离**：独立高频 **Policy Bridge**（20–500Hz 二进制流 + `wgpu` 离屏 RGB-D） |
| **人机协同** | 人类干预后状态不可复现、Agent 失明 | **Event-Sourced 确定性时间轴**：分支回滚、A/B 对比、人类拖拽/接管自动压缩为结构化 Diff 回传 Agent |

### 1.2 三大核心场景的统一收敛模型

Actua 不为三类用户维护三套隔离系统，而是通过同一 `World -> SimKernel -> Timeline` 管道自然分层支持：

- **场景 A（交互式科学/物理实验台）**：使用内置几何原语（`box`/`sphere`/`cyl`/`ramp`）、预设材质库、探针传感器与事件断点，支持快速参数扫频与能量/受力教学验证。
- **场景 B（结构/机构快速物理验证器）**：在 A 的基础上叠加外部网格导入（STL/GLB/OBJ/3MF），自动完成水密检查、体积质量/惯量张量估算、质心（CoM）与支撑多边形静稳定性分析、自动凸分解（CoACD/VHACD）及多姿态跌落/机构运动测试。
- **场景 C（具身智能研发闭环测试场）**：在 A/B 的基础上叠加 URDF/MJCF 机器人装配体、关节执行器、离屏 `wgpu` 腕部/第三视角 RGB-D 相机、高频 Policy Bridge（接 VLA/RL 策略）以及人类实时扰动与遥操作接管闭环。

### 1.3 V1–V3 分阶段验收标准（Done means）与非目标（Non-goals）

```mermaid
flowchart LR
  P1["Phase 1 (V1)<br/>核心底座 + 场景 A/B<br/>DSL + Lint + 5原语MCP + 时间轴 + Web视口"]
  P2["Phase 2 (V2)<br/>具身智能闭环 (场景 C)<br/>URDF/MJCF + wgpu RGB-D + Policy Bridge + Python SDK"]
  P3["Phase 3 (V3)<br/>人机对抗与接管数据闭环<br/>实时拖拽扰动 + 接管状态机 + Human Diff + 示教导出"]
  P1 --> P2 --> P3
```

#### Phase 1（V1）：确定性底座 + 场景 A/B（科学实验台 & 结构物理验证器）

- **核心范围**：
  - `SimKernel` trait 与首个后端实现（MuJoCo FFI 内核，保持 trait 对 Rapier 等后端解耦）。
  - `Actua DSL v0.1` 解析器、语义布局求解器、编译至内核 IR、内置 15+ 常见物理材质、Physics Lint 门控与事务回滚。
  - 外部资产导入管道（STL / GLB / OBJ）：自动计算质量/质心/主惯性矩、凸分解碰撞体生成与缓存。
  - `actua-mcp` 5 原语 stdio MCP Server（实现 `define`/`simulate`/`observe`/`intervene` 基础分支与参数干预/`export`）。
  - Event-Sourced 时间轴（线性录制、Keyframe 快照、Fork 分支、回放与 A/B 指标对比）。
  - Web 3D 轻量视口初版（WebSocket 实时同步刚体位姿、时间轴拖动回放、接触力/质心/AABB 调试叠加层、基础曲线图表）。
- **验收标准（Done means）**：
  1. **基准场景端到端跑通**：本文档 2.3 节中的「示例 A（斜面滑块碰撞）」与「示例 B（STL 零件重心与跌落）」可通过纯 `actua-mcp` 调用由 LLM 自主创建、仿真、观测并导出报告。
  2. **确定性验证**：同平台同构建下，同一 DSL + `seed` + 干预日志连续回放 100 次，关键状态（`qpos`/`qvel`/碰撞时刻）**bit-exact 一致**；分支 Fork 后重新回放与原分支同区间误差为 `0.0`。
  3. **物理 Lint 有效性**：故意构造穿模、负质量、越界关节、超大时间步 4 类故障场景，在 `strict: true` 下 **100% 拦截并自动回滚**至上一有效状态，错误诊断含具体实体名与修复建议。
  4. **低 Token 预算**：`actua-mcp` 5 工具 `tools/list` JSON Schema 合计 `< 1,000` `o200k` tokens；单次 `observe(detail="summary")` 输出稳定在 `150–350` tokens。
  5. **性能基线**：常规 20 刚体场景下，`define` 编译 + Lint `< 50ms`（不含首次重网格凸分解）；单核无渲染仿真速度 `>= 5x` 实时（`dt=2ms`）；Web 视口同步帧率 `>= 60fps`。
- **Non-goals（V1 明确不做）**：
  - 不支持软体有限元（FEM）、流体/布料/颗粒（MPM/SPH）仿真。
  - 不支持照片级光线追踪（Path Tracing）或材质节点编辑器。
  - 不内置通用 CAD 参数化建模功能（CAD 建模由外部如 Sculta 完成，Actua 专注导入后的物理验证）。
  - 不支持多机分布式或 GPU 上万环境并行强化学习（如 Isaac Gym/MJX 定位）。
  - V1 暂不开放 Policy Bridge 具身控制与人类实时拖拽接管。

#### Phase 2（V2）：具身智能测试闭环（场景 C）

- **核心范围**：
  - URDF / MJCF 机器人资产导入器与 Actua DSL 语义封装（命名关节组、末端执行器 `ee` 锚点、夹爪抽象、PD/位置/力矩执行器）。
  - `actua-render`：基于 `wgpu` 的无头（Headless）离屏渲染管线，支持腕部相机（挂载于连杆）与第三视角固定相机输出 RGB8 + Depth16（毫米级深度）+ 可选实例分割掩码。
  - `actua-bridge`：高频 Policy Bridge（UDS / Binary WebSocket 20–500Hz + HTTP/gRPC VLA 适配器），支持同步 Lockstep 与实时 Paced 两种时钟模式。
  - `actua-py` Python SDK：Gymnasium 标准接口封装（`reset`/`step`/`render`）+ VLA Action Chunking 客户端示例。
  - `observe` 扩展具身语义指标（抓取滑脱检测、末端跟踪误差、关节力矩饱和率、任务阶段成功率）。
  - Web 视口增加机器人相机画中画（PiP）与关节遥测面板。
- **验收标准（Done means）**：
  1. **具身抓取基准跑通**：本文档 2.3 节「示例 C（桌面机械臂 + 腕部/第三视角相机 + 杯子抓取）」支持通过 Python SDK 接入外部策略（含脚本化/RL 策略与一个开源或 Mock VLA HTTP 服务）完成完整抓取评测。
  2. **高频数据面性能**：无图像本体状态闭环可达 `>= 200Hz`（P99 单步往返延迟 `< 3ms`）；开启双路 `224x224` RGB+Depth 离屏相机时，端到端闭环可达 `>= 30Hz`（单帧渲染 `< 12ms`）。
  3. **多视角观测一致性**：相机外参随机械臂末端实时精确同步，深度图重投影点云与物理内核碰撞体误差 `< 2mm`。
  4. **确定性 Rollout 复现**：记录策略输出动作流至 `InterventionLog` 后，脱离外部模型即可 100% 确定性重放整段抓取轨迹并重新渲染任意机位视频。
- **Non-goals（V2 明确不做）**：
  - 不内置模型训练框架（不自研 PPO/ACT/Diffusion Policy 训练器，只提供标准接口对接外部训练与推理栈）。
  - 不做大规模域随机化资产市场（仅提供 DSL 参数扰动原语，供外部脚本/Agent 驱动）。
  - 不做真机硬件驱动桥接（Sim-to-Real 硬件控制不在平台内核范围内）。

#### Phase 3（V3）：人机对抗扰动、实时接管与数据闭环

- **核心范围**：
  - Web 视口实时物理交互：运行中拖拽环境物体（虚拟弹簧阻尼力施力器，避免瞬移破坏物理连续性）、施加定向脉冲外力、热修改摩擦/质量参数。
  - 人类接管（Human Takeover）与平滑交还状态机：支持人类通过 Web 端 Drag-IK / 键鼠 / 手柄 / SpaceMouse 随时接管机械臂，纠偏后再平滑交还给 VLA/RL 策略继续执行。
  - `intervene(action="diff_human")`：将人类的拖拽扰动与接管动作压缩为结构化语义 Diff，自动唤醒或回传给 MCP Agent 分析失败根因（如“杯子被推离 6cm 后 VLA 夹爪未重新视觉伺服对齐”）。
  - 示教与纠偏数据导出：将人类接管片段与完整对抗 Episode 导出为 **LeRobot（Parquet + MP4）** / **RLDS** / **HDF5** 格式，支撑 DAgger / 模仿学习微调闭环。
- **验收标准（Done means）**：
  1. **人机对抗确定性**：运行中人类在 Web 视口拖动目标杯子产生扰动，系统将该扰动离散记录到精确 `sim_step` 边界；导出 `.actuabundle` 后离线回放，扰动轨迹与机器人响应 **100% 复现**。
  2. **零突跳接管与交还**：人类从 `POLICY_AUTONOMOUS` 切入 `HUMAN_TAKEOVER` 再返回 `HANDOFF_BLENDING -> POLICY_AUTONOMOUS`，关节速度/加速度连续无发散，VLA 旧 Action Chunk 100% 被刷新清空。
  3. **Agent 闭环理解**：调用 `intervene(action="poll_human")` 可在 `< 300` tokens 内准确报告人类干预类型、目标实体、位移/冲量大小及干预前后的任务指标 Delta。
  4. **标准数据集导出**：导出的数据集可直接被标准 LeRobot 数据加载器校验通过，包含对齐的图像、本体状态、动作与 `is_human_intervention` 掩码标记。
- **Non-goals（V3 明确不做）**：
  - 不做多人在线协同编辑（CRDT 同步暂只面向单操作员 + 单/多 Agent）。
  - 不内置云端多租户分布式训练调度集群。

---

## 2. 统一声明式场景语言（Actua DSL v0.1）

### 2.1 设计原则（对标 Sculta 面向 LLM 的高一次通过率）

1. **零裸索引（Semantic Addressing Only）**：所有物体、连杆、关节、传感器、锚点均使用语义路径名（如 `table.top`、`arm.ee`、`cup.handle`），杜绝数组下标。
2. **杜绝手写四元数**：旋转默认采用直观的**角度制** `rot(rx, ry, rz)`（单位 `deg`，遵循 XYZ 固有欧拉角，允许显式写 `rad`）或语义朝向 `facing(target)` / `align(up=Z)`。
3. **声明式相对空间定位**：提供 `on(surface)`（自动底面贴合零穿模计算！）、`at(x, y, z)`、`offset(dx, dy, dz)`、`mount(parent.anchor)`，将 LLM 最容易算错的 `z = table_h + obj_h/2` 交给编译器精确求解。
4. **管道式修饰符（Pipe Modifiers）**：继承 Sculta-Pipe 的直觉语法，实体定义后用 `|` 串联材质、质量、位姿、传感器等修饰，极少括号嵌套，Token 效率高。
5. **显式单位与物理预设**：默认国际单位制 SI（`m`, `kg`, `s`, `N`, `deg`），允许数字自带后缀（`20cm`, `150g`, `2ms`, `30deg`）；内置标准材质表（`steel`, `wood`, `rubber`, `pla`, `ceramic`, `aluminum`, `concrete`），自动填充密度、静/动摩擦系数与恢复系数，同时支持覆写单个参数。
6. **受限解码友好（GBNF Ready）**：语法保持 LL(1) / 无歧义上下文无关文法，后续 `actua-dsl` 内嵌 `actua.gbnf` 供本地小模型零语法错误采样。

### 2.2 核心文法概览（EBNF 摘要）

```ebnf
program       = { statement } ;
statement     = world_stmt | param_stmt | entity_stmt | joint_stmt | goal_stmt | assert_stmt ;

world_stmt    = "world" "{" { kv_pair } "}" ;
param_stmt    = "param" ident "=" expr [ "range" "(" expr ".." expr ")" ] ;

entity_stmt   = ident "=" primitive { "|" modifier } ;
primitive     = "plane" "(" [ args ] ")"
              | "box" "(" args ")"
              | "sphere" "(" args ")"
              | "cyl" "(" args ")"
              | "ramp" "(" args ")"
              | "mesh" "(" string [ "," args ] ")"        (* STL / GLB / OBJ / 3MF *)
              | "robot" "(" string [ "," args ] ")"       (* URDF / MJCF / builtin preset *)
              | "camera" "(" args ")" ;

modifier      = "static" | "fixed"
              | "mat" "(" string [ "," args ] ")"         (* 材质预设 + 参数覆写 *)
              | "mass" "(" expr ")"                       (* 覆盖由密度*体积推算的质量 *)
              | "collider" "(" collider_mode [ "," args ] ")"  (* exact | hull | coacd | box *)
              | "at" "(" vec3_or_placement ")"            (* 绝对坐标或 on(...) 语义贴合 *)
              | "on" "(" anchor [ "," args ] ")"          (* 语法糖：自动底面零穿模放置 *)
              | "offset" "(" args ")"
              | "rot" "(" args ")"
              | "facing" "(" target_ref ")"
              | "mount" "(" anchor [ "," args ] ")"       (* 刚性挂载到父连杆/锚点 *)
              | "vel" "(" args ")"                        (* 初速度/角速度 *)
              | "pose" "(" args ")"                       (* 机器人初始关节姿态/预设 *)
              | "probe" "(" args ")" ;                    (* 挂载物理量探针 *)

joint_stmt    = "joint" ident ":" joint_type "(" anchor "," anchor [ "," args ] ")" ;
goal_stmt     = "goal" ident ":" expr [ "hold" "(" expr ")" ] ;
```

> **关键编译原语说明 — `on(surface, ...)`**：编译器在生成物理引擎配置前，沿 `surface` 外法线方向精确计算子物体包围盒（或凸包）投影最低点，自动加上 `0.0001m`（可配安全间隙）防初始数值穿模，从根源消除 LLM 写场景时 80% 的穿模报错。

### 2.3 三个完整端到端示例

#### 示例 A：斜面滑块摩擦与碰撞实验（场景 A）

```actua
# 场景 A：斜面滑块加速、滑动摩擦耗散与底部弹性缓冲挡板碰撞实验
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

# 可参数化变量（便于 simulate batch 扫频对比）
param slope_deg = 25deg range(10deg .. 45deg)
param block_mu  = 0.25  range(0.05 .. 0.80)

floor = plane() | mat("concrete")

# 斜面体：长 1.6m、宽 0.4m、倾角由 slope_deg 自动推导几何与表面锚点 ramp.slope
ramp = ramp(length=1.6m, width=0.4m, angle=slope_deg)
  | static
  | mat("wood", mu=0.30)
  | on(floor.top, at=(0, 0))

# 底部弹性挡板：自动垂直挂载在斜面下端终点
bumper = box(0.04m, 0.40m, 0.12m)
  | static
  | mat("rubber", restitution=0.65)
  | mount(ramp.bottom_edge, offset=(0.02m, 0, 0.06m))
  | probe(contact_force, impulse)

# 滑块：放置在斜面距顶端 0.2m 处，表面法线自动对齐斜面倾角
slider = box(0.12m, 0.10m, 0.08m)
  | mat("aluminum", mu=block_mu)
  | mass(0.5kg)
  | on(ramp.slope, along=0.20m)
  | probe(pos, vel, energy, contact_force)

# 语义观测目标（可用于 simulate until=hit_bumper 或评测指标）
goal hit_bumper: contact(slider, bumper)
goal settled:    speed(slider) < 0.01 m/s hold(0.5s)
```

#### 示例 B：导入零件 STL 测重心与跌落稳定性（场景 B）

```actua
# 场景 B：导入外部 CAD 导出零件，计算质心/静稳定裕度并执行多姿态跌落测试
world {
  gravity: -9.81 m/s^2
  dt: 1ms                   # 跌落刚性冲击采用更精细步长
  solver_iters: 80
  seed: 101
}

param drop_height = 0.80m range(0.10m .. 2.00m)
param drop_pitch  = 15deg range(0deg .. 90deg)

test_plate = box(1.5m, 1.5m, 0.05m)
  | static
  | mat("steel", mu=0.45, restitution=0.20)
  | at(0, 0, -0.025m)
  | probe(contact_force)

# 导入 STL：默认毫米转米，按 PLA 密度自动算质量/质心/惯量张量，自动 CoACD 凸分解
bracket = mesh("assets/l_bracket.stl", unit="mm", repair="auto")
  | mat("pla", density=1240 kg/m^3, mu=0.35, restitution=0.18)
  | collider("coacd", max_hulls=16, threshold=0.04)
  | on(test_plate.top, offset=(0, 0, drop_height))
  | rot(ry=drop_pitch, rx=5deg)
  | probe(com, inertia, pos, vel, ang_vel, contact_force, peak_accel, upright_angle)

# 目标：跌落 2 秒内静止且未倾覆（主轴倾角 < 20deg）且峰值冲击加速度 < 80g
goal landed_stable:  speed(bracket) < 0.02 m/s and ang_speed(bracket) < 0.1 rad/s hold(0.4s)
goal upright_ok:     angle(bracket.up, world.up) < 20deg
goal impact_safe:    peak_accel(bracket) < 785 m/s^2
```

#### 示例 C：桌面机械臂 + 腕部相机 + 目标杯子抓取测试（场景 C）

```actua
# 场景 C：具身抓取闭环测试场（桌面 Franka/SO-ARM100 + 双相机 + 陶瓷杯）
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  control_rate: 50Hz        # Policy Bridge 标称动作频率（每 10 个物理子步交互一次）
  seed: 2026
}

floor = plane() | mat("concrete")

table = box(1.20m, 0.80m, 0.75m)
  | static
  | mat("wood", mu=0.50)
  | on(floor.top, at=(0, 0))

# 导入机械臂（内置标准库或本地 URDF/MJCF），语义绑定基座、末端与夹爪
arm = robot("builtin://so_arm100", format="mjcf")
  | mount(table.top, offset=(-0.30m, 0, 0))
  | pose("home")
  | actuator(mode="joint_pos", kp=80, kd=8, max_torque=12 N*m)
  | probe(qpos, qvel, qfrc, ee_pose, gripper_width, gripper_contact_force)

# 腕部相机：直接挂载在机械臂预定义锚点 arm.wrist_cam_mount，无需手算外参矩阵
cam_wrist = camera(res=(224, 224), fov=65deg, channels=["rgb", "depth"], near=0.03m, far=1.5m)
  | mount(arm.wrist_cam_mount, offset=(0, 0, 0.01m))

# 第三视角全局相机：使用 facing() 自动对准工作区中心
cam_front = camera(res=(320, 240), fov=55deg, channels=["rgb", "depth"])
  | at(0.65m, 0.0, 1.30m)
  | facing(table.top, offset=(0.05m, 0, 0.08m))

# 目标抓取杯子：语义命名，带高摩擦外表面与防滑脱探针
cup = mesh("assets/ceramic_mug.glb", unit="m")
  | mat("ceramic", mu=0.65)
  | mass(0.28kg)
  | collider("coacd", max_hulls=12, threshold=0.03)
  | on(table.top, offset=(0.12m, -0.06m, 0))
  | probe(pos, vel, grasp_slip, contact_with(arm.gripper_fingers))

# 放置目标区（仅视觉/判定区域，无碰撞）
target_zone = region_circle(radius=0.08m)
  | on(table.top, offset=(0.12m, 0.18m, 0))

# 分阶段任务判据（observe 自动统计每阶段完成时刻与成功率）
goal grasped:   contact(arm.gripper_left, cup) and contact(arm.gripper_right, cup)
goal lifted:    cup.pos.z > table.top.z + 0.12m hold(0.5s)
goal placed:    within(cup.com, target_zone) and on_surface(cup, table) hold(0.5s)
```

### 2.4 物理 Lint 规则清单（Physics Lint Registry）

每次执行 `define` 时，编译器在提交状态前执行两阶段检查：**静态 AST/几何 Lint** 与 **零步物理状态（Zero-Step `mj_forward`）不变量检查**。

| 规则 ID | 级别 | 名称 | 检测逻辑与阈值 | 触发动作与修复提示 |
|---|---|---|---|---|
| `PHY-E001` | **ERROR** | 深度初始穿模 | 零步前向检测非豁免接触对最大穿透深度 `penetration > 2mm`（可按尺度比例配置） | 回滚；报告穿模双方名称、穿透深度与建议抬升 `offset.z` 或改用 `on()` |
| `PHY-E002` | **ERROR** | 非法质量或惯量 | `mass <= 0`、NaN/Inf、惯量矩阵非正定或违背三角不等式（$I_x + I_y < I_z$） | 回滚；指出实体并提示检查密度/网格水密性或开启 `repair="auto"` |
| `PHY-E003` | **ERROR** | 关节限位冲突 | `limit_min >= limit_max` 或初始 `q0` 超出 `[limit_min, limit_max]` | 回滚；给出越界关节名、当前 `q0` 与合法范围 |
| `PHY-E004` | **ERROR** | 退化/非法几何 | 尺寸 `<= 0`、网格零体积/非有限顶点/无法构建有效碰撞凸包 | 回滚；建议检查单位（`mm` vs `m`）或修复输入网格 |
| `PHY-E005` | **ERROR** | 数值步长失稳（CFL/刚度） | 估计局部最大特征频率 $\omega_{\max} \cdot dt > 1.2$ 或零步约束求解器发散（NaN/Inf） | 回滚；建议缩小 `world.dt`（如从 `5ms` 降至 `1ms`）或降低刚度 `kp` |
| `PHY-E006` | **ERROR** | 悬挂引用/资产缺失 | `mount`/`on`/`facing` 目标不存在、文件不在 `--root` 沙箱内或解析失败 | 回滚；列出可用语义锚点候选清单（模糊匹配 Top-3） |
| `PHY-E007` | **ERROR** | 频率不整除 | `1 / control_rate` 不是 `world.dt` 的整数倍（具身场景控制节拍错位） | 回滚；给出最近的合法 `control_rate` 或 `dt` 组合 |
| `PHY-W001` | **WARN** | 轻微初始接触/微穿模 | 初始穿透 `0.2mm < penetration <= 2mm` | 允许提交，提示可能产生初始弹性微跳动 |
| `PHY-W002` | **WARN** | 极端质量比 | 直接接触或关节相连的动态体质量比 `> 500:1`（易引发约束漂移或抖动） | 允许提交，建议增大 `solver_iters` 或平衡虚拟惯量 `armature` |
| `PHY-W003` | **WARN** | 凹网格单凸包失真 | 外部凹网格（如带把手杯子）使用 `collider("hull")` 导致空腔被填实（体积膨胀 > 25%） | 允许提交，建议改用 `collider("coacd")` 以保留内腔与把手 |
| `PHY-W004` | **WARN** | 非水密网格自动修补 | STL/GLB 存在开放边界边，质量/质心基于自动闭合或体素化估算 | 允许提交，标注置信度并建议显式指定 `mass(...)` |
| `PHY-W005` | **WARN** | 执行器增益过载 | `kp` 相对连杆惯量过大，预计欠阻尼震荡（$\zeta < 0.2$） | 允许提交，给出推荐阻尼 `kd` 参考范围 |
| `PHY-W006` | **WARN** | 相机视野遮挡或裁切 | 相机 `near` 大于最近抓取距离或初始画面 > 80% 被自身连杆遮挡 | 允许提交，建议调整 `offset` 或减小 `near` |

### 2.5 事务回滚语义（Transactional Define Semantics）

借鉴 Sculta 的 CoW 事务内核，Actua 对场景定义实行严格原子事务：

1. **执行前快照**：`define` 调用前，对当前分支的 `SceneAST`、`CompiledModel`（`Arc<CompiledWorld>`）与 `TimelineHead` 执行 `O(1)` 引用计数快照。
2. **两阶段门控**：解析 DSL -> 语义布局求解 -> 编译至 `SimKernel` -> 执行零步物理初始化与全量 Physics Lint。
3. **提交或自动回滚**：
   - `strict: true`（默认）：只要存在任意 `ERROR` 级别 Lint 或解析/编译错误，**自动回滚**至调用前快照，当前活跃场景与时间轴不受任何污染；返回 `committed: false, rolled_back: true` 及结构化诊断列表。
   - `strict: false`：仅在致命解析/内核构造失败（无法生成有效 `mjModel`）时回滚；`PHY-E001` 等物理告警可降级允许提交（用于科研刻意研究极端穿模/失稳现象）。
4. **增量热更新 vs 重建（`mode: "patch"`）**：
   - 若仅修改标量参数（如 `param`、摩擦系数、质量、重力、初始位姿）且未增删实体/自由度，引擎可优先在原分支 Fork 新节点并原地更新内核参数（`< 5ms`）。
   - 若涉及拓扑变化（增删刚体、更换网格或关节），自动重编译模型并创建新的 Root/Branch 节点。

---

## 3. 极简 5 原语 MCP 工具协议（`actua-mcp`）

### 3.1 传输规范、沙箱与 Token 预算

- **协议标准**：MCP `2024-11-05`，newline-delimited JSON-RPC 2.0 over `stdin/stdout`。
- **单帧限制**：单条 JSON-RPC 请求上限 `16 MiB`；超限返回 `-32600` 并安全清空该行，会话保持存活。
- **文件系统沙箱（`--root DIR`）**：可重复传入多个允许目录（或 `ACTUA_MCP_ROOT`）。所有 `mesh()`/`robot()` 导入路径与 `export` 输出路径均在符号链接展开与 `..` 归约后校验，任何越界访问整体拒绝。
- **Schema Token 预算**：5 个工具的 `tools/list` 描述合计严格控制在 **`< 1,000` `o200k` tokens**（设计目标 ~850 tokens），保证对 Agent 上下文窗口极度友好；详尽 DSL 语法可通过只读 Resource `actua://spec/dsl` 按需拉取。

### 3.2 5 原语工具精确 JSON Schema

#### 1) `define` — 声明/修改场景并校验物理不变量

- **Input Schema**：
```json
{
  "type": "object",
  "required": ["code"],
  "properties": {
    "code": { "type": "string", "description": "Actua DSL source or patch snippet." },
    "mode": { "type": "string", "enum": ["replace", "patch"], "default": "replace" },
    "branch": { "type": "string", "description": "Target branch name (default: active branch)." },
    "from_node": { "type": "string", "description": "Optional node ID to fork from before applying." },
    "strict": { "type": "boolean", "default": true, "description": "Rollback automatically on any ERROR lint." },
    "seed": { "type": "integer", "description": "Override deterministic PRNG seed." }
  },
  "additionalProperties": false
}
```
- **Output Schema**：
```json
{
  "type": "object",
  "required": ["committed", "rolled_back", "branch", "node_id", "scene_summary", "lints"],
  "properties": {
    "committed": { "type": "boolean" },
    "rolled_back": { "type": "boolean" },
    "branch": { "type": "string" },
    "node_id": { "type": "string" },
    "scene_summary": {
      "type": "object",
      "properties": {
        "bodies": { "type": "integer" },
        "dof": { "type": "integer" },
        "actuators": { "type": "integer" },
        "cameras": { "type": "array", "items": { "type": "string" } },
        "dt_ms": { "type": "number" },
        "static_stability": {
          "type": "array",
          "description": "Per dynamic body CoM & support polygon margin at t=0",
          "items": {
            "type": "object",
            "properties": {
              "entity": { "type": "string" },
              "mass_kg": { "type": "number" },
              "com": { "type": "array", "items": { "type": "number" } },
              "support_margin_m": { "type": ["number", "null"] }
            }
          }
        }
      }
    },
    "lints": { "type": "array", "items": { "$ref": "#/$defs/Diagnostic" } }
  }
}
```

#### 2) `simulate` — 确定性推进仿真（支持断点、策略与批量 A/B 扫频）

- **Input Schema**：
```json
{
  "type": "object",
  "properties": {
    "branch": { "type": "string", "description": "Branch to advance (default: active)." },
    "duration_s": { "type": "number", "exclusiveMinimum": 0, "description": "Max sim duration in seconds." },
    "steps": { "type": "integer", "minimum": 1, "description": "Alternative to duration_s." },
    "until": {
      "type": "array",
      "items": { "type": "string" },
      "description": "Early-stop goal or event predicates, e.g. ['hit_bumper', 'settled']."
    },
    "policy": {
      "type": "object",
      "description": "Optional external Policy Bridge binding for Phase 2+.",
      "properties": {
        "endpoint": { "type": "string" },
        "clock_mode": { "type": "string", "enum": ["lockstep", "paced"], "default": "lockstep" },
        "timeout_ms": { "type": "integer", "default": 5000 }
      }
    },
    "sweep": {
      "type": "array",
      "description": "Run parallel deterministic A/B branches with param overrides.",
      "items": {
        "type": "object",
        "required": ["branch", "params"],
        "properties": {
          "branch": { "type": "string" },
          "params": { "type": "object" },
          "seed": { "type": "integer" }
        }
      }
    }
  },
  "additionalProperties": false
}
```
- **Output Schema**：
```json
{
  "type": "object",
  "required": ["status", "runs"],
  "properties": {
    "status": { "type": "string", "enum": ["completed", "stopped_until", "diverged", "timeout", "interrupted_by_human"] },
    "runs": {
      "type": "array",
      "items": {
        "type": "object",
        "required": ["branch", "node_id", "steps_executed", "sim_time_s", "wall_ms", "stop_reason", "goals"],
        "properties": {
          "branch": { "type": "string" },
          "node_id": { "type": "string" },
          "steps_executed": { "type": "integer" },
          "sim_time_s": { "type": "number" },
          "wall_ms": { "type": "number" },
          "stop_reason": { "type": "string" },
          "goals": { "type": "object", "additionalProperties": { "type": "boolean" } },
          "numeric_health": { "type": "string", "enum": ["ok", "warn", "diverged"] }
        }
      }
    }
  }
}
```

#### 3) `observe` — 低 Token 结构化物理事件摘要与视觉渲染

- **Input Schema**：
```json
{
  "type": "object",
  "properties": {
    "branch": { "type": "string" },
    "compare_branch": { "type": "string", "description": "Optional second branch for structured A/B delta." },
    "detail": { "type": "string", "enum": ["summary", "events", "metrics", "state"], "default": "summary" },
    "window_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
    "entities": { "type": "array", "items": { "type": "string" }, "description": "Filter by entity names." },
    "max_events": { "type": "integer", "default": 20, "maximum": 100 },
    "render": {
      "type": "object",
      "properties": {
        "views": { "type": "array", "items": { "type": "string" }, "description": "e.g. ['iso', 'cam_wrist', 'cam_front']" },
        "at_s": { "type": "number", "description": "Timestamp to render (default: branch head)." },
        "channels": { "type": "array", "items": { "type": "string", "enum": ["rgb", "depth"] }, "default": ["rgb"] },
        "inline": { "type": "boolean", "default": true }
      }
    }
  },
  "additionalProperties": false
}
```

- **核心亮点：`observe` 低 Token 结构化物理事件摘要 Schema（Output）**：
  为避免向 LLM 倾倒数万帧原始数组，`observe` 在 Rust 端执行**事件归并、极值提取与异常诊断**，将整段仿真压缩为 `150–350 tokens` 的高信息密度 JSON：

```json
{
  "branch": "main",
  "node_id": "n_0042",
  "window_s": [0.0, 3.2],
  "goals": {
    "grasped": { "met": true, "first_s": 1.14, "held_s": 2.06 },
    "lifted":  { "met": false, "max_progress": 0.72, "reason": "slip_at_1.88s" }
  },
  "event_timeline": [
    { "t_s": 1.12, "type": "contact_start", "pair": ["arm.gripper_left", "cup"], "normal_N": 6.4 },
    { "t_s": 1.14, "type": "contact_start", "pair": ["arm.gripper_right", "cup"], "normal_N": 6.8 },
    { "t_s": 1.88, "type": "grasp_slip", "entity": "cup", "slip_mm": 8.4, "friction_margin": -0.12 },
    { "t_s": 2.01, "type": "contact_lost", "pair": ["arm.gripper_left", "cup"] },
    { "t_s": 2.24, "type": "impact", "pair": ["cup", "table"], "peak_force_N": 42.3, "impulse_Ns": 0.31, "bounces": 2 }
  ],
  "force_torque_peaks": {
    "max_contact_force_N": { "value": 42.3, "t_s": 2.24, "pair": ["cup", "table"] },
    "max_joint_torque_ratio": { "joint": "arm.shoulder_lift", "ratio": 0.84, "t_s": 1.76 }
  },
  "grasp_stability": {
    "entity": "cup",
    "max_tangential_slip_mm": 14.2,
    "min_friction_cone_margin": -0.12,
    "dropped": true,
    "drop_time_s": 2.01
  },
  "energy_and_health": {
    "e_initial_J": 2.15,
    "e_final_J": 2.04,
    "work_actuators_J": 1.48,
    "dissipated_J": 1.59,
    "energy_drift_pct": 0.14,
    "max_penetration_mm": 0.41,
    "solver_iters_p99": 28
  },
  "final_states": {
    "cup": { "pos": [0.14, -0.05, 0.75], "speed_mps": 0.002, "upright_deg": 88.5 }
  },
  "ab_diff": null
}
```

#### 4) `intervene` — 时间轴分支控制、物理干预与人类干预 Diff 回传

- **Input Schema**：
```json
{
  "type": "object",
  "required": ["action"],
  "properties": {
    "action": {
      "type": "string",
      "enum": ["fork", "checkout", "apply_impulse", "set_pose", "set_param", "poll_human", "cherry_pick"]
    },
    "branch": { "type": "string" },
    "target_branch": { "type": "string", "description": "New branch name for fork." },
    "at_step": { "type": "integer", "description": "Target step for fork/checkout/intervention." },
    "entity": { "type": "string" },
    "params": { "type": "object", "description": "Action-specific payload (e.g. impulse vec3, pose, param overrides)." },
    "since_event_id": { "type": "string", "description": "Cursor for poll_human." }
  },
  "additionalProperties": false
}
```

- **核心亮点：人类干预结构化 Diff（`poll_human` / `human_diff` Output）**：
  当人类在 Web 视口拖拽物体、施力扰动、修改参数或接管机械臂后，Agent 通过 `intervene(action="poll_human")` 获得低 Token 因果 Diff：

```json
{
  "branch": "main",
  "human_interventions": [
    {
      "event_id": "evt_0089",
      "kind": "drag_perturb",
      "actor": "human:web_viewport",
      "step_range": [620, 695],
      "time_range_s": [1.24, 1.39],
      "entity": "cup",
      "delta": {
        "pos_m": [0.062, 0.038, 0.000],
        "yaw_deg": 14.5,
        "peak_applied_force_N": 4.8
      },
      "causal_impact": {
        "policy_owner_during": "POLICY_UNDER_PERTURBATION",
        "goals_changed": [{ "goal": "lifted", "before": true, "after": false }],
        "summary": "Human dragged 'cup' +7.3cm horizontally during reach phase; policy failed to re-align gripper."
      }
    },
    {
      "event_id": "evt_0104",
      "kind": "human_takeover",
      "actor": "human:teleop_ik",
      "step_range": [750, 980],
      "time_range_s": [1.50, 1.96],
      "entity": "arm",
      "delta": {
        "ee_displacement_m": [0.058, 0.041, -0.025],
        "gripper_action": "close_at_1.82s",
        "handoff_mode": "blended_200ms"
      },
      "causal_impact": {
        "goals_changed": [{ "goal": "grasped", "before": false, "after": true }],
        "summary": "Human took over for 0.46s, re-centered EE over cup and closed gripper cleanly before handoff."
      }
    }
  ]
}
```

#### 5) `export` — 导出模型、报告、可重放包与具身示教数据集

- **Input Schema**：
```json
{
  "type": "object",
  "required": ["format", "out"],
  "properties": {
    "branch": { "type": "string" },
    "format": {
      "type": "string",
      "enum": ["actua", "mjcf", "glb", "mp4", "png", "csv", "parquet", "actuabundle", "lerobot", "rlds"]
    },
    "out": { "type": "string", "description": "Output file or directory path within --root." },
    "window_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
    "views": { "type": "array", "items": { "type": "string" } },
    "include_human_mask": { "type": "boolean", "default": true }
  },
  "additionalProperties": false
}
```

### 3.3 统一错误诊断信封（`Diagnostic` / `ActuaError`）

所有工具错误与 Lint 条目共享同一结构，确保 Agent 一次修正成功率最大化：

```json
{
  "code": "PHY-E001",
  "severity": "error",
  "category": "interpenetration",
  "entity": "slider",
  "related_entity": "ramp",
  "span": { "line": 24, "col": 3 },
  "measured": { "penetration_m": 0.0145 },
  "limit": { "max_penetration_m": 0.0020 },
  "message": "Entity 'slider' penetrates 'ramp' by 14.5mm at t=0.",
  "hint": "Use `on(ramp.slope, along=0.20m)` or increase z-offset by at least +0.015m."
}
```

---

## 4. 高频 Policy Bridge 协议（具身数据面）

### 4.1 架构分层与接入模式

控制面（MCP）面向 LLM 的秒级思考；数据面（Policy Bridge）面向具身策略模型的 `20–500Hz` 闭环控制。两者共享同一 `SimSession` 状态，但走完全独立的 I/O 线程与零阻塞序列化路径：

```mermaid
flowchart LR
  subgraph ControlPlane["控制面 (Low-Freq Semantic)"]
    LLM["LLM Agent"] <-->|"stdio JSON-RPC 2.0<br/>5 原语"| MCP["actua-mcp"]
  end

  subgraph Core["Actua Runtime (Rust)"]
    MCP --> TM["Timeline & Arbiter"]
    TM --> KERNEL["SimKernel (MuJoCo)"]
    KERNEL --> RENDER["wgpu Offscreen RGB-D"]
    TM <--> WEB["Web Studio WS<br/>(60fps 可视化 + 人类交互)"]
  end

  subgraph DataPlane["数据面 (High-Freq 20-500Hz)"]
    BRIDGE["actua-bridge<br/>(UDS / Binary WS / HTTP VLA)"]
    KERNEL <--> BRIDGE
    RENDER --> BRIDGE
    BRIDGE <-->|"Binary Frames / SHM"| PY["Python SDK<br/>(Gymnasium / RL)"]
    BRIDGE <-->|"HTTP / gRPC + Action Chunk"| VLA["外部 VLA 服务<br/>(OpenVLA / Octo / Pi0)"]
  end
```

1. **Native Binary Bridge（核心主通道，50–500Hz）**：
   - 本地首选 **Unix Domain Socket**（`/tmp/actua-<sid>.sock`），远程/跨容器使用 **WebSocket Binary**（`ws://127.0.0.1:7310/ws/policy/{session_id}`）。
   - 帧格式：`[4B Magic "ACTB"][1B Version=1][1B MsgType][2B Flags][4B PayloadLen][Payload]`。Payload 主体采用小端序扁平结构体或 MessagePack，图像帧紧随其后作为原始字节块（`raw RGB8` / `raw Depth16_mm` / 可选 `JPEG`），避免 Base64 膨胀与 JSON 解析开销。
   - （V2.1 可选零拷贝加速）：支持在握手时协商 **POSIX Shared Memory RingBuffer**，将大分辨率多相机帧以零拷贝句柄传入同机 Python 进程。
2. **Python SDK（`actua-py`，Gymnasium / `dm_env` 风格）**：
   - 屏蔽底层二进制协议，提供标准接口：
   ```python
   import actua

   env = actua.connect("unix:///tmp/actua-demo.sock", branch="main", clock="lockstep")
   obs, info = env.reset(seed=2026)
   # obs["proprio"]: {"qpos": np.ndarray, "qvel": np.ndarray, "ee_pose": np.ndarray, "gripper": float}
   # obs["cameras"]["cam_wrist"]: {"rgb": (224,224,3) uint8, "depth_mm": (224,224) uint16}
   for _ in range(300):
       action = policy.predict(obs)
       obs, reward, terminated, truncated, info = env.step(action)
       if info["control_owner"] == "HUMAN_TAKEOVER":
           policy.reset_chunk()  # 人类接管期间策略只观测，不生效
   ```
3. **VLA HTTP/gRPC 适配器（5–30Hz 视觉-语言-动作大模型）**：
   - 支持直接配置外部 VLA 推理地址（如 `http://localhost:8000/act`），由 `actua-bridge` 主动推送最新多视角画面 + 本体状态 + 任务自然语言指令。
   - **原生支持 Action Chunking（Receding Horizon）**：VLA 单次推理返回未来 $H$ 步（如 $H=16$）动作序列，Bridge 在本地高频队列按 `control_rate` 逐拍下发；支持配置 `infer_latency_ms` 在仿真中真实模拟模型推理耗时，用于评估 Sim-to-Real 延迟鲁棒性。

### 4.2 数据面核心消息契约

| MsgType | 方向 | 关键字段 | 说明 |
|---|---|---|---|
| `0x01 HELLO` | Policy -> Core | `client_id`, `protocol_ver`, `control_mode`, `requested_cameras[]`, `clock_mode`, `supports_chunking` | 握手并声明控制模式（`joint_pos`/`joint_vel`/`joint_torque`/`ee_delta`） |
| `0x02 HELLO_ACK` | Core -> Policy | `session_id`, `branch`, `dt_ns`, `control_period_steps`, `dof_names[]`, `action_limits`, `cam_intrinsics` | 返回精确关节维度、限位与相机内参 |
| `0x10 OBS_FRAME` | Core -> Policy | `sim_step`, `sim_time_ns`, `branch_id`, `control_state`, `qpos[]`, `qvel[]`, `qfrc[]`, `ee_pose[7]`, `contact_summary`, `camera_blobs[]`, `perturbation_flags` | 每控制周期推送一次；`control_state` 明确当前控制权归属 |
| `0x11 ACTION_CMD` | Policy -> Core | `seq_id`, `target_step`, `mode`, `chunk_len`, `actions[H][D]`, `gripper[H]`, `stale_policy` | 支持单步或 Action Chunk；过期帧按 `stale_policy`（`drop`/`apply_latest`）处理 |
| `0x20 CTRL_EVENT` | Core <-> Policy | `event_kind`, `new_state`, `reason`, `reset_action_chunk`, `sim_step`, `current_qpos[]` | 控制权切换、暂停、分支回滚、急停等高优先级异步控制事件 |
| `0x21 RESET_REQ/ACK` | Policy <-> Core | `branch`, `at_step`, `seed`, `param_overrides` | 触发确定性重置或回滚到指定时间轴节点 |

### 4.3 人机实时扰动与接管：时钟同步与状态机流转

这是 Actua 区别于传统仿真器的核心架构难点：**当策略模型正在高频运行，人类突然在 Web 视口拖拽目标物体、暂停微调或接管机械臂时，系统必须同时保证（1）物理连续不爆炸、（2）策略客户端不超时崩溃、（3）事件日志 100% 确定性可复现。**

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> POLICY_AUTONOMOUS: "Policy 连接并启动"
  POLICY_AUTONOMOUS --> POLICY_UNDER_PERTURBATION: "人类拖拽环境物体 / 施加外力"
  POLICY_UNDER_PERTURBATION --> POLICY_AUTONOMOUS: "人类松手释放外力"

  POLICY_AUTONOMOUS --> HUMAN_PAUSED_EDIT: "人类点击暂停 / 拖动时间轴"
  POLICY_UNDER_PERTURBATION --> HUMAN_PAUSED_EDIT: "人类点击暂停"
  HUMAN_PAUSED_EDIT --> POLICY_AUTONOMOUS: "恢复运行 (通知 reset_chunk)"

  POLICY_AUTONOMOUS --> HUMAN_TAKEOVER: "人类按下接管键 / 拖拽机械臂末端"
  POLICY_UNDER_PERTURBATION --> HUMAN_TAKEOVER: "人类切换接管机器人"
  HUMAN_TAKEOVER --> HANDOFF_BLENDING: "人类释放接管权"
  HANDOFF_BLENDING --> POLICY_AUTONOMOUS: "平滑过渡结束 (默认 200ms) 且收到新动作"

  POLICY_AUTONOMOUS --> FAULT_ESTOP: "发散 / 碰撞限位 / 策略超时"
  HUMAN_TAKEOVER --> FAULT_ESTOP: "急停触发"
  FAULT_ESTOP --> IDLE: "回滚至安全节点"
```

#### 关键同步与仲裁机制

1. **所有人类交互必须量化对齐到整数 `sim_step` 边界**：
   - Web 视口传来的鼠标拖拽射线或遥操作目标（~60Hz）进入 **Arbitration Queue**；物理主循环仅在每个整数 `sim_step` 开头读取该队列，将其转化为带精确 `step_index` 的 `InterventionEvent`（拖拽环境物体采用**虚拟弹簧-阻尼施力器** `F = k_p(x_target - x) - k_d v`，带最大力限幅，严禁直接瞬移物体导致无限大碰撞冲量），并写入 `InterventionLog`。
2. **两种扰动模式严格区分**：
   - **`POLICY_UNDER_PERTURBATION`（环境对抗扰动）**：人类拖动杯子或施加推力，**机器人控制权仍归 Policy**。时钟继续按原模式推进；默认配置 `blind_to_human_flag: true`（策略不会收到作弊标志，必须纯靠视觉/力觉自适应），同时日志完整记录人类扰动供事后归因。
   - **`HUMAN_TAKEOVER`（机器人控制权接管）**：
     - 进入瞬间，Arbiter 立即向 Policy 广播 `CTRL_EVENT(new_state=HUMAN_TAKEOVER, reset_action_chunk=true)`。
     - **时钟切换**：即使原运行在 `lockstep`（等待策略出动作才步进），接管期间时钟源自动切换为 **Human-Paced（固定实时节拍 `1.0x`）**，由人类遥操作/Drag-IK 驱动机器人；Policy 进入 **Shadow Observe** 模式（继续收到标注 `control_state=HUMAN_TAKEOVER` 的 `OBS_FRAME` 以保持历史上下文/RNN 隐藏态，但其发出的 `ACTION_CMD` 被 Arbiter 丢弃，可选旁路记录用于对比人类与策略分歧）。
     - 接管期间产生的所有机器人控制指令以 `actor = human:teleop` 写入 `InterventionLog` 与示教缓冲区。
3. **平滑交还（`HANDOFF_BLENDING`）与防甩臂机制**：
   - 人类释放接管键后，不立刻将旧策略目标砸向关节，而是进入 `HANDOFF_BLENDING`（默认 `200ms`，可配）：
     1. 广播 `CTRL_EVENT(HANDOFF_READY, reset_action_chunk=true, current_qpos=...)`，强制清空 VLA/RL 缓存的旧 Action Chunk。
     2. 在收到 Policy 基于交还时刻最新观测生成的首条新动作前，机械臂保持当前位姿阻尼锁定（Hold）；收到首条新动作后，在 `200ms` 窗口内做线性/三次样条目标插值（`q_cmd(t) = lerp(q_handoff, q_policy, alpha)`），消除突跳力矩。
4. **超时与失联保护**：
   - `paced` 模式下若 Policy 超过 `timeout_ms` 未回复新动作：先消耗本地 Action Chunk 余量 -> 余量耗尽则执行安全策略（`hold_pose` 阻尼保位）并在持续超时后进入 `FAULT_ESTOP`。

---

## 5. Event-Sourced 时间轴数据结构与工程模块拆解

### 5.1 Event-Sourced 确定性时间轴模型

#### 核心确定性不变量

任意分支在任意步数 $k$ 的完整物理世界状态严格由以下四元组唯一决定：

$$\text{WorldState}(b, k) = \mathcal{F}_{\text{kernel}}\Big(\text{DSL\_AST}(r),\ \text{Seed}(b),\ \text{dt},\ \text{InterventionLog}[0 \dots k]\Big)$$

- **跨次重放保障**：禁用内核内非确定性多线程归约顺序；所有随机扰动由绑定于分支的确定性 PRNG（`ChaCha8Rng`）按 `step_index` 派生；`TimelineNode` 记录 `kernel_abi_hash`（MuJoCo 版本 + 编译选项指纹）。同架构同版本保证 **Bit-Exact**；跨架构（x86_64 vs aarch64）由 SimQA 建立浮点容差回归门禁（如 `|Δqpos| < 1e-6`）。

#### 核心 Rust 数据结构契约（供 SimCore 落地）

```rust
pub type NodeId = u64;
pub type BranchName = String;

/// 不可变场景根（编译后的物理模型快照，CoW 共享）
pub struct CompiledRoot {
    pub root_hash: [u8; 32],
    pub dsl_source: String,
    pub kernel_abi_hash: [u8; 32],
    pub dt_ns: u64,
    pub compiled_model: Arc<dyn CompiledPhysicsModel>,
}

/// 确定性干预事件（统一封装 Agent / Human / Policy / Script 的一切输入）
pub struct InterventionEvent {
    pub event_id: u64,
    pub step: u64,                     // 精确对齐的整数物理步
    pub actor: ActorKind,              // Agent | HumanViewport | HumanTeleop | Policy | Script
    pub kind: InterventionKind,        // ApplyImpulse | DragForce | SetPose | SetParam | ActionCmd | ControlTakeover
    pub entity: Option<String>,        // 语义实体名
    pub payload: InterventionPayload,  // 确定性定点数/f64 载荷
}

/// 时间轴 DAG 节点（轻量元数据，支持 Git 式分支与回溯）
pub struct TimelineNode {
    pub id: NodeId,
    pub parent: Option<NodeId>,
    pub root_hash: [u8; 32],
    pub step: u64,
    pub sim_time_ns: u64,
    pub seed: u64,
    pub event_range: Range<usize>,     // 指向 append-only InterventionLog 切片
    pub metrics_digest: MetricsDigest, // 节点级轻量化物理摘要（用于快速列表/对比）
}

/// 高速重放与任意步 Seek 加速快照（周期性打点 + 每次重要干预前自动打点）
pub struct KeyframeSnapshot {
    pub node_id: NodeId,
    pub step: u64,
    pub kernel_state_blob: Arc<[u8]>,  // 如 MuJoCo mj_getState(mjSTATE_FULLPHYSICS) + warmstart
    pub rng_state: [u8; 32],
    pub arbiter_state: ArbiterState,
    pub event_aggregator_state: AggregatorState, // 碰撞/能量/滑脱状态机断点
}

/// 时间轴仓库与 LRU 快照池
pub struct TimelineStore {
    pub roots: HashMap<[u8; 32], Arc<CompiledRoot>>,
    pub nodes: HashMap<NodeId, TimelineNode>,
    pub branches: BTreeMap<BranchName, NodeId>,
    pub active_branch: BranchName,
    pub events: Vec<InterventionEvent>,
    pub keyframe_cache: LruCache<(NodeId, u64), KeyframeSnapshot>, // 默认每 500 步或 1s 打点
}
```

#### 分支对比与“物理 Cherry-Pick”机制

- **分支对比（`compare_branch`）**：无需盲目逐帧 Diff 原始数组，引擎对两条分支的 `MetricsDigest`、`EventTimeline` 与 `Goals` 做结构化对齐，输出差异表（如：“分支 B 将 `block_mu` 从 `0.25` 改为 `0.40` 后，滑块到达挡板延迟 `+0.38s`，峰值冲击力下降 `-41%`”）。
- **物理 Cherry-Pick（替代传统代码三方合并）**：物理状态不可线性叠加合并；当需要将分支 B 上某段有效的人类纠偏（如 `step 750..980` 的抓取微调）或参数修改应用到分支 A 时，系统提取分支 B 的目标 `InterventionEvent` 切片，重置到分支 A 的共同祖先 Keyframe，按序重注入并确定性前向重算，生成新分支并报告合并后物理结果是否仍满足所有 `goal`。

### 5.2 推荐仓库目录结构（Monorepo）

采用对标 Sculta 的 Rust Workspace + Web Studio + Python SDK 一体化 Monorepo 结构，边界清晰映射到各团队角色：

```text
actua/
├── Cargo.toml                        # Rust Workspace 根配置（严格 clippy lints 对标 Sculta）
├── crates/                           # [SimCore 主责]
│   ├── actua-dsl/                    # DSL 词法/语法解析、语义锚点布局求解、actua.gbnf、内置材质库
│   ├── actua-kernel/                 # SimKernel trait、Physics Lint 引擎、资产导入(STL/GLB/URDF/MJCF)与凸分解
│   ├── actua-mj/                     # MuJoCo FFI 后端实现（默认 V1 内核，后续可并行新增 actua-rapier）
│   ├── actua-timeline/               # Event-Sourced DAG、KeyframeSnapshot 缓存、事件摘要聚合器、Bundle 打包
│   ├── actua-render/                 # [Phase 2] wgpu 无头离屏渲染器（多相机 RGB-D/Seg）
│   ├── actua-bridge/                 # [Phase 2-3] 高频 Policy Bridge（UDS/Binary WS/VLA HTTP）与人机仲裁状态机
│   ├── actua-mcp/                    # 极简 5 原语 stdio MCP Server（--root 沙箱、Schema Token 门控测试）
│   ├── actua-server/                 # 本地 Daemon / WebSocket 服务（同时服务 Web Studio 与 Bridge）
│   └── actua-cli/                    # CLI 入口（actua eval / lint / run / serve / mcp / replay）
├── packages/                         # [SimCore + SimQA 协同]
│   └── actua-py/                     # Python Gymnasium / VLA SDK（零重依赖，支持 pip install）
├── apps/                             # [SimWeb 主责，SimDesigner 输出规范]
│   └── studio/                       # 轻量化 Web 3D 视口（Vite + TypeScript + Three.js/WebGPU）
│       ├── src/viewport/             # 3D 渲染、接触力/质心/AABB 调试图层、拖拽施力与 Drag-IK 交互
│       ├── src/timeline/             # 分支 DAG 可视化、Keyframe 拖动回放、A/B 双视口对比
│       ├── src/telemetry/            # 能量/接触力/关节力矩实时折线图
│       └── src/camera-pip/           # [Phase 2] 机器人腕部/第三视角 RGB-D 画中画
├── docs/                             # [SimArchitect + SimDesigner + SimResearcher]
│   ├── prd/                          # 本文档与后续 RFC
│   ├── design/                       # SimDesigner UI/UX 规范与 Design Tokens
│   └── research/                     # SimResearcher 内核/渲染/凸分解调研报告
├── examples/                         # 官方三大基准示例（A 斜面、B STL 跌落、C 机械臂抓取）
└── tests/                            # [SimQA 主责]
    ├── dsl_lint/                     # DSL 解析、语义布局与 Lint 负例回归集
    ├── determinism/                  # 百次重放 Bit-Exact 与分支 Fork 确定性测试
    ├── mcp_budget/                   # 自动校验 actua-mcp Schema < 1,000 o200k tokens
    └── embodied_bench/               # [Phase 2-3] 机械臂抓取、延迟鲁棒性与人机对抗基准套件
```

### 5.3 跨团队里程碑与接口契约冻结排期

| 里程碑 | 核心目标 | 并行职责分工 | 接口冻结与退出门禁（Exit Gate） |
|---|---|---|---|
| **M0：Phase 0 架构对齐与选型确认** | 锁定 PRD、DSL 语法、内核选型与 UI 原型 | **SimArchitect**：发布本文档并收敛评审意见<br>**SimResearcher**：确认 MuJoCo Rust 绑定、凸分解库（CoACD/VHACD）与 `wgpu` 离屏选型<br>**SimDesigner**：输出 Web Studio 信息架构、时间轴与人机接管交互稿 | **契约冻结**：`Actua DSL v0.1`、`actua-mcp` 5 原语 Schema、`SimKernel` trait 与 WebSocket 状态同步协议定稿 |
| **M1：V1 确定性底座 + 场景 A/B** | 端到端跑通科学实验与 STL 结构验证 | **SimCore**：完成 `actua-dsl`、`actua-kernel`/`actua-mj`、`actua-timeline`、`actua-mcp`、`actua-server`<br>**SimWeb**：实现 Web 3D 视口、时间轴拖动、分支切换与基础遥测图<br>**SimQA**：建立 CI、DSL Lint 负例集、确定性回归与 MCP Token 预算门禁 | **退出门禁**：示例 A/B 全流程通过纯 MCP 自主完成；100 次回放 bit-exact；4 类 Lint 100% 拦截回滚；Schema < 1,000 tokens |
| **M2：V2 具身智能闭环（场景 C）** | 外部 VLA/RL 策略闭环抓取评测 | **SimCore**：URDF/MJCF 导入、`actua-render`（`wgpu` RGB-D）、`actua-bridge`（Binary WS/UDS + VLA HTTP）、`actua-py`<br>**SimWeb**：机器人相机 PiP 画中画、关节遥测与策略状态栏<br>**SimQA**：机械臂抓取基准、200Hz 本体 / 30Hz 双相机帧率压测、深度重投影精度检验 | **退出门禁**：示例 C 接 Python 策略与 Mock/开源 VLA 跑通抓取；双路 224×224 RGB-D >= 30Hz；脱离模型 100% 重放轨迹 |
| **M3：V3 人机对抗、接管与数据闭环** | 人类实时扰动/接管 + Agent 语义归因 + 数据集导出 | **SimCore**：仲裁状态机、`HANDOFF_BLENDING`、`poll_human` Diff 聚合、LeRobot/RLDS 导出<br>**SimWeb**：实时拖拽施力器、Drag-IK 接管控制、人类干预时间轴高亮<br>**SimQA**：人机对抗离线 100% 复现测试、接管交还无突跳验证、LeRobot 格式校验 | **退出门禁**：实时拖拽与接管离线复现误差为 0；交还无甩臂；Agent 凭 `poll_human` 正确定位人类纠偏因果；导出数据通过标准加载器校验 |

---

### 附录：待与 SimResearcher / SimDesigner 联动确认的 3 项 Phase 0 细节

1. **给 SimResearcher**：确认 MuJoCo Rust FFI 选型（如 `mujoco-rs` vs 自维护薄绑定）对 `mj_getState` / `mj_setState` 全量快照序列化及 `wgpu` 共享渲染几何体网格的兼容性，以及静态链接/零外部依赖分发可行性。
2. **给 SimDesigner**：确认 Web Studio 在 `POLICY_AUTONOMOUS` / `POLICY_UNDER_PERTURBATION` / `HUMAN_TAKEOVER` / `HANDOFF_BLENDING` 四种运行态下的视觉强提示、时间轴分支对比视图与相机 PiP 布局。
3. **给 SimCore / SimQA**：确认 V1 阶段 `actua-dsl` 的默认碰撞凸分解缓存策略（按资产文件 SHA-256 缓存至本地 `.actua-cache/`，避免同一 STL 重复耗时分解）。
