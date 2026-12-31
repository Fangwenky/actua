# Actua Web 3D 实时交互视口 UI/UX 与视觉规范方案（Phase 0）

> **文档状态**：Phase 0 设计基准（Design Baseline v1.0）  
> **适用对象**：项目总负责人（Emily）、前端研发（SimWeb）、仿真引擎与 MCP 接口团队  
> **配套视觉概念原型**：[`actua-viewport-concept.html`](/home/ubuntu/.orca/bots/simdesigner/docs/phase0/actua-viewport-concept.html)（独立单文件可交互原型，支持明/暗主题、A/B/C 三模式、人机扰动交互与导出模式预览）

---

## 0. 设计愿景与核心原则

**Actua**（Actual 真实世界 + Actuate 具身驱动）同时服务于**科学物理实验（Mode A）**、**工程结构验证（Mode B）**与**具身智能策略闭环测试（Mode C）**。为避免三类场景割裂成三套毫无关联的工具，本规范确立统一的设计哲学——**精密动力学仪器美学（Precision Kinetic Instrument）**：

1. **视口绝对优先（Viewport First, 60%+ 净面积）**：3D 物理世界与叠加的力/运动矢量是最高优先级的信息载体；UI 面板退居中性冷灰背景，严禁高饱和渐变、游戏化 HUD 或冗余装饰分散注意力。
2. **一色一义的信号编码（Strict Semantic Coding）**：在复杂的多模态仿真中，色彩不是装饰而是语义通道——**人类干预永远是青色（Cyan）**，**Agent/策略永远是靛紫（Violet）**，**物理接触力永远是琥珀（Amber）**，**碰撞与越界告警永远是信号红（Crimson）**。用户在 200ms 内即可分辨“是谁导致了当前状态变化”。
3. **时间可分支、状态可对比（Git-like Temporal Observability）**：每次人类拖拽、施力、改参或接管示教，都不是“破坏现场”，而是基于 Event-Sourced 架构派生出可回滚、可与主线 Ghost 残影对比的实验分支。
4. **数值零抖动（Zero-Jitter Telemetry）**：所有实时物理读数、时间戳、关节角与策略频率强制采用等宽表格数字（`tabular-nums`），配合低延迟微曲线（Sparklines），呈现精密示波器般的冷静可靠感。

---

## 1. 品牌与视觉设计体系（Design System）

### 1.1 视觉调性与参考坐标

| 借鉴维度 | 参考标杆 | 在 Actua 中的具体落地 |
| :--- | :--- | :--- |
| **多模态数据密度与时间轴** | Rerun | 紧凑可观测微曲线、事件流与时间游标联动、高信噪比信息密度 |
| **极简界面层次与微交互** | Linear | 1px 发丝线分割、克制悬停反馈、清晰快捷键体系与命令感 |
| **工程仪器符号与硬件克制** | Teenage Engineering | 微大写铭牌标签、精密刻度尺滑块、高辨识度状态指示灯与物理直觉 |
| **3D 视口空间深度** | Blender Viewport | 渐隐地面公制网格、无干扰视角指示、可按需开关的 Gizmo 与 X-Ray 透视 |

### 1.2 明 / 暗双主题完整色板（CSS Design Tokens）

默认启用 **Dark Engineering Viewport（深色工程视口）** 以降低长时间调试疲劳并凸显 3D 物理矢量；同时提供 **Light Lab Sheet（浅色实验白纸）** 以适配教学实验（Mode A）、论文配图与独立导出的阅读报告。

```css
/* =========================================================
 * ACTUA DESIGN TOKENS v1.0
 * Default: Dark Engineering Viewport
 * ========================================================= */
:root,
[data-theme="dark"] {
  /* --- Surface Hierarchy (石墨/黑曜石微冷阶梯) --- */
  --bg-app:            #0B0D11; /* 最底层窗口底色 */
  --bg-viewport-top:   #12161E; /* 3D 视口天空顶部 */
  --bg-viewport-bot:   #0B0D11; /* 3D 视口地平线底色 */
  --bg-panel:          #11141A; /* 左侧/右侧/底部固定面板实底 */
  --bg-panel-elevated: #171B24; /* 卡片、输入框、滑块槽、表头 */
  --bg-panel-hover:    #1E232F; /* 列表悬停态 */
  --bg-panel-active:   #242B3A; /* 列表选中态 */
  --bg-hud-glass:      rgba(17, 20, 26, 0.78); /* 悬浮 HUD/PiP 克制玻璃态 */

  /* --- Borders (发丝线层级) --- */
  --border-subtle:     rgba(255, 255, 255, 0.06);
  --border-default:    rgba(255, 255, 255, 0.10);
  --border-strong:     rgba(255, 255, 255, 0.18);
  --border-focus:      rgba(6, 182, 212, 0.65);

  /* --- Typography Colors --- */
  --text-primary:      #E6E9EF; /* 主正文/标题，避免纯白刺眼 */
  --text-secondary:    #9AA4B2; /* 次要标签、描述 */
  --text-muted:        #647082; /* 单位、快捷键提示、禁用态 */
  --text-mono:         #D4DBE6; /* 实时遥测数值 */

  /* --- 3D Viewport Grid & Axes --- */
  --grid-major:        rgba(255, 255, 255, 0.12); /* 1.0m 主刻度线 */
  --grid-minor:        rgba(255, 255, 255, 0.04); /* 0.1m 副刻度线 */
  --axis-x:            #E5534B; /* 去饱和工程红 */
  --axis-y:            #3FB950; /* 去饱和工程绿 */
  --axis-z:            #539BF5; /* 去饱和工程蓝 */
  --ghost-baseline:    rgba(148, 163, 184, 0.34); /* 主线残影 Ghost 叠加色 */

  /* --- Strict Semantic Accents (严禁跨语义混用) --- */
  --sem-human:         #06B6D4; /* 人类介入 / 推偏 / 改参 / 人工接管分支 */
  --sem-human-bg:      rgba(6, 182, 212, 0.14);
  --sem-agent:         #8B5CF6; /* Agent / VLA 策略动作 / 预测轨迹 */
  --sem-agent-bg:      rgba(139, 92, 246, 0.15);
  --sem-policy-ok:     #10B981; /* 策略闭环正常 / 任务成功 / 目标达成 */
  --sem-policy-ok-bg:  rgba(16, 185, 129, 0.14);
  --sem-force:         #F59E0B; /* 接触力矢量 / 冲量施力 / 摩擦热区 */
  --sem-force-bg:      rgba(245, 158, 11, 0.14);
  --sem-alert:         #EF4444; /* 碰撞穿透 / 力矩超限 / 任务失败 */
  --sem-alert-bg:      rgba(239, 68, 68, 0.15);
  --sem-kinematics:    #3B82F6; /* 速度 / 角动量 / 质心运动轨迹 */
  --sem-com:           #FDE047; /* 质心 CoM 工程标靶高亮 */
}

[data-theme="light"] {
  /* --- Surface Hierarchy (建筑图纸 / 实验室白纸) --- */
  --bg-app:            #EEF1F5;
  --bg-viewport-top:   #F7F8FA;
  --bg-viewport-bot:   #EAECEF;
  --bg-panel:          #F9FAFB;
  --bg-panel-elevated: #FFFFFF;
  --bg-panel-hover:    #F1F3F7;
  --bg-panel-active:   #E6EBF2;
  --bg-hud-glass:      rgba(255, 255, 255, 0.84);

  /* --- Borders --- */
  --border-subtle:     rgba(15, 23, 42, 0.06);
  --border-default:    rgba(15, 23, 42, 0.11);
  --border-strong:     rgba(15, 23, 42, 0.20);
  --border-focus:      rgba(8, 145, 178, 0.65);

  /* --- Typography Colors --- */
  --text-primary:      #111827;
  --text-secondary:    #4B5563;
  --text-muted:        #8B95A5;
  --text-mono:         #0F172A;

  /* --- 3D Viewport Grid & Axes --- */
  --grid-major:        rgba(15, 23, 42, 0.13);
  --grid-minor:        rgba(15, 23, 42, 0.045);
  --axis-x:            #D93832;
  --axis-y:            #22943C;
  --axis-z:            #2563EB;
  --ghost-baseline:    rgba(71, 85, 105, 0.28);

  /* --- Strict Semantic Accents (白底加深确保 WCAG AA 对比度) --- */
  --sem-human:         #0891B2;
  --sem-human-bg:      rgba(8, 145, 178, 0.11);
  --sem-agent:         #7C3AED;
  --sem-agent-bg:      rgba(124, 58, 237, 0.10);
  --sem-policy-ok:     #059669;
  --sem-policy-ok-bg:  rgba(5, 150, 105, 0.11);
  --sem-force:         #D97706;
  --sem-force-bg:      rgba(217, 119, 6, 0.12);
  --sem-alert:         #DC2626;
  --sem-alert-bg:      rgba(220, 38, 38, 0.11);
  --sem-kinematics:    #2563EB;
  --sem-com:           #CA8A04;
}
```

### 1.3 字体体系（Typography）

| 角色 | 字体栈 | 尺寸 / 行高 / 字重 | 强制规范 |
| :--- | :--- | :--- | :--- |
| **UI 主字体** | `'Inter', -apple-system, 'PingFang SC', 'Noto Sans SC', sans-serif` | 正文 `12px / 1.45 / 400`<br>标题 `13px / 1.35 / 600` | 字距 `-0.01em`，高密度面板内避免过大字号 |
| **工程铭牌标签** | 同 UI 主字体（全大写） | `10px / 1.2 / 600` | `letter-spacing: 0.06em; text-transform: uppercase;` 用于分节标题、状态徽章 |
| **遥测等宽字体** | `'JetBrains Mono', 'IBM Plex Mono', 'SF Mono', ui-monospace, monospace` | 紧凑值 `11px`<br>主读数 `15px–18px / 600` | **必须全局开启 `font-variant-numeric: tabular-nums;`**，防止仿真 60Hz 刷新时数字横向跳动 |

### 1.4 间距、圆角与克制玻璃拟态规范

- **空间栅格（4px Base Grid）**：
  - 紧凑内边距：`4px`（徽章/图标按钮）、`8px`（树节点/微卡片）、`12px`（面板节区标准内边距）、`16px`（弹窗与独立导出页边距）。
- **圆角克制（Sharp Precision Radius）**：
  - `2px`：滑块轨道、微状态条、图例色块
  - `5px`：常规按钮、输入框、分段控件选项
  - `8px`：遥测卡片、事件 Diff 卡片、PiP 画中画窗口
  - `10px`：主浮窗（Overlay 菜单、导出设置框）
  - `999px`：仅用于状态胶囊（Policy Hz Pill、Branch Pill）与指示呼吸灯圆点
- **克制玻璃拟态（Restrained Frosted Glass）使用边界**：
  - **允许使用**：悬浮在 3D WebGL Canvas 之上的轻量 HUD——交互工具条、物理叠加开关条、上下文操作提示胶囊、Robot Camera PiP 窗口。
    - 规范：`background: var(--bg-hud-glass); backdrop-filter: blur(12px) saturate(135%); border: 1px solid var(--border-default); box-shadow: 0 8px 24px rgba(0,0,0,0.28);`
  - **禁止使用**：左右固定侧栏与底部时间轴。这些区域承载密集文本、微曲线与树形列表，必须使用不透明实体底色 `--bg-panel` + `1px solid var(--border-subtle)` 发丝线分割，确保最佳文字清晰度与 WebGL 合成帧率。

---

## 2. 核心界面信息架构与布局（Workspace Layout）

### 2.1 宏观工作区线框图（1440×900 基准）

```text
+---------------------------------------------------------------------------------------------------+
| [A] ACTUA  |  scene: tabletop_grasp  [⎇ branch/push@1.20s ▾]  | [A:Lab | B:Inspect | C:Embodied] |  1.0x 60Hz  [☀/☾]  [Export HTML] | (40px)
+----------------------+----------------------------------------------------+-----------------------+
| SCENE TREE           |  [V][G][F][O][M]        [CoM][Force][Vel][Ghost]   | LIVE TELEMETRY        |
| ▾ Articulations      |  (Floating Tool Dock)   (Physics Overlay Pills)    | +-------------------+ |
|   ● UR5e_Arm    [👁] |                                                    | | Contact Force     | |
|   └ Gripper_2F       |                                 +----------------+ | | 14.82 N   ▲+42%   | |
| ▾ Dynamic Bodies     |                                 | ● π0-fast 20Hz | | | ~~~/\_/‾‾\___     | |
|   ◆ Ceramic_Mug [👁] |             CENTRAL             | 18ms [Takeover]| | +-------------------+ |
|   ◆ Block_Obs   [👁] |         3D WEBGL VIEWPORT       +----------------+ | | EE Velocity       | |
| ▾ Sensors & Probes   |       (≥60% Viewport Area)      | [Wrist][3rd][D]| | | 0.42 m/s          | |
|   ◎ Wrist_Cam        |                                 |  Live Camera   | | | ___/‾‾‾\_____     | |
|                      |                                 |    PiP Feed    | | +-------------------+ |
+----------------------+                                 +----------------+ | EVENT STREAM & DIFF   |
| LIVE PHYSICS PARAMS  |                                                    | | [Agent] GraspInit | |
| Friction μ    [0.18] |     (Contextual HUD Pill when dragging/takeover)   | | [Human] Push +2.4N| |
| [====●---------]  ↺  |      ┌──────────────────────────────────────┐      | |   ┌─ Diff Card ─┐ | |
| Gravity g     [9.81] |      │ ⎇ Forked @1.20s · Δd=4.8cm · [Undo] │      | |   │ Drift +6.4cm│ | |
| [========●-----]     |      └──────────────────────────────────────┘      | |   │ [Send Agent]│ | |
| Restitution e [0.35] |                                                    | |   └─────────────┘ | |
| (260px, collapsible) |                                                    | (300px, collapsible)  |
+----------------------+----------------------------------------------------+-----------------------+
| [◀|][▶][|▶]  00:01.420 / 00:05.000  [1.0x ▾]  [Ghost Diff: ON]   [+ Fork] [↺ Revert to Main]      | (36px)
|---------------------------------------------------------------------------------------------------|
| main (Baseline)       ●─────────●─────────────────◆─────────────────────────────●─────────▶       |
|                                  ╲ (Human Push +2.4N)                                             |
| branch/push@1.20s                 ╰─⚡─────●═══════[Human Takeover 1.85-3.40s]═══●────▶  [Compare] | (116px)
+---------------------------------------------------------------------------------------------------+
```

### 2.2 五大核心模块规格说明

#### ① 顶部极简命令栏（Top Command Bar — `40px` 固定高度）
- **左侧**：Actua 极简几何标志 + 场景标题 + **当前分支胶囊（Active Branch Pill）**（主线显示 Slate 灰，人类扰动分支显示 Cyan 描边与分叉点时间）。
- **居中**：**A / B / C 三模式分段切换器（Segmented Mode Switcher）**，允许同一场景无缝切换视角焦点与工具组合。
- **右侧**：实时仿真状态徽章（`RT 1.0x · 60Hz` / 降速提示）、明暗主题切换、一键导出按钮（`Export HTML`）。

#### ② 中央主 3D 视口（Central 3D Viewport — `flex: 1`，面积占比始终 ≥ 60%）
- **左上悬浮工具栏（Tool Dock）**：5 个核心工具图标 + 单键快捷键提示：
  - `V` 选择与检查（Select）
  - `G` 物理拖拽 / 推偏（Move / Push）
  - `F` 拉出外力 / 冲量矢量（Force / Impulse）
  - `O` 放置扰动障碍物（Spawn Obstacle）
  - `M` 测量标尺 / 放置物理探针（Probe / Measure）
- **右上悬浮叠加层控制条（Physics Overlays）**：轻量级切换胶囊（默认一行，窄屏折叠进 `Overlays ▾`）：
  - `CoM`：质心黑白/黄黑四象限标靶 + 垂直投影到地面的支撑多边形虚线（Mode B 关键）
  - `Forces`：接触法向力与摩擦力三维矢量箭头（Amber，长度按对数或标定比例缩放，超限转 Crimson）
  - `Vel`：线速度 / 角速度矢量（Cobalt Blue）
  - `Traj`：物体运动轨迹丝带 + 策略预测轨迹（Violet 虚线）
  - `Ghost`：主线（Baseline）半透明实体残影叠加（对比扰动偏移）
- **具身模式悬浮画中画（Robot Camera PiP — 仅 Mode C 默认展开，可自由拖拽/吸附四角/折叠）**：
  - 尺寸：`264px × 186px`（可双击标题栏缩为紧凑状态胶囊，或拖拽右下角放大至 `360px`）。
  - 顶栏（`32px`）：策略状态呼吸灯（绿=运行 / 青=人类接管 / 灰=离线）+ 策略名 + `20 Hz · 18 ms` 遥测 + **`[Takeover]` 一键接管开关**。
  - 画布区：支持 Tab 快速切换 `Wrist RGB`、`3rd-Person`、`Depth`（Viridis/Turbo 工程深度伪彩）及 `Split`（腕部+第三视角双屏），可选叠加 `Action Chunk` 末端目标投影点。

#### ③ 左侧轻面板（Left Inspector Rail — 默认 `260px`，支持 `220px–340px` 拖拽与一键折叠）
- **上区：场景语义树（Scene Semantic Tree）**
  - 按物理语义分类：`Articulations`（机器人与关节树）、`Dynamic Bodies`（可动刚体/零件）、`Static / Obstacles`（桌面/障碍物）、`Sensors & Probes`（相机/力矩传感器）。
  - 每行包含：类型几何微图标 + 实体名 + 快速显隐（👁）+ 物理锁定/静态固定（🔒）。点击树节点同步在 3D 视口触发 X-Ray 轮廓高亮并聚焦其局部参数。
- **下区：快捷物理参数滑块（Live Physics Controls）**
  - 采用**工程刻度游标滑块**：左侧标签 + 右侧 `tabular-nums` 可点击编辑数值 + 偏离基准值时自动亮起 Cyan 修改指示点与 `↺` 一键复位按钮。
  - 通用环境参数：重力加速度 $g$ (`0–20 m/s²`)、时间缩放、全局阻尼。
  - 选中物体材质参数：静/动摩擦系数 $\mu$ (`0.00–1.50`)、恢复系数 $e$ (`0.00–1.00`)、质量 $m$ (`kg`)、质心偏移（Mode B）。

#### ④ 右侧可观测面板（Right Observability Rail — 默认 `300px`，可折叠）
- **上区：实时遥测微曲线（Live Telemetry Sparklines）**
  - 3–4 张紧凑堆叠卡片（单卡高度 `68px–76px`），每张卡包含：指标名、当前 `tabular-nums` 精确数值与单位、相对主线的变化百分比 Badge（对比模式下）、60fps 滚动折线图与阈值虚线。
  - **联动特性**：在底部时间轴拖动游标或 Hover 曲线时，所有卡片同步显示一条垂直游标细线（Crosshair Sync）；开启分支对比时，同图叠加 **实线（当前分支 Cyan） vs 虚线（主线 Baseline 灰）**。
- **下区：Agent & 人类联合事件流（Joint Event Stream & Intervention Diff Cards）**
  - 结构化时间事件卡，以左侧 `3px` 语义色条一眼区分来源：
    - `Violet`：Agent/策略事件（如 `Policy Ready`、`Pre-Grasp`、`Retry Triggered`）
    - `Cyan`：人类干预事件（如 `Human Push @1.20s`、`Friction μ 0.60→0.18`、`Takeover 1.85–3.40s`）
    - `Amber / Crimson`：物理里程碑与异常（如 `Slip Detected`、`Peak Contact 24.3N`、`Drop Impact`）
  - **Intervention Diff 卡片**：每当人类产生有效扰动或完成一次接管，事件流底部自动聚合一张结构化 Diff 卡，列出主线与当前分支的核心指标差（任务结果、最大受力、末端漂移距离），提供 **`[Send Diff to Agent]`**（通过 MCP/协议回传给上游 Agent）与 **`[Copy JSON]`**。

#### ⑤ 底部 Event-Sourced 分支时间轴（Bottom Branching Timeline — 默认 `152px`，可折叠至 `40px` 迷你播放栏）
- **播放与对比控制条（`36px`）**：逐帧步进 `←/→`、播放/暂停 `Space`、精确等宽时钟 `00:01.420 / 00:05.000 · Step 85`、倍速选择器（`0.1x / 0.25x / 0.5x / 1x / 2x`）、**`[Ghost Diff]` 对比开关**、`[+ Fork]` 手动打分支、`[↺ Revert]` 一键回滚。
- **Git-like 分支泳道（DAG Lanes）**：
  - 每条分支独立占一行（高 `32px`），左栏显示分支名与颜色标点，右栏为对齐时间刻度的事件轨线。
  - 分叉处用平滑二次贝塞尔曲线从父分支时间戳引出，节点采用语义微图形：
    - `●`（圆点）：自动关键帧 / 策略阶段里程碑
    - `⚡`（闪电）：人类瞬时施力 / 推偏扰动
    - `◆`（菱形）：参数滑块修改分支点
    - `▬▬▬`（青色区间带）：人类接管示教区间（Takeover Span）
    - `▲`（红色三角）：碰撞超载 / 失败事件
  - **一键对比与回滚**：Hover 任意非主线分支行时，右侧浮现 `[Compare]`（激活 3D Ghost 残影 + 双遥测曲线）与 `[Revert]`（安全切回分叉前状态，旧分支仍保留在 DAG 中以防误删）。

### 2.3 A / B / C 三模式自适应配置矩阵

| 布局模块 / 视觉状态 | Mode A：科学/物理实验台（Lab） | Mode B：结构/机构验证器（Inspect） | Mode C：具身智能测试场（Embodied） |
| :--- | :--- | :--- | :--- |
| **默认主题建议** | Dark / Light 均佳（教学推荐 Light） | Dark（凸显质心与受力矢量） | Dark（凸显 PiP 相机与策略轨迹） |
| **默认物理叠加层** | `Vel` 速度 + `Traj` 轨迹 + `Forces` | **`CoM` 质心投影** + `Forces` 接触力 + `Colliders` | `Forces` + `Traj`（含 VLA 预测轨）+ `Ghost` |
| **左侧快捷参数** | 重力 $g$、斜面倾角 $\theta$、摩擦 $\mu$、弹性 $e$ | 质量 $m$、材料密度、跌落高度、载荷系数 | 目标物摩擦 $\mu$、扰动刚度、光照/物理域随机化 |
| **右侧遥测微曲线** | 动能 $E_k$、势能 $E_p$、总机械能、速度 $v$ | 峰值冲击力 $F_{max}$、质心稳定裕度、倾覆角 | 接触力 $F_c$、末端速度 $v_{ee}$、策略延迟/任务进度 |
| **Robot Camera PiP** | 自动隐藏 | 自动隐藏 | **默认展开**（Wrist RGB / 3rd / Depth + Takeover） |
| **默认焦点工具** | `G` 拖拽 / 滑块探索 | `M` 测量探针 / `F` 载荷施力 | `G` 推偏对抗 / `F` 瞬时冲量 / `T` 接管 |

---

## 3. 人机实时介入交互设计（Human-in-the-Loop UX）

为保证“零学习成本 + 零穿模破坏 + 完整可回溯”，以下定义 4 种最高频人机交互的精确手势、快捷键、视觉反馈与 Event-Sourced 状态流转。

### 状态流转总览（Human-in-the-Loop State Machine）

```mermaid
stateDiagram-v2
    [*] --> BaselineRunning : 启动仿真 / Policy Running
    BaselineRunning --> PerturbDragging : 拖拽物体 (G) / 推偏
    BaselineRunning --> ForceVectorPull : 拉出外力箭头 (F / Alt+Drag)
    BaselineRunning --> ParamScrubbing : 拖动左侧物理滑块
    BaselineRunning --> HumanTakeover : 一键接管 (T / Takeover按钮)

    PerturbDragging --> BranchedRunning : 松手固化事件 · 自动 Fork 分支
    ForceVectorPull --> BranchedRunning : 松手施加冲量 · 记录 ⚡ 节点
    ParamScrubbing --> BranchedRunning : 松手防抖合入 · 记录 ◆ 节点

    HumanTakeover --> HandoverSmoothing : 交还策略 (Shift+T / Hand Back)
    HandoverSmoothing --> BranchedRunning : 150ms 平滑交还 · 生成 Diff 卡

    BranchedRunning --> BaselineRunning : 一键回滚 (Revert to Main)
    BranchedRunning --> DiffExported : 点击 Send Diff to Agent
```

### 交互 1：拖拽移动物体 / 推偏目标物（Direct Push & Perturbation）
- **触发手势与快捷键**：
  - 切换 `G` 工具后左键拖拽任意动态刚体；或在 `V` 选择态下直接拖拽已选中物体。
  - **轴向约束**：默认沿当前支撑面（地面/桌面 XZ 平面）滑动，避免物体意外飘向空中；按住 `Shift` 切换垂直 Y 轴抬起；按 `X / Y / Z` 键锁定单轴精准位移。
- **双物理语义（核心差异化）**：
  - **仿真暂停时**：执行**运动学摆位（Kinematic Place）**，并实时做碰撞轮廓检测（若穿模，轮廓由 Cyan 转为 Crimson 警示）。
  - **仿真运行时**：执行**虚拟弹簧阻尼牵引（Virtual Spring-Damper Tug）**——鼠标光标与物体抓取点之间渲染一条青色虚线弹性牵引绳，按真实物理摩擦与惯性把物体“推偏”，绝不破坏物理一致性。
- **视觉反馈与时间轴行为**：
  - Hover：物体出现 `1.5px` Cyan 轮廓高亮。
  - 拖动开始：若处于 `main` 分支，立即在当前时间戳 `t` 自动派生分支（如 `branch/push-mug@1.20s`），原位置保留半透明主线 Ghost 轮廓，并在两者间拉出位移标尺 `Δd = 4.8 cm`。
  - 松手：牵引绳收回，事件流记录 `Human Push (Ceramic_Mug, Δd=4.8cm, Peak 3.1N)`。

### 交互 2：拉出外力 / 冲量矢量箭头施加瞬时扰动（Force / Impulse Pull）
- **触发手势与快捷键**：
  - 切换 `F` 工具，或**任意模式下按住 `Alt + 左键`**点击物体表面受力点并向外拖拽拉出矢量箭头。
  - 拖拽中按 `Tab` 可在 **瞬时冲量（Impulse, `N·s`，默认）** 与 **持续外力（Sustained Force, `N`）** 之间切换；按 `Esc` 或右键取消施力。
- **视觉反馈**：
  - 受力接触点锁定一个双环靶心；
  - 从接触点沿拖拽方向拉出三维实体箭头，**长度与粗细随力度动态映射**，颜色随阈值由 Amber（轻扰动）平滑过渡至 Crimson（强冲击/可能倾倒）；
  - 箭头末端跟随微玻璃浮窗显示实时精确参数：`J = 3.60 N·s | θ = 24° | (-3.28, 0.00, 1.48)`；
  - 松手释放：接触点激发一圈克制的 3D 环形脉冲波纹（`450ms` 淡出），时间轴在当前时间戳打下青色闪电节点 `⚡` 并支持点击回放该次冲量矢量。

### 交互 3：实时拖动材质 / 环境滑块并自动打分支点（Live Param Scrub & Auto-Branch）
- **触发手势与快捷键**：
  - 拖动左侧 `Live Physics Params` 滑块，或双击数值键入精确值；按住 `Shift` 拖动滑块进入 `0.1x` 微调精度。
- **防分支爆炸机制（Transaction Debouncing）**：
  - `pointerdown` 时检查当前是否已在当前时间戳的未闭合参数分支上；若处于主线或历史中间帧，则在当前时间 `t0` 开启**单条参数事务分支**（如 `branch/friction@0.85s`）。
  - 连续拖拽过程中实时重算/热更新物理参数，但**不重复创建新分支**；`pointerup` 后（或停顿 `600ms`）将最终起止值合并固化为单个菱形事件节点 `◆ Friction μ: 0.60 → 0.18`。
- **视觉反馈**：
  - 被修改的参数滑块激活轨变 Cyan，标题右侧亮起青色圆点 + `↺` 单独重置按钮；
  - 3D 视口内所有受该参数影响的实体边缘同步闪过一次 `350ms` 微弱青色高光（让用户一眼确认“改的是桌面摩擦还是物体摩擦”）；
  - 底部浮现轻提示条：`⎇ Branched @0.85s · Friction μ → 0.18 [Compare vs main] [Undo]`（3 秒无操作自动淡出）。

### 交互 4：具身策略运行中一键“暂停并人工接管（Takeover）”与“交还策略 / 生成 Diff”
- **触发手势与快捷键**：
  - 全局快捷键 **`T`**，或点击 Robot Camera PiP 顶栏 / 视口右上角的 **`[Takeover]`** 按钮；亦可在策略运行中按 `Space` 暂停后直接抓取机器人末端 6-DoF IK 交互球自动进入接管态。
- **接管态（Human Takeover Active）全局视觉语言**：
  - **视口外框安全提示**：3D 视口四边亮起克制的 `2px` Cyan 内边框（微弱呼吸光效），绝不遮挡画面中心，但让操作者在任何视角下都绝不会混淆“当前是 AI 在动还是人在控”。
  - **顶部悬浮接管条**：`● HUMAN TAKEOVER ACTIVE · Recording Demo · 00:01.85 → 00:02.94 | [Gripper: Open 68%] [Hand Back to Policy (Shift+T)]`。
  - **策略影子预览（Shadow Policy）**：外部 VLA/RL 策略自动切换为 `Standby / Shadow`（PiP 徽章由绿转青：`Policy Paused · Human Control`），可选保留紫色半透明虚线展示“策略原本打算怎么走”，方便人类对比纠偏。
  - **轻量 3D 示教操控**：
    - 机器人末端执行器出现极简 **6-DoF IK 拖拽环（平移 + 旋转）**；
    - 键盘 `W/A/S/D` 水平微调、`Q/E` 升降、鼠标滚轮或 `[` / `]` 控制夹爪连续开合。
- **交还策略与生成 Diff 给 Agent**：
  - 按 `Shift + T` 或点击 **`[Hand Back to Policy]`**：执行 `150ms` 末端速度平滑衰减后无缝交还控制权给外部策略，策略基于人类示范后的新位姿继续完成后续任务。
  - 时间轴自动闭合青色接管区间带 `▬▬ Takeover (1.85s–3.40s) ▬▬`，右侧事件流立即生成 **Takeover & Intervention Diff 卡片**，汇总：
    - 接管时段与总时长
    - 末端最大纠偏距离 `ΔEE`、夹爪开合事件
    - 交还后策略结果对比（例如：`Main: Grasp Failed (Slip) → Branch: Grasp Succeeded`）
  - 一键操作按钮：**`[Send Diff to Agent]`**（发送结构化 JSON 供 Agent 自动反思、调参或加入微调数据集）与 **`[Save Demo]`**。

### 快捷键速查表（Keyboard Reference）

| 快捷键 | 功能 | 快捷键 | 功能 |
| :--- | :--- | :--- | :--- |
| `Space` | 播放 / 暂停仿真 | `V` / `G` / `F` / `O` / `M` | 切换选择 / 拖拽 / 施力 / 障碍 / 探针 |
| `←` / `→` | 单步后退 / 前进（1 Physics Step） | `Alt + Drag` | 任意模式下快速拉出冲量矢量 |
| `T` / `Shift+T` | 一键人工接管 / 交还策略 | `X` / `Y` / `Z` | 拖拽时锁定对应世界坐标轴 |
| `C` | 开启/关闭主线 Ghost 残影对比 | `[` / `]` | 接管态控制夹爪闭合 / 张开 |
| `R` | 重置 3D 视角到默认取景 | `⌘/Ctrl + Z` | 撤销上次扰动并回退分支节点 |

---

## 4. 独立导出模式（Exported Standalone HTML Viewer）

当用户通过 MCP `export` 指令将某次实验或对抗测试打包为**单文件交互式 `.html`**（内嵌压缩的 Event-Sourced 帧数据与分支轨迹，零后端依赖）分享给合作者、审稿人或学生时，UI 自动切换为 **Standalone Viewer 极简形态**。

### 4.1 裁剪原则：Zero-Chrome First, Progressive Disclosure
- **彻底移除**：左侧语义树编辑栏、右侧完整事件编辑面板、交互施力/拖拽写工具、Agent 连接与 Takeover 写控制、导出设置菜单。
- **核心保留（画面占比 ≥ 88% 归属 3D 视口）**：
  1. **左上悬浮精简铭牌（Title Pill）**：实验标题 + 简短副标题（如 `Tabletop Grasp · Adversarial Push @1.20s`）+ 极轻 `Actua` 标识。
  2. **右上极简视角与主题胶囊**：相机预设下拉（`Persp / Top / Front / Follow`）、物理叠加开关（`Forces / CoM / Ghost`）、明/暗主题切换、全屏按钮。
  3. **底部悬浮精简播放与分支切换坞（Compact Floating Scrubber, `56px` 高，居中最大宽 `760px`）**：
     - 播放/暂停、进度条与精确时间读数、倍速切换；
     - **一键分支对比分段器**：若导出文件包含主线与扰动分支，直接在播放条上方/左侧提供直观切换按钮：`[Main Baseline]` | `[Perturbed Branch]` | `[Overlay Diff]`，审阅者零门槛秒懂前后差异。
  4. **按需展开迷你抽屉（Collapsible Inspector Card，默认收起或仅展示作者勾选的重点）**：
     - **科研/教学导出（Mode A/B）**：可附带 1–3 个作者白名单参数滑块（在浏览器端轻量重算）+ 1 张核心能量/受力微曲线。
     - **具身评审导出（Mode C）**：保留右下角只读版 `Robot Camera PiP`（隐藏接管按钮，仅展示策略视角的同步回放）+ 可折叠的 `Intervention Diff 摘要卡`。

### 4.2 独立导出模式线框示意

```text
+---------------------------------------------------------------------------------------------------+
|  ┌──────────────────────────────────┐                          ┌───────────────────────────────┐  |
|  │ [A] Tabletop Grasp Perturbation  │                          │ [Ghost] [Forces] [☀/☾] [⛶]   │  |
|  │     Actua Interactive Replay     │                          └───────────────────────────────┘  |
|  └──────────────────────────────────┘                                                             |
|                                                                                                   |
|                                                                       ┌────────────────────────┐  |
|                                                                       │ Wrist RGB · 20Hz (RO)  │  |
|                              FULL-BLEED 3D VIEWPORT                   │   [Synced Camera PiP]  │  |
|                          (Orbit / Zoom / Click to Inspect)            └────────────────────────┘  |
|                                                                       ┌────────────────────────┐  |
|                                                                       │ ▸ Telemetry & Diff (1) │  |
|                                                                       └────────────────────────┘  |
|                                                                                                   |
|             ┌───────────────────────────────────────────────────────────────────────┐             |
|             │ [Main] [● Push @1.20s] [Ghost Diff] │ [▶] ───●─────────── 01.42 / 05.00│             |
|             └───────────────────────────────────────────────────────────────────────┘             |
+---------------------------------------------------------------------------------------------------+
```

---

## 5. 前端落地（SimWeb）实现建议与组件契约

1. **CSS Token 驱动主题**：所有 UI 组件严禁硬编码颜色，严格消费第 1.2 节 CSS Variables；Three.js / WebGPU 场景管理器监听 `data-theme` 变更事件，同步刷新网格、背景渐变与材质环境光参数。
2. **Event-Sourced 数据结构对接**：
   - 时间轴组件仅消费不可变的 `TimelineDAG { branches: Branch[], events: SimEvent[], activeBranchId, compareBranchId, currentTime }`，确保 UI 状态与仿真引擎快照严格单向数据流。
   - 任何人类干预（`DRAG_IMPULSE`, `APPLY_FORCE`, `PARAM_PATCH`, `HUMAN_TAKEOVER`）均以结构化事件写入当前分支并触发右侧 Diff 计算。
3. **性能优化红线**：
   - 遥测微曲线（Sparklines）使用轻量 `<canvas>` 或预分配环形缓冲区 SVG Path，**严禁在 60Hz 下触发全面板 React 重渲染**；数字读数节流至 `15–20Hz` 更新 DOM 文本节点。
   - 3D 视口内悬浮 HUD 与 PiP 窗口开启独立合成层（`will-change: transform`），避免拖动 PiP 时触发 WebGL Canvas 回流重绘。
4. **视觉评审与交互原型参考**：
   - 请直接在现代浏览器打开配套概念原型 [`actua-viewport-concept.html`](/home/ubuntu/.orca/bots/simdesigner/docs/phase0/actua-viewport-concept.html)，体验完整的明/暗主题、A/B/C 三模式布局切换、3D 视口实时拖拽推偏/拉出冲量矢量/人工接管、Git 分支时间轴回滚对比以及 Exported Standalone HTML Viewer 导出形态。
