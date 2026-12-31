import {
  DEFAULT_HANDOFF_BLEND_MS,
  PoseFrameMsg,
  RigidBodyPose,
  SceneId,
  StudioMode,
  Vec3,
  mapControlStateToVisualCue,
} from '../protocol/types';
import { ActuaWsClient, WsClientSnapshot } from '../protocol/wsClient';
import { OfflineReplayEngine } from '../sim/replayEngine';
import { SCENE_LIST, getSceneById, getSceneForMode } from '../sim/scenes';
import { EntityGroupName, SceneDefinition, SimFrame } from '../sim/types';
import { renderSparkline } from '../telemetry/sparklines';
import { TimelineDAGStore } from '../timeline/dagStore';
import { clientXToTimelineTime, renderTimelineDAGCanvas } from '../timeline/timelineCanvas';
import { downloadHtmlSnapshot, generateStandaloneHtmlSnapshot } from '../viewer/exporter';
import { ParsedViewerConfig, buildViewerShareUrl } from '../viewer/viewerMode';
import { PipCameraView, renderRobotCameraPiP } from '../viewport/cameraPip';
import {
  CameraPreset,
  PhysicsOverlayFlags,
  ThreeViewport,
  ViewportTool,
} from '../viewport/threeViewport';
import { ThemeManager } from './theme';

const MODE_DEFAULT_OVERLAYS: Record<StudioMode, PhysicsOverlayFlags> = {
  A: { com: false, forces: true, vel: true, traj: true, ghost: true },
  B: { com: true, forces: true, vel: false, traj: false, ghost: true },
  C: { com: false, forces: true, vel: false, traj: true, ghost: true },
};

const MODE_DEFAULT_TOOL: Record<StudioMode, ViewportTool> = {
  A: 'push',
  B: 'probe',
  C: 'push',
};

function formatClock(t_s: number): string {
  const safe = Math.max(0, t_s);
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  const ms = Math.floor((safe - Math.floor(safe)) * 1000);
  return `${String(mins).padStart(2, '0')}:${String(secs).padStart(2, '0')}.${String(ms).padStart(3, '0')}`;
}

function escapeHtml(raw: string): string {
  return raw
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

/**
 * Main Actua Studio Application Controller.
 * Orchestrates ThreeViewport, TimelineDAGStore, OfflineReplayEngine,
 * ActuaWsClient (dual data sources + 200ms handoff blending), Telemetry Sparklines,
 * Standalone Viewer Mode, and Theme persistence.
 */
export class StudioController {
  private root: HTMLElement;
  private themeManager: ThemeManager;
  private replayEngine = new OfflineReplayEngine();
  private wsClient: ActuaWsClient;
  private dagStore: TimelineDAGStore;
  private viewport!: ThreeViewport;

  private currentScene: SceneDefinition;
  private currentMode: StudioMode;
  private viewMode: 'workspace' | 'export';
  private playing = true;
  private speed = 1.0;
  private tool: ViewportTool = 'push';
  private overlays: PhysicsOverlayFlags;
  private selectedEntityId: string;
  private hiddenEntities = new Set<string>();
  private pipCam: PipCameraView = 'wrist';
  private takeoverStartS: number | null = null;
  private takeoverElapsedS = 0;
  private hoverSparkTimeS: number | null = null;
  private livePoseFrame: PoseFrameMsg | null = null;

  private rafId: number | null = null;
  private lastLoopMs = 0;
  private fpsAccum = 0;
  private fpsFrames = 0;
  private displayedFps = 60;
  private telemetryTick = 0;
  private scrubbing = false;
  private toastTimer: ReturnType<typeof setTimeout> | null = null;

  constructor(root: HTMLElement, config: ParsedViewerConfig) {
    this.root = root;
    this.themeManager = new ThemeManager(config.theme ?? undefined);

    this.currentScene = config.sceneId
      ? getSceneById(config.sceneId)
      : config.mode
        ? getSceneForMode(config.mode)
        : getSceneById('scene_a_inclined_plane');
    this.currentMode = config.mode ?? this.currentScene.mode;
    this.viewMode = config.isStandalone ? 'export' : 'workspace';
    this.overlays = { ...MODE_DEFAULT_OVERLAYS[this.currentMode] };
    if (config.ghost !== null) this.overlays.ghost = config.ghost;
    this.tool = MODE_DEFAULT_TOOL[this.currentMode];
    this.selectedEntityId = this.currentScene.defaultSelectedEntity;

    this.dagStore = new TimelineDAGStore(this.currentScene);
    if (config.branchId) {
      this.dagStore.selectBranch(config.branchId);
    }

    this.wsClient = new ActuaWsClient({
      url: config.wsUrl ?? 'ws://127.0.0.1:7310/ws/studio',
    });

    this.renderShellMarkup();
    this.applyDocumentAttributes();
    this.initViewport();
    this.bindEvents();
    this.setupWsListeners();

    if (config.wsUrl) {
      this.wsClient.connect(config.wsUrl);
    }

    this.syncAllStaticUi();
    this.startLoop();
  }

  private q<T extends HTMLElement>(selector: string): T {
    const el = this.root.querySelector(selector);
    if (!el) throw new Error(`Missing required Studio DOM element: ${selector}`);
    return el as T;
  }

  private renderShellMarkup(): void {
    const sceneOptions = SCENE_LIST.map(
      (s) =>
        `<option value="${s.id}" ${s.id === this.currentScene.id ? 'selected' : ''}>${s.mode} · ${s.filename}</option>`
    ).join('');

    this.root.innerHTML = `
      <div class="app-shell">
        <header class="topbar">
          <div class="topbar-left">
            <div class="brand">
              <div class="brand-mark">
                <svg width="12" height="12" viewBox="0 0 14 14" fill="none" aria-hidden="true">
                  <path d="M7 1.5L12.5 11.5H1.5L7 1.5Z" stroke="var(--sem-human)" stroke-width="1.4"/>
                  <circle cx="7" cy="8.2" r="1.5" fill="var(--text-primary)"/>
                </svg>
              </div>
              <span>ACTUA</span>
            </div>
            <div class="divider-v"></div>
            <select class="scene-select" id="sceneSelect" aria-label="Scene Selector">${sceneOptions}</select>
            <button class="branch-pill human" id="activeBranchPill" title="Active Event-Sourced Branch">
              <span class="branch-dot"></span>
              <span id="activeBranchText">branch</span>
            </button>
          </div>

          <div class="topbar-center">
            <div class="segmented" role="tablist" aria-label="Studio Mode">
              <button class="seg-btn" data-set-mode="A"><span class="seg-code">A</span> Lab</button>
              <button class="seg-btn" data-set-mode="B"><span class="seg-code">B</span> Inspect</button>
              <button class="seg-btn" data-set-mode="C"><span class="seg-code">C</span> Embodied</button>
            </div>
          </div>

          <div class="topbar-right">
            <div class="rt-badge mono" title="Simulation speed & live viewport FPS">
              <span class="pulse-dot" id="rtDot"></span>
              <span id="rtLabel">1.0x · 60 Hz</span>
            </div>
            <button class="authority-badge preview mono" id="btnAuthority" title="Data source & 200ms authority handoff">
              <span class="pulse-dot cyan" id="authDot"></span>
              <span id="authLabel">Preview · Offline</span>
            </button>
            <button class="btn-subtle" id="btnToggleTheme" title="Toggle Dark / Light theme">☾ Dark</button>
            <button class="btn-subtle" id="btnResetCam" title="Reset 3D camera (R)">⟲</button>
            <button class="btn-subtle" id="btnViewerPreview" title="Zero-Chrome Standalone Viewer preview">Viewer</button>
            <button class="btn-accent" id="btnExportHtml" title="Download self-contained interactive HTML replay">↗ Export HTML</button>
          </div>
        </header>

        <div class="workspace-body">
          <aside class="left-rail" id="leftRail">
            <div class="panel-section grow">
              <div class="section-header">
                <span class="micro-label">Scene Semantic Tree</span>
                <div style="display:flex;align-items:center;gap:6px;">
                  <span class="mono" style="font-size:10px;color:var(--text-muted);" id="entityCount">0 entities</span>
                  <button class="icon-btn-xs" id="btnCollapseLeft" title="Collapse left rail">‹</button>
                </div>
              </div>
              <div class="scroll-area" id="sceneTreeContainer"></div>
            </div>

            <div class="panel-section">
              <div class="section-header">
                <span class="micro-label">Live Physics Params</span>
                <button class="btn-subtle" style="height:20px;padding:0 6px;font-size:10px;" id="btnResetAllParams">↺ Reset</button>
              </div>
              <div class="param-list" id="paramList"></div>
            </div>
          </aside>

          <main class="viewport-wrap" id="viewportWrap" data-control-state="POLICY_AUTONOMOUS">
            <div class="viewport-canvas-host" id="viewportCanvasHost"></div>
            <div class="impulse-hud hud-glass" id="impulseHud"></div>

            <div class="tool-dock hud-glass" role="toolbar" aria-label="Viewport Tools">
              <button class="tool-btn" data-tool="select" title="Select / Inspect (V)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M3 2L13 8.2L8.4 9.2L6.8 13.8L3 2Z" stroke="currentColor" stroke-width="1.4" stroke-linejoin="round"/></svg>
                <span class="tool-key">V</span>
              </button>
              <button class="tool-btn" data-tool="push" title="Drag / Perturb Dynamic Body (G)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M8 2V14M2 8H14M8 2L6 4M8 2L10 4M8 14L6 12M8 14L10 12M2 8L4 6M2 8L4 10M14 8L12 6M14 8L12 10" stroke="currentColor" stroke-width="1.3" stroke-linecap="round"/></svg>
                <span class="tool-key">G</span>
              </button>
              <button class="tool-btn" data-tool="force" title="Pull Force / Impulse Vector (F or Alt+Drag)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M3 13L12.5 3.5M12.5 3.5H7.5M12.5 3.5V8.5" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/><circle cx="3.2" cy="12.8" r="1.6" fill="currentColor"/></svg>
                <span class="tool-key">F</span>
              </button>
              <button class="tool-btn" data-tool="obstacle" title="Toggle Secondary / Obstacle Body (O)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M8 2L13.5 5V11L8 14L2.5 11V5L8 2Z" stroke="currentColor" stroke-width="1.3"/><path d="M8 8L13.5 5M8 8L2.5 5M8 8V14" stroke="currentColor" stroke-width="1.2"/></svg>
                <span class="tool-key">O</span>
              </button>
              <button class="tool-btn" data-tool="probe" title="Physics Probe Readout (M)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><circle cx="8" cy="8" r="5" stroke="currentColor" stroke-width="1.3"/><path d="M8 1V4M8 12V15M1 8H4M12 8H15" stroke="currentColor" stroke-width="1.3"/></svg>
                <span class="tool-key">M</span>
              </button>
            </div>

            <div class="overlay-bar hud-glass">
              <button class="ov-pill" data-ov="com"><span class="ov-swatch" style="background:var(--sem-com)"></span>CoM</button>
              <button class="ov-pill" data-ov="forces"><span class="ov-swatch" style="background:var(--sem-force)"></span>Forces</button>
              <button class="ov-pill" data-ov="vel"><span class="ov-swatch" style="background:var(--sem-kinematics)"></span>Vel</button>
              <button class="ov-pill" data-ov="traj"><span class="ov-swatch" style="background:var(--sem-agent)"></span>Traj</button>
              <button class="ov-pill" data-ov="ghost"><span class="ov-swatch" style="background:var(--sem-human)"></span>Ghost</button>
            </div>

            <div class="takeover-banner" id="takeoverBanner">
              <span class="takeover-dot"></span>
              <span style="font-weight:600;font-size:11px;" id="takeoverBannerTitle">HUMAN TAKEOVER ACTIVE</span>
              <span class="mono" style="font-size:11px;opacity:0.88;" id="takeoverBannerTimer">0.00s</span>
              <button class="handback-btn" id="btnHandBack">Hand Back (Shift+T · 200ms)</button>
            </div>

            <div class="context-pill hud-glass" id="contextPill">
              <span style="color:var(--sem-human);font-weight:600;" id="contextLabel">HINT</span>
              <span id="contextText">Drag dynamic bodies to perturb &amp; fork · Hold Alt+Drag or press F for impulse vector · Orbit on background</span>
            </div>

            <div class="viewport-hint" id="viewportHint">PERSP · GRID 0.1m / 1.0m</div>

            <div class="pip-window hud-glass" id="pipWindow">
              <div class="pip-header" id="pipDragHandle">
                <div class="pip-status">
                  <span class="pip-status-dot"></span>
                  <span>π0-fast</span>
                  <span class="pip-metrics" id="pipPolicyHz">20Hz · 18ms</span>
                </div>
                <div class="pip-actions">
                  <button class="takeover-mini-btn" id="btnPipTakeover" title="Human Takeover (T)">Takeover</button>
                  <button class="icon-btn-xs" id="btnPipCollapse" title="Collapse PiP">▾</button>
                </div>
              </div>
              <div class="pip-body">
                <div class="pip-tabs">
                  <button class="pip-tab active" data-pip-cam="wrist">Wrist RGB</button>
                  <button class="pip-tab" data-pip-cam="third">3rd View</button>
                  <button class="pip-tab" data-pip-cam="depth">Depth</button>
                </div>
                <div class="pip-canvas-wrap">
                  <canvas id="pipCanvas" width="264" height="132"></canvas>
                  <div class="pip-overlay-tag" id="pipCamTag">CAM_WRIST · 224×224 · ACTION CHUNK ON</div>
                </div>
              </div>
            </div>

            <!-- STANDALONE VIEWER CHROME (Zero-Chrome First, >= 88% viewport) -->
            <div class="export-title-badge hud-glass export-only">
              <div class="brand-mark">
                <svg width="12" height="12" viewBox="0 0 14 14" fill="none" aria-hidden="true">
                  <path d="M7 1.5L12.5 11.5H1.5L7 1.5Z" stroke="var(--sem-human)" stroke-width="1.4"/>
                  <circle cx="7" cy="8.2" r="1.5" fill="var(--text-primary)"/>
                </svg>
              </div>
              <div>
                <div style="font-weight:600;font-size:12.5px;" id="exportTitleText">Actua Interactive Replay</div>
                <div style="font-size:10.5px;color:var(--text-secondary);" id="exportSubtitleText">Standalone Read-Only Viewer</div>
              </div>
            </div>

            <div class="export-top-controls hud-glass export-only">
              <select class="speed-select" id="expCamPreset" aria-label="Camera preset">
                <option value="persp">Persp</option>
                <option value="top">Top</option>
                <option value="front">Front</option>
              </select>
              <button class="ov-pill" data-ov-sync="com"><span class="ov-swatch" style="background:var(--sem-com)"></span>CoM</button>
              <button class="ov-pill" data-ov-sync="forces"><span class="ov-swatch" style="background:var(--sem-force)"></span>Forces</button>
              <button class="ov-pill" data-ov-sync="ghost"><span class="ov-swatch" style="background:var(--sem-human)"></span>Ghost</button>
              <button class="btn-subtle" id="btnExportTheme" title="Toggle theme">☾</button>
              <button class="btn-subtle" id="btnShareViewerUrl" title="Copy Standalone Viewer URL">🔗</button>
              <button class="btn-accent" id="btnExitExport">✕ Workspace</button>
            </div>

            <div class="export-drawer hud-glass export-only" id="exportDrawer">
              <div style="display:flex;justify-content:space-between;align-items:center;">
                <span class="micro-label">Diff Summary</span>
                <button class="icon-btn-xs" id="btnToggleExportDrawer" title="Toggle summary">▾</button>
              </div>
              <div class="export-drawer-body" style="display:flex;flex-direction:column;gap:7px;">
                <div class="diff-grid">
                  <div class="diff-stat">
                    <div class="diff-stat-label">Max ΔPos</div>
                    <div class="diff-stat-val" style="color:var(--sem-human);" id="expDrift">+0.0 cm</div>
                  </div>
                  <div class="diff-stat">
                    <div class="diff-stat-label">Peak Force</div>
                    <div class="diff-stat-val" style="color:var(--sem-force);" id="expForce">0.0 N</div>
                  </div>
                </div>
                <div style="font-size:10.5px;color:var(--text-secondary);" id="expDiffSummary">
                  Read-only viewer: orbit 3D viewport, scrub playback, and toggle Main / Perturbed / Ghost comparison.
                </div>
              </div>
            </div>

            <div class="export-scrubber hud-glass export-only">
              <div class="export-scrubber-top">
                <div class="segmented">
                  <button class="seg-btn" id="expBranchMain">Main</button>
                  <button class="seg-btn active" id="expBranchPerturb">Perturbed</button>
                  <button class="seg-btn active" id="expToggleGhost">Ghost</button>
                </div>
                <span class="mono" style="font-size:11px;color:var(--text-mono);" id="expClock">00:00.000 / 00:05.000</span>
              </div>
              <div class="export-scrubber-bar">
                <button class="play-btn primary" id="expPlayBtn">⏸</button>
                <div class="export-progress-track" id="expProgressTrack">
                  <div class="export-progress-fill" id="expProgressFill"></div>
                </div>
              </div>
            </div>
          </main>

          <aside class="right-rail" id="rightRail">
            <div class="panel-section">
              <div class="section-header">
                <span class="micro-label">Live Telemetry</span>
                <div style="display:flex;align-items:center;gap:6px;">
                  <span class="mono" style="font-size:9.5px;color:var(--text-muted);">SOLID: ACTIVE · DASH: BASE</span>
                  <button class="icon-btn-xs" id="btnCollapseRight" title="Collapse right rail">›</button>
                </div>
              </div>
              <div class="telemetry-grid">
                <div class="spark-card">
                  <div class="spark-head">
                    <span class="spark-title"><span class="ov-swatch" id="m1Dot"></span><span id="m1Name">Contact Force</span></span>
                    <div class="spark-val-wrap">
                      <span class="spark-val" id="m1Val">0.0</span>
                      <span class="spark-unit" id="m1Unit">N</span>
                      <span class="spark-delta up" id="m1Delta">+0%</span>
                    </div>
                  </div>
                  <canvas class="spark-canvas" id="spark1" width="264" height="30"></canvas>
                </div>

                <div class="spark-card">
                  <div class="spark-head">
                    <span class="spark-title"><span class="ov-swatch" id="m2Dot"></span><span id="m2Name">Velocity</span></span>
                    <div class="spark-val-wrap">
                      <span class="spark-val" id="m2Val">0.00</span>
                      <span class="spark-unit" id="m2Unit">m/s</span>
                    </div>
                  </div>
                  <canvas class="spark-canvas" id="spark2" width="264" height="30"></canvas>
                </div>

                <div class="spark-card">
                  <div class="spark-head">
                    <span class="spark-title"><span class="ov-swatch" id="m3Dot"></span><span id="m3Name">Energy</span></span>
                    <div class="spark-val-wrap">
                      <span class="spark-val" id="m3Val">0.00</span>
                      <span class="spark-unit" id="m3Unit">J</span>
                      <span class="spark-delta ok" id="m3Delta">OK</span>
                    </div>
                  </div>
                  <canvas class="spark-canvas" id="spark3" width="264" height="30"></canvas>
                </div>
              </div>
            </div>

            <div class="panel-section grow">
              <div class="section-header">
                <span class="micro-label">Events &amp; Intervention Diff</span>
                <span class="mono" style="font-size:10px;color:var(--sem-human);" id="eventBadge">DIFF READY</span>
              </div>
              <div class="scroll-area">
                <div class="event-list" id="eventList"></div>
              </div>
            </div>
          </aside>
        </div>

        <footer class="timeline-dock" id="timelineDock">
          <div class="timeline-controls">
            <div class="tl-left">
              <button class="play-btn" id="btnStepBack" title="Step back (←)">◀|</button>
              <button class="play-btn primary" id="btnPlayPause" title="Play / Pause (Space)">⏸</button>
              <button class="play-btn" id="btnStepFwd" title="Step forward (→)">|▶</button>
              <div class="clock-readout" id="clockReadout">
                00:00.900 <span class="clock-sub">/ 00:05.000 · Step 108</span>
              </div>
            </div>

            <div class="tl-center">
              <select class="speed-select" id="speedSelect" aria-label="Playback Speed">
                <option value="0.1">0.10x</option>
                <option value="0.25">0.25x</option>
                <option value="0.5">0.50x</option>
                <option value="1" selected>1.00x</option>
                <option value="2">2.00x</option>
              </select>
              <button class="btn-subtle active-human" id="btnGhostToggle">◉ Ghost Diff: ON</button>
            </div>

            <div class="tl-right">
              <button class="btn-subtle" id="btnForkNow" title="Fork a new branch at playhead">⎇ Fork</button>
              <button class="btn-subtle" id="btnRevertMain" title="Switch back to main baseline">↺ Revert Main</button>
              <button class="icon-btn-xs" id="btnCollapseTimeline" title="Collapse/expand DAG lanes">▾</button>
            </div>
          </div>

          <div class="timeline-dag-wrap">
            <div class="branch-labels" id="branchLabels"></div>
            <div class="tracks-canvas-area" id="timelineTrackArea">
              <canvas id="timelineCanvas"></canvas>
            </div>
          </div>
        </footer>
      </div>

      <!-- Live WebSocket Data Source Popover -->
      <div class="ws-popover hud-glass" id="wsPopover">
        <div style="display:flex;justify-content:space-between;align-items:center;">
          <span class="micro-label">Data Source &amp; Authority</span>
          <button class="icon-btn-xs" id="btnCloseWsPopover">✕</button>
        </div>
        <div class="ws-status-row">
          <span>Status</span>
          <span class="mono" id="wsStatusText">offline_demo (Preview)</span>
        </div>
        <div class="ws-status-row">
          <span>Authority</span>
          <span class="mono" id="wsAuthorityText">preview · browser</span>
        </div>
        <input class="ws-input" id="wsUrlInput" type="text" value="ws://127.0.0.1:7310/ws/studio" aria-label="WebSocket URL" />
        <div class="ws-actions">
          <button class="btn-accent" style="flex:1;justify-content:center;" id="btnWsConnect">Connect Live WS</button>
          <button class="btn-subtle" style="flex:1;justify-content:center;" id="btnWsOffline">Offline Demo</button>
        </div>
        <button class="btn-subtle" style="width:100%;justify-content:center;" id="btnSimulateHandoff">
          ⇄ Preview 200ms Native Handoff Blend
        </button>
      </div>

      <div class="toast hud-glass" id="toast"></div>
    `;
  }

  private applyDocumentAttributes(): void {
    document.documentElement.dataset.mode = this.currentMode;
    document.documentElement.dataset.view = this.viewMode;
  }

  private initViewport(): void {
    const host = this.q<HTMLElement>('#viewportCanvasHost');
    const impulseHud = this.q<HTMLElement>('#impulseHud');
    this.viewport = new ThreeViewport(host, impulseHud, {
      onSelectEntity: (entityId) => {
        this.selectedEntityId = entityId;
        this.renderSceneTree();
        this.updateProbeHint();
      },
      onDragPerturb: (entityId, deltaPos) => {
        const distCm = (Math.hypot(deltaPos[0], deltaPos[1], deltaPos[2]) * 100).toFixed(1);
        const branch = this.dagStore.recordPerturbation({
          kind: 'drag_perturb',
          entity: entityId,
          deltaPos,
          title: `Displaced ${entityId} (Δd = ${distCm} cm)`,
          description: `Virtual spring-damper perturbation committed to branch.`,
        });
        this.wsClient.sendIntervention({
          action: 'drag_perturb',
          branch: branch.id,
          at_step: this.dagStore.getCurrentStep(),
          entity: entityId,
          payload: { delta_pos: deltaPos },
        });
        this.showToast(`Perturbed ${entityId} (Δd=${distCm}cm) · Updated ${branch.name}`, '--sem-human');
      },
      onImpulsePerturb: (entityId, impulseNs) => {
        const mag = Math.hypot(impulseNs[0], impulseNs[1], impulseNs[2]).toFixed(2);
        const branch = this.dagStore.recordPerturbation({
          kind: 'apply_impulse',
          entity: entityId,
          impulseNs,
          title: `Applied Impulse J = ${mag} N·s → ${entityId}`,
          description: `Step-aligned impulse vector (${impulseNs.map((v) => v.toFixed(2)).join(', ')}) N·s.`,
          category: 'force',
        });
        this.wsClient.sendIntervention({
          action: 'apply_impulse',
          branch: branch.id,
          at_step: this.dagStore.getCurrentStep(),
          entity: entityId,
          payload: { impulse_ns: impulseNs },
        });
        this.showToast(`Applied impulse J=${mag} N·s on ${entityId}`, '--sem-force');
      },
      onInteractionStateChange: (dragging) => {
        if (this.wsClient.getSnapshot().controlState !== 'HUMAN_TAKEOVER') {
          this.wsClient.setLocalControlState(
            dragging ? 'POLICY_UNDER_PERTURBATION' : 'POLICY_AUTONOMOUS'
          );
        }
      },
    });

    const active = this.dagStore.getActiveBranch();
    this.viewport.loadScene(this.currentScene, active.params.slope_deg ?? 25);
    this.viewport.setTool(this.tool);
    this.viewport.setOverlays(this.overlays);
  }

  private setupWsListeners(): void {
    this.wsClient.setListeners({
      onStatusChange: (snap) => {
        this.renderAuthorityBadge(snap);
        this.q<HTMLElement>('#viewportWrap').dataset.controlState = snap.controlState;
      },
      onPoseFrame: (frame) => {
        this.livePoseFrame = frame;
      },
      onMessage: (msg) => {
        if (msg.type === 'timeline_sync') {
          this.dagStore.syncFromServer(msg);
        } else if (msg.type === 'event_appended') {
          this.dagStore.appendExternalEvent(msg.event);
        } else if (msg.type === 'authority_handoff') {
          this.showToast(
            `Authority handoff ${msg.from_authority} → ${msg.to_authority} (${msg.blend_duration_ms}ms blend)`,
            '--sem-agent'
          );
        } else if (msg.type === 'session_hello') {
          this.showToast(
            `Connected to actua-server (${msg.authority}${msg.platform_tag ? ` · ${msg.platform_tag}` : ''})`,
            '--sem-policy-ok'
          );
        }
      },
    });

    this.dagStore.subscribe(() => {
      this.renderBranchLabels();
      this.renderParamSliders();
      this.renderEventsAndDiff();
      this.syncExportBranchButtons();
      const active = this.dagStore.getActiveBranch();
      if (this.currentScene.id === 'scene_a_inclined_plane' && typeof active.params.slope_deg === 'number') {
        this.viewport.updateRampSlope(active.params.slope_deg);
      }
    });

    this.themeManager.subscribe(() => {
      this.viewport.applyTheme();
      this.syncThemeButtons();
    });
  }

  private switchScene(sceneId: SceneId, syncMode = true): void {
    this.currentScene = getSceneById(sceneId);
    if (syncMode) {
      this.currentMode = this.currentScene.mode;
      this.overlays = { ...MODE_DEFAULT_OVERLAYS[this.currentMode] };
      this.tool = MODE_DEFAULT_TOOL[this.currentMode];
    }
    this.hiddenEntities.clear();
    this.selectedEntityId = this.currentScene.defaultSelectedEntity;
    this.livePoseFrame = null;
    this.dagStore.loadScene(this.currentScene);
    const active = this.dagStore.getActiveBranch();
    this.viewport.loadScene(this.currentScene, active.params.slope_deg ?? 25);
    this.viewport.setTool(this.tool);
    this.viewport.setOverlays(this.overlays);
    this.applyDocumentAttributes();
    this.syncAllStaticUi();
  }

  private switchMode(mode: StudioMode): void {
    this.currentMode = mode;
    this.overlays = { ...MODE_DEFAULT_OVERLAYS[mode] };
    this.tool = MODE_DEFAULT_TOOL[mode];
    const targetScene = getSceneForMode(mode);
    if (targetScene.id !== this.currentScene.id) {
      this.switchScene(targetScene.id, false);
    } else {
      this.applyDocumentAttributes();
      this.viewport.setTool(this.tool);
      this.viewport.setOverlays(this.overlays);
      this.syncAllStaticUi();
    }
    this.showToast(
      `Mode ${mode}: ${mode === 'A' ? 'Physics Lab' : mode === 'B' ? 'Structure Inspect' : 'Embodied Loop'}`
    );
  }

  private toggleTakeover(force?: boolean): void {
    if (this.currentMode !== 'C') {
      this.showToast('Takeover is available in Mode C (Embodied).');
      return;
    }
    const snap = this.wsClient.getSnapshot();
    const currentlyActive = snap.controlState === 'HUMAN_TAKEOVER';
    const next = typeof force === 'boolean' ? force : !currentlyActive;
    if (next === currentlyActive) return;

    const btnPip = this.q<HTMLButtonElement>('#btnPipTakeover');
    const bannerTitle = this.q<HTMLElement>('#takeoverBannerTitle');
    const handBackBtn = this.q<HTMLButtonElement>('#btnHandBack');

    if (next) {
      this.takeoverStartS = this.dagStore.getState().current_time_s;
      this.takeoverElapsedS = 0;
      this.playing = false;
      this.syncPlayButtons();
      this.wsClient.setLocalControlState('HUMAN_TAKEOVER');
      this.wsClient.sendIntervention({
        action: 'takeover_start',
        branch: this.dagStore.getActiveBranch().id,
        at_step: this.dagStore.getCurrentStep(),
        actor: 'human:teleop_ik',
        entity: 'robot_arm',
      });
      btnPip.classList.add('active');
      btnPip.textContent = 'Hand Back';
      bannerTitle.textContent = 'HUMAN TAKEOVER ACTIVE';
      handBackBtn.style.display = 'inline-flex';
      this.q<HTMLElement>('#pipPolicyHz').textContent = 'SHADOW · HUMAN';
      this.showToast('Entered HUMAN_TAKEOVER (2px Cyan frame · Policy shadowed)', '--sem-human');
    } else {
      const startS = this.takeoverStartS ?? this.dagStore.getState().current_time_s;
      const endS = Math.min(
        this.currentScene.duration_s,
        startS + Math.max(0.55, this.takeoverElapsedS)
      );
      const currentFrame = this.getCurrentActiveFrame();
      this.wsClient.beginHandoff({
        fromBodies: currentFrame.bodies,
        fromAuthority: snap.authority,
        toAuthority: snap.authority,
        durationMs: DEFAULT_HANDOFF_BLEND_MS,
        resetActionChunk: true,
      });
      const branch = this.dagStore.recordTakeoverSpan(startS, endS, DEFAULT_HANDOFF_BLEND_MS);
      this.wsClient.sendIntervention({
        action: 'takeover_handoff',
        branch: branch.id,
        at_step: this.dagStore.getCurrentStep(),
        actor: 'human:teleop_ik',
        entity: 'robot_arm',
        payload: { blend_duration_ms: DEFAULT_HANDOFF_BLEND_MS, reset_action_chunk: true },
      });
      btnPip.classList.remove('active');
      btnPip.textContent = 'Takeover';
      bannerTitle.textContent = 'HANDOFF_BLENDING · 200ms (reset_action_chunk=true)';
      handBackBtn.style.display = 'none';
      this.q<HTMLElement>('#pipPolicyHz').textContent = '20Hz · 18ms';
      this.playing = true;
      this.syncPlayButtons();
      this.showToast('200ms HANDOFF_BLENDING active · Action chunk reset & Diff generated', '--sem-agent');
    }
  }

  private setViewMode(mode: 'workspace' | 'export'): void {
    this.viewMode = mode;
    document.documentElement.dataset.view = mode;
    if (mode === 'export' && this.wsClient.getSnapshot().controlState === 'HUMAN_TAKEOVER') {
      this.toggleTakeover(false);
    }
    this.viewport.resize();
    this.syncExportBranchButtons();
    this.showToast(
      mode === 'export'
        ? 'Standalone Viewer Mode (Zero-Chrome First, ≥88% viewport)'
        : 'Returned to Studio Workspace'
    );
  }

  private exportStandaloneHtml(): void {
    const activeBranch = this.dagStore.getActiveBranch();
    const baseBranch = this.dagStore.getBaselineBranch();
    const activeFrames = this.replayEngine.getTrajectory(this.currentScene, activeBranch);
    const baselineFrames = this.replayEngine.getTrajectory(this.currentScene, baseBranch);
    const diff = this.replayEngine.computeBranchDiff(this.currentScene, activeBranch, baseBranch);

    const html = generateStandaloneHtmlSnapshot({
      scene: this.currentScene,
      theme: this.themeManager.getTheme(),
      activeBranchName: activeBranch.name,
      baselineBranchName: baseBranch.name,
      activeFrames,
      baselineFrames,
      diff,
    });
    const safeName = `${this.currentScene.id}-${activeBranch.id}.viewer.html`;
    downloadHtmlSnapshot(safeName, html);
    this.showToast(`Exported standalone interactive viewer: ${safeName}`, '--sem-policy-ok');
  }

  private bindEvents(): void {
    // Scene selector
    this.q<HTMLSelectElement>('#sceneSelect').addEventListener('change', (e) => {
      const id = (e.target as HTMLSelectElement).value as SceneId;
      this.switchScene(id, true);
    });

    // Mode A/B/C segmented buttons
    this.root.querySelectorAll<HTMLButtonElement>('[data-set-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const mode = btn.dataset.setMode as StudioMode;
        this.switchMode(mode);
      });
    });

    // Theme toggles
    const onThemeToggle = () => this.themeManager.toggle();
    this.q('#btnToggleTheme').addEventListener('click', onThemeToggle);
    this.q('#btnExportTheme').addEventListener('click', onThemeToggle);

    // Camera reset & presets
    this.q('#btnResetCam').addEventListener('click', () => {
      this.viewport.resetCameraForScene(this.currentScene.id);
      this.showToast('Camera reset to default framing');
    });
    this.q<HTMLSelectElement>('#expCamPreset').addEventListener('change', (e) => {
      this.viewport.setCameraPreset((e.target as HTMLSelectElement).value as CameraPreset);
    });

    // Standalone Viewer & Export HTML
    this.q('#btnViewerPreview').addEventListener('click', () => this.setViewMode('export'));
    this.q('#btnExitExport').addEventListener('click', () => this.setViewMode('workspace'));
    this.q('#btnExportHtml').addEventListener('click', () => this.exportStandaloneHtml());
    this.q('#btnToggleExportDrawer').addEventListener('click', () => {
      const drawer = this.q('#exportDrawer');
      drawer.classList.toggle('minimized');
      this.q('#btnToggleExportDrawer').textContent = drawer.classList.contains('minimized') ? '▸' : '▾';
    });
    this.q('#btnShareViewerUrl').addEventListener('click', () => {
      const shareUrl = buildViewerShareUrl(window.location.href, {
        sceneId: this.currentScene.id,
        branchId: this.dagStore.getActiveBranch().id,
        theme: this.themeManager.getTheme(),
        ghost: this.overlays.ghost,
      });
      navigator.clipboard?.writeText(shareUrl).catch(() => {});
      this.showToast('Copied Standalone Viewer URL (?mode=viewer) to clipboard');
    });

    // Export branch comparison dock
    this.q('#expBranchMain').addEventListener('click', () => {
      this.dagStore.selectBranch('main');
    });
    this.q('#expBranchPerturb').addEventListener('click', () => {
      const branches = this.dagStore.getState().branches;
      const nonMain = branches.find((b) => b.id !== 'main') ?? branches[0]!;
      this.dagStore.selectBranch(nonMain.id);
    });
    this.q('#expToggleGhost').addEventListener('click', () => this.toggleOverlay('ghost'));

    // Collapsible rails & timeline
    this.q('#btnCollapseLeft').addEventListener('click', () => {
      this.q('#leftRail').classList.toggle('collapsed');
      setTimeout(() => this.viewport.resize(), 200);
    });
    this.q('#btnCollapseRight').addEventListener('click', () => {
      this.q('#rightRail').classList.toggle('collapsed');
      setTimeout(() => this.viewport.resize(), 200);
    });
    this.q('#btnCollapseTimeline').addEventListener('click', () => {
      const dock = this.q('#timelineDock');
      dock.classList.toggle('collapsed');
      this.q('#btnCollapseTimeline').textContent = dock.classList.contains('collapsed') ? '▸' : '▾';
      setTimeout(() => this.viewport.resize(), 200);
    });

    // Tool dock
    this.root.querySelectorAll<HTMLButtonElement>('[data-tool]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const t = btn.dataset.tool as ViewportTool;
        if (t === 'obstacle') {
          const visible = this.viewport.toggleObstacleVisibility();
          btn.classList.toggle('active', visible);
          this.showToast(visible ? 'Secondary / obstacle rigid body shown' : 'Secondary / obstacle rigid body hidden');
          return;
        }
        this.tool = t;
        this.viewport.setTool(t);
        this.syncToolButtons();
        this.updateProbeHint();
      });
    });

    // Overlays
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.toggleOverlay(btn.dataset.ov as keyof PhysicsOverlayFlags);
      });
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov-sync]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.toggleOverlay(btn.dataset.ovSync as keyof PhysicsOverlayFlags);
      });
    });
    this.q('#btnGhostToggle').addEventListener('click', () => this.toggleOverlay('ghost'));

    // Playback controls
    const togglePlay = () => {
      this.playing = !this.playing;
      this.syncPlayButtons();
      this.wsClient.sendPlayback(
        this.playing ? 'play' : 'pause',
        this.dagStore.getActiveBranch().id
      );
    };
    this.q('#btnPlayPause').addEventListener('click', togglePlay);
    this.q('#expPlayBtn').addEventListener('click', togglePlay);

    this.q('#btnStepBack').addEventListener('click', () => {
      this.playing = false;
      this.syncPlayButtons();
      this.dagStore.stepBy(-4);
      this.wsClient.sendPlayback('step_back', this.dagStore.getActiveBranch().id, {
        step: this.dagStore.getCurrentStep(),
      });
    });

    this.q('#btnStepFwd').addEventListener('click', () => {
      this.playing = false;
      this.syncPlayButtons();
      this.dagStore.stepBy(4);
      this.wsClient.sendPlayback('step_forward', this.dagStore.getActiveBranch().id, {
        step: this.dagStore.getCurrentStep(),
      });
    });

    this.q<HTMLSelectElement>('#speedSelect').addEventListener('change', (e) => {
      this.speed = parseFloat((e.target as HTMLSelectElement).value);
      this.wsClient.sendPlayback('set_speed', this.dagStore.getActiveBranch().id, {
        speed: this.speed,
      });
    });

    // Branch Fork & Revert
    this.q('#btnForkNow').addEventListener('click', () => {
      const forked = this.dagStore.forkBranch({
        prefix: 'fork',
        origin: 'human',
        markerKind: 'param',
        markerLabel: 'Manual Fork',
      });
      this.wsClient.sendIntervention({
        action: 'fork',
        branch: forked.parent_id ?? 'main',
        target_branch: forked.id,
        at_step: forked.fork_step,
      });
      this.showToast(`Forked ${forked.name} at t=${forked.fork_time_s.toFixed(2)}s`);
    });

    this.q('#btnRevertMain').addEventListener('click', () => {
      this.dagStore.revertToMain();
      this.wsClient.sendIntervention({
        action: 'checkout',
        branch: 'main',
        at_step: this.dagStore.getCurrentStep(),
      });
      this.showToast('Reverted active view to main (Baseline)', '--sem-agent');
    });

    this.q('#btnResetAllParams').addEventListener('click', () => {
      const active = this.dagStore.getActiveBranch();
      for (const spec of this.currentScene.params) {
        const curVal = active.params[spec.key] ?? spec.defaultValue;
        if (Math.abs(curVal - spec.defaultValue) > 1e-4) {
          this.dagStore.commitParamChange(spec.key, curVal, spec.defaultValue);
          this.wsClient.sendIntervention({
            action: 'set_param',
            branch: this.dagStore.getActiveBranch().id,
            at_step: this.dagStore.getCurrentStep(),
            payload: { key: spec.key, value: spec.defaultValue },
          });
        }
      }
      this.showToast('Reset all physics parameters to scene defaults');
    });

    // Timeline Canvas Scrubbing
    const trackArea = this.q<HTMLElement>('#timelineTrackArea');
    const scrubTrack = (e: PointerEvent) => {
      const t = clientXToTimelineTime(
        e.clientX,
        trackArea.getBoundingClientRect(),
        this.currentScene.duration_s
      );
      this.dagStore.setCurrentTime(t);
    };
    trackArea.addEventListener('pointerdown', (e) => {
      this.scrubbing = true;
      this.playing = false;
      this.syncPlayButtons();
      scrubTrack(e);
      trackArea.setPointerCapture(e.pointerId);
    });
    trackArea.addEventListener('pointermove', (e) => {
      if (this.scrubbing) scrubTrack(e);
    });
    trackArea.addEventListener('pointerup', () => {
      if (!this.scrubbing) return;
      this.scrubbing = false;
      this.wsClient.sendPlayback('seek', this.dagStore.getActiveBranch().id, {
        time_s: this.dagStore.getState().current_time_s,
        step: this.dagStore.getCurrentStep(),
      });
    });

    // Export progress bar click scrub
    this.q('#expProgressTrack').addEventListener('click', (e) => {
      const el = e.currentTarget as HTMLElement;
      const rect = el.getBoundingClientRect();
      const ratio = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
      this.dagStore.setCurrentTime(ratio * this.currentScene.duration_s);
    });

    // Sparkline hover crosshair sync + click seek
    this.root.querySelectorAll<HTMLCanvasElement>('.spark-canvas').forEach((canvas) => {
      canvas.addEventListener('pointermove', (e) => {
        const rect = canvas.getBoundingClientRect();
        const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
        this.hoverSparkTimeS = frac * this.currentScene.duration_s;
      });
      canvas.addEventListener('pointerleave', () => {
        this.hoverSparkTimeS = null;
      });
      canvas.addEventListener('click', (e) => {
        const rect = canvas.getBoundingClientRect();
        const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
        this.playing = false;
        this.syncPlayButtons();
        this.dagStore.setCurrentTime(frac * this.currentScene.duration_s);
      });
    });

    // Mode C PiP controls & drag
    this.q('#btnPipTakeover').addEventListener('click', () => this.toggleTakeover());
    this.q('#btnHandBack').addEventListener('click', () => this.toggleTakeover(false));
    this.q('#btnPipCollapse').addEventListener('click', () => {
      const win = this.q('#pipWindow');
      win.classList.toggle('collapsed');
      this.q('#btnPipCollapse').textContent = win.classList.contains('collapsed') ? '▸' : '▾';
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-pip-cam]').forEach((tab) => {
      tab.addEventListener('click', () => {
        this.root.querySelectorAll('[data-pip-cam]').forEach((t) => t.classList.remove('active'));
        tab.classList.add('active');
        this.pipCam = tab.dataset.pipCam as PipCameraView;
      });
    });
    this.bindPipDrag();

    // Live WS Popover controls
    const wsPopover = this.q('#wsPopover');
    this.q('#btnAuthority').addEventListener('click', () => {
      wsPopover.classList.toggle('open');
    });
    this.q('#btnCloseWsPopover').addEventListener('click', () => {
      wsPopover.classList.remove('open');
    });
    this.q('#btnWsConnect').addEventListener('click', () => {
      const url = this.q<HTMLInputElement>('#wsUrlInput').value.trim();
      if (!url) return;
      this.wsClient.connect(url);
      this.showToast(`Connecting to ${url}...`);
    });
    this.q('#btnWsOffline').addEventListener('click', () => {
      this.livePoseFrame = null;
      this.wsClient.disconnectToOfflineDemo();
      this.showToast('Switched to Offline Demo Replay (Preview)');
    });
    this.q('#btnSimulateHandoff').addEventListener('click', () => {
      const curFrame = this.getCurrentActiveFrame();
      const snap = this.wsClient.getSnapshot();
      const nextAuth = snap.authority === 'preview' ? 'native' : 'preview';
      this.wsClient.beginHandoff({
        fromBodies: curFrame.bodies,
        fromAuthority: snap.authority,
        toAuthority: nextAuth,
        durationMs: DEFAULT_HANDOFF_BLEND_MS,
        resetActionChunk: true,
      });
      this.showToast(
        `Simulated 200ms ${snap.authority} → ${nextAuth} authority handoff blend`,
        '--sem-agent'
      );
    });

    // Global keyboard shortcuts (spec Section 3)
    window.addEventListener('keydown', (e) => {
      const tag = (e.target as HTMLElement | null)?.tagName ?? '';
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
      const key = e.key.toLowerCase();
      if (e.code === 'Space') {
        e.preventDefault();
        togglePlay();
      } else if (key === 'v') {
        this.tool = 'select';
        this.viewport.setTool('select');
        this.syncToolButtons();
      } else if (key === 'g') {
        this.tool = 'push';
        this.viewport.setTool('push');
        this.syncToolButtons();
      } else if (key === 'f') {
        this.tool = 'force';
        this.viewport.setTool('force');
        this.syncToolButtons();
      } else if (key === 'o') {
        this.viewport.toggleObstacleVisibility();
      } else if (key === 'm') {
        this.tool = 'probe';
        this.viewport.setTool('probe');
        this.syncToolButtons();
        this.updateProbeHint();
      } else if (key === 'c') {
        this.toggleOverlay('ghost');
      } else if (key === 'r') {
        this.viewport.resetCameraForScene(this.currentScene.id);
      } else if (key === 't' && !e.shiftKey) {
        this.toggleTakeover(true);
      } else if (key === 't' && e.shiftKey) {
        this.toggleTakeover(false);
      } else if (e.key === 'ArrowLeft') {
        this.q('#btnStepBack').click();
      } else if (e.key === 'ArrowRight') {
        this.q('#btnStepFwd').click();
      }
    });
  }

  private bindPipDrag(): void {
    const pipWin = this.q('#pipWindow');
    const handle = this.q('#pipDragHandle');
    const wrap = this.q('#viewportWrap');
    let drag: { ox: number; oy: number; pw: number; ph: number; pl: number; pt: number; w: number; h: number } | null = null;

    handle.addEventListener('pointerdown', (e) => {
      if ((e.target as HTMLElement).closest('button')) return;
      const rect = pipWin.getBoundingClientRect();
      const parent = wrap.getBoundingClientRect();
      drag = {
        ox: e.clientX - rect.left,
        oy: e.clientY - rect.top,
        pw: parent.width,
        ph: parent.height,
        pl: parent.left,
        pt: parent.top,
        w: rect.width,
        h: rect.height,
      };
      handle.setPointerCapture(e.pointerId);
    });
    handle.addEventListener('pointermove', (e) => {
      if (!drag) return;
      const nx = Math.max(8, Math.min(drag.pw - drag.w - 8, e.clientX - drag.pl - drag.ox));
      const ny = Math.max(8, Math.min(drag.ph - drag.h - 8, e.clientY - drag.pt - drag.oy));
      pipWin.style.left = `${nx}px`;
      pipWin.style.top = `${ny}px`;
      pipWin.style.right = 'auto';
      pipWin.style.bottom = 'auto';
    });
    handle.addEventListener('pointerup', () => {
      drag = null;
    });
  }

  private toggleOverlay(key: keyof PhysicsOverlayFlags): void {
    this.overlays[key] = !this.overlays[key];
    this.viewport.setOverlays(this.overlays);
    this.syncOverlayButtons();
  }

  private syncAllStaticUi(): void {
    this.q<HTMLSelectElement>('#sceneSelect').value = this.currentScene.id;
    this.q('#exportTitleText').textContent = this.currentScene.exportTitle;
    this.q('#exportSubtitleText').textContent = this.currentScene.subtitle;

    this.root.querySelectorAll<HTMLButtonElement>('[data-set-mode]').forEach((b) => {
      b.classList.toggle('active', b.dataset.setMode === this.currentMode);
    });

    const [m1, m2, m3] = this.currentScene.metrics;
    this.q('#m1Dot').style.background = `var(${m1.colorVar})`;
    this.q('#m2Dot').style.background = `var(${m2.colorVar})`;
    this.q('#m3Dot').style.background = `var(${m3.colorVar})`;
    this.q('#m1Name').textContent = m1.name;
    this.q('#m1Unit').textContent = m1.unit;
    this.q('#m2Name').textContent = m2.name;
    this.q('#m2Unit').textContent = m2.unit;
    this.q('#m3Name').textContent = m3.name;
    this.q('#m3Unit').textContent = m3.unit;

    this.syncThemeButtons();
    this.syncToolButtons();
    this.syncOverlayButtons();
    this.syncPlayButtons();
    this.renderSceneTree();
    this.renderParamSliders();
    this.renderBranchLabels();
    this.renderEventsAndDiff();
    this.syncExportBranchButtons();
    this.renderAuthorityBadge(this.wsClient.getSnapshot());
    this.updateProbeHint();
  }

  private syncThemeButtons(): void {
    const isDark = this.themeManager.getTheme() === 'dark';
    this.q('#btnToggleTheme').textContent = isDark ? '☾ Dark' : '☀ Light';
    this.q('#btnExportTheme').textContent = isDark ? '☾' : '☀';
  }

  private syncToolButtons(): void {
    this.root.querySelectorAll<HTMLButtonElement>('[data-tool]').forEach((btn) => {
      if (btn.dataset.tool !== 'obstacle') {
        btn.classList.toggle('active', btn.dataset.tool === this.tool);
      }
    });
  }

  private syncOverlayButtons(): void {
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov]').forEach((b) => {
      b.classList.toggle('on', !!this.overlays[b.dataset.ov as keyof PhysicsOverlayFlags]);
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov-sync]').forEach((b) => {
      b.classList.toggle('on', !!this.overlays[b.dataset.ovSync as keyof PhysicsOverlayFlags]);
    });
    const ghostBtn = this.q('#btnGhostToggle');
    ghostBtn.textContent = this.overlays.ghost ? '◉ Ghost Diff: ON' : '○ Ghost Diff: OFF';
    ghostBtn.classList.toggle('active-human', this.overlays.ghost);
    this.q('#expToggleGhost').classList.toggle('active', this.overlays.ghost);
  }

  private syncPlayButtons(): void {
    const icon = this.playing ? '⏸' : '▶';
    this.q('#btnPlayPause').textContent = icon;
    this.q('#expPlayBtn').textContent = icon;
  }

  private syncExportBranchButtons(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();
    const firstNonMain = dag.branches.find((b) => b.id !== 'main');
    const expMain = this.q('#expBranchMain');
    const expPerturb = this.q('#expBranchPerturb');
    expMain.classList.toggle('active', active.id === 'main');
    expPerturb.classList.toggle('active', active.id !== 'main');
    expPerturb.textContent = firstNonMain ? `● ${firstNonMain.name.replace('branch/', '')}` : 'Perturbed';
  }

  private renderAuthorityBadge(snap: WsClientSnapshot): void {
    const badge = this.q('#btnAuthority');
    const dot = this.q('#authDot');
    const label = this.q('#authLabel');
    const rtDot = this.q('#rtDot');

    const cue = mapControlStateToVisualCue(snap.controlState);
    rtDot.className = `pulse-dot ${cue === 'perturbation' ? 'amber' : cue === 'takeover' ? 'cyan' : cue === 'blending' ? 'violet' : ''}`;

    if (snap.handoff.active || snap.controlState === 'HANDOFF_BLENDING') {
      badge.className = 'authority-badge blending mono';
      dot.className = 'pulse-dot violet';
      label.textContent = `Blend ${snap.handoff.remainingMs}ms → ${snap.authority === 'native' ? 'Native' : 'Preview'}`;
    } else if (snap.authority === 'native') {
      badge.className = 'authority-badge native mono';
      dot.className = 'pulse-dot';
      label.textContent = snap.platformTag ? `Native · ${snap.platformTag}` : 'Native · Authoritative';
    } else {
      badge.className = 'authority-badge preview mono';
      dot.className = 'pulse-dot cyan';
      label.textContent =
        snap.status === 'connecting' || snap.status === 'reconnecting'
          ? `WS ${snap.status}...`
          : 'Preview · Offline';
    }

    this.q('#wsStatusText').textContent = `${snap.status}${snap.lastError ? ` (${snap.lastError})` : ''}`;
    this.q('#wsAuthorityText').textContent = `${snap.authority}${snap.platformTag ? ` · ${snap.platformTag}` : ' · browser'}`;
  }

  private renderSceneTree(): void {
    const container = this.q('#sceneTreeContainer');
    const groupsOrder: EntityGroupName[] = [
      'Articulations',
      'Dynamic Bodies',
      'Static Fixtures',
      'Sensors & Probes',
    ];

    const html = groupsOrder
      .map((groupName) => {
        const items = this.currentScene.entities.filter((e) => e.group === groupName);
        if (items.length === 0) return '';
        return `
          <div class="tree-group">
            <div class="tree-group-title">▾ ${groupName}</div>
            ${items
              .map((it) => {
                const selected = it.id === this.selectedEntityId;
                const hidden = this.hiddenEntities.has(it.id);
                return `
                  <div class="tree-item ${selected ? 'selected' : ''}" data-entity="${it.id}">
                    <div class="tree-item-left">
                      <span class="tree-tag" style="background:var(${it.accentVar})"></span>
                      <span class="tree-item-name">${escapeHtml(it.label)}</span>
                    </div>
                    <div class="tree-actions">
                      ${it.isStatic ? '<span class="tree-lock" title="Static fixture">🔒</span>' : ''}
                      <button class="tree-eye ${hidden ? 'off' : ''}" data-toggle-vis="${it.id}" title="Toggle visibility">${hidden ? 'OFF' : 'ON'}</button>
                    </div>
                  </div>
                `;
              })
              .join('')}
          </div>
        `;
      })
      .join('');

    this.q('#entityCount').textContent = `${this.currentScene.entities.length} entities`;
    container.innerHTML = html;

    container.querySelectorAll<HTMLElement>('.tree-item').forEach((el) => {
      el.addEventListener('click', () => {
        const id = el.dataset.entity!;
        this.selectedEntityId = id;
        this.viewport.setSelectedEntity(id);
        this.renderSceneTree();
        this.updateProbeHint();
      });
    });

    container.querySelectorAll<HTMLButtonElement>('[data-toggle-vis]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const id = btn.dataset.toggleVis!;
        const nextVisible = this.hiddenEntities.has(id);
        if (nextVisible) this.hiddenEntities.delete(id);
        else this.hiddenEntities.add(id);
        this.viewport.setEntityVisibility(id, nextVisible);
        this.renderSceneTree();
      });
    });
  }

  private renderParamSliders(): void {
    const container = this.q('#paramList');
    const active = this.dagStore.getActiveBranch();

    container.innerHTML = this.currentScene.params
      .map((spec) => {
        const val = active.params[spec.key] ?? spec.defaultValue;
        const modified = Math.abs(val - spec.defaultValue) > 1e-4;
        return `
          <div class="param-row ${modified ? 'modified' : ''}" data-param="${spec.key}">
            <div class="param-head">
              <span class="param-name"><span class="mod-dot"></span>${escapeHtml(spec.label)}${spec.unit ? ` (${escapeHtml(spec.unit)})` : ''}</span>
              <div class="param-right">
                <button class="reset-param" data-reset-param="${spec.key}" title="Reset to baseline ${spec.defaultValue}">↺</button>
                <span class="param-val">${val.toFixed(spec.precision)}</span>
              </div>
            </div>
            <input
              type="range"
              class="actua-slider"
              data-slider-param="${spec.key}"
              min="${spec.min}"
              max="${spec.max}"
              step="${spec.step}"
              value="${val}"
            />
          </div>
        `;
      })
      .join('');

    container.querySelectorAll<HTMLInputElement>('[data-slider-param]').forEach((input) => {
      const key = input.dataset.sliderParam!;
      const spec = this.currentScene.params.find((p) => p.key === key)!;
      let startVal = parseFloat(input.value);

      input.addEventListener('pointerdown', () => {
        startVal = parseFloat(input.value);
      });

      input.addEventListener('input', () => {
        const nextVal = parseFloat(input.value);
        const row = input.closest('.param-row');
        if (row) {
          const valSpan = row.querySelector('.param-val');
          if (valSpan) valSpan.textContent = nextVal.toFixed(spec.precision);
          row.classList.toggle('modified', Math.abs(nextVal - spec.defaultValue) > 1e-4);
        }
        this.dagStore.updateParamPreview(key, nextVal);
        if (key === 'slope_deg') {
          this.viewport.updateRampSlope(nextVal);
        }
      });

      input.addEventListener('change', () => {
        const nextVal = parseFloat(input.value);
        const br = this.dagStore.commitParamChange(key, startVal, nextVal);
        this.wsClient.sendIntervention({
          action: 'set_param',
          branch: br.id,
          at_step: this.dagStore.getCurrentStep(),
          payload: { key, from: startVal, to: nextVal },
        });
        this.showToast(`Param ${key} = ${nextVal.toFixed(spec.precision)} · Committed ◆ on ${br.name}`);
      });
    });

    container.querySelectorAll<HTMLButtonElement>('[data-reset-param]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.resetParam!;
        const spec = this.currentScene.params.find((p) => p.key === key)!;
        const curVal = this.dagStore.getActiveBranch().params[key] ?? spec.defaultValue;
        const br = this.dagStore.commitParamChange(key, curVal, spec.defaultValue);
        this.wsClient.sendIntervention({
          action: 'set_param',
          branch: br.id,
          at_step: this.dagStore.getCurrentStep(),
          payload: { key, value: spec.defaultValue },
        });
        this.showToast(`Reset ${key} to baseline ${spec.defaultValue}`);
      });
    });
  }

  private renderBranchLabels(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();

    const pill = this.q('#activeBranchPill');
    pill.className = `branch-pill ${active.origin === 'human' ? 'human' : active.origin === 'agent' ? 'agent' : ''}`;
    this.q('#activeBranchText').textContent = active.name;

    const container = this.q('#branchLabels');
    container.innerHTML = dag.branches
      .map((br) => {
        const colorVar =
          br.origin === 'human'
            ? '--sem-human'
            : br.origin === 'agent'
              ? '--sem-agent'
              : '--text-secondary';
        const isActive = br.id === dag.active_branch_id;
        return `
          <div class="branch-row-label ${br.id === 'main' ? 'main' : br.origin} ${isActive ? 'active' : ''}" data-branch="${br.id}">
            <span class="branch-name-mono">
              <span class="branch-dot" style="background:var(${colorVar})"></span>
              <span>${escapeHtml(br.name)}</span>
            </span>
            <span class="branch-row-actions">
              ${br.id !== 'main' ? `<button class="branch-mini-action" data-compare="${br.id}">Diff</button>` : ''}
            </span>
          </div>
        `;
      })
      .join('');

    container.querySelectorAll<HTMLElement>('.branch-row-label').forEach((row) => {
      row.addEventListener('click', () => {
        const id = row.dataset.branch!;
        this.dagStore.selectBranch(id);
        this.wsClient.sendIntervention({
          action: 'checkout',
          branch: id,
          at_step: this.dagStore.getCurrentStep(),
        });
        this.showToast(`Switched branch → ${this.dagStore.getActiveBranch().name}`);
      });
    });

    container.querySelectorAll<HTMLButtonElement>('[data-compare]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const id = btn.dataset.compare!;
        this.dagStore.selectBranch(id);
        this.dagStore.setCompareBranch('main');
        this.overlays.ghost = true;
        this.viewport.setOverlays(this.overlays);
        this.syncOverlayButtons();
        this.showToast(`Comparing ${this.dagStore.getActiveBranch().name} vs main (Ghost ON)`);
      });
    });
  }

  private renderEventsAndDiff(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();
    const baseline = this.dagStore.getBaselineBranch();
    const listEl = this.q('#eventList');

    let diffCardHtml = '';
    if (active.id !== baseline.id) {
      const diff = this.replayEngine.computeBranchDiff(this.currentScene, active, baseline);
      this.q('#expDrift').textContent = `+${diff.maxDisplacementCm.toFixed(1)} cm`;
      this.q('#expForce').textContent = `${diff.peakContactBranchN.toFixed(1)} N`;
      this.q('#expDiffSummary').textContent = diff.summary;

      const forceDeltaStr = `${diff.peakContactDeltaN >= 0 ? '+' : ''}${diff.peakContactDeltaN.toFixed(1)} N`;
      diffCardHtml = `
        <div class="diff-card ${active.origin === 'agent' ? 'agent-branch' : ''}">
          <div class="diff-head">
            <span class="micro-label" style="color:var(${active.origin === 'agent' ? '--sem-agent' : '--sem-human'});">Intervention Diff · vs main</span>
            <span class="mono" style="font-size:10px;color:var(--text-muted);">${escapeHtml(diff.outcomeLabel)}</span>
          </div>
          <div class="diff-grid">
            <div class="diff-stat">
              <div class="diff-stat-label">Max ΔPos</div>
              <div class="diff-stat-val" style="color:var(--sem-human);">+${diff.maxDisplacementCm.toFixed(1)} cm</div>
            </div>
            <div class="diff-stat">
              <div class="diff-stat-label">Peak Force Δ</div>
              <div class="diff-stat-val" style="color:var(--sem-force);">${forceDeltaStr}</div>
            </div>
          </div>
          <div class="diff-summary">${escapeHtml(diff.summary)}</div>
          <div class="diff-actions">
            <button class="diff-btn primary" id="btnSendDiffAgent">✦ Send Diff to Agent</button>
            <button class="diff-btn secondary" id="btnCopyDiffJson">Copy JSON</button>
          </div>
        </div>
      `;
    } else {
      this.q('#expDrift').textContent = '0.0 cm';
      this.q('#expDiffSummary').textContent = 'Viewing baseline branch (main). Switch to a forked branch to inspect deltas.';
    }

    const eventsHtml = dag.events
      .slice()
      .reverse()
      .map(
        (ev) => `
        <div class="event-card ${ev.category}" data-jump-time="${ev.t_s}">
          <div class="event-meta">
            <span class="event-actor">${escapeHtml(ev.actor_label)}</span>
            <span class="event-time">@${ev.t_s.toFixed(2)}s</span>
          </div>
          <div class="event-title">${escapeHtml(ev.title)}</div>
          <div class="event-desc">${escapeHtml(ev.description)}</div>
        </div>
      `
      )
      .join('');

    listEl.innerHTML = diffCardHtml + eventsHtml;

    listEl.querySelectorAll<HTMLElement>('.event-card').forEach((card) => {
      card.addEventListener('click', () => {
        this.playing = false;
        this.syncPlayButtons();
        this.dagStore.setCurrentTime(parseFloat(card.dataset.jumpTime!));
      });
    });

    const btnSend = listEl.querySelector<HTMLButtonElement>('#btnSendDiffAgent');
    if (btnSend) {
      btnSend.addEventListener('click', () => {
        const diff = this.replayEngine.computeBranchDiff(this.currentScene, active, baseline);
        this.wsClient.sendIntervention({
          action: 'send_diff',
          branch: active.id,
          at_step: this.dagStore.getCurrentStep(),
          payload: diff as unknown as Record<string, unknown>,
        });
        this.showToast('Sent structured Intervention Diff to Agent (intervene/diff_human)', '--sem-agent');
      });
    }

    const btnCopy = listEl.querySelector<HTMLButtonElement>('#btnCopyDiffJson');
    if (btnCopy) {
      btnCopy.addEventListener('click', () => {
        const diff = this.replayEngine.computeBranchDiff(this.currentScene, active, baseline);
        navigator.clipboard?.writeText(JSON.stringify(diff, null, 2)).catch(() => {});
        this.showToast('Copied structured Diff JSON to clipboard');
      });
    }
  }

  private updateProbeHint(): void {
    const label = this.q('#contextLabel');
    const text = this.q('#contextText');
    if (this.tool === 'probe') {
      const frame = this.getCurrentActiveFrame();
      const body = frame.bodies.find((b) => b.entity === this.selectedEntityId);
      label.textContent = 'PROBE';
      if (body) {
        const speed = Math.hypot(body.lin_vel[0], body.lin_vel[1], body.lin_vel[2]);
        text.textContent = `${body.entity} · pos=(${body.pos.map((v) => v.toFixed(2)).join(', ')})m · |v|=${speed.toFixed(2)}m/s · F=${frame.telemetry.contact_force_n.toFixed(1)}N`;
        return;
      }
    }
    label.textContent = this.tool.toUpperCase();
    const hints: Record<ViewportTool, string> = {
      select: 'Click any entity to inspect & highlight · Drag background to orbit 3D viewport',
      push: 'Drag dynamic body to apply spring-damper perturbation & auto-fork branch',
      force: 'Pull outward from any dynamic body (or Alt+Drag) to apply impulse vector J (N·s)',
      obstacle: 'Toggle secondary obstacle / test mass visibility',
      probe: 'Inspect real-time CoM position, speed, and contact force readout',
    };
    text.textContent = hints[this.tool];
  }

  private getCurrentActiveFrame(): SimFrame {
    if (this.wsClient.isLiveConnected() && this.livePoseFrame) {
      return {
        step: this.livePoseFrame.sim_step,
        t_s: this.livePoseFrame.sim_time_ns / 1e9,
        bodies: this.livePoseFrame.bodies,
        contacts: this.livePoseFrame.contacts,
        telemetry: this.livePoseFrame.telemetry,
        goals: this.livePoseFrame.goals ?? {},
      };
    }
    const dag = this.dagStore.getState();
    return this.replayEngine.sampleAt(
      this.currentScene,
      this.dagStore.getActiveBranch(),
      dag.current_time_s
    );
  }

  private getTrailPoints(branchId: string): Vec3[] {
    const dag = this.dagStore.getState();
    const branch = dag.branches.find((b) => b.id === branchId);
    if (!branch) return [];
    const frames = this.replayEngine.getTrajectory(this.currentScene, branch);
    const pts: Vec3[] = [];
    const stride = Math.max(1, Math.floor(frames.length / 48));
    for (let i = 0; i < frames.length; i += stride) {
      const f = frames[i]!;
      if (this.currentScene.id === 'scene_c_tabletop_grasp' && f.eePos) {
        pts.push(f.eePos);
      } else {
        const body = f.bodies.find((b) => b.entity === this.currentScene.primaryDynamicEntity);
        if (body) pts.push(body.pos);
      }
    }
    return pts;
  }

  private renderTelemetryPanel(activeFrame: SimFrame, baselineFrame: SimFrame): void {
    const activeBranch = this.dagStore.getActiveBranch();
    const baselineBranch = this.dagStore.getBaselineBranch();
    const dag = this.dagStore.getState();
    const showBaseline = this.overlays.ghost && activeBranch.id !== baselineBranch.id;

    const activeSeries = this.replayEngine.sampleTelemetrySeries(this.currentScene, activeBranch, 72);
    const baseSeries = showBaseline
      ? this.replayEngine.sampleTelemetrySeries(this.currentScene, baselineBranch, 72)
      : null;

    const [m1, m2, m3] = this.currentScene.metrics;
    const draw = (id: string, arr: number[], baseArr: number[] | null, spec: typeof m1) => {
      renderSparkline({
        canvas: this.q<HTMLCanvasElement>(id),
        branchSeries: arr,
        baselineSeries: baseArr,
        colorVar: spec.colorVar,
        maxScale: spec.maxScale,
        currentTimeS: dag.current_time_s,
        durationS: dag.duration_s,
        hoverTimeS: this.hoverSparkTimeS,
        showBaseline,
      });
    };

    draw('#spark1', activeSeries.m1, baseSeries?.m1 ?? null, m1);
    draw('#spark2', activeSeries.m2, baseSeries?.m2 ?? null, m2);
    draw('#spark3', activeSeries.m3, baseSeries?.m3 ?? null, m3);

    const v1 = activeFrame.telemetry[m1.key];
    const v1Base = baselineFrame.telemetry[m1.key];
    const v2 = activeFrame.telemetry[m2.key];
    const v3 = activeFrame.telemetry[m3.key];

    this.q('#m1Val').textContent = v1.toFixed(m1.precision);
    this.q('#m2Val').textContent = v2.toFixed(m2.precision);
    this.q('#m3Val').textContent = v3.toFixed(m3.precision);

    const deltaEl = this.q('#m1Delta');
    if (activeBranch.id === baselineBranch.id) {
      deltaEl.style.display = 'none';
    } else {
      deltaEl.style.display = 'inline';
      const pct = v1Base > 0.25 ? Math.round(((v1 - v1Base) / v1Base) * 100) : 0;
      deltaEl.textContent = `${pct >= 0 ? '+' : ''}${pct}%`;
      deltaEl.className = `spark-delta ${pct > 15 ? 'up' : 'ok'}`;
    }

    const m3Delta = this.q('#m3Delta');
    if (activeFrame.telemetry.slip_detected) {
      m3Delta.textContent = this.currentScene.id === 'scene_b_bracket_drop' ? 'TILT ⚠' : 'PEAK ⚠';
      m3Delta.className = 'spark-delta alert';
    } else {
      m3Delta.textContent = 'NOMINAL';
      m3Delta.className = 'spark-delta ok';
    }
  }

  private startLoop(): void {
    this.lastLoopMs = performance.now();

    const tick = (nowMs: number) => {
      const dtWall = Math.min(0.05, Math.max(0.001, (nowMs - this.lastLoopMs) / 1000));
      this.lastLoopMs = nowMs;

      // FPS estimation
      this.fpsAccum += dtWall;
      this.fpsFrames += 1;
      if (this.fpsAccum >= 0.5) {
        this.displayedFps = Math.round(this.fpsFrames / this.fpsAccum);
        this.fpsAccum = 0;
        this.fpsFrames = 0;
        this.q('#rtLabel').textContent = `${this.speed.toFixed(1)}x · ${this.displayedFps} Hz`;
      }

      const dag = this.dagStore.getState();
      const wsSnap = this.wsClient.getSnapshot();
      const isTakeover = wsSnap.controlState === 'HUMAN_TAKEOVER';

      if (this.playing && !this.scrubbing && !this.wsClient.isLiveConnected()) {
        let nextT = dag.current_time_s + dtWall * this.speed;
        if (nextT > dag.duration_s) nextT = 0;
        this.dagStore.setCurrentTime(nextT);
      }

      if (isTakeover) {
        this.takeoverElapsedS += dtWall;
        this.q('#takeoverBannerTimer').textContent = `${this.takeoverElapsedS.toFixed(2)}s`;
      } else if (wsSnap.handoff.active) {
        this.q('#takeoverBannerTimer').textContent = `${wsSnap.handoff.remainingMs}ms`;
        this.renderAuthorityBadge(wsSnap);
      }

      const activeBranch = this.dagStore.getActiveBranch();
      const baselineBranch = this.dagStore.getBaselineBranch();
      const activeFrame = this.getCurrentActiveFrame();
      const baselineFrame = this.replayEngine.sampleAt(
        this.currentScene,
        baselineBranch,
        this.dagStore.getState().current_time_s
      );

      // Keep WS client updated for smooth 200ms authority handoff blending
      const blendedBodies: RigidBodyPose[] = this.wsClient.blendBodies(activeFrame.bodies);
      this.wsClient.setPreviewBodies(blendedBodies);

      // Render Three.js 3D viewport
      this.viewport.renderFrame({
        activeFrame,
        baselineFrame,
        activeBodiesOverride: blendedBodies,
        showGhostDiff: activeBranch.id !== baselineBranch.id,
        activeTrail: this.getTrailPoints(activeBranch.id),
        baselineTrail: this.getTrailPoints(baselineBranch.id),
        takeoverActive: isTakeover,
        nowMs,
      });

      // Render Mode C Robot Camera PiP
      if (this.currentMode === 'C') {
        renderRobotCameraPiP(
          this.q<HTMLCanvasElement>('#pipCanvas'),
          this.q('#pipCamTag'),
          activeFrame,
          this.pipCam,
          wsSnap.controlState
        );
      }

      // Render Timeline DAG canvas & clocks
      const updatedDag = this.dagStore.getState();
      if (this.viewMode === 'workspace') {
        renderTimelineDAGCanvas(
          this.q<HTMLCanvasElement>('#timelineCanvas'),
          this.q('#timelineTrackArea'),
          updatedDag
        );
      }

      const step = this.dagStore.getCurrentStep();
      this.q('#clockReadout').innerHTML =
        `${formatClock(updatedDag.current_time_s)} <span class="clock-sub">/ ${formatClock(updatedDag.duration_s)} · Step ${step}</span>`;
      this.q('#expClock').textContent =
        `${formatClock(updatedDag.current_time_s)} / ${formatClock(updatedDag.duration_s)}`;
      this.q('#expProgressFill').style.width =
        `${(updatedDag.current_time_s / Math.max(0.001, updatedDag.duration_s)) * 100}%`;

      // Throttle telemetry sparklines & DOM numeric readouts to ~20Hz (spec Section 5.3)
      this.telemetryTick += 1;
      if (this.telemetryTick % 3 === 0) {
        if (this.viewMode === 'workspace') {
          this.renderTelemetryPanel(activeFrame, baselineFrame);
          if (this.tool === 'probe') this.updateProbeHint();
        }
      }

      this.rafId = requestAnimationFrame(tick);
    };

    this.rafId = requestAnimationFrame(tick);
  }

  private showToast(message: string, accentVar = '--sem-human'): void {
    const el = this.q('#toast');
    el.innerHTML = `<span style="width:7px;height:7px;border-radius:50%;background:var(${accentVar});display:inline-block;flex-shrink:0;"></span><span>${escapeHtml(message)}</span>`;
    el.classList.add('show');
    if (this.toastTimer) clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => el.classList.remove('show'), 2800);
  }

  dispose(): void {
    if (this.rafId !== null) cancelAnimationFrame(this.rafId);
    this.wsClient.disconnectToOfflineDemo();
    this.viewport.dispose();
  }
}
