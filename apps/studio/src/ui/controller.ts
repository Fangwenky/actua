import {
  ActuaApiClient,
  BUILTIN_MODEL_PRESETS,
  ScenePresetInfo,
  validateModelUploadFiles,
} from '../protocol/apiClient';
import {
  evaluateSceneGraphFK,
  getOfflineSceneGraphForPreset,
} from '../protocol/sceneGraphFixtures';
import {
  ControlState,
  DEFAULT_HANDOFF_BLEND_MS,
  DatasetExportFormat,
  DragIkTargetCmd,
  ExportResultMsg,
  HumanDiffReadyMsg,
  MAX_HANDOFF_BLEND_MS,
  MIN_HANDOFF_BLEND_MS,
  PoseFrameMsg,
  RigidBodyPose,
  SceneGraphPayload,
  SceneId,
  StudioMode,
  Vec3,
  clampHandoffBlendMs,
  decodeFloat32ArrayBase64,
  mapControlStateToVisualCue,
} from '../protocol/types';
import {
  adaptNativePoseFrame,
  inferSceneFromServerHello,
  mapStudioDragIkToNative,
  mapStudioEntityToNative,
  mapStudioParamToNativePayload,
  studioPosToMujoco,
} from '../protocol/liveAdapter';
import { ActuaWsClient, WsClientSnapshot, WsConnectionStatus } from '../protocol/wsClient';
import { OfflineReplayEngine } from '../sim/replayEngine';
import { SCENE_LIST, getSceneById, getSceneForMode } from '../sim/scenes';
import { SceneDefinition, SimFrame } from '../sim/types';
import { JointTelemetryPanel } from '../telemetry/jointTelemetry';
import { renderSparkline } from '../telemetry/sparklines';
import { TimelineDAGStore } from '../timeline/dagStore';
import { clientXToTimelineTime, renderTimelineDAGCanvas } from '../timeline/timelineCanvas';
import {
  buildOfflineDatasetPreviewExport,
  downloadHtmlSnapshot,
  downloadJsonSnapshot,
  generateStandaloneHtmlSnapshot,
} from '../viewer/exporter';
import { ParsedViewerConfig, buildViewerShareUrl } from '../viewer/viewerMode';
import { RobotCameraPipController } from '../viewport/cameraPip';
import { DragIkController } from '../viewport/dragIk';
import { OrientationCompass } from '../viewport/orientationCompass';
import { SceneGraphVisibilityFlags } from '../viewport/sceneGraphRenderer';
import {
  CameraPreset,
  PhysicsOverlayFlags,
  ThreeViewport,
  ViewportTool,
} from '../viewport/threeViewport';
import { buildInterventionDiffExportCard } from './diffExportPanel';
import { setButtonIconAndLabel, svgIconMarkup } from './icons';
import { JointControlPanel } from './jointControlPanel';
import { computeResponsiveWorkspaceLayout } from './layout';
import { DEFAULT_PARAM_COMMIT_DEBOUNCE_MS, ParamSliderPanel } from './paramSliders';
import { SceneTreePanel } from './sceneTreePanel';
import {
  canExecuteDragIkShortcut,
  canExecuteShortcut,
  canExecuteWriteAction,
  escapeHtml,
  formatCompactProvenanceLabel,
  formatProvenanceLabel,
  formatSafeTime,
  hasSystemShortcutModifier,
  sanitizeEventCategory,
  sanitizeOrigin,
} from './sanitize';
import { ThemeManager } from './theme';

export type RightRailTab = 'controls' | 'telemetry' | 'events';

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
  const safe = Number.isFinite(t_s) ? Math.max(0, t_s) : 0;
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  const ms = Math.floor((safe - Math.floor(safe)) * 1000);
  return `${String(mins).padStart(2, '0')}:${String(secs).padStart(2, '0')}.${String(ms).padStart(3, '0')}`;
}

/**
 * P1-3 pure coordinate mapper for outgoing `drag_perturb` WS interventions:
 * - When `isSceneGraphActive === true`: completely bypasses legacy `mapStudioEntityToNative()`
 *   and `liveZOffsetM` (+0.725m offset); maps `targetPos` via `worldToMujocoLocal()` (or pure
 *   rotation `[x, -z, y]`) and `deltaPos` via pure rotation `[dx, -dz, dy]`.
 * - When `isSceneGraphActive === false`: preserves legacy M1–M3 Scene A/B/C adapter path.
 */
export function mapDragPerturbToWire(params: {
  isSceneGraphActive: boolean;
  entityId: string;
  sceneId: SceneId;
  targetPos: Vec3;
  deltaPos: Vec3;
  liveZOffsetM: number;
  worldToMujocoLocal?: (worldPos: Vec3) => Vec3;
}): { entity: string; target_pos: Vec3; delta_pos: Vec3 } {
  const nativeDelta: Vec3 = [params.deltaPos[0], -params.deltaPos[2], params.deltaPos[1]];
  if (params.isSceneGraphActive) {
    const targetMj: Vec3 = params.worldToMujocoLocal
      ? params.worldToMujocoLocal(params.targetPos)
      : [params.targetPos[0], -params.targetPos[2], params.targetPos[1]];
    return {
      entity: params.entityId,
      target_pos: [
        Number(targetMj[0].toFixed(4)),
        Number(targetMj[1].toFixed(4)),
        Number(targetMj[2].toFixed(4)),
      ],
      delta_pos: nativeDelta,
    };
  }
  return {
    entity: mapStudioEntityToNative(params.entityId, params.sceneId),
    target_pos: studioPosToMujoco(params.targetPos, params.liveZOffsetM),
    delta_pos: nativeDelta,
  };
}

/**
 * P1-3 pure coordinate mapper for outgoing `apply_impulse` WS interventions:
 * - SceneGraph mode keeps native MuJoCo body name and pure rotation `[jx, -jz, jy]`.
 * - Legacy mode maps Studio entity IDs via `mapStudioEntityToNative()`.
 */
export function mapImpulseToWire(params: {
  isSceneGraphActive: boolean;
  entityId: string;
  sceneId: SceneId;
  impulseNs: Vec3;
}): { entity: string; impulse_ns: Vec3 } {
  return {
    entity: params.isSceneGraphActive
      ? params.entityId
      : mapStudioEntityToNative(params.entityId, params.sceneId),
    impulse_ns: [params.impulseNs[0], -params.impulseNs[2], params.impulseNs[1]],
  };
}

/**
 * P2-3b helper: keeps the active v0.2 SceneGraph preset title in `#exportTitleText`
 * instead of clobbering it with the legacy fallback scene title during `syncAllStaticUi()`.
 */
export function resolveExportTitleText(
  currentSceneGraph: Pick<SceneGraphPayload, 'scene_name'> | null,
  currentScene: Pick<SceneDefinition, 'exportTitle'>
): string {
  return currentSceneGraph && currentSceneGraph.scene_name.trim().length > 0
    ? currentSceneGraph.scene_name
    : currentScene.exportTitle;
}

/**
 * P1-3: Returns true when WS status transitions out of a live/connecting/reconnecting
 * session into `offline_demo`, signaling that live-only UI state (pending export,
 * server diff/export result, pose frame, PiP cache) must be cleared immediately.
 */
export function shouldResetLiveSessionOnWsStatus(
  prevStatus: WsConnectionStatus,
  nextStatus: WsConnectionStatus
): boolean {
  return prevStatus !== 'offline_demo' && nextStatus === 'offline_demo';
}

/**
 * P2-2: Synchronizes DragIkController with server-initiated HUMAN_TAKEOVER control
 * state transitions while strictly enforcing Standalone Viewer read-only mode.
 */
export function syncDragIkForControlState(
  dragIk: DragIkController,
  controlState: ControlState,
  viewMode: 'workspace' | 'export',
  initialEePos: Vec3,
  initialGripperOpen: number
): 'activated' | 'deactivated' | 'unchanged' {
  if (viewMode === 'export') {
    if (dragIk.isActive()) {
      dragIk.deactivate();
      return 'deactivated';
    }
    return 'unchanged';
  }
  if (controlState === 'HUMAN_TAKEOVER') {
    if (!dragIk.isActive()) {
      return dragIk.activate(initialEePos, initialGripperOpen) ? 'activated' : 'unchanged';
    }
    return 'unchanged';
  }
  if (dragIk.isActive()) {
    dragIk.deactivate();
    return 'deactivated';
  }
  return 'unchanged';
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
  private apiClient: ActuaApiClient;
  private dagStore: TimelineDAGStore;
  private viewport!: ThreeViewport;
  private orientationCompass!: OrientationCompass;
  private sceneTreePanel!: SceneTreePanel;
  private jointControlPanel!: JointControlPanel;
  private paramPanel!: ParamSliderPanel;
  private pipController!: RobotCameraPipController;
  private jointTelemetryPanel!: JointTelemetryPanel;

  private currentScene: SceneDefinition;
  private currentSceneGraph: SceneGraphPayload | null = null;
  private currentSceneGraphIsLive = false;
  private activePresetId = 'franka_panda';
  private availablePresets: ScenePresetInfo[] = [...BUILTIN_MODEL_PRESETS];
  private sceneGraphFlags: SceneGraphVisibilityFlags = {
    visual: true,
    collision: false,
    wireframe: false,
    joints: false,
  };
  private activeRightTab: RightRailTab = 'controls';
  private unreadEventsCount = 0;
  private offlineJointQpos: Record<string, number> = {};
  private sceneFetchAbort: AbortController | null = null;
  private inFlightSceneGraphHash: string | null = null;
  private contextHintTimer: ReturnType<typeof setTimeout> | null = null;
  private dragDropDepth = 0;

  private currentMode: StudioMode;
  private viewMode: 'workspace' | 'export';
  private preferredPerturbBranchId: string | null;
  private playing = true;
  private speed = 1.0;
  private tool: ViewportTool = 'push';
  private overlays: PhysicsOverlayFlags;
  private selectedEntityId: string;
  private hiddenEntities = new Set<string>();
  private takeoverStartS: number | null = null;
  private takeoverElapsedS = 0;
  private hoverSparkTimeS: number | null = null;
  private livePoseFrame: PoseFrameMsg | null = null;
  private liveZOffsetM = 0;
  private liveSimStep = 0;
  private liveFrameHistory: SimFrame[] = [];
  private dragIk = new DragIkController();
  private handoffBlendMs = DEFAULT_HANDOFF_BLEND_MS;
  private wasTakeoverHandoffPending = false;
  private liveHumanDiff: HumanDiffReadyMsg | null = null;
  private latestExportResult: ExportResultMsg | null = null;
  private exportPendingFormat: DatasetExportFormat | null = null;
  private includeCameras = true;
  private diffSentConfirmed = false;
  private focusDiffCardOnNextRender = false;
  private diffHighlightTimer: ReturnType<typeof setTimeout> | null = null;
  private lastWsStatus: WsConnectionStatus = 'offline_demo';

  private rafId: number | null = null;
  private lastLoopMs = 0;
  private fpsAccum = 0;
  private fpsFrames = 0;
  private displayedFps = 60;
  private telemetryTick = 0;
  private scrubbing = false;
  private toastTimer: ReturnType<typeof setTimeout> | null = null;
  private resizeTimer: ReturnType<typeof setTimeout> | null = null;

  private unsubscribeDag: (() => void) | null = null;
  private unsubscribeTheme: (() => void) | null = null;
  private boundKeyDown: (e: KeyboardEvent) => void;

  constructor(root: HTMLElement, config: ParsedViewerConfig) {
    this.root = root;
    this.themeManager = new ThemeManager(config.theme ?? undefined);

    this.currentScene = config.sceneId
      ? getSceneById(config.sceneId)
      : config.mode
        ? getSceneForMode(config.mode)
        : getSceneById('scene_c_tabletop_grasp');
    this.currentMode = config.mode ?? this.currentScene.mode;
    this.activePresetId =
      this.currentMode === 'A'
        ? 'physics_ramp'
        : this.currentMode === 'B'
          ? 'iso_flange_cad'
          : 'franka_panda';
    this.viewMode = config.isStandalone ? 'export' : 'workspace';
    this.overlays = { ...MODE_DEFAULT_OVERLAYS[this.currentMode] };
    if (config.ghost !== null) this.overlays.ghost = config.ghost;
    this.tool = MODE_DEFAULT_TOOL[this.currentMode];
    this.selectedEntityId = this.currentScene.defaultSelectedEntity;

    this.dagStore = new TimelineDAGStore(this.currentScene);
    this.preferredPerturbBranchId =
      config.branchId && config.branchId !== 'main' ? config.branchId : null;
    if (config.branchId) {
      this.dagStore.selectBranch(config.branchId);
    }

    const wsUrl = config.wsUrl ?? 'ws://127.0.0.1:7310/ws/studio';
    this.wsClient = new ActuaWsClient({ url: wsUrl });
    this.apiClient = new ActuaApiClient();
    this.apiClient.setBaseUrlFromWsUrl(wsUrl);
    this.dragIk.setReadOnly(this.viewMode === 'export');

    this.boundKeyDown = (e: KeyboardEvent) => this.handleKeyDown(e);

    this.renderShellMarkup();
    this.applyDocumentAttributes();
    this.applyResponsiveRailDefaults();
    this.initParamPanel();
    this.initSceneTreeAndControls();
    this.initEmbodiedPanels();
    this.initViewport();
    this.bindEvents();
    this.setupSubscriptions();

    // P2-5: Immediately synchronize read-only write-entry disabled state on direct `?mode=viewer` startup
    this.syncReadOnlyWriteControls();

    // Load high-fidelity v0.2 SceneGraph fixture immediately so offline Demo & startup use full PBR pipeline
    this.applyLoadedSceneGraph(getOfflineSceneGraphForPreset(this.activePresetId), true);

    if (config.wsUrl) {
      this.wsClient.connect(config.wsUrl);
      void this.refreshPresetsFromServer();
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
        `<option value="${escapeHtml(s.id)}" ${s.id === this.currentScene.id ? 'selected' : ''}>${escapeHtml(s.mode)} · ${escapeHtml(s.filename)}</option>`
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
            <button class="model-switcher-btn" id="btnModelSwitcher" title="Switch robot / CAD preset or import local model">
              <span id="activeModelLabel">▾ Franka Emika Panda (7-DoF)</span>
            </button>
            <select class="scene-select" id="sceneSelect" aria-label="Scene Selector" style="display:none;">${sceneOptions}</select>
            <input type="file" id="localModelFileInput" multiple accept=".xml,.mjcf,.urdf,.stl,.obj,.glb,.gltf,.actua,.zip" style="display:none;" />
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
            <button class="btn-subtle" id="btnToggleLeftRail" aria-label="Toggle Left Inspector Panel" aria-expanded="true" title="Toggle Inspector Rail ([)">${svgIconMarkup('rail-left', 14)}</button>
            <button class="btn-subtle" id="btnToggleRightRail" aria-label="Toggle Right Telemetry Panel" aria-expanded="true" title="Toggle Telemetry Rail (])">${svgIconMarkup('rail-right', 14)}</button>
            <div class="rt-badge mono" title="Simulation speed & live viewport FPS">
              <span class="pulse-dot" id="rtDot"></span>
              <span id="rtLabel">1.0x · 60 Hz</span>
            </div>
            <button class="authority-badge preview mono" id="btnAuthority" title="Data source & 200ms authority handoff">
              <span class="pulse-dot cyan" id="authDot"></span>
              <span id="authLabel">Preview · Offline</span>
            </button>
            <button class="btn-subtle" id="btnToggleTheme" title="Toggle Dark / Light theme">${svgIconMarkup('moon', 13)}<span>Dark</span></button>
            <button class="btn-subtle" id="btnResetCam" aria-label="Reset 3D camera" title="Reset 3D camera (R)">${svgIconMarkup('reset', 14)}</button>
            <button class="btn-subtle" id="btnViewerPreview" title="Zero-Chrome Standalone Viewer preview">Viewer</button>
            <button class="btn-accent" id="btnExportHtml" title="Download self-contained interactive HTML replay">↗ Export HTML</button>
          </div>
        </header>

        <div class="workspace-body">
          <aside class="left-rail" id="leftRail">
            <div class="panel-section grow">
              <div class="section-header">
                <span class="micro-label">Scene Tree</span>
                <div style="display:flex;align-items:center;gap:6px;">
                  <span class="mono" style="font-size:10px;color:var(--text-muted);" id="entityCount">0 bodies</span>
                  <button class="icon-btn-xs" id="btnCollapseLeft" aria-label="Collapse Left Inspector" title="Collapse left rail ([)">‹</button>
                </div>
              </div>
              <div class="scroll-area" style="padding:0;" id="sceneTreeContainer"></div>
            </div>
          </aside>

          <main class="viewport-wrap" id="viewportWrap" data-control-state="POLICY_AUTONOMOUS">
            <div class="viewport-canvas-host" id="viewportCanvasHost"></div>
            <div class="impulse-hud hud-glass" id="impulseHud"></div>

            <!-- Global Drag & Drop Model Import Overlay -->
            <div class="drop-overlay" id="dropOverlay">
              <div class="drop-overlay-title">Drop to Load in Actua Physics Engine</div>
              <div class="drop-overlay-sub">Supported: MJCF (.xml) · URDF (.urdf/.zip) · 3D Mesh (.glb / .stl) · Scene (.actua)</div>
            </div>

            <!-- Always-accessible edge restore tabs when side rails are collapsed -->
            <button class="rail-restore-tab left hud-glass" id="btnRestoreLeftRail" aria-label="Expand Left Inspector Panel" title="Expand Left Inspector ([)">›</button>
            <button class="rail-restore-tab right hud-glass" id="btnRestoreRightRail" aria-label="Expand Right Telemetry Panel" title="Expand Right Telemetry (])">‹</button>

            <div class="tool-dock hud-glass" role="toolbar" aria-label="Viewport Tools">
              <button class="tool-btn" data-tool="select" title="Select / Inspect (V)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M3 2L13 8.2L8.4 9.2L6.8 13.8L3 2Z" stroke="currentColor" stroke-width="1.4" stroke-linejoin="round"/></svg>
                <span class="tool-key">V</span>
              </button>
              <button class="tool-btn" data-tool="push" title="Drag / Perturb Dynamic Body (G)">
                <svg width="14" height="14" viewBox="0 0 16 16" fill="none"><path d="M8 2V14M2 8H14M8 2L6 4M8 2L10 4M8 14L6 12M8 14L10 12M2 8L4 6M2 8L4 10M14 8L12 6M14 8L12 10" stroke="currentColor" stroke-width="1.3" stroke-linecap="round"/></svg>
                <span class="tool-key">G</span>
              </button>
              <button class="tool-btn" data-tool="force" title="Pull Force / Impulse Vector (Shift+F or Alt+Drag)">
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

            <!-- v0.2 Compact Viewport Inspect Bar (SimDesigner §2.3) -->
            <div class="viewport-inspect-bar" id="viewportInspectBar">
              <div class="inspect-group hud-glass" role="group" aria-label="Viewport Layer Overlays">
                <button class="inspect-btn on" data-sg-layer="visual" title="Toggle PBR Visual Mesh (1)">Visual</button>
                <button class="inspect-btn" data-sg-layer="collision" title="Toggle Collision Overlay (2)">Collision</button>
                <button class="inspect-btn" data-sg-layer="wireframe" title="Toggle Topology Wireframe (3)">Wire</button>
                <button class="inspect-btn" data-sg-layer="joints" title="Toggle Joint Axes & Limits (4)">Joints</button>
                <button class="inspect-btn" data-ov="forces" title="Toggle Contact Force Vectors (5)">Contacts</button>
                <button class="inspect-btn" data-ov="com" title="Toggle Center of Mass Marker (6)">CoM</button>
              </div>
              <div class="inspect-group hud-glass" role="group" aria-label="Camera Presets">
                <button class="inspect-btn fit-btn" id="btnFitView" title="Fit Model to View (F)">${svgIconMarkup('fit', 13)}<span>Fit (F)</span></button>
                <button class="inspect-btn" data-cam-preset="iso" title="Isometric 3/4 View (Shift+1)">Iso</button>
                <button class="inspect-btn" data-cam-preset="top" title="Top Orthographic View (Shift+2)">Top</button>
                <button class="inspect-btn" data-cam-preset="front" title="Front View (Shift+3)">Front</button>
                <button class="inspect-btn" data-cam-preset="side" title="Side View (Shift+4)">Side</button>
              </div>
            </div>

            <!-- 68x68px Interactive XYZ Navigation Compass -->
            <canvas class="orientation-compass" id="orientationCompass" width="68" height="68" title="Click XYZ axis ball to align camera"></canvas>

            <div class="takeover-banner" id="takeoverBanner">
              <span class="takeover-dot"></span>
              <span style="font-weight:600;font-size:11px;" id="takeoverBannerTitle">HUMAN TAKEOVER ACTIVE</span>
              <span class="mono" style="font-size:11px;opacity:0.88;" id="takeoverBannerTimer">0.00s</span>
              <span class="takeover-ik-hint" id="takeoverIkHint">WASDQE · Space Grip: 65%</span>
              <div class="handoff-progress-track" id="handoffProgressTrack" aria-label="Handoff blending progress">
                <div class="handoff-progress-fill" id="handoffProgressFill"></div>
              </div>
              <button class="handback-btn" id="btnHandBack">Hand Back (Shift+T · 200ms)</button>
            </div>

            <!-- Transient 2.5s auto-fading tool hint toast -->
            <div class="context-pill hud-glass" id="contextPill">
              <span style="color:var(--sem-human);font-weight:600;" id="contextLabel">HINT</span>
              <span id="contextText">Drag dynamic bodies to perturb &amp; fork · Orbit on background</span>
            </div>

            <div class="pip-window hud-glass collapsed" id="pipWindow">
              <div class="pip-header" id="pipDragHandle">
                <div class="pip-status">
                  <span class="pip-status-dot"></span>
                  <span class="pip-policy-name" id="pipPolicyName">π0-fast</span>
                  <span class="pip-metrics" id="pipPolicyHz">20 Hz</span>
                </div>
                <div class="pip-actions">
                  <button class="takeover-mini-btn" id="btnPipTakeover" title="Human Takeover (T)">Takeover</button>
                  <button class="icon-btn-xs" id="btnPipDock" aria-label="Dock PiP to right rail" title="Dock PiP to right rail">${svgIconMarkup('pin', 12)}</button>
                  <button class="icon-btn-xs" id="btnPipCollapse" aria-expanded="false" title="Expand/collapse Robot Camera PiP">▸</button>
                </div>
              </div>
              <div class="pip-body">
                <div class="pip-tabs">
                  <button class="pip-tab active" data-pip-cam="wrist">Wrist</button>
                  <button class="pip-tab" data-pip-cam="third">3rd</button>
                  <button class="pip-tab" data-pip-cam="depth">Depth</button>
                  <button class="pip-colormap-btn" id="btnPipColormap" title="Switch Turbo / Viridis depth colormap">Turbo</button>
                </div>
                <div class="pip-canvas-wrap">
                  <canvas id="pipCanvas" width="236" height="110"></canvas>
                  <div class="pip-overlay-tag" id="pipCamTag">WRIST · 224×224</div>
                </div>
                <div class="pip-footer-badges" style="padding:3px 6px;">
                  <span class="pip-chip" id="pipChunkBadge" style="display:none;">Chunk 00/16</span>
                  <span class="pip-chip" id="pipClockBadge" style="display:none;">LOCKSTEP</span>
                  <span class="pip-chip state" id="pipStateBadge">AUTONOMOUS</span>
                  <span class="pip-chip provenance" id="pipProvenanceBadge">Preview</span>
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
                <div style="display:flex;align-items:center;gap:8px;">
                  <span style="font-weight:600;font-size:12.5px;" id="exportTitleText">Actua Interactive Replay</span>
                  <span class="provenance-pill" id="exportProvenanceBadge">Preview</span>
                </div>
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
              <button class="btn-subtle" id="btnExportTheme" aria-label="Toggle theme" title="Toggle theme">${svgIconMarkup('moon', 13)}</button>
              <button class="btn-subtle" id="btnShareViewerUrl" aria-label="Copy Standalone Viewer URL" title="Copy Standalone Viewer URL">${svgIconMarkup('link', 13)}</button>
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
                <button class="play-btn primary" id="expPlayBtn" aria-label="Play or Pause">${svgIconMarkup('pause', 13)}</button>
                <div class="export-progress-track" id="expProgressTrack">
                  <div class="export-progress-fill" id="expProgressFill"></div>
                </div>
              </div>
            </div>
          </main>

          <aside class="right-rail" id="rightRail">
            <!-- v0.2 3-Tab Right Drawer Header (SimDesigner §2.4) -->
            <div class="right-tab-bar" id="rightTabBar">
              <div class="right-tabs" role="tablist" aria-label="Right Inspector Tabs">
                <button class="right-tab-btn active" role="tab" aria-selected="true" data-right-tab="controls">Controls</button>
                <button class="right-tab-btn" role="tab" aria-selected="false" data-right-tab="telemetry">Telemetry</button>
                <button class="right-tab-btn" role="tab" aria-selected="false" data-right-tab="events">
                  <span>Events</span>
                  <span class="tab-unread-badge mono" id="eventsTabBadge">0</span>
                </button>
              </div>
              <button class="icon-btn-xs" id="btnCollapseRight" aria-label="Collapse Right Panel" title="Collapse right rail (])">›</button>
            </div>

            <!-- TAB 1: Dynamic N-DoF Joint Controls + Collapsible Physics Params -->
            <div class="right-tab-pane active" id="paneControls" data-tab-pane="controls">
              <div class="controls-pane-inner" id="jointControlsContainer"></div>
              <details class="physics-params-accordion" id="physicsParamsAccordion">
                <summary>
                  <span>▸ Live Physics Params (g, μ, e)</span>
                  <button class="btn-subtle" style="height:20px;padding:0 6px;font-size:10px;" id="btnResetAllParams">${svgIconMarkup('reset', 11)}<span>Reset</span></button>
                </summary>
                <div class="param-list" id="paramList"></div>
              </details>
            </div>

            <!-- TAB 2: Live Telemetry Sparklines + Joint/Grasp Diagnostics + Docked PiP Host -->
            <div class="right-tab-pane" id="paneTelemetry" data-tab-pane="telemetry">
              <div class="panel-section">
                <div class="section-header">
                  <span class="micro-label">Live Telemetry</span>
                  <span class="mono" style="font-size:9.5px;color:var(--text-muted);">SOLID: ACTIVE · DASH: BASE</span>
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

              <div class="panel-section" id="jointTelemetrySection">
                <div class="section-header">
                  <span class="micro-label">Joint &amp; Grasp Diagnostics</span>
                  <span class="mono" style="font-size:9.5px;color:var(--text-muted);" id="jointSourceTag">9-DoF · Franka</span>
                </div>
                <div class="joint-telemetry-body" id="jointTelemetryBody"></div>
              </div>

              <div class="pip-docked-host" id="pipDockedHost"></div>
            </div>

            <!-- TAB 3: Events & Intervention Diff + Dataset Export -->
            <div class="right-tab-pane" id="paneEvents" data-tab-pane="events">
              <div class="panel-section grow">
                <div class="section-header">
                  <span class="micro-label">Events &amp; Intervention Diff</span>
                  <span class="mono" style="font-size:10px;color:var(--sem-human);" id="eventBadge">DIFF READY</span>
                </div>
                <div class="scroll-area">
                  <div class="event-list" id="eventList"></div>
                </div>
              </div>
            </div>
          </aside>
        </div>

        <footer class="timeline-dock" id="timelineDock">
          <div class="timeline-controls">
            <div class="tl-left">
              <button class="play-btn" id="btnStepBack" aria-label="Step back" title="Step back (←)">${svgIconMarkup('step-back', 12)}</button>
              <button class="play-btn primary" id="btnPlayPause" aria-label="Play or Pause" title="Play / Pause (Space)">${svgIconMarkup('pause', 13)}</button>
              <button class="play-btn" id="btnStepFwd" aria-label="Step forward" title="Step forward (→)">${svgIconMarkup('step-fwd', 12)}</button>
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
              <button class="btn-subtle active-human" id="btnGhostToggle">${svgIconMarkup('ghost-on', 12)}<span>Ghost Diff: ON</span></button>
            </div>

            <div class="tl-right">
              <button class="btn-subtle" id="btnForkNow" title="Fork a new branch at playhead">${svgIconMarkup('branch', 12)}<span>Fork</span></button>
              <button class="btn-subtle" id="btnRevertMain" title="Switch back to main baseline">${svgIconMarkup('reset', 12)}<span>Revert Main</span></button>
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

      <!-- Model Switcher Popover (v0.2 Zero-Friction Model Entry) -->
      <div class="model-switcher-popover hud-glass" id="modelSwitcherPopover">
        <div style="display:flex;justify-content:space-between;align-items:center;">
          <span class="micro-label">Models &amp; Presets</span>
          <button class="icon-btn-xs" id="btnCloseModelPopover">✕</button>
        </div>
        <div class="model-preset-list" id="modelPresetList"></div>
        <button class="model-import-btn" id="btnImportLocalModel">
          + Import Local Model (.xml / .urdf / .stl / .glb / .actua)
        </button>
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
        <input class="ws-input" id="wsUrlInput" type="text" value="${escapeHtml(this.wsClient.getSnapshot().url)}" aria-label="WebSocket URL" />
        <div class="ws-actions">
          <button class="btn-accent" style="flex:1;justify-content:center;" id="btnWsConnect">Connect Live WS</button>
          <button class="btn-subtle" style="flex:1;justify-content:center;" id="btnWsOffline">Offline Demo</button>
        </div>
        <div class="ws-blend-row">
          <span>Handoff Blend</span>
          <input
            type="range"
            id="wsBlendSlider"
            min="${MIN_HANDOFF_BLEND_MS}"
            max="${MAX_HANDOFF_BLEND_MS}"
            step="25"
            value="${DEFAULT_HANDOFF_BLEND_MS}"
            aria-label="Handoff blend duration in milliseconds"
          />
          <span class="mono" id="wsBlendLabel">${DEFAULT_HANDOFF_BLEND_MS}ms</span>
        </div>
        <button class="btn-subtle" style="width:100%;justify-content:center;" id="btnSimulateHandoff">
          ⇄ Demo 200ms Blend (Preview)
        </button>
      </div>

      <div class="toast hud-glass" id="toast"></div>
    `;
  }

  private applyDocumentAttributes(): void {
    document.documentElement.dataset.mode = this.currentMode;
    document.documentElement.dataset.view = this.viewMode;
  }

  private applyResponsiveRailDefaults(): void {
    const layout = computeResponsiveWorkspaceLayout(
      window.innerWidth,
      window.innerHeight,
      this.currentMode
    );
    this.setRailCollapsed('left', layout.defaultLeftCollapsed, false);
    this.setRailCollapsed('right', layout.defaultRightCollapsed, false);
  }

  private initSceneTreeAndControls(): void {
    this.sceneTreePanel = new SceneTreePanel(
      this.q('#sceneTreeContainer'),
      {
        onSelectBody: (bodyId, bodyName) => {
          this.selectedEntityId = bodyName;
          this.viewport.sceneGraphRenderer.setSelectedBody(bodyId);
          this.viewport.setSelectedEntity(bodyName);
          this.viewport.markDirty(false);
          this.updateProbeHint(false);
        },
        onFocusBody: (bodyId) => {
          this.viewport.focusBody(bodyId, true);
        },
        onToggleVisibility: (bodyId, nextVisible) => {
          this.viewport.sceneGraphRenderer.setBodyVisibility(bodyId, nextVisible);
          this.viewport.markDirty(true);
        },
        onIsolateBody: (bodyId) => {
          const nextIso = this.viewport.sceneGraphRenderer.isolateBody(bodyId);
          this.viewport.markDirty(true);
          this.sceneTreePanel.setVisibilityState(
            this.viewport.sceneGraphRenderer.getHiddenBodyIds(),
            nextIso
          );
          this.showToast(nextIso !== null ? 'Isolated selected body subtree (Alt+Click to restore)' : 'Restored all bodies');
        },
      },
      this.q('#entityCount')
    );

    this.jointControlPanel = new JointControlPanel(
      this.q('#jointControlsContainer'),
      {
        onJointTargetChange: (targets) => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          for (const [k, v] of Object.entries(targets)) {
            this.offlineJointQpos[k] = v;
          }
          if (this.wsClient.isLiveConnected()) {
            this.wsClient.sendSetJointTargets({
              targets,
              branch_id: this.dagStore.getActiveBranch().id,
            });
          } else if (this.currentSceneGraph) {
            const poses = evaluateSceneGraphFK(this.currentSceneGraph, this.offlineJointQpos);
            this.viewport.applySceneGraphPosesF32(poses);
          }
        },
        onResetHome: () => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          this.offlineJointQpos = this.jointControlPanel.applyHomeLocal();
          if (this.wsClient.isLiveConnected()) {
            // Send exact unit-variant wire message `{ "type": "reset_home" }` for actua-server
            this.wsClient.sendResetHome();
          } else if (this.currentSceneGraph) {
            const poses = evaluateSceneGraphFK(this.currentSceneGraph, this.offlineJointQpos);
            this.viewport.applySceneGraphPosesF32(poses);
          }
          this.showToast('Reset robot to Home Pose');
        },
        onResetZero: () => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          this.offlineJointQpos = this.jointControlPanel.applyZeroLocal();
          if (this.wsClient.isLiveConnected()) {
            if (Object.keys(this.offlineJointQpos).length > 0) {
              this.wsClient.sendSetJointTargets({
                targets: this.offlineJointQpos,
                branch_id: this.dagStore.getActiveBranch().id,
              });
            }
          } else if (this.currentSceneGraph) {
            const poses = evaluateSceneGraphFK(this.currentSceneGraph, this.offlineJointQpos);
            this.viewport.applySceneGraphPosesF32(poses);
          }
          this.showToast('Zeroed all joint targets');
        },
        onSelectIkTarget: (targetName) => {
          this.showToast(`Drag-IK target: ${targetName || 'default EE'}`);
        },
        onToggleDragIk: () => {
          this.toggleTakeover();
        },
      }
    );
    this.jointControlPanel.setReadOnly(this.viewMode === 'export');
  }

  private initEmbodiedPanels(): void {
    this.pipController = new RobotCameraPipController(
      {
        pipWindow: this.q('#pipWindow'),
        dragHandle: this.q('#pipDragHandle'),
        viewportWrap: this.q('#viewportWrap'),
        canvas: this.q<HTMLCanvasElement>('#pipCanvas'),
        tagEl: this.q('#pipCamTag'),
        collapseBtn: this.q<HTMLButtonElement>('#btnPipCollapse'),
        colormapBtn: this.q<HTMLButtonElement>('#btnPipColormap'),
        policyNameEl: this.q('#pipPolicyName'),
        policyMetricsEl: this.q('#pipPolicyHz'),
        chunkBadgeEl: this.q('#pipChunkBadge'),
        clockBadgeEl: this.q('#pipClockBadge'),
        stateBadgeEl: this.q('#pipStateBadge'),
        provenanceBadgeEl: this.q('#pipProvenanceBadge'),
        viewTabs: this.root.querySelectorAll<HTMLButtonElement>('[data-pip-cam]'),
        dockBtn: this.q<HTMLButtonElement>('#btnPipDock'),
        dockHost: this.q('#pipDockedHost'),
      },
      {
        defaultCollapsed: true,
        onDockChange: (docked) => {
          if (docked) {
            this.setRightTab('telemetry');
            this.setRailCollapsed('right', false, true);
          }
        },
      }
    );
    this.jointTelemetryPanel = new JointTelemetryPanel(this.q('#jointTelemetryBody'));
  }

  private setRailCollapsed(side: 'left' | 'right', collapsed: boolean, triggerResize = true): void {
    const rail = this.q(side === 'left' ? '#leftRail' : '#rightRail');
    const topBtn = this.q(side === 'left' ? '#btnToggleLeftRail' : '#btnToggleRightRail');
    const edgeTab = this.q(side === 'left' ? '#btnRestoreLeftRail' : '#btnRestoreRightRail');

    rail.classList.toggle('collapsed', collapsed);
    topBtn.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    edgeTab.classList.toggle('visible', collapsed);

    if (triggerResize) {
      if (this.resizeTimer) clearTimeout(this.resizeTimer);
      this.resizeTimer = setTimeout(() => {
        this.resizeTimer = null;
        this.viewport.resize();
      }, 200);
    }
  }

  private toggleRail(side: 'left' | 'right'): void {
    const rail = this.q(side === 'left' ? '#leftRail' : '#rightRail');
    this.setRailCollapsed(side, !rail.classList.contains('collapsed'), true);
  }

  private initParamPanel(): void {
    this.paramPanel = new ParamSliderPanel(
      this.q('#paramList'),
      {
        onPreview: (key, nextVal) => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          this.dagStore.updateParamPreview(key, nextVal);
          if (key === 'slope_deg') {
            this.viewport.updateRampSlope(nextVal);
          }
        },
        onCommit: (key, fromVal, toVal) => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          const spec = this.currentScene.params.find((p) => p.key === key);
          const br = this.dagStore.commitParamChange(key, fromVal, toVal);
          const nativeParam = mapStudioParamToNativePayload(
            key,
            fromVal,
            toVal,
            this.currentScene.id,
            this.currentScene.primaryDynamicEntity
          );
          this.wsClient.sendIntervention({
            action: 'set_param',
            branch: br.id,
            at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
            entity: nativeParam.entity,
            payload: nativeParam.payload,
          });
          const precision = spec?.precision ?? 2;
          this.showToast(`Param ${key} = ${toVal.toFixed(precision)} · Committed ◆ on ${br.name}`);
        },
        onReset: (key, curVal, defaultVal) => {
          if (!canExecuteWriteAction(this.viewMode)) return;
          const br = this.dagStore.commitParamChange(key, curVal, defaultVal);
          const nativeParam = mapStudioParamToNativePayload(
            key,
            curVal,
            defaultVal,
            this.currentScene.id,
            this.currentScene.primaryDynamicEntity
          );
          this.wsClient.sendIntervention({
            action: 'set_param',
            branch: br.id,
            at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
            entity: nativeParam.entity,
            payload: nativeParam.payload,
          });
          this.showToast(`Reset ${key} to baseline ${defaultVal}`);
        },
      },
      { debounceMs: DEFAULT_PARAM_COMMIT_DEBOUNCE_MS }
    );
  }

  private initViewport(): void {
    const host = this.q<HTMLElement>('#viewportCanvasHost');
    const impulseHud = this.q<HTMLElement>('#impulseHud');
    this.viewport = new ThreeViewport(host, impulseHud, {
      onSelectEntity: (entityId) => {
        this.selectedEntityId = entityId;
        this.viewport.markDirty(false);
        this.renderSceneTree();
        this.updateProbeHint();
      },
      onDragPerturbMove: (entityId, targetPos, deltaPos, meta) => {
        const isRelease = Boolean(meta?.released);
        // P1-2: Always allow spring release frames to reach WS so backend never stays stuck in drag state
        if (!isRelease && !canExecuteWriteAction(this.viewMode)) return;
        const mapped = mapDragPerturbToWire({
          isSceneGraphActive: this.viewport.isSceneGraphActive(),
          entityId,
          sceneId: this.currentScene.id,
          targetPos,
          deltaPos,
          liveZOffsetM: this.liveZOffsetM,
          worldToMujocoLocal: (p) => this.viewport.worldToMujocoLocal(p),
        });
        this.wsClient.sendIntervention({
          action: 'drag_perturb',
          branch: this.dagStore.getActiveBranch().id,
          at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
          entity: mapped.entity,
          payload: {
            target_pos: mapped.target_pos,
            delta_pos: mapped.delta_pos,
            streaming: meta?.streaming ?? true,
            released: isRelease,
          },
        });
      },
      onDragPerturb: (entityId, deltaPos, alreadyReleased = false) => {
        if (!canExecuteWriteAction(this.viewMode)) return;
        const distMm = (Math.hypot(deltaPos[0], deltaPos[1], deltaPos[2]) * 1000).toFixed(1);
        const branch = this.dagStore.recordPerturbation({
          kind: 'drag_perturb',
          entity: entityId,
          deltaPos,
          title: `Displaced ${entityId} (Δd = ${distMm} mm)`,
          description: `Virtual spring-damper perturbation committed to branch.`,
        });
        if (!alreadyReleased) {
          const mapped = mapDragPerturbToWire({
            isSceneGraphActive: this.viewport.isSceneGraphActive(),
            entityId,
            sceneId: this.currentScene.id,
            targetPos: [0, 0, 0],
            deltaPos,
            liveZOffsetM: this.liveZOffsetM,
            worldToMujocoLocal: (p) => this.viewport.worldToMujocoLocal(p),
          });
          this.wsClient.sendIntervention({
            action: 'drag_perturb',
            branch: branch.id,
            at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
            entity: mapped.entity,
            payload: { delta_pos: mapped.delta_pos, streaming: false, released: true },
          });
        }
        this.diffSentConfirmed = false;
        this.showToast(`Perturbed ${entityId} (Δd=${distMm}mm) · Updated ${branch.name}`, '--sem-human');
      },
      onImpulsePerturb: (entityId, impulseNs) => {
        if (!canExecuteWriteAction(this.viewMode)) return;
        const mag = Math.hypot(impulseNs[0], impulseNs[1], impulseNs[2]).toFixed(2);
        const branch = this.dagStore.recordPerturbation({
          kind: 'apply_impulse',
          entity: entityId,
          impulseNs,
          title: `Applied Impulse J = ${mag} N·s → ${entityId}`,
          description: `Step-aligned impulse vector (${impulseNs.map((v) => v.toFixed(2)).join(', ')}) N·s.`,
          category: 'force',
        });
        const mapped = mapImpulseToWire({
          isSceneGraphActive: this.viewport.isSceneGraphActive(),
          entityId,
          sceneId: this.currentScene.id,
          impulseNs,
        });
        this.wsClient.sendIntervention({
          action: 'apply_impulse',
          branch: branch.id,
          at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
          entity: mapped.entity,
          payload: { impulse_ns: mapped.impulse_ns },
        });
        this.diffSentConfirmed = false;
        this.showToast(`Applied impulse J=${mag} N·s on ${entityId}`, '--sem-force');
      },
      onDragIkGizmoTarget: (targetPos, deltaEuler) => {
        if (!canExecuteWriteAction(this.viewMode) || !this.dragIk.isActive()) return;
        const cmd = deltaEuler
          ? this.dragIk.applyGizmoDelta([0, 0, 0], deltaEuler)
          : this.dragIk.setGizmoTarget(targetPos);
        if (cmd) this.handleDragIkTarget(cmd);
      },
      onInteractionStateChange: (dragging, mode) => {
        if (!canExecuteWriteAction(this.viewMode)) return;
        if (mode === 'drag_ik') return;
        const curState = this.wsClient.getSnapshot().controlState;
        if (curState !== 'HUMAN_TAKEOVER' && curState !== 'FAULT_ESTOP') {
          this.wsClient.setLocalControlState(
            dragging ? 'POLICY_UNDER_PERTURBATION' : 'POLICY_AUTONOMOUS'
          );
        }
      },
    });

    const active = this.dagStore.getActiveBranch();
    this.viewport.loadScene(this.currentScene, active.params.slope_deg ?? 25);
    this.dragIk.setCoordinateFrame('three_y_up');
    this.viewport.setTool(this.tool);
    this.viewport.setOverlays(this.overlays);

    this.orientationCompass = new OrientationCompass(
      this.q<HTMLCanvasElement>('#orientationCompass'),
      (axis) => {
        this.viewport.setCameraPreset(axis);
      }
    );
  }

  private setRightTab(tab: RightRailTab): void {
    this.activeRightTab = tab;
    if (tab === 'events') {
      this.unreadEventsCount = 0;
      this.syncEventsUnreadBadge();
    }
    this.root.querySelectorAll<HTMLButtonElement>('[data-right-tab]').forEach((btn) => {
      const isAct = btn.dataset.rightTab === tab;
      btn.classList.toggle('active', isAct);
      btn.setAttribute('aria-selected', isAct ? 'true' : 'false');
    });
    this.root.querySelectorAll<HTMLElement>('[data-tab-pane]').forEach((pane) => {
      pane.classList.toggle('active', pane.dataset.tabPane === tab);
    });
  }

  private syncEventsUnreadBadge(): void {
    const badge = this.q('#eventsTabBadge');
    badge.textContent = String(this.unreadEventsCount);
    badge.classList.toggle('visible', this.unreadEventsCount > 0 && this.activeRightTab !== 'events');
  }

  private applyLoadedSceneGraph(
    graph: SceneGraphPayload,
    autoFit = true,
    isLiveGraph = false
  ): void {
    this.currentSceneGraph = graph;
    this.currentSceneGraphIsLive = isLiveGraph;
    this.wsClient.setLoadedSceneGraphHash(graph.scene_graph_hash);

    this.offlineJointQpos = {};
    for (const j of graph.joints) {
      this.offlineJointQpos[j.name] = j.home_qpos;
    }

    this.viewport.loadSceneGraph(graph, false);
    this.dragIk.setCoordinateFrame('mujoco_z_up');
    if (isLiveGraph) {
      // Live actua-server SceneGraph already provides MuJoCo world initial_pos / initial_quat_wxyz.
      // Never run offline parent-relative FK over live world poses; apply latest matching WS pose frame if present.
      if (
        this.livePoseFrame &&
        this.livePoseFrame.scene_graph_hash === graph.scene_graph_hash &&
        this.livePoseFrame.decoded_body_poses
      ) {
        this.viewport.applySceneGraphPosesF32(
          this.livePoseFrame.decoded_body_poses,
          this.livePoseFrame.ee_sites
        );
      }
    } else {
      const initialPoses = evaluateSceneGraphFK(graph, this.offlineJointQpos);
      this.viewport.applySceneGraphPosesF32(initialPoses);
    }
    this.viewport.setSceneGraphVisibilityFlags(this.sceneGraphFlags);
    if (autoFit) {
      this.viewport.fitView(false);
    }

    this.sceneTreePanel.setGraph(graph);
    this.jointControlPanel.setSceneGraph(graph);
    if (
      isLiveGraph &&
      this.livePoseFrame &&
      this.livePoseFrame.scene_graph_hash === graph.scene_graph_hash &&
      this.livePoseFrame.decoded_joint_qpos
    ) {
      this.jointControlPanel.syncLiveJointPositions(this.livePoseFrame.decoded_joint_qpos, null);
    }
    this.q('#activeModelLabel').textContent = `▾ ${graph.scene_name}`;
    this.q('#exportTitleText').textContent = graph.scene_name;

    const totalTriangles = graph.meshes.reduce((acc, m) => acc + m.triangle_count, 0);
    const vpWrap = this.q<HTMLElement>('#viewportWrap');
    vpWrap.dataset.sceneId = graph.scene_id;
    vpWrap.dataset.sceneGraphHash = graph.scene_graph_hash;
    vpWrap.dataset.sceneDof = String(graph.joints.length);
    vpWrap.dataset.sceneTriangles = String(totalTriangles);
    vpWrap.dataset.sceneLive = isLiveGraph ? 'true' : 'false';

    const dofLabel = graph.joints.length > 0 ? `${graph.joints.length}-DoF` : '0-DoF';
    this.q('#jointSourceTag').textContent = `${dofLabel} · ${this.wsClient.isLiveConnected() ? 'LIVE WS' : graph.scene_id}`;

    // Auto-hide PiP when loaded model has no cameras (SimDesigner §3.2)
    const pipWin = this.q('#pipWindow');
    pipWin.classList.toggle('no-cameras', graph.cameras.length === 0);
    if (graph.cameras.length > 0) {
      const hasWrist = graph.cameras.some((c) => c.name.toLowerCase().includes('wrist'));
      if (!hasWrist && this.pipController.getView() === 'wrist') {
        this.pipController.setView('third');
      }
    }

    this.renderModelPresetList();
  }

  private async fetchAndApplySceneGraph(urlPath: string, expectedHash?: string): Promise<void> {
    if (expectedHash && expectedHash === this.inFlightSceneGraphHash) {
      return;
    }
    this.sceneFetchAbort?.abort();
    const abort = new AbortController();
    this.sceneFetchAbort = abort;
    this.inFlightSceneGraphHash = expectedHash ?? null;
    try {
      const result = await this.apiClient.fetchSceneGraph(urlPath, expectedHash, abort.signal);
      if (abort.signal.aborted || !result) return;
      this.applyLoadedSceneGraph(result.graph, true, true);
      this.showToast(
        `Loaded SceneGraph: ${result.graph.scene_name} (${result.graph.joints.length} DoF${result.fromCache ? ' · cached' : ''})`,
        '--sem-policy-ok'
      );
    } catch {
      // Keep active fallback scene graph if server does not expose /api/scene-graph (0.1–0.3 server)
    } finally {
      if (this.sceneFetchAbort === abort) {
        this.inFlightSceneGraphHash = null;
      }
    }
  }

  private async refreshPresetsFromServer(): Promise<void> {
    const res = await this.apiClient.fetchPresets();
    this.availablePresets = res.presets;
    this.renderModelPresetList();
  }

  private renderModelPresetList(): void {
    const listEl = this.q('#modelPresetList');
    listEl.textContent = '';
    const doc = listEl.ownerDocument;
    for (const preset of this.availablePresets) {
      const item = doc.createElement('button');
      item.type = 'button';
      item.className =
        preset.id === this.activePresetId || preset.id === this.currentSceneGraph?.scene_id
          ? 'model-preset-item active'
          : 'model-preset-item';
      item.dataset.presetId = preset.id;

      const head = doc.createElement('div');
      head.className = 'model-preset-head';
      const title = doc.createElement('span');
      title.textContent = preset.name;
      const dof = doc.createElement('span');
      dof.className = 'model-preset-dof mono';
      dof.textContent = preset.dof_count > 0 ? `${preset.dof_count} DoF` : preset.category.toUpperCase();
      head.append(title, dof);

      const sub = doc.createElement('div');
      sub.className = 'model-preset-sub';
      sub.textContent = preset.subtitle;

      item.append(head, sub);
      item.addEventListener('click', () => {
        this.q('#modelSwitcherPopover').classList.remove('open');
        void this.handleSelectModelPreset(preset);
      });
      listEl.appendChild(item);
    }
  }

  private async handleSelectModelPreset(preset: ScenePresetInfo): Promise<void> {
    this.activePresetId = preset.id;
    this.currentMode = preset.default_mode;
    this.applyDocumentAttributes();

    if (this.wsClient.isLiveConnected() && canExecuteWriteAction(this.viewMode)) {
      this.resetTakeoverUiState();
      this.livePoseFrame = null;
      this.pipController.clearDecodedFrames();
      const res = await this.apiClient.loadPreset(preset.id);
      if (res.ok) {
        await this.fetchAndApplySceneGraph(res.scene_graph_url ?? '/api/scene-graph', res.scene_graph_hash);
        this.showToast(`Loaded live preset: ${preset.name}`, '--sem-policy-ok');
        return;
      }
      this.showToast(`Preset load failed: ${res.error ?? 'error'}`, '--sem-alert');
      return;
    }

    // Offline high-fidelity v0.2 SceneGraph preset switch
    const graph = getOfflineSceneGraphForPreset(preset.id);
    this.applyLoadedSceneGraph(graph, true, false);
    this.showToast(`Loaded ${preset.name} (Preview PBR SceneGraph)`, '--sem-human');
  }

  private async handleLocalModelFiles(fileList: FileList | File[]): Promise<void> {
    if (!canExecuteWriteAction(this.viewMode)) {
      this.showToast('Model upload is disabled in Standalone Viewer read-only mode', '--sem-force');
      return;
    }
    const files = Array.from(fileList);
    const check = validateModelUploadFiles(files);
    if (!check.valid) {
      this.showToast(check.error ?? 'Invalid model file', '--sem-alert');
      return;
    }

    if (this.wsClient.isLiveConnected()) {
      const res = await this.apiClient.uploadModelFiles(files);
      if (!res.ok) {
        this.showToast(`Model load failed: ${res.error ?? 'unknown error'}`, '--sem-alert');
        return;
      }
      await this.fetchAndApplySceneGraph(res.scene_graph_url ?? '/api/scene-graph', res.scene_graph_hash);
      this.showToast(`Compiled & loaded ${files[0]!.name}`, '--sem-policy-ok');
      return;
    }

    // Offline graceful preview: pick closest fixture based on extension
    const lower = files[0]!.name.toLowerCase();
    const fallbackPreset = lower.endsWith('.stl') || lower.endsWith('.glb') || lower.endsWith('.obj')
      ? 'iso9409_flange'
      : lower.endsWith('.urdf')
        ? 'so_arm100'
        : 'franka_panda';
    const graph = getOfflineSceneGraphForPreset(fallbackPreset);
    this.applyLoadedSceneGraph({ ...graph, scene_name: `${files[0]!.name} (Preview)` }, true);
    this.showToast(
      `Offline Preview: connect actua-server to compile native ${files[0]!.name}`,
      '--sem-human'
    );
  }

  private setupSubscriptions(): void {
    this.wsClient.setListeners({
      onStatusChange: (snap) => {
        const prevStatus = this.lastWsStatus;
        this.lastWsStatus = snap.status;

        // P1-3: Clear stale pending export & live WS session state on unplanned downgrade to offline_demo
        if (shouldResetLiveSessionOnWsStatus(prevStatus, snap.status)) {
          this.resetLiveSessionUiState();
        }

        this.renderAuthorityBadge(snap);
        this.q<HTMLElement>('#viewportWrap').dataset.controlState = snap.controlState;

        // P2-2 / P1-3: Sync Drag-IK lifecycle with server-initiated HUMAN_TAKEOVER transitions
        const curFrame = this.getCurrentActiveFrame();
        const initEeForSync: Vec3 = this.viewport.isSceneGraphActive()
          ? (this.viewport.sceneGraphRenderer.getTargetWorldPosMj(
              this.jointControlPanel.getSelectedIkTarget()
            ) ?? [0.25, 0.0, 0.45])
          : (curFrame.eePos ?? [0.22, 0.28, 0.02]);
        const ikSync = syncDragIkForControlState(
          this.dragIk,
          snap.controlState,
          this.viewMode,
          initEeForSync,
          curFrame.gripperOpen ?? 0.65
        );
        if (ikSync === 'activated') {
          const btnPip = this.q<HTMLButtonElement>('#btnPipTakeover');
          btnPip.classList.add('active');
          btnPip.textContent = 'Hand Back';
          this.q('#takeoverBannerTitle').textContent = 'HUMAN TAKEOVER ACTIVE';
          const handBackBtn = this.q<HTMLButtonElement>('#btnHandBack');
          handBackBtn.textContent = `Hand Back (Shift+T · ${this.handoffBlendMs}ms)`;
          handBackBtn.style.display = 'inline-flex';
          this.q('#takeoverIkHint').textContent = `WASDQE · Space Grip: ${Math.round((curFrame.gripperOpen ?? 0.65) * 100)}%`;
          this.q<HTMLElement>('#pipPolicyHz').textContent = 'SHADOW · HUMAN';
        } else if (ikSync === 'deactivated') {
          const btnPip = this.q<HTMLButtonElement>('#btnPipTakeover');
          btnPip.classList.remove('active');
          btnPip.textContent = 'Takeover';
        }

        if (snap.controlState === 'FAULT_ESTOP') {
          this.dragIk.deactivate();
          this.wasTakeoverHandoffPending = false;
          this.q('#takeoverBannerTitle').textContent = 'FAULT_ESTOP · Safe Hold Active';
          this.q<HTMLButtonElement>('#btnHandBack').style.display = 'none';
        }
        if (this.wasTakeoverHandoffPending && !snap.handoff.active && snap.controlState !== 'HANDOFF_BLENDING') {
          this.handleTakeoverHandoffCompleted();
        }
      },
      onSceneGraphRequired: (meta) => {
        void this.fetchAndApplySceneGraph(meta.url, meta.hash);
      },
      onSceneGraphInvalidated: (msg) => {
        this.showToast(`Scene graph updated (${msg.reason}) · hot-reloading...`, '--sem-human');
      },
      onPoseFrame: (frame) => {
        this.livePoseFrame = frame;
        this.liveSimStep = frame.sim_step;

        // WS 0.4.0 fast path (P2-4): reuse decoded Float32Array buffers from decodeServerMessage()
        if (this.viewport.isSceneGraphActive()) {
          const decoded =
            frame.decoded_body_poses ??
            (frame.body_poses_f32_b64 ? decodeFloat32ArrayBase64(frame.body_poses_f32_b64) : null);
          if (decoded) {
            this.viewport.applySceneGraphPosesF32(decoded, frame.ee_sites);
          }
        }
        const qpos =
          frame.decoded_joint_qpos ??
          (frame.joint_qpos_f32_b64 ? decodeFloat32ArrayBase64(frame.joint_qpos_f32_b64) : null);
        if (qpos) {
          this.jointControlPanel.syncLiveJointPositions(qpos, null);
        }

        const adapted = adaptNativePoseFrame(
          frame,
          this.currentScene.id,
          this.wsClient.getLatestJointTelemetry()
        );
        this.liveZOffsetM = adapted.zOffsetM;
        const prev = this.liveFrameHistory[this.liveFrameHistory.length - 1];
        if (!prev || prev.step !== adapted.simFrame.step) {
          this.liveFrameHistory.push(adapted.simFrame);
          if (this.liveFrameHistory.length > 240) {
            this.liveFrameHistory.shift();
          }
        }
        if (Number.isFinite(frame.sim_time_ns)) {
          this.dagStore.setCurrentTime(frame.sim_time_ns / 1e9);
        }
        this.q<HTMLElement>('#viewportWrap').dataset.controlState = frame.control_state;
        this.renderAuthorityBadge(this.wsClient.getSnapshot());
      },
      onJointTelemetryFrame: (jointFrame) => {
        if (this.viewMode === 'workspace') {
          this.jointTelemetryPanel.update(jointFrame);
          this.jointControlPanel.syncLiveJointPositions(null, jointFrame.joints);
          this.q('#jointSourceTag').textContent = `${jointFrame.joints.length}-DoF · LIVE WS`;
        }
      },
      onHumanDiffReady: (diffMsg) => {
        this.liveHumanDiff = diffMsg;
        this.diffSentConfirmed = false;
        this.focusDiffCardOnNextRender = true;
        if (this.activeRightTab !== 'events') {
          this.unreadEventsCount += 1;
          this.syncEventsUnreadBadge();
        }
        this.renderEventsAndDiff();
        this.showToast(`Intervention Diff ready (${diffMsg.diff_id} · ~${diffMsg.token_estimate} tok)`, '--sem-human');
      },
      onExportResult: (resultMsg) => {
        this.exportPendingFormat = null;
        this.latestExportResult = resultMsg;
        this.renderEventsAndDiff();
        this.showToast(
          resultMsg.ok
            ? `Exported ${resultMsg.format.toUpperCase()} (${resultMsg.episode_steps} steps)`
            : `Export ${resultMsg.format.toUpperCase()} failed: ${resultMsg.error ?? 'error'}`,
          resultMsg.ok ? '--sem-policy-ok' : '--sem-alert'
        );
      },
      onMessage: (msg) => {
        if (msg.type === 'timeline_sync') {
          // P1-1: Cancel pending 600ms slider debounce before syncing server timeline
          this.cancelPendingParamsAndResync();
          this.dagStore.syncFromServer(msg);
        } else if (msg.type === 'event_appended') {
          this.dagStore.appendExternalEvent(msg.event);
        } else if (msg.type === 'authority_handoff') {
          const snap = this.wsClient.getSnapshot();
          this.showToast(
            `Authority handoff ${msg.from_authority} → ${snap.authority} (${msg.blend_duration_ms}ms blend)`,
            '--sem-agent'
          );
        } else if (msg.type === 'session_hello') {
          if (!msg.scene_graph_url) {
            // Backward compatibility with WS 0.1.0–0.3.0 servers without /api/scene-graph
            const inferredScene = inferSceneFromServerHello(msg.scene_id, msg.scene_name);
            if (inferredScene && inferredScene !== this.currentScene.id) {
              this.switchScene(inferredScene, true);
            }
          } else {
            void this.refreshPresetsFromServer();
          }
          if (Number.isFinite(msg.dt_ns) && msg.dt_ns > 0) {
            this.dagStore.syncTiming(msg.dt_ns / 1e9, msg.duration_s);
          }
          // actua-server starts paused; align Play/Pause button so first Play starts streaming.
          this.playing = false;
          this.syncPlayButtons();
          const snap = this.wsClient.getSnapshot();
          this.showToast(
            `Connected to actua-server (${formatProvenanceLabel(snap.authority, snap.platformTag)})`,
            '--sem-policy-ok'
          );
        }
      },
    });

    this.unsubscribeDag = this.dagStore.subscribe(() => {
      const active = this.dagStore.getActiveBranch();
      if (active.id !== 'main') {
        this.preferredPerturbBranchId = active.id;
      }
      this.renderBranchLabels();
      this.paramPanel.sync(this.currentScene.params, active.params, false);
      this.renderEventsAndDiff();
      this.syncExportBranchButtons();
      this.syncClockReadouts();
      if (this.currentScene.id === 'scene_a_inclined_plane' && typeof active.params.slope_deg === 'number') {
        this.viewport.updateRampSlope(active.params.slope_deg);
      }
    });

    this.unsubscribeTheme = this.themeManager.subscribe(() => {
      this.viewport.applyTheme();
      this.syncThemeButtons();
    });
  }

  /**
   * P1-1: Cancels pending 600ms slider debounce timers and resyncs slider DOM & startVal
   * to the currently active branch before/after branch navigation or server timeline sync.
   */
  private cancelPendingParamsAndResync(): void {
    this.paramPanel.cancelPendingCommits();
    this.paramPanel.sync(
      this.currentScene.params,
      this.dagStore.getActiveBranch().params,
      false
    );
  }

  /**
   * P1-3: Unified live WS session UI cleanup called on unplanned disconnect downgrade
   * to `offline_demo`, manual offline switch, or before connecting to a new WS URL.
   */
  private resetLiveSessionUiState(): void {
    this.exportPendingFormat = null;
    this.liveHumanDiff = null;
    this.latestExportResult = null;
    this.livePoseFrame = null;
    this.liveZOffsetM = 0;
    this.liveSimStep = 0;
    this.liveFrameHistory = [];
    this.diffSentConfirmed = false;
    this.pipController.clearDecodedFrames();
    this.renderEventsAndDiff();
  }

  private resetTakeoverUiState(): void {
    const snap = this.wsClient.getSnapshot();
    if (snap.controlState === 'HUMAN_TAKEOVER' || snap.controlState === 'HANDOFF_BLENDING') {
      this.wsClient.setLocalControlState('POLICY_AUTONOMOUS');
    }
    this.dragIk.deactivate();
    this.wasTakeoverHandoffPending = false;
    this.takeoverStartS = null;
    this.takeoverElapsedS = 0;
    const btnPip = this.q<HTMLButtonElement>('#btnPipTakeover');
    btnPip.classList.remove('active');
    btnPip.textContent = 'Takeover';
    this.q('#pipPolicyHz').textContent = '20 Hz · 18.0 ms';
    this.q('#handoffProgressFill').style.width = '0%';
  }

  private handleDragIkTarget(cmd: DragIkTargetCmd): void {
    if (!canExecuteWriteAction(this.viewMode)) return;
    // When SceneGraphRenderer is active, Drag-IK gizmo already operates in MuJoCo Z-up natively!
    const wireCmd =
      this.wsClient.isLiveConnected() && !this.viewport.isSceneGraphActive()
        ? mapStudioDragIkToNative(cmd, this.currentScene.id, this.liveZOffsetM)
        : cmd;
    this.wsClient.sendDragIkTarget(wireCmd);
    const gripPct = Math.round(cmd.gripper_open * 100);
    const srcLabel = cmd.source === 'mouse_gizmo' ? 'GIZMO' : cmd.source === 'gamepad' ? 'GAMEPAD' : 'KB';
    this.q('#takeoverIkHint').textContent = `WASDQE · Space Grip: ${gripPct}% · ${srcLabel}`;
  }

  private handleTakeoverHandoffCompleted(): void {
    this.wasTakeoverHandoffPending = false;
    this.q('#handoffProgressFill').style.width = '100%';
    if (this.viewMode !== 'workspace') return;

    this.setRailCollapsed('right', false, true);
    this.setRightTab('events');
    this.focusDiffCardOnNextRender = true;
    this.renderEventsAndDiff();
  }

  private handleExportDataset(format: DatasetExportFormat, includeCameras: boolean): void {
    if (!canExecuteWriteAction(this.viewMode)) return;
    const active = this.dagStore.getActiveBranch();

    if (this.wsClient.isLiveConnected()) {
      const ok = this.wsClient.sendExportDataset({
        format,
        branch_id: active.id,
        include_cameras: includeCameras,
      });
      if (!ok) {
        this.showToast(`Invalid export parameters for ${format}`, '--sem-alert');
        return;
      }
      this.exportPendingFormat = format;
      this.renderEventsAndDiff();
      this.showToast(`Requested ${format.toUpperCase()} export for ${active.name}...`, '--sem-agent');
      return;
    }

    // Offline Demo Mode: honest Preview export (never spoofing Native server path)
    const dag = this.dagStore.getState();
    const baseline = this.dagStore.getBaselineBranch();
    const frames = this.replayEngine.getTrajectory(this.currentScene, active, dag.branches);
    const diff = this.replayEngine.computeBranchDiff(this.currentScene, active, baseline, dag.branches);
    const preview = buildOfflineDatasetPreviewExport({
      format,
      scene: this.currentScene,
      branch: active,
      frames,
      diff,
      includeCameras,
    });
    downloadJsonSnapshot(preview.filename, preview.jsonText);
    this.latestExportResult = preview.result;
    this.exportPendingFormat = null;
    this.renderEventsAndDiff();
    this.showToast(
      `Preview Export (${format.toUpperCase()}): downloaded ${preview.filename}`,
      '--sem-human'
    );
  }

  private switchScene(sceneId: SceneId, syncMode = true): void {
    this.paramPanel.cancelPendingCommits();
    this.resetTakeoverUiState();
    this.currentScene = getSceneById(sceneId);
    if (syncMode) {
      this.currentMode = this.currentScene.mode;
      this.overlays = { ...MODE_DEFAULT_OVERLAYS[this.currentMode] };
      this.tool = MODE_DEFAULT_TOOL[this.currentMode];
    }
    this.preferredPerturbBranchId = null;
    this.hiddenEntities.clear();
    this.selectedEntityId = this.currentScene.defaultSelectedEntity;
    this.livePoseFrame = null;
    this.liveHumanDiff = null;
    this.latestExportResult = null;
    this.exportPendingFormat = null;
    this.diffSentConfirmed = false;
    this.pipController.clearDecodedFrames();
    this.dagStore.loadScene(this.currentScene);
    const active = this.dagStore.getActiveBranch();
    this.viewport.loadScene(this.currentScene, active.params.slope_deg ?? 25);
    this.dragIk.setCoordinateFrame('three_y_up');
    this.viewport.setTool(this.tool);
    this.viewport.setOverlays(this.overlays);
    this.applyDocumentAttributes();
    this.applyResponsiveRailDefaults();
    this.syncAllStaticUi();
    this.viewport.resize();
  }

  private switchMode(mode: StudioMode): void {
    this.resetTakeoverUiState();
    this.currentMode = mode;
    this.overlays = { ...MODE_DEFAULT_OVERLAYS[mode] };
    this.tool = MODE_DEFAULT_TOOL[mode];
    const presetForMode =
      mode === 'A' ? 'physics_ramp' : mode === 'B' ? 'iso_flange_cad' : 'franka_panda';
    this.activePresetId = presetForMode;

    if (this.wsClient.isLiveConnected() && this.currentSceneGraphIsLive) {
      this.applyDocumentAttributes();
      this.viewport.setTool(this.tool);
      this.viewport.setOverlays(this.overlays);
      this.syncAllStaticUi();
      const targetPreset =
        this.availablePresets.find((p) => p.id === presetForMode) ??
        BUILTIN_MODEL_PRESETS.find((p) => p.id === presetForMode);
      if (targetPreset) {
        void this.handleSelectModelPreset(targetPreset);
      }
      return;
    }

    const targetScene = getSceneForMode(mode);
    if (targetScene.id !== this.currentScene.id) {
      this.switchScene(targetScene.id, false);
    } else {
      this.applyDocumentAttributes();
      this.applyResponsiveRailDefaults();
      this.viewport.setTool(this.tool);
      this.viewport.setOverlays(this.overlays);
      this.syncAllStaticUi();
      this.viewport.resize();
    }
    this.applyLoadedSceneGraph(getOfflineSceneGraphForPreset(presetForMode), true, false);
    this.showToast(
      `Mode ${mode}: ${mode === 'A' ? 'Physics Lab' : mode === 'B' ? 'Structure Inspect' : 'Embodied Loop'}`
    );
  }

  private toggleTakeover(force?: boolean): void {
    // P1-5: Strictly block takeover in read-only Standalone Viewer Mode
    if (this.viewMode === 'export') return;
    const hasArticulation =
      this.currentMode === 'C' || (this.currentSceneGraph?.joints.length ?? 0) > 0;
    if (!hasArticulation) {
      this.showToast('Drag-IK Takeover requires an articulated robot model (Mode C or N-DoF robot).');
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
      const currentFrame = this.getCurrentActiveFrame();
      const selectedTarget = this.jointControlPanel.getSelectedIkTarget();
      const initEe: Vec3 = this.viewport.isSceneGraphActive()
        ? (this.viewport.sceneGraphRenderer.getTargetWorldPosMj(selectedTarget) ?? [0.25, 0.0, 0.45])
        : (currentFrame.eePos ?? [0.22, 0.28, 0.02]);
      const initGrip = currentFrame.gripperOpen ?? 0.65;
      this.dragIk.activate(initEe, initGrip);
      this.takeoverStartS = this.dagStore.getState().current_time_s;
      this.takeoverElapsedS = 0;
      this.diffSentConfirmed = false;
      this.playing = false;
      this.syncPlayButtons();
      this.wsClient.setLocalControlState('HUMAN_TAKEOVER');
      const takeoverEntity = this.viewport.isSceneGraphActive()
        ? (selectedTarget || this.currentSceneGraph?.scene_id || 'robot')
        : mapStudioEntityToNative('robot_arm', this.currentScene.id);
      this.wsClient.sendIntervention({
        action: 'takeover_start',
        branch: this.dagStore.getActiveBranch().id,
        at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
        actor: 'human:teleop_ik',
        entity: takeoverEntity,
      });
      btnPip.classList.add('active');
      btnPip.textContent = 'Hand Back';
      this.jointControlPanel.setDragIkActive(true);
      bannerTitle.textContent = 'HUMAN TAKEOVER ACTIVE';
      handBackBtn.textContent = `Hand Back (Shift+T · ${this.handoffBlendMs}ms)`;
      handBackBtn.style.display = 'inline-flex';
      this.q('#takeoverIkHint').textContent = `WASDQE · Space Grip: ${Math.round(initGrip * 100)}%`;
      this.q<HTMLElement>('#pipPolicyHz').textContent = 'SHADOW · HUMAN';
      this.showToast('Entered HUMAN_TAKEOVER (2px Cyan frame · 6-DoF Drag-IK active · Policy shadowed)', '--sem-human');
    } else {
      const blendMs = clampHandoffBlendMs(this.handoffBlendMs);
      const startS = this.takeoverStartS ?? this.dagStore.getState().current_time_s;
      const endS = Math.min(
        this.currentScene.duration_s,
        startS + Math.max(0.55, this.takeoverElapsedS)
      );
      const ikStats = this.dragIk.getSessionStats();
      this.dragIk.deactivate();

      const currentFrame = this.getCurrentActiveFrame();
      const isLive = this.wsClient.isLiveConnected();
      this.wsClient.beginHandoff({
        fromBodies: currentFrame.bodies,
        fromAuthority: snap.authority,
        toAuthority: snap.authority,
        platformTag: snap.platformTag,
        durationMs: blendMs,
        resetActionChunk: true,
        simulated: !isLive,
      });
      const branch = this.dagStore.recordTakeoverSpan(startS, endS, blendMs);
      const handoffEntity = this.viewport.isSceneGraphActive()
        ? (this.jointControlPanel.getSelectedIkTarget() || this.currentSceneGraph?.scene_id || 'arm')
        : mapStudioEntityToNative('robot_arm', this.currentScene.id);
      this.wsClient.sendIntervention({
        action: 'takeover_handoff',
        branch: branch.id,
        at_step: this.wsClient.isLiveConnected() ? this.liveSimStep : this.dagStore.getCurrentStep(),
        actor: 'human:teleop_ik',
        entity: handoffEntity,
        payload: { blend_duration_ms: blendMs, reset_action_chunk: true },
      });

      if (!isLive) {
        const startStep = Math.round(startS / this.currentScene.dt_s);
        const endStep = Math.max(startStep, Math.round(endS / this.currentScene.dt_s));
        this.liveHumanDiff = {
          type: 'human_diff_ready',
          diff_id: `preview_takeover_${endStep}`,
          intervention_kind: 'human_takeover',
          entity: 'robot_arm',
          step_range: [startStep, endStep],
          delta_summary: `Takeover ΔEE ${(ikStats.maxDisplacementM * 1000).toFixed(1)}mm · ${ikStats.gripperToggles} gripper toggle(s) · ${blendMs}ms handoff (reset_action_chunk=true).`,
          metric_deltas: {
            ee_disp_mm: Number((ikStats.maxDisplacementM * 1000).toFixed(1)),
            ik_cmds: ikStats.commandCount,
            blend_ms: blendMs,
          },
          token_estimate: 148,
          cause_summary:
            'Preview synthesized takeover diff: human teleop re-aligned EE before smooth handoff to policy.',
        };
      }

      this.wasTakeoverHandoffPending = true;
      this.diffSentConfirmed = false;
      btnPip.classList.remove('active');
      btnPip.textContent = 'Takeover';
      this.jointControlPanel.setDragIkActive(false);
      bannerTitle.textContent = `${isLive ? 'HANDOFF_BLENDING' : 'PREVIEW · HANDOFF_BLENDING'} · ${blendMs}ms (reset_action_chunk=true)`;
      handBackBtn.style.display = 'none';
      this.q('#handoffProgressFill').style.width = '0%';
      this.takeoverStartS = null;
      this.takeoverElapsedS = 0;
      this.playing = true;
      this.syncPlayButtons();
      this.showToast(`${blendMs}ms HANDOFF_BLENDING active · Action chunk reset & Diff queued`, '--sem-agent');
    }
  }

  private syncReadOnlyWriteControls(): void {
    const isReadOnly = this.viewMode === 'export';
    this.q<HTMLButtonElement>('#btnImportLocalModel').disabled = isReadOnly;
    this.q<HTMLInputElement>('#localModelFileInput').disabled = isReadOnly;
    if (isReadOnly) {
      this.q('#modelSwitcherPopover').classList.remove('open');
    }
  }

  private setViewMode(mode: 'workspace' | 'export'): void {
    this.viewMode = mode;
    document.documentElement.dataset.view = mode;
    this.dragIk.setReadOnly(mode === 'export');
    this.jointControlPanel.setReadOnly(mode === 'export');
    this.syncReadOnlyWriteControls();
    if (mode === 'export') {
      this.paramPanel.cancelPendingCommits();
      this.resetTakeoverUiState();
    }
    this.viewport.resize();
    this.syncExportBranchButtons();
    this.renderEventsAndDiff();
    this.renderAuthorityBadge(this.wsClient.getSnapshot());
    this.showToast(
      mode === 'export'
        ? 'Standalone Viewer Mode (Zero-Chrome First, ≥88% viewport)'
        : 'Returned to Studio Workspace'
    );
  }

  private exportStandaloneHtml(): void {
    const dag = this.dagStore.getState();
    const activeBranch = this.dagStore.getActiveBranch();
    const baseBranch = this.dagStore.getBaselineBranch();
    const activeFrames =
      this.wsClient.isLiveConnected() && this.liveFrameHistory.length >= 2
        ? this.liveFrameHistory.slice()
        : this.replayEngine.getTrajectory(this.currentScene, activeBranch, dag.branches);
    const baselineFrames = this.replayEngine.getTrajectory(this.currentScene, baseBranch, dag.branches);
    const diff = this.replayEngine.computeBranchDiff(this.currentScene, activeBranch, baseBranch, dag.branches);
    const snap = this.wsClient.getSnapshot();

    const html = generateStandaloneHtmlSnapshot({
      scene: this.currentScene,
      theme: this.themeManager.getTheme(),
      authority: snap.authority,
      platformTag: snap.platformTag,
      activeBranchName: activeBranch.name,
      baselineBranchName: baseBranch.name,
      activeFrames,
      baselineFrames,
      diff,
      sceneGraph: this.currentSceneGraph,
      jointQpos: this.offlineJointQpos,
      isLiveSceneGraph: this.currentSceneGraphIsLive,
      bodyPosesF32: this.livePoseFrame?.decoded_body_poses ?? null,
    });
    const safeName = `${this.currentScene.id}-${activeBranch.id}.viewer.html`;
    downloadHtmlSnapshot(safeName, html);
    this.showToast(`Exported standalone interactive viewer: ${safeName}`, '--sem-policy-ok');
  }

  private handleKeyDown(e: KeyboardEvent): void {
    const tag = (e.target as HTMLElement | null)?.tagName ?? '';
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;

    // P2-3: Never hijack OS/browser modifier combos (Ctrl+S, Cmd+W, Ctrl+C, Alt+...)
    if (hasSystemShortcutModifier(e)) return;

    const wsSnap = this.wsClient.getSnapshot();
    const isManualTakeover = wsSnap.controlState === 'HUMAN_TAKEOVER' && this.dragIk.isActive();

    // Phase 3: 6-DoF Drag-IK keyboard control (WASDQE + Shift rotate + Space gripper) strictly in workspace takeover
    if (canExecuteDragIkShortcut(this.viewMode, isManualTakeover, e.key, e.code, e)) {
      e.preventDefault();
      const cmd = this.dragIk.applyKeyboardInput({
        key: e.key,
        code: e.code,
        shiftKey: e.shiftKey,
        repeat: e.repeat,
      });
      if (cmd) this.handleDragIkTarget(cmd);
      return;
    }

    // P1-5: Strictly guard all write/edit shortcuts in Standalone Viewer Mode
    if (!canExecuteShortcut(this.viewMode, e.key, e.code, e)) return;

    const key = e.key.toLowerCase();
    if (e.code === 'Space') {
      e.preventDefault();
      this.togglePlayback();
    } else if (e.shiftKey && (e.code === 'Digit1' || e.code === 'Digit2' || e.code === 'Digit3' || e.code === 'Digit4')) {
      const presetMap: Record<string, CameraPreset> = {
        Digit1: 'iso',
        Digit2: 'top',
        Digit3: 'front',
        Digit4: 'side',
      };
      this.viewport.setCameraPreset(presetMap[e.code] ?? 'iso');
    } else if (!e.shiftKey && key === '1') {
      this.toggleSceneGraphLayer('visual');
    } else if (!e.shiftKey && key === '2') {
      this.toggleSceneGraphLayer('collision');
    } else if (!e.shiftKey && key === '3') {
      this.toggleSceneGraphLayer('wireframe');
    } else if (!e.shiftKey && key === '4') {
      this.toggleSceneGraphLayer('joints');
    } else if (!e.shiftKey && key === '5') {
      this.toggleOverlay('forces');
    } else if (!e.shiftKey && key === '6') {
      this.toggleOverlay('com');
    } else if (key === 'v') {
      this.tool = 'select';
      this.viewport.setTool('select');
      this.syncToolButtons();
      this.updateProbeHint(true);
    } else if (key === 'g') {
      this.tool = 'push';
      this.viewport.setTool('push');
      this.syncToolButtons();
      this.updateProbeHint(true);
    } else if (key === 'f' && e.shiftKey) {
      this.tool = 'force';
      this.viewport.setTool('force');
      this.syncToolButtons();
      this.updateProbeHint(true);
    } else if (key === 'f') {
      this.viewport.fitView(true);
    } else if (key === 'o') {
      this.viewport.toggleObstacleVisibility();
    } else if (key === 'm') {
      this.tool = 'probe';
      this.viewport.setTool('probe');
      this.syncToolButtons();
      this.updateProbeHint(true);
    } else if (key === 'c') {
      this.toggleOverlay('ghost');
    } else if (key === 'r') {
      this.viewport.resetCameraForScene(this.currentScene.id);
    } else if (key === 't' && !e.shiftKey) {
      this.toggleTakeover(true);
    } else if (key === 't' && e.shiftKey) {
      this.toggleTakeover(false);
    } else if (key === '[') {
      this.toggleRail('left');
    } else if (key === ']') {
      this.toggleRail('right');
    } else if (e.key === 'ArrowLeft') {
      this.q('#btnStepBack').click();
    } else if (e.key === 'ArrowRight') {
      this.q('#btnStepFwd').click();
    }
  }

  private togglePlayback(): void {
    this.playing = !this.playing;
    this.syncPlayButtons();
    this.wsClient.sendPlayback(
      this.playing ? 'play' : 'pause',
      this.dagStore.getActiveBranch().id
    );
  }

  private bindEvents(): void {
    this.q<HTMLSelectElement>('#sceneSelect').addEventListener('change', (e) => {
      const id = (e.target as HTMLSelectElement).value as SceneId;
      this.switchScene(id, true);
    });

    // Model Switcher Popover & Local Model File Picker
    const modelPopover = this.q('#modelSwitcherPopover');
    this.q('#btnModelSwitcher').addEventListener('click', () => {
      modelPopover.classList.toggle('open');
      if (modelPopover.classList.contains('open')) {
        this.renderModelPresetList();
      }
    });
    this.q('#btnCloseModelPopover').addEventListener('click', () => {
      modelPopover.classList.remove('open');
    });
    const fileInput = this.q<HTMLInputElement>('#localModelFileInput');
    this.q('#btnImportLocalModel').addEventListener('click', () => {
      if (!canExecuteWriteAction(this.viewMode)) return;
      modelPopover.classList.remove('open');
      fileInput.click();
    });
    fileInput.addEventListener('change', () => {
      if (fileInput.files && fileInput.files.length > 0) {
        void this.handleLocalModelFiles(fileInput.files);
        fileInput.value = '';
      }
    });

    // Global Drag & Drop model import overlay (strictly blocked in read-only Standalone mode)
    const viewportWrap = this.q('#viewportWrap');
    const dropOverlay = this.q('#dropOverlay');
    viewportWrap.addEventListener('dragenter', (e) => {
      if (!canExecuteWriteAction(this.viewMode)) return;
      e.preventDefault();
      this.dragDropDepth += 1;
      dropOverlay.classList.add('active');
    });
    viewportWrap.addEventListener('dragover', (e) => {
      if (!canExecuteWriteAction(this.viewMode)) return;
      e.preventDefault();
    });
    viewportWrap.addEventListener('dragleave', () => {
      this.dragDropDepth = Math.max(0, this.dragDropDepth - 1);
      if (this.dragDropDepth === 0) {
        dropOverlay.classList.remove('active');
      }
    });
    viewportWrap.addEventListener('drop', (e) => {
      e.preventDefault();
      this.dragDropDepth = 0;
      dropOverlay.classList.remove('active');
      if (!canExecuteWriteAction(this.viewMode)) return;
      if (e.dataTransfer?.files && e.dataTransfer.files.length > 0) {
        void this.handleLocalModelFiles(e.dataTransfer.files);
      }
    });

    // Right Rail 3-Tab switching
    this.root.querySelectorAll<HTMLButtonElement>('[data-right-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const tab = btn.dataset.rightTab as RightRailTab;
        this.setRightTab(tab);
      });
    });

    // Viewport Inspect Bar: SceneGraph layer toggles & Camera presets
    this.root.querySelectorAll<HTMLButtonElement>('[data-sg-layer]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const layer = btn.dataset.sgLayer as keyof SceneGraphVisibilityFlags;
        this.toggleSceneGraphLayer(layer);
      });
    });
    this.q('#btnFitView').addEventListener('click', () => {
      this.viewport.fitView(true);
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-cam-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const preset = btn.dataset.camPreset as CameraPreset;
        this.viewport.setCameraPreset(preset);
      });
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-set-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const mode = btn.dataset.setMode as StudioMode;
        this.switchMode(mode);
      });
    });

    const onThemeToggle = () => this.themeManager.toggle();
    this.q('#btnToggleTheme').addEventListener('click', onThemeToggle);
    this.q('#btnExportTheme').addEventListener('click', onThemeToggle);

    this.q('#btnResetCam').addEventListener('click', () => {
      this.viewport.resetCameraForScene(this.currentScene.id);
      this.showToast('Camera reset to default framing');
    });
    this.q<HTMLSelectElement>('#expCamPreset').addEventListener('change', (e) => {
      this.viewport.setCameraPreset((e.target as HTMLSelectElement).value as CameraPreset);
    });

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

    // Export branch comparison dock (respects URL ?branch=)
    this.q('#expBranchMain').addEventListener('click', () => {
      this.paramPanel.cancelPendingCommits();
      this.dagStore.selectBranch('main');
      this.cancelPendingParamsAndResync();
    });
    this.q('#expBranchPerturb').addEventListener('click', () => {
      this.paramPanel.cancelPendingCommits();
      const branches = this.dagStore.getState().branches;
      const preferred = this.preferredPerturbBranchId
        ? branches.find((b) => b.id === this.preferredPerturbBranchId)
        : undefined;
      const fallback = branches.find((b) => b.id !== 'main') ?? branches[0]!;
      this.dagStore.selectBranch((preferred ?? fallback).id);
      this.cancelPendingParamsAndResync();
    });
    this.q('#expToggleGhost').addEventListener('click', () => this.toggleOverlay('ghost'));

    // Collapsible & restorable side rails + timeline
    this.q('#btnCollapseLeft').addEventListener('click', () => this.setRailCollapsed('left', true));
    this.q('#btnCollapseRight').addEventListener('click', () => this.setRailCollapsed('right', true));
    this.q('#btnRestoreLeftRail').addEventListener('click', () => this.setRailCollapsed('left', false));
    this.q('#btnRestoreRightRail').addEventListener('click', () => this.setRailCollapsed('right', false));
    this.q('#btnToggleLeftRail').addEventListener('click', () => this.toggleRail('left'));
    this.q('#btnToggleRightRail').addEventListener('click', () => this.toggleRail('right'));

    this.q('#btnCollapseTimeline').addEventListener('click', () => {
      const dock = this.q('#timelineDock');
      dock.classList.toggle('collapsed');
      this.q('#btnCollapseTimeline').textContent = dock.classList.contains('collapsed') ? '▸' : '▾';
      if (this.resizeTimer) clearTimeout(this.resizeTimer);
      this.resizeTimer = setTimeout(() => {
        this.resizeTimer = null;
        this.viewport.resize();
      }, 200);
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-tool]').forEach((btn) => {
      btn.addEventListener('click', () => {
        if (this.viewMode === 'export') return;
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
        this.updateProbeHint(true);
      });
    });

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

    this.q('#btnPlayPause').addEventListener('click', () => this.togglePlayback());
    this.q('#expPlayBtn').addEventListener('click', () => this.togglePlayback());

    this.q('#btnStepBack').addEventListener('click', () => {
      this.playing = false;
      this.syncPlayButtons();
      if (this.wsClient.isLiveConnected()) {
        const targetStep = Math.max(0, this.liveSimStep - 10);
        this.wsClient.sendPlayback('step_back', this.dagStore.getActiveBranch().id, {
          step: targetStep,
        });
      } else {
        this.dagStore.stepBy(-4);
        this.syncClockReadouts();
        this.wsClient.sendPlayback('step_back', this.dagStore.getActiveBranch().id, {
          step: this.dagStore.getCurrentStep(),
        });
      }
    });

    this.q('#btnStepFwd').addEventListener('click', () => {
      this.playing = false;
      this.syncPlayButtons();
      if (this.wsClient.isLiveConnected()) {
        // actua-server treats `step` on step_forward as the number of physics steps to advance.
        this.wsClient.sendPlayback('step_forward', this.dagStore.getActiveBranch().id, {
          step: 10,
        });
      } else {
        this.dagStore.stepBy(4);
        this.syncClockReadouts();
        this.wsClient.sendPlayback('step_forward', this.dagStore.getActiveBranch().id, {
          step: this.dagStore.getCurrentStep(),
        });
      }
    });

    this.q<HTMLSelectElement>('#speedSelect').addEventListener('change', (e) => {
      this.speed = parseFloat((e.target as HTMLSelectElement).value);
      this.wsClient.sendPlayback('set_speed', this.dagStore.getActiveBranch().id, {
        speed: this.speed,
      });
    });

    this.q('#btnForkNow').addEventListener('click', () => {
      // P1-1: Cancel pending 600ms slider debounce before manual fork
      this.paramPanel.cancelPendingCommits();
      const forked = this.dagStore.forkBranch({
        prefix: 'fork',
        origin: 'human',
        markerKind: 'param',
        markerLabel: 'Manual Fork',
      });
      this.cancelPendingParamsAndResync();
      this.wsClient.sendIntervention({
        action: 'fork',
        branch: forked.parent_id ?? 'main',
        target_branch: forked.id,
        at_step: forked.fork_step,
      });
      this.showToast(`Forked ${forked.name} at t=${forked.fork_time_s.toFixed(2)}s`);
    });

    this.q('#btnRevertMain').addEventListener('click', () => {
      // P1-1: Cancel pending 600ms slider debounce & resync before reverting to main
      this.paramPanel.cancelPendingCommits();
      this.dagStore.revertToMain();
      this.cancelPendingParamsAndResync();
      this.wsClient.sendIntervention({
        action: 'checkout',
        branch: 'main',
        at_step: this.dagStore.getCurrentStep(),
      });
      this.showToast('Reverted active view to main (Baseline)', '--sem-agent');
    });

    this.q('#btnResetAllParams').addEventListener('click', () => {
      if (!canExecuteWriteAction(this.viewMode)) return;
      this.paramPanel.cancelPendingCommits();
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

    const trackArea = this.q<HTMLElement>('#timelineTrackArea');
    const scrubTrack = (e: PointerEvent) => {
      const t = clientXToTimelineTime(
        e.clientX,
        trackArea.getBoundingClientRect(),
        this.currentScene.duration_s
      );
      this.dagStore.setCurrentTime(t);
      this.syncClockReadouts();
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

    this.q('#expProgressTrack').addEventListener('click', (e) => {
      const el = e.currentTarget as HTMLElement;
      const rect = el.getBoundingClientRect();
      if (rect.width <= 0) return;
      const ratio = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
      this.dagStore.setCurrentTime(ratio * this.currentScene.duration_s);
      this.syncClockReadouts();
    });

    this.root.querySelectorAll<HTMLCanvasElement>('.spark-canvas').forEach((canvas) => {
      canvas.addEventListener('pointermove', (e) => {
        const rect = canvas.getBoundingClientRect();
        if (rect.width <= 0) return;
        const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
        this.hoverSparkTimeS = frac * this.currentScene.duration_s;
      });
      canvas.addEventListener('pointerleave', () => {
        this.hoverSparkTimeS = null;
      });
      canvas.addEventListener('click', (e) => {
        const rect = canvas.getBoundingClientRect();
        if (rect.width <= 0) return;
        const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
        this.playing = false;
        this.syncPlayButtons();
        this.dagStore.setCurrentTime(frac * this.currentScene.duration_s);
        this.syncClockReadouts();
      });
    });

    this.q('#btnPipTakeover').addEventListener('click', () => this.toggleTakeover());
    this.q('#btnHandBack').addEventListener('click', () => this.toggleTakeover(false));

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
      // P1-3: Clear stale exportPendingFormat / old server Diff & Export state before connecting
      this.resetLiveSessionUiState();
      this.apiClient.setBaseUrlFromWsUrl(url);
      this.wsClient.connect(url);
      this.showToast(`Connecting to ${url}...`);
    });
    this.q('#btnWsOffline').addEventListener('click', () => {
      this.resetLiveSessionUiState();
      this.wsClient.disconnectToOfflineDemo();
      this.showToast('Switched to Offline Demo Replay (Preview)');
    });
    this.q<HTMLInputElement>('#wsBlendSlider').addEventListener('input', (e) => {
      const raw = parseFloat((e.target as HTMLInputElement).value);
      this.handoffBlendMs = clampHandoffBlendMs(raw);
      this.q('#wsBlendLabel').textContent = `${this.handoffBlendMs}ms`;
      this.q('#btnHandBack').textContent = `Hand Back (Shift+T · ${this.handoffBlendMs}ms)`;
      // P2-4: Keep simulated handoff demo button text synchronized with blend ms slider
      this.q('#btnSimulateHandoff').textContent = `⇄ Demo ${this.handoffBlendMs}ms Blend (Preview)`;
    });
    this.q('#btnSimulateHandoff').addEventListener('click', () => {
      // P1-3: Never spoof 'native' offline; explicitly run a simulated preview blend
      const blendMs = clampHandoffBlendMs(this.handoffBlendMs);
      const curFrame = this.getCurrentActiveFrame();
      this.wsClient.beginSimulatedBlend(curFrame.bodies, blendMs);
      this.q('#takeoverBannerTitle').textContent = `PREVIEW · Simulated ${blendMs}ms Blend (reset_action_chunk=true)`;
      this.q<HTMLButtonElement>('#btnHandBack').style.display = 'none';
      this.q('#handoffProgressFill').style.width = '0%';
      this.showToast(`Preview (Simulated Blend): ${blendMs}ms smoothstep transition demo`, '--sem-agent');
    });

    window.addEventListener('keydown', this.boundKeyDown);
  }

  private toggleSceneGraphLayer(layer: keyof SceneGraphVisibilityFlags): void {
    this.sceneGraphFlags[layer] = !this.sceneGraphFlags[layer];
    this.viewport.setSceneGraphVisibilityFlags(this.sceneGraphFlags);
    this.syncOverlayButtons();
  }

  private toggleOverlay(key: keyof PhysicsOverlayFlags): void {
    this.overlays[key] = !this.overlays[key];
    this.viewport.setOverlays(this.overlays);
    this.syncOverlayButtons();
  }

  private syncAllStaticUi(): void {
    this.q<HTMLSelectElement>('#sceneSelect').value = this.currentScene.id;
    this.q('#exportTitleText').textContent = resolveExportTitleText(
      this.currentSceneGraph,
      this.currentScene
    );
    this.q('#exportSubtitleText').textContent = this.currentScene.subtitle;
    this.syncReadOnlyWriteControls();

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
    this.paramPanel.sync(this.currentScene.params, this.dagStore.getActiveBranch().params, true);
    this.renderBranchLabels();
    this.renderEventsAndDiff();
    this.syncExportBranchButtons();
    this.syncClockReadouts();
    this.renderAuthorityBadge(this.wsClient.getSnapshot());
    this.updateProbeHint();
  }

  private syncThemeButtons(): void {
    const isDark = this.themeManager.getTheme() === 'dark';
    setButtonIconAndLabel(
      this.q('#btnToggleTheme'),
      isDark ? 'moon' : 'sun',
      isDark ? 'Dark' : 'Light',
      13
    );
    setButtonIconAndLabel(this.q('#btnExportTheme'), isDark ? 'moon' : 'sun', undefined, 13);
  }

  private syncToolButtons(): void {
    this.root.querySelectorAll<HTMLButtonElement>('[data-tool]').forEach((btn) => {
      if (btn.dataset.tool !== 'obstacle') {
        btn.classList.toggle('active', btn.dataset.tool === this.tool);
      }
    });
  }

  private syncOverlayButtons(): void {
    this.root.querySelectorAll<HTMLButtonElement>('[data-sg-layer]').forEach((b) => {
      const key = b.dataset.sgLayer as keyof SceneGraphVisibilityFlags;
      b.classList.toggle('on', Boolean(this.sceneGraphFlags[key]));
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov]').forEach((b) => {
      b.classList.toggle('on', !!this.overlays[b.dataset.ov as keyof PhysicsOverlayFlags]);
    });
    this.root.querySelectorAll<HTMLButtonElement>('[data-ov-sync]').forEach((b) => {
      b.classList.toggle('on', !!this.overlays[b.dataset.ovSync as keyof PhysicsOverlayFlags]);
    });
    const ghostBtn = this.q('#btnGhostToggle');
    setButtonIconAndLabel(
      ghostBtn,
      this.overlays.ghost ? 'ghost-on' : 'ghost-off',
      this.overlays.ghost ? 'Ghost Diff: ON' : 'Ghost Diff: OFF',
      12
    );
    ghostBtn.classList.toggle('active-human', this.overlays.ghost);
    this.q('#expToggleGhost').classList.toggle('active', this.overlays.ghost);
  }

  private syncPlayButtons(): void {
    const iconName = this.playing ? 'pause' : 'play';
    setButtonIconAndLabel(this.q('#btnPlayPause'), iconName, undefined, 13);
    setButtonIconAndLabel(this.q('#expPlayBtn'), iconName, undefined, 13);
  }

  private syncExportBranchButtons(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();
    const targetPerturb =
      (this.preferredPerturbBranchId
        ? dag.branches.find((b) => b.id === this.preferredPerturbBranchId)
        : undefined) ?? dag.branches.find((b) => b.id !== 'main');

    const expMain = this.q('#expBranchMain');
    const expPerturb = this.q('#expBranchPerturb');
    expMain.classList.toggle('active', active.id === 'main');
    expPerturb.classList.toggle('active', active.id !== 'main');
    expPerturb.textContent = targetPerturb
      ? `● ${targetPerturb.name.replace('branch/', '')}`
      : 'Perturbed';
  }

  private syncClockReadouts(): void {
    const dag = this.dagStore.getState();
    const step = this.dagStore.getCurrentStep();
    const clockEl = this.q('#clockReadout');
    clockEl.textContent = '';
    clockEl.appendChild(document.createTextNode(`${formatClock(dag.current_time_s)} `));
    const sub = document.createElement('span');
    sub.className = 'clock-sub';
    sub.textContent = `/ ${formatClock(dag.duration_s)} · Step ${step}`;
    clockEl.appendChild(sub);

    this.q('#expClock').textContent =
      `${formatClock(dag.current_time_s)} / ${formatClock(dag.duration_s)}`;
    this.q('#expProgressFill').style.width =
      `${(dag.current_time_s / Math.max(0.001, dag.duration_s)) * 100}%`;
  }

  private renderAuthorityBadge(snap: WsClientSnapshot): void {
    const badge = this.q('#btnAuthority');
    const dot = this.q('#authDot');
    const label = this.q('#authLabel');
    const rtDot = this.q('#rtDot');
    const expProv = this.q('#exportProvenanceBadge');

    const cue = mapControlStateToVisualCue(snap.controlState);
    const dotClass =
      cue === 'perturbation'
        ? 'amber'
        : cue === 'takeover'
          ? 'cyan'
          : cue === 'blending'
            ? 'violet'
            : cue === 'fault'
              ? 'alert'
              : cue === 'idle'
                ? 'idle'
                : '';
    rtDot.className = `pulse-dot ${dotClass}`.trim();

    const honestProv = formatProvenanceLabel(snap.authority, snap.platformTag, {
      simulatedBlend: snap.handoff.active && snap.handoff.simulated,
      remainingMs: snap.handoff.remainingMs,
    });
    const compactProv = formatCompactProvenanceLabel(snap.authority, snap.platformTag, {
      simulatedBlend: snap.handoff.active && snap.handoff.simulated,
      remainingMs: snap.handoff.remainingMs,
    });
    const isNative = snap.authority === 'native' && Boolean(snap.platformTag);

    expProv.textContent = formatProvenanceLabel(snap.authority, snap.platformTag);
    expProv.classList.toggle('native', isNative);
    badge.title = isNative
      ? `Authoritative Native Backend: ${snap.platformTag}`
      : 'Data source & 200ms authority handoff (Preview)';

    if (snap.handoff.active && snap.handoff.simulated) {
      badge.className = 'authority-badge blending mono';
      dot.className = 'pulse-dot violet';
      label.textContent = honestProv;
    } else if (snap.handoff.active || snap.controlState === 'HANDOFF_BLENDING') {
      badge.className = 'authority-badge blending mono';
      dot.className = 'pulse-dot violet';
      label.textContent = `Blend ${snap.handoff.remainingMs}ms → ${isNative ? 'Native' : 'Preview'}`;
    } else if (isNative) {
      badge.className = 'authority-badge native mono';
      dot.className = 'pulse-dot';
      label.textContent = compactProv;
    } else {
      badge.className = 'authority-badge preview mono';
      dot.className = 'pulse-dot cyan';
      label.textContent =
        snap.status === 'connecting' || snap.status === 'reconnecting'
          ? `WS ${snap.status}...`
          : 'Preview';
    }

    this.q('#wsStatusText').textContent = `${snap.status}${snap.lastError ? ` (${snap.lastError})` : ''}`;
    this.q('#wsAuthorityText').textContent = isNative
      ? `native · ${snap.platformTag}`
      : 'preview · browser';
  }

  private renderSceneTree(): void {
    if (this.currentSceneGraph) {
      this.sceneTreePanel.renderNodes();
    }
  }

  /**
   * P1-8: Built strictly with DOM APIs + origin whitelisting so malicious WS
   * branch IDs/names cannot inject HTML or attributes.
   */
  private renderBranchLabels(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();
    const activeOrigin = sanitizeOrigin(active.origin);

    const pill = this.q('#activeBranchPill');
    pill.className = `branch-pill ${activeOrigin === 'human' ? 'human' : activeOrigin === 'agent' ? 'agent' : ''}`;
    this.q('#activeBranchText').textContent = active.name;

    const container = this.q('#branchLabels');
    container.textContent = '';

    for (const br of dag.branches) {
      const origin = sanitizeOrigin(br.origin);
      const colorVar =
        origin === 'human'
          ? '--sem-human'
          : origin === 'agent'
            ? '--sem-agent'
            : '--text-secondary';
      const isActive = br.id === dag.active_branch_id;

      const row = document.createElement('div');
      row.className = `branch-row-label ${br.id === 'main' ? 'main' : origin}${isActive ? ' active' : ''}`;
      row.dataset.branch = br.id;

      const nameWrap = document.createElement('span');
      nameWrap.className = 'branch-name-mono';
      const dot = document.createElement('span');
      dot.className = 'branch-dot';
      dot.style.background = `var(${colorVar})`;
      const nameText = document.createElement('span');
      nameText.textContent = br.name;
      nameWrap.append(dot, nameText);
      row.appendChild(nameWrap);

      if (br.id !== 'main') {
        const actions = document.createElement('span');
        actions.className = 'branch-row-actions';
        const diffBtn = document.createElement('button');
        diffBtn.className = 'branch-mini-action';
        diffBtn.type = 'button';
        diffBtn.dataset.compare = br.id;
        diffBtn.textContent = 'Diff';
        diffBtn.addEventListener('click', (e) => {
          e.stopPropagation();
          // P1-1: Cancel pending 600ms slider debounce before switching branch
          this.paramPanel.cancelPendingCommits();
          this.dagStore.selectBranch(br.id);
          this.dagStore.setCompareBranch('main');
          this.cancelPendingParamsAndResync();
          this.overlays.ghost = true;
          this.viewport.setOverlays(this.overlays);
          this.syncOverlayButtons();
          this.showToast(`Comparing ${this.dagStore.getActiveBranch().name} vs main (Ghost ON)`);
        });
        actions.appendChild(diffBtn);
        row.appendChild(actions);
      }

      row.addEventListener('click', () => {
        // P1-1: Cancel pending 600ms slider debounce before switching branch
        this.paramPanel.cancelPendingCommits();
        this.dagStore.selectBranch(br.id);
        this.cancelPendingParamsAndResync();
        this.wsClient.sendIntervention({
          action: 'checkout',
          branch: br.id,
          at_step: this.dagStore.getCurrentStep(),
        });
        this.showToast(`Switched branch → ${this.dagStore.getActiveBranch().name}`);
      });

      container.appendChild(row);
    }
  }

  /**
   * P1-8: Built strictly with DOM APIs + category whitelisting + Number.isFinite
   * time guards so untrusted WS event payloads cannot trigger XSS or NaN crashes.
   */
  private renderEventsAndDiff(): void {
    const dag = this.dagStore.getState();
    const active = this.dagStore.getActiveBranch();
    const baseline = this.dagStore.getBaselineBranch();
    const listEl = this.q('#eventList');
    listEl.textContent = '';

    if (active.id !== baseline.id || this.liveHumanDiff !== null) {
      const diff = this.replayEngine.computeBranchDiff(
        this.currentScene,
        active,
        baseline,
        dag.branches
      );
      this.q('#expDrift').textContent = `+${diff.maxDisplacementCm.toFixed(1)} cm`;
      this.q('#expForce').textContent = `${diff.peakContactBranchN.toFixed(1)} N`;
      this.q('#expDiffSummary').textContent = this.liveHumanDiff
        ? this.liveHumanDiff.delta_summary
        : diff.summary;

      const wsSnap = this.wsClient.getSnapshot();
      const shouldFocus = this.focusDiffCardOnNextRender;
      this.focusDiffCardOnNextRender = false;

      const card = buildInterventionDiffExportCard(
        document,
        {
          viewMode: this.viewMode,
          branchId: active.id,
          branchName: active.name,
          origin: active.origin,
          localDiff: diff,
          liveHumanDiff: this.liveHumanDiff,
          exportResult: this.latestExportResult,
          exportPendingFormat: this.exportPendingFormat,
          includeCameras: this.includeCameras,
          isLiveConnected: this.wsClient.isLiveConnected(),
          authority: wsSnap.authority,
          platformTag: wsSnap.platformTag,
          diffSentConfirmed: this.diffSentConfirmed,
          highlightFocus: shouldFocus,
        },
        {
          onSendDiff: () => {
            if (!canExecuteWriteAction(this.viewMode)) return;
            const payload = this.liveHumanDiff
              ? ({ ...this.liveHumanDiff, local_diff: diff } as unknown as Record<string, unknown>)
              : (diff as unknown as Record<string, unknown>);
            this.wsClient.sendIntervention({
              action: 'send_diff',
              branch: active.id,
              at_step: this.dagStore.getCurrentStep(),
              payload,
            });
            this.diffSentConfirmed = true;
            this.renderEventsAndDiff();
            this.showToast('Sent structured Intervention Diff to Agent (intervene/diff_human)', '--sem-agent');
          },
          onCopyJson: () => {
            const copyPayload = this.liveHumanDiff ?? diff;
            navigator.clipboard?.writeText(JSON.stringify(copyPayload, null, 2)).catch(() => {});
            this.showToast('Copied structured Diff JSON to clipboard');
          },
          onToggleIncludeCameras: (nextInclude) => {
            this.includeCameras = nextInclude;
          },
          onExportDataset: (format, includeCameras) => {
            this.handleExportDataset(format, includeCameras);
          },
        }
      );

      listEl.appendChild(card);

      if (shouldFocus) {
        card.scrollIntoView?.({ block: 'nearest', behavior: 'smooth' });
        card.focus?.({ preventScroll: true });
        if (this.diffHighlightTimer !== null) clearTimeout(this.diffHighlightTimer);
        this.diffHighlightTimer = setTimeout(() => {
          this.diffHighlightTimer = null;
          card.classList.remove('diff-focus-pulse');
        }, 1800);
      }
    } else {
      this.q('#expDrift').textContent = '0.0 cm';
      this.q('#expDiffSummary').textContent =
        'Viewing baseline branch (main). Switch to a forked branch to inspect deltas.';
    }

    for (const ev of dag.events.slice().reverse()) {
      const safeCategory = sanitizeEventCategory(ev.category);
      const safeTime = formatSafeTime(ev.t_s, 2);
      const safeJump = Number.isFinite(ev.t_s) ? ev.t_s : 0;

      const card = document.createElement('div');
      card.className = `event-card ${safeCategory}`;
      card.dataset.jumpTime = String(safeJump);

      const meta = document.createElement('div');
      meta.className = 'event-meta';
      const actor = document.createElement('span');
      actor.className = 'event-actor';
      actor.textContent = ev.actor_label;
      const time = document.createElement('span');
      time.className = 'event-time';
      time.textContent = `@${safeTime}s`;
      meta.append(actor, time);

      const title = document.createElement('div');
      title.className = 'event-title';
      title.textContent = ev.title;

      const desc = document.createElement('div');
      desc.className = 'event-desc';
      desc.textContent = ev.description;

      card.append(meta, title, desc);
      card.addEventListener('click', () => {
        this.playing = false;
        this.syncPlayButtons();
        this.dagStore.setCurrentTime(safeJump);
        this.syncClockReadouts();
      });

      listEl.appendChild(card);
    }
  }

  private updateProbeHint(flashTransient = false): void {
    const label = this.q('#contextLabel');
    const text = this.q('#contextText');

    if (this.tool === 'probe') {
      const frame = this.getCurrentActiveFrame();
      const body = frame.bodies.find((b) => b.entity === this.selectedEntityId);
      label.textContent = 'PROBE';
      if (body) {
        const speed = Math.hypot(body.lin_vel[0], body.lin_vel[1], body.lin_vel[2]);
        text.textContent = `${body.entity} · pos=(${body.pos.map((v) => v.toFixed(2)).join(', ')})m · |v|=${speed.toFixed(2)}m/s · F=${frame.telemetry.contact_force_n.toFixed(1)}N`;
      } else {
        text.textContent = 'Click any body to inspect real-time position, speed, and contact force';
      }
      if (flashTransient) this.flashContextPill(2500);
      return;
    }

    label.textContent = this.tool.toUpperCase();
    const hints: Record<ViewportTool, string> = {
      select: 'Click any body to inspect & highlight · Drag background to orbit',
      push: 'Drag dynamic body to apply spring-damper perturbation & auto-fork',
      force: 'Pull outward from any dynamic body (or Alt+Drag) for impulse vector J',
      obstacle: 'Toggle secondary obstacle / test mass visibility',
      probe: 'Inspect real-time CoM position, speed, and contact force readout',
    };
    text.textContent = hints[this.tool];
    if (flashTransient) {
      this.flashContextPill(2500);
    }
  }

  private flashContextPill(durationMs = 2500): void {
    const pill = this.q('#contextPill');
    pill.classList.add('visible');
    if (this.contextHintTimer !== null) clearTimeout(this.contextHintTimer);
    this.contextHintTimer = setTimeout(() => {
      this.contextHintTimer = null;
      pill.classList.remove('visible');
    }, durationMs);
  }

  private getCurrentActiveFrame(): SimFrame {
    if (this.wsClient.isLiveConnected() && this.livePoseFrame) {
      const adapted = adaptNativePoseFrame(
        this.livePoseFrame,
        this.currentScene.id,
        this.wsClient.getLatestJointTelemetry()
      );
      this.liveZOffsetM = adapted.zOffsetM;
      if (this.viewport.isSceneGraphActive()) {
        // In SceneGraph mode, geometry sits in true MuJoCo Z-up -> Three.js Y-up with zero vertical offset
        return {
          ...adapted.simFrame,
          contacts: this.livePoseFrame.contacts.map((c) => ({
            ...c,
            point: [c.point[0], c.point[2], -c.point[1]] as Vec3,
            normal: [c.normal[0], c.normal[2], -c.normal[1]] as Vec3,
          })),
        };
      }
      return adapted.simFrame;
    }
    const dag = this.dagStore.getState();
    return this.replayEngine.sampleAt(
      this.currentScene,
      this.dagStore.getActiveBranch(),
      dag.current_time_s,
      dag.branches
    );
  }

  private getTrailPoints(branchId: string): Vec3[] {
    const dag = this.dagStore.getState();
    const branch = dag.branches.find((b) => b.id === branchId);
    if (!branch) return [];
    const frames = this.replayEngine.getTrajectory(this.currentScene, branch, dag.branches);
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

    const activeSeries = this.replayEngine.sampleTelemetrySeries(
      this.currentScene,
      activeBranch,
      72,
      dag.branches
    );
    const baseSeries = showBaseline
      ? this.replayEngine.sampleTelemetrySeries(
          this.currentScene,
          baselineBranch,
          72,
          dag.branches
        )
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
      m3Delta.textContent = this.currentScene.id === 'scene_b_bracket_drop' ? 'TILT ⚠' : 'SLIP ⚠';
      m3Delta.className = 'spark-delta alert';
    } else {
      m3Delta.textContent = 'NOMINAL';
      m3Delta.className = 'spark-delta ok';
    }

    if (this.currentMode === 'C') {
      const liveJoint = this.wsClient.isLiveConnected()
        ? this.wsClient.getLatestJointTelemetry()
        : null;
      const jointFrame = liveJoint ?? activeFrame.jointTelemetry ?? null;
      if (jointFrame) {
        this.jointTelemetryPanel.update(jointFrame);
        this.q('#jointSourceTag').textContent = liveJoint
          ? `${jointFrame.joints.length}-DoF · LIVE WS`
          : `${jointFrame.joints.length}-DoF · ${this.currentSceneGraph?.scene_id ?? 'Preview'}`;
      }
    }
  }

  private startLoop(): void {
    this.lastLoopMs = performance.now();

    const tick = (nowMs: number) => {
      const dtWall = Math.min(0.05, Math.max(0.001, (nowMs - this.lastLoopMs) / 1000));
      this.lastLoopMs = nowMs;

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
        if (this.viewMode === 'workspace' && this.dragIk.isActive()) {
          const gpCmd = this.dragIk.pollGamepad(dtWall);
          if (gpCmd) this.handleDragIkTarget(gpCmd);
        }
      } else if (wsSnap.handoff.active) {
        this.q('#takeoverBannerTimer').textContent = `${wsSnap.handoff.remainingMs}ms`;
        const pct = Math.max(0, Math.min(100, Math.round(wsSnap.handoff.progress * 100)));
        this.q('#handoffProgressFill').style.width = `${pct}%`;
        this.renderAuthorityBadge(wsSnap);
      } else if (this.wasTakeoverHandoffPending) {
        this.handleTakeoverHandoffCompleted();
      }

      const activeBranch = this.dagStore.getActiveBranch();
      const baselineBranch = this.dagStore.getBaselineBranch();
      const updatedTimeS = this.dagStore.getState().current_time_s;
      const activeFrame = this.getCurrentActiveFrame();
      const baselineFrame = this.replayEngine.sampleAt(
        this.currentScene,
        baselineBranch,
        updatedTimeS,
        this.dagStore.getState().branches
      );

      // P2-2: Sync Mode C offline replay takeover_spans control cue when not in manual takeover
      const isLive = this.wsClient.isLiveConnected();
      const effectiveControlState: ControlState =
        isLive || isTakeover || wsSnap.handoff.active || wsSnap.controlState === 'FAULT_ESTOP' || wsSnap.controlState === 'POLICY_UNDER_PERTURBATION'
          ? wsSnap.controlState
          : this.currentMode === 'C' && activeFrame.replayControlState
            ? activeFrame.replayControlState
            : wsSnap.controlState;

      const viewportWrap = this.q<HTMLElement>('#viewportWrap');
      if (viewportWrap.dataset.controlState !== effectiveControlState) {
        viewportWrap.dataset.controlState = effectiveControlState;
        if (!isLive && !isTakeover && !wsSnap.handoff.active) {
          if (effectiveControlState === 'HUMAN_TAKEOVER') {
            this.q('#takeoverBannerTitle').textContent = 'REPLAY · HUMAN TAKEOVER SPAN';
            this.q('#takeoverBannerTimer').textContent = `${updatedTimeS.toFixed(2)}s`;
            this.q<HTMLButtonElement>('#btnHandBack').style.display = 'none';
          } else if (effectiveControlState === 'HANDOFF_BLENDING') {
            this.q('#takeoverBannerTitle').textContent = 'REPLAY · HANDOFF_BLENDING (200ms)';
            this.q('#takeoverBannerTimer').textContent = 'reset_chunk=true';
            this.q<HTMLButtonElement>('#btnHandBack').style.display = 'none';
          }
        }
      } else if (!isLive && !isTakeover && !wsSnap.handoff.active && effectiveControlState === 'HUMAN_TAKEOVER') {
        this.q('#takeoverBannerTimer').textContent = `${updatedTimeS.toFixed(2)}s`;
      }

      const blendedBodies: RigidBodyPose[] = this.wsClient.blendBodies(activeFrame.bodies);
      this.wsClient.setPreviewBodies(blendedBodies);

      const manualTakeover = isTakeover && this.dragIk.isActive();
      const ikState = manualTakeover ? this.dragIk.getState() : null;
      const shadowEePos: Vec3 | null =
        effectiveControlState === 'HUMAN_TAKEOVER'
          ? (baselineFrame.eePos ?? activeFrame.eePos ?? null)
          : null;

      this.viewport.renderFrame({
        activeFrame,
        baselineFrame,
        activeBodiesOverride: blendedBodies,
        showGhostDiff: activeBranch.id !== baselineBranch.id,
        activeTrail: this.getTrailPoints(activeBranch.id),
        baselineTrail: this.getTrailPoints(baselineBranch.id),
        takeoverActive: effectiveControlState === 'HUMAN_TAKEOVER',
        eePosOverride: ikState?.pos ?? null,
        eeQuatOverride: ikState?.quat ?? null,
        gripperOpenOverride: ikState?.gripperOpen ?? null,
        shadowEePos,
        selectedIkTarget: this.jointControlPanel.getSelectedIkTarget(),
        suppressLegacyOverlays: !isLive,
        isReadOnly: this.viewMode === 'export',
        nowMs,
      });

      this.orientationCompass.update(
        this.viewport.getCameraQuaternion(),
        this.themeManager.getTheme() === 'light'
      );

      if ((this.currentSceneGraph?.cameras.length ?? 0) > 0 || this.currentMode === 'C') {
        const livePolicy = isLive ? this.wsClient.getLatestPolicyStatus() : null;
        this.pipController.render({
          frame: activeFrame,
          controlState: effectiveControlState,
          authority: wsSnap.authority,
          platformTag: wsSnap.platformTag,
          isLiveConnected: isLive,
          liveFrames: isLive ? this.wsClient.getLatestCameraPipFrames() : undefined,
          policyStatus: livePolicy ?? activeFrame.policyStatus ?? null,
        });
      }

      const updatedDag = this.dagStore.getState();
      if (this.viewMode === 'workspace') {
        renderTimelineDAGCanvas(
          this.q<HTMLCanvasElement>('#timelineCanvas'),
          this.q('#timelineTrackArea'),
          updatedDag
        );
      }

      // Throttle numeric DOM readouts (#clockReadout, #expClock, sparklines) to ~20Hz
      this.telemetryTick += 1;
      if (this.telemetryTick % 3 === 0) {
        this.syncClockReadouts();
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
    el.textContent = '';
    const dot = document.createElement('span');
    dot.style.width = '7px';
    dot.style.height = '7px';
    dot.style.borderRadius = '50%';
    dot.style.background = `var(${accentVar})`;
    dot.style.display = 'inline-block';
    dot.style.flexShrink = '0';
    const text = document.createElement('span');
    text.textContent = message;
    el.append(dot, text);
    el.classList.add('show');
    if (this.toastTimer) clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => el.classList.remove('show'), 2800);
  }

  dispose(): void {
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    if (this.toastTimer !== null) {
      clearTimeout(this.toastTimer);
      this.toastTimer = null;
    }
    if (this.contextHintTimer !== null) {
      clearTimeout(this.contextHintTimer);
      this.contextHintTimer = null;
    }
    if (this.resizeTimer !== null) {
      clearTimeout(this.resizeTimer);
      this.resizeTimer = null;
    }
    if (this.diffHighlightTimer !== null) {
      clearTimeout(this.diffHighlightTimer);
      this.diffHighlightTimer = null;
    }
    this.sceneFetchAbort?.abort();
    this.sceneFetchAbort = null;
    window.removeEventListener('keydown', this.boundKeyDown);
    this.orientationCompass.dispose();
    this.sceneTreePanel.dispose();
    this.jointControlPanel.dispose();
    this.paramPanel.dispose();
    this.dragIk.deactivate();
    this.unsubscribeDag?.();
    this.unsubscribeDag = null;
    this.unsubscribeTheme?.();
    this.unsubscribeTheme = null;
    this.wsClient.clearListeners();
    this.wsClient.disconnectToOfflineDemo();
    this.pipController.dispose();
    this.viewport.dispose();
  }
}
