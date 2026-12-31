import {
  AuthoritySource,
  CameraPipEncoding,
  CameraPipFrameMsg,
  ControlState,
  PolicyStatusMsg,
} from '../protocol/types';
import { SimFrame } from '../sim/types';
import { formatProvenanceLabel } from '../ui/sanitize';
import { readCssToken } from '../ui/theme';

export type PipCameraView = 'wrist' | 'third' | 'depth';
export type DepthColormap = 'turbo' | 'viridis';

export interface PipBoundsRect {
  x: number;
  y: number;
}

export interface PipPolicyBadges {
  policyName: string;
  hzText: string;
  latencyText: string;
  chunkText: string;
  clockMode: string;
  stateLabel: string;
  connected: boolean;
}

export interface PipProvenanceInfo {
  label: string;
  isNative: boolean;
}

export interface PipRenderInput {
  frame: SimFrame;
  controlState: ControlState;
  authority: AuthoritySource;
  platformTag: string | null;
  isLiveConnected: boolean;
  liveFrames?: ReadonlyMap<string, CameraPipFrameMsg>;
  policyStatus?: PolicyStatusMsg | null;
}

function clamp01(v: number): number {
  if (!Number.isFinite(v)) return 0;
  return Math.max(0, Math.min(1, v));
}

/**
 * Clamps the PiP window top-left coordinates strictly inside the central 3D viewport
 * bounds (with configurable safety margin). Safe against small/collapsed viewports.
 */
export function clampPipPosition(
  x: number,
  y: number,
  pipWidth: number,
  pipHeight: number,
  viewportWidth: number,
  viewportHeight: number,
  margin = 8
): PipBoundsRect {
  const safeMargin = Number.isFinite(margin) && margin >= 0 ? margin : 8;
  const maxX = Math.max(safeMargin, viewportWidth - pipWidth - safeMargin);
  const maxY = Math.max(safeMargin, viewportHeight - pipHeight - safeMargin);
  const nx = Number.isFinite(x) ? Math.max(safeMargin, Math.min(maxX, x)) : safeMargin;
  const ny = Number.isFinite(y) ? Math.max(safeMargin, Math.min(maxY, y)) : safeMargin;
  return { x: Math.round(nx), y: Math.round(ny) };
}

/**
 * Honest Risk R1 provenance badge for the PiP window.
 * Never reports 'Native' offline or without a non-empty platform_tag.
 */
export function formatPipProvenance(
  authority: AuthoritySource,
  platformTag?: string | null,
  isLiveConnected = true
): PipProvenanceInfo {
  const effectiveAuthority: AuthoritySource = isLiveConnected ? authority : 'preview';
  const effectiveTag = isLiveConnected ? platformTag : null;
  const label = formatProvenanceLabel(effectiveAuthority, effectiveTag);
  return {
    label,
    isNative: label.startsWith('Native'),
  };
}

/**
 * Formats tabular-nums status badges for the Mode C PiP header & telemetry strip.
 */
export function formatPipPolicyBadges(
  status: PolicyStatusMsg | null | undefined,
  controlState: ControlState
): PipPolicyBadges {
  const stateLabel =
    controlState === 'HUMAN_TAKEOVER'
      ? 'TAKEOVER'
      : controlState === 'HANDOFF_BLENDING'
        ? 'BLENDING'
        : controlState === 'POLICY_UNDER_PERTURBATION'
          ? 'PERTURBED'
          : controlState === 'FAULT_ESTOP'
            ? 'FAULT'
            : controlState === 'HUMAN_PAUSED_EDIT'
              ? 'PAUSED'
              : controlState === 'IDLE'
                ? 'IDLE'
                : 'AUTONOMOUS';

  if (!status) {
    return {
      policyName: 'π0-fast',
      hzText: controlState === 'HUMAN_TAKEOVER' ? '0 Hz' : '20 Hz',
      latencyText: '18.0 ms',
      chunkText: 'Chunk 00/16',
      clockMode: controlState === 'HUMAN_TAKEOVER' ? 'PACED' : 'LOCKSTEP',
      stateLabel,
      connected: controlState !== 'HUMAN_TAKEOVER',
    };
  }

  const hz = Number.isFinite(status.control_hz) ? Math.max(0, status.control_hz) : 0;
  const latency = Number.isFinite(status.p99_latency_ms) ? Math.max(0, status.p99_latency_ms) : 0;
  const chunkLen = Math.max(1, Math.round(status.action_chunk_len));
  const chunkIdx = Math.max(0, Math.round(status.action_chunk_idx));
  const padWidth = String(chunkLen).length;

  return {
    policyName: status.policy_name.trim() || 'policy',
    hzText: `${hz >= 100 ? Math.round(hz) : hz.toFixed(hz % 1 === 0 ? 0 : 1)} Hz`,
    latencyText: `${latency.toFixed(1)} ms`,
    chunkText: `Chunk ${String(chunkIdx).padStart(padWidth, '0')}/${chunkLen}`,
    clockMode: status.clock_mode.toUpperCase(),
    stateLabel,
    connected: status.connected,
  };
}

/**
 * Turbo & Viridis scientific depth colormaps (returns [r, g, b] in 0..255).
 * Turbo polynomial approximation by Anton Mikhailov (Google AI, Apache-2.0).
 */
const VIRIDIS_STOPS: ReadonlyArray<[number, number, number]> = [
  [68, 1, 84],
  [72, 40, 120],
  [62, 74, 137],
  [49, 104, 142],
  [38, 130, 142],
  [31, 158, 137],
  [53, 183, 121],
  [109, 205, 89],
  [180, 222, 44],
  [253, 231, 37],
];

export function sampleDepthColormap(tRaw: number, map: DepthColormap): [number, number, number] {
  const t = clamp01(tRaw);
  if (map === 'viridis') {
    const scaled = t * (VIRIDIS_STOPS.length - 1);
    const lo = Math.floor(scaled);
    const hi = Math.min(VIRIDIS_STOPS.length - 1, lo + 1);
    const frac = scaled - lo;
    const c0 = VIRIDIS_STOPS[lo]!;
    const c1 = VIRIDIS_STOPS[hi]!;
    return [
      Math.round(c0[0] + (c1[0] - c0[0]) * frac),
      Math.round(c0[1] + (c1[1] - c0[1]) * frac),
      Math.round(c0[2] + (c1[2] - c0[2]) * frac),
    ];
  }

  // Turbo polynomial approximation
  const r = clamp01(
    0.13572138 +
      t * (4.6153926 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))))
  );
  const g = clamp01(
    0.09140261 +
      t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))))
  );
  const b = clamp01(
    0.1066733 +
      t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))))
  );
  return [Math.round(r * 255), Math.round(g * 255), Math.round(b * 255)];
}

/**
 * Converts a 16-bit millimeter depth buffer into an RGBA Uint8ClampedArray using
 * the selected Turbo or Viridis pseudo-color map.
 */
export function colorizeDepth16Buffer(
  depthU16: Uint16Array,
  width: number,
  height: number,
  map: DepthColormap,
  depthMinM = 0.03,
  depthMaxM = 1.5
): Uint8ClampedArray {
  const pixelCount = Math.max(0, Math.min(depthU16.length, width * height));
  const rgba = new Uint8ClampedArray(width * height * 4);
  const minMm = Math.max(0, depthMinM * 1000);
  const maxMm = Math.max(minMm + 1, depthMaxM * 1000);
  const span = maxMm - minMm;

  for (let i = 0; i < pixelCount; i++) {
    const raw = depthU16[i] ?? 0;
    const norm = raw === 0 ? 0 : 1 - clamp01((raw - minMm) / span);
    const [r, g, b] = sampleDepthColormap(norm, map);
    const off = i * 4;
    rgba[off] = r;
    rgba[off + 1] = g;
    rgba[off + 2] = b;
    rgba[off + 3] = 255;
  }
  return rgba;
}

/**
 * Builds a strictly whitelisted image data URL for validated base64 camera frames.
 * Only permits rgb8_png_b64, depth16_png_b64, and jpeg_b64.
 */
export function buildSafeCameraDataUrl(encoding: CameraPipEncoding, dataB64: string): string | null {
  if (!dataB64 || dataB64.length === 0) return null;
  if (encoding === 'rgb8_png_b64' || encoding === 'depth16_png_b64') {
    return `data:image/png;base64,${dataB64}`;
  }
  if (encoding === 'jpeg_b64') {
    return `data:image/jpeg;base64,${dataB64}`;
  }
  return null;
}

/**
 * Resolves the best matching live WS camera_pip_frame for the active PiP view tab.
 */
export function selectLiveCameraFrame(
  frames: ReadonlyMap<string, CameraPipFrameMsg> | undefined,
  camView: PipCameraView
): CameraPipFrameMsg | null {
  if (!frames || frames.size === 0) return null;

  if (camView === 'depth') {
    const wrist = frames.get('wrist');
    if (wrist && wrist.encoding === 'depth16_png_b64') return wrist;
    for (const f of frames.values()) {
      if (f.encoding === 'depth16_png_b64') return f;
    }
    return null;
  }

  if (camView === 'wrist') {
    const direct = frames.get('wrist') ?? frames.get('cam_wrist');
    if (direct && direct.encoding !== 'depth16_png_b64') return direct;
    for (const f of frames.values()) {
      if (f.camera_id.includes('wrist') && f.encoding !== 'depth16_png_b64') return f;
    }
    return null;
  }

  const directThird = frames.get('third_person') ?? frames.get('cam_front') ?? frames.get('third');
  if (directThird && directThird.encoding !== 'depth16_png_b64') return directThird;
  for (const f of frames.values()) {
    if (
      (f.camera_id.includes('third') || f.camera_id.includes('front')) &&
      f.encoding !== 'depth16_png_b64'
    ) {
      return f;
    }
  }
  return null;
}

function rgbStr(rgb: [number, number, number]): string {
  return `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
}

function drawDepthColorbarLegend(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  colormap: DepthColormap,
  minM: number,
  maxM: number
): void {
  const barX = w - 16;
  const barY = 10;
  const barW = 8;
  const barH = Math.max(24, h - 34);

  const grad = ctx.createLinearGradient(0, barY, 0, barY + barH);
  for (let i = 0; i <= 8; i++) {
    const frac = i / 8;
    // Top = near (high warmth/bright), Bottom = far
    grad.addColorStop(frac, rgbStr(sampleDepthColormap(1 - frac, colormap)));
  }

  ctx.save();
  ctx.fillStyle = grad;
  ctx.fillRect(barX, barY, barW, barH);
  ctx.strokeStyle = readCssToken('--border-strong', 'rgba(255,255,255,0.25)');
  ctx.lineWidth = 1;
  ctx.strokeRect(barX, barY, barW, barH);

  ctx.font = `600 8px ${readCssToken('--font-mono', 'ui-monospace, monospace')}`;
  ctx.textAlign = 'right';
  ctx.fillStyle = readCssToken('--pip-tag-text', '#D4DBE6');
  ctx.fillText(`${minM.toFixed(2)}m`, barX - 3, barY + 7);
  ctx.fillText(`${maxM.toFixed(2)}m`, barX - 3, barY + barH);
  ctx.restore();
}

/**
 * High-fidelity Canvas 2D procedural Robot Camera PiP renderer for Offline Demo mode
 * and safe fallback when live WS frame decoding fails.
 * Strictly reads RGB-mode colors from CSS Design Tokens for full Dark & Light theme compliance.
 */
export function renderRobotCameraPiP(
  canvas: HTMLCanvasElement,
  tagEl: HTMLElement | null,
  frame: SimFrame,
  camView: PipCameraView,
  controlState: ControlState,
  colormap: DepthColormap = 'turbo'
): void {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  const isDepth = camView === 'depth';
  const isThird = camView === 'third';

  const bg = ctx.createLinearGradient(0, 0, 0, h);
  if (isDepth) {
    bg.addColorStop(0, rgbStr(sampleDepthColormap(0.08, colormap)));
    bg.addColorStop(0.55, rgbStr(sampleDepthColormap(0.32, colormap)));
    bg.addColorStop(1, rgbStr(sampleDepthColormap(0.58, colormap)));
  } else {
    bg.addColorStop(0, readCssToken('--pip-canvas-bg-top', '#141923'));
    bg.addColorStop(1, readCssToken('--pip-canvas-bg-bot', '#0C0F14'));
  }
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, w, h);

  // Perspective tabletop lines
  ctx.strokeStyle = isDepth
    ? 'rgba(255,255,255,0.14)'
    : readCssToken('--pip-grid-line', 'rgba(255,255,255,0.08)');
  ctx.lineWidth = 1;
  for (let i = -3; i <= 3; i++) {
    ctx.beginPath();
    ctx.moveTo(w / 2 + i * 24, 24);
    ctx.lineTo(w / 2 + i * 68, h);
    ctx.stroke();
  }
  for (let row = 1; row <= 3; row++) {
    const ry = 26 + row * ((h - 26) / 3.4);
    ctx.beginPath();
    ctx.moveTo(0, ry);
    ctx.lineTo(w, ry);
    ctx.stroke();
  }

  const mug = frame.bodies.find((b) => b.entity === 'ceramic_mug');
  const obs = frame.bodies.find((b) => b.entity === 'obstacle_block');
  const mugPos = mug?.pos ?? [0.24, 0.09, 0.02];
  const obsPos = obs?.pos ?? [0.0, 0.08, 0.18];
  const eePos = frame.eePos ?? [0.1, 0.35, 0.0];
  const gripperOpen = frame.gripperOpen ?? 0.65;
  const slip = frame.telemetry.slip_detected;

  const humanColor = readCssToken('--sem-human', '#06B6D4');
  const agentColor = readCssToken('--sem-agent', '#8B5CF6');
  const forceColor = readCssToken('--sem-force', '#F59E0B');
  const alertColor = readCssToken('--sem-alert', '#EF4444');
  const okColor = readCssToken('--sem-policy-ok', '#10B981');
  const gripperFill = readCssToken('--pip-gripper-fill', '#323B4C');

  const relX = isThird ? (mugPos[0] - 0.12) * 165 : (mugPos[0] - eePos[0]) * 260;
  const relY = isThird ? (0.34 - mugPos[1]) * 95 : (mugPos[2] - eePos[2]) * 220;
  const cx = w * 0.5 + relX;
  const cy = h * 0.52 + relY;
  const rad = isThird ? 16 : Math.max(12, 32 - eePos[1] * 34);

  // Target zone & obstacle block in 3rd-person or wide wrist view
  const obsX = isThird ? w * 0.5 + (obsPos[0] - 0.12) * 165 : w * 0.5 + (obsPos[0] - eePos[0]) * 240;
  const obsY = isThird ? h * 0.54 + (0.32 - obsPos[1]) * 90 : h * 0.52 + (obsPos[2] - eePos[2]) * 200;
  if (obsX > -12 && obsX < w + 12 && obsY > -12 && obsY < h + 12) {
    ctx.fillStyle = isDepth ? rgbStr(sampleDepthColormap(0.68, colormap)) : readCssToken('--sem-force-bg', 'rgba(245,158,11,0.2)');
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.8, colormap)) : forceColor;
    ctx.lineWidth = 1.2;
    ctx.fillRect(obsX - 10, obsY - 10, 20, 20);
    ctx.strokeRect(obsX - 10, obsY - 10, 20, 20);
  }

  if (isThird) {
    // Target zone ring
    const tzX = w * 0.5 + (-0.16 - 0.12) * 165;
    const tzY = h * 0.72;
    ctx.save();
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.5, colormap)) : okColor;
    ctx.setLineDash([3, 2]);
    ctx.beginPath();
    ctx.ellipse(tzX, tzY, 16, 7, 0, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();

    // Articulated robot arm silhouette in 3rd person view
    const baseX = w * 0.2;
    const baseY = h * 0.84;
    const eeScreenX = w * 0.5 + (eePos[0] - 0.12) * 165;
    const eeScreenY = h * 0.52 + (0.34 - eePos[1]) * 95;
    const elbowX = (baseX + eeScreenX) * 0.5 - 12;
    const elbowY = Math.min(baseY, eeScreenY) - 24;
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.84, colormap)) : gripperFill;
    ctx.lineWidth = 5;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(baseX, baseY);
    ctx.lineTo(elbowX, elbowY);
    ctx.lineTo(eeScreenX, eeScreenY);
    ctx.stroke();
  }

  // Ceramic mug body + handle
  ctx.beginPath();
  ctx.arc(cx, cy, rad, 0, Math.PI * 2);
  ctx.fillStyle = isDepth
    ? rgbStr(sampleDepthColormap(0.82, colormap))
    : readCssToken('--sem-human-bg', 'rgba(6, 182, 212, 0.24)');
  ctx.fill();
  ctx.strokeStyle = isDepth
    ? rgbStr(sampleDepthColormap(0.95, colormap))
    : slip
      ? alertColor
      : humanColor;
  ctx.lineWidth = slip ? 2.1 : 1.6;
  ctx.stroke();

  // Mug handle
  ctx.beginPath();
  ctx.arc(cx + rad * 0.92, cy, Math.max(4, rad * 0.34), -Math.PI * 0.45, Math.PI * 0.45);
  ctx.stroke();

  // Wrist gripper jaws
  if (!isThird) {
    const gap = 16 + gripperOpen * 38;
    ctx.fillStyle = isDepth ? rgbStr(sampleDepthColormap(0.94, colormap)) : gripperFill;
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(1.0, colormap)) : readCssToken('--border-strong', 'rgba(255,255,255,0.2)');
    ctx.lineWidth = 1;
    ctx.fillRect(w / 2 - gap - 15, h - 34, 15, 34);
    ctx.strokeRect(w / 2 - gap - 15, h - 34, 15, 34);
    ctx.fillRect(w / 2 + gap, h - 34, 15, 34);
    ctx.strokeRect(w / 2 + gap, h - 34, 15, 34);
  }

  // Action chunk servo vector & optical crosshair
  const isHuman = controlState === 'HUMAN_TAKEOVER';
  const isBlending = controlState === 'HANDOFF_BLENDING';
  const reticleColor = isHuman ? humanColor : isBlending ? agentColor : slip ? alertColor : agentColor;
  ctx.strokeStyle = reticleColor;
  ctx.lineWidth = 1.2;
  ctx.setLineDash([3, 2]);
  ctx.beginPath();
  ctx.moveTo(w / 2, h / 2);
  ctx.lineTo(cx, cy);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.beginPath();
  ctx.arc(w / 2, h / 2, 7, 0, Math.PI * 2);
  ctx.stroke();

  // Grasp progress micro-bar along top edge
  const prog = clamp01((frame.telemetry.grasp_progress_pct ?? 0) / 100);
  ctx.fillStyle = isHuman ? humanColor : okColor;
  ctx.fillRect(0, 0, w * prog, 2);

  if (isDepth) {
    drawDepthColorbarLegend(ctx, w, h, colormap, 0.03, 1.5);
  }

  if (tagEl) {
    const mapLabel = colormap.toUpperCase();
    tagEl.textContent = isDepth
      ? `DEPTH · ${mapLabel} 16-BIT · 0.03m–1.50m`
      : isThird
        ? `CAM_FRONT · 320×240 · ${Math.round(frame.telemetry.grasp_progress_pct)}%`
        : `CAM_WRIST · 224×224 · ${isHuman ? 'TELEOP IK' : 'ACTION CHUNK'}`;
  }
}

export interface RobotCameraPipElements {
  pipWindow: HTMLElement;
  dragHandle: HTMLElement;
  viewportWrap: HTMLElement;
  canvas: HTMLCanvasElement;
  tagEl: HTMLElement;
  collapseBtn: HTMLButtonElement;
  colormapBtn: HTMLButtonElement;
  policyNameEl: HTMLElement;
  policyMetricsEl: HTMLElement;
  chunkBadgeEl: HTMLElement;
  clockBadgeEl: HTMLElement;
  stateBadgeEl: HTMLElement;
  provenanceBadgeEl: HTMLElement;
  viewTabs: NodeListOf<HTMLButtonElement> | HTMLButtonElement[];
}

interface CachedDecodedImage {
  signature: string;
  img: HTMLImageElement;
  loaded: boolean;
  failed: boolean;
}

/**
 * Full Mode C Robot Camera PiP Controller:
 * - Pointer drag with viewport boundary clamping + resize re-clamping
 * - Collapse / expand toggle with position preservation & re-clamping
 * - Wrist RGB / 3rd Person RGB / Depth (Turbo & Viridis) view switching
 * - Live WS camera_pip_frame decoding (rgb8_png_b64, jpeg_b64, depth16_png_b64)
 *   with safe error fallback and zero URL leaks
 * - AbortController cleanup in dispose()
 */
export class RobotCameraPipController {
  private els: RobotCameraPipElements;
  private abortController = new AbortController();
  private camView: PipCameraView = 'wrist';
  private colormap: DepthColormap = 'turbo';
  private collapsed = false;
  private hasCustomPosition = false;
  private customX = 14;
  private customY = 14;
  private decodedCache = new Map<string, CachedDecodedImage>();
  private depthScratchCanvas: HTMLCanvasElement | null = null;
  private resizeObserver: ResizeObserver | null = null;

  constructor(els: RobotCameraPipElements) {
    this.els = els;
    this.bindEvents();
    this.syncControlsUi();
  }

  getView(): PipCameraView {
    return this.camView;
  }

  setView(view: PipCameraView): void {
    this.camView = view;
    this.syncControlsUi();
  }

  getColormap(): DepthColormap {
    return this.colormap;
  }

  toggleColormap(): DepthColormap {
    this.colormap = this.colormap === 'turbo' ? 'viridis' : 'turbo';
    this.syncControlsUi();
    return this.colormap;
  }

  isCollapsed(): boolean {
    return this.collapsed;
  }

  setCollapsed(collapsed: boolean): void {
    this.collapsed = collapsed;
    this.els.pipWindow.classList.toggle('collapsed', collapsed);
    this.els.collapseBtn.textContent = collapsed ? '▸' : '▾';
    this.els.collapseBtn.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    this.clampCurrentPositionToViewport();
  }

  clearDecodedFrames(): void {
    this.decodedCache.clear();
  }

  clampCurrentPositionToViewport(): void {
    if (!this.hasCustomPosition) return;
    const parent = this.els.viewportWrap.getBoundingClientRect();
    const rect = this.els.pipWindow.getBoundingClientRect();
    if (parent.width <= 0 || parent.height <= 0) return;
    const clamped = clampPipPosition(
      this.customX,
      this.customY,
      rect.width || 276,
      rect.height || (this.collapsed ? 34 : 210),
      parent.width,
      parent.height,
      8
    );
    this.applyPosition(clamped.x, clamped.y);
  }

  render(input: PipRenderInput): void {
    const badges = formatPipPolicyBadges(input.policyStatus, input.controlState);
    const provenance = formatPipProvenance(
      input.authority,
      input.platformTag,
      input.isLiveConnected
    );

    this.els.policyNameEl.textContent = badges.policyName;
    this.els.policyMetricsEl.textContent = `${badges.hzText} · ${badges.latencyText}`;
    this.els.chunkBadgeEl.textContent = badges.chunkText;
    this.els.clockBadgeEl.textContent = badges.clockMode;
    this.els.stateBadgeEl.textContent = badges.stateLabel;
    this.els.provenanceBadgeEl.textContent = provenance.label;
    this.els.provenanceBadgeEl.classList.toggle('native', provenance.isNative);

    if (this.collapsed) return;

    const liveFrame = input.isLiveConnected
      ? selectLiveCameraFrame(input.liveFrames, this.camView)
      : null;

    if (liveFrame && this.tryRenderLiveFrame(liveFrame)) {
      return;
    }

    renderRobotCameraPiP(
      this.els.canvas,
      this.els.tagEl,
      input.frame,
      this.camView,
      input.controlState,
      this.colormap
    );
  }

  private tryRenderLiveFrame(liveFrame: CameraPipFrameMsg): boolean {
    if (typeof Image === 'undefined') return false;
    const dataUrl = buildSafeCameraDataUrl(liveFrame.encoding, liveFrame.data_b64);
    if (!dataUrl) return false;

    const sig = `${liveFrame.camera_id}:${liveFrame.encoding}:${liveFrame.sim_step}:${liveFrame.data_b64.length}`;
    let entry = this.decodedCache.get(liveFrame.camera_id);

    if (!entry || entry.signature !== sig) {
      const img = new Image();
      const nextEntry: CachedDecodedImage = {
        signature: sig,
        img,
        loaded: false,
        failed: false,
      };
      img.onload = () => {
        nextEntry.loaded = true;
      };
      img.onerror = () => {
        nextEntry.failed = true;
      };
      img.src = dataUrl;
      this.decodedCache.set(liveFrame.camera_id, nextEntry);
      entry = nextEntry;
    }

    if (entry.failed || !entry.loaded) return false;

    const ctx = this.els.canvas.getContext('2d');
    if (!ctx) return false;
    const w = this.els.canvas.width;
    const h = this.els.canvas.height;

    try {
      if (liveFrame.encoding === 'depth16_png_b64') {
        this.renderDecodedDepthImage(ctx, entry.img, w, h, liveFrame);
      } else {
        ctx.clearRect(0, 0, w, h);
        ctx.drawImage(entry.img, 0, 0, w, h);
      }
      const depthMin = liveFrame.depth_min_m ?? 0.03;
      const depthMax = liveFrame.depth_max_m ?? 1.5;
      this.els.tagEl.textContent =
        liveFrame.encoding === 'depth16_png_b64'
          ? `${liveFrame.camera_id.toUpperCase()} · ${this.colormap.toUpperCase()} · ${depthMin.toFixed(2)}–${depthMax.toFixed(2)}m`
          : `${liveFrame.camera_id.toUpperCase()} · ${liveFrame.width}×${liveFrame.height} · STEP ${liveFrame.sim_step}`;
      return true;
    } catch {
      entry.failed = true;
      return false;
    }
  }

  private renderDecodedDepthImage(
    ctx: CanvasRenderingContext2D,
    img: HTMLImageElement,
    w: number,
    h: number,
    liveFrame: CameraPipFrameMsg
  ): void {
    if (!this.depthScratchCanvas && typeof document !== 'undefined') {
      this.depthScratchCanvas = document.createElement('canvas');
    }
    const scratch = this.depthScratchCanvas;
    if (!scratch) {
      ctx.drawImage(img, 0, 0, w, h);
      return;
    }
    if (scratch.width !== w || scratch.height !== h) {
      scratch.width = w;
      scratch.height = h;
    }
    const sctx = scratch.getContext('2d', { willReadFrequently: true });
    if (!sctx) {
      ctx.drawImage(img, 0, 0, w, h);
      return;
    }
    sctx.drawImage(img, 0, 0, w, h);
    const imgData = sctx.getImageData(0, 0, w, h);
    const data = imgData.data;
    for (let i = 0; i < data.length; i += 4) {
      // Grayscale intensity proxy from decoded PNG (near=bright or far=bright normalized 0..1)
      const norm = (data[i] ?? 0) / 255;
      const [r, g, b] = sampleDepthColormap(norm, this.colormap);
      data[i] = r;
      data[i + 1] = g;
      data[i + 2] = b;
      data[i + 3] = 255;
    }
    ctx.putImageData(imgData, 0, 0);
    drawDepthColorbarLegend(
      ctx,
      w,
      h,
      this.colormap,
      liveFrame.depth_min_m ?? 0.03,
      liveFrame.depth_max_m ?? 1.5
    );
  }

  private applyPosition(x: number, y: number): void {
    this.hasCustomPosition = true;
    this.customX = x;
    this.customY = y;
    this.els.pipWindow.style.left = `${x}px`;
    this.els.pipWindow.style.top = `${y}px`;
    this.els.pipWindow.style.right = 'auto';
    this.els.pipWindow.style.bottom = 'auto';
  }

  private syncControlsUi(): void {
    const tabs = Array.from(this.els.viewTabs);
    for (const tab of tabs) {
      tab.classList.toggle('active', tab.dataset.pipCam === this.camView);
    }
    this.els.colormapBtn.textContent = this.colormap === 'turbo' ? 'Turbo' : 'Viridis';
    this.els.colormapBtn.style.display = this.camView === 'depth' ? 'inline-flex' : 'none';
  }

  private bindEvents(): void {
    const { signal } = this.abortController;

    this.els.collapseBtn.addEventListener(
      'click',
      () => {
        this.setCollapsed(!this.collapsed);
      },
      { signal }
    );

    this.els.colormapBtn.addEventListener(
      'click',
      () => {
        this.toggleColormap();
      },
      { signal }
    );

    const tabs = Array.from(this.els.viewTabs);
    for (const tab of tabs) {
      tab.addEventListener(
        'click',
        () => {
          const next = tab.dataset.pipCam as PipCameraView | undefined;
          if (next === 'wrist' || next === 'third' || next === 'depth') {
            this.setView(next);
          }
        },
        { signal }
      );
    }

    let drag:
      | { ox: number; oy: number; pw: number; ph: number; pl: number; pt: number; w: number; h: number }
      | null = null;

    this.els.dragHandle.addEventListener(
      'pointerdown',
      (e) => {
        if ((e.target as HTMLElement | null)?.closest('button')) return;
        const rect = this.els.pipWindow.getBoundingClientRect();
        const parent = this.els.viewportWrap.getBoundingClientRect();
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
        if (typeof this.els.dragHandle.setPointerCapture === 'function') {
          this.els.dragHandle.setPointerCapture(e.pointerId);
        }
      },
      { signal }
    );

    this.els.dragHandle.addEventListener(
      'pointermove',
      (e) => {
        if (!drag) return;
        const clamped = clampPipPosition(
          e.clientX - drag.pl - drag.ox,
          e.clientY - drag.pt - drag.oy,
          drag.w,
          drag.h,
          drag.pw,
          drag.ph,
          8
        );
        this.applyPosition(clamped.x, clamped.y);
      },
      { signal }
    );

    const stopDrag = () => {
      drag = null;
    };
    this.els.dragHandle.addEventListener('pointerup', stopDrag, { signal });
    this.els.dragHandle.addEventListener('pointercancel', stopDrag, { signal });

    if (typeof window !== 'undefined') {
      window.addEventListener('resize', () => this.clampCurrentPositionToViewport(), { signal });
    }

    if (typeof ResizeObserver !== 'undefined') {
      this.resizeObserver = new ResizeObserver(() => this.clampCurrentPositionToViewport());
      this.resizeObserver.observe(this.els.viewportWrap);
    }
  }

  dispose(): void {
    this.abortController.abort();
    this.resizeObserver?.disconnect();
    this.resizeObserver = null;
    this.decodedCache.clear();
    this.depthScratchCanvas = null;
  }
}
