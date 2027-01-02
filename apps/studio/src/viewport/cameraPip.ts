import {
  AuthoritySource,
  CameraPipEncoding,
  CameraPipFrameMsg,
  ControlState,
  PolicyStatusMsg,
  makeCameraPipChannelKey,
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
 * Never reports 'Native' offline, without a non-empty platform_tag, or when the active
 * PiP view fell back to procedural Canvas 2D rendering (hasLiveRenderedFrame === false).
 */
export function formatPipProvenance(
  authority: AuthoritySource,
  platformTag?: string | null,
  isLiveConnected = true,
  hasLiveRenderedFrame = true
): PipProvenanceInfo {
  const isAuthoritativeLive = isLiveConnected && hasLiveRenderedFrame;
  const effectiveAuthority: AuthoritySource = isAuthoritativeLive ? authority : 'preview';
  const effectiveTag = isAuthoritativeLive ? platformTag : null;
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

function evaluateDepthColormapRaw(tRaw: number, map: DepthColormap): [number, number, number] {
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
 * P2-2: Precomputed 256-entry RGB LUTs (768 bytes each) for O(1) depth pseudo-color
 * mapping without per-pixel polynomial evaluation at 60Hz.
 */
function buildDepthColormapLut(map: DepthColormap): Uint8Array {
  const lut = new Uint8Array(256 * 3);
  for (let i = 0; i < 256; i++) {
    const [r, g, b] = evaluateDepthColormapRaw(i / 255, map);
    const off = i * 3;
    lut[off] = r;
    lut[off + 1] = g;
    lut[off + 2] = b;
  }
  return lut;
}

const TURBO_LUT_RGB = buildDepthColormapLut('turbo');
const VIRIDIS_LUT_RGB = buildDepthColormapLut('viridis');

export function getDepthColormapLut(map: DepthColormap): Uint8Array {
  return map === 'viridis' ? VIRIDIS_LUT_RGB : TURBO_LUT_RGB;
}

export function sampleDepthColormap(tRaw: number, map: DepthColormap): [number, number, number] {
  const idx = Math.round(clamp01(tRaw) * 255) * 3;
  const lut = getDepthColormapLut(map);
  return [lut[idx] ?? 0, lut[idx + 1] ?? 0, lut[idx + 2] ?? 0];
}

/**
 * P2-5: Standard metric Depth16 polarity convention (aligned with SimCore actua-render):
 *   - Near = smaller depth / darker raw value -> normalized 0.0
 *   - Far  = larger depth / brighter raw value -> normalized 1.0
 *   - Linearly maps [depthMinM, depthMaxM] (in millimeters) onto [0, 1] using the
 *     precomputed 256-entry Turbo / Viridis LUT.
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
  const invSpan = 1 / (maxMm - minMm);
  const lut = getDepthColormapLut(map);

  for (let i = 0; i < pixelCount; i++) {
    const raw = depthU16[i] ?? 0;
    // Standard metric Depth16: depth_min_m -> 0 (near/dark), depth_max_m -> 255 (far/bright)
    const norm = raw === 0 ? 0 : clamp01((raw - minMm) * invSpan);
    const lutOff = Math.round(norm * 255) * 3;
    const off = i * 4;
    rgba[off] = lut[lutOff] ?? 0;
    rgba[off + 1] = lut[lutOff + 1] ?? 0;
    rgba[off + 2] = lut[lutOff + 2] ?? 0;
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
 * P1-1: Resolves the best matching live WS camera_pip_frame for the active PiP view tab
 * from a composite-keyed (`${camera_id}:${channel}`) or legacy map so RGB and Depth
 * channels from the same camera coexist without overwriting each other.
 */
export function selectLiveCameraFrame(
  frames: ReadonlyMap<string, CameraPipFrameMsg> | undefined,
  camView: PipCameraView
): CameraPipFrameMsg | null {
  if (!frames || frames.size === 0) return null;

  if (camView === 'depth') {
    const directDepth =
      frames.get(makeCameraPipChannelKey('wrist', 'depth')) ??
      frames.get(makeCameraPipChannelKey('cam_wrist', 'depth')) ??
      frames.get(makeCameraPipChannelKey('third_person', 'depth')) ??
      frames.get(makeCameraPipChannelKey('cam_front', 'depth'));
    if (directDepth && directDepth.encoding === 'depth16_png_b64') return directDepth;
    for (const f of frames.values()) {
      if (f.encoding === 'depth16_png_b64') return f;
    }
    return null;
  }

  if (camView === 'wrist') {
    const direct =
      frames.get(makeCameraPipChannelKey('wrist', 'color')) ??
      frames.get(makeCameraPipChannelKey('cam_wrist', 'color')) ??
      frames.get('wrist') ??
      frames.get('cam_wrist');
    if (direct && direct.encoding !== 'depth16_png_b64') return direct;
    for (const f of frames.values()) {
      if (f.camera_id.includes('wrist') && f.encoding !== 'depth16_png_b64') return f;
    }
    return null;
  }

  const directThird =
    frames.get(makeCameraPipChannelKey('third_person', 'color')) ??
    frames.get(makeCameraPipChannelKey('cam_front', 'color')) ??
    frames.get(makeCameraPipChannelKey('third', 'color')) ??
    frames.get('third_person') ??
    frames.get('cam_front') ??
    frames.get('third');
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

function drawLegendLabelPill(
  ctx: CanvasRenderingContext2D,
  text: string,
  rightX: number,
  topY: number
): void {
  const padX = 3;
  const pillH = 11;
  const measuredW =
    typeof ctx.measureText === 'function' ? Math.ceil(ctx.measureText(text).width) : text.length * 5;
  const pillW = Math.max(24, measuredW + padX * 2);
  const pillX = rightX - pillW;

  ctx.fillStyle = readCssToken('--pip-tag-bg', 'rgba(11, 13, 17, 0.74)');
  ctx.fillRect(pillX, topY, pillW, pillH);
  ctx.strokeStyle = readCssToken('--border-subtle', 'rgba(255, 255, 255, 0.12)');
  ctx.lineWidth = 1;
  ctx.strokeRect(pillX, topY, pillW, pillH);

  ctx.fillStyle = readCssToken('--pip-tag-text', '#D4DBE6');
  ctx.textAlign = 'right';
  ctx.fillText(text, rightX - padX, topY + 8.5);
}

/**
 * Draws the Turbo/Viridis depth colorbar legend with standard metric Depth16 polarity
 * (top = depth_min_m near/norm=0, bottom = depth_max_m far/norm=1) and tokenized
 * `--pip-tag-bg` label pills for crisp contrast in both Light and Dark themes (P2-3, P2-5).
 */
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
    // Standard metric Depth16: top = near (minM -> 0.0), bottom = far (maxM -> 1.0)
    grad.addColorStop(frac, rgbStr(sampleDepthColormap(frac, colormap)));
  }

  ctx.save();
  ctx.fillStyle = grad;
  ctx.fillRect(barX, barY, barW, barH);
  ctx.strokeStyle = readCssToken('--border-strong', 'rgba(255,255,255,0.25)');
  ctx.lineWidth = 1;
  ctx.strokeRect(barX, barY, barW, barH);

  ctx.font = `600 8px ${readCssToken('--font-mono', 'ui-monospace, monospace')}`;
  drawLegendLabelPill(ctx, `${minM.toFixed(2)}m`, barX - 3, barY - 1);
  drawLegendLabelPill(ctx, `${maxM.toFixed(2)}m`, barX - 3, barY + barH - 10);
  ctx.restore();
}

/**
 * High-fidelity Canvas 2D procedural Robot Camera PiP renderer for Offline Demo mode
 * and safe fallback when live WS frame decoding is unavailable.
 * Strictly reads RGB-mode colors from CSS Design Tokens for full Dark & Light theme compliance.
 * Depth mode follows standard metric Depth16 polarity (near=low/0.0, far=high/1.0).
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
    // Far backdrop (high metric depth -> 0.90) to mid-tabletop (0.55)
    bg.addColorStop(0, rgbStr(sampleDepthColormap(0.92, colormap)));
    bg.addColorStop(0.55, rgbStr(sampleDepthColormap(0.72, colormap)));
    bg.addColorStop(1, rgbStr(sampleDepthColormap(0.50, colormap)));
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
    ctx.fillStyle = isDepth
      ? rgbStr(sampleDepthColormap(0.38, colormap))
      : readCssToken('--sem-force-bg', 'rgba(245,158,11,0.2)');
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.26, colormap)) : forceColor;
    ctx.lineWidth = 1.2;
    ctx.fillRect(obsX - 10, obsY - 10, 20, 20);
    ctx.strokeRect(obsX - 10, obsY - 10, 20, 20);
  }

  if (isThird) {
    // Target zone ring
    const tzX = w * 0.5 + (-0.16 - 0.12) * 165;
    const tzY = h * 0.72;
    ctx.save();
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.55, colormap)) : okColor;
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
    ctx.strokeStyle = isDepth ? rgbStr(sampleDepthColormap(0.18, colormap)) : gripperFill;
    ctx.lineWidth = 5;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(baseX, baseY);
    ctx.lineTo(elbowX, elbowY);
    ctx.lineTo(eeScreenX, eeScreenY);
    ctx.stroke();
  }

  // Ceramic mug body + handle (closer metric depth -> lower norm ~0.22)
  ctx.beginPath();
  ctx.arc(cx, cy, rad, 0, Math.PI * 2);
  ctx.fillStyle = isDepth
    ? rgbStr(sampleDepthColormap(0.22, colormap))
    : readCssToken('--sem-human-bg', 'rgba(6, 182, 212, 0.24)');
  ctx.fill();
  ctx.strokeStyle = isDepth
    ? rgbStr(sampleDepthColormap(0.12, colormap))
    : slip
      ? alertColor
      : humanColor;
  ctx.lineWidth = slip ? 2.1 : 1.6;
  ctx.stroke();

  // Mug handle
  ctx.beginPath();
  ctx.arc(cx + rad * 0.92, cy, Math.max(4, rad * 0.34), -Math.PI * 0.45, Math.PI * 0.45);
  ctx.stroke();

  // Wrist gripper jaws (closest to wrist camera -> lowest metric depth ~0.06)
  if (!isThird) {
    const gap = 16 + gripperOpen * 38;
    ctx.fillStyle = isDepth ? rgbStr(sampleDepthColormap(0.06, colormap)) : gripperFill;
    ctx.strokeStyle = isDepth
      ? rgbStr(sampleDepthColormap(0.02, colormap))
      : readCssToken('--border-strong', 'rgba(255,255,255,0.2)');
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
  /** v0.2 optional dock-to-right-rail button & host container */
  dockBtn?: HTMLButtonElement | null;
  dockHost?: HTMLElement | null;
}

export interface RobotCameraPipOptions {
  /** When true, PiP starts collapsed as a 220x30px bottom-left capsule (SimDesigner v0.2 §3.2). */
  defaultCollapsed?: boolean;
  onDockChange?: (docked: boolean) => void;
}

export const PIP_CAPSULE_WIDTH_PX = 220;
export const PIP_CAPSULE_HEIGHT_PX = 30;
export const PIP_EXPANDED_WIDTH_PX = 268;
export const PIP_EXPANDED_HEIGHT_PX = 166;

interface DecodedFrameEntry {
  signature: string;
  img: HTMLImageElement;
  frame: CameraPipFrameMsg;
}

interface PendingFrameDecode {
  signature: string;
  img: HTMLImageElement;
  frame: CameraPipFrameMsg;
  failed: boolean;
}

interface CameraChannelSlot {
  ready: DecodedFrameEntry | null;
  pending: PendingFrameDecode | null;
  lastFailedSignature?: string;
}

const MAX_DEPTH_COLOR_CACHE = 4;

function detachImageHandlers(img: HTMLImageElement | null | undefined): void {
  if (!img) return;
  img.onload = null;
  img.onerror = null;
}

function makeFrameSignature(channelKey: string, frame: CameraPipFrameMsg): string {
  const head = frame.data_b64.slice(0, 16);
  const tail = frame.data_b64.slice(-16);
  return `${channelKey}:${frame.encoding}:${frame.sim_step}:${frame.sim_time_ns}:${frame.data_b64.length}:${head}:${tail}`;
}

/**
 * Full Mode C Robot Camera PiP Controller:
 * - Pointer drag with viewport boundary clamping + resize re-clamping
 * - Collapse / expand toggle with position preservation & re-clamping
 * - Wrist RGB / 3rd Person RGB / Depth (Turbo & Viridis) view switching
 * - Composite `(camera_id, channel)` double-buffered `(ready, pending)` async decoding
 *   so incoming WS frames never flicker back to offline Canvas 2D (P1-1, P1-2)
 * - Strict Risk R1 honest provenance: shows 'Native · <platform_tag>' ONLY when the active
 *   PiP view actually renders a live WS camera frame (P1-3)
 * - Precomputed 256-entry depth LUT + per-frame colorized ImageData caching (P2-2, P2-5)
 * - AbortController + Image callback cleanup in dispose()
 */
export class RobotCameraPipController {
  private els: RobotCameraPipElements;
  private abortController = new AbortController();
  private camView: PipCameraView = 'wrist';
  private colormap: DepthColormap = 'turbo';
  private lastBadges: PipPolicyBadges | null = null;
  private collapsed = false;
  private docked = false;
  private disposed = false;
  private hasCustomPosition = false;
  private customX = 12;
  private customY = 12;
  private onDockChange?: (docked: boolean) => void;
  private channelSlots = new Map<string, CameraChannelSlot>();
  private depthColorCache = new Map<string, ImageData>();
  private depthScratchCanvas: HTMLCanvasElement | null = null;
  private resizeObserver: ResizeObserver | null = null;

  constructor(els: RobotCameraPipElements, options: RobotCameraPipOptions = {}) {
    this.els = els;
    this.onDockChange = options.onDockChange;
    this.bindEvents();
    this.syncControlsUi();
    if (options.defaultCollapsed) {
      this.setCollapsed(true);
    }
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

  isDocked(): boolean {
    return this.docked;
  }

  setDocked(docked: boolean): void {
    if (!this.els.dockHost) return;
    if (this.docked === docked) return;
    this.docked = docked;
    this.els.pipWindow.classList.toggle('docked', docked);
    if (docked) {
      this.hasCustomPosition = false;
      this.els.pipWindow.style.left = '';
      this.els.pipWindow.style.top = '';
      this.els.pipWindow.style.right = '';
      this.els.pipWindow.style.bottom = '';
      this.setCollapsed(false);
      this.els.dockHost.appendChild(this.els.pipWindow);
    } else {
      this.els.viewportWrap.appendChild(this.els.pipWindow);
    }
    if (this.els.dockBtn) {
      this.els.dockBtn.classList.toggle('active', docked);
      this.els.dockBtn.title = docked ? 'Undock PiP to viewport corner' : 'Dock PiP to right rail';
    }
    this.onDockChange?.(docked);
  }

  setCollapsed(collapsed: boolean): void {
    this.collapsed = collapsed;
    this.els.pipWindow.classList.toggle('collapsed', collapsed);
    this.els.collapseBtn.textContent = collapsed ? '▸' : '▾';
    this.els.collapseBtn.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    if (this.lastBadges) {
      this.els.policyMetricsEl.textContent = collapsed
        ? this.lastBadges.hzText
        : `${this.lastBadges.hzText} · ${this.lastBadges.latencyText}`;
    }
    if (!this.docked) {
      this.clampCurrentPositionToViewport();
    }
  }

  clearDecodedFrames(): void {
    for (const slot of this.channelSlots.values()) {
      detachImageHandlers(slot.pending?.img);
      detachImageHandlers(slot.ready?.img);
    }
    this.channelSlots.clear();
    this.depthColorCache.clear();
  }

  clampCurrentPositionToViewport(): void {
    if (!this.hasCustomPosition) return;
    const parent = this.els.viewportWrap.getBoundingClientRect();
    const rect = this.els.pipWindow.getBoundingClientRect();
    if (parent.width <= 0 || parent.height <= 0) return;
    const clamped = clampPipPosition(
      this.customX,
      this.customY,
      rect.width || 282,
      rect.height || (this.collapsed ? 34 : 210),
      parent.width,
      parent.height,
      8
    );
    this.applyPosition(clamped.x, clamped.y);
  }

  render(input: PipRenderInput): void {
    if (this.disposed) return;

    const badges = formatPipPolicyBadges(input.policyStatus, input.controlState);
    this.lastBadges = badges;
    this.els.policyNameEl.textContent = badges.policyName;
    this.els.policyMetricsEl.textContent = this.collapsed
      ? badges.hzText
      : `${badges.hzText} · ${badges.latencyText}`;
    this.els.chunkBadgeEl.textContent = badges.chunkText;
    this.els.clockBadgeEl.textContent = badges.clockMode;
    this.els.stateBadgeEl.textContent = badges.stateLabel;

    const liveFrame = input.isLiveConnected
      ? selectLiveCameraFrame(input.liveFrames, this.camView)
      : null;

    // Pre-warm async Image decoding for sibling live WS channels so switching PiP tabs
    // (Wrist <-> 3rd View <-> Depth) displays authoritative native frames without a
    // single-frame fallback flash to procedural Preview.
    if (input.isLiveConnected && input.liveFrames) {
      for (const siblingView of ['wrist', 'third', 'depth'] as const) {
        if (siblingView === this.camView) continue;
        const siblingFrame = selectLiveCameraFrame(input.liveFrames, siblingView);
        if (siblingFrame) {
          this.scheduleLiveDecode(siblingFrame);
        }
      }
    }

    let hasLiveRenderedFrame = false;

    if (this.collapsed) {
      // Keep double-buffer decode current without drawing; provenance still requires a ready live frame
      if (liveFrame) {
        const slot = this.scheduleLiveDecode(liveFrame);
        hasLiveRenderedFrame = Boolean(slot?.ready);
      }
    } else {
      if (liveFrame) {
        hasLiveRenderedFrame = this.tryRenderLiveFrame(liveFrame);
      }
      if (!hasLiveRenderedFrame) {
        renderRobotCameraPiP(
          this.els.canvas,
          this.els.tagEl,
          input.frame,
          this.camView,
          input.controlState,
          this.colormap
        );
      }
    }

    // P1-3 (Risk R1): Show 'Native · <platform_tag>' ONLY when a live camera frame was rendered
    const provenance = formatPipProvenance(
      input.authority,
      input.platformTag,
      input.isLiveConnected,
      hasLiveRenderedFrame
    );
    this.els.provenanceBadgeEl.textContent = provenance.label;
    this.els.provenanceBadgeEl.classList.toggle('native', provenance.isNative);
  }

  private scheduleLiveDecode(liveFrame: CameraPipFrameMsg): CameraChannelSlot | null {
    if (this.disposed || typeof Image === 'undefined') return null;
    const dataUrl = buildSafeCameraDataUrl(liveFrame.encoding, liveFrame.data_b64);
    if (!dataUrl) return null;

    const channelKey = makeCameraPipChannelKey(liveFrame.camera_id, liveFrame.encoding);
    const sig = makeFrameSignature(channelKey, liveFrame);

    let slot = this.channelSlots.get(channelKey);
    if (!slot) {
      slot = { ready: null, pending: null };
      this.channelSlots.set(channelKey, slot);
    }

    // P2-R2-1: Skip repeated Image decode scheduling for the same corrupt frame signature at 60Hz.
    if (slot.lastFailedSignature === sig) {
      return slot;
    }

    // P1-2: Never evict slot.ready while decoding a newer frame in slot.pending
    if (slot.ready?.signature !== sig && slot.pending?.signature !== sig) {
      if (slot.pending) {
        detachImageHandlers(slot.pending.img);
      }

      const img = new Image();
      const pending: PendingFrameDecode = {
        signature: sig,
        img,
        frame: liveFrame,
        failed: false,
      };
      slot.pending = pending;

      img.onload = () => {
        if (this.disposed) return;
        const currentSlot = this.channelSlots.get(channelKey);
        if (!currentSlot || currentSlot.pending !== pending) return;
        detachImageHandlers(img);
        currentSlot.ready = {
          signature: pending.signature,
          img: pending.img,
          frame: pending.frame,
        };
        currentSlot.lastFailedSignature = undefined;
        currentSlot.pending = null;
      };

      img.onerror = () => {
        if (this.disposed) return;
        const currentSlot = this.channelSlots.get(channelKey);
        if (!currentSlot || currentSlot.pending !== pending) return;
        detachImageHandlers(img);
        pending.failed = true;
        currentSlot.lastFailedSignature = pending.signature;
        currentSlot.pending = null;
      };

      img.src = dataUrl;
    }

    return slot;
  }

  private tryRenderLiveFrame(liveFrame: CameraPipFrameMsg): boolean {
    const slot = this.scheduleLiveDecode(liveFrame);
    if (!slot || !slot.ready) return false;

    const ctx = this.els.canvas.getContext('2d');
    if (!ctx) return false;
    const w = this.els.canvas.width;
    const h = this.els.canvas.height;
    const readyEntry = slot.ready;
    const readyFrame = readyEntry.frame;

    try {
      if (readyFrame.encoding === 'depth16_png_b64') {
        this.renderDecodedDepthImage(ctx, readyEntry, w, h);
      } else {
        ctx.clearRect(0, 0, w, h);
        ctx.drawImage(readyEntry.img, 0, 0, w, h);
      }
      const depthMin = readyFrame.depth_min_m ?? 0.03;
      const depthMax = readyFrame.depth_max_m ?? 1.5;
      this.els.tagEl.textContent =
        readyFrame.encoding === 'depth16_png_b64'
          ? `${readyFrame.camera_id.toUpperCase()} · ${this.colormap.toUpperCase()} · ${depthMin.toFixed(2)}–${depthMax.toFixed(2)}m`
          : `${readyFrame.camera_id.toUpperCase()} · ${readyFrame.width}×${readyFrame.height} · STEP ${readyFrame.sim_step}`;
      return true;
    } catch {
      detachImageHandlers(readyEntry.img);
      slot.ready = null;
      return false;
    }
  }

  /**
   * P2-2 & P2-5: Renders a decoded depth16 PNG using precomputed 256-entry LUT and
   * per-(signature, colormap, width, height) ImageData caching.
   * Polarity: standard metric Depth16 (near = dark/0 -> LUT[0], far = bright/255 -> LUT[255]).
   */
  private renderDecodedDepthImage(
    ctx: CanvasRenderingContext2D,
    entry: DecodedFrameEntry,
    w: number,
    h: number
  ): void {
    const cacheKey = `${entry.signature}:${this.colormap}:${w}x${h}`;
    let colorized = this.depthColorCache.get(cacheKey);

    if (!colorized) {
      if (!this.depthScratchCanvas && typeof document !== 'undefined') {
        this.depthScratchCanvas = document.createElement('canvas');
      }
      const scratch = this.depthScratchCanvas;
      if (!scratch) {
        ctx.drawImage(entry.img, 0, 0, w, h);
        return;
      }
      if (scratch.width !== w || scratch.height !== h) {
        scratch.width = w;
        scratch.height = h;
      }
      const sctx = scratch.getContext('2d', { willReadFrequently: true });
      if (!sctx) {
        ctx.drawImage(entry.img, 0, 0, w, h);
        return;
      }
      sctx.drawImage(entry.img, 0, 0, w, h);
      const imgData = sctx.getImageData(0, 0, w, h);
      const data = imgData.data;
      const lut = getDepthColormapLut(this.colormap);

      // Standard metric Depth16 polarity: raw 8-bit PNG intensity 0 (near/depth_min_m) -> LUT[0],
      // 255 (far/depth_max_m) -> LUT[255].
      for (let i = 0; i < data.length; i += 4) {
        const lutOff = (data[i] ?? 0) * 3;
        data[i] = lut[lutOff] ?? 0;
        data[i + 1] = lut[lutOff + 1] ?? 0;
        data[i + 2] = lut[lutOff + 2] ?? 0;
        data[i + 3] = 255;
      }

      if (this.depthColorCache.size >= MAX_DEPTH_COLOR_CACHE) {
        const oldestKey = this.depthColorCache.keys().next().value;
        if (oldestKey !== undefined) this.depthColorCache.delete(oldestKey);
      }
      this.depthColorCache.set(cacheKey, imgData);
      colorized = imgData;
    }

    ctx.putImageData(colorized, 0, 0);
    drawDepthColorbarLegend(
      ctx,
      w,
      h,
      this.colormap,
      entry.frame.depth_min_m ?? 0.03,
      entry.frame.depth_max_m ?? 1.5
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

    if (this.els.dockBtn) {
      this.els.dockBtn.addEventListener(
        'click',
        () => {
          this.setDocked(!this.docked);
        },
        { signal }
      );
    }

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
        if (this.docked) return;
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
    this.disposed = true;
    this.abortController.abort();
    this.resizeObserver?.disconnect();
    this.resizeObserver = null;
    this.clearDecodedFrames();
    this.depthScratchCanvas = null;
  }
}
