import { ControlState } from '../protocol/types';
import { SimFrame } from '../sim/types';

export type PipCameraView = 'wrist' | 'third' | 'depth';

/**
 * Lightweight 2D procedural Robot Camera PiP renderer for Mode C (Embodied).
 * Renders Wrist RGB, 3rd-Person RGB, or Turbo Depth pseudo-color synced to the
 * 3D scene's end-effector & ceramic mug pose.
 */
export function renderRobotCameraPiP(
  canvas: HTMLCanvasElement,
  tagEl: HTMLElement | null,
  frame: SimFrame,
  camView: PipCameraView,
  controlState: ControlState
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
    bg.addColorStop(0, '#1B1040');
    bg.addColorStop(0.55, '#2A4A8A');
    bg.addColorStop(1, '#198C88');
  } else {
    bg.addColorStop(0, '#141923');
    bg.addColorStop(1, '#0C0F14');
  }
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, w, h);

  // Perspective tabletop lines
  ctx.strokeStyle = isDepth ? 'rgba(255,255,255,0.12)' : 'rgba(255,255,255,0.08)';
  ctx.lineWidth = 1;
  for (let i = -3; i <= 3; i++) {
    ctx.beginPath();
    ctx.moveTo(w / 2 + i * 24, 30);
    ctx.lineTo(w / 2 + i * 68, h);
    ctx.stroke();
  }

  const mug = frame.bodies.find((b) => b.entity === 'ceramic_mug');
  const mugPos = mug?.pos ?? [0.24, 0.09, 0.02];
  const eePos = frame.eePos ?? [0.1, 0.35, 0.0];
  const gripperOpen = frame.gripperOpen ?? 0.65;

  const relX = isThird ? (mugPos[0] - 0.14) * 160 : (mugPos[0] - eePos[0]) * 260;
  const relY = isThird ? (0.35 - mugPos[1]) * 90 : (mugPos[2] - eePos[2]) * 220;
  const cx = w * 0.5 + relX;
  const cy = h * 0.52 + relY;
  const rad = isThird ? 17 : Math.max(13, 33 - eePos[1] * 35);

  ctx.beginPath();
  ctx.arc(cx, cy, rad, 0, Math.PI * 2);
  ctx.fillStyle = isDepth ? '#FDE047' : 'rgba(6, 182, 212, 0.34)';
  ctx.fill();
  ctx.strokeStyle = isDepth ? '#F59E0B' : '#06B6D4';
  ctx.lineWidth = 1.6;
  ctx.stroke();

  if (!isThird) {
    const gap = 18 + gripperOpen * 40;
    ctx.fillStyle = isDepth ? '#EF4444' : '#323B4C';
    ctx.fillRect(w / 2 - gap - 16, h - 36, 16, 36);
    ctx.fillRect(w / 2 + gap, h - 36, 16, 36);
  }

  const isHuman = controlState === 'HUMAN_TAKEOVER';
  ctx.strokeStyle = isHuman ? '#06B6D4' : '#8B5CF6';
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

  if (tagEl) {
    tagEl.textContent = isDepth
      ? 'DEPTH · TURBO 16-BIT · 0.03m–1.50m'
      : isThird
        ? 'CAM_FRONT · 320×240 · 20Hz'
        : 'CAM_WRIST · 224×224 · ACTION CHUNK ON';
  }
}
