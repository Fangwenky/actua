import { TimelineBranch, TimelineDAGState } from '../protocol/types';
import { readCssToken } from '../ui/theme';

const PAD_L = 14;
const PAD_R = 16;
const RULER_H = 22;
const ROW_H = 32;

function getBranchColorVar(branch: TimelineBranch): string {
  if (branch.origin === 'human') return '--sem-human';
  if (branch.origin === 'agent') return '--sem-agent';
  return '--text-secondary';
}

export function clientXToTimelineTime(
  clientX: number,
  containerRect: DOMRect,
  durationS: number
): number {
  const usableW = Math.max(1, containerRect.width - PAD_L - PAD_R);
  const ratio = Math.max(0, Math.min(1, (clientX - containerRect.left - PAD_L) / usableW));
  return ratio * durationS;
}

/**
 * Renders Git-like Event-Sourced DAG lanes, Bezier fork curves, takeover spans,
 * semantic markers (● keyframe/agent, ⚡ impulse, ◆ param, ▲ alert), and playhead.
 */
export function renderTimelineDAGCanvas(
  canvas: HTMLCanvasElement,
  container: HTMLElement,
  dag: TimelineDAGState
): void {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  const rect = container.getBoundingClientRect();
  const dpr = typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1;
  const w = Math.max(20, Math.floor(rect.width));
  const h = Math.max(20, Math.floor(rect.height));

  if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
    canvas.width = Math.floor(w * dpr);
    canvas.height = Math.floor(h * dpr);
  }

  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, w, h);

  const usableW = Math.max(1, w - PAD_L - PAD_R);
  const duration = Math.max(0.001, dag.duration_s);
  const tToX = (t: number) => PAD_L + (Math.max(0, Math.min(duration, t)) / duration) * usableW;

  const fontMono = readCssToken('--font-mono', 'ui-monospace, monospace');

  // 1. Time Ruler
  ctx.fillStyle = readCssToken('--bg-panel-elevated', '#171B24');
  ctx.fillRect(0, 0, w, RULER_H);
  ctx.strokeStyle = readCssToken('--border-subtle', 'rgba(255,255,255,0.06)');
  ctx.beginPath();
  ctx.moveTo(0, RULER_H);
  ctx.lineTo(w, RULER_H);
  ctx.stroke();

  ctx.font = `500 9.5px ${fontMono}`;
  const tickCount = Math.round(duration * 10);
  for (let i = 0; i <= tickCount; i++) {
    const t = i * 0.1;
    const x = tToX(t);
    const isSec = i % 10 === 0;
    const isHalf = i % 5 === 0;
    ctx.beginPath();
    ctx.moveTo(x, isSec ? 7 : isHalf ? 13 : 17);
    ctx.lineTo(x, RULER_H);
    ctx.strokeStyle = isSec
      ? readCssToken('--border-strong', 'rgba(255,255,255,0.18)')
      : readCssToken('--border-subtle', 'rgba(255,255,255,0.06)');
    ctx.stroke();

    if (isSec) {
      ctx.fillStyle = readCssToken('--text-muted', '#647082');
      ctx.fillText(`${t.toFixed(1)}s`, x + 3, 14);
    }
  }

  // 2. Branch Lanes & Bezier Fork Curves
  const branchIndexById = new Map<string, number>();
  dag.branches.forEach((b, i) => branchIndexById.set(b.id, i));

  dag.branches.forEach((br, idx) => {
    const y = RULER_H + idx * ROW_H + ROW_H * 0.5;
    const isActive = br.id === dag.active_branch_id;
    const isCompare = br.id === dag.compare_branch_id;
    const color = readCssToken(getBranchColorVar(br), '#06B6D4');

    // Row hairline divider
    ctx.strokeStyle = readCssToken('--border-subtle', 'rgba(255,255,255,0.06)');
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, RULER_H + (idx + 1) * ROW_H);
    ctx.lineTo(w, RULER_H + (idx + 1) * ROW_H);
    ctx.stroke();

    // Active row tint
    if (isActive) {
      ctx.fillStyle = readCssToken('--bg-panel-active', 'rgba(36,43,58,0.45)');
      ctx.globalAlpha = 0.35;
      ctx.fillRect(0, RULER_H + idx * ROW_H, w, ROW_H);
      ctx.globalAlpha = 1;
    }

    const startX = tToX(br.fork_time_s);
    const parentIdx = br.parent_id ? branchIndexById.get(br.parent_id) ?? 0 : 0;

    if (idx > 0) {
      const parentY = RULER_H + parentIdx * ROW_H + ROW_H * 0.5;
      ctx.beginPath();
      ctx.moveTo(startX, parentY);
      ctx.bezierCurveTo(startX + 16, parentY, startX + 8, y, startX + 22, y);
      ctx.strokeStyle = color;
      ctx.lineWidth = isActive ? 2.1 : 1.35;
      ctx.stroke();
    }

    // Track line
    ctx.save();
    if (isCompare && !isActive) {
      ctx.setLineDash([4, 3]);
    }
    ctx.beginPath();
    ctx.moveTo(idx === 0 ? startX : startX + 20, y);
    ctx.lineTo(tToX(duration), y);
    ctx.strokeStyle = isActive ? color : readCssToken('--border-strong', 'rgba(255,255,255,0.2)');
    ctx.lineWidth = isActive ? 2.3 : 1.4;
    ctx.stroke();
    ctx.restore();

    // Human Takeover Span Ribbons
    for (const span of br.takeover_spans) {
      const sx = tToX(span.start_s);
      const ex = tToX(span.end_s);
      ctx.fillStyle = readCssToken('--sem-human-bg', 'rgba(6,182,212,0.16)');
      ctx.strokeStyle = readCssToken('--sem-human', '#06B6D4');
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(sx, y - 8, Math.max(14, ex - sx), 16, 4);
      ctx.fill();
      ctx.stroke();
      ctx.font = `600 8.5px ${fontMono}`;
      ctx.fillStyle = readCssToken('--sem-human', '#06B6D4');
      ctx.fillText('TAKEOVER', sx + 4, y + 3);
    }

    // Semantic Event Markers
    for (const m of br.markers) {
      const mx = tToX(m.t_s);
      ctx.save();
      if (m.kind === 'impulse') {
        ctx.fillStyle = readCssToken('--sem-human', '#06B6D4');
        ctx.beginPath();
        ctx.arc(mx, y, 5.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = '#071216';
        ctx.font = '700 8px sans-serif';
        ctx.fillText('⚡', mx - 4, y + 3);
      } else if (m.kind === 'param') {
        ctx.translate(mx, y);
        ctx.rotate(Math.PI / 4);
        ctx.fillStyle = br.origin === 'agent'
          ? readCssToken('--sem-agent', '#8B5CF6')
          : readCssToken('--sem-human', '#06B6D4');
        ctx.fillRect(-3.8, -3.8, 7.6, 7.6);
      } else if (m.kind === 'alert') {
        ctx.fillStyle = readCssToken('--sem-alert', '#EF4444');
        ctx.beginPath();
        ctx.moveTo(mx, y - 5);
        ctx.lineTo(mx + 5, y + 4);
        ctx.lineTo(mx - 5, y + 4);
        ctx.closePath();
        ctx.fill();
      } else {
        ctx.fillStyle =
          m.kind === 'ok'
            ? readCssToken('--sem-policy-ok', '#10B981')
            : m.kind === 'agent'
              ? readCssToken('--sem-agent', '#8B5CF6')
              : readCssToken('--text-secondary', '#9AA4B2');
        ctx.beginPath();
        ctx.arc(mx, y, 3.8, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }
  });

  // 3. Playhead Scrubber Line & Cap
  const px = tToX(dag.current_time_s);
  const humanColor = readCssToken('--sem-human', '#06B6D4');
  ctx.strokeStyle = humanColor;
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(px, 0);
  ctx.lineTo(px, h);
  ctx.stroke();

  ctx.fillStyle = humanColor;
  ctx.beginPath();
  ctx.moveTo(px - 5, 0);
  ctx.lineTo(px + 5, 0);
  ctx.lineTo(px + 5, 7);
  ctx.lineTo(px, 12);
  ctx.lineTo(px - 5, 7);
  ctx.closePath();
  ctx.fill();

  ctx.restore();
}
