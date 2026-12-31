import { readCssToken } from '../ui/theme';

export interface SparklineDrawOptions {
  canvas: HTMLCanvasElement;
  branchSeries: number[];
  baselineSeries: number[] | null;
  colorVar: string;
  maxScale: number;
  currentTimeS: number;
  durationS: number;
  hoverTimeS?: number | null;
  showBaseline: boolean;
}

/**
 * Lightweight Canvas 2D Sparkline renderer.
 * Draws current branch as solid curve + baseline/compare branch as dashed curve,
 * plus synced vertical playhead crosshair and optional hover scrub crosshair.
 */
export function renderSparkline(opts: SparklineDrawOptions): void {
  const { canvas, branchSeries, baselineSeries, colorVar, maxScale, currentTimeS, durationS } = opts;
  const ctx = canvas.getContext('2d');
  if (!ctx || branchSeries.length < 2) return;

  const dpr = typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1;
  const rect = canvas.getBoundingClientRect();
  const cssW = Math.max(120, Math.floor(rect.width || 260));
  const cssH = Math.max(24, Math.floor(rect.height || 30));

  if (canvas.width !== Math.floor(cssW * dpr) || canvas.height !== Math.floor(cssH * dpr)) {
    canvas.width = Math.floor(cssW * dpr);
    canvas.height = Math.floor(cssH * dpr);
  }

  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, cssW, cssH);

  // Compute dynamic ceiling while respecting minimum scale
  let peak = maxScale;
  for (const v of branchSeries) if (v > peak) peak = v * 1.1;
  if (baselineSeries) {
    for (const v of baselineSeries) if (v > peak) peak = v * 1.1;
  }
  const safeMax = Math.max(0.001, peak);

  // Subtle horizontal midline
  ctx.strokeStyle = readCssToken('--border-subtle', 'rgba(255,255,255,0.06)');
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, cssH * 0.5);
  ctx.lineTo(cssW, cssH * 0.5);
  ctx.stroke();

  const drawCurve = (arr: number[], color: string, dash: number[], width: number, fill = false) => {
    ctx.save();
    ctx.beginPath();
    ctx.setLineDash(dash);
    const n = arr.length;
    for (let i = 0; i < n; i++) {
      const x = (i / (n - 1)) * cssW;
      const normalized = Math.max(0, Math.min(1, (arr[i] ?? 0) / safeMax));
      const y = cssH - 3 - normalized * (cssH - 6);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();

    if (fill) {
      ctx.lineTo(cssW, cssH);
      ctx.lineTo(0, cssH);
      ctx.closePath();
      ctx.globalAlpha = 0.08;
      ctx.fillStyle = color;
      ctx.fill();
    }
    ctx.restore();
  };

  if (opts.showBaseline && baselineSeries && baselineSeries.length >= 2) {
    drawCurve(baselineSeries, readCssToken('--text-muted', '#647082'), [3, 3], 1.15, false);
  }

  const accent = readCssToken(colorVar, '#06B6D4');
  drawCurve(branchSeries, accent, [], 1.75, true);

  // Synced vertical playhead crosshair
  const px = Math.max(0, Math.min(cssW, (currentTimeS / Math.max(0.001, durationS)) * cssW));
  ctx.beginPath();
  ctx.moveTo(px, 0);
  ctx.lineTo(px, cssH);
  ctx.strokeStyle = readCssToken('--sem-human', '#06B6D4');
  ctx.lineWidth = 1.1;
  ctx.stroke();

  // Optional hover scrub crosshair
  if (typeof opts.hoverTimeS === 'number' && opts.hoverTimeS >= 0) {
    const hx = Math.max(0, Math.min(cssW, (opts.hoverTimeS / Math.max(0.001, durationS)) * cssW));
    ctx.save();
    ctx.setLineDash([2, 2]);
    ctx.beginPath();
    ctx.moveTo(hx, 0);
    ctx.lineTo(hx, cssH);
    ctx.strokeStyle = readCssToken('--text-secondary', '#9AA4B2');
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.restore();
  }

  ctx.restore();
}
