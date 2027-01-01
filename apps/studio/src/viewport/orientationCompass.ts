import * as THREE from 'three';

export type CompassAxisId = '+x' | '-x' | '+y' | '-y' | '+z' | '-z';

interface ProjectedAxisPoint {
  id: CompassAxisId;
  label: string;
  color: string;
  positive: boolean;
  sx: number;
  sy: number;
  depth: number;
}

const AXIS_SPECS: ReadonlyArray<{
  id: CompassAxisId;
  label: string;
  vec: THREE.Vector3;
  color: string;
  positive: boolean;
}> = [
  { id: '+x', label: 'X', vec: new THREE.Vector3(1, 0, 0), color: '#E5534B', positive: true },
  { id: '-x', label: '-X', vec: new THREE.Vector3(-1, 0, 0), color: '#E5534B', positive: false },
  { id: '+y', label: 'Z', vec: new THREE.Vector3(0, 1, 0), color: '#539BF5', positive: true },
  { id: '-y', label: '-Z', vec: new THREE.Vector3(0, -1, 0), color: '#539BF5', positive: false },
  { id: '+z', label: 'Y', vec: new THREE.Vector3(0, 0, -1), color: '#3FB950', positive: true },
  { id: '-z', label: '-Y', vec: new THREE.Vector3(0, 0, 1), color: '#3FB950', positive: false },
];

export const COMPASS_SIZE_PX = 68;

/**
 * Interactive 68x68px XYZ Navigation Compass (Orientation Gizmo) aligned with SimDesigner §1.4.
 *
 * Syncs live with the main camera quaternion, renders depth-sorted axis vectors + clickable
 * positive balls / negative rings, and triggers 280ms orthogonal alignment callbacks on click.
 */
export class OrientationCompass {
  private canvas: HTMLCanvasElement;
  private onSelectAxis: (axis: CompassAxisId) => void;
  private abort = new AbortController();
  private projected: ProjectedAxisPoint[] = [];
  private hoveredAxis: CompassAxisId | null = null;
  private invQuat = new THREE.Quaternion();
  private scratchVec = new THREE.Vector3();

  constructor(canvas: HTMLCanvasElement, onSelectAxis: (axis: CompassAxisId) => void) {
    this.canvas = canvas;
    this.onSelectAxis = onSelectAxis;
    this.canvas.width = COMPASS_SIZE_PX;
    this.canvas.height = COMPASS_SIZE_PX;
    this.bindEvents();
  }

  getSizePx(): number {
    return COMPASS_SIZE_PX;
  }

  hitTest(localX: number, localY: number): CompassAxisId | null {
    // Search front-most first (highest depth last in draw order)
    for (let i = this.projected.length - 1; i >= 0; i--) {
      const p = this.projected[i]!;
      const dist = Math.hypot(localX - p.sx, localY - p.sy);
      if (dist <= (p.positive ? 11 : 8)) {
        return p.id;
      }
    }
    return null;
  }

  update(cameraQuat: THREE.Quaternion, isLight = false): void {
    const ctx = this.canvas.getContext('2d');
    if (!ctx) return;

    const size = COMPASS_SIZE_PX;
    const cx = size * 0.5;
    const cy = size * 0.5;
    const armRadius = 22;

    this.invQuat.copy(cameraQuat).invert();
    const pts: ProjectedAxisPoint[] = [];

    for (const spec of AXIS_SPECS) {
      this.scratchVec.copy(spec.vec).applyQuaternion(this.invQuat);
      pts.push({
        id: spec.id,
        label: spec.label,
        color: spec.color,
        positive: spec.positive,
        sx: cx + this.scratchVec.x * armRadius,
        sy: cy - this.scratchVec.y * armRadius,
        depth: this.scratchVec.z,
      });
    }

    // Painter's algorithm: draw back-to-front
    pts.sort((a, b) => a.depth - b.depth);
    this.projected = pts;

    ctx.clearRect(0, 0, size, size);

    // Subtle translucent ring backdrop on hover
    if (this.hoveredAxis !== null) {
      ctx.beginPath();
      ctx.arc(cx, cy, size * 0.46, 0, Math.PI * 2);
      ctx.fillStyle = isLight ? 'rgba(15, 23, 42, 0.06)' : 'rgba(255, 255, 255, 0.06)';
      ctx.fill();
    }

    for (const p of pts) {
      const isHovered = this.hoveredAxis === p.id;
      // Draw spoke for positive axes
      if (p.positive) {
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(p.sx, p.sy);
        ctx.strokeStyle = p.color;
        ctx.globalAlpha = p.depth < -0.2 ? 0.45 : 0.85;
        ctx.lineWidth = isHovered ? 2.2 : 1.5;
        ctx.stroke();
      }

      ctx.globalAlpha = 1;
      const rad = p.positive ? (isHovered ? 8.5 : 7.5) : isHovered ? 5.5 : 4.5;
      ctx.beginPath();
      ctx.arc(p.sx, p.sy, rad, 0, Math.PI * 2);
      if (p.positive) {
        ctx.fillStyle = p.color;
        ctx.globalAlpha = p.depth < -0.25 ? 0.6 : 0.96;
        ctx.fill();
        ctx.globalAlpha = 1;
        ctx.font = '700 8.5px ui-monospace, SFMono-Regular, monospace';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillStyle = '#0B0E14';
        ctx.fillText(p.label, p.sx, p.sy + 0.5);
      } else {
        ctx.fillStyle = isLight ? 'rgba(255,255,255,0.65)' : 'rgba(17,20,26,0.75)';
        ctx.fill();
        ctx.strokeStyle = p.color;
        ctx.globalAlpha = isHovered ? 0.95 : 0.55;
        ctx.lineWidth = 1.3;
        ctx.stroke();
        ctx.globalAlpha = 1;
      }
    }
  }

  private bindEvents(): void {
    const { signal } = this.abort;

    const toLocal = (e: PointerEvent | MouseEvent) => {
      const rect = this.canvas.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return { x: -100, y: -100 };
      return {
        x: ((e.clientX - rect.left) / rect.width) * COMPASS_SIZE_PX,
        y: ((e.clientY - rect.top) / rect.height) * COMPASS_SIZE_PX,
      };
    };

    this.canvas.addEventListener(
      'pointermove',
      (e) => {
        const pt = toLocal(e);
        this.hoveredAxis = this.hitTest(pt.x, pt.y);
        this.canvas.style.cursor = this.hoveredAxis ? 'pointer' : 'default';
      },
      { signal }
    );

    this.canvas.addEventListener(
      'pointerleave',
      () => {
        this.hoveredAxis = null;
        this.canvas.style.cursor = 'default';
      },
      { signal }
    );

    this.canvas.addEventListener(
      'click',
      (e) => {
        const pt = toLocal(e);
        const hit = this.hitTest(pt.x, pt.y);
        if (hit) {
          this.onSelectAxis(hit);
        }
      },
      { signal }
    );
  }

  dispose(): void {
    this.abort.abort();
    this.projected = [];
    this.hoveredAxis = null;
  }
}
