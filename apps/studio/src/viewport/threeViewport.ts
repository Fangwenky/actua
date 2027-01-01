import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { Quat, RigidBodyPose, Vec3 } from '../protocol/types';
import { EntityShapeKind, SceneDefinition, SceneEntitySpec, SimFrame } from '../sim/types';
import { readCssToken } from '../ui/theme';

export type ViewportTool = 'select' | 'push' | 'force' | 'obstacle' | 'probe';
export type CameraPreset = 'persp' | 'top' | 'front';

export interface PhysicsOverlayFlags {
  com: boolean;
  forces: boolean;
  vel: boolean;
  traj: boolean;
  ghost: boolean;
}

export interface DragPerturbStreamMeta {
  streaming: boolean;
  released: boolean;
}

export interface ViewportCallbacks {
  onSelectEntity: (entityId: string) => void;
  onDragPerturb: (entityId: string, deltaPos: Vec3, alreadyReleased?: boolean) => void;
  onDragPerturbMove?: (
    entityId: string,
    targetPos: Vec3,
    deltaPos: Vec3,
    meta?: DragPerturbStreamMeta
  ) => void;
  onImpulsePerturb: (entityId: string, impulseNs: Vec3) => void;
  onDragIkGizmoTarget?: (targetPos: Vec3, deltaEuler?: Vec3) => void;
  onInteractionStateChange?: (dragging: boolean, mode: 'drag' | 'force' | 'drag_ik' | null) => void;
}

export interface DragTerminationResult {
  shouldEmitRelease: boolean;
  shouldCommitTimeline: boolean;
  targetPos: Vec3;
  deltaPos: Vec3;
}

/**
 * P1-2 pure decision helper for finishing/cancelling a drag or impulse interaction:
 * - Whenever `hasStreamed === true` during a virtual spring drag, ALWAYS emits a release
 *   frame (`streaming: false, released: true`) even if dragged back to origin (`dist <= 0.035`),
 *   cancelled via `pointercancel`, or interrupted by scene reload.
 * - `dist > 0.035 && !cancelled` strictly gates timeline branch/event recording.
 */
export function evaluateDragTermination(params: {
  mode: 'drag' | 'force';
  hasStreamed: boolean;
  cancelled: boolean;
  entityStartPos: Vec3;
  startWorld: Vec3;
  currentWorld: Vec3;
  minCommitDist?: number;
}): DragTerminationResult {
  const minDist = params.minCommitDist ?? 0.035;
  const dx = params.currentWorld[0] - params.startWorld[0];
  const dy = params.currentWorld[1] - params.startWorld[1];
  const dz = params.currentWorld[2] - params.startWorld[2];
  const dist = Math.hypot(dx, dy, dz);

  const deltaPos: Vec3 = [
    Number(dx.toFixed(4)),
    Number(dy.toFixed(4)),
    Number(dz.toFixed(4)),
  ];
  const targetPos: Vec3 = [
    Number((params.entityStartPos[0] + dx).toFixed(4)),
    Number((params.entityStartPos[1] + dy).toFixed(4)),
    Number((params.entityStartPos[2] + dz).toFixed(4)),
  ];

  return {
    shouldEmitRelease: params.mode === 'drag' && params.hasStreamed,
    shouldCommitTimeline: !params.cancelled && dist > minDist,
    targetPos,
    deltaPos,
  };
}

export interface PointerReleaseBindingTarget {
  addEventListener: (
    type: string,
    listener: (ev: unknown) => void,
    options?: { signal?: AbortSignal }
  ) => void;
}

export interface PointerCaptureTarget {
  setPointerCapture?: (pointerId: number) => void;
  releasePointerCapture?: (pointerId: number) => void;
}

export function safeSetPointerCapture(target: PointerCaptureTarget | null | undefined, pointerId: number): void {
  if (!target || typeof target.setPointerCapture !== 'function' || !Number.isFinite(pointerId)) return;
  try {
    target.setPointerCapture(pointerId);
  } catch {
    // Ignore synthetic or non-capturable pointer IDs
  }
}

export function safeReleasePointerCapture(
  target: PointerCaptureTarget | null | undefined,
  pointerId: number | null
): void {
  if (!target || pointerId === null || typeof target.releasePointerCapture !== 'function') return;
  try {
    target.releasePointerCapture(pointerId);
  } catch {
    // Ignore already-released pointer captures
  }
}

/**
 * Binds `pointerup` and `pointercancel` to `window` (or a supplied target) with AbortSignal
 * cleanup so releasing the pointer outside the canvas never leaves controls or drag state stuck.
 */
export function bindWindowPointerReleaseListeners(
  target: PointerReleaseBindingTarget | null | undefined,
  onRelease: (cancelled: boolean) => void,
  signal: AbortSignal
): void {
  if (!target) return;
  target.addEventListener('pointerup', () => onRelease(false), { signal });
  target.addEventListener('pointercancel', () => onRelease(true), { signal });
}

/**
 * Smoothly interpolates the 3D impulse/force vector arrow color from Amber (--sem-force)
 * to Crimson (--sem-alert) as normalized force ratio rises from 0 -> 1.
 */
export function interpolateForceArrowColor(
  forceRatio: number,
  amberHex = '#F59E0B',
  alertHex = '#EF4444'
): string {
  const t = Number.isFinite(forceRatio) ? Math.max(0, Math.min(1, forceRatio)) : 0;
  const c0 = new THREE.Color(amberHex);
  const c1 = new THREE.Color(alertHex);
  c0.lerp(c1, t);
  return `#${c0.getHexString()}`;
}

interface EntityMeshRecord {
  spec: SceneEntitySpec;
  group: THREE.Group;
  fillMat: THREE.MeshStandardMaterial;
  edgeMat: THREE.LineBasicMaterial;
  ghostGroup?: THREE.Group;
  ghostMat?: THREE.MeshBasicMaterial;
  ghostEdgeMat?: THREE.LineBasicMaterial;
}

interface PooledArrow {
  group: THREE.Group;
  shaft: THREE.Mesh;
  head: THREE.Mesh;
  material: THREE.MeshBasicMaterial;
}

const UP_AXIS = new THREE.Vector3(0, 1, 0);

/**
 * Recursively disposes BufferGeometries and Materials owned by an Object3D subtree.
 * Accepts optional skip sets for shared pooled geometries/materials/textures.
 */
export function disposeObject3D(
  root: THREE.Object3D,
  options?: {
    skipGeometries?: Set<THREE.BufferGeometry>;
    skipMaterials?: Set<THREE.Material>;
  }
): void {
  const skipGeo = options?.skipGeometries;
  const skipMat = options?.skipMaterials;

  root.traverse((obj) => {
    if (obj instanceof THREE.Mesh || obj instanceof THREE.Line || obj instanceof THREE.LineSegments) {
      if (obj.geometry && (!skipGeo || !skipGeo.has(obj.geometry))) {
        obj.geometry.dispose();
      }
      const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const m of mats) {
        if (m && (!skipMat || !skipMat.has(m))) {
          m.dispose();
        }
      }
    } else if (obj instanceof THREE.Sprite) {
      if (obj.material && (!skipMat || !skipMat.has(obj.material))) {
        obj.material.dispose();
      }
    }
  });
}

function createCoMTexture(accentHex: string): THREE.CanvasTexture {
  const c = document.createElement('canvas');
  c.width = 64;
  c.height = 64;
  const ctx = c.getContext('2d');
  if (ctx) {
    ctx.clearRect(0, 0, 64, 64);
    ctx.beginPath();
    ctx.arc(32, 32, 24, 0, Math.PI * 2);
    ctx.fillStyle = '#11141A';
    ctx.fill();
    ctx.beginPath();
    ctx.moveTo(32, 32);
    ctx.arc(32, 32, 24, 0, Math.PI / 2);
    ctx.closePath();
    ctx.moveTo(32, 32);
    ctx.arc(32, 32, 24, Math.PI, Math.PI * 1.5);
    ctx.closePath();
    ctx.fillStyle = accentHex;
    ctx.fill();
    ctx.strokeStyle = accentHex;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.arc(32, 32, 24, 0, Math.PI * 2);
    ctx.stroke();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

function buildRampGeometry(length: number, width: number, slopeDeg: number): THREE.BufferGeometry {
  const theta = (slopeDeg * Math.PI) / 180;
  const run = length * Math.cos(theta);
  const rise = length * Math.sin(theta);

  const shape = new THREE.Shape();
  shape.moveTo(-run * 0.5, -rise * 0.5);
  shape.lineTo(run * 0.5, -rise * 0.5);
  shape.lineTo(-run * 0.5, rise * 0.5);
  shape.closePath();

  const extrude = new THREE.ExtrudeGeometry(shape, {
    depth: width,
    bevelEnabled: false,
  });
  extrude.translate(0, 0, -width * 0.5);
  extrude.computeVertexNormals();
  return extrude;
}

function buildShapeMeshGroup(
  shape: EntityShapeKind,
  size: Vec3,
  fillMat: THREE.Material,
  edgeMat: THREE.LineBasicMaterial,
  slopeDeg = 25
): THREE.Group {
  const group = new THREE.Group();

  const addPart = (geo: THREE.BufferGeometry, offset?: Vec3) => {
    const mesh = new THREE.Mesh(geo, fillMat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    if (offset) mesh.position.set(offset[0], offset[1], offset[2]);
    group.add(mesh);

    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 22), edgeMat);
    if (offset) edges.position.set(offset[0], offset[1], offset[2]);
    group.add(edges);
  };

  switch (shape) {
    case 'plane': {
      const geo = new THREE.BoxGeometry(size[0], size[1], size[2]);
      const mesh = new THREE.Mesh(geo, fillMat);
      mesh.receiveShadow = true;
      group.add(mesh);
      break;
    }
    case 'ramp': {
      addPart(buildRampGeometry(size[0], size[2], slopeDeg));
      break;
    }
    case 'l_bracket': {
      addPart(new THREE.BoxGeometry(size[0], 0.045, size[2]), [0, -size[1] * 0.5 + 0.0225, 0]);
      addPart(
        new THREE.BoxGeometry(0.055, size[1] - 0.045, size[2]),
        [-size[0] * 0.5 + 0.0275, 0.0225, 0]
      );
      addPart(new THREE.BoxGeometry(0.11, 0.09, 0.028), [-size[0] * 0.5 + 0.09, -0.025, 0]);
      break;
    }
    case 'cylinder': {
      addPart(new THREE.CylinderGeometry(size[0] * 0.5, size[0] * 0.5, size[1], 24));
      break;
    }
    case 'mug': {
      addPart(new THREE.CylinderGeometry(size[0] * 0.5, size[0] * 0.46, size[1], 24));
      const handleGeo = new THREE.TorusGeometry(size[1] * 0.28, 0.009, 10, 20, Math.PI);
      const handle = new THREE.Mesh(handleGeo, fillMat);
      handle.rotation.z = -Math.PI / 2;
      handle.position.set(size[0] * 0.48, 0, 0);
      group.add(handle);
      break;
    }
    case 'region_circle': {
      const ringGeo = new THREE.RingGeometry(size[0] * 0.42, size[0] * 0.5, 32);
      ringGeo.rotateX(-Math.PI / 2);
      const ring = new THREE.Mesh(ringGeo, fillMat);
      group.add(ring);
      break;
    }
    case 'robot_arm': {
      addPart(new THREE.CylinderGeometry(0.075, 0.085, 0.09, 20), [0, 0.045, 0]);
      break;
    }
    case 'box':
    default: {
      addPart(new THREE.BoxGeometry(size[0], size[1], size[2]));
      break;
    }
  }

  return group;
}

/**
 * Three.js WebGL 3D Viewport for Actua Studio.
 *
 * Uses an instance-owned pooled vector arrow system (never touching
 * THREE.ArrowHelper's module-shared geometry) and explicit recursive
 * GPU resource disposal to guarantee zero WebGL leaks.
 */
export class ThreeViewport {
  private host: HTMLElement;
  private impulseHudEl: HTMLElement | null;
  private callbacks: ViewportCallbacks;

  private renderer: THREE.WebGLRenderer | null = null;
  private scene = new THREE.Scene();
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls | null = null;
  private pointerAbort = new AbortController();

  private ambientLight: THREE.AmbientLight;
  private keyLight: THREE.DirectionalLight;
  private rimLight: THREE.DirectionalLight;

  private gridGroup = new THREE.Group();
  private axesGroup = new THREE.Group();
  private entityGroup = new THREE.Group();
  private ghostGroup = new THREE.Group();
  private overlayGroup = new THREE.Group();
  private arrowPoolGroup = new THREE.Group();
  private robotArmGroup = new THREE.Group();
  private dragIkGroup = new THREE.Group();
  private shadowPolicyGroup = new THREE.Group();
  private interactionGroup = new THREE.Group();

  private entities = new Map<string, EntityMeshRecord>();
  private currentScene: SceneDefinition | null = null;
  private currentSlopeDeg = 25;
  private selectedEntityId: string | null = null;
  private hoveredEntityId: string | null = null;
  private hiddenEntities = new Set<string>();
  private tool: ViewportTool = 'push';
  private overlays: PhysicsOverlayFlags = {
    com: true,
    forces: true,
    vel: true,
    traj: true,
    ghost: true,
  };

  // Instance-owned non-shared arrow geometries & reusable pool
  private readonly arrowShaftGeo: THREE.CylinderGeometry;
  private readonly arrowHeadGeo: THREE.ConeGeometry;
  private arrowPool: PooledArrow[] = [];
  private activeArrowCount = 0;

  // Cached GPU texture for CoM targets
  private comTexture: THREE.CanvasTexture | null = null;
  private comTextureColor = '';
  private pulseRing: { mesh: THREE.Mesh; startMs: number } | null = null;

  // Dynamic robot arm links (Mode C)
  private armLinks: THREE.Mesh[] = [];
  private armJoints: THREE.Mesh[] = [];
  private armGripperLeft: THREE.Mesh | null = null;
  private armGripperRight: THREE.Mesh | null = null;

  // Phase 3: 6-DoF Drag-IK Gizmo & Shadow Policy Observe preview (reusable GPU meshes)
  private dragIkRingX: THREE.Mesh | null = null;
  private dragIkRingY: THREE.Mesh | null = null;
  private dragIkRingZ: THREE.Mesh | null = null;
  private dragIkCoreMesh: THREE.Mesh | null = null;
  private dragIkLiftHandle: THREE.Mesh | null = null;
  private shadowOrbMesh: THREE.Mesh | null = null;
  private shadowGripperLeft: THREE.Mesh | null = null;
  private shadowGripperRight: THREE.Mesh | null = null;
  private shadowIntentLine: THREE.Line | null = null;
  private shadowIntentPositions = new Float32Array(6);
  private currentTakeoverActive = false;
  private currentEePos: Vec3 = [0.22, 0.28, 0.02];

  // Raycast & interactive perturbation state
  private raycaster = new THREE.Raycaster();
  private pointerNdc = new THREE.Vector2();
  private dragPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  private dragState: {
    mode: 'drag' | 'force';
    entityId: string;
    startWorld: THREE.Vector3;
    currentWorld: THREE.Vector3;
    entityStartPos: THREE.Vector3;
    lastEmitMs: number;
    hasStreamed: boolean;
    pointerId: number | null;
  } | null = null;
  private dragIkState: {
    part: 'translate_xz' | 'translate_y' | 'rot_x' | 'rot_y' | 'rot_z';
    startWorld: THREE.Vector3;
    startEePos: THREE.Vector3;
    lastClientX: number;
    lastClientY: number;
    pointerId: number | null;
  } | null = null;
  private dragHelperLine: THREE.Line | null = null;
  private dragAnchorMesh: THREE.Mesh | null = null;
  private dragRulerTicks: THREE.LineSegments | null = null;
  private dragForceArrow: PooledArrow | null = null;
  private latestFrame: SimFrame | null = null;

  private resizeObserver: ResizeObserver | null = null;
  private webglReady = false;

  constructor(host: HTMLElement, impulseHudEl: HTMLElement | null, callbacks: ViewportCallbacks) {
    this.host = host;
    this.impulseHudEl = impulseHudEl;
    this.callbacks = callbacks;

    this.arrowShaftGeo = new THREE.CylinderGeometry(0.007, 0.007, 1, 8);
    this.arrowShaftGeo.translate(0, 0.5, 0);
    this.arrowHeadGeo = new THREE.ConeGeometry(0.022, 1, 12);
    this.arrowHeadGeo.translate(0, 0.5, 0);

    const w = Math.max(300, host.clientWidth);
    const h = Math.max(240, host.clientHeight);
    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.05, 45);
    this.camera.position.set(1.65, 1.18, 1.85);

    this.ambientLight = new THREE.AmbientLight(0xffffff, 0.72);
    this.keyLight = new THREE.DirectionalLight(0xffffff, 1.05);
    this.keyLight.position.set(3.2, 5.4, 3.0);
    this.rimLight = new THREE.DirectionalLight(0x88b4ff, 0.45);
    this.rimLight.position.set(-3.0, 2.5, -2.5);

    this.scene.add(this.ambientLight, this.keyLight, this.rimLight);
    this.scene.add(
      this.gridGroup,
      this.axesGroup,
      this.entityGroup,
      this.ghostGroup,
      this.robotArmGroup,
      this.dragIkGroup,
      this.shadowPolicyGroup,
      this.overlayGroup,
      this.arrowPoolGroup,
      this.interactionGroup
    );

    this.initRenderer(w, h);
    this.buildFadingMetricGrid();
    this.buildAxes();
    this.initRobotArmMeshes();
    this.initDragIkGizmo();
    this.initShadowPolicyPreview();
    this.bindResize();
  }

  private createArrowMesh(hexColor: string): PooledArrow {
    const material = new THREE.MeshBasicMaterial({ color: new THREE.Color(hexColor) });
    const shaft = new THREE.Mesh(this.arrowShaftGeo, material);
    const head = new THREE.Mesh(this.arrowHeadGeo, material);
    const group = new THREE.Group();
    group.add(shaft, head);
    return { group, shaft, head, material };
  }

  private configureArrow(
    arrow: PooledArrow,
    origin: THREE.Vector3,
    dir: THREE.Vector3,
    length: number,
    headLength: number,
    colorHex: string
  ): void {
    const safeLen = Math.max(0.02, length);
    const safeHead = Math.min(headLength, safeLen * 0.45);
    const shaftLen = Math.max(0.005, safeLen - safeHead);

    arrow.group.visible = true;
    arrow.group.position.copy(origin);
    arrow.group.quaternion.setFromUnitVectors(UP_AXIS, dir);
    arrow.shaft.scale.set(1, shaftLen, 1);
    arrow.head.position.set(0, shaftLen, 0);
    arrow.head.scale.set(1, safeHead, 1);
    arrow.material.color.set(colorHex);
  }

  private acquirePooledArrow(): PooledArrow {
    if (this.activeArrowCount < this.arrowPool.length) {
      return this.arrowPool[this.activeArrowCount++]!;
    }
    const created = this.createArrowMesh('#F59E0B');
    this.arrowPoolGroup.add(created.group);
    this.arrowPool.push(created);
    this.activeArrowCount += 1;
    return created;
  }

  private resetPooledArrows(): void {
    for (let i = this.activeArrowCount; i < this.arrowPool.length; i++) {
      this.arrowPool[i]!.group.visible = false;
    }
  }

  private initRenderer(w: number, h: number): void {
    try {
      const renderer = new THREE.WebGLRenderer({
        antialias: true,
        alpha: true,
        powerPreference: 'high-performance',
      });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(w, h, false);
      renderer.outputColorSpace = THREE.SRGBColorSpace;
      this.host.innerHTML = '';
      this.host.appendChild(renderer.domElement);
      this.renderer = renderer;
      this.webglReady = true;

      const controls = new OrbitControls(this.camera, renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      controls.minDistance = 0.6;
      controls.maxDistance = 8.0;
      controls.maxPolarAngle = Math.PI * 0.495;
      controls.target.set(0, 0.24, 0);
      controls.update();
      this.controls = controls;

      this.bindPointerEvents(renderer.domElement);
    } catch {
      this.webglReady = false;
      this.host.innerHTML =
        '<div class="webgl-fallback">WebGL context unavailable in this environment · Telemetry &amp; Timeline remain active.</div>';
    }
  }

  private bindResize(): void {
    if (typeof ResizeObserver === 'undefined') return;
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(this.host);
  }

  resize(): void {
    if (!this.renderer) return;
    const w = Math.max(10, this.host.clientWidth);
    const h = Math.max(10, this.host.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
  }

  private buildFadingMetricGrid(): void {
    disposeObject3D(this.gridGroup);
    this.gridGroup.clear();

    const isLight = document.documentElement.dataset.theme === 'light';
    const majorColor = new THREE.Color(isLight ? '#0F172A' : '#FFFFFF');
    const minorColor = new THREE.Color(isLight ? '#334155' : '#94A3B8');

    const extent = 3.0;
    const step = 0.1;
    const halfSteps = Math.round(extent / step);
    const segments = 24;

    const positions: number[] = [];
    const colors: number[] = [];

    const pushLine = (x0: number, z0: number, x1: number, z1: number, isMajor: boolean) => {
      const baseColor = isMajor ? majorColor : minorColor;
      const intensity = isMajor ? (isLight ? 0.22 : 0.20) : isLight ? 0.08 : 0.07;

      for (let s = 0; s < segments; s++) {
        const t0 = s / segments;
        const t1 = (s + 1) / segments;
        const ax = x0 + (x1 - x0) * t0;
        const az = z0 + (z1 - z0) * t0;
        const bx = x0 + (x1 - x0) * t1;
        const bz = z0 + (z1 - z0) * t1;

        const fadeA = Math.max(0, 1 - Math.hypot(ax, az) / (extent * 1.05));
        const fadeB = Math.max(0, 1 - Math.hypot(bx, bz) / (extent * 1.05));
        const fA = fadeA * fadeA * intensity;
        const fB = fadeB * fadeB * intensity;

        positions.push(ax, 0.001, az, bx, 0.001, bz);
        colors.push(
          baseColor.r * fA,
          baseColor.g * fA,
          baseColor.b * fA,
          baseColor.r * fB,
          baseColor.g * fB,
          baseColor.b * fB
        );
      }
    };

    for (let i = -halfSteps; i <= halfSteps; i++) {
      const coord = Number((i * step).toFixed(2));
      const isMajor = i % 10 === 0;
      pushLine(-extent, coord, extent, coord, isMajor);
      pushLine(coord, -extent, coord, extent, isMajor);
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    const mat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: isLight ? 0.65 : 0.78,
      depthWrite: false,
    });
    this.gridGroup.add(new THREE.LineSegments(geo, mat));
  }

  private buildAxes(): void {
    disposeObject3D(this.axesGroup);
    this.axesGroup.clear();

    const len = 0.42;
    const makeAxis = (dir: Vec3, cssVarName: string, fallback: string) => {
      const color = new THREE.Color(readCssToken(cssVarName, fallback));
      const geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0.003, 0),
        new THREE.Vector3(dir[0] * len, 0.003 + dir[1] * len, dir[2] * len),
      ]);
      const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.85 });
      return new THREE.Line(geo, mat);
    };
    this.axesGroup.add(
      makeAxis([1, 0, 0], '--axis-x', '#E5534B'),
      makeAxis([0, 1, 0], '--axis-y', '#3FB950'),
      makeAxis([0, 0, 1], '--axis-z', '#539BF5')
    );
  }

  private initRobotArmMeshes(): void {
    disposeObject3D(this.robotArmGroup);
    this.robotArmGroup.clear();
    this.armLinks = [];
    this.armJoints = [];

    const linkMat = new THREE.MeshStandardMaterial({
      color: 0xc5cedc,
      roughness: 0.38,
      metalness: 0.45,
    });
    const jointMat = new THREE.MeshStandardMaterial({
      color: 0x8b5cf6,
      roughness: 0.3,
      metalness: 0.3,
    });

    for (let i = 0; i < 3; i++) {
      const cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(0.022 - i * 0.003, 0.024 - i * 0.003, 1, 14),
        linkMat
      );
      this.robotArmGroup.add(cyl);
      this.armLinks.push(cyl);

      const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.032 - i * 0.004, 16, 16), jointMat);
      this.robotArmGroup.add(sphere);
      this.armJoints.push(sphere);
    }

    const fingerGeo = new THREE.BoxGeometry(0.014, 0.065, 0.02);
    this.armGripperLeft = new THREE.Mesh(fingerGeo, jointMat);
    this.armGripperRight = new THREE.Mesh(fingerGeo, jointMat);
    this.robotArmGroup.add(this.armGripperLeft, this.armGripperRight);
    this.robotArmGroup.visible = false;
  }

  private initDragIkGizmo(): void {
    disposeObject3D(this.dragIkGroup);
    this.dragIkGroup.clear();

    const humanColor = new THREE.Color(readCssToken('--sem-human', '#06B6D4'));
    const axisXColor = new THREE.Color(readCssToken('--axis-x', '#E5534B'));
    const axisYColor = new THREE.Color(readCssToken('--axis-y', '#3FB950'));
    const axisZColor = new THREE.Color(readCssToken('--axis-z', '#539BF5'));

    // Central 6-DoF IK translation handle
    const coreMat = new THREE.MeshBasicMaterial({
      color: humanColor,
      transparent: true,
      opacity: 0.72,
      depthTest: false,
    });
    this.dragIkCoreMesh = new THREE.Mesh(new THREE.SphereGeometry(0.032, 18, 18), coreMat);
    this.dragIkCoreMesh.userData.dragIkPart = 'translate_xz';
    this.dragIkGroup.add(this.dragIkCoreMesh);

    // Vertical Y-lift stem handle
    this.dragIkLiftHandle = new THREE.Mesh(
      new THREE.ConeGeometry(0.018, 0.055, 12),
      new THREE.MeshBasicMaterial({
        color: axisYColor,
        transparent: true,
        opacity: 0.85,
        depthTest: false,
      })
    );
    this.dragIkLiftHandle.position.set(0, 0.115, 0);
    this.dragIkLiftHandle.userData.dragIkPart = 'translate_y';
    this.dragIkGroup.add(this.dragIkLiftHandle);

    // 3 orthogonal rotation / orientation rings (X, Y, Z)
    const ringGeoX = new THREE.TorusGeometry(0.095, 0.0055, 10, 36);
    ringGeoX.rotateY(Math.PI / 2);
    this.dragIkRingX = new THREE.Mesh(
      ringGeoX,
      new THREE.MeshBasicMaterial({ color: axisXColor, transparent: true, opacity: 0.82, depthTest: false })
    );
    this.dragIkRingX.userData.dragIkPart = 'rot_x';

    const ringGeoY = new THREE.TorusGeometry(0.095, 0.0055, 10, 36);
    ringGeoY.rotateX(Math.PI / 2);
    this.dragIkRingY = new THREE.Mesh(
      ringGeoY,
      new THREE.MeshBasicMaterial({ color: axisYColor, transparent: true, opacity: 0.82, depthTest: false })
    );
    this.dragIkRingY.userData.dragIkPart = 'rot_y';

    const ringGeoZ = new THREE.TorusGeometry(0.095, 0.0055, 10, 36);
    this.dragIkRingZ = new THREE.Mesh(
      ringGeoZ,
      new THREE.MeshBasicMaterial({ color: axisZColor, transparent: true, opacity: 0.82, depthTest: false })
    );
    this.dragIkRingZ.userData.dragIkPart = 'rot_z';

    this.dragIkGroup.add(this.dragIkRingX, this.dragIkRingY, this.dragIkRingZ);
    this.dragIkGroup.visible = false;
  }

  private initShadowPolicyPreview(): void {
    disposeObject3D(this.shadowPolicyGroup);
    this.shadowPolicyGroup.clear();

    const agentColor = new THREE.Color(readCssToken('--sem-agent', '#8B5CF6'));
    const shadowMat = new THREE.MeshBasicMaterial({
      color: agentColor,
      transparent: true,
      opacity: 0.36,
      depthWrite: false,
    });

    this.shadowOrbMesh = new THREE.Mesh(new THREE.SphereGeometry(0.026, 16, 16), shadowMat);
    const fingerGeo = new THREE.BoxGeometry(0.012, 0.058, 0.018);
    this.shadowGripperLeft = new THREE.Mesh(fingerGeo, shadowMat);
    this.shadowGripperRight = new THREE.Mesh(fingerGeo, shadowMat);

    const intentGeo = new THREE.BufferGeometry();
    intentGeo.setAttribute('position', new THREE.BufferAttribute(this.shadowIntentPositions, 3));
    const intentMat = new THREE.LineDashedMaterial({
      color: agentColor,
      dashSize: 0.028,
      gapSize: 0.018,
      transparent: true,
      opacity: 0.78,
    });
    this.shadowIntentLine = new THREE.Line(intentGeo, intentMat);

    this.shadowPolicyGroup.add(
      this.shadowOrbMesh,
      this.shadowGripperLeft,
      this.shadowGripperRight,
      this.shadowIntentLine
    );
    this.shadowPolicyGroup.visible = false;
  }

  loadScene(sceneDef: SceneDefinition, slopeDeg = 25): void {
    // P2-4: Cancel any active drag / Drag-IK interaction and restore OrbitControls on scene switch
    this.finishActivePointerInteraction(true);
    if (this.controls) this.controls.enabled = true;

    this.currentScene = sceneDef;
    this.currentSlopeDeg = slopeDeg;
    this.hiddenEntities.clear();

    disposeObject3D(this.entityGroup);
    this.entityGroup.clear();
    disposeObject3D(this.ghostGroup);
    this.ghostGroup.clear();
    this.entities.clear();

    const isLight = document.documentElement.dataset.theme === 'light';

    for (const spec of sceneDef.entities) {
      const accentHex = readCssToken(spec.accentVar, '#9AA4B2');
      const fillColor = spec.isStatic
        ? new THREE.Color(isLight ? '#CBD5E1' : '#1E2533')
        : new THREE.Color(accentHex);

      const fillMat = new THREE.MeshStandardMaterial({
        color: fillColor,
        roughness: spec.material === 'steel' || spec.material === 'aluminum' ? 0.32 : 0.65,
        metalness: spec.material === 'steel' || spec.material === 'aluminum' ? 0.45 : 0.1,
        transparent: spec.shape === 'plane' || spec.shape === 'region_circle',
        opacity:
          spec.shape === 'plane' ? (isLight ? 0.18 : 0.22) : spec.shape === 'region_circle' ? 0.65 : 0.88,
      });

      const edgeMat = new THREE.LineBasicMaterial({
        color: new THREE.Color(spec.isStatic ? (isLight ? '#64748B' : '#475569') : accentHex),
        transparent: true,
        opacity: spec.isStatic ? 0.45 : 0.9,
      });

      const group = buildShapeMeshGroup(spec.shape, spec.size, fillMat, edgeMat, slopeDeg);
      group.userData.entityId = spec.id;
      group.traverse((obj) => {
        obj.userData.entityId = spec.id;
      });
      this.entityGroup.add(group);

      const rec: EntityMeshRecord = { spec, group, fillMat, edgeMat };

      if (!spec.isStatic && spec.shape !== 'robot_arm') {
        const ghostMat = new THREE.MeshBasicMaterial({
          color: new THREE.Color(isLight ? '#475569' : '#94A3B8'),
          transparent: true,
          opacity: 0.14,
          depthWrite: false,
        });
        const ghostEdgeMat = new THREE.LineBasicMaterial({
          color: new THREE.Color(isLight ? '#475569' : '#94A3B8'),
          transparent: true,
          opacity: 0.55,
        });
        const gGroup = buildShapeMeshGroup(spec.shape, spec.size, ghostMat, ghostEdgeMat, slopeDeg);
        this.ghostGroup.add(gGroup);
        rec.ghostGroup = gGroup;
        rec.ghostMat = ghostMat;
        rec.ghostEdgeMat = ghostEdgeMat;
      }

      this.entities.set(spec.id, rec);
    }

    this.robotArmGroup.visible = sceneDef.id === 'scene_c_tabletop_grasp';
    this.selectedEntityId = sceneDef.defaultSelectedEntity;
    this.resetCameraForScene(sceneDef.id);
    this.refreshSelectionStyles();
  }

  updateRampSlope(slopeDeg: number): void {
    if (!this.currentScene || this.currentScene.id !== 'scene_a_inclined_plane') return;
    if (Math.abs(slopeDeg - this.currentSlopeDeg) < 0.05) return;
    this.currentSlopeDeg = slopeDeg;

    const rampRec = this.entities.get('ramp');
    if (!rampRec) return;

    // Dispose old ramp geometries while preserving shared fillMat/edgeMat
    this.entityGroup.remove(rampRec.group);
    disposeObject3D(rampRec.group, {
      skipMaterials: new Set<THREE.Material>([rampRec.fillMat, rampRec.edgeMat]),
    });

    const rebuilt = buildShapeMeshGroup(
      'ramp',
      rampRec.spec.size,
      rampRec.fillMat,
      rampRec.edgeMat,
      slopeDeg
    );
    rebuilt.userData.entityId = 'ramp';
    rebuilt.traverse((obj) => {
      obj.userData.entityId = 'ramp';
    });
    rampRec.group = rebuilt;
    this.entityGroup.add(rebuilt);
  }

  applyTheme(): void {
    this.buildFadingMetricGrid();
    this.buildAxes();
    const isLight = document.documentElement.dataset.theme === 'light';
    this.ambientLight.intensity = isLight ? 0.92 : 0.72;
    this.keyLight.intensity = isLight ? 0.95 : 1.08;

    const humanHex = readCssToken('--sem-human', '#06B6D4');
    const agentHex = readCssToken('--sem-agent', '#8B5CF6');
    if (this.dragIkCoreMesh) {
      (this.dragIkCoreMesh.material as THREE.MeshBasicMaterial).color.set(humanHex);
    }
    if (this.dragIkRingX) {
      (this.dragIkRingX.material as THREE.MeshBasicMaterial).color.set(readCssToken('--axis-x', '#E5534B'));
    }
    if (this.dragIkRingY) {
      (this.dragIkRingY.material as THREE.MeshBasicMaterial).color.set(readCssToken('--axis-y', '#3FB950'));
    }
    if (this.dragIkLiftHandle) {
      (this.dragIkLiftHandle.material as THREE.MeshBasicMaterial).color.set(readCssToken('--axis-y', '#3FB950'));
    }
    if (this.dragIkRingZ) {
      (this.dragIkRingZ.material as THREE.MeshBasicMaterial).color.set(readCssToken('--axis-z', '#539BF5'));
    }
    if (this.shadowOrbMesh) {
      (this.shadowOrbMesh.material as THREE.MeshBasicMaterial).color.set(agentHex);
    }
    if (this.shadowIntentLine) {
      (this.shadowIntentLine.material as THREE.LineDashedMaterial).color.set(agentHex);
    }

    for (const rec of this.entities.values()) {
      const accentHex = readCssToken(rec.spec.accentVar, '#9AA4B2');
      if (rec.spec.isStatic) {
        rec.fillMat.color.set(isLight ? '#CBD5E1' : '#1E2533');
        rec.edgeMat.color.set(isLight ? '#64748B' : '#475569');
      } else {
        rec.fillMat.color.set(accentHex);
        rec.edgeMat.color.set(accentHex);
      }
      if (rec.ghostMat && rec.ghostEdgeMat) {
        rec.ghostMat.color.set(isLight ? '#475569' : '#94A3B8');
        rec.ghostEdgeMat.color.set(isLight ? '#475569' : '#94A3B8');
      }
    }
    this.refreshSelectionStyles();
  }

  setTool(tool: ViewportTool): void {
    this.tool = tool;
    this.host.classList.toggle('tool-push', tool === 'push');
    this.host.classList.toggle('tool-force', tool === 'force');
  }

  setOverlays(flags: PhysicsOverlayFlags): void {
    this.overlays = { ...flags };
  }

  setSelectedEntity(entityId: string | null): void {
    this.selectedEntityId = entityId;
    this.refreshSelectionStyles();
  }

  setEntityVisibility(entityId: string, visible: boolean): void {
    if (visible) this.hiddenEntities.delete(entityId);
    else this.hiddenEntities.add(entityId);
    const rec = this.entities.get(entityId);
    if (rec) {
      rec.group.visible = visible;
      if (rec.ghostGroup) rec.ghostGroup.visible = visible && this.overlays.ghost;
    }
    if (entityId === 'robot_arm') {
      this.robotArmGroup.visible = visible && this.currentScene?.id === 'scene_c_tabletop_grasp';
    }
  }

  toggleObstacleVisibility(): boolean {
    const obstacleId =
      this.currentScene?.id === 'scene_c_tabletop_grasp'
        ? 'obstacle_block'
        : this.currentScene?.id === 'scene_a_inclined_plane'
          ? 'aux_block'
          : 'pin_mass';
    const nextVisible = this.hiddenEntities.has(obstacleId);
    this.setEntityVisibility(obstacleId, nextVisible);
    return nextVisible;
  }

  setCameraPreset(preset: CameraPreset): void {
    if (!this.controls) return;
    if (preset === 'top') {
      this.camera.position.set(0.01, 2.65, 0.01);
      this.controls.target.set(0, 0.15, 0);
    } else if (preset === 'front') {
      this.camera.position.set(0, 0.72, 2.35);
      this.controls.target.set(0, 0.25, 0);
    } else {
      this.resetCameraForScene(this.currentScene?.id ?? 'scene_a_inclined_plane');
      return;
    }
    this.controls.update();
  }

  resetCameraForScene(sceneId: string): void {
    if (!this.controls) return;
    if (sceneId === 'scene_a_inclined_plane') {
      this.camera.position.set(0.55, 1.15, 2.05);
      this.controls.target.set(0.0, 0.28, 0.0);
    } else if (sceneId === 'scene_b_bracket_drop') {
      this.camera.position.set(1.25, 0.98, 1.45);
      this.controls.target.set(0.0, 0.26, 0.0);
    } else {
      this.camera.position.set(1.18, 0.95, 1.38);
      this.controls.target.set(0.0, 0.22, 0.04);
    }
    this.controls.update();
  }

  renderFrame(options: {
    activeFrame: SimFrame;
    baselineFrame: SimFrame | null;
    activeBodiesOverride?: RigidBodyPose[];
    showGhostDiff: boolean;
    activeTrail: Vec3[];
    baselineTrail: Vec3[];
    takeoverActive: boolean;
    eePosOverride?: Vec3 | null;
    eeQuatOverride?: Quat | null;
    gripperOpenOverride?: number | null;
    shadowEePos?: Vec3 | null;
    isReadOnly?: boolean;
    nowMs: number;
  }): void {
    this.latestFrame = options.activeFrame;
    this.currentTakeoverActive = options.takeoverActive && !options.isReadOnly;
    const activeBodies = options.activeBodiesOverride ?? options.activeFrame.bodies;

    for (const pose of activeBodies) {
      const rec = this.entities.get(pose.entity);
      if (!rec) continue;
      rec.group.position.set(pose.pos[0], pose.pos[1], pose.pos[2]);
      rec.group.quaternion.set(pose.quat[0], pose.quat[1], pose.quat[2], pose.quat[3]);
      rec.group.visible = !this.hiddenEntities.has(pose.entity);
    }

    const isModeC = this.currentScene?.id === 'scene_c_tabletop_grasp';
    const effectiveEePos = options.eePosOverride ?? options.activeFrame.eePos ?? null;
    const effectiveGripper = options.gripperOpenOverride ?? options.activeFrame.gripperOpen ?? 0.65;

    if (isModeC && effectiveEePos) {
      this.currentEePos = [effectiveEePos[0], effectiveEePos[1], effectiveEePos[2]];
      this.updateRobotArm(
        effectiveEePos,
        effectiveGripper,
        options.takeoverActive,
        options.eePosOverride ? null : (options.activeFrame.armLinkPoints ?? null)
      );

      // 6-DoF Drag-IK Gizmo at EE position during HUMAN_TAKEOVER (strictly hidden in read-only mode)
      const showGizmo = options.takeoverActive && !options.isReadOnly && !this.hiddenEntities.has('robot_arm');
      this.dragIkGroup.visible = showGizmo;
      if (showGizmo) {
        this.dragIkGroup.position.set(effectiveEePos[0], effectiveEePos[1], effectiveEePos[2]);
        if (options.eeQuatOverride) {
          this.dragIkGroup.quaternion.set(
            options.eeQuatOverride[0],
            options.eeQuatOverride[1],
            options.eeQuatOverride[2],
            options.eeQuatOverride[3]
          );
        } else {
          this.dragIkGroup.quaternion.identity();
        }
      }

      // External Policy Shadow Observe translucent indigo-violet intent preview
      const shadowTarget = options.shadowEePos ?? options.activeFrame.eePos ?? null;
      const showShadow = options.takeoverActive && shadowTarget !== null;
      this.shadowPolicyGroup.visible = showShadow;
      if (showShadow && shadowTarget) {
        this.updateShadowPolicyVisual(effectiveEePos, shadowTarget, options.activeFrame.gripperOpen ?? 0.55);
      }
    } else {
      this.dragIkGroup.visible = false;
      this.shadowPolicyGroup.visible = false;
    }

    const activeDragEntity = this.dragState?.mode === 'drag' ? this.dragState.entityId : null;
    const showGhost =
      (this.overlays.ghost && options.showGhostDiff && options.baselineFrame !== null) ||
      activeDragEntity !== null;
    this.ghostGroup.visible = showGhost;
    if (showGhost) {
      const ghostSourceBodies = options.baselineFrame?.bodies ?? activeBodies;
      for (const bPose of ghostSourceBodies) {
        const rec = this.entities.get(bPose.entity);
        if (!rec?.ghostGroup) continue;
        if (activeDragEntity === bPose.entity && this.dragState) {
          rec.ghostGroup.position.copy(this.dragState.entityStartPos);
          rec.ghostGroup.quaternion.set(bPose.quat[0], bPose.quat[1], bPose.quat[2], bPose.quat[3]);
          rec.ghostGroup.visible = !this.hiddenEntities.has(bPose.entity);
        } else if (this.overlays.ghost && options.showGhostDiff && options.baselineFrame) {
          rec.ghostGroup.position.set(bPose.pos[0], bPose.pos[1], bPose.pos[2]);
          rec.ghostGroup.quaternion.set(bPose.quat[0], bPose.quat[1], bPose.quat[2], bPose.quat[3]);
          rec.ghostGroup.visible = !this.hiddenEntities.has(bPose.entity);
        } else {
          rec.ghostGroup.visible = false;
        }
      }
    }

    this.updateOverlays(
      activeBodies,
      options.activeFrame,
      this.overlays.ghost && options.showGhostDiff ? options.baselineFrame : null,
      options.activeTrail,
      options.baselineTrail,
      options.nowMs
    );

    if (this.controls) this.controls.update();
    if (this.renderer && this.webglReady) {
      this.renderer.render(this.scene, this.camera);
    }
  }

  private updateShadowPolicyVisual(currentEe: Vec3, shadowEe: Vec3, shadowGripper: number): void {
    if (this.shadowOrbMesh) {
      this.shadowOrbMesh.position.set(shadowEe[0], shadowEe[1], shadowEe[2]);
    }
    const spread = 0.018 + shadowGripper * 0.036;
    if (this.shadowGripperLeft && this.shadowGripperRight) {
      this.shadowGripperLeft.position.set(shadowEe[0] - spread, shadowEe[1] + 0.012, shadowEe[2]);
      this.shadowGripperRight.position.set(shadowEe[0] + spread, shadowEe[1] + 0.012, shadowEe[2]);
    }
    if (this.shadowIntentLine) {
      this.shadowIntentPositions[0] = currentEe[0];
      this.shadowIntentPositions[1] = currentEe[1];
      this.shadowIntentPositions[2] = currentEe[2];
      this.shadowIntentPositions[3] = shadowEe[0];
      this.shadowIntentPositions[4] = shadowEe[1];
      this.shadowIntentPositions[5] = shadowEe[2];
      const attr = this.shadowIntentLine.geometry.getAttribute('position') as THREE.BufferAttribute;
      attr.needsUpdate = true;
      this.shadowIntentLine.computeLineDistances();
    }
  }

  private updateRobotArm(
    ee: Vec3,
    gripperOpen: number,
    takeoverActive: boolean,
    liveLinkPoints: Vec3[] | null = null
  ): void {
    const eeVec = new THREE.Vector3(ee[0], ee[1], ee[2]);
    let pts: THREE.Vector3[];
    if (liveLinkPoints && liveLinkPoints.length >= 4) {
      pts = [
        new THREE.Vector3(liveLinkPoints[0]![0], liveLinkPoints[0]![1], liveLinkPoints[0]![2]),
        new THREE.Vector3(liveLinkPoints[1]![0], liveLinkPoints[1]![1], liveLinkPoints[1]![2]),
        new THREE.Vector3(liveLinkPoints[2]![0], liveLinkPoints[2]![1], liveLinkPoints[2]![2]),
        new THREE.Vector3(liveLinkPoints[3]![0], liveLinkPoints[3]![1], liveLinkPoints[3]![2]),
      ];
    } else {
      const base = new THREE.Vector3(-0.36, 0.08, -0.16);
      const shoulder = new THREE.Vector3(-0.36, 0.30, -0.16);
      const elbow = new THREE.Vector3(
        (shoulder.x + eeVec.x) * 0.46 - 0.05,
        Math.max(shoulder.y + 0.14, eeVec.y + 0.22),
        (shoulder.z + eeVec.z) * 0.46 - 0.06
      );
      const wrist = new THREE.Vector3(eeVec.x, eeVec.y + 0.075, eeVec.z);
      pts = [base, shoulder, elbow, wrist];
    }
    const jointColor = new THREE.Color(
      readCssToken(takeoverActive ? '--sem-human' : '--sem-agent', '#8B5CF6')
    );

    for (let i = 0; i < 3; i++) {
      const a = pts[i]!;
      const b = pts[i + 1]!;
      const link = this.armLinks[i]!;
      const joint = this.armJoints[i]!;
      const dir = new THREE.Vector3().subVectors(b, a);
      const len = Math.max(0.01, dir.length());
      link.position.copy(a).addScaledVector(dir, 0.5);
      link.scale.set(1, len, 1);
      link.quaternion.setFromUnitVectors(UP_AXIS, dir.normalize());
      joint.position.copy(b);
      (joint.material as THREE.MeshStandardMaterial).color.copy(jointColor);
    }

    const spread = 0.02 + gripperOpen * 0.04;
    if (this.armGripperLeft && this.armGripperRight) {
      this.armGripperLeft.position.set(eeVec.x - spread, eeVec.y + 0.015, eeVec.z);
      this.armGripperRight.position.set(eeVec.x + spread, eeVec.y + 0.015, eeVec.z);
    }
  }

  private getCoMTexture(hex: string): THREE.CanvasTexture {
    if (this.comTexture && this.comTextureColor === hex) return this.comTexture;
    this.comTexture?.dispose();
    this.comTexture = createCoMTexture(hex);
    this.comTextureColor = hex;
    return this.comTexture;
  }

  private updateOverlays(
    activeBodies: RigidBodyPose[],
    frame: SimFrame,
    baselineFrame: SimFrame | null,
    activeTrail: Vec3[],
    baselineTrail: Vec3[],
    nowMs: number
  ): void {
    disposeObject3D(this.overlayGroup);
    this.overlayGroup.clear();
    this.activeArrowCount = 0;

    const comHex = readCssToken('--sem-com', '#FDE047');
    const forceHex = readCssToken('--sem-force', '#F59E0B');
    const alertHex = readCssToken('--sem-alert', '#EF4444');
    const velHex = readCssToken('--sem-kinematics', '#3B82F6');
    const humanHex = readCssToken('--sem-human', '#06B6D4');
    const agentHex = readCssToken('--sem-agent', '#8B5CF6');
    const mutedHex = readCssToken('--text-muted', '#647082');

    // CoM markers + vertical support projection plumb lines
    if (this.overlays.com) {
      const comTex = this.getCoMTexture(comHex);
      for (const pose of activeBodies) {
        const rec = this.entities.get(pose.entity);
        if (!rec || rec.spec.isStatic || rec.spec.shape === 'robot_arm') continue;
        if (this.hiddenEntities.has(pose.entity)) continue;

        const spriteMat = new THREE.SpriteMaterial({ map: comTex, depthTest: false });
        const sprite = new THREE.Sprite(spriteMat);
        sprite.position.set(pose.com_world[0], pose.com_world[1], pose.com_world[2]);
        sprite.scale.set(0.085, 0.085, 1);
        this.overlayGroup.add(sprite);

        const plumbGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(pose.com_world[0], pose.com_world[1], pose.com_world[2]),
          new THREE.Vector3(pose.com_world[0], 0.028, pose.com_world[2]),
        ]);
        const plumbMat = new THREE.LineDashedMaterial({
          color: new THREE.Color(comHex),
          dashSize: 0.03,
          gapSize: 0.025,
          transparent: true,
          opacity: 0.85,
        });
        const plumb = new THREE.Line(plumbGeo, plumbMat);
        plumb.computeLineDistances();
        this.overlayGroup.add(plumb);
      }
    }

    // Contact force vectors (pooled non-shared arrows)
    if (this.overlays.forces) {
      for (const c of frame.contacts) {
        if (c.normal_force_n < 0.1) continue;
        const dir = new THREE.Vector3(c.normal[0], c.normal[1], c.normal[2]);
        if (dir.lengthSq() < 1e-8) continue;
        dir.normalize();
        const origin = new THREE.Vector3(c.point[0], c.point[1], c.point[2]);
        const len = Math.min(0.68, 0.1 + Math.log1p(c.normal_force_n) * 0.14);
        const arrow = this.acquirePooledArrow();
        this.configureArrow(arrow, origin, dir, len, 0.065, c.overload ? alertHex : forceHex);
      }
    }

    // Velocity vectors (pooled non-shared arrows)
    if (this.overlays.vel) {
      for (const pose of activeBodies) {
        const speed = Math.hypot(pose.lin_vel[0], pose.lin_vel[1], pose.lin_vel[2]);
        if (speed < 0.04) continue;
        const dir = new THREE.Vector3(pose.lin_vel[0], pose.lin_vel[1], pose.lin_vel[2]).normalize();
        const origin = new THREE.Vector3(pose.pos[0], pose.pos[1], pose.pos[2]);
        const len = Math.min(0.62, 0.08 + speed * 0.18);
        const arrow = this.acquirePooledArrow();
        this.configureArrow(arrow, origin, dir, len, 0.055, velHex);
      }
    }

    this.resetPooledArrows();

    // Trajectory ribbons
    if (this.overlays.traj && activeTrail.length >= 2) {
      const pts = activeTrail.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      const trailColor =
        this.currentScene?.id === 'scene_c_tabletop_grasp' ? agentHex : humanHex;
      const mat = new THREE.LineBasicMaterial({
        color: new THREE.Color(trailColor),
        transparent: true,
        opacity: 0.72,
      });
      this.overlayGroup.add(new THREE.Line(geo, mat));

      if (baselineFrame && baselineTrail.length >= 2) {
        const bPts = baselineTrail.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
        const bGeo = new THREE.BufferGeometry().setFromPoints(bPts);
        const bMat = new THREE.LineDashedMaterial({
          color: new THREE.Color(mutedHex),
          dashSize: 0.035,
          gapSize: 0.025,
          transparent: true,
          opacity: 0.65,
        });
        const baselineLine = new THREE.Line(bGeo, bMat);
        baselineLine.computeLineDistances();
        this.overlayGroup.add(baselineLine);
      }
    }

    // Ghost displacement ruler line between primary baseline and active body
    if (baselineFrame && this.currentScene) {
      const primary = this.currentScene.primaryDynamicEntity;
      const ab = activeBodies.find((b) => b.entity === primary);
      const bb = baselineFrame.bodies.find((b) => b.entity === primary);
      if (ab && bb) {
        const dist = Math.hypot(ab.pos[0] - bb.pos[0], ab.pos[1] - bb.pos[1], ab.pos[2] - bb.pos[2]);
        if (dist > 0.02) {
          const rGeo = new THREE.BufferGeometry().setFromPoints([
            new THREE.Vector3(bb.pos[0], bb.pos[1], bb.pos[2]),
            new THREE.Vector3(ab.pos[0], ab.pos[1], ab.pos[2]),
          ]);
          const rMat = new THREE.LineDashedMaterial({
            color: new THREE.Color(humanHex),
            dashSize: 0.025,
            gapSize: 0.02,
          });
          const rulerLine = new THREE.Line(rGeo, rMat);
          rulerLine.computeLineDistances();
          this.overlayGroup.add(rulerLine);
        }
      }
    }

    // Expanding 450ms impulse pulse ring
    if (this.pulseRing) {
      const age = nowMs - this.pulseRing.startMs;
      if (age > 450) {
        this.disposePulseRing();
      } else {
        const p = age / 450;
        const scale = 1 + p * 3.8;
        this.pulseRing.mesh.scale.set(scale, scale, 1);
        (this.pulseRing.mesh.material as THREE.MeshBasicMaterial).opacity = (1 - p) * 0.78;
      }
    }
  }

  private disposePulseRing(): void {
    if (!this.pulseRing) return;
    this.interactionGroup.remove(this.pulseRing.mesh);
    this.pulseRing.mesh.geometry.dispose();
    (this.pulseRing.mesh.material as THREE.Material).dispose();
    this.pulseRing = null;
  }

  private spawnPulseRing(pos: THREE.Vector3): void {
    this.disposePulseRing();
    const geo = new THREE.RingGeometry(0.045, 0.06, 28);
    geo.rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({
      color: new THREE.Color(readCssToken('--sem-force', '#F59E0B')),
      transparent: true,
      opacity: 0.8,
      side: THREE.DoubleSide,
    });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(pos.x, Math.max(0.03, pos.y), pos.z);
    this.interactionGroup.add(mesh);
    this.pulseRing = { mesh, startMs: performance.now() };
  }

  private refreshSelectionStyles(): void {
    const humanHex = readCssToken('--sem-human', '#06B6D4');
    const isLight = document.documentElement.dataset.theme === 'light';

    for (const [id, rec] of this.entities.entries()) {
      const isSelected = id === this.selectedEntityId;
      const isHovered = id === this.hoveredEntityId;
      if (isSelected || isHovered) {
        rec.edgeMat.color.set(humanHex);
        rec.edgeMat.opacity = 1.0;
        rec.fillMat.emissive.set(humanHex);
        rec.fillMat.emissiveIntensity = isSelected ? 0.22 : 0.12;
      } else {
        const accentHex = readCssToken(rec.spec.accentVar, '#9AA4B2');
        rec.edgeMat.color.set(rec.spec.isStatic ? (isLight ? '#64748B' : '#475569') : accentHex);
        rec.edgeMat.opacity = rec.spec.isStatic ? 0.45 : 0.88;
        rec.fillMat.emissive.setHex(0x000000);
        rec.fillMat.emissiveIntensity = 0;
      }
    }
  }

  private bindPointerEvents(dom: HTMLCanvasElement): void {
    const signal = this.pointerAbort.signal;

    const updateNdc = (e: PointerEvent): boolean => {
      const rect = dom.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return false;
      this.pointerNdc.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      this.pointerNdc.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
      return true;
    };

    const pickDynamicEntity = (e: PointerEvent): { entityId: string; point: THREE.Vector3 } | null => {
      if (!updateNdc(e)) return null;
      this.raycaster.setFromCamera(this.pointerNdc, this.camera);
      const targets: THREE.Object3D[] = [];
      for (const rec of this.entities.values()) {
        if (!rec.spec.isStatic && rec.group.visible) targets.push(rec.group);
      }
      const hits = this.raycaster.intersectObjects(targets, true);
      for (const hit of hits) {
        const entityId = hit.object.userData.entityId as string | undefined;
        if (entityId) return { entityId, point: hit.point.clone() };
      }
      return null;
    };

    const pickDragIkGizmo = (
      e: PointerEvent
    ): { part: 'translate_xz' | 'translate_y' | 'rot_x' | 'rot_y' | 'rot_z'; point: THREE.Vector3 } | null => {
      if (!this.dragIkGroup.visible || !this.currentTakeoverActive) return null;
      if (!updateNdc(e)) return null;
      this.raycaster.setFromCamera(this.pointerNdc, this.camera);
      const hits = this.raycaster.intersectObject(this.dragIkGroup, true);
      for (const hit of hits) {
        const part = hit.object.userData.dragIkPart as
          | 'translate_xz'
          | 'translate_y'
          | 'rot_x'
          | 'rot_y'
          | 'rot_z'
          | undefined;
        if (part) return { part, point: hit.point.clone() };
      }
      return null;
    };

    dom.addEventListener(
      'pointerdown',
      (e) => {
        if (e.button !== 0) return;
        const isExportView = document.documentElement.dataset.view === 'export';

        // Phase 3: Prioritize 6-DoF Drag-IK Gizmo raycast during active HUMAN_TAKEOVER (never in export mode)
        if (!isExportView && this.currentTakeoverActive) {
          const ikHit = pickDragIkGizmo(e);
          if (ikHit) {
            const eeStart = new THREE.Vector3(
              this.currentEePos[0],
              this.currentEePos[1],
              this.currentEePos[2]
            );
            if (ikHit.part === 'translate_y') {
              const camDir = new THREE.Vector3();
              this.camera.getWorldDirection(camDir);
              camDir.y = 0;
              if (camDir.lengthSq() < 1e-4) camDir.set(0, 0, 1);
              camDir.normalize();
              this.dragPlane.setFromNormalAndCoplanarPoint(camDir, eeStart);
            } else {
              this.dragPlane.setFromNormalAndCoplanarPoint(UP_AXIS, eeStart);
            }
            this.dragIkState = {
              part: ikHit.part,
              startWorld: ikHit.point.clone(),
              startEePos: eeStart,
              lastClientX: e.clientX,
              lastClientY: e.clientY,
              pointerId: e.pointerId,
            };
            safeSetPointerCapture(dom, e.pointerId);
            if (this.controls) this.controls.enabled = false;
            this.host.classList.add('dragging');
            this.callbacks.onInteractionStateChange?.(true, 'drag_ik');
            return;
          }
        }

        const picked = pickDynamicEntity(e);
        if (!picked) return;

        this.selectedEntityId = picked.entityId;
        this.callbacks.onSelectEntity(picked.entityId);
        this.refreshSelectionStyles();

        if (isExportView) return;

        const forceMode = this.tool === 'force' || e.altKey;
        const dragMode = this.tool === 'push' || this.tool === 'select';
        if (!forceMode && !dragMode) return;

        const mode = forceMode ? 'force' : 'drag';
        const entityRec = this.entities.get(picked.entityId);
        const entityStartPos = entityRec
          ? entityRec.group.position.clone()
          : picked.point.clone();
        this.dragPlane.setFromNormalAndCoplanarPoint(UP_AXIS, picked.point);
        this.dragState = {
          mode,
          entityId: picked.entityId,
          startWorld: picked.point.clone(),
          currentWorld: picked.point.clone(),
          entityStartPos,
          lastEmitMs: 0,
          hasStreamed: false,
          pointerId: e.pointerId,
        };
        safeSetPointerCapture(dom, e.pointerId);
        if (this.controls) this.controls.enabled = false;
        this.host.classList.add('dragging');
        this.callbacks.onInteractionStateChange?.(true, mode);
      },
      { signal }
    );

    dom.addEventListener(
      'pointermove',
      (e) => {
        if (this.dragIkState) {
          const isExportView = document.documentElement.dataset.view === 'export';
          if (isExportView || !this.currentTakeoverActive) return;

          const { part, startEePos } = this.dragIkState;
          if (part === 'rot_x' || part === 'rot_y' || part === 'rot_z') {
            const dxPx = e.clientX - this.dragIkState.lastClientX;
            const dyPx = e.clientY - this.dragIkState.lastClientY;
            this.dragIkState.lastClientX = e.clientX;
            this.dragIkState.lastClientY = e.clientY;
            const deltaAngle = (dxPx - dyPx) * 0.012;
            const deltaEuler: Vec3 =
              part === 'rot_x'
                ? [deltaAngle, 0, 0]
                : part === 'rot_y'
                  ? [0, deltaAngle, 0]
                  : [0, 0, deltaAngle];
            this.callbacks.onDragIkGizmoTarget?.(this.currentEePos, deltaEuler);
            this.showDragIkHud(e, this.currentEePos, `ROT ${part.slice(-1).toUpperCase()}`);
            return;
          }

          if (!updateNdc(e)) return;
          this.raycaster.setFromCamera(this.pointerNdc, this.camera);
          const hit = new THREE.Vector3();
          if (this.raycaster.ray.intersectPlane(this.dragPlane, hit)) {
            const nextPos: Vec3 =
              part === 'translate_y'
                ? [startEePos.x, Math.max(0.06, Math.min(0.68, hit.y)), startEePos.z]
                : [hit.x, startEePos.y, hit.z];
            this.callbacks.onDragIkGizmoTarget?.(nextPos);
            this.showDragIkHud(e, nextPos, part === 'translate_y' ? 'LIFT Y' : 'PLANAR XZ');
          }
          return;
        }

        if (this.dragState) {
          if (!updateNdc(e)) return;
          this.raycaster.setFromCamera(this.pointerNdc, this.camera);
          const intersection = new THREE.Vector3();
          if (this.raycaster.ray.intersectPlane(this.dragPlane, intersection)) {
            this.dragState.currentWorld.copy(intersection);
            this.renderInteractionGizmo(e);

            // Real-time throttled virtual spring target dispatch during live drag
            if (this.dragState.mode === 'drag' && this.callbacks.onDragPerturbMove) {
              const nowMs = performance.now();
              if (nowMs - this.dragState.lastEmitMs >= 33) {
                this.dragState.lastEmitMs = nowMs;
                const delta = new THREE.Vector3().subVectors(
                  this.dragState.currentWorld,
                  this.dragState.startWorld
                );
                const targetPos: Vec3 = [
                  Number((this.dragState.entityStartPos.x + delta.x).toFixed(4)),
                  Number((this.dragState.entityStartPos.y + delta.y).toFixed(4)),
                  Number((this.dragState.entityStartPos.z + delta.z).toFixed(4)),
                ];
                this.dragState.hasStreamed = true;
                this.callbacks.onDragPerturbMove(
                  this.dragState.entityId,
                  targetPos,
                  [
                    Number(delta.x.toFixed(4)),
                    Number(delta.y.toFixed(4)),
                    Number(delta.z.toFixed(4)),
                  ],
                  { streaming: true, released: false }
                );
              }
            }
          }
          return;
        }

        const picked = pickDynamicEntity(e);
        const nextHover = picked?.entityId ?? null;
        if (nextHover !== this.hoveredEntityId) {
          this.hoveredEntityId = nextHover;
          this.refreshSelectionStyles();
        }
      },
      { signal }
    );

    // P1-2: Bind pointerup & pointercancel on window (with AbortSignal cleanup)
    // so releasing outside the canvas always restores OrbitControls and sends spring release.
    const releaseTarget: PointerReleaseBindingTarget =
      typeof window !== 'undefined' ? (window as unknown as PointerReleaseBindingTarget) : dom;
    bindWindowPointerReleaseListeners(
      releaseTarget,
      (cancelled) => this.finishActivePointerInteraction(cancelled),
      signal
    );
  }

  private finishActivePointerInteraction(cancelled = false): void {
    const dom = this.renderer?.domElement;

    if (this.dragIkState) {
      const pointerId = this.dragIkState.pointerId;
      this.dragIkState = null;
      safeReleasePointerCapture(dom, pointerId);
      if (this.impulseHudEl) this.impulseHudEl.classList.remove('visible');
      if (this.controls) this.controls.enabled = true;
      this.host.classList.remove('dragging');
      this.callbacks.onInteractionStateChange?.(false, null);
      return;
    }

    if (!this.dragState) return;
    const { mode, entityId, startWorld, currentWorld, entityStartPos, hasStreamed, pointerId } =
      this.dragState;

    this.clearInteractionGizmo();
    this.dragState = null;
    safeReleasePointerCapture(dom, pointerId);
    if (this.controls) this.controls.enabled = true;
    this.host.classList.remove('dragging');
    this.callbacks.onInteractionStateChange?.(false, null);

    const outcome = evaluateDragTermination({
      mode,
      hasStreamed,
      cancelled,
      entityStartPos: [entityStartPos.x, entityStartPos.y, entityStartPos.z],
      startWorld: [startWorld.x, startWorld.y, startWorld.z],
      currentWorld: [currentWorld.x, currentWorld.y, currentWorld.z],
    });

    // P1-2: Always send spring release frame whenever streaming occurred, even if dist <= 0.035 or cancelled
    if (outcome.shouldEmitRelease) {
      this.callbacks.onDragPerturbMove?.(entityId, outcome.targetPos, outcome.deltaPos, {
        streaming: false,
        released: true,
      });
    }

    if (outcome.shouldCommitTimeline) {
      if (mode === 'force') {
        const impulseScale = 2.6;
        this.spawnPulseRing(startWorld);
        this.callbacks.onImpulsePerturb(entityId, [
          Number((outcome.deltaPos[0] * impulseScale).toFixed(3)),
          Number((outcome.deltaPos[1] * impulseScale).toFixed(3)),
          Number((outcome.deltaPos[2] * impulseScale).toFixed(3)),
        ]);
      } else {
        this.callbacks.onDragPerturb(
          entityId,
          [
            Number(outcome.deltaPos[0].toFixed(3)),
            Number(outcome.deltaPos[1].toFixed(3)),
            Number(outcome.deltaPos[2].toFixed(3)),
          ],
          outcome.shouldEmitRelease
        );
      }
    }
  }

  private showDragIkHud(e: PointerEvent, pos: Vec3, modeLabel: string): void {
    if (!this.impulseHudEl) return;
    const rect = this.host.getBoundingClientRect();
    this.impulseHudEl.textContent = `6-DoF IK [${modeLabel}] · (${pos[0].toFixed(2)}, ${pos[1].toFixed(2)}, ${pos[2].toFixed(2)}) m`;
    this.impulseHudEl.style.left = `${Math.min(rect.width - 240, Math.max(12, e.clientX - rect.left + 14))}px`;
    this.impulseHudEl.style.top = `${Math.max(12, e.clientY - rect.top - 28)}px`;
    this.impulseHudEl.style.color = readCssToken('--sem-human', '#06B6D4');
    this.impulseHudEl.classList.add('visible');
  }

  private renderInteractionGizmo(e: PointerEvent): void {
    this.clearInteractionGizmo();
    if (!this.dragState) return;
    const { mode, entityId, startWorld, currentWorld } = this.dragState;
    const delta = new THREE.Vector3().subVectors(currentWorld, startWorld);
    const len = delta.length();
    if (len < 0.01) return;

    if (mode === 'force') {
      const magNs = len * 2.6;
      const equivForceN = magNs / 0.05; // equivalent 50ms contact pulse force
      const ratio = Math.max(0, Math.min(1, (magNs - 0.3) / 2.7));
      const amberHex = readCssToken('--sem-force', '#F59E0B');
      const alertHex = readCssToken('--sem-alert', '#EF4444');
      const colorHex = interpolateForceArrowColor(ratio, amberHex, alertHex);

      this.dragForceArrow = this.createArrowMesh(colorHex);
      const thickness = 1 + ratio * 0.95;
      this.configureArrow(
        this.dragForceArrow,
        startWorld,
        delta.clone().normalize(),
        Math.min(1.15, len),
        0.095,
        colorHex
      );
      this.dragForceArrow.shaft.scale.x = thickness;
      this.dragForceArrow.shaft.scale.z = thickness;
      this.dragForceArrow.head.scale.x = thickness;
      this.dragForceArrow.head.scale.z = thickness;
      this.interactionGroup.add(this.dragForceArrow.group);

      if (this.impulseHudEl) {
        const rect = this.host.getBoundingClientRect();
        const angleDeg = Math.round((Math.atan2(delta.z, delta.x) * 180) / Math.PI);
        this.impulseHudEl.textContent = `⚡ J = ${magNs.toFixed(2)} N·s · F = ${equivForceN.toFixed(1)} N | θ = ${angleDeg}°`;
        this.impulseHudEl.style.left = `${Math.min(rect.width - 230, Math.max(12, e.clientX - rect.left + 14))}px`;
        this.impulseHudEl.style.top = `${Math.max(12, e.clientY - rect.top - 28)}px`;
        this.impulseHudEl.style.color = colorHex;
        this.impulseHudEl.classList.add('visible');
      }
    } else {
      const entityRec = this.entities.get(entityId);
      const tetherOrigin = entityRec ? entityRec.group.position.clone() : startWorld.clone();
      const humanHex = readCssToken('--sem-human', '#06B6D4');
      const humanColor = new THREE.Color(humanHex);

      // 1. Elastic dashed tether line (body center -> virtual spring target)
      const geo = new THREE.BufferGeometry().setFromPoints([tetherOrigin, currentWorld]);
      const mat = new THREE.LineDashedMaterial({
        color: humanColor,
        dashSize: 0.03,
        gapSize: 0.018,
      });
      this.dragHelperLine = new THREE.Line(geo, mat);
      this.dragHelperLine.computeLineDistances();
      this.interactionGroup.add(this.dragHelperLine);

      // 2. Virtual spring target anchor ring
      const anchorGeo = new THREE.RingGeometry(0.022, 0.034, 24);
      anchorGeo.rotateX(-Math.PI / 2);
      const anchorMat = new THREE.MeshBasicMaterial({
        color: humanColor,
        transparent: true,
        opacity: 0.85,
        side: THREE.DoubleSide,
      });
      this.dragAnchorMesh = new THREE.Mesh(anchorGeo, anchorMat);
      this.dragAnchorMesh.position.set(currentWorld.x, Math.max(0.012, currentWorld.y), currentWorld.z);
      this.interactionGroup.add(this.dragAnchorMesh);

      // 3. Displacement ruler perpendicular end-ticks
      const dir = new THREE.Vector3().subVectors(currentWorld, tetherOrigin);
      const perp = new THREE.Vector3(-dir.z, 0, dir.x);
      if (perp.lengthSq() > 1e-6) {
        perp.normalize().multiplyScalar(0.028);
        const tickGeo = new THREE.BufferGeometry().setFromPoints([
          tetherOrigin.clone().add(perp),
          tetherOrigin.clone().sub(perp),
          currentWorld.clone().add(perp),
          currentWorld.clone().sub(perp),
        ]);
        const tickMat = new THREE.LineBasicMaterial({ color: humanColor, transparent: true, opacity: 0.9 });
        this.dragRulerTicks = new THREE.LineSegments(tickGeo, tickMat);
        this.interactionGroup.add(this.dragRulerTicks);
      }

      if (this.impulseHudEl) {
        const rect = this.host.getBoundingClientRect();
        const distMm = len * 1000;
        this.impulseHudEl.textContent = `Δd = ${distMm.toFixed(1)} mm · Spring Target`;
        this.impulseHudEl.style.left = `${Math.min(rect.width - 210, Math.max(12, e.clientX - rect.left + 14))}px`;
        this.impulseHudEl.style.top = `${Math.max(12, e.clientY - rect.top - 28)}px`;
        this.impulseHudEl.style.color = humanHex;
        this.impulseHudEl.classList.add('visible');
      }
    }
  }

  private clearInteractionGizmo(): void {
    if (this.dragHelperLine) {
      this.interactionGroup.remove(this.dragHelperLine);
      this.dragHelperLine.geometry.dispose();
      (this.dragHelperLine.material as THREE.Material).dispose();
      this.dragHelperLine = null;
    }
    if (this.dragAnchorMesh) {
      this.interactionGroup.remove(this.dragAnchorMesh);
      this.dragAnchorMesh.geometry.dispose();
      (this.dragAnchorMesh.material as THREE.Material).dispose();
      this.dragAnchorMesh = null;
    }
    if (this.dragRulerTicks) {
      this.interactionGroup.remove(this.dragRulerTicks);
      this.dragRulerTicks.geometry.dispose();
      (this.dragRulerTicks.material as THREE.Material).dispose();
      this.dragRulerTicks = null;
    }
    if (this.dragForceArrow) {
      this.interactionGroup.remove(this.dragForceArrow.group);
      this.dragForceArrow.material.dispose();
      this.dragForceArrow = null;
    }
    if (this.impulseHudEl) {
      this.impulseHudEl.classList.remove('visible');
    }
  }

  getLatestFrame(): SimFrame | null {
    return this.latestFrame;
  }

  dispose(): void {
    this.finishActivePointerInteraction(true);
    this.pointerAbort.abort();
    this.clearInteractionGizmo();
    this.disposePulseRing();

    const sharedGeos = new Set<THREE.BufferGeometry>([this.arrowShaftGeo, this.arrowHeadGeo]);
    disposeObject3D(this.gridGroup);
    disposeObject3D(this.axesGroup);
    disposeObject3D(this.entityGroup);
    disposeObject3D(this.ghostGroup);
    disposeObject3D(this.robotArmGroup);
    disposeObject3D(this.dragIkGroup);
    disposeObject3D(this.shadowPolicyGroup);
    disposeObject3D(this.overlayGroup);
    disposeObject3D(this.arrowPoolGroup, { skipGeometries: sharedGeos });
    disposeObject3D(this.interactionGroup, { skipGeometries: sharedGeos });

    this.arrowShaftGeo.dispose();
    this.arrowHeadGeo.dispose();
    this.arrowPool = [];

    this.comTexture?.dispose();
    this.comTexture = null;
    this.resizeObserver?.disconnect();
    this.controls?.dispose();
    this.renderer?.dispose();
    this.renderer = null;
  }
}
