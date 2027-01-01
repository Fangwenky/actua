import {
  DragIkSource,
  DragIkTargetCmd,
  Quat,
  Vec3,
  buildDragIkTargetCmd,
  normalizeUnitQuat,
} from '../protocol/types';

export interface GamepadButtonLike {
  pressed: boolean;
  value?: number;
}

export interface GamepadLike {
  connected?: boolean;
  axes: ReadonlyArray<number>;
  buttons: ReadonlyArray<GamepadButtonLike>;
}

export interface DragIkWorkspaceBounds {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  minZ: number;
  maxZ: number;
}

export interface DragIkTargetState {
  pos: Vec3;
  quat: Quat;
  euler: Vec3;
  gripperOpen: number;
  maxLinearVelMS: number;
  lastSource: DragIkSource | null;
}

export interface DragIkSessionStats {
  startPos: Vec3;
  maxDisplacementM: number;
  gripperToggles: number;
  commandCount: number;
}

export type DragIkCoordinateFrame = 'three_y_up' | 'mujoco_z_up';

export const DEFAULT_DRAG_IK_BOUNDS: DragIkWorkspaceBounds = {
  minX: -0.55,
  maxX: 0.55,
  minY: 0.06,
  maxY: 0.68,
  minZ: -0.45,
  maxZ: 0.45,
};

export const DEFAULT_DRAG_IK_BOUNDS_Z_UP: DragIkWorkspaceBounds = {
  minX: -0.75,
  maxX: 0.75,
  minY: -0.75,
  maxY: 0.75,
  minZ: 0.04,
  maxZ: 1.25,
};

export const DEFAULT_DRAG_IK_LINEAR_VEL_M_S = 0.35;
export const DEFAULT_KEYBOARD_TRANSLATE_STEP_M = 0.018;
export const DEFAULT_KEYBOARD_ROTATE_STEP_RAD = 0.09;
export const DEFAULT_GAMEPAD_DEADZONE = 0.14;
export const DEFAULT_GRIPPER_TOGGLE_COOLDOWN_MS = 120;

function clamp(v: number, lo: number, hi: number): number {
  if (!Number.isFinite(v)) return lo;
  return Math.max(lo, Math.min(hi, v));
}

/**
 * Converts intrinsic XYZ Euler angles [rx, ry, rz] (radians) to a normalized unit quaternion [x, y, z, w].
 */
export function eulerToUnitQuat(rx: number, ry: number, rz: number): Quat {
  const c1 = Math.cos(rx * 0.5);
  const c2 = Math.cos(ry * 0.5);
  const c3 = Math.cos(rz * 0.5);
  const s1 = Math.sin(rx * 0.5);
  const s2 = Math.sin(ry * 0.5);
  const s3 = Math.sin(rz * 0.5);
  return normalizeUnitQuat([
    s1 * c2 * c3 + c1 * s2 * s3,
    c1 * s2 * c3 - s1 * c2 * s3,
    c1 * c2 * s3 + s1 * s2 * c3,
    c1 * c2 * c3 - s1 * s2 * s3,
  ]);
}

/**
 * Applies symmetric deadzone filtering with smooth rescaling to [-1, 1].
 */
export function applyGamepadDeadzone(raw: number, deadzone = DEFAULT_GAMEPAD_DEADZONE): number {
  if (!Number.isFinite(raw)) return 0;
  const dz = clamp(deadzone, 0, 0.9);
  const abs = Math.abs(raw);
  if (abs <= dz) return 0;
  const rescaled = (abs - dz) / (1 - dz);
  return Math.sign(raw) * Math.min(1, rescaled);
}

/**
 * Safe browser Gamepad API reader: returns an empty array in Node/SSR/headless
 * environments where `navigator.getGamepads` is unavailable.
 */
export function readConnectedGamepads(
  getGamepadsFn?: () => ArrayLike<GamepadLike | null>
): GamepadLike[] {
  try {
    const rawList = getGamepadsFn
      ? getGamepadsFn()
      : typeof navigator !== 'undefined' && typeof navigator.getGamepads === 'function'
        ? (navigator.getGamepads() as ArrayLike<GamepadLike | null>)
        : null;
    if (!rawList) return [];
    const pads: GamepadLike[] = [];
    for (let i = 0; i < rawList.length; i++) {
      const pad = rawList[i];
      if (pad && pad.connected !== false) {
        pads.push(pad);
      }
    }
    return pads;
  } catch {
    return [];
  }
}

export interface DragIkControllerOptions {
  coordinateFrame?: DragIkCoordinateFrame;
  bounds?: DragIkWorkspaceBounds;
  maxLinearVelMS?: number;
  keyboardTranslateStepM?: number;
  keyboardRotateStepRad?: number;
  gamepadDeadzone?: number;
  gripperToggleCooldownMs?: number;
  now?: () => number;
}

/**
 * Unified 6-DoF Drag-IK target generator for Phase 3 HUMAN_TAKEOVER.
 *
 * Normalizes mouse gizmo drags, WASDQE / Shift+WASDQE / Space keyboard inputs,
 * and browser Gamepad API joystick polling into validated WS 0.3.0/0.4.0 `drag_ik_target`
 * commands with strict read-only gating, workspace clamping, and unit-quaternion normalization.
 */
export class DragIkController {
  private coordinateFrame: DragIkCoordinateFrame;
  private hasCustomBounds: boolean;
  private bounds: DragIkWorkspaceBounds;
  private maxLinearVelMS: number;
  private kbTranslateStep: number;
  private kbRotateStep: number;
  private deadzone: number;
  private gripperCooldownMs: number;
  private now: () => number;

  private active = false;
  private readOnly = false;
  private pos: Vec3 = [0.22, 0.28, 0.02];
  private euler: Vec3 = [0, 0, 0];
  private quat: Quat = [0, 0, 0, 1];
  private gripperOpen = 0.65;
  private lastSource: DragIkSource | null = null;
  private lastGripperToggleMs = Number.NEGATIVE_INFINITY;
  private prevGamepadGripButton = false;

  private startPos: Vec3 = [0.22, 0.28, 0.02];
  private maxDisplacementM = 0;
  private gripperToggles = 0;
  private commandCount = 0;

  constructor(options: DragIkControllerOptions = {}) {
    this.coordinateFrame = options.coordinateFrame ?? 'three_y_up';
    this.hasCustomBounds = Boolean(options.bounds);
    this.bounds =
      options.bounds ??
      (this.coordinateFrame === 'mujoco_z_up'
        ? DEFAULT_DRAG_IK_BOUNDS_Z_UP
        : DEFAULT_DRAG_IK_BOUNDS);
    this.maxLinearVelMS =
      typeof options.maxLinearVelMS === 'number' && Number.isFinite(options.maxLinearVelMS) && options.maxLinearVelMS > 0
        ? options.maxLinearVelMS
        : DEFAULT_DRAG_IK_LINEAR_VEL_M_S;
    this.kbTranslateStep = options.keyboardTranslateStepM ?? DEFAULT_KEYBOARD_TRANSLATE_STEP_M;
    this.kbRotateStep = options.keyboardRotateStepRad ?? DEFAULT_KEYBOARD_ROTATE_STEP_RAD;
    this.deadzone = options.gamepadDeadzone ?? DEFAULT_GAMEPAD_DEADZONE;
    this.gripperCooldownMs = options.gripperToggleCooldownMs ?? DEFAULT_GRIPPER_TOGGLE_COOLDOWN_MS;
    this.now = options.now ?? (() => Date.now());
  }

  setCoordinateFrame(frame: DragIkCoordinateFrame): void {
    this.coordinateFrame = frame;
    if (!this.hasCustomBounds) {
      this.bounds =
        frame === 'mujoco_z_up' ? DEFAULT_DRAG_IK_BOUNDS_Z_UP : DEFAULT_DRAG_IK_BOUNDS;
    }
  }

  getCoordinateFrame(): DragIkCoordinateFrame {
    return this.coordinateFrame;
  }

  getBounds(): DragIkWorkspaceBounds {
    return { ...this.bounds };
  }

  setReadOnly(readOnly: boolean): void {
    this.readOnly = readOnly;
    if (readOnly) {
      this.deactivate();
    }
  }

  isActive(): boolean {
    return this.active && !this.readOnly;
  }

  activate(initialPos: Vec3, initialGripperOpen = 0.65, initialQuat: Quat = [0, 0, 0, 1]): boolean {
    if (this.readOnly) return false;
    this.pos = this.clampPos(initialPos);
    this.startPos = [...this.pos] as Vec3;
    this.euler = [0, 0, 0];
    this.quat = normalizeUnitQuat(initialQuat);
    this.gripperOpen = clamp(initialGripperOpen, 0, 1);
    this.lastSource = null;
    this.maxDisplacementM = 0;
    this.gripperToggles = 0;
    this.commandCount = 0;
    this.prevGamepadGripButton = false;
    this.active = true;
    return true;
  }

  deactivate(): void {
    this.active = false;
    this.prevGamepadGripButton = false;
  }

  getState(): DragIkTargetState {
    return {
      pos: [...this.pos] as Vec3,
      quat: [...this.quat] as Quat,
      euler: [...this.euler] as Vec3,
      gripperOpen: this.gripperOpen,
      maxLinearVelMS: this.maxLinearVelMS,
      lastSource: this.lastSource,
    };
  }

  getSessionStats(): DragIkSessionStats {
    return {
      startPos: [...this.startPos] as Vec3,
      maxDisplacementM: this.maxDisplacementM,
      gripperToggles: this.gripperToggles,
      commandCount: this.commandCount,
    };
  }

  /**
   * Applies a mouse 3D gizmo drag delta (translation and/or Euler rotation) and builds a `drag_ik_target`.
   */
  applyGizmoDelta(deltaPos: Vec3, deltaEuler?: Vec3): DragIkTargetCmd | null {
    if (!this.isActive()) return null;
    if (
      !Number.isFinite(deltaPos[0]) ||
      !Number.isFinite(deltaPos[1]) ||
      !Number.isFinite(deltaPos[2])
    ) {
      return null;
    }

    this.pos = this.clampPos([
      this.pos[0] + deltaPos[0],
      this.pos[1] + deltaPos[1],
      this.pos[2] + deltaPos[2],
    ]);

    if (deltaEuler) {
      const rx = Number.isFinite(deltaEuler[0]) ? deltaEuler[0] : 0;
      const ry = Number.isFinite(deltaEuler[1]) ? deltaEuler[1] : 0;
      const rz = Number.isFinite(deltaEuler[2]) ? deltaEuler[2] : 0;
      this.euler = [
        clamp(this.euler[0] + rx, -Math.PI, Math.PI),
        clamp(this.euler[1] + ry, -Math.PI, Math.PI),
        clamp(this.euler[2] + rz, -Math.PI, Math.PI),
      ];
      this.quat = eulerToUnitQuat(this.euler[0], this.euler[1], this.euler[2]);
    }

    return this.emitTarget('mouse_gizmo');
  }

  /**
   * Sets an absolute gizmo world target position directly (e.g. during live drag plane intersection).
   */
  setGizmoTarget(targetPos: Vec3, targetEuler?: Vec3): DragIkTargetCmd | null {
    if (!this.isActive()) return null;
    if (
      !Number.isFinite(targetPos[0]) ||
      !Number.isFinite(targetPos[1]) ||
      !Number.isFinite(targetPos[2])
    ) {
      return null;
    }

    this.pos = this.clampPos(targetPos);
    if (targetEuler) {
      this.euler = [
        clamp(targetEuler[0], -Math.PI, Math.PI),
        clamp(targetEuler[1], -Math.PI, Math.PI),
        clamp(targetEuler[2], -Math.PI, Math.PI),
      ];
      this.quat = eulerToUnitQuat(this.euler[0], this.euler[1], this.euler[2]);
    }
    return this.emitTarget('mouse_gizmo');
  }

  /**
   * Handles WASDQE keyboard nudging (Shift+WASDQE rotates orientation) and Space gripper toggle.
   */
  applyKeyboardInput(input: {
    key: string;
    code?: string;
    shiftKey?: boolean;
    repeat?: boolean;
  }): DragIkTargetCmd | null {
    if (!this.isActive()) return null;

    if (input.code === 'Space' || input.key === ' ') {
      if (input.repeat) return null;
      const t = this.now();
      if (t - this.lastGripperToggleMs < this.gripperCooldownMs) {
        return null;
      }
      this.lastGripperToggleMs = t;
      this.gripperOpen = this.gripperOpen >= 0.5 ? 0 : 1;
      this.gripperToggles += 1;
      return this.emitTarget('keyboard');
    }

    const k = input.key.toLowerCase();
    const isRotate = Boolean(input.shiftKey);

    if (isRotate) {
      let drx = 0;
      let dry = 0;
      let drz = 0;
      if (k === 'w') drx = this.kbRotateStep;
      else if (k === 's') drx = -this.kbRotateStep;
      else if (k === 'a') dry = this.kbRotateStep;
      else if (k === 'd') dry = -this.kbRotateStep;
      else if (k === 'q') drz = this.kbRotateStep;
      else if (k === 'e') drz = -this.kbRotateStep;
      else return null;

      this.euler = [
        clamp(this.euler[0] + drx, -Math.PI, Math.PI),
        clamp(this.euler[1] + dry, -Math.PI, Math.PI),
        clamp(this.euler[2] + drz, -Math.PI, Math.PI),
      ];
      this.quat = eulerToUnitQuat(this.euler[0], this.euler[1], this.euler[2]);
      return this.emitTarget('keyboard');
    }

    let dx = 0;
    let dy = 0;
    let dz = 0;
    if (this.coordinateFrame === 'mujoco_z_up') {
      if (k === 'w') dx = this.kbTranslateStep;
      else if (k === 's') dx = -this.kbTranslateStep;
      else if (k === 'a') dy = this.kbTranslateStep;
      else if (k === 'd') dy = -this.kbTranslateStep;
      else if (k === 'q') dz = -this.kbTranslateStep;
      else if (k === 'e') dz = this.kbTranslateStep;
      else return null;
    } else {
      if (k === 'w') dz = -this.kbTranslateStep;
      else if (k === 's') dz = this.kbTranslateStep;
      else if (k === 'a') dx = -this.kbTranslateStep;
      else if (k === 'd') dx = this.kbTranslateStep;
      else if (k === 'q') dy = -this.kbTranslateStep;
      else if (k === 'e') dy = this.kbTranslateStep;
      else return null;
    }

    this.pos = this.clampPos([this.pos[0] + dx, this.pos[1] + dy, this.pos[2] + dz]);
    return this.emitTarget('keyboard');
  }

  /**
   * Polls the first connected browser Gamepad (left stick XY/XZ, right stick Z/Yaw,
   * primary button/trigger for gripper) with deadzone filtering.
   * Zero-error safe in Node/SSR environments where `navigator.getGamepads` is absent.
   */
  pollGamepad(
    dtS: number,
    getGamepadsFn?: () => ArrayLike<GamepadLike | null>
  ): DragIkTargetCmd | null {
    if (!this.isActive()) return null;
    const safeDt = Number.isFinite(dtS) && dtS > 0 ? Math.min(0.1, dtS) : 1 / 60;
    const pads = readConnectedGamepads(getGamepadsFn);
    if (pads.length === 0) {
      this.prevGamepadGripButton = false;
      return null;
    }

    const pad = pads[0]!;
    const lx = applyGamepadDeadzone(pad.axes[0] ?? 0, this.deadzone);
    const ly = applyGamepadDeadzone(pad.axes[1] ?? 0, this.deadzone);
    const rx = applyGamepadDeadzone(pad.axes[2] ?? 0, this.deadzone);
    const ry = applyGamepadDeadzone(pad.axes[3] ?? 0, this.deadzone);

    const gripBtnPressed = Boolean(pad.buttons[0]?.pressed);
    const gripEdgeToggle = gripBtnPressed && !this.prevGamepadGripButton;
    this.prevGamepadGripButton = gripBtnPressed;

    const triggerClose = pad.buttons[6]?.value ?? 0;
    const triggerOpen = pad.buttons[7]?.value ?? 0;
    const hasTriggerDelta =
      (Number.isFinite(triggerClose) && triggerClose > 0.1) ||
      (Number.isFinite(triggerOpen) && triggerOpen > 0.1);

    if (
      lx === 0 &&
      ly === 0 &&
      rx === 0 &&
      ry === 0 &&
      !gripEdgeToggle &&
      !hasTriggerDelta
    ) {
      return null;
    }

    const linSpeed = this.maxLinearVelMS;
    const yawSpeed = 1.6;

    if (this.coordinateFrame === 'mujoco_z_up') {
      this.pos = this.clampPos([
        this.pos[0] - ly * linSpeed * safeDt,
        this.pos[1] - lx * linSpeed * safeDt,
        this.pos[2] - ry * linSpeed * safeDt,
      ]);

      if (rx !== 0) {
        this.euler = [
          this.euler[0],
          this.euler[1],
          clamp(this.euler[2] - rx * yawSpeed * safeDt, -Math.PI, Math.PI),
        ];
        this.quat = eulerToUnitQuat(this.euler[0], this.euler[1], this.euler[2]);
      }
    } else {
      this.pos = this.clampPos([
        this.pos[0] + lx * linSpeed * safeDt,
        this.pos[1] - ry * linSpeed * safeDt,
        this.pos[2] + ly * linSpeed * safeDt,
      ]);

      if (rx !== 0) {
        this.euler = [
          this.euler[0],
          clamp(this.euler[1] - rx * yawSpeed * safeDt, -Math.PI, Math.PI),
          this.euler[2],
        ];
        this.quat = eulerToUnitQuat(this.euler[0], this.euler[1], this.euler[2]);
      }
    }

    if (gripEdgeToggle) {
      this.gripperOpen = this.gripperOpen >= 0.5 ? 0 : 1;
      this.gripperToggles += 1;
    } else if (hasTriggerDelta) {
      const deltaGrip = (triggerOpen - triggerClose) * 1.4 * safeDt;
      this.gripperOpen = clamp(this.gripperOpen + deltaGrip, 0, 1);
    }

    return this.emitTarget('gamepad');
  }

  private clampPos(p: Vec3): Vec3 {
    return [
      clamp(p[0], this.bounds.minX, this.bounds.maxX),
      clamp(p[1], this.bounds.minY, this.bounds.maxY),
      clamp(p[2], this.bounds.minZ, this.bounds.maxZ),
    ];
  }

  private emitTarget(source: DragIkSource): DragIkTargetCmd | null {
    const cmd = buildDragIkTargetCmd({
      target_pos: this.pos,
      target_quat: this.quat,
      gripper_open: this.gripperOpen,
      max_linear_vel_m_s: this.maxLinearVelMS,
      source,
    });
    if (!cmd) return null;

    this.lastSource = source;
    this.commandCount += 1;
    const disp = Math.hypot(
      this.pos[0] - this.startPos[0],
      this.pos[1] - this.startPos[1],
      this.pos[2] - this.startPos[2]
    );
    if (disp > this.maxDisplacementM) {
      this.maxDisplacementM = disp;
    }
    return cmd;
  }
}
