import {
  AuthoritySource,
  DEFAULT_HANDOFF_BLEND_MS,
  Quat,
  RigidBodyPose,
  Vec3,
  clampHandoffBlendMs,
} from './types';

export interface HandoffState {
  active: boolean;
  progress: number; // 0..1
  remainingMs: number;
  durationMs: number;
  fromAuthority: AuthoritySource;
  toAuthority: AuthoritySource;
  resetActionChunk: boolean;
  simulated: boolean;
}

const IDENTITY_QUAT: Quat = [0, 0, 0, 1];
const QUAT_EPS = 1e-8;

function safeNormalizeQuat(q: Quat): Quat {
  if (
    !Number.isFinite(q[0]) ||
    !Number.isFinite(q[1]) ||
    !Number.isFinite(q[2]) ||
    !Number.isFinite(q[3])
  ) {
    return [...IDENTITY_QUAT];
  }
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  if (!Number.isFinite(len) || len < QUAT_EPS) {
    return [...IDENTITY_QUAT];
  }
  const inv = 1 / len;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

/**
 * Smooth cubic interpolation curve (C1 continuous, zero velocity jerk at endpoints)
 */
export function smoothstep01(t: number): number {
  if (!Number.isFinite(t)) return 0;
  const x = Math.max(0, Math.min(1, t));
  return x * x * (3 - 2 * x);
}

export function lerpVec3(a: Vec3, b: Vec3, alpha: number): Vec3 {
  return [
    a[0] + (b[0] - a[0]) * alpha,
    a[1] + (b[1] - a[1]) * alpha,
    a[2] + (b[2] - a[2]) * alpha,
  ];
}

/**
 * Shortest-path quaternion spherical linear interpolation [x, y, z, w]
 * with zero-vector / near-zero-norm division guard returning identity [0, 0, 0, 1].
 */
export function slerpQuat(a: Quat, b: Quat, alpha: number): Quat {
  const na = safeNormalizeQuat(a);
  const nb = safeNormalizeQuat(b);
  const t = Number.isFinite(alpha) ? Math.max(0, Math.min(1, alpha)) : 0;

  let dot = na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2] + na[3] * nb[3];
  let bx = nb[0];
  let by = nb[1];
  let bz = nb[2];
  let bw = nb[3];

  if (dot < 0) {
    dot = -dot;
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
  }

  if (dot > 0.9995) {
    return safeNormalizeQuat([
      na[0] + (bx - na[0]) * t,
      na[1] + (by - na[1]) * t,
      na[2] + (bz - na[2]) * t,
      na[3] + (bw - na[3]) * t,
    ]);
  }

  const theta0 = Math.acos(Math.max(-1, Math.min(1, dot)));
  const sinTheta0 = Math.sin(theta0);
  if (!Number.isFinite(sinTheta0) || Math.abs(sinTheta0) < QUAT_EPS) {
    return safeNormalizeQuat([
      na[0] + (bx - na[0]) * t,
      na[1] + (by - na[1]) * t,
      na[2] + (bz - na[2]) * t,
      na[3] + (bw - na[3]) * t,
    ]);
  }

  const theta = theta0 * t;
  const sinTheta = Math.sin(theta);
  const s0 = Math.cos(theta) - (dot * sinTheta) / sinTheta0;
  const s1 = sinTheta / sinTheta0;

  return safeNormalizeQuat([
    na[0] * s0 + bx * s1,
    na[1] * s0 + by * s1,
    na[2] * s0 + bz * s1,
    na[3] * s0 + bw * s1,
  ]);
}

/**
 * Manages the 200ms (configurable 100-500ms) smooth pose transition during:
 * 1) Preview -> Native authority handoff (docs/alignment.md Section 1)
 * 2) HUMAN_TAKEOVER -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS (docs/alignment.md Section 4)
 */
export class HandoffBlender {
  private active = false;
  private startMs = 0;
  private durationMs = DEFAULT_HANDOFF_BLEND_MS;
  private fromAuthority: AuthoritySource = 'preview';
  private toAuthority: AuthoritySource = 'preview';
  private resetActionChunk = true;
  private simulated = false;
  private snapshotByEntity = new Map<string, RigidBodyPose>();

  start(options: {
    nowMs: number;
    fromBodies: RigidBodyPose[];
    fromAuthority: AuthoritySource;
    toAuthority: AuthoritySource;
    durationMs?: number;
    resetActionChunk?: boolean;
    simulated?: boolean;
  }): void {
    this.snapshotByEntity.clear();
    for (const body of options.fromBodies) {
      this.snapshotByEntity.set(body.entity, {
        ...body,
        pos: [...body.pos] as Vec3,
        quat: [...body.quat] as Quat,
        lin_vel: [...body.lin_vel] as Vec3,
        ang_vel: [...body.ang_vel] as Vec3,
        com_world: [...body.com_world] as Vec3,
      });
    }
    this.startMs = options.nowMs;
    this.durationMs = clampHandoffBlendMs(options.durationMs);
    this.fromAuthority = options.fromAuthority;
    this.toAuthority = options.toAuthority;
    this.resetActionChunk = options.resetActionChunk ?? true;
    this.simulated = options.simulated ?? false;
    this.active = true;
  }

  isActive(): boolean {
    return this.active;
  }

  cancel(): void {
    this.active = false;
    this.simulated = false;
    this.snapshotByEntity.clear();
  }

  getState(nowMs: number): HandoffState {
    if (!this.active) {
      return {
        active: false,
        progress: 1,
        remainingMs: 0,
        durationMs: this.durationMs,
        fromAuthority: this.fromAuthority,
        toAuthority: this.toAuthority,
        resetActionChunk: false,
        simulated: false,
      };
    }

    const elapsed = Math.max(0, nowMs - this.startMs);
    const rawProgress = Math.min(1, elapsed / this.durationMs);
    if (rawProgress >= 1) {
      const wasSimulated = this.simulated;
      const hadReset = this.resetActionChunk;
      this.active = false;
      this.simulated = false;
      this.snapshotByEntity.clear();
      return {
        active: false,
        progress: 1,
        remainingMs: 0,
        durationMs: this.durationMs,
        fromAuthority: this.fromAuthority,
        toAuthority: this.toAuthority,
        resetActionChunk: hadReset,
        simulated: wasSimulated,
      };
    }

    return {
      active: true,
      progress: smoothstep01(rawProgress),
      remainingMs: Math.max(0, Math.round(this.durationMs - elapsed)),
      durationMs: this.durationMs,
      fromAuthority: this.fromAuthority,
      toAuthority: this.toAuthority,
      resetActionChunk: this.resetActionChunk,
      simulated: this.simulated,
    };
  }

  blendPoses(targetBodies: RigidBodyPose[], nowMs: number): RigidBodyPose[] {
    const state = this.getState(nowMs);
    if (!state.active) return targetBodies;

    const alpha = state.progress;
    return targetBodies.map((target) => {
      const source = this.snapshotByEntity.get(target.entity);
      if (!source) return target;
      return {
        ...target,
        pos: lerpVec3(source.pos, target.pos, alpha),
        quat: slerpQuat(source.quat, target.quat, alpha),
        lin_vel: lerpVec3(source.lin_vel, target.lin_vel, alpha),
        ang_vel: lerpVec3(source.ang_vel, target.ang_vel, alpha),
        com_world: lerpVec3(source.com_world, target.com_world, alpha),
      };
    });
  }
}
