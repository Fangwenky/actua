import {
  ContactForceSample,
  ControlState,
  JointTelemetryFrameMsg,
  JointTelemetrySample,
  PolicyStatusMsg,
  Quat,
  RigidBodyPose,
  TimelineBranch,
  Vec3,
} from '../protocol/types';
import { BranchDiffSummary, SceneDefinition, SimFrame } from './types';

function eulerXYZToQuat(rx: number, ry: number, rz: number): Quat {
  const c1 = Math.cos(rx / 2);
  const c2 = Math.cos(ry / 2);
  const c3 = Math.cos(rz / 2);
  const s1 = Math.sin(rx / 2);
  const s2 = Math.sin(ry / 2);
  const s3 = Math.sin(rz / 2);
  return [
    s1 * c2 * c3 + c1 * s2 * s3,
    c1 * s2 * c3 - s1 * c2 * s3,
    c1 * c2 * s3 + s1 * s2 * c3,
    c1 * c2 * c3 - s1 * s2 * s3,
  ];
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function buildDefaultParams(scene: SceneDefinition): Record<string, number> {
  const base: Record<string, number> = {};
  for (const p of scene.params) {
    base[p.key] = p.defaultValue;
  }
  const main = scene.initialBranches.find((b) => b.id === 'main') ?? scene.initialBranches[0];
  if (main) {
    Object.assign(base, main.params);
  }
  return base;
}

interface ParamSegment {
  forkStep: number;
  params: Record<string, number>;
}

function buildAncestorParamSegments(
  scene: SceneDefinition,
  branch: TimelineBranch,
  allBranches?: readonly TimelineBranch[]
): ParamSegment[] {
  const byId = new Map<string, TimelineBranch>();
  for (const b of scene.initialBranches) byId.set(b.id, b);
  if (allBranches) {
    for (const b of allBranches) byId.set(b.id, b);
  }
  byId.set(branch.id, branch);

  const chain: TimelineBranch[] = [];
  const visited = new Set<string>();
  let cursor: TimelineBranch | undefined = branch;
  while (cursor && !visited.has(cursor.id)) {
    visited.add(cursor.id);
    chain.push(cursor);
    cursor = cursor.parent_id ? byId.get(cursor.parent_id) : undefined;
  }
  chain.reverse();

  const segments: ParamSegment[] = [];
  const firstFork = chain[0]?.fork_step ?? 0;
  if (firstFork > 0) {
    segments.push({ forkStep: 0, params: buildDefaultParams(scene) });
  }
  for (const node of chain) {
    segments.push({
      forkStep: Math.max(0, Math.round(node.fork_step)),
      params: node.params,
    });
  }
  return segments;
}

function resolveParamsForStep(segments: readonly ParamSegment[], step: number): Record<string, number> {
  let chosen = segments[0]!.params;
  for (let i = 0; i < segments.length; i++) {
    const seg = segments[i]!;
    if (step >= seg.forkStep) {
      chosen = seg.params;
    }
  }
  return chosen;
}

function hashBranchKey(
  sceneId: string,
  branch: TimelineBranch,
  segments: readonly ParamSegment[]
): string {
  const segSig = segments
    .map((seg) => {
      const paramSig = Object.keys(seg.params)
        .sort()
        .map((k) => `${k}:${(seg.params[k] ?? 0).toFixed(4)}`)
        .join('|');
      return `@${seg.forkStep}[${paramSig}]`;
    })
    .join('>');
  const perturbSig = branch.perturbations
    .map((p) => {
      const dp = p.delta_pos ? p.delta_pos.map((n) => n.toFixed(4)).join(',') : '';
      const imp = p.impulse_ns ? p.impulse_ns.map((n) => n.toFixed(4)).join(',') : '';
      return `${p.kind}@${p.step}:${p.entity ?? ''}:${dp}:${imp}`;
    })
    .join(';');
  const takeoverSig = branch.takeover_spans
    .map((s) => `${s.start_step}-${s.end_step}:${s.handoff_blend_ms}`)
    .join(',');
  return `${sceneId}::${branch.id}::${branch.fork_step}::${segSig}::${perturbSig}::${takeoverSig}`;
}

/**
 * Deterministic Offline Physics & Replay Engine.
 *
 * Precomputes fixed-timestep trajectories (dt = 1/120s, 600 steps for 5.0s)
 * and caches them by branch parameter/perturbation hash so scrubbing,
 * dual-branch Ghost diffing, and sparkline rendering run at locked 60fps with
 * bit-exact repeatability across replays.
 */
export class OfflineReplayEngine {
  private cache = new Map<string, SimFrame[]>();

  clearCache(): void {
    this.cache.clear();
  }

  getTrajectory(
    scene: SceneDefinition,
    branch: TimelineBranch,
    allBranches?: readonly TimelineBranch[]
  ): SimFrame[] {
    const segments = buildAncestorParamSegments(scene, branch, allBranches);
    const key = hashBranchKey(scene.id, branch, segments);
    const cached = this.cache.get(key);
    if (cached) return cached;

    let frames: SimFrame[];
    if (scene.id === 'scene_a_inclined_plane') {
      frames = this.simulateSceneA(scene, branch, segments);
    } else if (scene.id === 'scene_b_bracket_drop') {
      frames = this.simulateSceneB(scene, branch, segments);
    } else {
      frames = this.simulateSceneC(scene, branch, segments);
    }

    // Bounded cache to avoid unbounded memory growth on heavy slider scrubbing
    if (this.cache.size > 48) {
      const oldest = this.cache.keys().next().value;
      if (oldest) this.cache.delete(oldest);
    }
    this.cache.set(key, frames);
    return frames;
  }

  sampleAt(
    scene: SceneDefinition,
    branch: TimelineBranch,
    time_s: number,
    allBranches?: readonly TimelineBranch[]
  ): SimFrame {
    const frames = this.getTrajectory(scene, branch, allBranches);
    const totalSteps = frames.length - 1;
    const clampedT = clamp(time_s, 0, scene.duration_s);
    const idx = clamp(Math.round(clampedT / scene.dt_s), 0, totalSteps);
    return frames[idx]!;
  }

  sampleTelemetrySeries(
    scene: SceneDefinition,
    branch: TimelineBranch,
    samples = 72,
    allBranches?: readonly TimelineBranch[]
  ): {
    times: number[];
    m1: number[];
    m2: number[];
    m3: number[];
  } {
    const frames = this.getTrajectory(scene, branch, allBranches);
    const times: number[] = [];
    const m1: number[] = [];
    const m2: number[] = [];
    const m3: number[] = [];
    const [spec1, spec2, spec3] = scene.metrics;
    const maxIdx = frames.length - 1;

    for (let i = 0; i < samples; i++) {
      const frac = samples > 1 ? i / (samples - 1) : 0;
      const idx = Math.round(frac * maxIdx);
      const frame = frames[idx]!;
      times.push(frame.t_s);
      m1.push(frame.telemetry[spec1.key]);
      m2.push(frame.telemetry[spec2.key]);
      m3.push(frame.telemetry[spec3.key]);
    }
    return { times, m1, m2, m3 };
  }

  computeBranchDiff(
    scene: SceneDefinition,
    activeBranch: TimelineBranch,
    baselineBranch: TimelineBranch,
    allBranches?: readonly TimelineBranch[]
  ): BranchDiffSummary {
    const activeFrames = this.getTrajectory(scene, activeBranch, allBranches);
    const baseFrames = this.getTrajectory(scene, baselineBranch, allBranches);
    const count = Math.min(activeFrames.length, baseFrames.length);
    const primary = scene.primaryDynamicEntity;

    let maxDispM = 0;
    let peakContactActive = 0;
    let peakContactBase = 0;
    let minStabilityActive = 100;
    let minStabilityBase = 100;

    for (let i = 0; i < count; i++) {
      const af = activeFrames[i]!;
      const bf = baseFrames[i]!;
      peakContactActive = Math.max(peakContactActive, af.telemetry.contact_force_n);
      peakContactBase = Math.max(peakContactBase, bf.telemetry.contact_force_n);
      minStabilityActive = Math.min(minStabilityActive, af.telemetry.stability_margin_pct);
      minStabilityBase = Math.min(minStabilityBase, bf.telemetry.stability_margin_pct);

      const ab = af.bodies.find((b) => b.entity === primary);
      const bb = bf.bodies.find((b) => b.entity === primary);
      if (ab && bb) {
        const d = Math.hypot(
          ab.pos[0] - bb.pos[0],
          ab.pos[1] - bb.pos[1],
          ab.pos[2] - bb.pos[2]
        );
        if (d > maxDispM) maxDispM = d;
      }
    }

    const lastActive = activeFrames[count - 1]!;
    const lastBase = baseFrames[count - 1]!;
    const energyDeltaJ = lastActive.telemetry.mechanical_energy_j - lastBase.telemetry.mechanical_energy_j;
    const peakContactDeltaN = peakContactActive - peakContactBase;
    const stabilityDeltaPct = minStabilityActive - minStabilityBase;

    const paramDeltas: Array<{ key: string; from: number; to: number }> = [];
    for (const spec of scene.params) {
      const fromVal = baselineBranch.params[spec.key] ?? spec.defaultValue;
      const toVal = activeBranch.params[spec.key] ?? spec.defaultValue;
      if (Math.abs(toVal - fromVal) > 1e-4) {
        paramDeltas.push({ key: spec.key, from: fromVal, to: toVal });
      }
    }

    let outcomeLabel = 'Diverged';
    if (scene.id === 'scene_a_inclined_plane') {
      outcomeLabel =
        peakContactDeltaN < -1.5
          ? 'Softer Impact ✓'
          : peakContactDeltaN > 2.0
            ? 'Higher Rebound ⚡'
            : 'Nominal Slide';
    } else if (scene.id === 'scene_b_bracket_drop') {
      outcomeLabel =
        minStabilityActive < 45
          ? 'Tip-Over Risk ⚠'
          : minStabilityActive > minStabilityBase + 3
            ? 'More Stable ✓'
            : 'Upright ✓';
    } else {
      outcomeLabel =
        activeBranch.takeover_spans.length > 0
          ? 'Human Guided ✓'
          : maxDispM > 0.05
            ? 'Re-Grasp Comp ✓'
            : 'Policy Nominal ✓';
    }

    const paramText =
      paramDeltas.length > 0
        ? paramDeltas.map((d) => `${d.key}: ${d.from.toFixed(2)}→${d.to.toFixed(2)}`).join(', ')
        : 'baseline params';
    const summary = `${activeBranch.name} vs ${baselineBranch.name}: max Δpos ${(maxDispM * 100).toFixed(1)}cm, peak contact ${peakContactDeltaN >= 0 ? '+' : ''}${peakContactDeltaN.toFixed(1)}N (${paramText}).`;

    return {
      branchId: activeBranch.id,
      branchName: activeBranch.name,
      compareBranchId: baselineBranch.id,
      compareBranchName: baselineBranch.name,
      origin: activeBranch.origin,
      maxDisplacementCm: Number((maxDispM * 100).toFixed(1)),
      peakContactDeltaN: Number(peakContactDeltaN.toFixed(2)),
      peakContactBranchN: Number(peakContactActive.toFixed(2)),
      peakContactBaselineN: Number(peakContactBase.toFixed(2)),
      energyDeltaJ: Number(energyDeltaJ.toFixed(2)),
      stabilityDeltaPct: Number(stabilityDeltaPct.toFixed(1)),
      paramDeltas,
      outcomeLabel,
      summary,
    };
  }

  /**
   * Example A: Inclined Plane Slider Collision
   * True 1D+lateral coupled slope kinematics with Coulomb friction, elastic rubber bumper rebound,
   * secondary counter-block momentum transfer, and human impulse / drag perturbations.
   */
  private simulateSceneA(
    scene: SceneDefinition,
    branch: TimelineBranch,
    segments: readonly ParamSegment[]
  ): SimFrame[] {
    const dt = scene.dt_s;
    const steps = Math.round(scene.duration_s / dt);
    const rampLen = 1.6;
    const rampTopX = -0.76;

    // Along-slope coordinate s in [0.14, rampLen - 0.14], lateral z in [-0.15, 0.15]
    let s = 0.20;
    let v = 0.0;
    let lateralZ = 0.0;
    let vLat = 0.0;

    // Secondary counter block resting near lower slope
    let s2 = 1.05;
    let v2 = 0.0;
    let hitBumperTime: number | undefined;
    let settledHold = 0;

    const perturbByStep = new Map<number, typeof branch.perturbations>();
    for (const p of branch.perturbations) {
      const list = perturbByStep.get(p.step) ?? [];
      list.push(p);
      perturbByStep.set(p.step, list);
    }

    const frames: SimFrame[] = [];

    for (let step = 0; step <= steps; step++) {
      const t_s = step * dt;
      // P2-1: Forked parameters take effect strictly from fork_step onward
      const p = resolveParamsForStep(segments, step);
      const g = p.gravity ?? 9.81;
      const slopeDeg = clamp(p.slope_deg ?? 25.0, 10, 45);
      const mu = clamp(p.friction ?? 0.25, 0.01, 1.5);
      const e = clamp(p.restitution ?? 0.65, 0, 0.98);
      const mass = clamp(p.mass ?? 0.5, 0.05, 5.0);

      const theta = (slopeDeg * Math.PI) / 180;
      const sinT = Math.sin(theta);
      const cosT = Math.cos(theta);
      const rampTopY = rampLen * sinT + 0.04;
      const rampQuat = eulerXYZToQuat(0, 0, -theta);
      const bumperX = rampTopX + rampLen * cosT + 0.03;
      const bumperY = 0.095;
      let bumperImpactForce = 0;

      // Apply exact step-aligned interventions
      const ops = perturbByStep.get(step);
      if (ops) {
        for (const op of ops) {
          if (op.kind === 'apply_impulse' && op.impulse_ns) {
            const jAlong = op.impulse_ns[0] * cosT - op.impulse_ns[1] * sinT;
            v += jAlong / mass;
            vLat += op.impulse_ns[2] / mass;
          } else if (op.kind === 'drag_perturb' && op.delta_pos) {
            s = clamp(s + op.delta_pos[0] * cosT, 0.12, rampLen - 0.14);
            lateralZ = clamp(lateralZ + op.delta_pos[2], -0.15, 0.15);
            v += (op.delta_pos[0] * 1.6);
          }
        }
      }

      // Forces along ramp
      const normalN = mass * g * cosT;
      const gAlong = mass * g * sinT;
      const maxFriction = mu * normalN;

      let netF = gAlong;
      if (Math.abs(v) > 1e-4) {
        netF -= Math.sign(v) * maxFriction;
      } else if (Math.abs(gAlong) <= maxFriction) {
        netF = 0;
        v = 0;
      } else {
        netF -= Math.sign(gAlong) * maxFriction;
      }

      const prevV = v;
      v += (netF / mass) * dt;
      if (Math.sign(prevV) !== 0 && Math.sign(v) !== Math.sign(prevV) && Math.abs(gAlong) <= maxFriction) {
        v = 0;
      }
      s += v * dt;

      // Lateral damping
      if (Math.abs(vLat) > 1e-4) {
        const latFric = Math.min(Math.abs(vLat), mu * g * cosT * dt) * Math.sign(vLat);
        vLat -= latFric;
      } else {
        vLat = 0;
      }
      lateralZ = clamp(lateralZ + vLat * dt, -0.15, 0.15);

      // Elastic collision with secondary counter block (m2 = 0.35kg)
      const m2 = 0.35;
      if (Math.abs(s - s2) < 0.145 && v > v2) {
        const eBlock = 0.55;
        const newV = (mass * v + m2 * v2 - m2 * eBlock * (v - v2)) / (mass + m2);
        const newV2 = (mass * v + m2 * v2 + mass * eBlock * (v - v2)) / (mass + m2);
        bumperImpactForce += Math.abs(mass * (newV - v)) / Math.max(dt * 3, 0.025);
        v = newV;
        v2 = newV2;
        s = Math.min(s, s2 - 0.145);
      }

      // Secondary block kinematics
      const f2Max = (mu + 0.08) * m2 * g * cosT;
      const g2Along = m2 * g * sinT;
      let f2 = g2Along;
      if (Math.abs(v2) > 1e-4) {
        f2 -= Math.sign(v2) * f2Max;
      } else if (Math.abs(g2Along) <= f2Max) {
        f2 = 0;
      }
      v2 += (f2 / m2) * dt;
      s2 += v2 * dt;

      // Counter block bumper collision
      const s2Max = rampLen - 0.12;
      if (s2 >= s2Max) {
        s2 = s2Max;
        if (v2 > 0.05) {
          bumperImpactForce += (m2 * v2 * (1 + e)) / 0.032;
          v2 = -v2 * e * 0.65;
          if (hitBumperTime === undefined) hitBumperTime = t_s;
        } else {
          v2 = 0;
        }
      }

      // Main slider top & bottom bumper constraints
      const sMax = rampLen - 0.16;
      if (s >= sMax) {
        s = sMax;
        if (v > 0.04) {
          bumperImpactForce += (mass * v * (1 + e)) / 0.03;
          v = -v * e;
          if (hitBumperTime === undefined) hitBumperTime = t_s;
        } else {
          v = 0;
        }
      } else if (s < 0.08) {
        s = 0.08;
        if (v < 0) v = -v * 0.25;
      }

      if (Math.abs(v) < 0.02) settledHold += dt;
      else settledHold = 0;

      // World coordinates of slider & aux_block
      const sliderX = rampTopX + s * cosT + 0.05 * sinT;
      const sliderY = rampTopY - s * sinT + 0.05 * cosT;
      const vx = v * cosT;
      const vy = -v * sinT;
      const speed = Math.hypot(vx, vy, vLat);

      const auxX = rampTopX + s2 * cosT + 0.04 * sinT;
      const auxY = rampTopY - s2 * sinT + 0.04 * cosT;

      const ke = 0.5 * mass * speed * speed;
      const pe = mass * g * Math.max(0, sliderY - 0.05);
      const totalContact = normalN + bumperImpactForce;

      const bodies: RigidBodyPose[] = [
        {
          entity: 'slider',
          pos: [sliderX, sliderY, lateralZ],
          quat: rampQuat,
          lin_vel: [vx, vy, vLat],
          ang_vel: [0, 0, 0],
          com_world: [sliderX, sliderY, lateralZ],
          mass_kg: mass,
        },
        {
          entity: 'aux_block',
          pos: [auxX, auxY, 0.09],
          quat: rampQuat,
          lin_vel: [v2 * cosT, -v2 * sinT, 0],
          ang_vel: [0, 0, 0],
          com_world: [auxX, auxY, 0.09],
          mass_kg: m2,
        },
        {
          entity: 'ramp',
          pos: [rampTopX + (rampLen * 0.5) * cosT, rampTopY * 0.5, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0, 0.18, 0],
        },
        {
          entity: 'bumper',
          pos: [bumperX, bumperY, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [bumperX, bumperY, 0],
        },
        {
          entity: 'floor',
          pos: [0, -0.01, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0, 0, 0],
        },
        {
          entity: 'energy_probe',
          pos: [bumperX - 0.12, 0.01, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [bumperX - 0.12, 0.01, 0],
        },
      ];

      const contacts: ContactForceSample[] = [
        {
          pair: ['slider', 'ramp'],
          point: [sliderX - 0.05 * sinT, sliderY - 0.05 * cosT, lateralZ],
          normal: [sinT, cosT, 0],
          normal_force_n: normalN,
          tangent_force_n: Math.min(maxFriction, Math.abs(gAlong)),
          penetration_m: 0.0002,
          overload: false,
        },
      ];

      if (bumperImpactForce > 0.5) {
        contacts.push({
          pair: ['slider', 'bumper'],
          point: [bumperX - 0.03, bumperY, lateralZ],
          normal: [-cosT, sinT, 0],
          normal_force_n: bumperImpactForce,
          tangent_force_n: 0,
          penetration_m: 0.0012,
          overload: bumperImpactForce > 18,
        });
      }

      frames.push({
        step,
        t_s,
        bodies,
        contacts,
        telemetry: {
          contact_force_n: totalContact,
          speed_mps: speed,
          mechanical_energy_j: ke + pe,
          kinetic_energy_j: ke,
          potential_energy_j: pe,
          stability_margin_pct: 95,
          tilt_deg: slopeDeg,
          grasp_progress_pct: 0,
          slip_detected: bumperImpactForce > 18,
        },
        goals: {
          hit_bumper: { met: hitBumperTime !== undefined, first_s: hitBumperTime },
          settled: { met: settledHold >= 0.45 },
        },
      });
    }

    return frames;
  }

  /**
   * Example B: CAD L-Bracket Multi-Branch Drop & CoM Stability
   * Simulates free-fall from drop_height, damped bounce with restitution e,
   * pitch/roll rocking dynamics driven by CoM offset, lateral friction sliding,
   * and companion steel counterweight pin drop.
   */
  private simulateSceneB(
    scene: SceneDefinition,
    branch: TimelineBranch,
    segments: readonly ParamSegment[]
  ): SimFrame[] {
    const dt = scene.dt_s;
    const steps = Math.round(scene.duration_s / dt);
    const initParams = resolveParamsForStep(segments, 0);
    const dropHeight = clamp(initParams.drop_height ?? 0.8, 0.15, 1.8);
    const dropPitchRad = (clamp(initParams.drop_pitch ?? 15, 0, 60) * Math.PI) / 180;

    const floorY = 0.025;
    const baseHalfH = 0.115;

    let x = 0;
    let y = floorY + baseHalfH + dropHeight;
    let z = 0;
    let vx = 0;
    let vy = 0;
    let vz = 0;

    let pitch = dropPitchRad;
    let roll = 0.09;
    let vPitch = 0;
    let vRoll = 0;

    // Companion counterweight pin
    let px = 0.28;
    let py = floorY + 0.055 + dropHeight * 0.72;
    let pz = -0.14;
    let pvy = 0;
    let pvx = 0;

    const perturbByStep = new Map<number, typeof branch.perturbations>();
    for (const p of branch.perturbations) {
      const list = perturbByStep.get(p.step) ?? [];
      list.push(p);
      perturbByStep.set(p.step, list);
    }

    const frames: SimFrame[] = [];

    for (let step = 0; step <= steps; step++) {
      const t_s = step * dt;
      // P2-1: Forked parameters take effect strictly from fork_step onward
      const p = resolveParamsForStep(segments, step);
      const g = p.gravity ?? 9.81;
      const mu = clamp(p.friction ?? 0.45, 0.02, 1.4);
      const e = clamp(p.restitution ?? 0.22, 0, 0.9);
      const mass = clamp(p.mass ?? 0.85, 0.1, 5.0);
      let impactForce = 0;
      let inContact = false;

      const ops = perturbByStep.get(step);
      if (ops) {
        for (const op of ops) {
          if (op.kind === 'apply_impulse' && op.impulse_ns) {
            vx += op.impulse_ns[0] / mass;
            vy += op.impulse_ns[1] / mass;
            vz += op.impulse_ns[2] / mass;
            vPitch += (op.impulse_ns[0] * 4.4) / mass;
            vRoll -= (op.impulse_ns[2] * 4.0) / mass;
          } else if (op.kind === 'drag_perturb' && op.delta_pos) {
            x = clamp(x + op.delta_pos[0], -0.6, 0.6);
            z = clamp(z + op.delta_pos[2], -0.6, 0.6);
            vPitch += op.delta_pos[0] * 5.2;
            vRoll -= op.delta_pos[2] * 4.8;
          }
        }
      }

      // Gravity integration
      vy -= g * dt;
      x += vx * dt;
      y += vy * dt;
      z += vz * dt;

      // Ground contact & rocking torque around support edge
      const tiltMag = Math.hypot(pitch, roll);
      const effectiveFloor = floorY + baseHalfH + Math.abs(Math.sin(tiltMag)) * 0.035;

      if (y <= effectiveFloor) {
        inContact = true;
        y = effectiveFloor;
        if (vy < -0.08) {
          const jImpact = -mass * vy * (1 + e);
          impactForce = jImpact / 0.028;
          // Off-axis pitch converts vertical impact into rocking angular impulse
          vPitch += Math.sin(pitch) * Math.abs(vy) * (2.6 + e * 1.4);
          vRoll += Math.sin(roll) * Math.abs(vy) * 1.6;
          vy = -vy * e;
          if (Math.abs(vy) < 0.06) vy = 0;
        } else {
          vy = 0;
        }

        // Restoring gravity torque vs tip-over threshold (~0.52 rad / 30 deg)
        const tipAngle = 0.56;
        const restoreK = (g / 0.24) * (tiltMag < tipAngle ? -1 : 0.45);
        vPitch += restoreK * Math.sin(pitch) * dt;
        vRoll += restoreK * Math.sin(roll) * dt;

        // Angular & linear friction damping on steel plate
        const damp = Math.exp(-(2.4 + mu * 4.2) * dt);
        vPitch *= damp;
        vRoll *= damp;
        vx *= Math.exp(-(3.2 + mu * 6.5) * dt);
        vz *= Math.exp(-(3.2 + mu * 6.5) * dt);
      } else {
        vPitch *= Math.exp(-0.25 * dt);
        vRoll *= Math.exp(-0.25 * dt);
      }

      pitch = clamp(pitch + vPitch * dt, -1.25, 1.25);
      roll = clamp(roll + vRoll * dt, -1.25, 1.25);

      // Companion pin drop
      pvy -= g * dt;
      py += pvy * dt;
      px += pvx * dt;
      if (py <= floorY + 0.055) {
        py = floorY + 0.055;
        if (pvy < -0.05) {
          pvy = -pvy * (e * 0.85);
          pvx += (x - px) * 0.05;
        } else {
          pvy = 0;
        }
        pvx *= Math.exp(-4.5 * dt);
      }

      const normalForce = inContact ? mass * g + impactForce : 0;
      const tiltDeg = (Math.hypot(pitch, roll) * 180) / Math.PI;
      const stabilityMargin = clamp(100 - (tiltDeg / 35) * 100, 5, 99);
      const speed = Math.hypot(vx, vy, vz) + Math.hypot(vPitch, vRoll) * 0.18;
      const ke = 0.5 * mass * (vx * vx + vy * vy + vz * vz) + 0.02 * (vPitch * vPitch + vRoll * vRoll);
      const pe = mass * g * Math.max(0, y - floorY);

      const bracketQuat = eulerXYZToQuat(roll, 0, pitch);
      const comWorld: Vec3 = [x - 0.025 * Math.cos(pitch), y + 0.015, z];

      const bodies: RigidBodyPose[] = [
        {
          entity: 'bracket',
          pos: [x, y, z],
          quat: bracketQuat,
          lin_vel: [vx, vy, vz],
          ang_vel: [vRoll, 0, vPitch],
          com_world: comWorld,
          mass_kg: mass,
        },
        {
          entity: 'pin_mass',
          pos: [px, py, pz],
          quat: [0, 0, 0, 1],
          lin_vel: [pvx, pvy, 0],
          ang_vel: [0, 0, 0],
          com_world: [px, py, pz],
          mass_kg: 0.25,
        },
        {
          entity: 'test_plate',
          pos: [0, 0, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0, 0, 0],
        },
        {
          entity: 'loadcell_probe',
          pos: [0, floorY + 0.004, 0],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0, floorY + 0.004, 0],
        },
      ];

      const contacts: ContactForceSample[] = [];
      if (inContact) {
        contacts.push({
          pair: ['bracket', 'test_plate'],
          point: [x, floorY + 0.005, z],
          normal: [0, 1, 0],
          normal_force_n: normalForce,
          tangent_force_n: mu * normalForce * clamp(Math.hypot(vx, vz), 0, 1),
          penetration_m: impactForce > 10 ? 0.0016 : 0.0002,
          overload: impactForce > 26 || stabilityMargin < 45,
        });
      }

      frames.push({
        step,
        t_s,
        bodies,
        contacts,
        telemetry: {
          contact_force_n: normalForce,
          speed_mps: speed,
          mechanical_energy_j: ke + pe,
          kinetic_energy_j: ke,
          potential_energy_j: pe,
          stability_margin_pct: stabilityMargin,
          tilt_deg: tiltDeg,
          grasp_progress_pct: 0,
          slip_detected: stabilityMargin < 45,
        },
        goals: {
          landed_stable: { met: t_s > 1.2 && speed < 0.08 && stabilityMargin >= 45 },
          upright_ok: { met: tiltDeg < 20 },
          impact_safe: { met: impactForce < 42 },
        },
      });
    }

    return frames;
  }

  /**
   * Example C: Tabletop VLA Grasp (Mode C Embodied Preview)
   * Supports fork_step causality, human push perturbation, friction changes,
   * recorded takeover_spans with 200ms HANDOFF_BLENDING, and synchronized
   * 6-DoF joint telemetry & policy status synthesis.
   */
  private simulateSceneC(
    scene: SceneDefinition,
    branch: TimelineBranch,
    segments: readonly ParamSegment[]
  ): SimFrame[] {
    const dt = scene.dt_s;
    const steps = Math.round(scene.duration_s / dt);
    const tableTopY = 0.025;
    const sortedSpans = branch.takeover_spans
      .slice()
      .sort((a, b) => a.start_s - b.start_s);

    const frames: SimFrame[] = [];

    for (let step = 0; step <= steps; step++) {
      const t = step * dt;
      // P2-1: Forked parameters take effect strictly from fork_step onward
      const p = resolveParamsForStep(segments, step);
      const mu = clamp(p.friction ?? 0.65, 0.05, 1.4);
      const g = p.gravity ?? 9.81;
      const mass = clamp(p.mass ?? 0.28, 0.08, 2.0);
      const fScale = clamp(0.65 / Math.max(0.12, mu), 0.35, 1.9);

      // P2-1 (M2): Independently evaluate & accumulate each causal perturbation using its own t_s
      let totalDispX = 0;
      let totalDispZ = 0;
      let mugVx = 0;
      let mugVz = 0;
      let pushSpike = 0;
      let latestPerturbDt = Number.POSITIVE_INFINITY;
      let hasAnyPerturb = false;
      const decayRate = 2.8 / Math.min(1.5, fScale);

      for (const op of branch.perturbations) {
        if (op.step > step) continue;
        let dxOp = 0;
        let dzOp = 0;
        if (op.delta_pos) {
          dxOp = op.delta_pos[0];
          dzOp = op.delta_pos[2];
        } else if (op.impulse_ns) {
          dxOp = op.impulse_ns[0] * 0.22;
          dzOp = op.impulse_ns[2] * 0.22;
        }
        if (Math.abs(dxOp) <= 1e-4 && Math.abs(dzOp) <= 1e-4) continue;

        const dtOp = Math.max(0, t - op.t_s);
        const slideOp = 1 - Math.exp(-dtOp * decayRate);
        totalDispX += dxOp * slideOp;
        totalDispZ += dzOp * slideOp;
        mugVx += dxOp * 2.1 * Math.exp(-dtOp * 2.5);
        mugVz += dzOp * 2.1 * Math.exp(-dtOp * 2.5);
        if (dtOp < 0.35) {
          pushSpike += 8.5 * Math.exp(-dtOp * 8);
        }
        if (dtOp < latestPerturbDt) latestPerturbDt = dtOp;
        hasAnyPerturb = true;
      }

      // P2-2: Evaluate recorded takeover_spans & post-takeover HANDOFF_BLENDING windows
      let inTakeover = false;
      let inHandoffBlend = false;
      let hadTakeoverByNow = false;
      let completedTakeovers = 0;
      let takeoverProgress = 0;
      for (const span of sortedSpans) {
        const blendS = Math.max(0.1, Math.min(0.5, span.handoff_blend_ms / 1000));
        if (t >= span.start_s && t <= span.end_s) {
          inTakeover = true;
          hadTakeoverByNow = true;
          const dur = Math.max(0.05, span.end_s - span.start_s);
          takeoverProgress = clamp((t - span.start_s) / dur, 0, 1);
        } else if (t > span.end_s) {
          hadTakeoverByNow = true;
          completedTakeovers += 1;
          if (t <= span.end_s + blendS) {
            inHandoffBlend = true;
          }
        }
      }

      let mugX = 0.24;
      let mugY = tableTopY + 0.065;
      let mugZ = 0.02;

      const isPerturbed = hasAnyPerturb;
      if (isPerturbed) {
        mugX += clamp(totalDispX, -0.35, 0.35);
        mugZ += clamp(totalDispZ, -0.28, 0.28);
      }

      let eeX = -0.18;
      let eeY = 0.52;
      let eeZ = -0.06;
      let gripperOpen = 0.88;

      if (t < 1.4) {
        const k = t / 1.4;
        const s = k * k * (3 - 2 * k);
        eeX = -0.18 + (0.24 + 0.18) * s;
        eeY = 0.52 - 0.24 * s;
        eeZ = -0.06 + 0.08 * s;
        gripperOpen = 0.88;
      } else if (t < 2.65) {
        const k = (t - 1.4) / 1.25;
        const lag = isPerturbed && !inTakeover ? 0.72 : 1.0;
        const tx = 0.24 + (mugX - 0.24) * Math.min(1, k * lag * 1.15);
        const tz = 0.02 + (mugZ - 0.02) * Math.min(1, k * lag * 1.15);
        eeX = 0.24 + (tx - 0.24) * k;
        eeY = 0.28 - 0.13 * Math.sin(k * Math.PI * 0.5);
        eeZ = 0.02 + (tz - 0.02) * k;
        gripperOpen = Math.max(0.22, 0.88 - k * 0.66);

        // During human takeover, smoothly re-center EE directly onto the displaced mug
        if (inTakeover) {
          const blend = takeoverProgress * takeoverProgress * (3 - 2 * takeoverProgress);
          eeX = eeX + (mugX - eeX) * (0.55 + 0.45 * blend);
          eeZ = eeZ + (mugZ - eeZ) * (0.55 + 0.45 * blend);
          gripperOpen = clamp(0.42 - 0.20 * blend, 0.20, 0.65);
        }
      } else {
        const k = Math.min(1, (t - 2.65) / 2.2);
        const s = k * k * (3 - 2 * k);
        const alignFactor = isPerturbed ? (hadTakeoverByNow ? 1.0 : 0.94) : 1.0;
        const sx = 0.24 + (mugX - 0.24) * alignFactor;
        const sz = 0.02 + (mugZ - 0.02) * alignFactor;
        eeX = sx + (-0.16 - sx) * s;
        eeY = 0.15 + 0.24 * Math.sin(s * Math.PI * 0.85);
        eeZ = sz + (0.22 - sz) * s;
        gripperOpen = 0.22;
        mugX = eeX;
        mugY = Math.max(tableTopY + 0.065, eeY - 0.06);
        mugZ = eeZ;
      }

      const baseContact = mass * g;
      const graspSpike =
        t > 1.8 && t < 2.95
          ? (isPerturbed && !inTakeover ? 11.4 : 6.8) * Math.sin(((t - 1.8) / 1.15) * Math.PI)
          : 0;
      const contactF = baseContact + graspSpike + pushSpike;
      const eeSpeed =
        0.14 +
        0.34 * Math.abs(Math.sin(t * 1.5)) +
        (isPerturbed && !inTakeover && t > 1.4 && t < 2.6 ? 0.19 : 0);
      const stageProgress = clamp(
        (t / scene.duration_s) * (isPerturbed && !hadTakeoverByNow && t < 2.5 ? 0.82 : 1.0),
        0,
        1
      );
      const progress = Math.round(stageProgress * 100);
      // Human takeover clears tangential slip immediately upon re-centering
      const slip = isPerturbed && !inTakeover && !hadTakeoverByNow && t > 1.88 && t < 2.55;

      const replayControlState: ControlState = inTakeover
        ? 'HUMAN_TAKEOVER'
        : inHandoffBlend
          ? 'HANDOFF_BLENDING'
          : isPerturbed && latestPerturbDt < 0.55
            ? 'POLICY_UNDER_PERTURBATION'
            : 'POLICY_AUTONOMOUS';

      // Synthesize 6-DoF so_arm100 joint telemetry synchronized with EE kinematics & slip
      const armBaseX = -0.36;
      const armBaseZ = -0.16;
      const dxArm = eeX - armBaseX;
      const dzArm = eeZ - armBaseZ;
      const reachR = Math.hypot(dxArm, dzArm);
      const shoulderPan = clamp(Math.atan2(dzArm, Math.max(0.05, dxArm)), -1.9, 1.9);
      const shoulderLift = clamp(0.95 - (eeY - 0.15) * 2.1 + (reachR - 0.45) * 0.7, -1.45, 1.45);
      const elbowFlex = clamp(-1.35 + (reachR - 0.35) * 1.85, -2.15, 0.25);
      const wristPitch = clamp(-0.55 - (shoulderLift + elbowFlex) * 0.45, -1.65, 1.65);
      const wristRoll = clamp(0.25 * Math.sin(t * 1.8) + (isPerturbed ? 0.22 : 0), -2.4, 2.4);
      const gripperRad = clamp((1 - gripperOpen) * 0.95, 0.0, 1.05);

      const loadScale = (mass / 0.28) * (g / 9.81);
      const liftTorque =
        (3.8 + Math.max(0, Math.sin(t * 1.1)) * 4.4) * loadScale +
        (slip ? 3.9 : inTakeover ? 0.8 : 0);
      const gripperTorque =
        (t > 1.75 ? 3.2 : 0.7) * loadScale +
        (slip ? 3.4 : isPerturbed && t > 1.75 && t < 2.6 ? 1.8 : 0);

      const joints: JointTelemetrySample[] = [
        {
          name: 'shoulder_pan',
          pos_rad: Number(shoulderPan.toFixed(4)),
          vel_rad_s: Number((0.42 * Math.cos(t * 1.4)).toFixed(3)),
          torque_nm: Number((2.4 + Math.abs(Math.sin(t * 1.6)) * 3.1).toFixed(2)),
          torque_limit_nm: 12.0,
          limit_min_rad: -2.0,
          limit_max_rad: 2.0,
        },
        {
          name: 'shoulder_lift',
          pos_rad: Number(shoulderLift.toFixed(4)),
          vel_rad_s: Number((-0.38 * Math.sin(t * 1.2)).toFixed(3)),
          torque_nm: Number(liftTorque.toFixed(2)),
          torque_limit_nm: 12.0,
          limit_min_rad: -1.57,
          limit_max_rad: 1.57,
        },
        {
          name: 'elbow_flex',
          pos_rad: Number(elbowFlex.toFixed(4)),
          vel_rad_s: Number((0.55 * Math.cos(t * 1.1)).toFixed(3)),
          torque_nm: Number(((2.9 + (t > 2.65 ? 3.6 : 1.5)) * loadScale + (slip ? 2.4 : 0)).toFixed(2)),
          torque_limit_nm: 10.0,
          limit_min_rad: -2.25,
          limit_max_rad: 0.35,
        },
        {
          name: 'wrist_pitch',
          pos_rad: Number(wristPitch.toFixed(4)),
          vel_rad_s: Number((0.28 * Math.sin(t * 2.0)).toFixed(3)),
          torque_nm: Number(((1.2 + (t > 2.5 ? 1.8 : 0.6)) * loadScale).toFixed(2)),
          torque_limit_nm: 6.0,
          limit_min_rad: -1.75,
          limit_max_rad: 1.75,
        },
        {
          name: 'wrist_roll',
          pos_rad: Number(wristRoll.toFixed(4)),
          vel_rad_s: Number((0.45 * Math.cos(t * 1.8)).toFixed(3)),
          torque_nm: Number((0.75 + Math.abs(Math.sin(t * 2.2)) * 1.1).toFixed(2)),
          torque_limit_nm: 5.0,
          limit_min_rad: -2.6,
          limit_max_rad: 2.6,
        },
        {
          name: 'gripper',
          pos_rad: Number(gripperRad.toFixed(4)),
          vel_rad_s: Number((t > 1.4 && t < 2.65 ? 0.52 : 0.04).toFixed(3)),
          torque_nm: Number(gripperTorque.toFixed(2)),
          torque_limit_nm: 6.0,
          limit_min_rad: 0.0,
          limit_max_rad: 1.1,
        },
      ];

      const eePosErrM = inTakeover
        ? 0.0042 + 0.0012 * Math.abs(Math.sin(t * 4))
        : slip
          ? 0.0365 + 0.008 * Math.abs(Math.sin(t * 6))
          : isPerturbed && t < 2.65
            ? 0.022 + 0.005 * Math.abs(Math.sin(t * 3))
            : 0.0055 + 0.002 * Math.abs(Math.sin(t * 2.5));

      const simTimeNs = Math.round(t * 1e9);
      const jointTelemetry: JointTelemetryFrameMsg = {
        type: 'joint_telemetry_frame',
        sim_step: step,
        sim_time_ns: simTimeNs,
        joints,
        ee_pos_err_m: Number(eePosErrM.toFixed(5)),
        grasp_slip_detected: slip,
        stage_progress: Number(stageProgress.toFixed(4)),
      };

      const actionChunkLen = 16;
      const controlCycle = Math.floor(t * 20);
      const policyStatus: PolicyStatusMsg = {
        type: 'policy_status',
        policy_name: 'π0-fast',
        connected: !inTakeover,
        control_hz: inTakeover ? 0 : 20,
        p99_latency_ms: Number((17.4 + 1.8 * Math.abs(Math.sin(t * 1.9))).toFixed(1)),
        clock_mode: inTakeover ? 'paced' : 'lockstep',
        action_chunk_len: actionChunkLen,
        action_chunk_idx: inHandoffBlend ? 0 : controlCycle % actionChunkLen,
        reset_action_chunk_count: completedTakeovers + (inTakeover ? 1 : 0),
      };

      const bodies: RigidBodyPose[] = [
        {
          entity: 'robot_arm',
          pos: [-0.36, tableTopY, -0.16],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.2, 0.28, -0.1],
        },
        {
          entity: 'ceramic_mug',
          pos: [mugX, mugY, mugZ],
          quat: [0, 0, 0, 1],
          lin_vel: [mugVx, 0, mugVz],
          ang_vel: [0, 0, 0],
          com_world: [mugX, mugY, mugZ],
          mass_kg: mass,
        },
        {
          entity: 'obstacle_block',
          pos: [0.0, tableTopY + 0.055, 0.18],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.0, tableTopY + 0.055, 0.18],
          mass_kg: 0.4,
        },
        {
          entity: 'table',
          pos: [0.04, 0, 0.04],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.04, 0, 0.04],
        },
        {
          entity: 'target_zone',
          pos: [-0.16, tableTopY + 0.004, 0.22],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.16, tableTopY + 0.004, 0.22],
        },
      ];

      const contacts: ContactForceSample[] = [
        {
          pair: ['ceramic_mug', t > 2.65 ? 'robot_arm' : 'table'],
          point: [mugX, mugY - 0.055, mugZ],
          normal: [0, 1, 0],
          normal_force_n: contactF,
          tangent_force_n: slip ? contactF * 0.45 : contactF * 0.12,
          penetration_m: 0.0002,
          overload: slip,
        },
      ];

      frames.push({
        step,
        t_s: t,
        bodies,
        contacts,
        telemetry: {
          contact_force_n: contactF,
          speed_mps: eeSpeed,
          mechanical_energy_j: mass * g * mugY + 0.5 * mass * (mugVx * mugVx + mugVz * mugVz),
          kinetic_energy_j: 0.5 * mass * (mugVx * mugVx + mugVz * mugVz),
          potential_energy_j: mass * g * mugY,
          stability_margin_pct: slip ? 42 : 94,
          tilt_deg: 0,
          grasp_progress_pct: progress,
          slip_detected: slip,
        },
        goals: {
          grasped: { met: t >= 2.35 },
          lifted: { met: t >= 3.05 },
          placed: { met: t >= 4.55 },
        },
        eePos: [eeX, eeY, eeZ],
        gripperOpen,
        replayControlState,
        jointTelemetry,
        policyStatus,
      });
    }

    return frames;
  }
}
