import {
  ContactForceSample,
  DragIkTargetCmd,
  JointTelemetryFrameMsg,
  PoseFrameMsg,
  Quat,
  RigidBodyPose,
  SceneId,
  Vec3,
  normalizeUnitQuat,
} from './types';
import { SimFrame } from '../sim/types';

/**
 * Default Z offset (meters) for Scenario C tabletop alignment:
 * MuJoCo `examples/scenario_c_grasp.actua` places a 0.75m-tall table on z=0
 * (center z=0.375, tabletop z=0.75), while Studio's Three.js tabletop sits at y=0.025.
 * Subtracting 0.725m maps tabletop z=0.75 -> y=0.025 cleanly.
 */
export const SCENARIO_C_TABLETOP_Z_OFFSET_M = 0.725;
const SCENARIO_C_MUG_HALF_HEIGHT_M = 0.065;
const SCENARIO_C_GRIPPER_CLOSE_M = 0.004;
const SCENARIO_C_GRIPPER_OPEN_M = 0.035;

/**
 * Infers the corresponding Studio SceneId from an `actua-server` `session_hello`
 * `scene_id` / `scene_name` (e.g. `scenario_a_ramp`, `scenario_b_drop`, `scenario_c_grasp`).
 */
export function inferSceneFromServerHello(
  sceneId: string,
  sceneName?: string
): SceneId | null {
  const combined = `${sceneId ?? ''} ${sceneName ?? ''}`.toLowerCase();
  if (
    combined.includes('scenario_c') ||
    combined.includes('scene_c') ||
    combined.includes('grasp') ||
    combined.includes('tabletop')
  ) {
    return 'scene_c_tabletop_grasp';
  }
  if (
    combined.includes('scenario_b') ||
    combined.includes('scene_b') ||
    combined.includes('bracket') ||
    combined.includes('drop')
  ) {
    return 'scene_b_bracket_drop';
  }
  if (
    combined.includes('scenario_a') ||
    combined.includes('scene_a') ||
    combined.includes('ramp') ||
    combined.includes('inclined')
  ) {
    return 'scene_a_inclined_plane';
  }
  return null;
}

/**
 * Converts a MuJoCo Z-up world position `[x, y, z]` into Studio Three.js Y-up `[x, z - zOffset, -y]`.
 */
export function mujocoPosToStudio(pos: Vec3, zOffsetM = 0): Vec3 {
  return [pos[0], pos[2] - zOffsetM, -pos[1]];
}

/**
 * Converts a MuJoCo Z-up direction / velocity vector `[x, y, z]` into Studio Three.js Y-up `[x, z, -y]`.
 */
export function mujocoVecToStudio(vec: Vec3): Vec3 {
  return [vec[0], vec[2], -vec[1]];
}

/**
 * Converts a Studio Three.js Y-up position `[x, y, z]` back into MuJoCo Z-up `[x, -z, y + zOffset]`.
 */
export function studioPosToMujoco(pos: Vec3, zOffsetM = 0): Vec3 {
  return [pos[0], -pos[2], pos[1] + zOffsetM];
}

/**
 * Converts a MuJoCo Z-up quaternion (already in `[x, y, z, w]` wire order from `actua-server`)
 * into Studio Three.js Y-up via proper SO(3) basis conjugation `R_x(-90 deg)`.
 */
export function mujocoQuatToStudioThree(q: Quat): Quat {
  return normalizeUnitQuat([q[0], q[2], -q[1], q[3]]);
}

/**
 * Inverse of `mujocoQuatToStudioThree`: converts Studio Three.js Y-up `[x, y, z, w]`
 * back into MuJoCo Z-up wire quaternion `[x, y, z, w]`.
 */
export function studioThreeQuatToMujoco(q: Quat): Quat {
  return normalizeUnitQuat([q[0], -q[2], q[1], q[3]]);
}

/**
 * Computes the vertical MuJoCo Z offset so native scenes sit flush on Studio's tabletop / floor.
 */
export function resolveNativeZOffset(sceneId: SceneId, bodies: RigidBodyPose[]): number {
  if (sceneId !== 'scene_c_tabletop_grasp') return 0;
  const tableBody = bodies.find((b) => b.entity === 'table');
  if (tableBody && Number.isFinite(tableBody.pos[2]) && tableBody.pos[2] > 0.2) {
    // Table is box(1.2, 0.8, 0.75) centered at z = 0.375 -> tabletop at z = 2 * pos.z
    return Math.max(0, tableBody.pos[2] * 2 - 0.025);
  }
  const cupBody = bodies.find((b) => b.entity === 'cup' || b.entity === 'ceramic_mug');
  if (cupBody && Number.isFinite(cupBody.pos[2]) && cupBody.pos[2] > 0.4) {
    return SCENARIO_C_TABLETOP_Z_OFFSET_M;
  }
  return 0;
}

/**
 * Maps a Studio scene entity ID to its native Actua DSL entity name for outgoing WS interventions.
 */
export function mapStudioEntityToNative(entityId: string, sceneId: SceneId): string {
  if (sceneId === 'scene_c_tabletop_grasp') {
    if (entityId === 'ceramic_mug') return 'cup';
    if (entityId === 'robot_arm') return 'arm';
  }
  return entityId;
}

/**
 * Adapts a Studio Three.js Y-up `drag_ik_target` command into MuJoCo Z-up world coordinates
 * before transmission to `actua-server`.
 */
export function mapStudioDragIkToNative(
  cmd: DragIkTargetCmd,
  sceneId: SceneId,
  zOffsetM = sceneId === 'scene_c_tabletop_grasp' ? SCENARIO_C_TABLETOP_Z_OFFSET_M : 0
): DragIkTargetCmd {
  return {
    ...cmd,
    target_pos: studioPosToMujoco(cmd.target_pos, zOffsetM),
    target_quat: studioThreeQuatToMujoco(cmd.target_quat),
  };
}

/**
 * Builds an `actua-server`-compatible `set_param` intervention payload + native entity target.
 * `actua-server` applies in-place MuJoCo updates when `mu` or `mass` is present alongside `entity`.
 */
export function mapStudioParamToNativePayload(
  key: string,
  fromVal: number,
  toVal: number,
  sceneId: SceneId,
  primaryStudioEntity: string
): { entity: string; payload: Record<string, unknown> } {
  const entity = mapStudioEntityToNative(primaryStudioEntity, sceneId);
  const payload: Record<string, unknown> = {
    key,
    from: fromVal,
    to: toVal,
    value: toVal,
  };
  if (key === 'friction' || key === 'block_mu') {
    payload.mu = toVal;
  } else if (key === 'mass') {
    payload.mass = toVal;
  }
  return { entity, payload };
}

function findBody(bodies: RigidBodyPose[], ...names: string[]): RigidBodyPose | undefined {
  for (const name of names) {
    const found = bodies.find((b) => b.entity === name);
    if (found) return found;
  }
  return undefined;
}

/**
 * Adapts a live `actua-server` `pose_frame` (MuJoCo Z-up) + optional `joint_telemetry_frame`
 * into a Studio Three.js Y-up `SimFrame` with:
 * - Proper Z-up -> Y-up position, velocity, contact, and quaternion conversion
 * - Entity aliasing (`cup` -> `ceramic_mug`, tabletop vertical alignment)
 * - Live end-effector pose (`eePos`), gripper openness (`gripperOpen`), and articulated
 *   robot link chain (`armLinkPoints`) for real MuJoCo kinematics rendering in Mode C
 */
export function adaptNativePoseFrame(
  frame: PoseFrameMsg,
  sceneId: SceneId,
  jointTelemetry?: JointTelemetryFrameMsg | null
): { simFrame: SimFrame; zOffsetM: number } {
  const zOffsetM = resolveNativeZOffset(sceneId, frame.bodies);
  const adaptedBodies: RigidBodyPose[] = [];

  for (const b of frame.bodies) {
    if (sceneId === 'scene_c_tabletop_grasp' && b.entity === 'table') {
      // Studio's tabletop fixture mesh is a thin 0.05m slab centered at y=0 (top at y=0.025).
      adaptedBodies.push({
        ...b,
        entity: 'table',
        pos: [b.pos[0], 0, -b.pos[1]],
        quat: [0, 0, 0, 1],
        lin_vel: [0, 0, 0],
        ang_vel: [0, 0, 0],
        com_world: [b.pos[0], 0, -b.pos[1]],
      });
      continue;
    }

    const mappedEntity =
      sceneId === 'scene_c_tabletop_grasp' && b.entity === 'cup' ? 'ceramic_mug' : b.entity;
    const basePos = mujocoPosToStudio(b.pos, zOffsetM);
    const baseCom = mujocoPosToStudio(b.com_world, zOffsetM);
    const pos: Vec3 =
      mappedEntity === 'ceramic_mug'
        ? [basePos[0], basePos[1] + SCENARIO_C_MUG_HALF_HEIGHT_M, basePos[2]]
        : basePos;
    const com: Vec3 =
      mappedEntity === 'ceramic_mug'
        ? [baseCom[0], baseCom[1] + SCENARIO_C_MUG_HALF_HEIGHT_M, baseCom[2]]
        : baseCom;

    adaptedBodies.push({
      ...b,
      entity: mappedEntity,
      pos,
      quat: mujocoQuatToStudioThree(b.quat),
      lin_vel: mujocoVecToStudio(b.lin_vel),
      ang_vel: mujocoVecToStudio(b.ang_vel),
      com_world: com,
    });
  }

  const adaptedContacts: ContactForceSample[] = frame.contacts.map((c) => ({
    ...c,
    point: mujocoPosToStudio(c.point, zOffsetM),
    normal: mujocoVecToStudio(c.normal),
  }));

  let eePos: Vec3 | undefined;
  let gripperOpen: number | undefined;
  let armLinkPoints: Vec3[] | undefined;

  if (sceneId === 'scene_c_tabletop_grasp') {
    const gLeft = findBody(frame.bodies, 'arm.gripper_left', 'robot_arm.gripper_left');
    const gRight = findBody(frame.bodies, 'arm.gripper_right', 'robot_arm.gripper_right');
    const wrist3 = findBody(frame.bodies, 'arm.wrist_3_link', 'robot_arm.wrist_3_link');
    const forearm = findBody(frame.bodies, 'arm.forearm_link', 'robot_arm.forearm_link');
    const upperArm = findBody(frame.bodies, 'arm.upper_arm_link', 'robot_arm.upper_arm_link');
    const shoulder = findBody(frame.bodies, 'arm.shoulder_link', 'robot_arm.shoulder_link');
    const baseLink = findBody(frame.bodies, 'arm.base_link', 'robot_arm.base_link');

    if (gLeft && gRight) {
      const midMj: Vec3 = [
        (gLeft.pos[0] + gRight.pos[0]) * 0.5,
        (gLeft.pos[1] + gRight.pos[1]) * 0.5,
        (gLeft.pos[2] + gRight.pos[2]) * 0.5,
      ];
      eePos = mujocoPosToStudio(midMj, zOffsetM);
      const jawDist = Math.hypot(
        gLeft.pos[0] - gRight.pos[0],
        gLeft.pos[1] - gRight.pos[1],
        gLeft.pos[2] - gRight.pos[2]
      );
      gripperOpen = Math.max(0, Math.min(1, (jawDist - 0.015) / 0.08));
    } else if (wrist3) {
      eePos = mujocoPosToStudio(wrist3.pos, zOffsetM);
    }

    if (jointTelemetry && jointTelemetry.joints.length > 0) {
      const finger = jointTelemetry.joints.find((j) => j.name.includes('finger'));
      if (finger && Number.isFinite(finger.pos_rad)) {
        const span = Math.max(1e-4, SCENARIO_C_GRIPPER_OPEN_M - SCENARIO_C_GRIPPER_CLOSE_M);
        gripperOpen = Math.max(
          0,
          Math.min(1, (finger.pos_rad - SCENARIO_C_GRIPPER_CLOSE_M) / span)
        );
      }
    }

    if (baseLink && shoulder && forearm && wrist3) {
      const elbowBody = upperArm ?? shoulder;
      // 4-point articulated skeleton matching ThreeViewport's 3-segment arm mesh:
      // base -> upper shoulder -> elbow/forearm -> wrist
      armLinkPoints = [
        mujocoPosToStudio(baseLink.pos, zOffsetM),
        mujocoPosToStudio(elbowBody.pos, zOffsetM),
        mujocoPosToStudio(forearm.pos, zOffsetM),
        mujocoPosToStudio(wrist3.pos, zOffsetM),
      ];
    }
  }

  return {
    zOffsetM,
    simFrame: {
      step: frame.sim_step,
      t_s: frame.sim_time_ns / 1e9,
      bodies: adaptedBodies,
      contacts: adaptedContacts,
      telemetry: frame.telemetry,
      goals: frame.goals ?? {},
      eePos,
      gripperOpen,
      armLinkPoints,
      jointTelemetry: jointTelemetry ?? undefined,
    },
  };
}
