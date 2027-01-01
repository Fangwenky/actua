import { describe, expect, it } from 'vitest';
import {
  SCENARIO_C_TABLETOP_Z_OFFSET_M,
  adaptNativePoseFrame,
  inferSceneFromServerHello,
  mapStudioDragIkToNative,
  mapStudioEntityToNative,
  mapStudioParamToNativePayload,
  mujocoPosToStudio,
  mujocoQuatToStudioThree,
  studioPosToMujoco,
  studioThreeQuatToMujoco,
} from '../src/protocol/liveAdapter';
import { JointTelemetryFrameMsg, PoseFrameMsg } from '../src/protocol/types';
import { SCENE_C_TABLETOP_GRASP } from '../src/sim/scenes';
import { generateStandaloneHtmlSnapshot } from '../src/viewer/exporter';

describe('liveAdapter (actua-server MuJoCo Z-up <-> Three.js Y-up bridge)', () => {
  it('infers Studio SceneId from actua-server session_hello scene identifiers', () => {
    expect(inferSceneFromServerHello('scenario_a_ramp')).toBe('scene_a_inclined_plane');
    expect(inferSceneFromServerHello('scenario_b_drop')).toBe('scene_b_bracket_drop');
    expect(inferSceneFromServerHello('scenario_c_grasp')).toBe('scene_c_tabletop_grasp');
    expect(inferSceneFromServerHello('unknown_scene')).toBeNull();
  });

  it('round-trips positions and quaternions cleanly between MuJoCo Z-up and Three.js Y-up', () => {
    const mjPos: [number, number, number] = [0.14, -0.04, 0.95];
    const studioPos = mujocoPosToStudio(mjPos, SCENARIO_C_TABLETOP_Z_OFFSET_M);
    expect(studioPos[0]).toBeCloseTo(0.14, 6);
    expect(studioPos[1]).toBeCloseTo(0.225, 6);
    expect(studioPos[2]).toBeCloseTo(0.04, 6);

    const roundTripPos = studioPosToMujoco(studioPos, SCENARIO_C_TABLETOP_Z_OFFSET_M);
    expect(roundTripPos[0]).toBeCloseTo(mjPos[0], 6);
    expect(roundTripPos[1]).toBeCloseTo(mjPos[1], 6);
    expect(roundTripPos[2]).toBeCloseTo(mjPos[2], 6);

    // 90 deg yaw about MuJoCo +Z -> 90 deg yaw about Three.js +Y
    const s = Math.SQRT1_2;
    const mjYaw: [number, number, number, number] = [0, 0, s, s];
    const glYaw = mujocoQuatToStudioThree(mjYaw);
    expect(glYaw[0]).toBeCloseTo(0, 6);
    expect(glYaw[1]).toBeCloseTo(s, 6);
    expect(glYaw[2]).toBeCloseTo(0, 6);
    expect(glYaw[3]).toBeCloseTo(s, 6);

    const roundTripQuat = studioThreeQuatToMujoco(glYaw);
    expect(roundTripQuat[0]).toBeCloseTo(mjYaw[0], 6);
    expect(roundTripQuat[1]).toBeCloseTo(mjYaw[1], 6);
    expect(roundTripQuat[2]).toBeCloseTo(mjYaw[2], 6);
    expect(roundTripQuat[3]).toBeCloseTo(mjYaw[3], 6);
  });

  it('adapts real Scenario C pose_frame with cup->ceramic_mug aliasing, tabletop alignment, EE pose, and arm links', () => {
    const poseFrame: PoseFrameMsg = {
      type: 'pose_frame',
      sim_step: 42,
      sim_time_ns: 84_000_000,
      branch_id: 'main',
      authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      control_state: 'POLICY_AUTONOMOUS',
      bodies: [
        {
          entity: 'table',
          pos: [0, 0, 0.375],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0, 0, 0.375],
        },
        {
          entity: 'cup',
          pos: [0.14, -0.04, 0.75],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.14, -0.04, 0.75],
        },
        {
          entity: 'arm.base_link',
          pos: [-0.26, 0, 0.75],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.26, 0, 0.75],
        },
        {
          entity: 'arm.shoulder_link',
          pos: [-0.26, 0, 0.81],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.26, 0, 0.81],
        },
        {
          entity: 'arm.upper_arm_link',
          pos: [-0.26, 0, 0.888],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.26, 0, 0.888],
        },
        {
          entity: 'arm.forearm_link',
          pos: [-0.151, 0, 1.113],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [-0.151, 0, 1.113],
        },
        {
          entity: 'arm.wrist_3_link',
          pos: [0.067, 0, 0.977],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.067, 0, 0.977],
        },
        {
          entity: 'arm.gripper_left',
          pos: [0.067, 0.043, 0.947],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.067, 0.043, 0.947],
        },
        {
          entity: 'arm.gripper_right',
          pos: [0.067, -0.043, 0.947],
          quat: [0, 0, 0, 1],
          lin_vel: [0, 0, 0],
          ang_vel: [0, 0, 0],
          com_world: [0.067, -0.043, 0.947],
        },
      ],
      contacts: [],
      telemetry: {
        contact_force_n: 0,
        speed_mps: 0,
        mechanical_energy_j: 1.0,
        kinetic_energy_j: 0,
        potential_energy_j: 1.0,
        stability_margin_pct: 100,
        tilt_deg: 0,
        grasp_progress_pct: 0,
        slip_detected: false,
      },
    };

    const jointTelemetry: JointTelemetryFrameMsg = {
      type: 'joint_telemetry_frame',
      sim_step: 42,
      sim_time_ns: 84_000_000,
      joints: [
        {
          name: 'finger_left_joint',
          pos_rad: 0.035,
          vel_rad_s: 0,
          torque_nm: 0,
          torque_limit_nm: 30,
          limit_min_rad: 0,
          limit_max_rad: 0.04,
        },
      ],
      ee_pos_err_m: 0.12,
      grasp_slip_detected: false,
      stage_progress: 0.2,
    };

    const { simFrame, zOffsetM } = adaptNativePoseFrame(
      poseFrame,
      'scene_c_tabletop_grasp',
      jointTelemetry
    );

    expect(zOffsetM).toBeCloseTo(0.725, 4);
    const mug = simFrame.bodies.find((b) => b.entity === 'ceramic_mug');
    expect(mug).toBeDefined();
    expect(mug!.pos[0]).toBeCloseTo(0.14, 4);
    expect(mug!.pos[1]).toBeCloseTo(0.09, 4); // tabletop 0.025 + half-height 0.065
    expect(mug!.pos[2]).toBeCloseTo(0.04, 4);

    expect(simFrame.eePos).toBeDefined();
    expect(simFrame.eePos![0]).toBeCloseTo(0.067, 4);
    expect(simFrame.eePos![1]).toBeCloseTo(0.222, 4);
    expect(simFrame.eePos![2]).toBeCloseTo(0, 4);
    expect(simFrame.gripperOpen).toBeCloseTo(1.0, 4);
    expect(simFrame.armLinkPoints).toHaveLength(4);
  });

  it('maps outgoing entity IDs, Drag-IK commands, and set_param payloads for actua-server', () => {
    expect(mapStudioEntityToNative('ceramic_mug', 'scene_c_tabletop_grasp')).toBe('cup');
    expect(mapStudioEntityToNative('robot_arm', 'scene_c_tabletop_grasp')).toBe('arm');
    expect(mapStudioEntityToNative('slider', 'scene_a_inclined_plane')).toBe('slider');

    const nativeIk = mapStudioDragIkToNative(
      {
        type: 'drag_ik_target',
        target_pos: [0.1, 0.25, 0.04],
        target_quat: [0, 0, 0, 1],
        gripper_open: 0.5,
        max_linear_vel_m_s: 0.35,
        source: 'keyboard',
      },
      'scene_c_tabletop_grasp',
      0.725
    );
    expect(nativeIk.target_pos[0]).toBeCloseTo(0.1, 5);
    expect(nativeIk.target_pos[1]).toBeCloseTo(-0.04, 5);
    expect(nativeIk.target_pos[2]).toBeCloseTo(0.975, 5);

    const paramFriction = mapStudioParamToNativePayload(
      'friction',
      0.65,
      0.35,
      'scene_c_tabletop_grasp',
      'ceramic_mug'
    );
    expect(paramFriction.entity).toBe('cup');
    expect(paramFriction.payload.mu).toBe(0.35);

    const paramMass = mapStudioParamToNativePayload(
      'mass',
      0.5,
      0.8,
      'scene_a_inclined_plane',
      'slider'
    );
    expect(paramMass.entity).toBe('slider');
    expect(paramMass.payload.mass).toBe(0.8);
  });

  it('standalone HTML snapshot paints background gradient and invokes synchronous render() on startup and scrub', () => {
    const html = generateStandaloneHtmlSnapshot({
      scene: SCENE_C_TABLETOP_GRASP,
      theme: 'dark',
      authority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
      activeBranchName: 'b_1',
      baselineBranchName: 'main',
      activeFrames: [],
      baselineFrames: [],
      diff: {
        branchId: 'b_1',
        branchName: 'b_1',
        compareBranchId: 'main',
        compareBranchName: 'main',
        origin: 'human',
        maxDisplacementCm: 2.5,
        peakContactDeltaN: 1.2,
        peakContactBranchN: 8.4,
        peakContactBaselineN: 7.2,
        energyDeltaJ: 0.1,
        stabilityDeltaPct: 0,
        paramDeltas: [],
        outcomeLabel: 'Nominal',
        summary: 'Live native replay diff',
      },
    });
    expect(html).toContain('data-provenance="Native · linux-x86_64-mj4.2.0"');
    expect(html).toContain('ctx.createLinearGradient');
    expect(html).toContain('render();\nrequestAnimationFrame(loop);');
    expect(html).toContain('idx=Math.round(ratio*(DATA.active.length-1));render();');
  });
});
