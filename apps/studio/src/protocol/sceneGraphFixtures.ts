import {
  QuatWxyz,
  SceneActuatorNode,
  SceneBodyNode,
  SceneCameraNode,
  SceneGeomNode,
  SceneGraphPayload,
  SceneJointNode,
  SceneMeshAsset,
  SceneSiteNode,
  Vec3,
  encodeFloat32ArrayBase64,
  encodeUint32ArrayBase64,
} from './types';

/**
 * Builds a smooth beveled cylinder / frustum triangle mesh along the MuJoCo Z axis
 * with analytically computed vertex normals, encoded as little-endian base64 f32/u32.
 */
function buildProceduralBeveledMesh(
  meshId: number,
  name: string,
  sha256: string,
  rBottom: number,
  rTop: number,
  height: number,
  radialSegments = 20
): SceneMeshAsset {
  const positions: number[] = [];
  const normals: number[] = [];
  const indices: number[] = [];

  const halfH = height * 0.5;
  const slope = (rBottom - rTop) / Math.max(1e-4, height);
  const invLen = 1 / Math.hypot(1, slope);

  // Side ring vertices
  for (let i = 0; i <= radialSegments; i++) {
    const theta = (i / radialSegments) * Math.PI * 2;
    const c = Math.cos(theta);
    const s = Math.sin(theta);
    const nx = c * invLen;
    const ny = s * invLen;
    const nz = slope * invLen;

    // Bottom ring
    positions.push(c * rBottom, s * rBottom, -halfH);
    normals.push(nx, ny, nz);

    // Top ring
    positions.push(c * rTop, s * rTop, halfH);
    normals.push(nx, ny, nz);
  }

  for (let i = 0; i < radialSegments; i++) {
    const b0 = i * 2;
    const t0 = b0 + 1;
    const b1 = b0 + 2;
    const t1 = b0 + 3;
    indices.push(b0, b1, t0);
    indices.push(t0, b1, t1);
  }

  // Top cap
  const topCenterIdx = positions.length / 3;
  positions.push(0, 0, halfH);
  normals.push(0, 0, 1);
  const topRingStart = topCenterIdx + 1;
  for (let i = 0; i <= radialSegments; i++) {
    const theta = (i / radialSegments) * Math.PI * 2;
    positions.push(Math.cos(theta) * rTop, Math.sin(theta) * rTop, halfH);
    normals.push(0, 0, 1);
  }
  for (let i = 0; i < radialSegments; i++) {
    indices.push(topCenterIdx, topRingStart + i, topRingStart + i + 1);
  }

  // Bottom cap
  const botCenterIdx = positions.length / 3;
  positions.push(0, 0, -halfH);
  normals.push(0, 0, -1);
  const botRingStart = botCenterIdx + 1;
  for (let i = 0; i <= radialSegments; i++) {
    const theta = (i / radialSegments) * Math.PI * 2;
    positions.push(Math.cos(theta) * rBottom, Math.sin(theta) * rBottom, -halfH);
    normals.push(0, 0, -1);
  }
  for (let i = 0; i < radialSegments; i++) {
    indices.push(botCenterIdx, botRingStart + i + 1, botRingStart + i);
  }

  return {
    mesh_id: meshId,
    name,
    sha256,
    vertex_count: positions.length / 3,
    triangle_count: indices.length / 3,
    positions_f32_b64: encodeFloat32ArrayBase64(positions),
    normals_f32_b64: encodeFloat32ArrayBase64(normals),
    indices_u32_b64: encodeUint32ArrayBase64(indices),
  };
}

/**
 * Builds a chamfered industrial mounting flange mesh (ISO-9409 style) with smooth normals.
 */
function buildProceduralFlangeMesh(meshId: number, name: string, sha256: string): SceneMeshAsset {
  return buildProceduralBeveledMesh(meshId, name, sha256, 0.088, 0.072, 0.036, 24);
}

/**
 * High-fidelity v0.2 Franka Emika Panda (7-DoF + 2F Parallel Gripper) SceneGraph Fixture
 * strictly conforming to SimArchitect §1.4 JSON Schema (MuJoCo native Z-up, wxyz quats).
 */
export function buildFrankaPandaSceneGraph(): SceneGraphPayload {
  const meshes: SceneMeshAsset[] = [
    buildProceduralBeveledMesh(0, 'panda.link0_housing', 'a1f0010000000001', 0.085, 0.072, 0.14, 24),
    buildProceduralBeveledMesh(1, 'panda.link3_shell', 'a1f0010000000002', 0.062, 0.054, 0.28, 20),
    buildProceduralBeveledMesh(2, 'panda.link5_shell', 'a1f0010000000003', 0.052, 0.044, 0.31, 20),
    buildProceduralFlangeMesh(3, 'panda.hand_base', 'a1f0010000000004'),
  ];

  // Note: initial_pos in bodies[] defines parent-relative kinematic offsets when evaluated by FK,
  // while applyBodyPosesF32 writes world Z-up positions directly.
  const bodies: SceneBodyNode[] = [
    { body_id: 0, parent_id: -1, name: 'world', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0, 0, 0], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 1, parent_id: 0, name: 'workbench_table', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0.10, 0.0, 0.0], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 2, parent_id: 0, name: 'panda.link0', mass_kg: 2.92, is_dynamic: false, is_robot_link: true, initial_pos: [-0.28, 0.0, 0.04], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 3, parent_id: 2, name: 'panda.link1', mass_kg: 2.74, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.19], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 4, parent_id: 3, name: 'panda.link2', mass_kg: 2.74, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.14], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 5, parent_id: 4, name: 'panda.link3', mass_kg: 2.38, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.30], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 6, parent_id: 5, name: 'panda.link4', mass_kg: 2.38, is_dynamic: false, is_robot_link: true, initial_pos: [0.08, 0.0, 0.06], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 7, parent_id: 6, name: 'panda.link5', mass_kg: 2.74, is_dynamic: false, is_robot_link: true, initial_pos: [-0.08, 0.0, 0.32], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 8, parent_id: 7, name: 'panda.link6', mass_kg: 1.55, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.07], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 9, parent_id: 8, name: 'panda.link7', mass_kg: 0.54, is_dynamic: false, is_robot_link: true, initial_pos: [0.088, 0.0, 0.04], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 10, parent_id: 9, name: 'panda.hand', mass_kg: 0.73, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.107], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 11, parent_id: 10, name: 'panda.left_finger', mass_kg: 0.015, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.058], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 12, parent_id: 10, name: 'panda.right_finger', mass_kg: 0.015, is_dynamic: false, is_robot_link: true, initial_pos: [0.0, 0.0, 0.058], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 13, parent_id: 0, name: 'ceramic_mug', mass_kg: 0.28, is_dynamic: true, is_robot_link: false, initial_pos: [0.24, 0.02, 0.095], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 14, parent_id: 0, name: 'obstacle_block', mass_kg: 0.42, is_dynamic: true, is_robot_link: false, initial_pos: [0.06, -0.18, 0.08], initial_quat_wxyz: [1, 0, 0, 0] },
  ];

  const ceramicWhite: [number, number, number, number] = [0.94, 0.95, 0.97, 1.0];
  const anodizedBlack: [number, number, number, number] = [0.12, 0.14, 0.18, 1.0];
  const cncAluminum: [number, number, number, number] = [0.64, 0.67, 0.72, 1.0];
  const tableSlate: [number, number, number, number] = [0.18, 0.21, 0.26, 1.0];
  const mugTeal: [number, number, number, number] = [0.14, 0.68, 0.78, 1.0];
  const blockAmber: [number, number, number, number] = [0.88, 0.56, 0.14, 1.0];

  const geoms: SceneGeomNode[] = [
    // Workbench tabletop slab (top at z = 0.04)
    { geom_id: 0, name: 'workbench_table_top', body_id: 1, body_name: 'workbench_table', geom_type: 'box', size: [0.56, 0.40, 0.02], group: 0, is_visual: true, is_collision: true, rgba: tableSlate, metallic: 0.04, roughness: 0.74, local_pos: [0, 0, 0.02], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 0 base flange + ceramic pedestal (mesh) + collision
    { geom_id: 1, name: 'panda.link0_flange', body_id: 2, body_name: 'panda.link0', geom_type: 'cylinder', size: [0.095, 0.018, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0.018], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 2, name: 'panda.link0_visual', body_id: 2, body_name: 'panda.link0', geom_type: 'mesh', size: [0, 0, 0], mesh_id: 0, group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0, 0, 0.095], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 3, name: 'panda.link0_col', body_id: 2, body_name: 'panda.link0', geom_type: 'capsule', size: [0.088, 0.065, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.095], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 1 rotating turret + dark joint collar
    { geom_id: 4, name: 'panda.link1_collar', body_id: 3, body_name: 'panda.link1', geom_type: 'cylinder', size: [0.068, 0.022, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0.0], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 5, name: 'panda.link1_body', body_id: 3, body_name: 'panda.link1', geom_type: 'capsule', size: [0.062, 0.055, 0], group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0, 0, 0.075], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 6, name: 'panda.link1_col', body_id: 3, body_name: 'panda.link1', geom_type: 'capsule', size: [0.068, 0.06, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.075], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 2 shoulder joint + upper arm
    { geom_id: 7, name: 'panda.link2_joint', body_id: 4, body_name: 'panda.link2', geom_type: 'cylinder', size: [0.064, 0.058, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0], local_quat_wxyz: [0.7071068, 0.7071068, 0, 0] },
    { geom_id: 8, name: 'panda.link2_arm', body_id: 4, body_name: 'panda.link2', geom_type: 'mesh', size: [0, 0, 0], mesh_id: 1, group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0, 0, 0.155], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 9, name: 'panda.link2_col', body_id: 4, body_name: 'panda.link2', geom_type: 'capsule', size: [0.065, 0.14, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.155], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 3 elbow collar + offset bracket
    { geom_id: 10, name: 'panda.link3_collar', body_id: 5, body_name: 'panda.link3', geom_type: 'cylinder', size: [0.056, 0.02, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 11, name: 'panda.link3_offset', body_id: 5, body_name: 'panda.link3', geom_type: 'box', size: [0.052, 0.046, 0.038], group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0.04, 0, 0.035], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 4 elbow pivot + forearm
    { geom_id: 12, name: 'panda.link4_joint', body_id: 6, body_name: 'panda.link4', geom_type: 'cylinder', size: [0.054, 0.052, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0], local_quat_wxyz: [0.7071068, 0.7071068, 0, 0] },
    { geom_id: 13, name: 'panda.link4_forearm', body_id: 6, body_name: 'panda.link4', geom_type: 'mesh', size: [0, 0, 0], mesh_id: 2, group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [-0.04, 0, 0.16], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 14, name: 'panda.link4_col', body_id: 6, body_name: 'panda.link4', geom_type: 'capsule', size: [0.056, 0.15, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [-0.04, 0, 0.16], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 5 wrist roll collar
    { geom_id: 15, name: 'panda.link5_collar', body_id: 7, body_name: 'panda.link5', geom_type: 'cylinder', size: [0.046, 0.022, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 16, name: 'panda.link5_tube', body_id: 7, body_name: 'panda.link5', geom_type: 'capsule', size: [0.042, 0.035, 0], group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0, 0, 0.04], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 6 wrist pitch
    { geom_id: 17, name: 'panda.link6_joint', body_id: 8, body_name: 'panda.link6', geom_type: 'cylinder', size: [0.044, 0.046, 0], group: 2, is_visual: true, is_collision: false, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0], local_quat_wxyz: [0.7071068, 0.7071068, 0, 0] },
    { geom_id: 18, name: 'panda.link6_housing', body_id: 8, body_name: 'panda.link6', geom_type: 'box', size: [0.048, 0.036, 0.034], group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0.045, 0, 0.01], local_quat_wxyz: [1, 0, 0, 0] },
    // Link 7 tool flange (CNC aluminum)
    { geom_id: 19, name: 'panda.link7_flange', body_id: 9, body_name: 'panda.link7', geom_type: 'cylinder', size: [0.038, 0.028, 0], group: 2, is_visual: true, is_collision: false, rgba: cncAluminum, metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0.048], local_quat_wxyz: [1, 0, 0, 0] },
    // Hand base
    { geom_id: 20, name: 'panda.hand_body', body_id: 10, body_name: 'panda.hand', geom_type: 'box', size: [0.024, 0.092, 0.026], group: 2, is_visual: true, is_collision: false, rgba: ceramicWhite, metallic: 0.04, roughness: 0.25, local_pos: [0, 0, 0.024], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 21, name: 'panda.hand_col', body_id: 10, body_name: 'panda.hand', geom_type: 'box', size: [0.028, 0.096, 0.03], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.024], local_quat_wxyz: [1, 0, 0, 0] },
    // Left & right fingers (CNC aluminum + dark pad)
    { geom_id: 22, name: 'panda.left_finger_geom', body_id: 11, body_name: 'panda.left_finger', geom_type: 'box', size: [0.011, 0.009, 0.032], group: 2, is_visual: true, is_collision: true, rgba: cncAluminum, metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0.026], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 23, name: 'panda.right_finger_geom', body_id: 12, body_name: 'panda.right_finger', geom_type: 'box', size: [0.011, 0.009, 0.032], group: 2, is_visual: true, is_collision: true, rgba: cncAluminum, metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0.026], local_quat_wxyz: [1, 0, 0, 0] },
    // Interactive target ceramic mug (resting flush on table top z = 0.04, half-height = 0.055 -> center z = 0.095)
    { geom_id: 24, name: 'ceramic_mug_body', body_id: 13, body_name: 'ceramic_mug', geom_type: 'cylinder', size: [0.042, 0.055, 0], group: 0, is_visual: true, is_collision: true, rgba: mugTeal, metallic: 0.04, roughness: 0.48, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
    // Interactive obstacle block (half-height = 0.04 -> center z = 0.08)
    { geom_id: 25, name: 'obstacle_block_geom', body_id: 14, body_name: 'obstacle_block', geom_type: 'box', size: [0.044, 0.044, 0.04], group: 0, is_visual: true, is_collision: true, rgba: blockAmber, metallic: 0.04, roughness: 0.50, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
  ];

  const joints: SceneJointNode[] = [
    { joint_id: 0, name: 'panda_joint1', body_id: 3, body_name: 'panda.link1', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-2.8973, 2.8973], home_qpos: 0.0, actuator_id: 0, ctrl_range: [-2.8973, 2.8973] },
    { joint_id: 1, name: 'panda_joint2', body_id: 4, body_name: 'panda.link2', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-1.7628, 1.7628], home_qpos: -0.45, actuator_id: 1, ctrl_range: [-1.7628, 1.7628] },
    { joint_id: 2, name: 'panda_joint3', body_id: 5, body_name: 'panda.link3', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-2.8973, 2.8973], home_qpos: 0.0, actuator_id: 2, ctrl_range: [-2.8973, 2.8973] },
    { joint_id: 3, name: 'panda_joint4', body_id: 6, body_name: 'panda.link4', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-3.0718, -0.0698], home_qpos: -1.65, actuator_id: 3, ctrl_range: [-3.0718, -0.0698] },
    { joint_id: 4, name: 'panda_joint5', body_id: 7, body_name: 'panda.link5', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-2.8973, 2.8973], home_qpos: 0.0, actuator_id: 4, ctrl_range: [-2.8973, 2.8973] },
    { joint_id: 5, name: 'panda_joint6', body_id: 8, body_name: 'panda.link6', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-0.0175, 3.7525], home_qpos: 1.57, actuator_id: 5, ctrl_range: [-0.0175, 3.7525] },
    { joint_id: 6, name: 'panda_joint7', body_id: 9, body_name: 'panda.link7', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-2.8973, 2.8973], home_qpos: 0.7854, actuator_id: 6, ctrl_range: [-2.8973, 2.8973] },
    { joint_id: 7, name: 'finger_joint1', body_id: 11, body_name: 'panda.left_finger', joint_type: 'slide', axis: [0, 1, 0], limited: true, range: [0.0, 0.04], home_qpos: 0.032, actuator_id: 7, ctrl_range: [0.0, 0.04] },
    { joint_id: 8, name: 'finger_joint2', body_id: 12, body_name: 'panda.right_finger', joint_type: 'slide', axis: [0, -1, 0], limited: true, range: [0.0, 0.04], home_qpos: 0.032, actuator_id: 8, ctrl_range: [0.0, 0.04] },
  ];

  const actuators: SceneActuatorNode[] = joints.map((j, idx) => ({
    actuator_id: idx,
    name: `panda.actuator${idx + 1}`,
    joint_id: j.joint_id,
    joint_name: j.name,
    ctrl_limited: true,
    ctrl_range: j.range,
    force_limited: true,
    force_range: idx < 4 ? [-87, 87] : idx < 7 ? [-12, 12] : [-20, 20],
    home_ctrl: j.home_qpos,
  }));

  const cameras: SceneCameraNode[] = [
    { camera_id: 0, name: 'cam_wrist', body_id: 10, body_name: 'panda.hand', fovy_deg: 65, res: [224, 224], near: 0.03, far: 1.5, local_pos: [0.045, 0, 0.015], local_quat_wxyz: [0, 1, 0, 0] },
    { camera_id: 1, name: 'cam_third_person', body_id: 0, body_name: 'world', fovy_deg: 45, res: [320, 240], near: 0.05, far: 5.0, local_pos: [0.9, -0.8, 0.8], local_quat_wxyz: [1, 0, 0, 0] },
  ];

  const sites: SceneSiteNode[] = [
    { site_id: 0, name: 'panda_hand_tcp', body_id: 10, body_name: 'panda.hand', local_pos: [0, 0, 0.1034], local_quat_wxyz: [1, 0, 0, 0], is_ee: true },
    { site_id: 1, name: 'panda_base_mount', body_id: 2, body_name: 'panda.link0', local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0], is_ee: false },
  ];

  return {
    schema_ver: '0.4.0',
    scene_id: 'franka_panda',
    scene_name: 'Franka Emika Panda (7-DoF)',
    scene_graph_hash: 'sha256:franka_panda_v02_fixture_0001',
    coordinate_frame: 'mujoco_z_up',
    quat_order: 'wxyz',
    bounds: {
      min: [-0.50, -0.42, 0.0],
      max: [0.66, 0.42, 1.05],
      center: [0.08, 0.0, 0.46],
      radius: 0.82,
    },
    meshes,
    bodies,
    geoms,
    joints,
    actuators,
    cameras,
    sites,
  };
}

/**
 * High-fidelity v0.2 SO-ARM100 (6-DoF) SceneGraph Fixture.
 */
export function buildSoArm100SceneGraph(): SceneGraphPayload {
  const meshes: SceneMeshAsset[] = [
    buildProceduralBeveledMesh(0, 'so100.base_turret', 'b2e0020000000001', 0.068, 0.056, 0.08, 20),
  ];

  const pa12Orange: [number, number, number, number] = [0.92, 0.48, 0.12, 1.0];
  const servoDark: [number, number, number, number] = [0.14, 0.16, 0.20, 1.0];
  const aluSilver: [number, number, number, number] = [0.62, 0.65, 0.70, 1.0];
  const tableWood: [number, number, number, number] = [0.20, 0.23, 0.29, 1.0];

  const bodies: SceneBodyNode[] = [
    { body_id: 0, parent_id: -1, name: 'world', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0, 0, 0], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 1, parent_id: 0, name: 'desk_surface', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0.08, 0, 0], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 2, parent_id: 0, name: 'so100.base', mass_kg: 0.55, is_dynamic: false, is_robot_link: true, initial_pos: [-0.22, 0, 0.03], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 3, parent_id: 2, name: 'so100.shoulder_pan', mass_kg: 0.24, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0, 0.085], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 4, parent_id: 3, name: 'so100.upper_arm', mass_kg: 0.28, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0, 0.055], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 5, parent_id: 4, name: 'so100.forearm', mass_kg: 0.22, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0, 0.20], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 6, parent_id: 5, name: 'so100.wrist_pitch', mass_kg: 0.14, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0, 0.18], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 7, parent_id: 6, name: 'so100.wrist_roll', mass_kg: 0.10, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0, 0.06], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 8, parent_id: 7, name: 'so100.gripper_jaw', mass_kg: 0.05, is_dynamic: false, is_robot_link: true, initial_pos: [0, 0.014, 0.05], initial_quat_wxyz: [1, 0, 0, 0] },
    { body_id: 9, parent_id: 0, name: 'ceramic_mug', mass_kg: 0.22, is_dynamic: true, is_robot_link: false, initial_pos: [0.18, 0.02, 0.075], initial_quat_wxyz: [1, 0, 0, 0] },
  ];

  const geoms: SceneGeomNode[] = [
    { geom_id: 0, name: 'desk_slab', body_id: 1, body_name: 'desk_surface', geom_type: 'box', size: [0.46, 0.34, 0.015], group: 0, is_visual: true, is_collision: true, rgba: tableWood, metallic: 0.02, roughness: 0.74, local_pos: [0, 0, 0.015], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 1, name: 'so100.base_mesh', body_id: 2, body_name: 'so100.base', geom_type: 'mesh', size: [0, 0, 0], mesh_id: 0, group: 2, is_visual: true, is_collision: false, rgba: servoDark, metallic: 0.65, roughness: 0.36, local_pos: [0, 0, 0.04], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 2, name: 'so100.base_col', body_id: 2, body_name: 'so100.base', geom_type: 'cylinder', size: [0.068, 0.04, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.04], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 3, name: 'so100.shoulder_servo', body_id: 3, body_name: 'so100.shoulder_pan', geom_type: 'box', size: [0.036, 0.032, 0.030], group: 2, is_visual: true, is_collision: false, rgba: pa12Orange, metallic: 0.04, roughness: 0.50, local_pos: [0, 0, 0.022], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 4, name: 'so100.upper_arm_vis', body_id: 4, body_name: 'so100.upper_arm', geom_type: 'capsule', size: [0.024, 0.092, 0], group: 2, is_visual: true, is_collision: false, rgba: pa12Orange, metallic: 0.04, roughness: 0.50, local_pos: [0, 0, 0.10], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 5, name: 'so100.upper_arm_col', body_id: 4, body_name: 'so100.upper_arm', geom_type: 'capsule', size: [0.028, 0.095, 0], group: 3, is_visual: false, is_collision: true, rgba: [0.02, 0.71, 0.83, 0.3], metallic: 0.1, roughness: 0.5, local_pos: [0, 0, 0.10], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 6, name: 'so100.elbow_servo', body_id: 5, body_name: 'so100.forearm', geom_type: 'cylinder', size: [0.028, 0.028, 0], group: 2, is_visual: true, is_collision: false, rgba: servoDark, metallic: 0.65, roughness: 0.35, local_pos: [0, 0, 0], local_quat_wxyz: [0.7071068, 0.7071068, 0, 0] },
    { geom_id: 7, name: 'so100.forearm_vis', body_id: 5, body_name: 'so100.forearm', geom_type: 'capsule', size: [0.020, 0.082, 0], group: 2, is_visual: true, is_collision: false, rgba: aluSilver, metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0.09], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 8, name: 'so100.wrist_pitch_vis', body_id: 6, body_name: 'so100.wrist_pitch', geom_type: 'box', size: [0.022, 0.024, 0.032], group: 2, is_visual: true, is_collision: false, rgba: pa12Orange, metallic: 0.04, roughness: 0.50, local_pos: [0, 0, 0.03], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 9, name: 'so100.wrist_roll_vis', body_id: 7, body_name: 'so100.wrist_roll', geom_type: 'cylinder', size: [0.022, 0.024, 0], group: 2, is_visual: true, is_collision: false, rgba: servoDark, metallic: 0.68, roughness: 0.34, local_pos: [0, 0, 0.024], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 10, name: 'so100.fixed_jaw', body_id: 7, body_name: 'so100.wrist_roll', geom_type: 'box', size: [0.008, 0.006, 0.032], group: 2, is_visual: true, is_collision: true, rgba: aluSilver, metallic: 0.84, roughness: 0.26, local_pos: [0, -0.016, 0.072], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 11, name: 'so100.moving_jaw', body_id: 8, body_name: 'so100.gripper_jaw', geom_type: 'box', size: [0.008, 0.006, 0.032], group: 2, is_visual: true, is_collision: true, rgba: pa12Orange, metallic: 0.04, roughness: 0.50, local_pos: [0, 0.004, 0.022], local_quat_wxyz: [1, 0, 0, 0] },
    { geom_id: 12, name: 'ceramic_mug_vis', body_id: 9, body_name: 'ceramic_mug', geom_type: 'cylinder', size: [0.035, 0.045, 0], group: 0, is_visual: true, is_collision: true, rgba: [0.16, 0.65, 0.78, 1.0], metallic: 0.04, roughness: 0.48, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
  ];

  const joints: SceneJointNode[] = [
    { joint_id: 0, name: 'shoulder_pan', body_id: 3, body_name: 'so100.shoulder_pan', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-2.2, 2.2], home_qpos: 0.0, actuator_id: 0, ctrl_range: [-2.2, 2.2] },
    { joint_id: 1, name: 'shoulder_lift', body_id: 4, body_name: 'so100.upper_arm', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-1.57, 1.57], home_qpos: 0.52, actuator_id: 1, ctrl_range: [-1.57, 1.57] },
    { joint_id: 2, name: 'elbow_flex', body_id: 5, body_name: 'so100.forearm', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-2.1, 2.1], home_qpos: 1.15, actuator_id: 2, ctrl_range: [-2.1, 2.1] },
    { joint_id: 3, name: 'wrist_flex', body_id: 6, body_name: 'so100.wrist_pitch', joint_type: 'hinge', axis: [0, 1, 0], limited: true, range: [-1.8, 1.8], home_qpos: 0.78, actuator_id: 3, ctrl_range: [-1.8, 1.8] },
    { joint_id: 4, name: 'wrist_roll', body_id: 7, body_name: 'so100.wrist_roll', joint_type: 'hinge', axis: [0, 0, 1], limited: true, range: [-3.14, 3.14], home_qpos: 0.0, actuator_id: 4, ctrl_range: [-3.14, 3.14] },
    { joint_id: 5, name: 'gripper', body_id: 8, body_name: 'so100.gripper_jaw', joint_type: 'hinge', axis: [1, 0, 0], limited: true, range: [-0.2, 1.1], home_qpos: 0.45, actuator_id: 5, ctrl_range: [-0.2, 1.1] },
  ];

  const actuators: SceneActuatorNode[] = joints.map((j, idx) => ({
    actuator_id: idx,
    name: `so100.act_${j.name}`,
    joint_id: j.joint_id,
    joint_name: j.name,
    ctrl_limited: true,
    ctrl_range: j.range,
    force_limited: true,
    force_range: [-12, 12],
    home_ctrl: j.home_qpos,
  }));

  return {
    schema_ver: '0.4.0',
    scene_id: 'so_arm100',
    scene_name: 'SO-ARM100 (6-DoF)',
    scene_graph_hash: 'sha256:so_arm100_v02_fixture_0001',
    coordinate_frame: 'mujoco_z_up',
    quat_order: 'wxyz',
    bounds: {
      min: [-0.42, -0.35, 0.0],
      max: [0.54, 0.35, 0.65],
      center: [0.06, 0.0, 0.28],
      radius: 0.56,
    },
    meshes,
    bodies,
    geoms,
    joints,
    actuators,
    cameras: [
      { camera_id: 0, name: 'cam_wrist', body_id: 7, body_name: 'so100.wrist_roll', fovy_deg: 65, res: [224, 224], near: 0.03, far: 1.5, local_pos: [0.03, 0, 0.02], local_quat_wxyz: [0, 1, 0, 0] },
    ],
    sites: [
      { site_id: 0, name: 'so100_gripper_tip', body_id: 7, body_name: 'so100.wrist_roll', local_pos: [0, 0, 0.092], local_quat_wxyz: [1, 0, 0, 0], is_ee: true },
    ],
  };
}

/**
 * 0-DoF Precision CAD Assembly (ISO-9409 Flange + Aluminum L-Bracket).
 */
export function buildIso9409FlangeSceneGraph(): SceneGraphPayload {
  const meshes: SceneMeshAsset[] = [
    buildProceduralFlangeMesh(0, 'iso9409.flange_body', 'c3d0030000000001'),
  ];
  const cncAluminum: [number, number, number, number] = [0.68, 0.71, 0.76, 1.0];
  const anodizedBlack: [number, number, number, number] = [0.16, 0.18, 0.22, 1.0];

  return {
    schema_ver: '0.4.0',
    scene_id: 'iso9409_flange',
    scene_name: 'ISO-9409 Flange CAD',
    scene_graph_hash: 'sha256:iso9409_flange_v02_fixture_0001',
    coordinate_frame: 'mujoco_z_up',
    quat_order: 'wxyz',
    bounds: {
      min: [-0.30, -0.30, 0.0],
      max: [0.30, 0.30, 0.32],
      center: [0.0, 0.0, 0.14],
      radius: 0.38,
    },
    meshes,
    bodies: [
      { body_id: 0, parent_id: -1, name: 'world', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0, 0, 0], initial_quat_wxyz: [1, 0, 0, 0] },
      { body_id: 1, parent_id: 0, name: 'iso9409_flange', mass_kg: 1.45, is_dynamic: true, is_robot_link: false, initial_pos: [0, 0, 0.018], initial_quat_wxyz: [1, 0, 0, 0] },
      { body_id: 2, parent_id: 0, name: 'calibration_pin', mass_kg: 0.35, is_dynamic: true, is_robot_link: false, initial_pos: [0.14, -0.08, 0.055], initial_quat_wxyz: [1, 0, 0, 0] },
    ],
    geoms: [
      { geom_id: 0, name: 'iso9409_flange_mesh', body_id: 1, body_name: 'iso9409_flange', geom_type: 'mesh', size: [0, 0, 0], mesh_id: 0, group: 0, is_visual: true, is_collision: true, rgba: cncAluminum, metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 1, name: 'iso9409_riser_rib', body_id: 1, body_name: 'iso9409_flange', geom_type: 'box', size: [0.022, 0.064, 0.065], group: 0, is_visual: true, is_collision: true, rgba: cncAluminum, metallic: 0.84, roughness: 0.26, local_pos: [-0.04, 0, 0.08], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 2, name: 'iso9409_collar', body_id: 1, body_name: 'iso9409_flange', geom_type: 'cylinder', size: [0.032, 0.018, 0], group: 0, is_visual: true, is_collision: true, rgba: anodizedBlack, metallic: 0.68, roughness: 0.34, local_pos: [0.03, 0, 0.036], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 3, name: 'calibration_pin_geom', body_id: 2, body_name: 'calibration_pin', geom_type: 'cylinder', size: [0.024, 0.055, 0], group: 0, is_visual: true, is_collision: true, rgba: [0.14, 0.64, 0.82, 1.0], metallic: 0.12, roughness: 0.45, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
    ],
    joints: [],
    actuators: [],
    cameras: [],
    sites: [
      { site_id: 0, name: 'flange_center_datum', body_id: 1, body_name: 'iso9409_flange', local_pos: [0, 0, 0.036], local_quat_wxyz: [1, 0, 0, 0], is_ee: false },
    ],
  };
}

/**
 * 0-DoF Physics Lab SceneGraph Fixture (Inclined Plane + Slider + Bumper).
 */
export function buildPhysicsLabSceneGraph(): SceneGraphPayload {
  const sinT = Math.sin(-0.4363 * 0.5);
  const cosT = Math.cos(-0.4363 * 0.5);
  return {
    schema_ver: '0.4.0',
    scene_id: 'physics_lab',
    scene_name: 'Physics Lab',
    scene_graph_hash: 'sha256:physics_lab_v02_fixture_0001',
    coordinate_frame: 'mujoco_z_up',
    quat_order: 'wxyz',
    bounds: {
      min: [-0.95, -0.45, 0.0],
      max: [0.95, 0.45, 0.65],
      center: [0.0, 0.0, 0.25],
      radius: 0.95,
    },
    meshes: [],
    bodies: [
      { body_id: 0, parent_id: -1, name: 'world', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0, 0, 0], initial_quat_wxyz: [1, 0, 0, 0] },
      { body_id: 1, parent_id: 0, name: 'ramp', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [-0.15, 0, 0.24], initial_quat_wxyz: [cosT, 0, sinT, 0] },
      { body_id: 2, parent_id: 0, name: 'slider_block', mass_kg: 2.0, is_dynamic: true, is_robot_link: false, initial_pos: [-0.42, 0, 0.45], initial_quat_wxyz: [cosT, 0, sinT, 0] },
      { body_id: 3, parent_id: 0, name: 'bumper_wall', mass_kg: 0, is_dynamic: false, is_robot_link: false, initial_pos: [0.68, 0, 0.14], initial_quat_wxyz: [1, 0, 0, 0] },
      { body_id: 4, parent_id: 0, name: 'probe_sphere', mass_kg: 0.8, is_dynamic: true, is_robot_link: false, initial_pos: [0.35, 0.16, 0.07], initial_quat_wxyz: [1, 0, 0, 0] },
    ],
    geoms: [
      { geom_id: 0, name: 'ramp_deck', body_id: 1, body_name: 'ramp', geom_type: 'box', size: [0.65, 0.28, 0.025], group: 0, is_visual: true, is_collision: true, rgba: [0.22, 0.26, 0.34, 1.0], metallic: 0.1, roughness: 0.72, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 1, name: 'slider_block_geom', body_id: 2, body_name: 'slider_block', geom_type: 'box', size: [0.09, 0.08, 0.06], group: 0, is_visual: true, is_collision: true, rgba: [0.12, 0.68, 0.80, 1.0], metallic: 0.04, roughness: 0.48, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 2, name: 'bumper_wall_geom', body_id: 3, body_name: 'bumper_wall', geom_type: 'box', size: [0.04, 0.28, 0.14], group: 0, is_visual: true, is_collision: true, rgba: [0.65, 0.68, 0.73, 1.0], metallic: 0.84, roughness: 0.26, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
      { geom_id: 3, name: 'probe_sphere_geom', body_id: 4, body_name: 'probe_sphere', geom_type: 'sphere', size: [0.07, 0, 0], group: 0, is_visual: true, is_collision: true, rgba: [0.88, 0.56, 0.14, 1.0], metallic: 0.04, roughness: 0.46, local_pos: [0, 0, 0], local_quat_wxyz: [1, 0, 0, 0] },
    ],
    joints: [],
    actuators: [],
    cameras: [],
    sites: [],
  };
}

const FIXTURE_CACHE = new Map<string, SceneGraphPayload>();

export function getOfflineSceneGraphForPreset(presetId: string): SceneGraphPayload {
  const key = presetId.trim().toLowerCase();
  const normalized =
    key === 'so_arm100' || key === 'so100_urdf'
      ? 'so_arm100'
      : key === 'iso9409_flange' || key === 'iso_flange_cad' || key === 'scene_b_bracket_drop'
        ? 'iso9409_flange'
        : key === 'physics_lab' || key === 'physics_ramp' || key === 'scene_a_inclined_plane'
          ? 'physics_lab'
          : 'franka_panda';

  const cached = FIXTURE_CACHE.get(normalized);
  if (cached) return cached;

  const built =
    normalized === 'so_arm100'
      ? buildSoArm100SceneGraph()
      : normalized === 'iso9409_flange'
        ? buildIso9409FlangeSceneGraph()
        : normalized === 'physics_lab'
          ? buildPhysicsLabSceneGraph()
          : buildFrankaPandaSceneGraph();
  FIXTURE_CACHE.set(normalized, built);
  return built;
}

/* =========================================================
 * MUJOCO Z-UP FORWARD KINEMATICS FOR OFFLINE SCENE GRAPHS
 * ========================================================= */

function quatMulWxyz(a: QuatWxyz, b: QuatWxyz): QuatWxyz {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

function quatNormalizeWxyz(q: QuatWxyz): QuatWxyz {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (!Number.isFinite(n) || n < 1e-8) return [1, 0, 0, 0];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

function quatFromAxisAngleWxyz(axis: Vec3, angleRad: number): QuatWxyz {
  const len = Math.hypot(axis[0], axis[1], axis[2]);
  if (!Number.isFinite(len) || len < 1e-8 || !Number.isFinite(angleRad)) {
    return [1, 0, 0, 0];
  }
  const half = angleRad * 0.5;
  const s = Math.sin(half) / len;
  return [Math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s];
}

function rotateVecByQuatWxyz(v: Vec3, q: QuatWxyz): Vec3 {
  const [w, x, y, z] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (y * vz - z * vy);
  const ty = 2 * (z * vx - x * vz);
  const tz = 2 * (x * vy - y * vx);
  return [
    vx + w * tx + (y * tz - z * ty),
    vy + w * ty + (z * tx - x * tz),
    vz + w * tz + (x * ty - y * tx),
  ];
}

/**
 * Evaluates MuJoCo Z-up forward kinematics for any SceneGraphPayload given scalar joint
 * targets (`jointName -> qpos`), returning a flat `Float32Array` of `nbody * 7` values
 * (`[px, py, pz, qw, qx, qy, qz]` per body_id) suitable for `SceneGraphRenderer.applyBodyPosesF32()`.
 */
export function evaluateSceneGraphFK(
  graph: SceneGraphPayload,
  jointValues: Readonly<Record<string, number>> = {},
  bodyOverrides?: ReadonlyMap<string, { pos: Vec3; quatWxyz?: QuatWxyz }>
): Float32Array {
  let maxBodyId = 0;
  for (const b of graph.bodies) {
    if (b.body_id > maxBodyId) maxBodyId = b.body_id;
  }
  const nbody = maxBodyId + 1;
  const out = new Float32Array(nbody * 7);
  // Default identity pose
  for (let bid = 0; bid < nbody; bid++) {
    out[bid * 7 + 3] = 1;
  }

  const jointsByBody = new Map<number, SceneJointNode[]>();
  for (const j of graph.joints) {
    const arr = jointsByBody.get(j.body_id) ?? [];
    arr.push(j);
    jointsByBody.set(j.body_id, arr);
  }

  const worldPos = new Map<number, Vec3>();
  const worldQuat = new Map<number, QuatWxyz>();
  worldPos.set(0, [0, 0, 0]);
  worldQuat.set(0, [1, 0, 0, 0]);

  const sortedBodies = [...graph.bodies].sort((a, b) => a.body_id - b.body_id);
  for (const b of sortedBodies) {
    if (b.body_id === 0) continue;

    const override = bodyOverrides?.get(b.name);
    if (override) {
      const q = quatNormalizeWxyz(override.quatWxyz ?? b.initial_quat_wxyz);
      worldPos.set(b.body_id, override.pos);
      worldQuat.set(b.body_id, q);
      const off = b.body_id * 7;
      out[off] = override.pos[0];
      out[off + 1] = override.pos[1];
      out[off + 2] = override.pos[2];
      out[off + 3] = q[0];
      out[off + 4] = q[1];
      out[off + 5] = q[2];
      out[off + 6] = q[3];
      continue;
    }

    const pPos = worldPos.get(b.parent_id) ?? [0, 0, 0];
    const pQuat = worldQuat.get(b.parent_id) ?? [1, 0, 0, 0];

    let localPos: Vec3 = [b.initial_pos[0], b.initial_pos[1], b.initial_pos[2]];
    let localQuat: QuatWxyz = quatNormalizeWxyz(b.initial_quat_wxyz);

    const bodyJoints = jointsByBody.get(b.body_id);
    if (bodyJoints) {
      for (const j of bodyJoints) {
        const rawVal = jointValues[j.name] ?? j.home_qpos;
        const val = Number.isFinite(rawVal) ? rawVal : j.home_qpos;
        if (j.joint_type === 'hinge') {
          const jQuat = quatFromAxisAngleWxyz(j.axis, val);
          localQuat = quatNormalizeWxyz(quatMulWxyz(localQuat, jQuat));
        } else if (j.joint_type === 'slide') {
          const len = Math.hypot(j.axis[0], j.axis[1], j.axis[2]) || 1;
          const slideOffset: Vec3 = [
            (j.axis[0] / len) * val,
            (j.axis[1] / len) * val,
            (j.axis[2] / len) * val,
          ];
          const rotatedSlide = rotateVecByQuatWxyz(slideOffset, localQuat);
          localPos = [
            localPos[0] + rotatedSlide[0],
            localPos[1] + rotatedSlide[1],
            localPos[2] + rotatedSlide[2],
          ];
        }
      }
    }

    const rotOffset = rotateVecByQuatWxyz(localPos, pQuat);
    const wPos: Vec3 = [
      pPos[0] + rotOffset[0],
      pPos[1] + rotOffset[1],
      pPos[2] + rotOffset[2],
    ];
    const wQuat = quatNormalizeWxyz(quatMulWxyz(pQuat, localQuat));

    worldPos.set(b.body_id, wPos);
    worldQuat.set(b.body_id, wQuat);

    const off = b.body_id * 7;
    out[off] = wPos[0];
    out[off + 1] = wPos[1];
    out[off + 2] = wPos[2];
    out[off + 3] = wQuat[0];
    out[off + 4] = wQuat[1];
    out[off + 5] = wQuat[2];
    out[off + 6] = wQuat[3];
  }

  return out;
}
