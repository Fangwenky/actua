import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import {
  ActuaApiClient,
  BUILTIN_MODEL_PRESETS,
  deriveHttpBaseFromWsUrl,
  validateModelUploadFiles,
} from '../src/protocol/apiClient';
import {
  buildFrankaPandaSceneGraph,
  buildIso9409FlangeSceneGraph,
  buildSoArm100SceneGraph,
  evaluateSceneGraphFK,
} from '../src/protocol/sceneGraphFixtures';
import {
  SceneGeomNode,
  SceneGraphPayload,
  buildResetHomeCmd,
  buildSetJointTargetsCmd,
  decodeFloat32ArrayBase64,
  decodeServerMessage,
  decodeUint32ArrayBase64,
  encodeFloat32ArrayBase64,
  encodeUint32ArrayBase64,
  validateSceneGraphPayload,
} from '../src/protocol/types';
import { ActuaWsClient, WebSocketLike } from '../src/protocol/wsClient';
import {
  SceneGraphRenderer,
  buildGeomBufferGeometry,
  buildMeshBufferGeometry,
  classifyPbrMaterial,
} from '../src/viewport/sceneGraphRenderer';

class MockSocket implements WebSocketLike {
  readyState = 0;
  onopen: ((ev: unknown) => void) | null = null;
  onclose: ((ev: unknown) => void) | null = null;
  onerror: ((ev: unknown) => void) | null = null;
  onmessage: ((ev: { data: unknown }) => void) | null = null;
  sent: string[] = [];

  open(): void {
    this.readyState = 1;
    this.onopen?.({});
  }

  receive(payload: unknown): void {
    this.onmessage?.({ data: typeof payload === 'string' ? payload : JSON.stringify(payload) });
  }

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
    this.readyState = 3;
    this.onclose?.({});
  }
}

describe('v0.2 Binary Base64 LE Codecs & SceneGraph Validation', () => {
  it('round-trips little-endian Float32Array and Uint32Array base64 buffers and rejects misaligned or non-finite data', () => {
    const f32 = [1.25, -3.5, 0.0, 42.125];
    const f32B64 = encodeFloat32ArrayBase64(f32);
    const decodedF32 = decodeFloat32ArrayBase64(f32B64, 4);
    expect(decodedF32).not.toBeNull();
    expect(Array.from(decodedF32!)).toEqual(f32);

    const u32 = [0, 1, 2, 1024, 65535];
    const u32B64 = encodeUint32ArrayBase64(u32);
    const decodedU32 = decodeUint32ArrayBase64(u32B64, 5);
    expect(decodedU32).not.toBeNull();
    expect(Array.from(decodedU32!)).toEqual(u32);

    // Length mismatch rejected
    expect(decodeFloat32ArrayBase64(f32B64, 3)).toBeNull();
    expect(decodeUint32ArrayBase64(u32B64, 2)).toBeNull();

    // Non-4-byte aligned payload (2 bytes -> 'AAA=') rejected
    expect(decodeFloat32ArrayBase64('AAA=')).toBeNull();
    expect(decodeUint32ArrayBase64('AAA=')).toBeNull();

    // Non-finite Float32 (NaN / Infinity) rejected
    const nanB64 = encodeFloat32ArrayBase64([1.0, Number.NaN, 2.0]);
    const infB64 = encodeFloat32ArrayBase64([1.0, Number.POSITIVE_INFINITY]);
    expect(decodeFloat32ArrayBase64(nanB64)).toBeNull();
    expect(decodeFloat32ArrayBase64(infB64)).toBeNull();

    // Invalid base64 characters rejected
    expect(decodeFloat32ArrayBase64('not!valid@b64')).toBeNull();
  });

  it('validates Franka Panda, SO-ARM100, and ISO-9409 SceneGraph fixtures strictly against §1.4 schema', () => {
    const franka = buildFrankaPandaSceneGraph();
    const so100 = buildSoArm100SceneGraph();
    const flange = buildIso9409FlangeSceneGraph();

    expect(validateSceneGraphPayload(franka)).not.toBeNull();
    expect(validateSceneGraphPayload(so100)).not.toBeNull();
    expect(validateSceneGraphPayload(flange)).not.toBeNull();

    expect(franka.joints).toHaveLength(9);
    expect(so100.joints).toHaveLength(6);
    expect(flange.joints).toHaveLength(0);

    // Reject wrong coordinate_frame or quat_order
    expect(validateSceneGraphPayload({ ...franka, coordinate_frame: 'three_y_up' })).toBeNull();
    expect(validateSceneGraphPayload({ ...franka, quat_order: 'xyzw' })).toBeNull();
  });
});

describe('v0.2 Universal SceneGraphRenderer (7 Primitives, Z-up Root, PBR Classifier & Zero-Leak Dispose)', () => {
  it('supports all 7 MuJoCo geom primitives and rotates ONLY cylinder/capsule +90deg around X to align with MuJoCo local Z', () => {
    const triMeshAsset = {
      mesh_id: 7,
      name: 'tri',
      sha256: 'deadbeef00000001',
      vertex_count: 3,
      triangle_count: 1,
      positions_f32_b64: encodeFloat32ArrayBase64([0, 0, 0, 1, 0, 0, 0, 1, 0]),
      normals_f32_b64: encodeFloat32ArrayBase64([0, 0, 1, 0, 0, 1, 0, 0, 1]),
      indices_u32_b64: encodeUint32ArrayBase64([0, 1, 2]),
    };
    const meshGeo = buildMeshBufferGeometry(triMeshAsset);
    expect(meshGeo).not.toBeNull();
    const meshCache = new Map<number, THREE.BufferGeometry>([[7, meshGeo!]]);

    // Out-of-bounds mesh vertex index rejected
    expect(
      buildMeshBufferGeometry({
        ...triMeshAsset,
        indices_u32_b64: encodeUint32ArrayBase64([0, 1, 99]),
      })
    ).toBeNull();

    const makeGeom = (geom_type: SceneGeomNode['geom_type'], size: [number, number, number]): SceneGeomNode => ({
      geom_id: 0,
      name: `g_${geom_type}`,
      body_id: 1,
      body_name: 'b1',
      geom_type,
      size,
      mesh_id: geom_type === 'mesh' ? 7 : null,
      group: 0,
      is_visual: true,
      is_collision: true,
      rgba: [0.5, 0.5, 0.5, 1.0],
      metallic: 0.2,
      roughness: 0.5,
      local_pos: [0, 0, 0],
      local_quat_wxyz: [1, 0, 0, 0],
    });

    const prims: Array<[SceneGeomNode['geom_type'], [number, number, number]]> = [
      ['plane', [0, 0, 0.1]],
      ['sphere', [0.1, 0, 0]],
      ['capsule', [0.05, 0.2, 0]],
      ['cylinder', [0.05, 0.25, 0]],
      ['box', [0.1, 0.2, 0.3]],
      ['ellipsoid', [0.1, 0.2, 0.3]],
      ['mesh', [0, 0, 0]],
    ];

    for (const [kind, size] of prims) {
      const built = buildGeomBufferGeometry(makeGeom(kind, size), meshCache, 1.0);
      expect(built).not.toBeNull();
      built!.geometry.computeBoundingBox();
      const bb = built!.geometry.boundingBox!;
      if (kind === 'cylinder') {
        // Height 2 * 0.25 = 0.5 along Z axis after static rotateX(+PI/2)
        expect(bb.max.z - bb.min.z).toBeCloseTo(0.5, 3);
        expect(bb.max.x - bb.min.x).toBeCloseTo(0.1, 3);
      } else if (kind === 'capsule') {
        // Total Z length = 2*half_len + 2*radius = 0.4 + 0.1 = 0.5 along Z axis
        expect(bb.max.z - bb.min.z).toBeCloseTo(0.5, 2);
        expect(bb.max.y - bb.min.y).toBeCloseTo(0.1, 2);
      } else if (kind === 'box') {
        expect(bb.max.x - bb.min.x).toBeCloseTo(0.2, 3);
        expect(bb.max.y - bb.min.y).toBeCloseTo(0.4, 3);
        expect(bb.max.z - bb.min.z).toBeCloseTo(0.6, 3);
      }
      if (!built!.shared) built!.geometry.dispose();
    }
    meshGeo!.dispose();
  });

  it('classifies industrial PBR materials (ceramic white clearcoat, anodized dark, CNC aluminum, matte PA12, workbench)', () => {
    const baseGeom: SceneGeomNode = {
      geom_id: 0,
      name: 'part',
      body_id: 1,
      body_name: 'link',
      geom_type: 'box',
      size: [0.1, 0.1, 0.1],
      group: 2,
      is_visual: true,
      is_collision: false,
      rgba: [0.95, 0.96, 0.98, 1.0],
      metallic: 0.15,
      roughness: 0.55,
      local_pos: [0, 0, 0],
      local_quat_wxyz: [1, 0, 0, 0],
    };

    const white = classifyPbrMaterial(baseGeom);
    expect(white.kind).toBe('ceramic_white');
    expect(white.material).toBeInstanceOf(THREE.MeshPhysicalMaterial);
    expect((white.material as THREE.MeshPhysicalMaterial).clearcoat).toBeCloseTo(0.68, 2);
    expect(white.material.transparent).toBe(false);
    expect(white.material.opacity).toBe(1.0);
    white.material.dispose();

    const dark = classifyPbrMaterial({ ...baseGeom, rgba: [0.05, 0.06, 0.08, 1.0] });
    expect(dark.kind).toBe('anodized_dark');
    expect(dark.material.metalness).toBeCloseTo(0.68, 2);
    expect(dark.material.roughness).toBeCloseTo(0.34, 2);
    dark.material.dispose();

    const alu = classifyPbrMaterial({ ...baseGeom, rgba: [0.62, 0.64, 0.68, 1.0] });
    expect(alu.kind).toBe('cnc_aluminum');
    expect(alu.material.metalness).toBeCloseTo(0.84, 2);
    alu.material.dispose();

    const polymer = classifyPbrMaterial({ ...baseGeom, rgba: [0.95, 0.45, 0.10, 1.0] });
    expect(polymer.kind).toBe('matte_polymer');
    expect(polymer.material.roughness).toBeCloseTo(0.50, 2);
    polymer.material.dispose();

    const table = classifyPbrMaterial({ ...baseGeom, name: 'workbench_table_top', body_name: 'table' });
    expect(table.kind).toBe('workbench_table');
    expect(table.material.roughness).toBeCloseTo(0.74, 2);
    table.material.dispose();
  });

  it('applies native MuJoCo Z-up body_poses_f32 directly under single sceneRoot (-PI/2), supports layers/isolation, deduplicates meshes, and disposes with zero leaks', () => {
    const graph = buildFrankaPandaSceneGraph();
    // Duplicate mesh sha256 to verify deduplication cache
    const dupGraph: SceneGraphPayload = {
      ...graph,
      meshes: [
        ...graph.meshes,
        { ...graph.meshes[0]!, mesh_id: 99, name: 'panda.link0_dup' },
      ],
    };

    const sceneRoot = new THREE.Group();
    sceneRoot.rotation.x = -Math.PI / 2;
    const renderer = new SceneGraphRenderer();
    sceneRoot.add(renderer.root);
    renderer.loadSceneGraph(dupGraph, false);

    // 4 unique sha256 hashes (mesh_id 99 shares sha256 with mesh_id 0)
    expect(renderer.getMeshCacheSize()).toBe(4);
    expect(renderer.getOwnedGeometryCount()).toBeGreaterThan(0);
    expect(renderer.getOwnedMaterialCount()).toBeGreaterThan(0);

    // Evaluate FK and apply native Z-up Float32Array poses
    const fkPoses = evaluateSceneGraphFK(dupGraph, { panda_joint1: 0.35, panda_joint2: -0.6 });
    expect(renderer.applyBodyPosesF32(fkPoses)).toBe(true);

    // Verify exact Z-up -> Y-up world transform via single sceneRoot (-PI/2):
    // MuJoCo (x, y, z) -> Three.js world (x, z, -y)
    const mugBody = renderer.getBodyGroupByName('ceramic_mug')!;
    expect(mugBody).not.toBeNull();
    const customPoses = new Float32Array(fkPoses);
    const mugId = 13;
    const off = mugId * 7;
    customPoses[off] = 0.3;     // px
    customPoses[off + 1] = 0.2; // py
    customPoses[off + 2] = 0.5; // pz
    // MuJoCo [w, x, y, z] = [cos(45°), 0, 0, sin(45°)]
    const c = Math.SQRT1_2;
    customPoses[off + 3] = c;
    customPoses[off + 4] = 0;
    customPoses[off + 5] = 0;
    customPoses[off + 6] = c;

    renderer.applyBodyPosesF32(customPoses);
    expect(mugBody.position.x).toBeCloseTo(0.3, 5);
    expect(mugBody.position.y).toBeCloseTo(0.2, 5);
    expect(mugBody.position.z).toBeCloseTo(0.5, 5);
    expect(mugBody.quaternion.w).toBeCloseTo(c, 5);
    expect(mugBody.quaternion.z).toBeCloseTo(c, 5);

    sceneRoot.updateMatrixWorld(true);
    const worldPos = new THREE.Vector3();
    mugBody.getWorldPosition(worldPos);
    expect(worldPos.x).toBeCloseTo(0.3, 4);
    expect(worldPos.y).toBeCloseTo(0.5, 4);  // Three.js Y == MuJoCo Z
    expect(worldPos.z).toBeCloseTo(-0.2, 4); // Three.js Z == -MuJoCo Y

    // Inverse worldToLocal round-trip recovers exact MuJoCo Z-up coordinates (< 1e-5 m error)
    const recoveredMj = sceneRoot.worldToLocal(worldPos.clone());
    expect(recoveredMj.x).toBeCloseTo(0.3, 5);
    expect(recoveredMj.y).toBeCloseTo(0.2, 5);
    expect(recoveredMj.z).toBeCloseTo(0.5, 5);

    // Visual / Collision / Wireframe / Joints layer toggles
    renderer.setVisibilityFlags({ visual: false, collision: true, wireframe: true, joints: true });
    expect(renderer.getVisibilityFlags()).toEqual({
      visual: false,
      collision: true,
      wireframe: true,
      joints: true,
    });

    // Subtree isolation (Alt+Click on panda.link5 hides ceramic_mug, keeps link5..fingers visible)
    expect(renderer.isolateBody(7)).toBe(7);
    expect(renderer.getBodyGroup(7)?.visible).toBe(true);
    expect(renderer.getBodyGroup(10)?.visible).toBe(true);
    expect(renderer.getBodyGroup(13)?.visible).toBe(false);
    // Toggling isolate on same body restores all
    expect(renderer.isolateBody(7)).toBeNull();
    expect(renderer.getBodyGroup(13)?.visible).toBe(true);

    // BoundingBox calculation
    const bb = renderer.computeModelBoundingBox(true);
    expect(bb.isEmpty()).toBe(false);

    // Zero-leak dispose
    renderer.dispose();
    expect(renderer.getOwnedGeometryCount()).toBe(0);
    expect(renderer.getOwnedMaterialCount()).toBe(0);
    expect(renderer.getMeshCacheSize()).toBe(0);
    expect(renderer.root.children).toHaveLength(0);
  });
});

describe('v0.2 WS 0.4.0 & HTTP API Client (SceneGraph Hash Cache, Hot Reload, Presets, Upload & Joint Commands)', () => {
  const validTelemetry = {
    contact_force_n: 2,
    speed_mps: 0.1,
    mechanical_energy_j: 1,
    kinetic_energy_j: 0.2,
    potential_energy_j: 0.8,
    stability_margin_pct: 98,
    tilt_deg: 0,
    grasp_progress_pct: 25,
    slip_detected: false,
  };

  it('triggers scene-graph fetch on WS 0.4.0 session_hello & scene_graph_invalidated and caches by hash in ActuaApiClient', async () => {
    const franka = buildFrankaPandaSceneGraph();
    const so100 = buildSoArm100SceneGraph();
    let fetchCount = 0;

    const api = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async (url) => {
        fetchCount += 1;
        if (url.includes('/api/scene-graph')) {
          const body = fetchCount === 1 ? franka : so100;
          return new Response(JSON.stringify(body), {
            status: 200,
            headers: { 'Content-Type': 'application/json' },
          });
        }
        return new Response(JSON.stringify({ presets: BUILTIN_MODEL_PRESETS }), { status: 200 });
      },
    });

    // First fetch hits network
    const first = await api.fetchSceneGraph('/api/scene-graph', franka.scene_graph_hash);
    expect(first?.fromCache).toBe(false);
    expect(first?.graph.scene_id).toBe('franka_panda');
    expect(fetchCount).toBe(1);

    // Same hash hits in-memory cache (0 additional network calls!)
    const second = await api.fetchSceneGraph('/api/scene-graph', franka.scene_graph_hash);
    expect(second?.fromCache).toBe(true);
    expect(fetchCount).toBe(1);

    // New hash (after scene_graph_invalidated) fetches fresh SceneGraph
    const third = await api.fetchSceneGraph('/api/scene-graph', so100.scene_graph_hash);
    expect(third?.fromCache).toBe(false);
    expect(third?.graph.scene_id).toBe('so_arm100');
    expect(fetchCount).toBe(2);

    // Wire up ActuaWsClient to verify session_hello + scene_graph_invalidated + hash mismatch
    let socket: MockSocket | null = null;
    const requested: Array<{ url: string; hash: string; reason: string }> = [];
    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockSocket();
        return socket;
      },
    });
    client.setListeners({
      onSceneGraphRequired: (meta) => requested.push(meta),
    });

    client.connect('ws://127.0.0.1:7310/ws/studio');
    socket!.open();

    socket!.receive({
      type: 'session_hello',
      protocol_ver: '0.4.0',
      session_id: 's4',
      scene_id: 'franka_panda',
      scene_name: 'Franka Emika Panda',
      authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      dt_ns: 2_000_000,
      duration_s: 5.0,
      control_state: 'POLICY_AUTONOMOUS',
      active_branch_id: 'main',
      scene_graph_url: '/api/scene-graph',
      scene_graph_hash: franka.scene_graph_hash,
      coordinate_frame: 'mujoco_z_up',
      dof_count: 9,
    });
    expect(requested).toHaveLength(1);
    expect(requested[0]!.reason).toBe('session_hello');
    client.setLoadedSceneGraphHash(franka.scene_graph_hash);

    // Server broadcasts scene_graph_invalidated
    socket!.receive({
      type: 'scene_graph_invalidated',
      scene_graph_hash: so100.scene_graph_hash,
      scene_graph_url: '/api/scene-graph',
      reason: 'scene_switch',
      sim_step: 42,
    });
    expect(requested).toHaveLength(2);
    expect(requested[1]!.reason).toBe('scene_switch');
    expect(requested[1]!.hash).toBe(so100.scene_graph_hash);
  });

  it('decodes WS 0.4.0 pose_frame binary poses/qpos/ee_sites, drops malformed frames, and sends validated set_joint_targets / reset_home', () => {
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});
    let socket: MockSocket | null = null;
    const receivedFrames: number[] = [];

    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockSocket();
        return socket;
      },
    });
    client.setListeners({
      onPoseFrame: (f) => receivedFrames.push(f.sim_step),
    });

    // Offline sends return false
    expect(client.sendSetJointTargets({ targets: { panda_joint1: 0.5 } })).toBe(false);
    expect(client.sendResetHome({ keyframe: 'home' })).toBe(false);

    client.connect();
    socket!.open();

    // Valid WS 0.4.0 pose_frame with 2 bodies (14 floats) + 2 joints + ee_sites
    const validPosesB64 = encodeFloat32ArrayBase64([
      0, 0, 0, 1, 0, 0, 0,
      0.2, -0.1, 0.4, 1, 0, 0, 0,
    ]);
    const validQposB64 = encodeFloat32ArrayBase64([0.25, -0.45]);

    socket!.receive({
      type: 'pose_frame',
      sim_step: 10,
      sim_time_ns: 20_000_000,
      branch_id: 'main',
      authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      control_state: 'POLICY_AUTONOMOUS',
      bodies: [],
      contacts: [],
      telemetry: validTelemetry,
      scene_graph_hash: 'sha256:abc12345',
      body_poses_f32_b64: validPosesB64,
      joint_qpos_f32_b64: validQposB64,
      ee_sites: [{ name: 'panda_hand_tcp', pos: [0.25, 0, 0.42], quat_wxyz: [1, 0, 0, 0] }],
    });
    expect(receivedFrames).toEqual([10]);

    // Malformed body_poses_f32_b64 (not multiple of 7 floats -> 5 floats) safely dropped
    const badPosesB64 = encodeFloat32ArrayBase64([1, 2, 3, 4, 5]);
    socket!.receive({
      type: 'pose_frame',
      sim_step: 11,
      sim_time_ns: 22_000_000,
      branch_id: 'main',
      authority: 'preview',
      control_state: 'POLICY_AUTONOMOUS',
      bodies: [],
      contacts: [],
      telemetry: validTelemetry,
      body_poses_f32_b64: badPosesB64,
    });
    expect(receivedFrames).toEqual([10]);
    expect(client.getDroppedMessageCount()).toBe(1);

    // Valid set_joint_targets & reset_home commands
    expect(buildSetJointTargetsCmd({ targets: { panda_joint1: Number.NaN } })).toBeNull();
    expect(buildSetJointTargetsCmd({ targets: { '<script>': 0.1 } })).toBeNull();
    expect(buildSetJointTargetsCmd({ targets: {} })).toBeNull();
    expect(buildResetHomeCmd({ keyframe: '../evil' })).toBeNull();

    expect(
      client.sendSetJointTargets({ targets: { panda_joint1: 0.4, panda_joint2: -0.5 }, branch_id: 'main' })
    ).toBe(true);
    expect(JSON.parse(socket!.sent.at(-1)!)).toEqual({
      type: 'set_joint_targets',
      targets: { panda_joint1: 0.4, panda_joint2: -0.5 },
      branch_id: 'main',
    });

    expect(client.sendResetHome({ keyframe: 'home', branch_id: 'main' })).toBe(true);
    expect(JSON.parse(socket!.sent.at(-1)!)).toEqual({
      type: 'reset_home',
      keyframe: 'home',
      branch_id: 'main',
    });

    // Reject invalid scene_graph_invalidated URL with path traversal
    expect(
      decodeServerMessage(
        JSON.stringify({
          type: 'scene_graph_invalidated',
          scene_graph_hash: 'sha256:12345678',
          scene_graph_url: '/api/../etc/passwd',
          reason: 'define',
          sim_step: 1,
        })
      )
    ).toBeNull();

    warnSpy.mockRestore();
  });

  it('validates HTTP presets fallback, POST /api/load preset switch, and local upload file constraints', async () => {
    expect(deriveHttpBaseFromWsUrl('ws://127.0.0.1:7310/ws/studio')).toBe('http://127.0.0.1:7310');
    expect(deriveHttpBaseFromWsUrl('wss://sim.actua.dev/ws/studio')).toBe('https://sim.actua.dev');
    expect(deriveHttpBaseFromWsUrl('javascript:alert(1)')).toBeNull();

    // Offline preset fallback
    const offlineApi = new ActuaApiClient({ baseUrl: null });
    const fallback = await offlineApi.fetchPresets();
    expect(fallback.live).toBe(false);
    expect(fallback.presets.length).toBeGreaterThanOrEqual(5);
    expect(fallback.presets.some((p) => p.id === 'franka_panda')).toBe(true);

    // Live POST /api/load preset
    const calls: Array<{ url: string; method: string }> = [];
    const liveApi = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async (url, init) => {
        calls.push({ url, method: init?.method ?? 'GET' });
        return new Response(
          JSON.stringify({ ok: true, scene_id: 'so_arm100', scene_graph_url: '/api/scene-graph' }),
          { status: 200 }
        );
      },
    });
    const loadRes = await liveApi.loadPreset('so_arm100');
    expect(loadRes.ok).toBe(true);
    expect(calls[0]).toEqual({ url: 'http://127.0.0.1:7310/api/load', method: 'POST' });

    // Upload validation guards
    expect(validateModelUploadFiles([{ name: 'panda.xml', size: 1024 }]).valid).toBe(true);
    expect(validateModelUploadFiles([{ name: 'robot.urdf', size: 2048 }, { name: 'link.stl', size: 4096 }]).valid).toBe(true);
    expect(validateModelUploadFiles([{ name: 'evil.exe', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: '../secret.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'huge.glb', size: 20 * 1024 * 1024 }]).valid).toBe(false);
  });
});
