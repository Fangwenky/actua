import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import {
  ActuaApiClient,
  BUILTIN_MODEL_PRESETS,
  MAX_SCENE_GRAPH_RESPONSE_BYTES,
  MAX_UPLOAD_TOTAL_BYTES,
  deriveHttpBaseFromWsUrl,
  parseLoadModelResponse,
  validateModelUploadFiles,
} from '../src/protocol/apiClient';
import {
  buildFrankaPandaSceneGraph,
  buildIso9409FlangeSceneGraph,
  buildSoArm100SceneGraph,
  evaluateSceneGraphFK,
} from '../src/protocol/sceneGraphFixtures';
import {
  MAX_SCENE_BODIES,
  MAX_SCENE_GEOMS,
  MAX_SCENE_MESH_TRIANGLES,
  PoseFrameMsg,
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
  mapDragPerturbToWire,
  mapImpulseToWire,
} from '../src/ui/controller';
import {
  DEFAULT_DRAG_IK_BOUNDS_Z_UP,
  DragIkController,
} from '../src/viewport/dragIk';
import {
  SceneGraphRenderer,
  buildGeomBufferGeometry,
  buildMeshBufferGeometry,
  classifyPbrMaterial,
  setNormalizedQuatWxyz,
} from '../src/viewport/sceneGraphRenderer';
import {
  buildFadingMetricGridGeometry,
  computeAdaptiveAxisLength,
  computeDragIkLiftHandleTransform,
  computeSceneGraphRenderSig,
  disposeObject3D,
} from '../src/viewport/threeViewport';
import { generateStandaloneHtmlSnapshot } from '../src/viewer/exporter';
import { OfflineReplayEngine } from '../src/sim/replayEngine';
import { SCENE_C_TABLETOP_GRASP } from '../src/sim/scenes';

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

    const floorPlane = classifyPbrMaterial({
      ...baseGeom,
      name: 'floor',
      body_id: 0,
      body_name: 'world',
      geom_type: 'plane',
      rgba: [0.6, 0.65, 0.72, 1.0],
    });
    expect(floorPlane.kind).not.toBe('cnc_aluminum');
    expect(floorPlane.material.metalness).toBe(0);
    expect(floorPlane.material.roughness).toBeGreaterThanOrEqual(0.9);
    floorPlane.material.dispose();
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

describe('PR #18 SimQA Review Regressions (P1-1, P1-3, P1-4, P1-5, P2-1, P2-2, P2-4, P2-5)', () => {
  it('P1-1: buildFadingMetricGridGeometry uses 4-component RGBA vertex colors with alpha fade and preserved Light theme RGB', () => {
    const lightGeo = buildFadingMetricGridGeometry(true);
    const colorAttr = lightGeo.getAttribute('color') as THREE.BufferAttribute;
    const posAttr = lightGeo.getAttribute('position') as THREE.BufferAttribute;

    expect(colorAttr).toBeDefined();
    expect(colorAttr.itemSize).toBe(4);
    expect(colorAttr.count).toBe(posAttr.count);
    expect(colorAttr.count).toBeGreaterThan(100);

    const majorLight = new THREE.Color('#0F172A');
    const minorLight = new THREE.Color('#334155');

    let sawNearCenter = false;
    let sawOuterRing = false;

    for (let i = 0; i < posAttr.count; i++) {
      const x = posAttr.getX(i);
      const z = posAttr.getZ(i);
      const r = Math.hypot(x, z);
      const cr = colorAttr.getX(i);
      const cg = colorAttr.getY(i);
      const cb = colorAttr.getZ(i);
      const ca = colorAttr.getW(i);

      // RGB must stay pure theme color (major or minor), never pre-multiplied down to black
      const matchesMajor =
        Math.abs(cr - majorLight.r) < 1e-4 &&
        Math.abs(cg - majorLight.g) < 1e-4 &&
        Math.abs(cb - majorLight.b) < 1e-4;
      const matchesMinor =
        Math.abs(cr - minorLight.r) < 1e-4 &&
        Math.abs(cg - minorLight.g) < 1e-4 &&
        Math.abs(cb - minorLight.b) < 1e-4;
      expect(matchesMajor || matchesMinor).toBe(true);

      if (r < 0.2) {
        sawNearCenter = true;
        expect(ca).toBeGreaterThan(0.03);
      }
      if (r >= 3.15) {
        sawOuterRing = true;
        expect(ca).toBeLessThan(0.01);
      }
    }

    expect(sawNearCenter).toBe(true);
    expect(sawOuterRing).toBe(true);
    lightGeo.dispose();

    const darkGeo = buildFadingMetricGridGeometry(false);
    expect((darkGeo.getAttribute('color') as THREE.BufferAttribute).itemSize).toBe(4);
    darkGeo.dispose();
  });

  it('P1-3: SceneGraph Z-up drag_perturb/apply_impulse bypass +0.725m offset, DragIkController supports mujoco_z_up, and lift handle aligns to +Z', () => {
    // 1. SceneGraph drag_perturb bypasses mapStudioEntityToNative() and liveZOffsetM (+0.725m)
    const sgDrag = mapDragPerturbToWire({
      isSceneGraphActive: true,
      entityId: 'target_block',
      sceneId: 'scene_c_tabletop_grasp',
      targetPos: [0.3, 0.45, -0.2],
      deltaPos: [0.05, 0.12, -0.08],
      liveZOffsetM: 0.725,
    });
    expect(sgDrag.entity).toBe('target_block');
    expect(sgDrag.target_pos[0]).toBeCloseTo(0.3, 4);
    expect(sgDrag.target_pos[1]).toBeCloseTo(0.2, 4);
    expect(sgDrag.target_pos[2]).toBeCloseTo(0.45, 4); // NO +0.725m!
    expect(sgDrag.delta_pos).toEqual([0.05, 0.08, 0.12]); // pure [dx, -dz, dy]

    // Legacy mode still applies mapStudioEntityToNative & liveZOffsetM
    const legacyDrag = mapDragPerturbToWire({
      isSceneGraphActive: false,
      entityId: 'ceramic_mug',
      sceneId: 'scene_c_tabletop_grasp',
      targetPos: [0.3, 0.45, -0.2],
      deltaPos: [0.05, 0.12, -0.08],
      liveZOffsetM: 0.725,
    });
    expect(legacyDrag.entity).toBe('cup');
    expect(legacyDrag.target_pos[2]).toBeCloseTo(0.45 + 0.725, 4);

    // SceneGraph impulse preserves raw body name & pure rotation [jx, -jz, jy]
    const sgImp = mapImpulseToWire({
      isSceneGraphActive: true,
      entityId: 'panda_link7',
      sceneId: 'scene_c_tabletop_grasp',
      impulseNs: [1.5, 2.0, -0.5],
    });
    expect(sgImp.entity).toBe('panda_link7');
    expect(sgImp.impulse_ns).toEqual([1.5, 0.5, 2.0]);

    // 2. DragIkController in mujoco_z_up mode: Z-up bounds & W/S->X, A/D->Y, Q/E->Z
    const ik = new DragIkController({
      coordinateFrame: 'mujoco_z_up',
      keyboardTranslateStepM: 0.02,
    });
    expect(ik.getCoordinateFrame()).toBe('mujoco_z_up');
    expect(ik.getBounds()).toEqual(DEFAULT_DRAG_IK_BOUNDS_Z_UP);

    ik.activate([0.3, 0.0, 0.5], 0.5);
    const cmdW = ik.applyKeyboardInput({ key: 'w' });
    expect(cmdW?.target_pos[0]).toBeCloseTo(0.32, 5);
    const cmdA = ik.applyKeyboardInput({ key: 'a' });
    expect(cmdA?.target_pos[1]).toBeCloseTo(0.02, 5);
    const cmdE = ik.applyKeyboardInput({ key: 'e' });
    expect(cmdE?.target_pos[2]).toBeCloseTo(0.52, 5);
    const cmdQ = ik.applyKeyboardInput({ key: 'q' });
    expect(cmdQ?.target_pos[2]).toBeCloseTo(0.50, 5);

    // Clamps to Z-up vertical ceiling (1.25m) & floor (0.04m)
    const highCmd = ik.setGizmoTarget([0.1, 0.1, 2.5]);
    expect(highCmd?.target_pos[2]).toBeCloseTo(1.25, 5);
    const lowCmd = ik.setGizmoTarget([0.1, 0.1, -0.5]);
    expect(lowCmd?.target_pos[2]).toBeCloseTo(0.04, 5);

    // 3. dragIkLiftHandle orientation: local +Z (0, 0, 0.095) in MuJoCo Z-up vs +Y in legacy Y-up
    const zUpTf = computeDragIkLiftHandleTransform(true);
    expect(zUpTf.position).toEqual([0, 0, 0.095]);
    expect(zUpTf.rotation[0]).toBeCloseTo(Math.PI / 2, 5);
    const yUpTf = computeDragIkLiftHandleTransform(false);
    expect(yUpTf.position).toEqual([0, 0.095, 0]);
    expect(yUpTf.rotation).toEqual([0, 0, 0]);
  });

  it('P1-4: disposeObject3D skips shared geometries in skipGeometries while disposing non-shared resources', () => {
    const group = new THREE.Group();
    const sharedGeo = new THREE.CircleGeometry(0.014, 18);
    const ownedGeo = new THREE.BoxGeometry(0.1, 0.1, 0.1);
    const matA = new THREE.MeshBasicMaterial({ color: 0xff0000 });
    const matB = new THREE.MeshBasicMaterial({ color: 0x00ff00 });

    const sharedDisposeSpy = vi.spyOn(sharedGeo, 'dispose');
    const ownedDisposeSpy = vi.spyOn(ownedGeo, 'dispose');
    const matADisposeSpy = vi.spyOn(matA, 'dispose');
    const matBDisposeSpy = vi.spyOn(matB, 'dispose');

    group.add(new THREE.Mesh(sharedGeo, matA));
    group.add(new THREE.Mesh(ownedGeo, matB));

    const skipGeometries: ReadonlySet<THREE.BufferGeometry> = new Set([sharedGeo]);
    disposeObject3D(group, { skipGeometries });

    expect(sharedDisposeSpy).not.toHaveBeenCalled();
    expect(ownedDisposeSpy).toHaveBeenCalledTimes(1);
    expect(matADisposeSpy).toHaveBeenCalledTimes(1);
    expect(matBDisposeSpy).toHaveBeenCalledTimes(1);

    sharedGeo.dispose();
  });

  it('P1-5: ActuaApiClient enforces same-origin URLs, rejects traversal/unsafe URLs, enforces 32 MiB cap, and aborts on timeout', async () => {
    const api = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async () => new Response('{}', { status: 200 }),
    });

    // Cross-origin absolute URL rejected
    await expect(
      api.fetchSceneGraph('https://evil.example.com/api/scene-graph')
    ).rejects.toThrow(/Cross-origin/i);
    await expect(
      api.fetchSceneGraph('http://127.0.0.1:9999/api/scene-graph')
    ).rejects.toThrow(/Cross-origin/i);

    // Traversal, protocol-relative, backslash, and dangerous scheme rejected
    await expect(api.fetchSceneGraph('/api/../etc/passwd')).rejects.toThrow();
    await expect(api.fetchSceneGraph('//evil.example.com/api/scene-graph')).rejects.toThrow();
    await expect(api.fetchSceneGraph('/api\\scene-graph')).rejects.toThrow();
    await expect(api.fetchSceneGraph('file:///etc/passwd')).rejects.toThrow();

    // parseLoadModelResponse rejects unsafe/cross-origin scene_graph_url
    expect(
      parseLoadModelResponse({
        ok: true,
        scene_graph_url: 'https://evil.example.com/steal',
      }).ok
    ).toBe(false);
    expect(
      parseLoadModelResponse({
        ok: true,
        scene_graph_url: '/api/../secret',
      }).ok
    ).toBe(false);
    expect(
      parseLoadModelResponse({
        ok: true,
        scene_graph_url: '/api/scene-graph?v=2',
      })
    ).toMatchObject({ ok: true, scene_graph_url: '/api/scene-graph?v=2' });

    // Content-Length > 32 MiB rejected
    const hugeHeaderApi = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async () =>
        new Response('{}', {
          status: 200,
          headers: { 'content-length': String(MAX_SCENE_GRAPH_RESPONSE_BYTES + 1) },
        }),
    });
    await expect(hugeHeaderApi.fetchSceneGraph('/api/scene-graph')).rejects.toThrow(/32 MiB/i);

    // Actual body size > 32 MiB without Content-Length rejected
    const hugeBodyApi = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async () =>
        ({
          ok: true,
          status: 200,
          headers: new Headers(),
          text: async () => 'x'.repeat(MAX_SCENE_GRAPH_RESPONSE_BYTES + 64),
        }) as unknown as Response,
    });
    await expect(hugeBodyApi.fetchSceneGraph('/api/scene-graph')).rejects.toThrow(/32 MiB/i);

    // Request timeout aborts cleanly
    const hangingApi = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: (_url, init) =>
        new Promise<Response>((_resolve, reject) => {
          init?.signal?.addEventListener('abort', () => {
            reject(init.signal?.reason ?? new Error('aborted'));
          });
        }),
    });
    await expect(hangingApi.fetchSceneGraph('/api/scene-graph', null, undefined, 25)).rejects.toThrow(
      /timed out/i
    );
  });

  it('P2-1: validateSceneGraphPayload enforces MAX_SCENE_BODIES, MAX_SCENE_GEOMS, and MAX_SCENE_MESH_TRIANGLES ceilings', () => {
    const base = buildFrankaPandaSceneGraph();

    // Body ID >= MAX_SCENE_BODIES rejected
    const badBodyId: SceneGraphPayload = {
      ...base,
      bodies: [
        ...base.bodies,
        {
          body_id: MAX_SCENE_BODIES,
          parent_id: 0,
          name: 'overflow_body',
          mass_kg: 1,
          is_dynamic: true,
          is_robot_link: false,
          initial_pos: [0, 0, 0],
          initial_quat_wxyz: [1, 0, 0, 0],
        },
      ],
    };
    expect(validateSceneGraphPayload(badBodyId)).toBeNull();

    // Excessive bodies array length (> MAX_SCENE_BODIES) rejected
    const tooManyBodies: SceneGraphPayload = {
      ...base,
      bodies: Array.from({ length: MAX_SCENE_BODIES + 1 }, (_, i) => ({
        body_id: i % MAX_SCENE_BODIES,
        parent_id: 0,
        name: `b_${i}`,
        mass_kg: 0,
        is_dynamic: false,
        is_robot_link: false,
        initial_pos: [0, 0, 0] as [number, number, number],
        initial_quat_wxyz: [1, 0, 0, 0] as [number, number, number, number],
      })),
    };
    expect(validateSceneGraphPayload(tooManyBodies)).toBeNull();

    // Excessive geoms array length (> MAX_SCENE_GEOMS) rejected
    const sampleGeom = base.geoms[0]!;
    const tooManyGeoms: SceneGraphPayload = {
      ...base,
      geoms: new Array<SceneGeomNode>(MAX_SCENE_GEOMS + 1).fill(sampleGeom),
    };
    expect(validateSceneGraphPayload(tooManyGeoms)).toBeNull();

    // Excessive mesh triangle count (> MAX_SCENE_MESH_TRIANGLES) rejected
    const hugeTriMesh: SceneGraphPayload = {
      ...base,
      meshes: [
        {
          mesh_id: 0,
          name: 'huge_mesh',
          sha256: 'deadbeef12345678',
          vertex_count: 1000,
          triangle_count: MAX_SCENE_MESH_TRIANGLES + 1,
          positions_f32_b64: '',
          normals_f32_b64: '',
          indices_u32_b64: '',
        },
      ],
    };
    expect(validateSceneGraphPayload(hugeTriMesh)).toBeNull();
  });

  it('P2-2: SceneGraphRenderer normalizes quaternions and guards zero-norm [0,0,0,0] quaternions to identity without NaN', () => {
    const q = new THREE.Quaternion();
    setNormalizedQuatWxyz(q, 0, 0, 0, 0);
    expect([q.x, q.y, q.z, q.w]).toEqual([0, 0, 0, 1]);

    setNormalizedQuatWxyz(q, 1e-12, 0, 0, 0);
    expect([q.x, q.y, q.z, q.w]).toEqual([0, 0, 0, 1]);

    setNormalizedQuatWxyz(q, 2, 0, 0, 2);
    expect(q.length()).toBeCloseTo(1, 5);
    expect(q.w).toBeCloseTo(Math.SQRT1_2, 5);
    expect(q.z).toBeCloseTo(Math.SQRT1_2, 5);

    const renderer = new SceneGraphRenderer();
    const graph = buildIso9409FlangeSceneGraph();
    // Inject degenerate zero quaternion into a body & geom
    const mutated: SceneGraphPayload = {
      ...graph,
      bodies: graph.bodies.map((b, idx) =>
        idx === 1 ? { ...b, initial_quat_wxyz: [0, 0, 0, 0] } : b
      ),
      geoms: graph.geoms.map((g, idx) =>
        idx === 0 ? { ...g, local_quat_wxyz: [0, 0, 0, 0] } : g
      ),
    };
    renderer.loadSceneGraph(mutated);
    const body1 = renderer.getBodyGroup(1)!;
    expect([body1.quaternion.x, body1.quaternion.y, body1.quaternion.z, body1.quaternion.w]).toEqual([
      0, 0, 0, 1,
    ]);

    // applyBodyPosesF32 with zero quaternion & non-unit quaternion
    const poses = new Float32Array(mutated.bodies.length * 7);
    poses.set([0.1, 0.2, 0.3, 0, 0, 0, 0], 7); // body 1 degenerate zero quat
    renderer.applyBodyPosesF32(poses);
    expect(Number.isFinite(body1.quaternion.w)).toBe(true);
    expect([body1.quaternion.x, body1.quaternion.y, body1.quaternion.z, body1.quaternion.w]).toEqual([
      0, 0, 0, 1,
    ]);
    renderer.dispose();
  });

  it('P2-4: decodeServerMessage caches decoded_body_poses & decoded_joint_qpos directly on pose_frame to avoid duplicate 60Hz decoding', () => {
    const posesArr = [0, 0, 0, 1, 0, 0, 0, 0.25, -0.1, 0.5, 1, 0, 0, 0];
    const qposArr = [0.1, -0.4, 0.25];
    const raw = JSON.stringify({
      type: 'pose_frame',
      sim_step: 42,
      sim_time_ns: 84_000_000,
      branch_id: 'main',
      authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      control_state: 'POLICY_AUTONOMOUS',
      bodies: [],
      contacts: [],
      telemetry: {
        contact_force_n: 0,
        speed_mps: 0,
        mechanical_energy_j: 0,
        kinetic_energy_j: 0,
        potential_energy_j: 0,
        stability_margin_pct: 100,
        tilt_deg: 0,
        grasp_progress_pct: 0,
        slip_detected: false,
      },
      body_poses_f32_b64: encodeFloat32ArrayBase64(posesArr),
      joint_qpos_f32_b64: encodeFloat32ArrayBase64(qposArr),
    });

    const decoded = decodeServerMessage(raw) as PoseFrameMsg | null;
    expect(decoded).not.toBeNull();
    expect(decoded?.decoded_body_poses).toBeInstanceOf(Float32Array);
    expect(decoded?.decoded_body_poses?.length).toBe(14);
    expect(decoded?.decoded_body_poses?.[7]).toBeCloseTo(0.25, 5);
    expect(decoded?.decoded_joint_qpos).toBeInstanceOf(Float32Array);
    expect(decoded?.decoded_joint_qpos?.length).toBe(3);
    expect(decoded?.decoded_joint_qpos?.[1]).toBeCloseTo(-0.4, 5);
  });

  it('P2-5: validateModelUploadFiles rejects embedded slashes, backslashes, and ASCII control characters in filenames', () => {
    expect(validateModelUploadFiles([{ name: 'nested/panda.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'nested\\panda.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'panda\x00.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'panda\n.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'panda\x7f.xml', size: 100 }]).valid).toBe(false);
    expect(validateModelUploadFiles([{ name: 'clean_panda_v2.xml', size: 512 }]).valid).toBe(true);
  });

  it('Live E2E regressions: accepts tendon actuators, matches actua-server /api/load & /api/presets schemas, skips If-None-Match on cold cache, and preserves MuJoCo world poses on standalone HTML export', async () => {
    // 1. Franka Panda gripper tendon actuator (tendon_name present, joint_id/joint_name omitted)
    const franka = buildFrankaPandaSceneGraph();
    const withTendon: SceneGraphPayload = {
      ...franka,
      actuators: [
        ...franka.actuators,
        {
          actuator_id: 99,
          name: 'arm.actuator8',
          tendon_name: 'arm.split',
          ctrl_range: [0, 255],
          ctrl_limited: true,
          force_limited: true,
          force_range: [-100, 100],
          home_ctrl: 255,
        },
      ],
    };
    const validated = validateSceneGraphPayload(withTendon);
    expect(validated).not.toBeNull();
    expect(validated?.actuators.at(-1)?.tendon_name).toBe('arm.split');

    // 2. Cold fetchSceneGraph MUST NOT send If-None-Match on cache miss (avoids 304 empty-body null)
    const sentHeaders: Array<HeadersInit | undefined> = [];
    const seenBodies: Array<{ url: string; body: string }> = [];
    const api = new ActuaApiClient({
      baseUrl: 'http://127.0.0.1:7310',
      fetchFn: async (url, init) => {
        sentHeaders.push(init?.headers);
        if (typeof init?.body === 'string') {
          seenBodies.push({ url: String(url), body: init.body });
        }
        if (String(url).includes('/api/scene-graph')) {
          return new Response(JSON.stringify(franka), {
            status: 200,
            headers: { 'Content-Type': 'application/json' },
          });
        }
        if (String(url).includes('/api/presets')) {
          return new Response(
            JSON.stringify({
              presets: [
                { id: 'franka_panda', name: 'Franka Panda', kind: 'mjcf', dof: 9, available: true },
                { id: 'iso_flange_cad', name: 'ISO Flange', kind: 'mesh', dof: 0, available: true },
                { id: 'physics_ramp', name: 'Ramp', kind: 'actua', dof: 0, available: true },
                { id: 'missing_bot', name: 'Missing', kind: 'urdf', dof: 6, available: false },
              ],
            }),
            { status: 200, headers: { 'Content-Type': 'application/json' } }
          );
        }
        return new Response(JSON.stringify({ ok: true, scene_graph_hash: franka.scene_graph_hash }), {
          status: 200,
          headers: { 'Content-Type': 'application/json' },
        });
      },
    });

    const cold = await api.fetchSceneGraph('/api/scene-graph', franka.scene_graph_hash);
    expect(cold).not.toBeNull();
    expect(cold?.fromCache).toBe(false);
    const firstHeaderObj = (sentHeaders[0] ?? {}) as Record<string, string>;
    expect(firstHeaderObj['If-None-Match']).toBeUndefined();

    // 3. GET /api/presets maps server `kind` (mesh->cad, actua->physics) and omits available:false
    const presetRes = await api.fetchPresets();
    expect(presetRes.live).toBe(true);
    expect(presetRes.presets.map((p) => `${p.id}:${p.category}`)).toEqual([
      'franka_panda:robot',
      'iso_flange_cad:cad',
      'physics_ramp:physics',
    ]);

    // 4. POST /api/load preset sends `{ preset }` (matching actua-server::LoadModelRequest)
    const loadRes = await api.loadPreset('so_arm100');
    expect(loadRes.ok).toBe(true);
    const presetPost = seenBodies.find((b) => b.url.endsWith('/api/load'));
    expect(presetPost).toBeDefined();
    expect(JSON.parse(presetPost!.body)).toEqual({ preset: 'so_arm100' });

    // 5. POST /api/load upload sends JSON `{ files: [{ filename, content_b64 }] }`
    const file = new File(['<mujoco/>'], 'custom_arm.xml', { type: 'application/xml' });
    const uploadRes = await api.uploadModelFiles([file]);
    expect(uploadRes.ok).toBe(true);
    const uploadPost = seenBodies.at(-1)!;
    const parsedUpload = JSON.parse(uploadPost.body) as { files: Array<{ filename: string; content_b64: string }> };
    expect(parsedUpload.files).toHaveLength(1);
    expect(parsedUpload.files[0]!.filename).toBe('custom_arm.xml');
    expect(parsedUpload.files[0]!.content_b64).toBe(btoa('<mujoco/>'));

    // 6. Standalone HTML exporter preserves live MuJoCo world bodyPosesF32 without re-running offline parent-relative FK
    const livePoses = new Float32Array(franka.bodies.length * 7);
    for (let i = 0; i < franka.bodies.length; i++) {
      livePoses[i * 7] = i * 0.1;
      livePoses[i * 7 + 1] = 0;
      livePoses[i * 7 + 2] = 0.5;
      livePoses[i * 7 + 3] = 1;
    }
    const engine = new OfflineReplayEngine();
    const mainBranch = SCENE_C_TABLETOP_GRASP.initialBranches[0]!;
    const diff = engine.computeBranchDiff(SCENE_C_TABLETOP_GRASP, mainBranch, mainBranch);
    const html = generateStandaloneHtmlSnapshot({
      scene: SCENE_C_TABLETOP_GRASP,
      theme: 'dark',
      authority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
      activeBranchName: 'Main Baseline',
      baselineBranchName: 'Main Baseline',
      activeFrames: engine.getTrajectory(SCENE_C_TABLETOP_GRASP, mainBranch).slice(0, 5),
      baselineFrames: engine.getTrajectory(SCENE_C_TABLETOP_GRASP, mainBranch).slice(0, 5),
      diff,
      sceneGraph: franka,
      isLiveSceneGraph: true,
      bodyPosesF32: livePoses,
    });
    expect(html).toContain('Native · linux-x86_64-mj4.2.0');
    expect(html).toContain('"sceneGraph"');
    // Live world pose Z=0.5 should appear directly (not accumulated by offline parent-relative FK)
    expect(html).toContain('0.5');
    // P1-1: Standalone HTML viewer uses crisp inline <svg> play/pause icon (zero missing-glyph Unicode ⏸/▶)
    expect(html).toContain('<button id="bPlay"');
    expect(html).toContain('<svg');
    expect(html).not.toContain('\u23F8');
    expect(html).not.toContain('\u25B6');
  });

  it('PR #21 SimQA Regressions (P1-2 dirty-frame sig, P2-2 adaptive axis length, P2-4 32 MiB upload ceiling)', () => {
    // P1-2: SceneGraph render deduplication signature must invalidate on selectedIkTarget & eeQuatOverride changes
    const baseSig = computeSceneGraphRenderSig({
      takeoverActive: true,
      isReadOnly: false,
      eePosOverride: [0.3, 0.0, 0.5],
      eeQuatOverride: [0, 0, 0, 1],
      selectedIkTarget: 'arm.ee',
      step: 10,
      contactCount: 2,
      forces: true,
      com: false,
    });
    const changedTargetSig = computeSceneGraphRenderSig({
      takeoverActive: true,
      isReadOnly: false,
      eePosOverride: [0.3, 0.0, 0.5],
      eeQuatOverride: [0, 0, 0, 1],
      selectedIkTarget: 'arm.hand',
      step: 10,
      contactCount: 2,
      forces: true,
      com: false,
    });
    const changedQuatSig = computeSceneGraphRenderSig({
      takeoverActive: true,
      isReadOnly: false,
      eePosOverride: [0.3, 0.0, 0.5],
      eeQuatOverride: [0, 0.7071, 0, 0.7071],
      selectedIkTarget: 'arm.ee',
      step: 10,
      contactCount: 2,
      forces: true,
      com: false,
    });
    expect(changedTargetSig).not.toBe(baseSig);
    expect(changedQuatSig).not.toBe(baseSig);

    // P2-2: Adaptive world reference axis length stays compact on small models and clamped to [0.12m, 0.32m]
    expect(computeAdaptiveAxisLength(0.22)).toBe(0.12);
    expect(computeAdaptiveAxisLength(0.5)).toBeCloseTo(0.225, 3);
    expect(computeAdaptiveAxisLength(2.0)).toBe(0.32);

    // P2-4: Total model upload ceiling strictly aligns with actua-server 32 MiB limit
    expect(MAX_UPLOAD_TOTAL_BYTES).toBe(32 * 1024 * 1024);
    const over32 = validateModelUploadFiles([
      { name: 'robot.urdf', size: 12 * 1024 * 1024 },
      { name: 'mesh_a.stl', size: 12 * 1024 * 1024 },
      { name: 'mesh_b.stl', size: 12 * 1024 * 1024 },
    ]);
    expect(over32.valid).toBe(false);
    expect(over32.error).toContain('32 MiB');
  });

  it('PR #21 SimQA Regressions (P1-2 pause-mode markDirty paths & P1-3 diff-json wrap / PiP native dedup CSS)', async () => {
    const fsModName = 'node:fs';
    const fsMod = (await import(/* @vite-ignore */ fsModName)) as {
      readFileSync: (path: URL, encoding: string) => string;
    };
    const viewportSrc = fsMod.readFileSync(
      new URL('../src/viewport/threeViewport.ts', import.meta.url),
      'utf-8'
    );
    const controllerSrc = fsMod.readFileSync(
      new URL('../src/ui/controller.ts', import.meta.url),
      'utf-8'
    );
    const studioCss = fsMod.readFileSync(
      new URL('../src/styles/studio.css', import.meta.url),
      'utf-8'
    );

    // P1-2: All 5 pause-mode dirty-frame paths + setHoveredBody wired
    expect(viewportSrc).toContain('this.sceneGraphRenderer.setHoveredBody(picked?.bodyId ?? null);');
    expect(viewportSrc).toMatch(/private disposePulseRing\(\): void \{[\s\S]*?this\.markDirty\(false\);/);
    expect(viewportSrc).toMatch(/private clearInteractionGizmo\(\): void \{[\s\S]*?this\.markDirty\(false\);/);
    expect(viewportSrc).toMatch(/if \(this\.cameraAnim && this\.controls\) \{[\s\S]*?this\.markDirty\(false\);/);
    expect(controllerSrc).toMatch(/onSelectEntity:\s*\(entityId\)\s*=>\s*\{[\s\S]*?this\.viewport\.markDirty\(false\);/);

    // P2-1: Local upload falls back to '/api/scene-graph' symmetrically with preset switching
    expect(controllerSrc).toContain(
      "await this.fetchAndApplySceneGraph(res.scene_graph_url ?? '/api/scene-graph', res.scene_graph_hash);"
    );

    // P1-3: Diff JSON wraps cleanly without right-edge clipping, and expanded Studio PiP deduplicates long native chip
    expect(studioCss).toMatch(/\.diff-json[\s\S]*?overflow-wrap:\s*anywhere;[\s\S]*?word-break:\s*break-word;/);
    expect(studioCss).toMatch(/\.pip-chip\.provenance\.native\s*\{[^}]*display:\s*none;/);
  });
});
