import { describe, expect, it, vi } from 'vitest';
import { HandoffBlender, slerpQuat, smoothstep01 } from '../src/protocol/handoff';
import {
  DEFAULT_HANDOFF_BLEND_MS,
  RigidBodyPose,
  STUDIO_PROTOCOL_VERSION,
  buildDragIkTargetCmd,
  buildExportDatasetCmd,
  clampHandoffBlendMs,
  decodeServerMessage,
  encodeClientMessage,
  mapControlStateToVisualCue,
} from '../src/protocol/types';
import {
  ActuaWsClient,
  WebSocketLike,
  WsClientSnapshot,
  resolveHonestAuthority,
} from '../src/protocol/wsClient';

class MockWebSocket implements WebSocketLike {
  readyState = 0;
  closedCount = 0;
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

  receiveRaw(raw: unknown): void {
    this.onmessage?.({ data: raw });
  }

  failAndClose(): void {
    this.readyState = 3;
    this.onerror?.({});
    this.onclose?.({});
  }

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
    this.closedCount += 1;
    this.readyState = 3;
    this.onclose?.({});
  }
}

const makeBody = (entity: string, x: number): RigidBodyPose => ({
  entity,
  pos: [x, 0.2, 0],
  quat: [0, 0, 0, 1],
  lin_vel: [0, 0, 0],
  ang_vel: [0, 0, 0],
  com_world: [x, 0.2, 0],
});

const validTelemetry = {
  contact_force_n: 5,
  speed_mps: 1,
  mechanical_energy_j: 2,
  kinetic_energy_j: 1,
  potential_energy_j: 1,
  stability_margin_pct: 95,
  tilt_deg: 0,
  grasp_progress_pct: 0,
  slip_detected: false,
};

describe('WS Protocol Types & Strict Runtime Validation (P1-6)', () => {
  it('encodes client commands and decodes valid server frames', () => {
    const encoded = encodeClientMessage({
      type: 'playback_cmd',
      action: 'seek',
      branch_id: 'main',
      step: 120,
      time_s: 1.0,
    });
    expect(JSON.parse(encoded)).toMatchObject({
      type: 'playback_cmd',
      action: 'seek',
      step: 120,
    });

    const decoded = decodeServerMessage(
      JSON.stringify({
        type: 'session_hello',
        protocol_ver: '0.1.0',
        session_id: 's1',
        scene_id: 'scene_a_inclined_plane',
        scene_name: 'inclined_plane_collision.actua',
        authority: 'native',
        platform_tag: 'linux-x86_64-mj4.2.0',
        dt_ns: 2_000_000,
        duration_s: 5.0,
        control_state: 'POLICY_AUTONOMOUS',
        active_branch_id: 'main',
      })
    );
    expect(decoded?.type).toBe('session_hello');
    expect(decodeServerMessage('not-json')).toBeNull();
    expect(decodeServerMessage(JSON.stringify({ type: 'unknown_msg' }))).toBeNull();
  });

  it('rejects malformed, missing-field, or non-finite numeric WS payloads safely', () => {
    // Missing bodies array
    expect(
      decodeServerMessage(
        JSON.stringify({
          type: 'pose_frame',
          sim_step: 1,
          sim_time_ns: 1000,
          branch_id: 'main',
          authority: 'preview',
          control_state: 'POLICY_AUTONOMOUS',
          contacts: [],
          telemetry: validTelemetry,
        })
      )
    ).toBeNull();

    // Non-finite numeric values inside pose pos / telemetry / sim_time_ns
    expect(
      decodeServerMessage(
        '{"type":"pose_frame","sim_step":1,"sim_time_ns":1e309,"branch_id":"main","authority":"preview","control_state":"POLICY_AUTONOMOUS","bodies":[],"contacts":[],"telemetry":{"contact_force_n":1,"speed_mps":1,"mechanical_energy_j":1,"kinetic_energy_j":1,"potential_energy_j":1,"stability_margin_pct":90,"tilt_deg":0,"grasp_progress_pct":0,"slip_detected":false}}'
      )
    ).toBeNull();

    // Invalid body quaternion length
    expect(
      decodeServerMessage(
        JSON.stringify({
          type: 'pose_frame',
          sim_step: 1,
          sim_time_ns: 1000,
          branch_id: 'main',
          authority: 'preview',
          control_state: 'POLICY_AUTONOMOUS',
          bodies: [{ ...makeBody('slider', 0), quat: [0, 0, 1] }],
          contacts: [],
          telemetry: validTelemetry,
        })
      )
    ).toBeNull();

    // Invalid control_state enum
    expect(
      decodeServerMessage(
        JSON.stringify({
          type: 'control_state_change',
          prev_state: 'IDLE',
          new_state: 'BOGUS_STATE',
          sim_step: 2,
          reset_action_chunk: true,
          blend_duration_ms: 200,
        })
      )
    ).toBeNull();

    // Invalid session_hello with non-positive dt_ns
    expect(
      decodeServerMessage(
        JSON.stringify({
          type: 'session_hello',
          protocol_ver: '0.1.0',
          session_id: 's1',
          scene_id: 'scene_a_inclined_plane',
          scene_name: 'a',
          authority: 'native',
          dt_ns: 0,
          duration_s: 5,
          control_state: 'IDLE',
          active_branch_id: 'main',
        })
      )
    ).toBeNull();
  });

  it('clamps handoff blend window to [100ms, 500ms] with 200ms default', () => {
    expect(clampHandoffBlendMs(undefined)).toBe(DEFAULT_HANDOFF_BLEND_MS);
    expect(clampHandoffBlendMs(50)).toBe(100);
    expect(clampHandoffBlendMs(200)).toBe(200);
    expect(clampHandoffBlendMs(800)).toBe(500);
  });

  it('maps 7-state arbiter states to SimDesigner visual cues', () => {
    expect(mapControlStateToVisualCue('POLICY_AUTONOMOUS')).toBe('autonomous');
    expect(mapControlStateToVisualCue('POLICY_UNDER_PERTURBATION')).toBe('perturbation');
    expect(mapControlStateToVisualCue('HUMAN_TAKEOVER')).toBe('takeover');
    expect(mapControlStateToVisualCue('HANDOFF_BLENDING')).toBe('blending');
    expect(mapControlStateToVisualCue('FAULT_ESTOP')).toBe('fault');
    expect(mapControlStateToVisualCue('IDLE')).toBe('idle');
    expect(mapControlStateToVisualCue('HUMAN_PAUSED_EDIT')).toBe('idle');
  });
});

describe('200ms HandoffBlender & slerpQuat Math Guards', () => {
  it('smoothly interpolates body poses over 200ms and settles at target', () => {
    const blender = new HandoffBlender();
    blender.start({
      nowMs: 1000,
      fromBodies: [makeBody('slider', 0.0)],
      fromAuthority: 'preview',
      toAuthority: 'native',
      durationMs: 200,
      resetActionChunk: true,
    });

    const atStart = blender.blendPoses([makeBody('slider', 1.0)], 1000);
    expect(atStart[0]!.pos[0]).toBeCloseTo(0.0, 5);

    const atMid = blender.blendPoses([makeBody('slider', 1.0)], 1100);
    expect(atMid[0]!.pos[0]).toBeCloseTo(smoothstep01(0.5), 5);
    expect(blender.getState(1100).active).toBe(true);
    expect(blender.getState(1100).remainingMs).toBe(100);

    const atEnd = blender.blendPoses([makeBody('slider', 1.0)], 1200);
    expect(atEnd[0]!.pos[0]).toBeCloseTo(1.0, 5);
    expect(blender.getState(1200).active).toBe(false);
  });

  it('guards slerpQuat against zero-norm, near-zero, and NaN quaternions without NaN output', () => {
    expect(slerpQuat([0, 0, 0, 0], [0, 0, 0, 0], 0.5)).toEqual([0, 0, 0, 1]);
    expect(slerpQuat([1e-12, 0, 0, 0], [0, 0, 0, 1], 0.5)).toEqual([0, 0, 0, 1]);
    expect(slerpQuat([Number.NaN, 0, 0, 1], [0, 0, 0, 1], 0.5)).toEqual([0, 0, 0, 1]);

    const q = slerpQuat([0, 0, 0, 1], [0, 0, Math.sin(Math.PI / 4), Math.cos(Math.PI / 4)], 0.5);
    expect(Math.hypot(q[0], q[1], q[2], q[3])).toBeCloseTo(1.0, 5);
    expect(q[2]).toBeGreaterThan(0.35);
  });
});

describe('ActuaWsClient Provenance, Arbiter State Machine & Socket Lifecycle', () => {
  it('enforces Risk R1: never allows native authority offline or without platform_tag (P1-3)', () => {
    expect(resolveHonestAuthority('native', false, 'linux-x86_64-mj4.2.0')).toEqual({
      authority: 'preview',
      platformTag: null,
    });
    expect(resolveHonestAuthority('native', true, '')).toEqual({
      authority: 'preview',
      platformTag: null,
    });
    expect(resolveHonestAuthority('native', true, 'linux-x86_64-mj4.2.0')).toEqual({
      authority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
    });

    let fakeNow = 1000;
    const client = new ActuaWsClient({ now: () => fakeNow });
    // Offline simulated blend must NEVER set authority to 'native'
    client.beginSimulatedBlend([makeBody('slider', 0)], 200);
    expect(client.getSnapshot().authority).toBe('preview');
    expect(client.getSnapshot().handoff.simulated).toBe(true);
    expect(client.getSnapshot().controlState).toBe('HANDOFF_BLENDING');

    // Even direct beginHandoff('native') while offline stays 'preview'
    client.beginHandoff({
      fromBodies: [makeBody('slider', 0)],
      fromAuthority: 'preview',
      toAuthority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
    });
    expect(client.getSnapshot().authority).toBe('preview');

    // Completing 200ms simulated blend returns to preview + POLICY_AUTONOMOUS
    fakeNow = 1250;
    expect(client.getSnapshot().authority).toBe('preview');
    expect(client.getSnapshot().controlState).toBe('POLICY_AUTONOMOUS');
  });

  it('completes session_hello 200ms blend automatically and cancels handoff on FAULT_ESTOP/HUMAN_TAKEOVER/disconnect (P1-4)', () => {
    let fakeNow = 2000;
    let lastSocket: MockWebSocket | null = null;
    const statuses: WsClientSnapshot[] = [];

    const client = new ActuaWsClient({
      now: () => fakeNow,
      wsFactory: () => {
        lastSocket = new MockWebSocket();
        return lastSocket;
      },
    });
    client.setListeners({ onStatusChange: (s) => statuses.push(s) });
    client.setPreviewBodies([makeBody('slider', 0.0)]);
    client.connect();
    lastSocket!.open();

    // session_hello switches preview -> native with valid platform_tag and triggers 200ms blend
    lastSocket!.receive({
      type: 'session_hello',
      protocol_ver: '0.1.0',
      session_id: 's1',
      scene_id: 'scene_a_inclined_plane',
      scene_name: 'a',
      authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      dt_ns: 2_000_000,
      duration_s: 5,
      control_state: 'POLICY_AUTONOMOUS',
      active_branch_id: 'main',
    });
    expect(client.getSnapshot().authority).toBe('native');
    expect(client.getSnapshot().controlState).toBe('HANDOFF_BLENDING');

    // After 200ms, blendBodies/getSnapshot auto-completes HANDOFF_BLENDING and emits status
    const countBeforeEnd = statuses.length;
    fakeNow = 2250;
    client.blendBodies([makeBody('slider', 1.0)]);
    expect(client.getSnapshot().controlState).toBe('POLICY_AUTONOMOUS');
    expect(statuses.length).toBeGreaterThan(countBeforeEnd);

    // Start a new blend and interrupt immediately with FAULT_ESTOP -> handoff must cancel
    lastSocket!.receive({
      type: 'control_state_change',
      prev_state: 'POLICY_AUTONOMOUS',
      new_state: 'HANDOFF_BLENDING',
      sim_step: 10,
      reset_action_chunk: true,
      blend_duration_ms: 200,
    });
    expect(client.handoff.isActive()).toBe(true);

    lastSocket!.receive({
      type: 'control_state_change',
      prev_state: 'HANDOFF_BLENDING',
      new_state: 'FAULT_ESTOP',
      sim_step: 11,
      reset_action_chunk: true,
      blend_duration_ms: 0,
    });
    expect(client.handoff.isActive()).toBe(false);
    expect(client.getSnapshot().controlState).toBe('FAULT_ESTOP');

    // Start blend again -> setLocalControlState('HUMAN_TAKEOVER') cancels handoff
    lastSocket!.receive({
      type: 'control_state_change',
      prev_state: 'FAULT_ESTOP',
      new_state: 'HANDOFF_BLENDING',
      sim_step: 12,
      reset_action_chunk: true,
      blend_duration_ms: 200,
    });
    expect(client.handoff.isActive()).toBe(true);
    client.setLocalControlState('HUMAN_TAKEOVER');
    expect(client.handoff.isActive()).toBe(false);
    expect(client.getSnapshot().controlState).toBe('HUMAN_TAKEOVER');

    // Start blend again -> disconnectToOfflineDemo cancels handoff and downgrades to preview
    client.beginHandoff({
      fromBodies: [makeBody('slider', 0)],
      fromAuthority: 'native',
      toAuthority: 'native',
      platformTag: 'linux-x86_64-mj4.2.0',
    });
    expect(client.handoff.isActive()).toBe(true);
    client.disconnectToOfflineDemo();
    expect(client.handoff.isActive()).toBe(false);
    expect(client.getSnapshot().authority).toBe('preview');
    expect(client.getSnapshot().status).toBe('offline_demo');
  });

  it('drops malformed WS frames with counter & isolates stale sockets on concurrent connect() (P1-6)', () => {
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});
    const sockets: MockWebSocket[] = [];
    const client = new ActuaWsClient({
      wsFactory: () => {
        const s = new MockWebSocket();
        sockets.push(s);
        return s;
      },
    });

    client.connect('ws://127.0.0.1:7310/ws/a');
    const firstSocket = sockets[0]!;

    // Concurrent connect() before first socket finishes
    client.connect('ws://127.0.0.1:7310/ws/b');
    const secondSocket = sockets[1]!;
    expect(firstSocket.closedCount).toBe(1);
    expect(firstSocket.onclose).toBeNull();
    expect(firstSocket.onmessage).toBeNull();

    secondSocket.open();
    expect(client.isLiveConnected()).toBe(true);

    // Malformed payloads are dropped safely without throwing
    secondSocket.receiveRaw(12345);
    secondSocket.receiveRaw('{bad json');
    secondSocket.receive({ type: 'pose_frame', sim_step: 1 });
    expect(client.getDroppedMessageCount()).toBe(3);
    expect(client.isLiveConnected()).toBe(true);

    // Stale firstSocket failing/closing after replacement does not disconnect secondSocket
    firstSocket.failAndClose();
    expect(client.isLiveConnected()).toBe(true);
    expect(client.getSnapshot().status).toBe('connected');

    warnSpy.mockRestore();
  });

  it('gracefully downgrades to offline_demo after bounded reconnect retries', () => {
    vi.useFakeTimers();
    const sockets: MockWebSocket[] = [];
    const client = new ActuaWsClient({
      maxReconnectAttempts: 2,
      baseReconnectDelayMs: 50,
      wsFactory: () => {
        const s = new MockWebSocket();
        sockets.push(s);
        return s;
      },
    });

    client.connect();
    sockets[0]!.failAndClose();
    expect(client.getSnapshot().status).toBe('reconnecting');

    vi.advanceTimersByTime(50);
    sockets[1]!.failAndClose();
    expect(client.getSnapshot().status).toBe('reconnecting');

    vi.advanceTimersByTime(100);
    sockets[2]!.failAndClose();
    expect(client.getSnapshot().status).toBe('offline_demo');
    expect(client.getSnapshot().authority).toBe('preview');
    vi.useRealTimers();
  });
});

describe('Phase 2 (M2) WS Protocol Backward Compatibility & New Embodied Frames', () => {
  const validPngB64 = 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=';

  it('remains 100% backward compatible with all 8 M1 server messages and 4 client messages', () => {
    // 4 M1 client -> server messages
    expect(
      JSON.parse(
        encodeClientMessage({
          type: 'client_hello',
          client_id: 'c1',
          protocol_ver: '0.2.0',
          capabilities: {
            supports_handoff_blending: true,
            default_handoff_blend_ms: 200,
            supports_human_perturb: true,
          },
        })
      ).type
    ).toBe('client_hello');
    expect(
      JSON.parse(encodeClientMessage({ type: 'playback_cmd', action: 'play', branch_id: 'main' })).type
    ).toBe('playback_cmd');
    expect(
      JSON.parse(
        encodeClientMessage({
          type: 'intervene_cmd',
          action: 'fork',
          branch: 'main',
          at_step: 10,
          actor: 'human:web_viewport',
        })
      ).type
    ).toBe('intervene_cmd');
    expect(JSON.parse(encodeClientMessage({ type: 'ping', client_ts_ms: 1234 })).type).toBe('ping');

    // 8 M1 server -> studio messages
    const m1Samples = [
      {
        type: 'session_hello',
        protocol_ver: '0.1.0',
        session_id: 's1',
        scene_id: 'scene_a_inclined_plane',
        scene_name: 'a',
        authority: 'preview',
        dt_ns: 2_000_000,
        duration_s: 5.0,
        control_state: 'IDLE',
        active_branch_id: 'main',
      },
      {
        type: 'pose_frame',
        sim_step: 1,
        sim_time_ns: 2_000_000,
        branch_id: 'main',
        authority: 'preview',
        control_state: 'POLICY_AUTONOMOUS',
        bodies: [makeBody('slider', 0)],
        contacts: [],
        telemetry: validTelemetry,
      },
      {
        type: 'timeline_sync',
        active_branch_id: 'main',
        compare_branch_id: null,
        branches: [
          {
            id: 'main',
            name: 'main',
            parent_id: null,
            fork_step: 0,
            fork_time_s: 0,
            origin: 'baseline',
            params: { friction: 0.25 },
            perturbations: [],
            takeover_spans: [],
            markers: [],
          },
        ],
        events: [],
      },
      {
        type: 'control_state_change',
        prev_state: 'IDLE',
        new_state: 'POLICY_AUTONOMOUS',
        sim_step: 1,
        reset_action_chunk: false,
        blend_duration_ms: 200,
      },
      {
        type: 'authority_handoff',
        from_authority: 'preview',
        to_authority: 'native',
        platform_tag: 'linux-x86_64-mj4.2.0',
        sim_step: 2,
        blend_duration_ms: 200,
        authoritative_bodies: [makeBody('slider', 0.1)],
      },
      {
        type: 'event_appended',
        event: {
          event_id: 'e1',
          step: 2,
          t_s: 0.02,
          branch_id: 'main',
          actor: 'agent',
          actor_label: 'Agent',
          category: 'agent',
          kind: 'define_commit',
          title: 'OK',
          description: 'OK',
        },
      },
      {
        type: 'lint_diagnostics',
        committed: true,
        rolled_back: false,
        diagnostics: [],
      },
      {
        type: 'pong',
        client_ts_ms: 10,
        server_ts_ms: 12,
      },
    ];

    for (const sample of m1Samples) {
      const decoded = decodeServerMessage(JSON.stringify(sample));
      expect(decoded?.type).toBe(sample.type);
    }
  });

  it('decodes valid camera_pip_frame, joint_telemetry_frame, and policy_status messages', () => {
    const camMsg = decodeServerMessage(
      JSON.stringify({
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'depth16_png_b64',
        width: 224,
        height: 224,
        sim_step: 42,
        sim_time_ns: 84_000_000,
        data_b64: validPngB64,
        depth_min_m: 0.03,
        depth_max_m: 1.5,
      })
    );
    expect(camMsg?.type).toBe('camera_pip_frame');

    const jointMsg = decodeServerMessage(
      JSON.stringify({
        type: 'joint_telemetry_frame',
        sim_step: 42,
        sim_time_ns: 84_000_000,
        joints: [
          {
            name: 'shoulder_lift',
            pos_rad: 0.45,
            vel_rad_s: -0.12,
            torque_nm: 10.5,
            torque_limit_nm: 12.0,
            limit_min_rad: -1.57,
            limit_max_rad: 1.57,
          },
        ],
        ee_pos_err_m: 0.0125,
        grasp_slip_detected: true,
        stage_progress: 0.65,
      })
    );
    expect(jointMsg?.type).toBe('joint_telemetry_frame');

    const policyMsg = decodeServerMessage(
      JSON.stringify({
        type: 'policy_status',
        policy_name: 'pi0-fast-v2',
        connected: true,
        control_hz: 20,
        p99_latency_ms: 14.8,
        clock_mode: 'lockstep',
        action_chunk_len: 16,
        action_chunk_idx: 3,
        reset_action_chunk_count: 1,
      })
    );
    expect(policyMsg?.type).toBe('policy_status');
  });

  it('rejects malformed, out-of-range, non-finite, or bad-enum M2 payloads safely', () => {
    const invalidPayloads = [
      // camera_pip_frame: XSS camera_id
      {
        type: 'camera_pip_frame',
        camera_id: '<img src=x>',
        encoding: 'rgb8_png_b64',
        width: 224,
        height: 224,
        sim_step: 1,
        sim_time_ns: 1000,
        data_b64: validPngB64,
      },
      // camera_pip_frame: invalid encoding enum
      {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'svg_xml',
        width: 224,
        height: 224,
        sim_step: 1,
        sim_time_ns: 1000,
        data_b64: validPngB64,
      },
      // camera_pip_frame: bad base64 characters / injection
      {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'jpeg_b64',
        width: 224,
        height: 224,
        sim_step: 1,
        sim_time_ns: 1000,
        data_b64: 'javascript:alert(1)',
      },
      // camera_pip_frame: depth_max_m <= depth_min_m
      {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'depth16_png_b64',
        width: 224,
        height: 224,
        sim_step: 1,
        sim_time_ns: 1000,
        data_b64: validPngB64,
        depth_min_m: 1.5,
        depth_max_m: 1.0,
      },
      // camera_pip_frame: non-positive width
      {
        type: 'camera_pip_frame',
        camera_id: 'wrist',
        encoding: 'rgb8_png_b64',
        width: 0,
        height: 224,
        sim_step: 1,
        sim_time_ns: 1000,
        data_b64: validPngB64,
      },
      // joint_telemetry_frame: torque_limit_nm <= 0
      {
        type: 'joint_telemetry_frame',
        sim_step: 1,
        sim_time_ns: 1000,
        joints: [
          {
            name: 'j1',
            pos_rad: 0,
            vel_rad_s: 0,
            torque_nm: 1,
            torque_limit_nm: 0,
            limit_min_rad: -1,
            limit_max_rad: 1,
          },
        ],
        ee_pos_err_m: 0.01,
        grasp_slip_detected: false,
        stage_progress: 0.5,
      },
      // joint_telemetry_frame: limit_max_rad <= limit_min_rad
      {
        type: 'joint_telemetry_frame',
        sim_step: 1,
        sim_time_ns: 1000,
        joints: [
          {
            name: 'j1',
            pos_rad: 0,
            vel_rad_s: 0,
            torque_nm: 1,
            torque_limit_nm: 5,
            limit_min_rad: 1,
            limit_max_rad: -1,
          },
        ],
        ee_pos_err_m: 0.01,
        grasp_slip_detected: false,
        stage_progress: 0.5,
      },
      // joint_telemetry_frame: stage_progress out of [0, 1]
      {
        type: 'joint_telemetry_frame',
        sim_step: 1,
        sim_time_ns: 1000,
        joints: [],
        ee_pos_err_m: 0.01,
        grasp_slip_detected: false,
        stage_progress: 1.25,
      },
      // policy_status: bad clock_mode enum
      {
        type: 'policy_status',
        policy_name: 'pi0',
        connected: true,
        control_hz: 20,
        p99_latency_ms: 10,
        clock_mode: 'free_run',
        action_chunk_len: 16,
        action_chunk_idx: 0,
        reset_action_chunk_count: 0,
      },
      // policy_status: action_chunk_len <= 0
      {
        type: 'policy_status',
        policy_name: 'pi0',
        connected: true,
        control_hz: 20,
        p99_latency_ms: 10,
        clock_mode: 'paced',
        action_chunk_len: 0,
        action_chunk_idx: 0,
        reset_action_chunk_count: 0,
      },
    ];

    for (const payload of invalidPayloads) {
      expect(decodeServerMessage(JSON.stringify(payload))).toBeNull();
    }

    // Non-finite numeric overflow in joint_telemetry_frame
    expect(
      decodeServerMessage(
        '{"type":"joint_telemetry_frame","sim_step":1,"sim_time_ns":1000,"joints":[],"ee_pos_err_m":1e309,"grasp_slip_detected":false,"stage_progress":0.5}'
      )
    ).toBeNull();
  });

  it('stores latest M2 frames in ActuaWsClient, counts malformed drops, and clears state on disconnect', () => {
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});
    let socket: MockWebSocket | null = null;
    const receivedCams: string[] = [];
    let receivedJoints = 0;
    let receivedPolicy = 0;

    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockWebSocket();
        return socket;
      },
    });
    client.setListeners({
      onCameraPipFrame: (f) => receivedCams.push(f.camera_id),
      onJointTelemetryFrame: () => {
        receivedJoints += 1;
      },
      onPolicyStatus: () => {
        receivedPolicy += 1;
      },
    });

    client.connect();
    socket!.open();

    socket!.receive({
      type: 'camera_pip_frame',
      camera_id: 'wrist',
      encoding: 'rgb8_png_b64',
      width: 224,
      height: 224,
      sim_step: 5,
      sim_time_ns: 10_000_000,
      data_b64: validPngB64,
    });
    socket!.receive({
      type: 'camera_pip_frame',
      camera_id: 'third_person',
      encoding: 'jpeg_b64',
      width: 320,
      height: 240,
      sim_step: 5,
      sim_time_ns: 10_000_000,
      data_b64: validPngB64,
    });
    socket!.receive({
      type: 'joint_telemetry_frame',
      sim_step: 5,
      sim_time_ns: 10_000_000,
      joints: [
        {
          name: 'gripper',
          pos_rad: 0.4,
          vel_rad_s: 0.1,
          torque_nm: 6.2,
          torque_limit_nm: 6.0,
          limit_min_rad: 0,
          limit_max_rad: 1.1,
        },
      ],
      ee_pos_err_m: 0.014,
      grasp_slip_detected: true,
      stage_progress: 0.45,
    });
    socket!.receive({
      type: 'policy_status',
      policy_name: 'pi0-fast',
      connected: true,
      control_hz: 20,
      p99_latency_ms: 15.2,
      clock_mode: 'lockstep',
      action_chunk_len: 16,
      action_chunk_idx: 7,
      reset_action_chunk_count: 2,
    });

    // Malformed M2 frame increments droppedMessages without throwing
    socket!.receive({
      type: 'policy_status',
      policy_name: 'pi0-fast',
      connected: true,
      control_hz: -5,
      p99_latency_ms: 10,
      clock_mode: 'bad_mode',
      action_chunk_len: 16,
      action_chunk_idx: 0,
      reset_action_chunk_count: 0,
    });

    expect(receivedCams).toEqual(['wrist', 'third_person']);
    expect(receivedJoints).toBe(1);
    expect(receivedPolicy).toBe(1);
    expect(client.getDroppedMessageCount()).toBe(1);
    expect(client.getLatestCameraPipFrame('wrist')?.width).toBe(224);
    expect(client.getLatestCameraPipFrame('third_person')?.encoding).toBe('jpeg_b64');
    expect(client.getLatestJointTelemetry()?.grasp_slip_detected).toBe(true);
    expect(client.getLatestPolicyStatus()?.action_chunk_idx).toBe(7);

    // Switching back to offline demo clears all live embodied state
    client.disconnectToOfflineDemo();
    expect(client.getLatestCameraPipFrame('wrist')).toBeNull();
    expect(client.getLatestCameraPipFrames().size).toBe(0);
    expect(client.getLatestJointTelemetry()).toBeNull();
    expect(client.getLatestPolicyStatus()).toBeNull();

    warnSpy.mockRestore();
  });

  it('P1-1: preserves both RGB and Depth frames for the same camera_id without overwriting', () => {
    let socket: MockWebSocket | null = null;
    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockWebSocket();
        return socket;
      },
    });
    client.connect();
    socket!.open();

    // Same camera_id ('wrist') pushes RGB followed immediately by Depth
    socket!.receive({
      type: 'camera_pip_frame',
      camera_id: 'wrist',
      encoding: 'rgb8_png_b64',
      width: 224,
      height: 224,
      sim_step: 10,
      sim_time_ns: 20_000_000,
      data_b64: validPngB64,
    });
    socket!.receive({
      type: 'camera_pip_frame',
      camera_id: 'wrist',
      encoding: 'depth16_png_b64',
      width: 224,
      height: 224,
      sim_step: 10,
      sim_time_ns: 20_000_000,
      data_b64: validPngB64,
      depth_min_m: 0.03,
      depth_max_m: 1.5,
    });

    expect(client.getLatestCameraPipFrames().size).toBe(2);
    expect(client.getLatestCameraPipFrame('wrist', 'color')?.encoding).toBe('rgb8_png_b64');
    expect(client.getLatestCameraPipFrame('wrist', 'depth')?.encoding).toBe('depth16_png_b64');
    // Default getter remains backward compatible
    expect(client.getLatestCameraPipFrame('wrist')?.encoding).toBe('rgb8_png_b64');
  });
});

describe('Phase 3 (M3) WS 0.3.0 Protocol: drag_ik_target, export_dataset, human_diff_ready & export_result', () => {
  it('declares STUDIO_PROTOCOL_VERSION === 0.4.0 and sends M3/v0.2 capabilities in client_hello', () => {
    expect(STUDIO_PROTOCOL_VERSION).toBe('0.4.0');
    let socket: MockWebSocket | null = null;
    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockWebSocket();
        return socket;
      },
    });
    client.connect();
    socket!.open();

    const hello = JSON.parse(socket!.sent[0]!);
    expect(hello).toMatchObject({
      type: 'client_hello',
      protocol_ver: '0.4.0',
      capabilities: {
        supports_handoff_blending: true,
        default_handoff_blend_ms: 200,
        supports_human_perturb: true,
        supports_drag_ik: true,
        supports_dataset_export: true,
        supports_scene_graph: true,
      },
    });
  });

  it('validates & constructs drag_ik_target (quaternion normalization, zero-norm guard, clamping, whitelist) and export_dataset', () => {
    // Valid drag_ik_target with unnormalized quaternion & out-of-range gripper -> normalized + clamped
    const validIk = buildDragIkTargetCmd({
      target_pos: [0.24, 0.31, -0.05],
      target_quat: [0, 0, 2, 2],
      gripper_open: 1.4,
      max_linear_vel_m_s: 0.4,
      source: 'mouse_gizmo',
    });
    expect(validIk).not.toBeNull();
    expect(validIk!.gripper_open).toBe(1);
    const norm = Math.hypot(...validIk!.target_quat);
    expect(norm).toBeCloseTo(1.0, 6);

    // Zero-norm quaternion guard -> identity [0, 0, 0, 1]
    const zeroQuatIk = buildDragIkTargetCmd({
      target_pos: [0.1, 0.2, 0.3],
      target_quat: [0, 0, 0, 0],
      gripper_open: -0.25,
      max_linear_vel_m_s: 0.35,
      source: 'keyboard',
    });
    expect(zeroQuatIk).not.toBeNull();
    expect(zeroQuatIk!.target_quat).toEqual([0, 0, 0, 1]);
    expect(zeroQuatIk!.gripper_open).toBe(0);

    // Invalid drag_ik_target payloads are rejected
    expect(
      buildDragIkTargetCmd({
        target_pos: [Number.NaN, 0.2, 0.3],
        target_quat: [0, 0, 0, 1],
        gripper_open: 0.5,
        max_linear_vel_m_s: 0.3,
        source: 'gamepad',
      })
    ).toBeNull();
    expect(
      buildDragIkTargetCmd({
        target_pos: [0.1, 0.2, 0.3],
        target_quat: [0, 0, 0, 1],
        gripper_open: 0.5,
        max_linear_vel_m_s: 0,
        source: 'gamepad',
      })
    ).toBeNull();
    expect(
      buildDragIkTargetCmd({
        target_pos: [0.1, 0.2, 0.3],
        target_quat: [0, 0, 0, 1],
        gripper_open: 0.5,
        max_linear_vel_m_s: 0.3,
        source: 'spacemouse_evil' as unknown as 'gamepad',
      })
    ).toBeNull();

    // Valid export_dataset commands
    for (const format of ['lerobot', 'rlds', 'actuabundle'] as const) {
      const cmd = buildExportDatasetCmd({
        format,
        branch_id: 'branch/push-mug@1.20s',
        include_cameras: true,
      });
      expect(cmd).toEqual({
        type: 'export_dataset',
        format,
        branch_id: 'branch/push-mug@1.20s',
        include_cameras: true,
      });
    }

    // Invalid export_dataset payloads rejected
    expect(
      buildExportDatasetCmd({
        format: 'hdf5_invalid' as unknown as 'lerobot',
        branch_id: 'main',
        include_cameras: true,
      })
    ).toBeNull();
    expect(
      buildExportDatasetCmd({
        format: 'lerobot',
        branch_id: '../etc/passwd',
        include_cameras: true,
      })
    ).toBeNull();
    expect(
      buildExportDatasetCmd({
        format: 'rlds',
        branch_id: '<script>alert(1)</script>',
        include_cameras: false,
      })
    ).toBeNull();
  });

  it('decodes valid human_diff_ready and export_result frames and drops malformed M3 payloads', () => {
    const validDiff = decodeServerMessage(
      JSON.stringify({
        type: 'human_diff_ready',
        diff_id: 'diff_0042',
        intervention_kind: 'human_takeover',
        entity: 'robot_arm',
        step_range: [270, 366],
        delta_summary: 'Re-aligned EE +58mm and closed gripper cleanly.',
        metric_deltas: { ee_disp_mm: 58.2, grasp_success: 1 },
        token_estimate: 162,
        cause_summary: 'Cup displaced by human push; takeover restored grasp alignment.',
      })
    );
    expect(validDiff?.type).toBe('human_diff_ready');

    const validExportOk = decodeServerMessage(
      JSON.stringify({
        type: 'export_result',
        format: 'lerobot',
        ok: true,
        output_path: '/workspace/exports/ep_001.parquet',
        episode_steps: 600,
        human_intervention_steps: 96,
        sha256: 'a'.repeat(64),
      })
    );
    expect(validExportOk?.type).toBe('export_result');

    const validExportFail = decodeServerMessage(
      JSON.stringify({
        type: 'export_result',
        format: 'rlds',
        ok: false,
        output_path: '',
        episode_steps: 0,
        human_intervention_steps: 0,
        sha256: '',
        error: 'Disk full',
      })
    );
    expect(validExportFail?.type).toBe('export_result');

    // Invalid human_diff_ready & export_result payloads
    const oversizedMetrics: Record<string, number> = {};
    for (let i = 0; i < 40; i++) oversizedMetrics[`m_${i}`] = i;

    const invalidM3Payloads = [
      // inverted step_range
      {
        type: 'human_diff_ready',
        diff_id: 'diff_1',
        intervention_kind: 'drag_perturb',
        entity: 'ceramic_mug',
        step_range: [200, 100],
        delta_summary: 'ok',
        metric_deltas: {},
        token_estimate: 50,
        cause_summary: 'ok',
      },
      // non-integer step_range
      {
        type: 'human_diff_ready',
        diff_id: 'diff_1',
        intervention_kind: 'drag_perturb',
        entity: 'ceramic_mug',
        step_range: [10.5, 20],
        delta_summary: 'ok',
        metric_deltas: {},
        token_estimate: 50,
        cause_summary: 'ok',
      },
      // unsafe diff_id
      {
        type: 'human_diff_ready',
        diff_id: '<img src=x>',
        intervention_kind: 'drag_perturb',
        entity: 'ceramic_mug',
        step_range: [10, 20],
        delta_summary: 'ok',
        metric_deltas: {},
        token_estimate: 50,
        cause_summary: 'ok',
      },
      // too many metric_deltas keys
      {
        type: 'human_diff_ready',
        diff_id: 'diff_1',
        intervention_kind: 'drag_perturb',
        entity: 'ceramic_mug',
        step_range: [10, 20],
        delta_summary: 'ok',
        metric_deltas: oversizedMetrics,
        token_estimate: 50,
        cause_summary: 'ok',
      },
      // negative token_estimate
      {
        type: 'human_diff_ready',
        diff_id: 'diff_1',
        intervention_kind: 'drag_perturb',
        entity: 'ceramic_mug',
        step_range: [10, 20],
        delta_summary: 'ok',
        metric_deltas: { dx: 1 },
        token_estimate: -5,
        cause_summary: 'ok',
      },
      // export_result bad format enum
      {
        type: 'export_result',
        format: 'zip',
        ok: true,
        output_path: '/tmp/out.zip',
        episode_steps: 100,
        human_intervention_steps: 10,
        sha256: 'b'.repeat(64),
      },
      // export_result ok=true with invalid sha256
      {
        type: 'export_result',
        format: 'actuabundle',
        ok: true,
        output_path: '/tmp/ep.actuabundle',
        episode_steps: 100,
        human_intervention_steps: 10,
        sha256: 'not-a-valid-hex!',
      },
      // export_result negative episode_steps
      {
        type: 'export_result',
        format: 'lerobot',
        ok: true,
        output_path: '/tmp/ep.parquet',
        episode_steps: -1,
        human_intervention_steps: 0,
        sha256: 'c'.repeat(64),
      },
    ];

    for (const bad of invalidM3Payloads) {
      expect(decodeServerMessage(JSON.stringify(bad))).toBeNull();
    }

    // Non-finite metric_deltas value via raw JSON overflow
    expect(
      decodeServerMessage(
        '{"type":"human_diff_ready","diff_id":"d1","intervention_kind":"drag_perturb","entity":"cup","step_range":[1,2],"delta_summary":"s","metric_deltas":{"dx":1e309},"token_estimate":10,"cause_summary":"c"}'
      )
    ).toBeNull();
  });

  it('sends drag_ik_target & export_dataset via ActuaWsClient, dispatches callbacks, counts drops, and clears state on disconnect', () => {
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});
    let socket: MockWebSocket | null = null;
    const diffs: string[] = [];
    const exports: string[] = [];

    const client = new ActuaWsClient({
      wsFactory: () => {
        socket = new MockWebSocket();
        return socket;
      },
    });
    client.setListeners({
      onHumanDiffReady: (d) => diffs.push(d.diff_id),
      onExportResult: (r) => exports.push(`${r.format}:${r.ok}`),
    });

    // Offline sends return false safely
    expect(
      client.sendDragIkTarget({
        target_pos: [0.2, 0.3, 0.1],
        target_quat: [0, 0, 0, 1],
        gripper_open: 0.5,
        max_linear_vel_m_s: 0.35,
        source: 'keyboard',
      })
    ).toBe(false);
    expect(
      client.sendExportDataset({
        format: 'lerobot',
        branch_id: 'main',
        include_cameras: true,
      })
    ).toBe(false);

    client.connect();
    socket!.open();

    // Valid live sends succeed and transmit normalized payloads
    expect(
      client.sendDragIkTarget({
        target_pos: [0.2, 0.3, 0.1],
        target_quat: [0, 0, 0, 0],
        gripper_open: 2.0,
        max_linear_vel_m_s: 0.35,
        source: 'mouse_gizmo',
      })
    ).toBe(true);
    const sentIk = JSON.parse(socket!.sent.at(-1)!);
    expect(sentIk).toEqual({
      type: 'drag_ik_target',
      target_pos: [0.2, 0.3, 0.1],
      target_quat: [0, 0, 0, 1],
      gripper_open: 1,
      max_linear_vel_m_s: 0.35,
      source: 'mouse_gizmo',
    });

    expect(
      client.sendExportDataset({
        format: 'actuabundle',
        branch_id: 'b_push_mug',
        include_cameras: false,
      })
    ).toBe(true);
    const sentExp = JSON.parse(socket!.sent.at(-1)!);
    expect(sentExp).toEqual({
      type: 'export_dataset',
      format: 'actuabundle',
      branch_id: 'b_push_mug',
      include_cameras: false,
    });

    // Incoming valid human_diff_ready & export_result
    socket!.receive({
      type: 'human_diff_ready',
      diff_id: 'diff_99',
      intervention_kind: 'human_takeover',
      entity: 'robot_arm',
      step_range: [100, 180],
      delta_summary: 'Aligned gripper.',
      metric_deltas: { ee_err_mm: -14.2 },
      token_estimate: 120,
      cause_summary: 'Human intervention resolved slip.',
    });
    socket!.receive({
      type: 'export_result',
      format: 'actuabundle',
      ok: true,
      output_path: '/tmp/run.actuabundle',
      episode_steps: 600,
      human_intervention_steps: 80,
      sha256: 'd'.repeat(64),
    });

    // Malformed M3 frame increments droppedMessages
    socket!.receive({
      type: 'human_diff_ready',
      diff_id: 'bad',
      intervention_kind: 'human_takeover',
      entity: 'robot_arm',
      step_range: [50, 10], // invalid inverted range
      delta_summary: 'bad',
      metric_deltas: {},
      token_estimate: 10,
      cause_summary: 'bad',
    });

    expect(diffs).toEqual(['diff_99']);
    expect(exports).toEqual(['actuabundle:true']);
    expect(client.getLatestHumanDiff()?.diff_id).toBe('diff_99');
    expect(client.getLatestExportResult()?.sha256).toBe('d'.repeat(64));
    expect(client.getDroppedMessageCount()).toBe(1);

    // Disconnect clears M3 state cleanly
    client.disconnectToOfflineDemo();
    expect(client.getLatestHumanDiff()).toBeNull();
    expect(client.getLatestExportResult()).toBeNull();

    warnSpy.mockRestore();
  });
});
