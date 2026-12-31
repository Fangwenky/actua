import { describe, expect, it, vi } from 'vitest';
import { HandoffBlender, slerpQuat, smoothstep01 } from '../src/protocol/handoff';
import {
  DEFAULT_HANDOFF_BLEND_MS,
  RigidBodyPose,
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
