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
import { ActuaWsClient, WebSocketLike } from '../src/protocol/wsClient';

class MockWebSocket implements WebSocketLike {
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

  failAndClose(): void {
    this.readyState = 3;
    this.onerror?.({});
    this.onclose?.({});
  }

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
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

describe('WS Protocol Types & Codec', () => {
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
  });
});

describe('200ms HandoffBlender', () => {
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

  it('normalizes quaternion slerp output', () => {
    const q = slerpQuat([0, 0, 0, 1], [0, 0, Math.sin(Math.PI / 4), Math.cos(Math.PI / 4)], 0.5);
    const len = Math.hypot(q[0], q[1], q[2], q[3]);
    expect(len).toBeCloseTo(1.0, 5);
    expect(q[2]).toBeGreaterThan(0.35);
  });
});

describe('ActuaWsClient', () => {
  it('completes handshake, blends 200ms authority handoff, and sends intervention commands', () => {
    let fakeNow = 5000;
    let lastSocket: MockWebSocket | null = null;
    const client = new ActuaWsClient({
      url: 'ws://127.0.0.1:7310/ws/studio',
      now: () => fakeNow,
      wsFactory: () => {
        lastSocket = new MockWebSocket();
        return lastSocket;
      },
    });

    const receivedFrames: RigidBodyPose[][] = [];
    client.setListeners({
      onPoseFrame: (frame) => receivedFrames.push(frame.bodies),
    });
    client.setPreviewBodies([makeBody('slider', 0.0)]);
    client.connect();
    expect(lastSocket).not.toBeNull();
    lastSocket!.open();

    expect(client.isLiveConnected()).toBe(true);
    expect(JSON.parse(lastSocket!.sent[0]!)).toMatchObject({ type: 'client_hello' });

    lastSocket!.receive({
      type: 'authority_handoff',
      from_authority: 'preview',
      to_authority: 'native',
      platform_tag: 'linux-x86_64-mj4.2.0',
      sim_step: 42,
      blend_duration_ms: 200,
      reset_action_chunk: true,
      authoritative_bodies: [makeBody('slider', 1.0)],
    });

    expect(client.getSnapshot().authority).toBe('native');
    expect(client.getSnapshot().controlState).toBe('HANDOFF_BLENDING');

    // Halfway through 200ms handoff blend
    fakeNow = 5100;
    lastSocket!.receive({
      type: 'pose_frame',
      sim_step: 48,
      sim_time_ns: 400_000_000,
      branch_id: 'main',
      authority: 'native',
      control_state: 'HANDOFF_BLENDING',
      bodies: [makeBody('slider', 1.0)],
      contacts: [],
      telemetry: {
        contact_force_n: 5,
        speed_mps: 1,
        mechanical_energy_j: 2,
        kinetic_energy_j: 1,
        potential_energy_j: 1,
        stability_margin_pct: 95,
        tilt_deg: 0,
        grasp_progress_pct: 0,
        slip_detected: false,
      },
    });
    expect(receivedFrames[0]![0]!.pos[0]).toBeCloseTo(0.5, 4);

    // Send intervention over live socket
    const ok = client.sendIntervention({
      action: 'set_param',
      branch: 'main',
      at_step: 48,
      payload: { key: 'friction', value: 0.18 },
    });
    expect(ok).toBe(true);
    expect(JSON.parse(lastSocket!.sent[1]!)).toMatchObject({
      type: 'intervene_cmd',
      action: 'set_param',
    });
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
