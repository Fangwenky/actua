import { HandoffBlender, HandoffState } from './handoff';
import {
  ActorKind,
  AuthoritySource,
  ClientInterveneAction,
  ClientToServerMessage,
  ControlState,
  DEFAULT_HANDOFF_BLEND_MS,
  PlaybackAction,
  PoseFrameMsg,
  RigidBodyPose,
  STUDIO_PROTOCOL_VERSION,
  ServerToClientMessage,
  decodeServerMessage,
  encodeClientMessage,
} from './types';

export type WsConnectionStatus =
  | 'offline_demo'
  | 'connecting'
  | 'connected'
  | 'reconnecting';

export interface WebSocketLike {
  readonly readyState: number;
  onopen: ((ev: unknown) => void) | null;
  onclose: ((ev: unknown) => void) | null;
  onerror: ((ev: unknown) => void) | null;
  onmessage: ((ev: { data: unknown }) => void) | null;
  send(data: string): void;
  close(code?: number, reason?: string): void;
}

export type WebSocketFactory = (url: string) => WebSocketLike;

export interface WsClientSnapshot {
  status: WsConnectionStatus;
  url: string;
  authority: AuthoritySource;
  platformTag: string | null;
  controlState: ControlState;
  reconnectAttempt: number;
  lastError: string | null;
  handoff: HandoffState;
}

export interface WsClientListeners {
  onStatusChange?: (snapshot: WsClientSnapshot) => void;
  onMessage?: (msg: ServerToClientMessage) => void;
  onPoseFrame?: (frame: PoseFrameMsg) => void;
}

export interface ActuaWsClientOptions {
  url?: string;
  clientId?: string;
  maxReconnectAttempts?: number;
  baseReconnectDelayMs?: number;
  wsFactory?: WebSocketFactory;
  now?: () => number;
}

const WS_OPEN = 1;

/**
 * Live WebSocket client for actua-server with:
 * - Graceful offline demo fallback when no backend is available
 * - Exponential-backoff reconnect (bounded attempts before falling back)
 * - Automatic 200ms pose handoff blending when switching Preview <-> Native authority
 *   or exiting HUMAN_TAKEOVER via HANDOFF_BLENDING (reset_action_chunk=true)
 */
export class ActuaWsClient {
  private ws: WebSocketLike | null = null;
  private status: WsConnectionStatus = 'offline_demo';
  private url: string;
  private clientId: string;
  private authority: AuthoritySource = 'preview';
  private platformTag: string | null = null;
  private controlState: ControlState = 'POLICY_AUTONOMOUS';
  private reconnectAttempt = 0;
  private maxReconnectAttempts: number;
  private baseReconnectDelayMs: number;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private manualDisconnect = false;
  private lastError: string | null = null;
  private latestBodies: RigidBodyPose[] = [];
  private listeners: WsClientListeners = {};
  private wsFactory: WebSocketFactory;
  private now: () => number;
  public readonly handoff = new HandoffBlender();

  constructor(options: ActuaWsClientOptions = {}) {
    this.url = options.url ?? 'ws://127.0.0.1:7310/ws/studio';
    this.clientId = options.clientId ?? `actua-studio-${Math.random().toString(36).slice(2, 8)}`;
    this.maxReconnectAttempts = options.maxReconnectAttempts ?? 3;
    this.baseReconnectDelayMs = options.baseReconnectDelayMs ?? 1000;
    this.now = options.now ?? (() => Date.now());
    this.wsFactory =
      options.wsFactory ??
      ((targetUrl: string) => {
        if (typeof WebSocket === 'undefined') {
          throw new Error('WebSocket API is unavailable in this environment');
        }
        return new WebSocket(targetUrl) as unknown as WebSocketLike;
      });
  }

  setListeners(listeners: WsClientListeners): void {
    this.listeners = listeners;
  }

  getSnapshot(): WsClientSnapshot {
    const handoffState = this.handoff.getState(this.now());
    return {
      status: this.status,
      url: this.url,
      authority: this.authority,
      platformTag: this.platformTag,
      controlState: handoffState.active ? 'HANDOFF_BLENDING' : this.controlState,
      reconnectAttempt: this.reconnectAttempt,
      lastError: this.lastError,
      handoff: handoffState,
    };
  }

  setPreviewBodies(bodies: RigidBodyPose[]): void {
    this.latestBodies = bodies;
  }

  setLocalControlState(state: ControlState): void {
    this.controlState = state;
    this.emitStatus();
  }

  /**
   * Triggers a local 200ms handoff blend (e.g. Preview->Native or Human Takeover->Policy)
   */
  beginHandoff(options: {
    fromBodies: RigidBodyPose[];
    fromAuthority: AuthoritySource;
    toAuthority: AuthoritySource;
    durationMs?: number;
    resetActionChunk?: boolean;
  }): void {
    this.handoff.start({
      nowMs: this.now(),
      fromBodies: options.fromBodies,
      fromAuthority: options.fromAuthority,
      toAuthority: options.toAuthority,
      durationMs: options.durationMs ?? DEFAULT_HANDOFF_BLEND_MS,
      resetActionChunk: options.resetActionChunk ?? true,
    });
    this.authority = options.toAuthority;
    this.controlState = 'HANDOFF_BLENDING';
    this.emitStatus();
  }

  blendBodies(targetBodies: RigidBodyPose[]): RigidBodyPose[] {
    const wasBlending = this.controlState === 'HANDOFF_BLENDING';
    const blended = this.handoff.blendPoses(targetBodies, this.now());
    const state = this.handoff.getState(this.now());
    if (wasBlending && !state.active) {
      this.controlState = 'POLICY_AUTONOMOUS';
      this.emitStatus();
    }
    return blended;
  }

  connect(url?: string): void {
    if (url) this.url = url.trim();
    this.clearReconnectTimer();
    this.manualDisconnect = false;
    this.reconnectAttempt = 0;
    this.lastError = null;
    this.openSocket();
  }

  disconnectToOfflineDemo(): void {
    this.manualDisconnect = true;
    this.clearReconnectTimer();
    if (this.ws) {
      try {
        this.ws.close(1000, 'Switched to offline demo');
      } catch {
        // ignore close errors
      }
      this.ws = null;
    }
    this.status = 'offline_demo';
    this.authority = 'preview';
    this.platformTag = null;
    this.reconnectAttempt = 0;
    this.lastError = null;
    this.emitStatus();
  }

  isLiveConnected(): boolean {
    return this.status === 'connected' && this.ws !== null && this.ws.readyState === WS_OPEN;
  }

  send(msg: ClientToServerMessage): boolean {
    if (!this.isLiveConnected() || !this.ws) return false;
    try {
      this.ws.send(encodeClientMessage(msg));
      return true;
    } catch {
      return false;
    }
  }

  sendPlayback(
    action: PlaybackAction,
    branchId: string,
    extra: { step?: number; time_s?: number; speed?: number } = {}
  ): boolean {
    return this.send({
      type: 'playback_cmd',
      action,
      branch_id: branchId,
      ...extra,
    });
  }

  sendIntervention(params: {
    action: ClientInterveneAction;
    branch: string;
    at_step: number;
    actor?: ActorKind;
    target_branch?: string;
    entity?: string;
    payload?: Record<string, unknown>;
  }): boolean {
    return this.send({
      type: 'intervene_cmd',
      action: params.action,
      branch: params.branch,
      target_branch: params.target_branch,
      at_step: params.at_step,
      entity: params.entity,
      actor: params.actor ?? 'human:web_viewport',
      payload: params.payload,
    });
  }

  private openSocket(): void {
    this.status = this.reconnectAttempt > 0 ? 'reconnecting' : 'connecting';
    this.emitStatus();

    let socket: WebSocketLike;
    try {
      socket = this.wsFactory(this.url);
    } catch (err) {
      this.lastError = err instanceof Error ? err.message : 'Failed to create WebSocket';
      this.handleSocketFailure();
      return;
    }

    this.ws = socket;

    socket.onopen = () => {
      this.status = 'connected';
      this.reconnectAttempt = 0;
      this.lastError = null;
      this.emitStatus();

      this.send({
        type: 'client_hello',
        client_id: this.clientId,
        protocol_ver: STUDIO_PROTOCOL_VERSION,
        capabilities: {
          supports_handoff_blending: true,
          default_handoff_blend_ms: DEFAULT_HANDOFF_BLEND_MS,
          supports_human_perturb: true,
        },
      });
    };

    socket.onmessage = (ev) => {
      if (typeof ev.data !== 'string') return;
      const decoded = decodeServerMessage(ev.data);
      if (!decoded) return;
      this.handleServerMessage(decoded);
    };

    socket.onerror = () => {
      this.lastError = `Cannot reach ${this.url}`;
    };

    socket.onclose = () => {
      this.ws = null;
      if (this.manualDisconnect) return;
      this.handleSocketFailure();
    };
  }

  private handleServerMessage(msg: ServerToClientMessage): void {
    switch (msg.type) {
      case 'session_hello': {
        const prevAuthority = this.authority;
        this.authority = msg.authority;
        this.platformTag = msg.platform_tag ?? null;
        this.controlState = msg.control_state;
        if (prevAuthority !== msg.authority && this.latestBodies.length > 0) {
          this.handoff.start({
            nowMs: this.now(),
            fromBodies: this.latestBodies,
            fromAuthority: prevAuthority,
            toAuthority: msg.authority,
            durationMs: DEFAULT_HANDOFF_BLEND_MS,
            resetActionChunk: true,
          });
        }
        this.emitStatus();
        break;
      }
      case 'authority_handoff': {
        this.handoff.start({
          nowMs: this.now(),
          fromBodies: this.latestBodies.length > 0 ? this.latestBodies : msg.authoritative_bodies,
          fromAuthority: msg.from_authority,
          toAuthority: msg.to_authority,
          durationMs: msg.blend_duration_ms,
          resetActionChunk: msg.reset_action_chunk ?? true,
        });
        this.authority = msg.to_authority;
        if (msg.platform_tag) this.platformTag = msg.platform_tag;
        this.controlState = 'HANDOFF_BLENDING';
        this.emitStatus();
        break;
      }
      case 'control_state_change': {
        if (msg.new_state === 'HANDOFF_BLENDING') {
          this.handoff.start({
            nowMs: this.now(),
            fromBodies: this.latestBodies,
            fromAuthority: this.authority,
            toAuthority: this.authority,
            durationMs: msg.blend_duration_ms,
            resetActionChunk: msg.reset_action_chunk,
          });
        }
        this.controlState = msg.new_state;
        this.emitStatus();
        break;
      }
      case 'pose_frame': {
        const blendedBodies = this.blendBodies(msg.bodies);
        this.latestBodies = blendedBodies;
        this.authority = msg.authority;
        if (msg.platform_tag) this.platformTag = msg.platform_tag;
        this.listeners.onPoseFrame?.({
          ...msg,
          bodies: blendedBodies,
        });
        break;
      }
      default:
        break;
    }

    this.listeners.onMessage?.(msg);
  }

  private handleSocketFailure(): void {
    if (this.reconnectAttempt < this.maxReconnectAttempts) {
      this.reconnectAttempt += 1;
      const delay = this.baseReconnectDelayMs * Math.pow(2, this.reconnectAttempt - 1);
      this.status = 'reconnecting';
      this.emitStatus();
      this.reconnectTimer = setTimeout(() => {
        this.reconnectTimer = null;
        if (!this.manualDisconnect) {
          this.openSocket();
        }
      }, delay);
    } else {
      // Graceful downgrade to offline demo replay
      this.status = 'offline_demo';
      this.authority = 'preview';
      this.platformTag = null;
      this.emitStatus();
    }
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  private emitStatus(): void {
    this.listeners.onStatusChange?.(this.getSnapshot());
  }
}
