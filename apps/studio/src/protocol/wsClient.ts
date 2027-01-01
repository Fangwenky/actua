import { HandoffBlender, HandoffState } from './handoff';
import {
  ActorKind,
  AuthoritySource,
  CameraPipChannel,
  CameraPipFrameMsg,
  ClientInterveneAction,
  ClientToServerMessage,
  ControlState,
  DEFAULT_HANDOFF_BLEND_MS,
  DatasetExportFormat,
  DragIkSource,
  ExportResultMsg,
  HumanDiffReadyMsg,
  JointTelemetryFrameMsg,
  PlaybackAction,
  PolicyStatusMsg,
  PoseFrameMsg,
  Quat,
  RigidBodyPose,
  STUDIO_PROTOCOL_VERSION,
  SceneGraphInvalidatedMsg,
  ServerToClientMessage,
  Vec3,
  buildDragIkTargetCmd,
  buildExportDatasetCmd,
  buildResetHomeCmd,
  buildSetJointTargetsCmd,
  decodeServerMessage,
  encodeClientMessage,
  makeCameraPipChannelKey,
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
  droppedMessages: number;
  handoff: HandoffState;
}

export interface SceneGraphMeta {
  url: string;
  hash: string;
  coordinateFrame: 'mujoco_z_up';
  dofCount?: number;
}

export interface WsClientListeners {
  onStatusChange?: (snapshot: WsClientSnapshot) => void;
  onMessage?: (msg: ServerToClientMessage) => void;
  onPoseFrame?: (frame: PoseFrameMsg) => void;
  onCameraPipFrame?: (frame: CameraPipFrameMsg) => void;
  onJointTelemetryFrame?: (frame: JointTelemetryFrameMsg) => void;
  onPolicyStatus?: (status: PolicyStatusMsg) => void;
  onHumanDiffReady?: (diff: HumanDiffReadyMsg) => void;
  onExportResult?: (result: ExportResultMsg) => void;
  onSceneGraphInvalidated?: (msg: SceneGraphInvalidatedMsg) => void;
  onSceneGraphRequired?: (meta: { url: string; hash: string; reason: string }) => void;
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
const MAX_CACHED_CAMERA_CHANNELS = 32;

/**
 * Risk R1 provenance enforcement:
 * 'native' authority is ONLY permitted when connected to a real authoritative
 * server AND a non-empty platform_tag (e.g. 'linux-x86_64-mj4.2.0') is present.
 */
export function resolveHonestAuthority(
  requested: AuthoritySource,
  isLiveConnected: boolean,
  platformTag?: string | null
): { authority: AuthoritySource; platformTag: string | null } {
  const cleanTag = typeof platformTag === 'string' && platformTag.trim().length > 0
    ? platformTag.trim()
    : null;
  if (isLiveConnected && requested === 'native' && cleanTag !== null) {
    return { authority: 'native', platformTag: cleanTag };
  }
  return { authority: 'preview', platformTag: null };
}

/**
 * Live WebSocket client for actua-server with:
 * - Honest Preview vs Native provenance enforcement (Risk R1)
 * - Strict runtime payload validation with malformed-frame drop counting
 * - Stale-socket isolation on concurrent connect() / disconnect
 * - 7-state arbiter & 200ms HANDOFF_BLENDING lifecycle with clean cancel/completion
 */
export class ActuaWsClient {
  private ws: WebSocketLike | null = null;
  private status: WsConnectionStatus = 'offline_demo';
  private url: string;
  private clientId: string;
  private authority: AuthoritySource = 'preview';
  private platformTag: string | null = null;
  private controlState: ControlState = 'POLICY_AUTONOMOUS';
  private postBlendControlState: ControlState = 'POLICY_AUTONOMOUS';
  private wasHandoffActive = false;
  private reconnectAttempt = 0;
  private maxReconnectAttempts: number;
  private baseReconnectDelayMs: number;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private manualDisconnect = false;
  private lastError: string | null = null;
  private droppedMessages = 0;
  private latestBodies: RigidBodyPose[] = [];
  private latestCameraPipFrames = new Map<string, CameraPipFrameMsg>();
  private latestJointTelemetry: JointTelemetryFrameMsg | null = null;
  private latestPolicyStatus: PolicyStatusMsg | null = null;
  private latestHumanDiff: HumanDiffReadyMsg | null = null;
  private latestExportResult: ExportResultMsg | null = null;
  private latestSceneGraphMeta: SceneGraphMeta | null = null;
  private loadedSceneGraphHash: string | null = null;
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

  clearListeners(): void {
    this.listeners = {};
  }

  getDroppedMessageCount(): number {
    return this.droppedMessages;
  }

  getLatestCameraPipFrame(
    cameraId: string,
    channel?: CameraPipChannel
  ): CameraPipFrameMsg | null {
    if (channel) {
      return this.latestCameraPipFrames.get(makeCameraPipChannelKey(cameraId, channel)) ?? null;
    }
    return (
      this.latestCameraPipFrames.get(makeCameraPipChannelKey(cameraId, 'color')) ??
      this.latestCameraPipFrames.get(makeCameraPipChannelKey(cameraId, 'depth')) ??
      this.latestCameraPipFrames.get(cameraId) ??
      null
    );
  }

  getLatestCameraPipFrames(): ReadonlyMap<string, CameraPipFrameMsg> {
    return this.latestCameraPipFrames;
  }

  getLatestJointTelemetry(): JointTelemetryFrameMsg | null {
    return this.latestJointTelemetry;
  }

  getLatestPolicyStatus(): PolicyStatusMsg | null {
    return this.latestPolicyStatus;
  }

  getLatestHumanDiff(): HumanDiffReadyMsg | null {
    return this.latestHumanDiff;
  }

  getLatestExportResult(): ExportResultMsg | null {
    return this.latestExportResult;
  }

  getLatestSceneGraphMeta(): SceneGraphMeta | null {
    return this.latestSceneGraphMeta;
  }

  setLoadedSceneGraphHash(hash: string | null): void {
    this.loadedSceneGraphHash = hash;
  }

  private clearLiveEmbodiedState(): void {
    this.latestCameraPipFrames.clear();
    this.latestJointTelemetry = null;
    this.latestPolicyStatus = null;
    this.latestHumanDiff = null;
    this.latestExportResult = null;
    this.latestSceneGraphMeta = null;
    this.loadedSceneGraphHash = null;
  }

  getSnapshot(): WsClientSnapshot {
    const handoffState = this.checkHandoffCompletion();
    return {
      status: this.status,
      url: this.url,
      authority: this.authority,
      platformTag: this.platformTag,
      controlState: handoffState.active ? 'HANDOFF_BLENDING' : this.controlState,
      reconnectAttempt: this.reconnectAttempt,
      lastError: this.lastError,
      droppedMessages: this.droppedMessages,
      handoff: handoffState,
    };
  }

  setPreviewBodies(bodies: RigidBodyPose[]): void {
    this.latestBodies = bodies;
  }

  setLocalControlState(state: ControlState): void {
    if (state !== 'HANDOFF_BLENDING') {
      this.cancelActiveHandoff();
    }
    this.controlState = state;
    this.emitStatus();
  }

  /**
   * Triggers a 200ms smoothstep handoff blend.
   * Respects Risk R1: offline or untagged transitions stay honestly labeled 'preview'.
   */
  beginHandoff(options: {
    fromBodies: RigidBodyPose[];
    fromAuthority: AuthoritySource;
    toAuthority: AuthoritySource;
    platformTag?: string | null;
    durationMs?: number;
    resetActionChunk?: boolean;
    simulated?: boolean;
    resumeControlState?: ControlState;
  }): void {
    const resolved = resolveHonestAuthority(
      options.toAuthority,
      this.isLiveConnected() && !options.simulated,
      options.platformTag ?? this.platformTag
    );

    this.handoff.start({
      nowMs: this.now(),
      fromBodies: options.fromBodies,
      fromAuthority: options.fromAuthority,
      toAuthority: resolved.authority,
      durationMs: options.durationMs ?? DEFAULT_HANDOFF_BLEND_MS,
      resetActionChunk: options.resetActionChunk ?? true,
      simulated: options.simulated ?? !this.isLiveConnected(),
    });
    this.wasHandoffActive = true;
    this.authority = resolved.authority;
    this.platformTag = resolved.platformTag;
    this.postBlendControlState = options.resumeControlState ?? 'POLICY_AUTONOMOUS';
    this.controlState = 'HANDOFF_BLENDING';
    this.emitStatus();
  }

  /**
   * Offline preview demonstration of the 200ms blend curve without ever spoofing 'native'.
   */
  beginSimulatedBlend(fromBodies: RigidBodyPose[], durationMs = DEFAULT_HANDOFF_BLEND_MS): void {
    this.beginHandoff({
      fromBodies,
      fromAuthority: 'preview',
      toAuthority: 'preview',
      durationMs,
      resetActionChunk: true,
      simulated: true,
      resumeControlState: 'POLICY_AUTONOMOUS',
    });
  }

  blendBodies(targetBodies: RigidBodyPose[]): RigidBodyPose[] {
    const blended = this.handoff.blendPoses(targetBodies, this.now());
    this.checkHandoffCompletion();
    return blended;
  }

  connect(url?: string): void {
    if (url) this.url = url.trim();
    this.clearReconnectTimer();
    this.detachAndCloseSocket(1000, 'Switching WebSocket connection');
    this.cancelActiveHandoff();
    this.clearLiveEmbodiedState();
    this.manualDisconnect = false;
    this.reconnectAttempt = 0;
    this.lastError = null;
    this.openSocket();
  }

  disconnectToOfflineDemo(): void {
    this.manualDisconnect = true;
    this.clearReconnectTimer();
    this.detachAndCloseSocket(1000, 'Switched to offline demo');
    this.cancelActiveHandoff();
    this.clearLiveEmbodiedState();
    this.status = 'offline_demo';
    this.authority = 'preview';
    this.platformTag = null;
    if (this.controlState === 'HANDOFF_BLENDING' || this.controlState === 'FAULT_ESTOP') {
      this.controlState = 'POLICY_AUTONOMOUS';
    }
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

  /**
   * Sends a validated & quaternion-normalized WS 0.3.0 `drag_ik_target` command.
   * Rejects invalid payloads before transmission and returns false when offline.
   */
  sendDragIkTarget(params: {
    target_pos: Vec3;
    target_quat: Quat;
    gripper_open: number;
    max_linear_vel_m_s: number;
    source: DragIkSource;
  }): boolean {
    const cmd = buildDragIkTargetCmd(params);
    if (!cmd) return false;
    return this.send(cmd);
  }

  /**
   * Sends a validated WS 0.3.0 `export_dataset` command (LeRobot / RLDS / ActuaBundle).
   */
  sendExportDataset(params: {
    format: DatasetExportFormat;
    branch_id: string;
    include_cameras: boolean;
  }): boolean {
    const cmd = buildExportDatasetCmd(params);
    if (!cmd) return false;
    return this.send(cmd);
  }

  /**
   * Sends a validated WS 0.4.0 `set_joint_targets` command for N-DoF joint sliders.
   */
  sendSetJointTargets(params: {
    targets: Record<string, number>;
    branch_id?: string;
  }): boolean {
    const cmd = buildSetJointTargetsCmd(params);
    if (!cmd) return false;
    return this.send(cmd);
  }

  /**
   * Sends a validated WS 0.4.0 `reset_home` command (`Home Pose` or `Zero`).
   */
  sendResetHome(params: {
    keyframe?: string;
    zero?: boolean;
    branch_id?: string;
  } = {}): boolean {
    const cmd = buildResetHomeCmd(params);
    if (!cmd) return false;
    return this.send(cmd);
  }

  private checkHandoffCompletion(): HandoffState {
    const state = this.handoff.getState(this.now());
    if (this.wasHandoffActive && !state.active) {
      this.wasHandoffActive = false;
      if (this.controlState === 'HANDOFF_BLENDING') {
        this.controlState = this.postBlendControlState;
      }
      this.emitStatus();
    }
    return state;
  }

  private cancelActiveHandoff(): void {
    this.handoff.cancel();
    this.wasHandoffActive = false;
  }

  private detachAndCloseSocket(code?: number, reason?: string): void {
    const prev = this.ws;
    this.ws = null;
    if (!prev) return;
    prev.onopen = null;
    prev.onmessage = null;
    prev.onerror = null;
    prev.onclose = null;
    try {
      prev.close(code, reason);
    } catch {
      // ignore close errors on detached sockets
    }
  }

  private openSocket(): void {
    this.detachAndCloseSocket(1000, 'Opening new socket');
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
      if (this.ws !== socket) return;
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
          supports_drag_ik: true,
          supports_dataset_export: true,
          supports_scene_graph: true,
        },
      });
    };

    socket.onmessage = (ev) => {
      if (this.ws !== socket) return;
      if (typeof ev.data !== 'string') {
        this.recordDroppedMessage('Non-string WebSocket frame');
        return;
      }
      const decoded = decodeServerMessage(ev.data);
      if (!decoded) {
        this.recordDroppedMessage('Malformed or invalid server protocol payload');
        return;
      }
      this.handleServerMessage(decoded);
    };

    socket.onerror = () => {
      if (this.ws !== socket) return;
      this.lastError = `Cannot reach ${this.url}`;
    };

    socket.onclose = () => {
      if (this.ws !== socket) return;
      this.ws = null;
      if (this.manualDisconnect) return;
      this.handleSocketFailure();
    };
  }

  private recordDroppedMessage(reason: string): void {
    this.droppedMessages += 1;
    console.warn(`[ActuaWsClient] Dropped WS message (#${this.droppedMessages}): ${reason}`);
  }

  private handleServerMessage(msg: ServerToClientMessage): void {
    switch (msg.type) {
      case 'session_hello': {
        const prevAuthority = this.authority;
        const resolved = resolveHonestAuthority(msg.authority, this.isLiveConnected(), msg.platform_tag);
        this.authority = resolved.authority;
        this.platformTag = resolved.platformTag;

        if (msg.control_state === 'FAULT_ESTOP' || msg.control_state === 'HUMAN_TAKEOVER') {
          this.cancelActiveHandoff();
          this.controlState = msg.control_state;
        } else if (prevAuthority !== resolved.authority && this.latestBodies.length > 0) {
          this.handoff.start({
            nowMs: this.now(),
            fromBodies: this.latestBodies,
            fromAuthority: prevAuthority,
            toAuthority: resolved.authority,
            durationMs: DEFAULT_HANDOFF_BLEND_MS,
            resetActionChunk: true,
            simulated: false,
          });
          this.wasHandoffActive = true;
          this.postBlendControlState =
            msg.control_state === 'HANDOFF_BLENDING' ? 'POLICY_AUTONOMOUS' : msg.control_state;
          this.controlState = 'HANDOFF_BLENDING';
        } else {
          this.controlState = msg.control_state;
        }
        this.emitStatus();
        if (msg.scene_graph_url && msg.scene_graph_hash) {
          this.latestSceneGraphMeta = {
            url: msg.scene_graph_url,
            hash: msg.scene_graph_hash,
            coordinateFrame: msg.coordinate_frame ?? 'mujoco_z_up',
            dofCount: msg.dof_count,
          };
          if (msg.scene_graph_hash !== this.loadedSceneGraphHash) {
            this.listeners.onSceneGraphRequired?.({
              url: msg.scene_graph_url,
              hash: msg.scene_graph_hash,
              reason: 'session_hello',
            });
          }
        }
        break;
      }
      case 'authority_handoff': {
        const resolved = resolveHonestAuthority(
          msg.to_authority,
          this.isLiveConnected(),
          msg.platform_tag ?? this.platformTag
        );
        this.handoff.start({
          nowMs: this.now(),
          fromBodies: this.latestBodies.length > 0 ? this.latestBodies : msg.authoritative_bodies,
          fromAuthority: msg.from_authority,
          toAuthority: resolved.authority,
          durationMs: msg.blend_duration_ms,
          resetActionChunk: msg.reset_action_chunk ?? true,
          simulated: false,
        });
        this.wasHandoffActive = true;
        this.authority = resolved.authority;
        this.platformTag = resolved.platformTag;
        this.postBlendControlState = 'POLICY_AUTONOMOUS';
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
            simulated: false,
          });
          this.wasHandoffActive = true;
          this.postBlendControlState = 'POLICY_AUTONOMOUS';
          this.controlState = 'HANDOFF_BLENDING';
        } else {
          // Immediately cancel any active blend on FAULT_ESTOP, HUMAN_TAKEOVER, or explicit transition
          this.cancelActiveHandoff();
          this.controlState = msg.new_state;
        }
        this.emitStatus();
        break;
      }
      case 'pose_frame': {
        if (msg.control_state === 'FAULT_ESTOP' || msg.control_state === 'HUMAN_TAKEOVER') {
          this.cancelActiveHandoff();
          this.controlState = msg.control_state;
        } else if (!this.handoff.isActive()) {
          this.controlState = msg.control_state;
        }

        const resolved = resolveHonestAuthority(
          msg.authority,
          this.isLiveConnected(),
          msg.platform_tag ?? this.platformTag
        );
        this.authority = resolved.authority;
        this.platformTag = resolved.platformTag;

        const blendedBodies = this.blendBodies(msg.bodies);
        this.latestBodies = blendedBodies;

        if (
          msg.scene_graph_hash &&
          this.loadedSceneGraphHash !== null &&
          msg.scene_graph_hash !== this.loadedSceneGraphHash
        ) {
          const fallbackUrl = this.latestSceneGraphMeta?.url ?? '/api/scene-graph';
          this.latestSceneGraphMeta = {
            url: fallbackUrl,
            hash: msg.scene_graph_hash,
            coordinateFrame: 'mujoco_z_up',
            dofCount: this.latestSceneGraphMeta?.dofCount,
          };
          this.listeners.onSceneGraphRequired?.({
            url: fallbackUrl,
            hash: msg.scene_graph_hash,
            reason: 'hash_mismatch',
          });
        }

        this.listeners.onPoseFrame?.({
          ...msg,
          authority: this.authority,
          platform_tag: this.platformTag ?? undefined,
          control_state: this.handoff.isActive() ? 'HANDOFF_BLENDING' : this.controlState,
          bodies: blendedBodies,
        });
        break;
      }
      case 'camera_pip_frame': {
        const channelKey = makeCameraPipChannelKey(msg.camera_id, msg.encoding);
        if (
          !this.latestCameraPipFrames.has(channelKey) &&
          this.latestCameraPipFrames.size >= MAX_CACHED_CAMERA_CHANNELS
        ) {
          const oldestKey = this.latestCameraPipFrames.keys().next().value;
          if (oldestKey !== undefined) {
            this.latestCameraPipFrames.delete(oldestKey);
          }
        }
        this.latestCameraPipFrames.set(channelKey, msg);
        this.listeners.onCameraPipFrame?.(msg);
        break;
      }
      case 'joint_telemetry_frame': {
        this.latestJointTelemetry = msg;
        this.listeners.onJointTelemetryFrame?.(msg);
        break;
      }
      case 'policy_status': {
        this.latestPolicyStatus = msg;
        this.listeners.onPolicyStatus?.(msg);
        break;
      }
      case 'human_diff_ready': {
        this.latestHumanDiff = msg;
        this.listeners.onHumanDiffReady?.(msg);
        break;
      }
      case 'export_result': {
        this.latestExportResult = msg;
        this.listeners.onExportResult?.(msg);
        break;
      }
      case 'scene_graph_invalidated': {
        this.latestSceneGraphMeta = {
          url: msg.scene_graph_url,
          hash: msg.scene_graph_hash,
          coordinateFrame: 'mujoco_z_up',
          dofCount: this.latestSceneGraphMeta?.dofCount,
        };
        this.listeners.onSceneGraphInvalidated?.(msg);
        this.listeners.onSceneGraphRequired?.({
          url: msg.scene_graph_url,
          hash: msg.scene_graph_hash,
          reason: msg.reason,
        });
        break;
      }
      default:
        break;
    }

    this.listeners.onMessage?.(msg);
  }

  private handleSocketFailure(): void {
    this.cancelActiveHandoff();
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
      // Graceful downgrade to offline demo replay (strictly preview authority)
      this.clearLiveEmbodiedState();
      this.status = 'offline_demo';
      this.authority = 'preview';
      this.platformTag = null;
      if (this.controlState === 'HANDOFF_BLENDING') {
        this.controlState = 'POLICY_AUTONOMOUS';
      }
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
