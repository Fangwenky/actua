/**
 * Actua Web Studio <-> actua-server WebSocket Protocol Definitions (Phase 1 / M1)
 *
 * Strictly aligned with:
 * - docs/prd/actua-v1-prd-and-protocols.md (Sections 3, 4, 5)
 * - docs/alignment.md (Dual WASM preview / Native authority & 200ms HANDOFF_BLENDING)
 * - docs/design/actua-ui-ux-spec.md (Semantic actors, TimelineDAG, Diff cards)
 */

export const STUDIO_PROTOCOL_VERSION = '0.1.0';
export const DEFAULT_HANDOFF_BLEND_MS = 200;
export const MIN_HANDOFF_BLEND_MS = 100;
export const MAX_HANDOFF_BLEND_MS = 500;

export type Vec3 = [number, number, number];
/** Unit quaternion [x, y, z, w] */
export type Quat = [number, number, number, number];

export type StudioMode = 'A' | 'B' | 'C';
export type SceneId = 'scene_a_inclined_plane' | 'scene_b_bracket_drop' | 'scene_c_tabletop_grasp';

/**
 * Authority source for physics state:
 * - 'preview': Browser local / WASM interactive zero-latency preview
 * - 'native':  Authoritative Rust MuJoCo 4.2.x node (carries platform_tag)
 */
export type AuthoritySource = 'preview' | 'native';

/**
 * 7-state arbiter state machine (PRD Section 4.3), mapped to SimDesigner's
 * 4 strong visual states (docs/alignment.md Section 4).
 */
export type ControlState =
  | 'IDLE'
  | 'POLICY_AUTONOMOUS'
  | 'POLICY_UNDER_PERTURBATION'
  | 'HUMAN_PAUSED_EDIT'
  | 'HUMAN_TAKEOVER'
  | 'HANDOFF_BLENDING'
  | 'FAULT_ESTOP';

export type VisualControlCue =
  | 'autonomous'    // Emerald #10B981
  | 'perturbation'  // Amber #F59E0B
  | 'takeover'      // Cyan 2px viewport frame #06B6D4
  | 'blending'      // Cyan -> Violet 200ms transition
  | 'fault'         // Crimson #EF4444
  | 'idle';

export function mapControlStateToVisualCue(state: ControlState): VisualControlCue {
  switch (state) {
    case 'POLICY_AUTONOMOUS':
      return 'autonomous';
    case 'POLICY_UNDER_PERTURBATION':
      return 'perturbation';
    case 'HUMAN_TAKEOVER':
      return 'takeover';
    case 'HANDOFF_BLENDING':
      return 'blending';
    case 'FAULT_ESTOP':
      return 'fault';
    case 'IDLE':
    case 'HUMAN_PAUSED_EDIT':
    default:
      return 'idle';
  }
}

export type ActorKind =
  | 'agent'
  | 'human:web_viewport'
  | 'human:teleop_ik'
  | 'policy'
  | 'physics_monitor'
  | 'script';

export type EventCategory = 'agent' | 'human' | 'force' | 'alert';

export type TimelineMarkerKind = 'keyframe' | 'agent' | 'impulse' | 'param' | 'alert' | 'ok';

export interface RigidBodyPose {
  entity: string;
  pos: Vec3;
  quat: Quat;
  lin_vel: Vec3;
  ang_vel: Vec3;
  com_world: Vec3;
  mass_kg?: number;
  sleeping?: boolean;
}

export interface ContactForceSample {
  pair: [string, string];
  point: Vec3;
  normal: Vec3;
  normal_force_n: number;
  tangent_force_n: number;
  penetration_m: number;
  overload?: boolean;
}

export interface TelemetrySnapshot {
  contact_force_n: number;
  speed_mps: number;
  mechanical_energy_j: number;
  kinetic_energy_j: number;
  potential_energy_j: number;
  stability_margin_pct: number;
  tilt_deg: number;
  grasp_progress_pct: number;
  slip_detected: boolean;
}

export interface GoalStatus {
  met: boolean;
  first_s?: number;
  progress?: number;
  reason?: string;
}

export interface TimelineMarker {
  id: string;
  step: number;
  t_s: number;
  kind: TimelineMarkerKind;
  label: string;
}

export interface TakeoverSpan {
  start_s: number;
  end_s: number;
  start_step: number;
  end_step: number;
  handoff_blend_ms: number;
}

export interface PerturbationOp {
  id: string;
  kind: 'drag_perturb' | 'apply_impulse' | 'set_param';
  step: number;
  t_s: number;
  entity?: string;
  actor: ActorKind;
  delta_pos?: Vec3;
  impulse_ns?: Vec3;
  param_key?: string;
  param_from?: number;
  param_to?: number;
}

export interface TimelineBranch {
  id: string;
  name: string;
  parent_id: string | null;
  fork_step: number;
  fork_time_s: number;
  origin: 'baseline' | 'human' | 'agent';
  params: Record<string, number>;
  perturbations: PerturbationOp[];
  takeover_spans: TakeoverSpan[];
  markers: TimelineMarker[];
}

export interface SimEventRecord {
  event_id: string;
  step: number;
  t_s: number;
  branch_id: string;
  actor: ActorKind;
  actor_label: string;
  category: EventCategory;
  kind: string;
  entity?: string;
  title: string;
  description: string;
  payload?: Record<string, unknown>;
}

export interface DiagnosticEnvelope {
  code: string;
  severity: 'error' | 'warn';
  category: string;
  entity?: string;
  message: string;
  hint?: string;
}

export interface TimelineDAGState {
  branches: TimelineBranch[];
  events: SimEventRecord[];
  active_branch_id: string;
  compare_branch_id: string | null;
  current_time_s: number;
  duration_s: number;
  dt_s: number;
}

/* =========================================================
 * SERVER -> STUDIO MESSAGES
 * ========================================================= */

export interface SessionHelloMsg {
  type: 'session_hello';
  protocol_ver: string;
  session_id: string;
  scene_id: string;
  scene_name: string;
  authority: AuthoritySource;
  platform_tag?: string;
  dt_ns: number;
  duration_s: number;
  control_state: ControlState;
  active_branch_id: string;
}

export interface PoseFrameMsg {
  type: 'pose_frame';
  sim_step: number;
  sim_time_ns: number;
  branch_id: string;
  authority: AuthoritySource;
  platform_tag?: string;
  control_state: ControlState;
  bodies: RigidBodyPose[];
  contacts: ContactForceSample[];
  telemetry: TelemetrySnapshot;
  goals?: Record<string, GoalStatus>;
}

export interface TimelineSyncMsg {
  type: 'timeline_sync';
  active_branch_id: string;
  compare_branch_id: string | null;
  branches: TimelineBranch[];
  events: SimEventRecord[];
}

export interface ControlStateChangeMsg {
  type: 'control_state_change';
  prev_state: ControlState;
  new_state: ControlState;
  sim_step: number;
  reset_action_chunk: boolean;
  blend_duration_ms: number;
  reason?: string;
}

export interface AuthorityHandoffMsg {
  type: 'authority_handoff';
  from_authority: AuthoritySource;
  to_authority: AuthoritySource;
  platform_tag?: string;
  sim_step: number;
  blend_duration_ms: number;
  reset_action_chunk?: boolean;
  authoritative_bodies: RigidBodyPose[];
}

export interface EventAppendedMsg {
  type: 'event_appended';
  event: SimEventRecord;
}

export interface LintDiagnosticsMsg {
  type: 'lint_diagnostics';
  committed: boolean;
  rolled_back: boolean;
  diagnostics: DiagnosticEnvelope[];
}

export interface PongMsg {
  type: 'pong';
  client_ts_ms: number;
  server_ts_ms: number;
}

export type ServerToClientMessage =
  | SessionHelloMsg
  | PoseFrameMsg
  | TimelineSyncMsg
  | ControlStateChangeMsg
  | AuthorityHandoffMsg
  | EventAppendedMsg
  | LintDiagnosticsMsg
  | PongMsg;

/* =========================================================
 * STUDIO -> SERVER MESSAGES
 * ========================================================= */

export interface ClientHelloMsg {
  type: 'client_hello';
  client_id: string;
  protocol_ver: string;
  capabilities: {
    supports_handoff_blending: boolean;
    default_handoff_blend_ms: number;
    supports_human_perturb: boolean;
  };
}

export type PlaybackAction =
  | 'play'
  | 'pause'
  | 'step_forward'
  | 'step_back'
  | 'seek'
  | 'set_speed';

export interface PlaybackCmdMsg {
  type: 'playback_cmd';
  action: PlaybackAction;
  branch_id: string;
  step?: number;
  time_s?: number;
  speed?: number;
}

export type ClientInterveneAction =
  | 'fork'
  | 'checkout'
  | 'apply_impulse'
  | 'drag_perturb'
  | 'set_pose'
  | 'set_param'
  | 'takeover_start'
  | 'takeover_handoff'
  | 'send_diff';

export interface InterveneCmdMsg {
  type: 'intervene_cmd';
  action: ClientInterveneAction;
  branch: string;
  target_branch?: string;
  at_step: number;
  entity?: string;
  actor: ActorKind;
  payload?: Record<string, unknown>;
}

export interface PingMsg {
  type: 'ping';
  client_ts_ms: number;
}

export type ClientToServerMessage =
  | ClientHelloMsg
  | PlaybackCmdMsg
  | InterveneCmdMsg
  | PingMsg;

/* =========================================================
 * CODEC HELPERS
 * ========================================================= */

const VALID_SERVER_TYPES = new Set<ServerToClientMessage['type']>([
  'session_hello',
  'pose_frame',
  'timeline_sync',
  'control_state_change',
  'authority_handoff',
  'event_appended',
  'lint_diagnostics',
  'pong',
]);

export function encodeClientMessage(msg: ClientToServerMessage): string {
  return JSON.stringify(msg);
}

export function decodeServerMessage(raw: string): ServerToClientMessage | null {
  try {
    const parsed: unknown = JSON.parse(raw);
    if (typeof parsed !== 'object' || parsed === null) return null;
    const candidate = parsed as Record<string, unknown>;
    if (typeof candidate.type !== 'string') return null;
    if (!VALID_SERVER_TYPES.has(candidate.type as ServerToClientMessage['type'])) {
      return null;
    }
    return parsed as ServerToClientMessage;
  } catch {
    return null;
  }
}

export function clampHandoffBlendMs(ms?: number): number {
  if (typeof ms !== 'number' || !Number.isFinite(ms)) return DEFAULT_HANDOFF_BLEND_MS;
  return Math.max(MIN_HANDOFF_BLEND_MS, Math.min(MAX_HANDOFF_BLEND_MS, Math.round(ms)));
}
