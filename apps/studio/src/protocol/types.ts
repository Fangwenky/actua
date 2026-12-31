/**
 * Actua Web Studio <-> actua-server WebSocket Protocol Definitions (Phase 1 & Phase 2 / M1–M2)
 *
 * Strictly aligned with:
 * - docs/prd/actua-v1-prd-and-protocols.md (Sections 3, 4, 5)
 * - docs/alignment.md (Dual WASM preview / Native authority & 200ms HANDOFF_BLENDING)
 * - docs/design/actua-ui-ux-spec.md (Semantic actors, TimelineDAG, Diff cards, Mode C PiP & Telemetry)
 */

export const STUDIO_PROTOCOL_VERSION = '0.2.0';
export const DEFAULT_HANDOFF_BLEND_MS = 200;
export const MIN_HANDOFF_BLEND_MS = 100;
export const MAX_HANDOFF_BLEND_MS = 500;

export const MAX_CAMERA_PIP_DIMENSION = 4096;
export const MAX_CAMERA_PIP_B64_LENGTH = 4 * 1024 * 1024; // ~3 MiB decoded ceiling
export const MAX_JOINT_TELEMETRY_COUNT = 128;

export type Vec3 = [number, number, number];
/** Unit quaternion [x, y, z, w] */
export type Quat = [number, number, number, number];

export type StudioMode = 'A' | 'B' | 'C';
export type SceneId = 'scene_a_inclined_plane' | 'scene_b_bracket_drop' | 'scene_c_tabletop_grasp';

/**
 * Authority source for physics state:
 * - 'preview': Browser local / WASM interactive zero-latency preview
 * - 'native':  Authoritative Rust MuJoCo 4.2.x node (must carry non-empty platform_tag)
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
  | 'idle';         // Neutral gray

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

/* =========================================================
 * PHASE 2 (M2) EMBODIED SERVER -> STUDIO MESSAGES (OPTIONAL)
 * ========================================================= */

export type WellKnownCameraId = 'wrist' | 'third_person';
export type CameraPipEncoding = 'rgb8_png_b64' | 'depth16_png_b64' | 'jpeg_b64';
export type CameraPipChannel = 'color' | 'depth';
export type PolicyClockMode = 'lockstep' | 'paced';

/**
 * Resolves the logical PiP stream channel ('color' vs 'depth') from frame encoding.
 */
export function getCameraPipChannel(encoding: CameraPipEncoding): CameraPipChannel {
  return encoding === 'depth16_png_b64' ? 'depth' : 'color';
}

/**
 * Builds the composite cache key `${cameraId}:${channel}` so RGB and Depth streams
 * from the same camera_id (e.g. 'wrist') coexist without overwriting each other.
 */
export function makeCameraPipChannelKey(
  cameraId: string,
  channelOrEncoding: CameraPipChannel | CameraPipEncoding
): string {
  const channel: CameraPipChannel =
    channelOrEncoding === 'color' || channelOrEncoding === 'depth'
      ? channelOrEncoding
      : getCameraPipChannel(channelOrEncoding);
  return `${cameraId}:${channel}`;
}

export interface CameraPipFrameMsg {
  type: 'camera_pip_frame';
  camera_id: WellKnownCameraId | (string & {});
  encoding: CameraPipEncoding;
  width: number;
  height: number;
  sim_step: number;
  sim_time_ns: number;
  data_b64: string;
  depth_min_m?: number;
  depth_max_m?: number;
}

export interface JointTelemetrySample {
  name: string;
  pos_rad: number;
  vel_rad_s: number;
  torque_nm: number;
  torque_limit_nm: number;
  limit_min_rad: number;
  limit_max_rad: number;
}

export interface JointTelemetryFrameMsg {
  type: 'joint_telemetry_frame';
  sim_step: number;
  sim_time_ns: number;
  joints: JointTelemetrySample[];
  ee_pos_err_m: number;
  grasp_slip_detected: boolean;
  stage_progress: number;
}

export interface PolicyStatusMsg {
  type: 'policy_status';
  policy_name: string;
  connected: boolean;
  control_hz: number;
  p99_latency_ms: number;
  clock_mode: PolicyClockMode;
  action_chunk_len: number;
  action_chunk_idx: number;
  reset_action_chunk_count: number;
}

export type ServerToClientMessage =
  | SessionHelloMsg
  | PoseFrameMsg
  | TimelineSyncMsg
  | ControlStateChangeMsg
  | AuthorityHandoffMsg
  | EventAppendedMsg
  | LintDiagnosticsMsg
  | PongMsg
  | CameraPipFrameMsg
  | JointTelemetryFrameMsg
  | PolicyStatusMsg;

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
 * STRICT RUNTIME PAYLOAD VALIDATORS & CODEC HELPERS
 * ========================================================= */

const VALID_CONTROL_STATES = new Set<ControlState>([
  'IDLE',
  'POLICY_AUTONOMOUS',
  'POLICY_UNDER_PERTURBATION',
  'HUMAN_PAUSED_EDIT',
  'HUMAN_TAKEOVER',
  'HANDOFF_BLENDING',
  'FAULT_ESTOP',
]);

const VALID_EVENT_CATEGORIES = new Set<EventCategory>(['agent', 'human', 'force', 'alert']);
const VALID_BRANCH_ORIGINS = new Set<TimelineBranch['origin']>(['baseline', 'human', 'agent']);
const VALID_MARKER_KINDS = new Set<TimelineMarkerKind>([
  'keyframe',
  'agent',
  'impulse',
  'param',
  'alert',
  'ok',
]);
const VALID_CAMERA_ENCODINGS = new Set<CameraPipEncoding>([
  'rgb8_png_b64',
  'depth16_png_b64',
  'jpeg_b64',
]);
const VALID_POLICY_CLOCK_MODES = new Set<PolicyClockMode>(['lockstep', 'paced']);
const SAFE_CAMERA_ID_RE = /^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,63}$/;
const STRICT_BASE64_RE = /^[A-Za-z0-9+/]+={0,2}$/;

function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === 'object' && v !== null && !Array.isArray(v);
}

function isFiniteNum(v: unknown): v is number {
  return typeof v === 'number' && Number.isFinite(v);
}

function isNonNegativeInt(v: unknown): v is number {
  return typeof v === 'number' && Number.isInteger(v) && v >= 0;
}

function isPositiveInt(v: unknown): v is number {
  return typeof v === 'number' && Number.isInteger(v) && v > 0;
}

function isNonNegativeFinite(v: unknown): v is number {
  return isFiniteNum(v) && v >= 0;
}

function isSafeCameraId(v: unknown): v is string {
  return typeof v === 'string' && SAFE_CAMERA_ID_RE.test(v);
}

function isValidBase64Payload(v: unknown): v is string {
  if (typeof v !== 'string') return false;
  const len = v.length;
  if (len === 0 || len > MAX_CAMERA_PIP_B64_LENGTH || len % 4 !== 0) return false;
  return STRICT_BASE64_RE.test(v);
}

function isValidJointTelemetrySample(v: unknown): v is JointTelemetrySample {
  if (!isRecord(v)) return false;
  if (typeof v.name !== 'string' || v.name.trim().length === 0 || v.name.length > 64) {
    return false;
  }
  if (
    !isFiniteNum(v.pos_rad) ||
    !isFiniteNum(v.vel_rad_s) ||
    !isFiniteNum(v.torque_nm) ||
    !isFiniteNum(v.torque_limit_nm) ||
    v.torque_limit_nm <= 0 ||
    !isFiniteNum(v.limit_min_rad) ||
    !isFiniteNum(v.limit_max_rad) ||
    v.limit_max_rad <= v.limit_min_rad
  ) {
    return false;
  }
  return true;
}

function isNonEmptyString(v: unknown): v is string {
  return typeof v === 'string' && v.length > 0;
}

function isOptionalString(v: unknown): boolean {
  return v === undefined || typeof v === 'string';
}

function isVec3(v: unknown): v is Vec3 {
  return Array.isArray(v) && v.length === 3 && isFiniteNum(v[0]) && isFiniteNum(v[1]) && isFiniteNum(v[2]);
}

function isQuat(v: unknown): v is Quat {
  return (
    Array.isArray(v) &&
    v.length === 4 &&
    isFiniteNum(v[0]) &&
    isFiniteNum(v[1]) &&
    isFiniteNum(v[2]) &&
    isFiniteNum(v[3])
  );
}

function isValidAuthority(v: unknown): v is AuthoritySource {
  return v === 'preview' || v === 'native';
}

function isValidControlState(v: unknown): v is ControlState {
  return typeof v === 'string' && VALID_CONTROL_STATES.has(v as ControlState);
}

function isValidRigidBodyPose(v: unknown): v is RigidBodyPose {
  if (!isRecord(v)) return false;
  if (!isNonEmptyString(v.entity)) return false;
  if (!isVec3(v.pos) || !isQuat(v.quat) || !isVec3(v.lin_vel) || !isVec3(v.ang_vel) || !isVec3(v.com_world)) {
    return false;
  }
  if (v.mass_kg !== undefined && !isFiniteNum(v.mass_kg)) return false;
  if (v.sleeping !== undefined && typeof v.sleeping !== 'boolean') return false;
  return true;
}

function isValidContactSample(v: unknown): v is ContactForceSample {
  if (!isRecord(v)) return false;
  if (!Array.isArray(v.pair) || v.pair.length !== 2 || typeof v.pair[0] !== 'string' || typeof v.pair[1] !== 'string') {
    return false;
  }
  if (!isVec3(v.point) || !isVec3(v.normal)) return false;
  if (!isFiniteNum(v.normal_force_n) || !isFiniteNum(v.tangent_force_n) || !isFiniteNum(v.penetration_m)) {
    return false;
  }
  if (v.overload !== undefined && typeof v.overload !== 'boolean') return false;
  return true;
}

function isValidTelemetrySnapshot(v: unknown): v is TelemetrySnapshot {
  if (!isRecord(v)) return false;
  return (
    isFiniteNum(v.contact_force_n) &&
    isFiniteNum(v.speed_mps) &&
    isFiniteNum(v.mechanical_energy_j) &&
    isFiniteNum(v.kinetic_energy_j) &&
    isFiniteNum(v.potential_energy_j) &&
    isFiniteNum(v.stability_margin_pct) &&
    isFiniteNum(v.tilt_deg) &&
    isFiniteNum(v.grasp_progress_pct) &&
    typeof v.slip_detected === 'boolean'
  );
}

function isValidSimEventRecord(v: unknown): v is SimEventRecord {
  if (!isRecord(v)) return false;
  return (
    isNonEmptyString(v.event_id) &&
    isFiniteNum(v.step) &&
    isFiniteNum(v.t_s) &&
    typeof v.branch_id === 'string' &&
    typeof v.actor === 'string' &&
    typeof v.actor_label === 'string' &&
    typeof v.category === 'string' &&
    VALID_EVENT_CATEGORIES.has(v.category as EventCategory) &&
    typeof v.kind === 'string' &&
    typeof v.title === 'string' &&
    typeof v.description === 'string' &&
    isOptionalString(v.entity)
  );
}

function isValidTimelineMarker(v: unknown): v is TimelineMarker {
  if (!isRecord(v)) return false;
  return (
    typeof v.id === 'string' &&
    isFiniteNum(v.step) &&
    isFiniteNum(v.t_s) &&
    typeof v.kind === 'string' &&
    VALID_MARKER_KINDS.has(v.kind as TimelineMarkerKind) &&
    typeof v.label === 'string'
  );
}

function isValidTakeoverSpan(v: unknown): v is TakeoverSpan {
  if (!isRecord(v)) return false;
  return (
    isFiniteNum(v.start_s) &&
    isFiniteNum(v.end_s) &&
    isFiniteNum(v.start_step) &&
    isFiniteNum(v.end_step) &&
    isFiniteNum(v.handoff_blend_ms)
  );
}

function isValidTimelineBranch(v: unknown): v is TimelineBranch {
  if (!isRecord(v)) return false;
  if (
    !isNonEmptyString(v.id) ||
    typeof v.name !== 'string' ||
    !(v.parent_id === null || typeof v.parent_id === 'string') ||
    !isFiniteNum(v.fork_step) ||
    !isFiniteNum(v.fork_time_s) ||
    typeof v.origin !== 'string' ||
    !VALID_BRANCH_ORIGINS.has(v.origin as TimelineBranch['origin']) ||
    !isRecord(v.params) ||
    !Array.isArray(v.perturbations) ||
    !Array.isArray(v.takeover_spans) ||
    !Array.isArray(v.markers)
  ) {
    return false;
  }
  for (const val of Object.values(v.params)) {
    if (!isFiniteNum(val)) return false;
  }
  if (!v.takeover_spans.every(isValidTakeoverSpan)) return false;
  if (!v.markers.every(isValidTimelineMarker)) return false;
  return true;
}

export function encodeClientMessage(msg: ClientToServerMessage): string {
  return JSON.stringify(msg);
}

export function decodeServerMessage(raw: string): ServerToClientMessage | null {
  try {
    const parsed: unknown = JSON.parse(raw);
    if (!isRecord(parsed) || typeof parsed.type !== 'string') return null;

    switch (parsed.type) {
      case 'session_hello': {
        if (
          typeof parsed.protocol_ver !== 'string' ||
          !isNonEmptyString(parsed.session_id) ||
          !isNonEmptyString(parsed.scene_id) ||
          typeof parsed.scene_name !== 'string' ||
          !isValidAuthority(parsed.authority) ||
          !isOptionalString(parsed.platform_tag) ||
          !isFiniteNum(parsed.dt_ns) ||
          parsed.dt_ns <= 0 ||
          !isFiniteNum(parsed.duration_s) ||
          parsed.duration_s <= 0 ||
          !isValidControlState(parsed.control_state) ||
          !isNonEmptyString(parsed.active_branch_id)
        ) {
          return null;
        }
        return parsed as unknown as SessionHelloMsg;
      }
      case 'pose_frame': {
        if (
          !isFiniteNum(parsed.sim_step) ||
          !isFiniteNum(parsed.sim_time_ns) ||
          !isNonEmptyString(parsed.branch_id) ||
          !isValidAuthority(parsed.authority) ||
          !isOptionalString(parsed.platform_tag) ||
          !isValidControlState(parsed.control_state) ||
          !Array.isArray(parsed.bodies) ||
          !parsed.bodies.every(isValidRigidBodyPose) ||
          !Array.isArray(parsed.contacts) ||
          !parsed.contacts.every(isValidContactSample) ||
          !isValidTelemetrySnapshot(parsed.telemetry)
        ) {
          return null;
        }
        return parsed as unknown as PoseFrameMsg;
      }
      case 'timeline_sync': {
        if (
          !isNonEmptyString(parsed.active_branch_id) ||
          !(parsed.compare_branch_id === null || typeof parsed.compare_branch_id === 'string') ||
          !Array.isArray(parsed.branches) ||
          !parsed.branches.every(isValidTimelineBranch) ||
          !Array.isArray(parsed.events) ||
          !parsed.events.every(isValidSimEventRecord)
        ) {
          return null;
        }
        return parsed as unknown as TimelineSyncMsg;
      }
      case 'control_state_change': {
        if (
          !isValidControlState(parsed.prev_state) ||
          !isValidControlState(parsed.new_state) ||
          !isFiniteNum(parsed.sim_step) ||
          typeof parsed.reset_action_chunk !== 'boolean' ||
          !isFiniteNum(parsed.blend_duration_ms) ||
          !isOptionalString(parsed.reason)
        ) {
          return null;
        }
        return parsed as unknown as ControlStateChangeMsg;
      }
      case 'authority_handoff': {
        if (
          !isValidAuthority(parsed.from_authority) ||
          !isValidAuthority(parsed.to_authority) ||
          !isOptionalString(parsed.platform_tag) ||
          !isFiniteNum(parsed.sim_step) ||
          !isFiniteNum(parsed.blend_duration_ms) ||
          (parsed.reset_action_chunk !== undefined && typeof parsed.reset_action_chunk !== 'boolean') ||
          !Array.isArray(parsed.authoritative_bodies) ||
          !parsed.authoritative_bodies.every(isValidRigidBodyPose)
        ) {
          return null;
        }
        return parsed as unknown as AuthorityHandoffMsg;
      }
      case 'event_appended': {
        if (!isValidSimEventRecord(parsed.event)) return null;
        return parsed as unknown as EventAppendedMsg;
      }
      case 'lint_diagnostics': {
        if (
          typeof parsed.committed !== 'boolean' ||
          typeof parsed.rolled_back !== 'boolean' ||
          !Array.isArray(parsed.diagnostics)
        ) {
          return null;
        }
        return parsed as unknown as LintDiagnosticsMsg;
      }
      case 'pong': {
        if (!isFiniteNum(parsed.client_ts_ms) || !isFiniteNum(parsed.server_ts_ms)) {
          return null;
        }
        return parsed as unknown as PongMsg;
      }
      case 'camera_pip_frame': {
        if (
          !isSafeCameraId(parsed.camera_id) ||
          typeof parsed.encoding !== 'string' ||
          !VALID_CAMERA_ENCODINGS.has(parsed.encoding as CameraPipEncoding) ||
          !isPositiveInt(parsed.width) ||
          parsed.width > MAX_CAMERA_PIP_DIMENSION ||
          !isPositiveInt(parsed.height) ||
          parsed.height > MAX_CAMERA_PIP_DIMENSION ||
          !isNonNegativeInt(parsed.sim_step) ||
          !isNonNegativeFinite(parsed.sim_time_ns) ||
          !isValidBase64Payload(parsed.data_b64)
        ) {
          return null;
        }
        const hasMin = parsed.depth_min_m !== undefined;
        const hasMax = parsed.depth_max_m !== undefined;
        if (hasMin && !isNonNegativeFinite(parsed.depth_min_m)) {
          return null;
        }
        if (hasMax && (!isFiniteNum(parsed.depth_max_m) || parsed.depth_max_m <= 0)) {
          return null;
        }
        if (hasMin && hasMax && (parsed.depth_max_m as number) <= (parsed.depth_min_m as number)) {
          return null;
        }
        return parsed as unknown as CameraPipFrameMsg;
      }
      case 'joint_telemetry_frame': {
        if (
          !isNonNegativeInt(parsed.sim_step) ||
          !isNonNegativeFinite(parsed.sim_time_ns) ||
          !Array.isArray(parsed.joints) ||
          parsed.joints.length > MAX_JOINT_TELEMETRY_COUNT ||
          !parsed.joints.every(isValidJointTelemetrySample) ||
          !isNonNegativeFinite(parsed.ee_pos_err_m) ||
          typeof parsed.grasp_slip_detected !== 'boolean' ||
          !isFiniteNum(parsed.stage_progress) ||
          parsed.stage_progress < 0 ||
          parsed.stage_progress > 1
        ) {
          return null;
        }
        return parsed as unknown as JointTelemetryFrameMsg;
      }
      case 'policy_status': {
        if (
          typeof parsed.policy_name !== 'string' ||
          parsed.policy_name.trim().length === 0 ||
          parsed.policy_name.length > 128 ||
          typeof parsed.connected !== 'boolean' ||
          !isNonNegativeFinite(parsed.control_hz) ||
          !isNonNegativeFinite(parsed.p99_latency_ms) ||
          typeof parsed.clock_mode !== 'string' ||
          !VALID_POLICY_CLOCK_MODES.has(parsed.clock_mode as PolicyClockMode) ||
          !isPositiveInt(parsed.action_chunk_len) ||
          !isNonNegativeInt(parsed.action_chunk_idx) ||
          !isNonNegativeInt(parsed.reset_action_chunk_count)
        ) {
          return null;
        }
        return parsed as unknown as PolicyStatusMsg;
      }
      default:
        return null;
    }
  } catch {
    return null;
  }
}

export function clampHandoffBlendMs(ms?: number): number {
  if (typeof ms !== 'number' || !Number.isFinite(ms)) return DEFAULT_HANDOFF_BLEND_MS;
  return Math.max(MIN_HANDOFF_BLEND_MS, Math.min(MAX_HANDOFF_BLEND_MS, Math.round(ms)));
}
