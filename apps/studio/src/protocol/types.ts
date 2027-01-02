/**
 * Actua Web Studio <-> actua-server WebSocket Protocol Definitions (Phase 1–3 / M1–M3)
 *
 * Strictly aligned with:
 * - docs/prd/actua-v1-prd-and-protocols.md (Sections 1.3, 3, 4, 5)
 * - docs/alignment.md (Dual WASM preview / Native authority & 200ms HANDOFF_BLENDING)
 * - docs/design/actua-ui-ux-spec.md (Semantic actors, TimelineDAG, Diff cards, Mode C PiP, Drag-IK & Export)
 */

export const STUDIO_PROTOCOL_VERSION = '0.4.0';
export const DEFAULT_HANDOFF_BLEND_MS = 200;
export const MIN_HANDOFF_BLEND_MS = 100;
export const MAX_HANDOFF_BLEND_MS = 500;

export const MAX_CAMERA_PIP_DIMENSION = 4096;
export const MAX_CAMERA_PIP_B64_LENGTH = 4 * 1024 * 1024; // ~3 MiB decoded ceiling
export const MAX_SCENE_GRAPH_MESH_BYTES = 32 * 1024 * 1024; // 32 MiB ceiling
export const MAX_SCENE_GRAPH_MESH_VERTICES = 250_000;
export const MAX_SCENE_MESH_TRIANGLES = 500_000;
export const MAX_SCENE_BODIES = 2048;
export const MAX_SCENE_GEOMS = 8192;
export const MAX_POSE_F32_B64_LENGTH = 2 * 1024 * 1024;
export const MAX_JOINT_TELEMETRY_COUNT = 128;
export const MAX_JOINT_TARGET_COUNT = 128;
export const MAX_HUMAN_DIFF_METRIC_KEYS = 32;
export const MAX_HUMAN_DIFF_SUMMARY_LEN = 2048;
export const MAX_EXPORT_PATH_LEN = 1024;
export const MAX_DRAG_IK_LINEAR_VEL_M_S = 5.0;

export type Vec3 = [number, number, number];
/** Unit quaternion [x, y, z, w] (Three.js / legacy wire order) */
export type Quat = [number, number, number, number];
/** MuJoCo native quaternion [w, x, y, z] */
export type QuatWxyz = [number, number, number, number];
export type Rgba = [number, number, number, number];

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
  /** WS 0.4.0 optional scene graph handshake fields */
  scene_graph_url?: string;
  scene_graph_hash?: string;
  coordinate_frame?: 'mujoco_z_up';
  dof_count?: number;
}

export interface SitePoseCompact {
  name: string;
  pos: Vec3;
  quat_wxyz: QuatWxyz;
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
  /** WS 0.4.0 compact scene-graph synchronization fields */
  scene_graph_hash?: string;
  body_poses_f32_b64?: string;
  joint_qpos_f32_b64?: string;
  ee_sites?: SitePoseCompact[];
  /** Cached decoded buffers populated once in decodeServerMessage() to avoid duplicate 60Hz base64 decode */
  decoded_body_poses?: Float32Array;
  decoded_joint_qpos?: Float32Array;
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

/* =========================================================
 * PHASE 3 (M3) DRAG-IK, HUMAN DIFF & DATASET EXPORT MESSAGES
 * ========================================================= */

export type DragIkSource = 'mouse_gizmo' | 'keyboard' | 'gamepad';
export type DatasetExportFormat = 'lerobot' | 'rlds' | 'actuabundle';

export interface HumanDiffReadyMsg {
  type: 'human_diff_ready';
  diff_id: string;
  intervention_kind: string;
  entity: string;
  step_range: [number, number];
  delta_summary: string;
  metric_deltas: Record<string, number>;
  token_estimate: number;
  cause_summary: string;
}

export interface ExportResultMsg {
  type: 'export_result';
  format: DatasetExportFormat;
  ok: boolean;
  output_path: string;
  episode_steps: number;
  human_intervention_steps: number;
  sha256: string;
  error?: string;
}

/* =========================================================
 * PHASE 4 (v0.2) UNIVERSAL SCENE GRAPH & WS 0.4.0 MESSAGES
 * Strictly aligned with SimArchitect §1.4 / §1.5 / §1.6
 * ========================================================= */

export type SceneGeomType =
  | 'plane'
  | 'sphere'
  | 'capsule'
  | 'cylinder'
  | 'box'
  | 'ellipsoid'
  | 'mesh';

export type SceneGraphInvalidationReason = 'define' | 'structural_edit' | 'scene_switch';

export interface SceneBounds {
  min: Vec3;
  max: Vec3;
  center: Vec3;
  radius: number;
}

export interface SceneMeshAsset {
  mesh_id: number;
  name: string;
  sha256: string;
  vertex_count: number;
  triangle_count: number;
  positions_f32_b64: string;
  normals_f32_b64: string;
  indices_u32_b64: string;
}

export interface SceneBodyNode {
  body_id: number;
  parent_id: number;
  name: string;
  mass_kg: number;
  is_dynamic: boolean;
  is_robot_link: boolean;
  initial_pos: Vec3;
  initial_quat_wxyz: QuatWxyz;
}

export interface SceneGeomNode {
  geom_id: number;
  name: string;
  body_id: number;
  body_name: string;
  geom_type: SceneGeomType;
  size: Vec3;
  mesh_id?: number | null;
  group: number;
  is_visual: boolean;
  is_collision: boolean;
  rgba: Rgba;
  metallic: number;
  roughness: number;
  local_pos: Vec3;
  local_quat_wxyz: QuatWxyz;
}

export interface SceneJointNode {
  joint_id: number;
  name: string;
  body_id: number;
  body_name: string;
  joint_type: 'hinge' | 'slide' | 'ball' | 'free';
  axis: Vec3;
  limited: boolean;
  range: [number, number];
  home_qpos: number;
  actuator_id?: number | null;
  ctrl_range?: [number, number] | null;
}

export interface SceneActuatorNode {
  actuator_id: number;
  name: string;
  joint_id?: number | null;
  joint_name?: string | null;
  tendon_name?: string | null;
  ctrl_limited: boolean;
  ctrl_range: [number, number];
  force_limited: boolean;
  force_range: [number, number];
  home_ctrl: number;
}

export interface SceneCameraNode {
  camera_id: number;
  name: string;
  body_id: number;
  body_name: string;
  fovy_deg: number;
  res: [number, number];
  near: number;
  far: number;
  local_pos: Vec3;
  local_quat_wxyz: QuatWxyz;
}

export interface SceneSiteNode {
  site_id: number;
  name: string;
  body_id: number;
  body_name: string;
  local_pos: Vec3;
  local_quat_wxyz: QuatWxyz;
  is_ee: boolean;
}

export interface SceneGraphPayload {
  schema_ver: string;
  scene_id: string;
  scene_name: string;
  scene_graph_hash: string;
  coordinate_frame: 'mujoco_z_up';
  quat_order: 'wxyz';
  bounds: SceneBounds;
  meshes: SceneMeshAsset[];
  bodies: SceneBodyNode[];
  geoms: SceneGeomNode[];
  joints: SceneJointNode[];
  actuators: SceneActuatorNode[];
  cameras: SceneCameraNode[];
  sites: SceneSiteNode[];
}

export interface SceneGraphInvalidatedMsg {
  type: 'scene_graph_invalidated';
  scene_graph_hash: string;
  scene_graph_url: string;
  reason: SceneGraphInvalidationReason;
  sim_step: number;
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
  | PolicyStatusMsg
  | HumanDiffReadyMsg
  | ExportResultMsg
  | SceneGraphInvalidatedMsg;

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
    supports_drag_ik?: boolean;
    supports_dataset_export?: boolean;
    supports_scene_graph?: boolean;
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

export interface DragIkTargetCmd {
  type: 'drag_ik_target';
  target_pos: Vec3;
  target_quat: Quat;
  gripper_open: number;
  max_linear_vel_m_s: number;
  source: DragIkSource;
}

export interface ExportDatasetCmd {
  type: 'export_dataset';
  format: DatasetExportFormat;
  branch_id: string;
  include_cameras: boolean;
}

export interface SetJointTargetsCmd {
  type: 'set_joint_targets';
  targets: Record<string, number>;
  branch_id?: string;
}

export interface ResetHomeCmd {
  type: 'reset_home';
  keyframe?: string;
  zero?: boolean;
  branch_id?: string;
}

export interface PingMsg {
  type: 'ping';
  client_ts_ms: number;
}

export type ClientToServerMessage =
  | ClientHelloMsg
  | PlaybackCmdMsg
  | InterveneCmdMsg
  | DragIkTargetCmd
  | ExportDatasetCmd
  | SetJointTargetsCmd
  | ResetHomeCmd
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
const VALID_DRAG_IK_SOURCES = new Set<DragIkSource>(['mouse_gizmo', 'keyboard', 'gamepad']);
const VALID_DATASET_EXPORT_FORMATS = new Set<DatasetExportFormat>(['lerobot', 'rlds', 'actuabundle']);
const VALID_SCENE_GEOM_TYPES = new Set<SceneGeomType>([
  'plane',
  'sphere',
  'capsule',
  'cylinder',
  'box',
  'ellipsoid',
  'mesh',
]);
const VALID_SCENE_JOINT_TYPES = new Set<SceneJointNode['joint_type']>(['hinge', 'slide', 'ball', 'free']);
const VALID_INVALIDATION_REASONS = new Set<SceneGraphInvalidationReason>([
  'define',
  'structural_edit',
  'scene_switch',
]);
const SAFE_CAMERA_ID_RE = /^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,63}$/;
const SAFE_BRANCH_ID_RE = /^[a-zA-Z0-9][a-zA-Z0-9_./@-]{0,127}$/;
const SAFE_DIFF_ID_RE = /^[a-zA-Z0-9][a-zA-Z0-9_.:-]{0,127}$/;
const SAFE_SHA256_RE = /^(?:sha256:)?[a-fA-F0-9]{8,128}$/;
const SAFE_SCENE_URL_RE = /^\/[a-zA-Z0-9_./?=&%-]{1,256}$/;
const SAFE_JOINT_NAME_RE = /^[a-zA-Z0-9][a-zA-Z0-9_.:/-]{0,127}$/;
const STRICT_BASE64_RE = /^[A-Za-z0-9+/]+={0,2}$/;
const QUAT_NORM_EPS = 1e-8;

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

export function isSafeBranchId(v: unknown): v is string {
  return typeof v === 'string' && SAFE_BRANCH_ID_RE.test(v) && !v.includes('..');
}

function isSafeDiffId(v: unknown): v is string {
  return typeof v === 'string' && SAFE_DIFF_ID_RE.test(v);
}

export function isValidDragIkSource(v: unknown): v is DragIkSource {
  return typeof v === 'string' && VALID_DRAG_IK_SOURCES.has(v as DragIkSource);
}

export function isValidDatasetExportFormat(v: unknown): v is DatasetExportFormat {
  return typeof v === 'string' && VALID_DATASET_EXPORT_FORMATS.has(v as DatasetExportFormat);
}

/**
 * Normalizes a 4-tuple quaternion [x, y, z, w] to unit length with zero-norm
 * and non-finite guards (returning identity [0, 0, 0, 1] when degenerate).
 */
export function normalizeUnitQuat(q: Quat): Quat {
  if (
    !Array.isArray(q) ||
    q.length !== 4 ||
    !isFiniteNum(q[0]) ||
    !isFiniteNum(q[1]) ||
    !isFiniteNum(q[2]) ||
    !isFiniteNum(q[3])
  ) {
    return [0, 0, 0, 1];
  }
  const norm = Math.hypot(q[0], q[1], q[2], q[3]);
  if (!Number.isFinite(norm) || norm < QUAT_NORM_EPS) {
    return [0, 0, 0, 1];
  }
  const inv = 1 / norm;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

/**
 * Strictly validates and constructs a WS 0.3.0 `drag_ik_target` command.
 * Normalizes `target_quat` (with zero-norm guard), clamps `gripper_open` to [0, 1],
 * requires finite `target_pos`, positive finite `max_linear_vel_m_s`, and a whitelisted `source`.
 */
export function buildDragIkTargetCmd(input: {
  target_pos: Vec3;
  target_quat: Quat;
  gripper_open: number;
  max_linear_vel_m_s: number;
  source: DragIkSource;
}): DragIkTargetCmd | null {
  if (!isVec3(input.target_pos)) return null;
  if (!isQuat(input.target_quat)) return null;
  if (!isFiniteNum(input.gripper_open)) return null;
  if (!isFiniteNum(input.max_linear_vel_m_s) || input.max_linear_vel_m_s <= 0) return null;
  if (!isValidDragIkSource(input.source)) return null;

  const quatNorm = Math.hypot(
    input.target_quat[0],
    input.target_quat[1],
    input.target_quat[2],
    input.target_quat[3]
  );
  const unitQuat: Quat =
    Number.isFinite(quatNorm) && quatNorm >= QUAT_NORM_EPS
      ? [
          input.target_quat[0] / quatNorm,
          input.target_quat[1] / quatNorm,
          input.target_quat[2] / quatNorm,
          input.target_quat[3] / quatNorm,
        ]
      : [0, 0, 0, 1];

  return {
    type: 'drag_ik_target',
    target_pos: [input.target_pos[0], input.target_pos[1], input.target_pos[2]],
    target_quat: unitQuat,
    gripper_open: Math.max(0, Math.min(1, input.gripper_open)),
    max_linear_vel_m_s: Math.min(MAX_DRAG_IK_LINEAR_VEL_M_S, input.max_linear_vel_m_s),
    source: input.source,
  };
}

/**
 * Strictly validates and constructs a WS 0.3.0 `export_dataset` command.
 */
export function buildExportDatasetCmd(input: {
  format: DatasetExportFormat;
  branch_id: string;
  include_cameras: boolean;
}): ExportDatasetCmd | null {
  if (!isValidDatasetExportFormat(input.format)) return null;
  if (!isSafeBranchId(input.branch_id)) return null;
  if (typeof input.include_cameras !== 'boolean') return null;

  return {
    type: 'export_dataset',
    format: input.format,
    branch_id: input.branch_id,
    include_cameras: input.include_cameras,
  };
}

/**
 * Strictly validates and constructs a WS 0.4.0 `set_joint_targets` command.
 */
export function buildSetJointTargetsCmd(input: {
  targets: Record<string, number>;
  branch_id?: string;
}): SetJointTargetsCmd | null {
  if (!isRecord(input.targets)) return null;
  const entries = Object.entries(input.targets);
  if (entries.length === 0 || entries.length > MAX_JOINT_TARGET_COUNT) return null;

  const cleanTargets: Record<string, number> = {};
  for (const [name, val] of entries) {
    if (!SAFE_JOINT_NAME_RE.test(name) || !isFiniteNum(val)) return null;
    cleanTargets[name] = val;
  }

  if (input.branch_id !== undefined && !isSafeBranchId(input.branch_id)) {
    return null;
  }

  const cmd: SetJointTargetsCmd = {
    type: 'set_joint_targets',
    targets: cleanTargets,
  };
  if (input.branch_id !== undefined) {
    cmd.branch_id = input.branch_id;
  }
  return cmd;
}

/**
 * Strictly validates and constructs a WS 0.4.0 `reset_home` command.
 */
export function buildResetHomeCmd(input: {
  keyframe?: string;
  zero?: boolean;
  branch_id?: string;
} = {}): ResetHomeCmd | null {
  if (
    input.keyframe !== undefined &&
    (typeof input.keyframe !== 'string' ||
      input.keyframe.trim().length === 0 ||
      input.keyframe.length > 64 ||
      !SAFE_JOINT_NAME_RE.test(input.keyframe.trim()))
  ) {
    return null;
  }
  if (input.zero !== undefined && typeof input.zero !== 'boolean') return null;
  if (input.branch_id !== undefined && !isSafeBranchId(input.branch_id)) return null;

  const cmd: ResetHomeCmd = { type: 'reset_home' };
  if (input.keyframe !== undefined) cmd.keyframe = input.keyframe.trim();
  if (input.zero !== undefined) cmd.zero = input.zero;
  if (input.branch_id !== undefined) cmd.branch_id = input.branch_id;
  return cmd;
}

/**
 * Decodes a strict base64 string into a Uint8Array (Browser & Node compatible).
 * Enforces character whitelist, length multiple of 4, and optional max decoded byte cap.
 */
export function decodeBase64ToBytes(
  b64: unknown,
  maxBytes = MAX_SCENE_GRAPH_MESH_BYTES
): Uint8Array | null {
  if (typeof b64 !== 'string') return null;
  const len = b64.length;
  if (len === 0) return new Uint8Array(0);
  if (len % 4 !== 0 || !STRICT_BASE64_RE.test(b64)) return null;
  const approxBytes = (len * 3) / 4;
  if (approxBytes > maxBytes + 4) return null;

  try {
    if (typeof atob === 'function') {
      const bin = atob(b64);
      if (bin.length > maxBytes) return null;
      const out = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) {
        out[i] = bin.charCodeAt(i);
      }
      return out;
    }
    const bufCtor = (globalThis as unknown as { Buffer?: { from: (s: string, enc: string) => Uint8Array } }).Buffer;
    if (bufCtor) {
      const decoded = bufCtor.from(b64, 'base64');
      if (decoded.byteLength > maxBytes) return null;
      return new Uint8Array(decoded.buffer, decoded.byteOffset, decoded.byteLength);
    }
    return null;
  } catch {
    return null;
  }
}

/**
 * Encodes a Uint8Array to base64 (Browser & Node compatible).
 */
export function encodeBytesToBase64(bytes: Uint8Array): string {
  if (bytes.byteLength === 0) return '';
  if (typeof btoa === 'function') {
    let bin = '';
    const chunk = 0x8000;
    for (let i = 0; i < bytes.length; i += chunk) {
      bin += String.fromCharCode(...bytes.subarray(i, i + chunk));
    }
    return btoa(bin);
  }
  const bufCtor = (globalThis as unknown as { Buffer?: { from: (b: Uint8Array) => { toString: (enc: string) => string } } }).Buffer;
  if (bufCtor) {
    return bufCtor.from(bytes).toString('base64');
  }
  return '';
}

/**
 * Decodes a base64 little-endian IEEE-754 Float32Array with strict 4-byte alignment,
 * optional exact element count check, and `Number.isFinite` validation on every value.
 */
export function decodeFloat32ArrayBase64(
  b64: unknown,
  expectedLength?: number,
  maxBytes = MAX_SCENE_GRAPH_MESH_BYTES
): Float32Array | null {
  const bytes = decodeBase64ToBytes(b64, maxBytes);
  if (!bytes || bytes.byteLength % 4 !== 0) return null;
  const count = bytes.byteLength / 4;
  if (expectedLength !== undefined && count !== expectedLength) return null;

  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    const v = view.getFloat32(i * 4, true);
    if (!Number.isFinite(v)) return null;
    out[i] = v;
  }
  return out;
}

/**
 * Encodes a Float32Array into little-endian base64.
 */
export function encodeFloat32ArrayBase64(values: ArrayLike<number>): string {
  const buf = new ArrayBuffer(values.length * 4);
  const view = new DataView(buf);
  for (let i = 0; i < values.length; i++) {
    view.setFloat32(i * 4, values[i] ?? 0, true);
  }
  return encodeBytesToBase64(new Uint8Array(buf));
}

/**
 * Decodes a base64 little-endian Uint32Array with strict 4-byte alignment and optional length check.
 */
export function decodeUint32ArrayBase64(
  b64: unknown,
  expectedLength?: number,
  maxBytes = MAX_SCENE_GRAPH_MESH_BYTES
): Uint32Array | null {
  const bytes = decodeBase64ToBytes(b64, maxBytes);
  if (!bytes || bytes.byteLength % 4 !== 0) return null;
  const count = bytes.byteLength / 4;
  if (expectedLength !== undefined && count !== expectedLength) return null;

  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = new Uint32Array(count);
  for (let i = 0; i < count; i++) {
    out[i] = view.getUint32(i * 4, true);
  }
  return out;
}

/**
 * Encodes a Uint32Array into little-endian base64.
 */
export function encodeUint32ArrayBase64(values: ArrayLike<number>): string {
  const buf = new ArrayBuffer(values.length * 4);
  const view = new DataView(buf);
  for (let i = 0; i < values.length; i++) {
    view.setUint32(i * 4, (values[i] ?? 0) >>> 0, true);
  }
  return encodeBytesToBase64(new Uint8Array(buf));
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

function isVec2(v: unknown): v is [number, number] {
  return Array.isArray(v) && v.length === 2 && isFiniteNum(v[0]) && isFiniteNum(v[1]);
}

function isValidSitePoseCompact(v: unknown): v is SitePoseCompact {
  if (!isRecord(v)) return false;
  return isNonEmptyString(v.name) && v.name.length <= 128 && isVec3(v.pos) && isQuat(v.quat_wxyz);
}

export function isValidSceneGraphUrl(v: unknown): v is string {
  return (
    typeof v === 'string' &&
    SAFE_SCENE_URL_RE.test(v) &&
    !v.includes('..') &&
    !v.includes('//') &&
    !v.includes('\\')
  );
}

function isValidSceneMeshAsset(v: unknown): v is SceneMeshAsset {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.mesh_id) &&
    typeof v.name === 'string' &&
    v.name.length <= 256 &&
    typeof v.sha256 === 'string' &&
    v.sha256.length > 0 &&
    v.sha256.length <= 140 &&
    isNonNegativeInt(v.vertex_count) &&
    v.vertex_count <= MAX_SCENE_GRAPH_MESH_VERTICES &&
    isNonNegativeInt(v.triangle_count) &&
    v.triangle_count <= MAX_SCENE_MESH_TRIANGLES &&
    typeof v.positions_f32_b64 === 'string' &&
    typeof v.normals_f32_b64 === 'string' &&
    typeof v.indices_u32_b64 === 'string'
  );
}

function isValidSceneBodyNode(v: unknown): v is SceneBodyNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.body_id) &&
    v.body_id < MAX_SCENE_BODIES &&
    typeof v.parent_id === 'number' &&
    Number.isInteger(v.parent_id) &&
    v.parent_id >= -1 &&
    typeof v.name === 'string' &&
    v.name.length <= 256 &&
    isNonNegativeFinite(v.mass_kg) &&
    typeof v.is_dynamic === 'boolean' &&
    typeof v.is_robot_link === 'boolean' &&
    isVec3(v.initial_pos) &&
    isQuat(v.initial_quat_wxyz)
  );
}

function isValidSceneGeomNode(v: unknown): v is SceneGeomNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.geom_id) &&
    typeof v.name === 'string' &&
    v.name.length <= 256 &&
    isNonNegativeInt(v.body_id) &&
    v.body_id < MAX_SCENE_BODIES &&
    typeof v.body_name === 'string' &&
    typeof v.geom_type === 'string' &&
    VALID_SCENE_GEOM_TYPES.has(v.geom_type as SceneGeomType) &&
    isVec3(v.size) &&
    (v.mesh_id === undefined || v.mesh_id === null || isNonNegativeInt(v.mesh_id)) &&
    typeof v.group === 'number' &&
    Number.isInteger(v.group) &&
    typeof v.is_visual === 'boolean' &&
    typeof v.is_collision === 'boolean' &&
    isQuat(v.rgba) &&
    isFiniteNum(v.metallic) &&
    isFiniteNum(v.roughness) &&
    isVec3(v.local_pos) &&
    isQuat(v.local_quat_wxyz)
  );
}

function isValidSceneJointNode(v: unknown): v is SceneJointNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.joint_id) &&
    isNonEmptyString(v.name) &&
    v.name.length <= 128 &&
    isNonNegativeInt(v.body_id) &&
    typeof v.body_name === 'string' &&
    typeof v.joint_type === 'string' &&
    VALID_SCENE_JOINT_TYPES.has(v.joint_type as SceneJointNode['joint_type']) &&
    isVec3(v.axis) &&
    typeof v.limited === 'boolean' &&
    isVec2(v.range) &&
    isFiniteNum(v.home_qpos) &&
    (v.actuator_id === undefined || v.actuator_id === null || isNonNegativeInt(v.actuator_id)) &&
    (v.ctrl_range === undefined || v.ctrl_range === null || isVec2(v.ctrl_range))
  );
}

function isValidSceneActuatorNode(v: unknown): v is SceneActuatorNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.actuator_id) &&
    typeof v.name === 'string' &&
    (v.joint_id === undefined || v.joint_id === null || isNonNegativeInt(v.joint_id)) &&
    (v.joint_name === undefined || v.joint_name === null || typeof v.joint_name === 'string') &&
    (v.tendon_name === undefined || v.tendon_name === null || typeof v.tendon_name === 'string') &&
    typeof v.ctrl_limited === 'boolean' &&
    isVec2(v.ctrl_range) &&
    typeof v.force_limited === 'boolean' &&
    isVec2(v.force_range) &&
    isFiniteNum(v.home_ctrl)
  );
}

function isValidSceneCameraNode(v: unknown): v is SceneCameraNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.camera_id) &&
    isNonEmptyString(v.name) &&
    isNonNegativeInt(v.body_id) &&
    typeof v.body_name === 'string' &&
    isFiniteNum(v.fovy_deg) &&
    v.fovy_deg > 0 &&
    isVec2(v.res) &&
    isFiniteNum(v.near) &&
    isFiniteNum(v.far) &&
    isVec3(v.local_pos) &&
    isQuat(v.local_quat_wxyz)
  );
}

function isValidSceneSiteNode(v: unknown): v is SceneSiteNode {
  if (!isRecord(v)) return false;
  return (
    isNonNegativeInt(v.site_id) &&
    isNonEmptyString(v.name) &&
    isNonNegativeInt(v.body_id) &&
    typeof v.body_name === 'string' &&
    isVec3(v.local_pos) &&
    isQuat(v.local_quat_wxyz) &&
    typeof v.is_ee === 'boolean'
  );
}

/**
 * Strictly validates an HTTP `GET /api/scene-graph` JSON response against SimArchitect §1.4.
 */
export function validateSceneGraphPayload(raw: unknown): SceneGraphPayload | null {
  if (!isRecord(raw)) return null;
  if (
    !isNonEmptyString(raw.schema_ver) ||
    !isNonEmptyString(raw.scene_id) ||
    typeof raw.scene_name !== 'string' ||
    !isNonEmptyString(raw.scene_graph_hash) ||
    raw.coordinate_frame !== 'mujoco_z_up' ||
    raw.quat_order !== 'wxyz' ||
    !isRecord(raw.bounds) ||
    !isVec3(raw.bounds.min) ||
    !isVec3(raw.bounds.max) ||
    !isVec3(raw.bounds.center) ||
    !isNonNegativeFinite(raw.bounds.radius) ||
    !Array.isArray(raw.meshes) ||
    !Array.isArray(raw.bodies) ||
    !Array.isArray(raw.geoms) ||
    !Array.isArray(raw.joints) ||
    !Array.isArray(raw.actuators) ||
    !Array.isArray(raw.cameras) ||
    !Array.isArray(raw.sites)
  ) {
    return null;
  }

  if (raw.bodies.length > MAX_SCENE_BODIES || raw.geoms.length > MAX_SCENE_GEOMS) {
    return null;
  }

  if (
    !raw.meshes.every(isValidSceneMeshAsset) ||
    !raw.bodies.every(isValidSceneBodyNode) ||
    !raw.geoms.every(isValidSceneGeomNode) ||
    !raw.joints.every(isValidSceneJointNode) ||
    !raw.actuators.every(isValidSceneActuatorNode) ||
    !raw.cameras.every(isValidSceneCameraNode) ||
    !raw.sites.every(isValidSceneSiteNode)
  ) {
    return null;
  }

  return raw as unknown as SceneGraphPayload;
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
          !isNonEmptyString(parsed.active_branch_id) ||
          (parsed.scene_graph_url !== undefined && !isValidSceneGraphUrl(parsed.scene_graph_url)) ||
          (parsed.scene_graph_hash !== undefined &&
            (!isNonEmptyString(parsed.scene_graph_hash) || parsed.scene_graph_hash.length > 140)) ||
          (parsed.coordinate_frame !== undefined && parsed.coordinate_frame !== 'mujoco_z_up') ||
          (parsed.dof_count !== undefined && !isNonNegativeInt(parsed.dof_count))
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
        if (
          parsed.scene_graph_hash !== undefined &&
          (!isNonEmptyString(parsed.scene_graph_hash) || parsed.scene_graph_hash.length > 140)
        ) {
          return null;
        }
        let decodedBodyPoses: Float32Array | undefined;
        let decodedJointQpos: Float32Array | undefined;
        if (parsed.body_poses_f32_b64 !== undefined) {
          const decodedPoses = decodeFloat32ArrayBase64(
            parsed.body_poses_f32_b64,
            undefined,
            MAX_POSE_F32_B64_LENGTH
          );
          if (!decodedPoses || decodedPoses.length % 7 !== 0) {
            return null;
          }
          decodedBodyPoses = decodedPoses;
        }
        if (parsed.joint_qpos_f32_b64 !== undefined) {
          const decodedQpos = decodeFloat32ArrayBase64(
            parsed.joint_qpos_f32_b64,
            undefined,
            MAX_POSE_F32_B64_LENGTH
          );
          if (!decodedQpos) {
            return null;
          }
          decodedJointQpos = decodedQpos;
        }
        if (
          parsed.ee_sites !== undefined &&
          (!Array.isArray(parsed.ee_sites) || !parsed.ee_sites.every(isValidSitePoseCompact))
        ) {
          return null;
        }
        const poseMsg = parsed as unknown as PoseFrameMsg;
        if (decodedBodyPoses !== undefined) {
          poseMsg.decoded_body_poses = decodedBodyPoses;
        } else {
          delete poseMsg.decoded_body_poses;
        }
        if (decodedJointQpos !== undefined) {
          poseMsg.decoded_joint_qpos = decodedJointQpos;
        } else {
          delete poseMsg.decoded_joint_qpos;
        }
        return poseMsg;
      }
      case 'scene_graph_invalidated': {
        if (
          !isNonEmptyString(parsed.scene_graph_hash) ||
          parsed.scene_graph_hash.length > 140 ||
          !isValidSceneGraphUrl(parsed.scene_graph_url) ||
          typeof parsed.reason !== 'string' ||
          !VALID_INVALIDATION_REASONS.has(parsed.reason as SceneGraphInvalidationReason) ||
          !isNonNegativeInt(parsed.sim_step)
        ) {
          return null;
        }
        return parsed as unknown as SceneGraphInvalidatedMsg;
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
      case 'human_diff_ready': {
        if (
          !isSafeDiffId(parsed.diff_id) ||
          typeof parsed.intervention_kind !== 'string' ||
          parsed.intervention_kind.trim().length === 0 ||
          parsed.intervention_kind.length > 64 ||
          typeof parsed.entity !== 'string' ||
          parsed.entity.trim().length === 0 ||
          parsed.entity.length > 128 ||
          !Array.isArray(parsed.step_range) ||
          parsed.step_range.length !== 2 ||
          !isNonNegativeInt(parsed.step_range[0]) ||
          !isNonNegativeInt(parsed.step_range[1]) ||
          parsed.step_range[1] < parsed.step_range[0] ||
          typeof parsed.delta_summary !== 'string' ||
          parsed.delta_summary.length > MAX_HUMAN_DIFF_SUMMARY_LEN ||
          !isRecord(parsed.metric_deltas) ||
          !isNonNegativeInt(parsed.token_estimate) ||
          typeof parsed.cause_summary !== 'string' ||
          parsed.cause_summary.length > MAX_HUMAN_DIFF_SUMMARY_LEN
        ) {
          return null;
        }
        const entries = Object.entries(parsed.metric_deltas);
        if (entries.length > MAX_HUMAN_DIFF_METRIC_KEYS) {
          return null;
        }
        for (const [k, v] of entries) {
          if (k.trim().length === 0 || k.length > 64 || !isFiniteNum(v)) {
            return null;
          }
        }
        return parsed as unknown as HumanDiffReadyMsg;
      }
      case 'export_result': {
        if (
          !isValidDatasetExportFormat(parsed.format) ||
          typeof parsed.ok !== 'boolean' ||
          typeof parsed.output_path !== 'string' ||
          parsed.output_path.length > MAX_EXPORT_PATH_LEN ||
          !isNonNegativeInt(parsed.episode_steps) ||
          !isNonNegativeInt(parsed.human_intervention_steps) ||
          typeof parsed.sha256 !== 'string' ||
          parsed.sha256.length > 140 ||
          !isOptionalString(parsed.error) ||
          (typeof parsed.error === 'string' && parsed.error.length > MAX_EXPORT_PATH_LEN)
        ) {
          return null;
        }
        if (parsed.ok) {
          if (parsed.output_path.trim().length === 0) return null;
          if (!SAFE_SHA256_RE.test(parsed.sha256)) return null;
        }
        return parsed as unknown as ExportResultMsg;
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
