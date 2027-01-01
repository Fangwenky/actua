import {
  ContactForceSample,
  ControlState,
  GoalStatus,
  JointTelemetryFrameMsg,
  PolicyStatusMsg,
  RigidBodyPose,
  SceneId,
  SimEventRecord,
  StudioMode,
  TelemetrySnapshot,
  TimelineBranch,
  Vec3,
} from '../protocol/types';

export type EntityGroupName =
  | 'Articulations'
  | 'Dynamic Bodies'
  | 'Static Fixtures'
  | 'Sensors & Probes';

export type EntityShapeKind =
  | 'plane'
  | 'box'
  | 'ramp'
  | 'cylinder'
  | 'l_bracket'
  | 'mug'
  | 'robot_arm'
  | 'region_circle';

export interface SceneEntitySpec {
  id: string;
  label: string;
  group: EntityGroupName;
  shape: EntityShapeKind;
  isStatic: boolean;
  /** Semantic color CSS variable name e.g. '--sem-human' */
  accentVar: string;
  size: Vec3;
  material: string;
  visibleByDefault?: boolean;
}

export interface PhysicsParamSpec {
  key: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  defaultValue: number;
  precision: number;
}

export interface TelemetryMetricSpec {
  key: keyof Pick<
    TelemetrySnapshot,
    | 'contact_force_n'
    | 'speed_mps'
    | 'mechanical_energy_j'
    | 'stability_margin_pct'
    | 'tilt_deg'
    | 'grasp_progress_pct'
  >;
  name: string;
  unit: string;
  colorVar: string;
  maxScale: number;
  precision: number;
}

export interface SceneDefinition {
  id: SceneId;
  mode: StudioMode;
  filename: string;
  title: string;
  exportTitle: string;
  subtitle: string;
  duration_s: number;
  dt_s: number;
  defaultSelectedEntity: string;
  primaryDynamicEntity: string;
  entities: SceneEntitySpec[];
  params: PhysicsParamSpec[];
  metrics: [TelemetryMetricSpec, TelemetryMetricSpec, TelemetryMetricSpec];
  initialBranches: TimelineBranch[];
  initialActiveBranchId: string;
  initialEvents: SimEventRecord[];
}

export interface SimFrame {
  step: number;
  t_s: number;
  bodies: RigidBodyPose[];
  contacts: ContactForceSample[];
  telemetry: TelemetrySnapshot;
  goals: Record<string, GoalStatus>;
  /** Mode C auxiliary kinematics & embodied telemetry */
  eePos?: Vec3;
  gripperOpen?: number;
  armLinkPoints?: Vec3[];
  replayControlState?: ControlState;
  jointTelemetry?: JointTelemetryFrameMsg;
  policyStatus?: PolicyStatusMsg;
}

export interface BranchDiffSummary {
  branchId: string;
  branchName: string;
  compareBranchId: string;
  compareBranchName: string;
  origin: 'baseline' | 'human' | 'agent';
  maxDisplacementCm: number;
  peakContactDeltaN: number;
  peakContactBranchN: number;
  peakContactBaselineN: number;
  energyDeltaJ: number;
  stabilityDeltaPct: number;
  paramDeltas: Array<{ key: string; from: number; to: number }>;
  outcomeLabel: string;
  summary: string;
}
