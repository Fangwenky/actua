// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Exact wire-compatible Rust mirror of `apps/studio/src/protocol/types.ts` (v0.1.0–v0.3.0 & v0.4.0).
//!
//! Note on quaternion layout:
//! - MuJoCo / `actua-kernel` uses `[w, x, y, z]`
//! - Web Studio legacy `RigidBodyPose` (`0.1.0–0.3.0`) uses `[x, y, z, w]`
//! - Web Studio v0.4.0 `GET /api/scene-graph`, `body_poses_f32_b64`, and `ee_sites` use MuJoCo native Z-up `[w, x, y, z]`!
//!
//! Use `mujoco_quat_to_studio` and `studio_quat_to_mujoco` at the legacy protocol boundary.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const STUDIO_PROTOCOL_VERSION: &str = "0.4.0";
pub const DEFAULT_HANDOFF_BLEND_MS: u64 = 200;
pub const MIN_HANDOFF_BLEND_MS: u64 = 100;
pub const MAX_HANDOFF_BLEND_MS: u64 = 500;

pub const MAX_CAMERA_PIP_DIMENSION: u32 = 4096;
pub const MAX_CAMERA_PIP_B64_LENGTH: usize = 4 * 1024 * 1024;
pub const MAX_JOINT_TELEMETRY_COUNT: usize = 128;
pub const MAX_HUMAN_DIFF_METRIC_KEYS: usize = 32;
pub const MAX_HUMAN_DIFF_SUMMARY_LEN: usize = 2048;
pub const MAX_EXPORT_PATH_LEN: usize = 1024;
pub const MAX_DRAG_IK_LINEAR_VEL_M_S: f64 = 5.0;
pub const MAX_UPLOAD_SINGLE_FILE_BYTES: usize = 16 * 1024 * 1024;
pub const MAX_UPLOAD_TOTAL_BYTES: usize = 32 * 1024 * 1024;
pub const MAX_UPLOAD_FILES: usize = 128;

/// Validate `camera_id` matches Studio regex `/^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,63}$/`.
pub fn is_safe_camera_id(id: &str) -> bool {
    let bytes = id.as_bytes();
    if bytes.is_empty() || bytes.len() > 64 {
        return false;
    }
    if !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes[1..]
        .iter()
        .all(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'.' | b'-'))
}

/// Validate `branch_id` matches Studio regex `/^[a-zA-Z0-9][a-zA-Z0-9_./@-]{0,127}$/` and contains no `".."`.
pub fn is_safe_branch_id(id: &str) -> bool {
    let bytes = id.as_bytes();
    if bytes.is_empty() || bytes.len() > 128 || id.contains("..") {
        return false;
    }
    if !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes[1..]
        .iter()
        .all(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'.' | b'/' | b'@' | b'-'))
}

/// Validate `diff_id` matches Studio regex `/^[a-zA-Z0-9][a-zA-Z0-9_.:-]{0,127}$/`.
pub fn is_safe_diff_id(id: &str) -> bool {
    let bytes = id.as_bytes();
    if bytes.is_empty() || bytes.len() > 128 {
        return false;
    }
    if !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes[1..]
        .iter()
        .all(|b| b.is_ascii_alphanumeric() || matches!(*b, b'_' | b'.' | b':' | b'-'))
}

/// Pure-Rust RFC 4648 standard Base64 encoder (strict `[A-Za-z0-9+/]+={0,2}` with len % 4 == 0).
pub fn encode_base64(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 63) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

pub type Vec3 = [f64; 3];
/// Studio unit quaternion `[x, y, z, w]`.
pub type StudioQuat = [f64; 4];

pub fn clamp_handoff_blend_ms(ms: Option<u64>) -> u64 {
    ms.unwrap_or(DEFAULT_HANDOFF_BLEND_MS)
        .clamp(MIN_HANDOFF_BLEND_MS, MAX_HANDOFF_BLEND_MS)
}

pub fn mujoco_quat_to_studio(q_wxyz: [f64; 4]) -> StudioQuat {
    [q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]]
}

pub fn studio_quat_to_mujoco(q_xyzw: StudioQuat) -> [f64; 4] {
    [q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum AuthoritySource {
    Preview,
    Native,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ControlState {
    Idle,
    PolicyAutonomous,
    PolicyUnderPerturbation,
    HumanPausedEdit,
    HumanTakeover,
    HandoffBlending,
    FaultEstop,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidBodyPose {
    pub entity: String,
    pub pos: Vec3,
    pub quat: StudioQuat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub com_world: Vec3,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sleeping: Option<bool>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactForceSample {
    pub pair: [String; 2],
    pub point: Vec3,
    pub normal: Vec3,
    pub normal_force_n: f64,
    pub tangent_force_n: f64,
    pub penetration_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overload: Option<bool>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TelemetrySnapshot {
    pub contact_force_n: f64,
    pub speed_mps: f64,
    pub mechanical_energy_j: f64,
    pub kinetic_energy_j: f64,
    pub potential_energy_j: f64,
    pub stability_margin_pct: f64,
    pub tilt_deg: f64,
    pub grasp_progress_pct: f64,
    pub slip_detected: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GoalStatus {
    pub met: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub progress: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimelineMarker {
    pub id: String,
    pub step: u64,
    pub t_s: f64,
    pub kind: String,
    pub label: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TakeoverSpan {
    pub start_s: f64,
    pub end_s: f64,
    pub start_step: u64,
    pub end_step: u64,
    pub handoff_blend_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PerturbationOp {
    pub id: String,
    pub kind: String,
    pub step: u64,
    pub t_s: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity: Option<String>,
    pub actor: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_pos: Option<Vec3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub impulse_ns: Option<Vec3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub param_key: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub param_from: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub param_to: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimelineBranch {
    pub id: String,
    pub name: String,
    pub parent_id: Option<String>,
    pub fork_step: u64,
    pub fork_time_s: f64,
    pub origin: String,
    pub params: BTreeMap<String, f64>,
    pub perturbations: Vec<PerturbationOp>,
    pub takeover_spans: Vec<TakeoverSpan>,
    pub markers: Vec<TimelineMarker>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimEventRecord {
    pub event_id: String,
    pub step: u64,
    pub t_s: f64,
    pub branch_id: String,
    pub actor: String,
    pub actor_label: String,
    pub category: String,
    pub kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity: Option<String>,
    pub title: String,
    pub description: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub payload: Option<serde_json::Value>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DiagnosticEnvelope {
    pub code: String,
    pub severity: String,
    pub category: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity: Option<String>,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CameraPipEncoding {
    Rgb8PngB64,
    Depth16PngB64,
    JpegB64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolicyClockMode {
    Lockstep,
    Paced,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DragIkSource {
    #[default]
    MouseGizmo,
    Keyboard,
    Gamepad,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DatasetExportFormat {
    Lerobot,
    Rlds,
    Actuabundle,
}

impl DatasetExportFormat {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Lerobot => "lerobot",
            Self::Rlds => "rlds",
            Self::Actuabundle => "actuabundle",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointTelemetrySample {
    pub name: String,
    pub pos_rad: f64,
    pub vel_rad_s: f64,
    pub torque_nm: f64,
    pub torque_limit_nm: f64,
    pub limit_min_rad: f64,
    pub limit_max_rad: f64,
}

/// Compact site pose in MuJoCo native Z-up coordinates (WS `0.4.0`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SitePoseCompact {
    pub name: String,
    pub pos: Vec3,
    pub quat_wxyz: [f64; 4],
}

/// Built-in Studio model preset metadata returned by `GET /api/presets`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PresetDescriptor {
    pub id: String,
    pub name: String,
    pub description: String,
    pub kind: String,
    pub path: String,
    pub license: String,
    pub available: bool,
}

// ---- SERVER -> STUDIO MESSAGES ----

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerToClientMessage {
    SessionHello {
        protocol_ver: String,
        session_id: String,
        scene_id: String,
        scene_name: String,
        authority: AuthoritySource,
        #[serde(skip_serializing_if = "Option::is_none")]
        platform_tag: Option<String>,
        dt_ns: u64,
        duration_s: f64,
        control_state: ControlState,
        active_branch_id: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scene_graph_url: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scene_graph_hash: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        coordinate_frame: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dof_count: Option<usize>,
    },
    PoseFrame {
        sim_step: u64,
        sim_time_ns: u64,
        branch_id: String,
        authority: AuthoritySource,
        #[serde(skip_serializing_if = "Option::is_none")]
        platform_tag: Option<String>,
        control_state: ControlState,
        bodies: Vec<RigidBodyPose>,
        contacts: Vec<ContactForceSample>,
        telemetry: TelemetrySnapshot,
        #[serde(skip_serializing_if = "Option::is_none")]
        goals: Option<BTreeMap<String, GoalStatus>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scene_graph_hash: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        body_poses_f32_b64: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint_qpos_f32_b64: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ee_sites: Option<Vec<SitePoseCompact>>,
    },
    TimelineSync {
        active_branch_id: String,
        compare_branch_id: Option<String>,
        branches: Vec<TimelineBranch>,
        events: Vec<SimEventRecord>,
    },
    ControlStateChange {
        prev_state: ControlState,
        new_state: ControlState,
        sim_step: u64,
        reset_action_chunk: bool,
        blend_duration_ms: u64,
        #[serde(skip_serializing_if = "Option::is_none")]
        reason: Option<String>,
    },
    AuthorityHandoff {
        from_authority: AuthoritySource,
        to_authority: AuthoritySource,
        #[serde(skip_serializing_if = "Option::is_none")]
        platform_tag: Option<String>,
        sim_step: u64,
        blend_duration_ms: u64,
        #[serde(skip_serializing_if = "Option::is_none")]
        reset_action_chunk: Option<bool>,
        authoritative_bodies: Vec<RigidBodyPose>,
    },
    EventAppended {
        event: SimEventRecord,
    },
    LintDiagnostics {
        committed: bool,
        rolled_back: bool,
        diagnostics: Vec<DiagnosticEnvelope>,
    },
    Pong {
        client_ts_ms: u64,
        server_ts_ms: u64,
    },
    CameraPipFrame {
        camera_id: String,
        encoding: CameraPipEncoding,
        width: u32,
        height: u32,
        sim_step: u64,
        sim_time_ns: u64,
        data_b64: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        depth_min_m: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        depth_max_m: Option<f64>,
    },
    JointTelemetryFrame {
        sim_step: u64,
        sim_time_ns: u64,
        joints: Vec<JointTelemetrySample>,
        ee_pos_err_m: f64,
        grasp_slip_detected: bool,
        stage_progress: f64,
    },
    PolicyStatus {
        policy_name: String,
        connected: bool,
        control_hz: f64,
        p99_latency_ms: f64,
        clock_mode: PolicyClockMode,
        action_chunk_len: u32,
        action_chunk_idx: u32,
        reset_action_chunk_count: u64,
    },
    /// M3 v0.3.0: structured `< 300`-token semantic causal diff ready for Web Studio / MCP Agent.
    HumanDiffReady {
        diff_id: String,
        intervention_kind: String,
        entity: String,
        step_range: [u64; 2],
        delta_summary: String,
        metric_deltas: BTreeMap<String, f64>,
        token_estimate: u64,
        cause_summary: String,
    },
    /// M3 v0.3.0: result of a sandboxed `export_dataset` request (`.actuabundle` / LeRobot / RLDS).
    ExportResult {
        format: DatasetExportFormat,
        ok: bool,
        output_path: String,
        episode_steps: u64,
        human_intervention_steps: u64,
        sha256: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        error: Option<String>,
    },
    /// v0.4.0: broadcast when the compiled scene graph topology changes (e.g. `POST /api/load` or structural edit).
    SceneGraphInvalidated {
        scene_graph_hash: String,
        scene_graph_url: String,
        reason: String,
        sim_step: u64,
    },
}

// ---- STUDIO -> SERVER MESSAGES ----

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClientCapabilities {
    pub supports_handoff_blending: bool,
    pub default_handoff_blend_ms: u64,
    pub supports_human_perturb: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supports_drag_ik: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supports_dataset_export: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supports_scene_graph: Option<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlaybackAction {
    Play,
    Pause,
    StepForward,
    StepBack,
    Seek,
    SetSpeed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClientInterveneAction {
    Fork,
    Checkout,
    ApplyImpulse,
    DragPerturb,
    SetPose,
    SetParam,
    TakeoverStart,
    TakeoverHandoff,
    SendDiff,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientToServerMessage {
    ClientHello {
        client_id: String,
        protocol_ver: String,
        capabilities: ClientCapabilities,
    },
    PlaybackCmd {
        action: PlaybackAction,
        branch_id: String,
        #[serde(default)]
        step: Option<u64>,
        #[serde(default)]
        time_s: Option<f64>,
        #[serde(default)]
        speed: Option<f64>,
    },
    InterveneCmd {
        action: ClientInterveneAction,
        branch: String,
        #[serde(default)]
        target_branch: Option<String>,
        at_step: u64,
        #[serde(default)]
        entity: Option<String>,
        actor: String,
        #[serde(default)]
        payload: Option<serde_json::Value>,
    },
    Ping {
        client_ts_ms: u64,
    },
    /// M3 v0.3.0: 6-DoF DLS Drag-IK target command from Web Studio teleoperation gizmo.
    DragIkTarget {
        target_pos: Vec3,
        /// Studio unit quaternion `[x, y, z, w]` (translated to MuJoCo `[w, x, y, z]`).
        #[serde(default = "default_studio_quat")]
        target_quat: StudioQuat,
        /// Gripper openness `[0.0 = closed, 1.0 = open]`.
        #[serde(default = "default_gripper_open")]
        gripper_open: f64,
        /// Maximum end-effector linear velocity in m/s (`(0, 5.0]`).
        #[serde(default = "default_drag_ik_linear_vel")]
        max_linear_vel_m_s: f64,
        #[serde(default)]
        source: DragIkSource,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        steps: Option<u64>,
    },
    /// M3 v0.3.0: sandboxed dataset / `.actuabundle` export request.
    ExportDataset {
        format: DatasetExportFormat,
        branch_id: String,
        #[serde(default)]
        include_cameras: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        out: Option<String>,
    },
    /// v0.4.0: dynamic N-DoF joint target command (finite-checked & limit-clamped).
    SetJointTargets {
        targets: BTreeMap<String, f64>,
    },
    /// v0.4.0: reset simulation cleanly to keyframe `"home"` (or initial `qpos`/`ctrl`).
    ResetHome,
}

fn default_studio_quat() -> StudioQuat {
    [0.0, 0.0, 0.0, 1.0]
}

fn default_gripper_open() -> f64 {
    1.0
}

fn default_drag_ik_linear_vel() -> f64 {
    0.5
}
