// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Exact wire-compatible Rust mirror of `apps/studio/src/protocol/types.ts` (SimWeb PR #2 & PR #6, v0.2.0).
//!
//! Note on quaternion layout:
//! - MuJoCo / `actua-kernel` uses `[w, x, y, z]`
//! - Web Studio (`types.ts` / Three.js) uses `[x, y, z, w]`
//!
//! Use `mujoco_quat_to_studio` and `studio_quat_to_mujoco` at the protocol boundary.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const STUDIO_PROTOCOL_VERSION: &str = "0.2.0";
pub const DEFAULT_HANDOFF_BLEND_MS: u64 = 200;
pub const MIN_HANDOFF_BLEND_MS: u64 = 100;
pub const MAX_HANDOFF_BLEND_MS: u64 = 500;

pub const MAX_CAMERA_PIP_DIMENSION: u32 = 4096;
pub const MAX_CAMERA_PIP_B64_LENGTH: usize = 4 * 1024 * 1024;
pub const MAX_JOINT_TELEMETRY_COUNT: usize = 128;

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
}

// ---- STUDIO -> SERVER MESSAGES ----

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClientCapabilities {
    pub supports_handoff_blending: bool,
    pub default_handoff_blend_ms: u64,
    pub supports_human_perturb: bool,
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
}
