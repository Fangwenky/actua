// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-server`: Local HTTP + WebSocket simulation server aligned 1:1 with
//! Actua Web Studio (`apps/studio/src/protocol/{types.ts,wsClient.ts,handoff.ts}`).

pub mod protocol;
pub mod server;
pub mod session;

pub use protocol::{
    clamp_handoff_blend_ms, encode_base64, is_safe_branch_id, is_safe_camera_id, is_safe_diff_id,
    mujoco_quat_to_studio, studio_quat_to_mujoco, AuthoritySource, CameraPipEncoding,
    ClientCapabilities, ClientInterveneAction, ClientToServerMessage, ContactForceSample,
    ControlState, DatasetExportFormat, DiagnosticEnvelope, DragIkSource, GoalStatus,
    JointTelemetrySample, PerturbationOp, PlaybackAction, PolicyClockMode, PresetDescriptor,
    RigidBodyPose, ServerToClientMessage, SimEventRecord, SitePoseCompact, StudioQuat,
    TakeoverSpan, TelemetrySnapshot, TimelineBranch, TimelineMarker, DEFAULT_HANDOFF_BLEND_MS,
    MAX_CAMERA_PIP_B64_LENGTH, MAX_CAMERA_PIP_DIMENSION, MAX_DRAG_IK_LINEAR_VEL_M_S,
    MAX_EXPORT_PATH_LEN, MAX_HANDOFF_BLEND_MS, MAX_HUMAN_DIFF_METRIC_KEYS,
    MAX_HUMAN_DIFF_SUMMARY_LEN, MAX_JOINT_TELEMETRY_COUNT, MAX_UPLOAD_FILES,
    MAX_UPLOAD_SINGLE_FILE_BYTES, MAX_UPLOAD_TOTAL_BYTES, MIN_HANDOFF_BLEND_MS,
    STUDIO_PROTOCOL_VERSION,
};
pub use server::{
    spawn_server, spawn_server_with_config, validate_bind_addr, RunningServer, ServerConfig,
};
pub use session::StudioSession;
