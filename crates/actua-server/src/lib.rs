// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-server`: Local HTTP + WebSocket simulation server aligned 1:1 with
//! Actua Web Studio (`apps/studio/src/protocol/{types.ts,wsClient.ts,handoff.ts}`).

pub mod protocol;
pub mod server;
pub mod session;

pub use protocol::{
    clamp_handoff_blend_ms, encode_base64, is_safe_camera_id, mujoco_quat_to_studio,
    studio_quat_to_mujoco, AuthoritySource, CameraPipEncoding, ClientCapabilities,
    ClientInterveneAction, ClientToServerMessage, ContactForceSample, ControlState,
    DiagnosticEnvelope, GoalStatus, JointTelemetrySample, PerturbationOp, PlaybackAction,
    PolicyClockMode, RigidBodyPose, ServerToClientMessage, SimEventRecord, StudioQuat,
    TakeoverSpan, TelemetrySnapshot, TimelineBranch, TimelineMarker, DEFAULT_HANDOFF_BLEND_MS,
    MAX_CAMERA_PIP_B64_LENGTH, MAX_CAMERA_PIP_DIMENSION, MAX_HANDOFF_BLEND_MS,
    MAX_JOINT_TELEMETRY_COUNT, MIN_HANDOFF_BLEND_MS, STUDIO_PROTOCOL_VERSION,
};
pub use server::{spawn_server, RunningServer};
pub use session::StudioSession;
