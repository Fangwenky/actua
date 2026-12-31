// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-server`: Local HTTP + WebSocket simulation server aligned 1:1 with
//! Actua Web Studio (`apps/studio/src/protocol/{types.ts,wsClient.ts,handoff.ts}`).

pub mod protocol;
pub mod server;
pub mod session;

pub use protocol::{
    clamp_handoff_blend_ms, mujoco_quat_to_studio, studio_quat_to_mujoco, AuthoritySource,
    ClientCapabilities, ClientInterveneAction, ClientToServerMessage, ContactForceSample,
    ControlState, DiagnosticEnvelope, GoalStatus, PerturbationOp, PlaybackAction, RigidBodyPose,
    ServerToClientMessage, SimEventRecord, StudioQuat, TakeoverSpan, TelemetrySnapshot,
    TimelineBranch, TimelineMarker, DEFAULT_HANDOFF_BLEND_MS, MAX_HANDOFF_BLEND_MS,
    MIN_HANDOFF_BLEND_MS, STUDIO_PROTOCOL_VERSION,
};
pub use server::{spawn_server, RunningServer};
pub use session::StudioSession;
