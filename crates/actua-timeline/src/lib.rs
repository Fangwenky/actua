// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-timeline`: Event-Sourced deterministic timeline DAG, keyframe snapshots,
//! branch fork & A/B metric comparison, physical cherry-pick, and physical event aggregator.

pub mod aggregator;
pub mod model;
pub mod store;

pub use aggregator::{
    AggregatorState, ContactForcePeak, EnergyHealthSummary, EntityFinalSummary, ObserveSummary,
    PhysicalEvent,
};
pub use model::{
    ActorKind, ArbiterState, BranchName, CompiledRoot, InterventionEvent, InterventionKind,
    InterventionPayload, KeyframeSnapshot, MetricsDigest, NodeId, TimelineNode,
    DEFAULT_HANDOFF_BLENDING_MS, MAX_HANDOFF_BLENDING_MS, MIN_HANDOFF_BLENDING_MS,
};
pub use store::{replay_from_root, BranchComparison, ReplayResult, TimelineError, TimelineStore};
