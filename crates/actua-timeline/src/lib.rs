// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-timeline`: Event-Sourced deterministic timeline DAG, keyframe snapshots,
//! branch fork & A/B metric comparison, physical cherry-pick, and physical event aggregator.

pub mod aggregator;
pub mod bundle;
pub mod datasets;
pub mod human_diff;
pub mod model;
pub mod parquet;
pub mod store;

pub use aggregator::{
    AggregatorState, ContactForcePeak, EnergyHealthSummary, EntityFinalSummary, ObserveSummary,
    PhysicalEvent,
};
pub use bundle::{
    collect_dsl_vfs_assets, compute_bundle_trajectory_sha256, decode_base64, encode_base64,
    record_actuabundle, replay_and_verify_bundle, validate_bundle_asset_rel_path, ActuaBundle,
    BundleCheckpoint, BundleError, BundleReplayReport, BundleStepRecord, ACTUABUNDLE_FORMAT,
    ACTUABUNDLE_VERSION, MAX_ACTUABUNDLE_BYTES, MAX_BUNDLE_VFS_FILES, REQUIRED_BUNDLE_MEMBERS,
};
pub use datasets::{
    compute_directory_sha256, export_lerobot_v2, export_rlds, is_human_intervention_state,
    record_dataset_episode, CameraFrameRenderer, DatasetCameraSpec, DatasetEpisode,
    DatasetExportReport, DatasetStep,
};
pub use human_diff::{
    CausalMetricSnapshot, GoalChangeEntry, HumanCausalDiffTracker, HumanCausalImpact,
    HumanDiffEntry, HumanInterventionRecord, HumanMagnitudeDelta, PollHumanDiff, TakeoverSpanDelta,
    MAX_POLL_HUMAN_EVENTS,
};
pub use model::{
    ActiveSpringDrag, ActorKind, ArbiterState, BranchName, CompiledRoot, InterventionEvent,
    InterventionKind, InterventionPayload, KeyframeSnapshot, MetricsDigest, NodeId, TimelineNode,
    DEFAULT_HANDOFF_BLENDING_MS, MAX_HANDOFF_BLENDING_MS, MIN_HANDOFF_BLENDING_MS,
};
pub use parquet::{write_parquet_bytes, write_parquet_file, ParquetColumn};
pub use store::{replay_from_root, BranchComparison, ReplayResult, TimelineError, TimelineStore};
