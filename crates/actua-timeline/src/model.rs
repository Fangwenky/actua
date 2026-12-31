// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Event-Sourced deterministic timeline data structures (PRD Section 5.1 & alignment.md).

use crate::aggregator::AggregatorState;
use actua_kernel::SceneSpec;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ops::Range;
use std::sync::Arc;

/// Monotonic timeline node identifier.
pub type NodeId = u64;

/// Named timeline branch identifier.
pub type BranchName = String;

/// Frozen default handoff blending window from `docs/alignment.md` (200 ms, configurable 100-500 ms).
pub const DEFAULT_HANDOFF_BLENDING_MS: f64 = 200.0;

/// Immutable compiled scene root shared CoW across timeline branches.
#[derive(Debug, Clone)]
pub struct CompiledRoot {
    pub root_hash: [u8; 32],
    pub dsl_source: String,
    pub kernel_abi_hash: [u8; 32],
    pub provenance_tag: String,
    pub dt_ns: u64,
    pub scene_spec: Arc<SceneSpec>,
}

/// Source actor of a deterministic timeline intervention.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ActorKind {
    Agent,
    HumanViewport,
    HumanTeleop,
    Policy,
    Script,
}

/// Category of deterministic intervention event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InterventionKind {
    ApplyImpulse,
    DragForce,
    SetPose,
    SetParam,
    ActionCmd,
    ControlTakeover,
}

/// Deterministic f64/structured payload carried by an `InterventionEvent`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum InterventionPayload {
    ApplyWrench {
        force: [f64; 3],
        torque: [f64; 3],
        /// Number of simulation steps to apply the wrench before clearing (1 = single-step impulse).
        duration_steps: u64,
    },
    DragForce {
        target_pos: [f64; 3],
        kp: f64,
        kd: f64,
        max_force_n: f64,
    },
    SetPose {
        pos: [f64; 3],
        quat: [f64; 4],
    },
    SetVelocity {
        lin_vel: [f64; 3],
        ang_vel: [f64; 3],
    },
    SetFriction {
        friction: [f64; 3],
    },
    SetMass {
        mass_kg: f64,
    },
    SetControl {
        actuator: String,
        value: f64,
    },
    ControlTransition {
        new_state: ArbiterState,
        reset_action_chunk: bool,
    },
}

/// Step-aligned deterministic intervention event (PRD Section 5.1).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InterventionEvent {
    pub event_id: u64,
    /// Exact integer simulation step on which this intervention fires.
    pub step: u64,
    pub actor: ActorKind,
    pub kind: InterventionKind,
    pub entity: Option<String>,
    pub payload: InterventionPayload,
}

/// 7-state human/policy control arbitration state machine (PRD 4.3 & alignment.md).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ArbiterState {
    #[default]
    Idle,
    PolicyAutonomous,
    PolicyUnderPerturbation,
    HumanPausedEdit,
    HumanTakeover,
    HandoffBlending {
        remaining_ms: f64,
        total_ms: f64,
        reset_action_chunk: bool,
    },
    FaultEstop,
}

impl ArbiterState {
    /// Construct the default 200ms handoff blending state with mandatory `reset_action_chunk = true`.
    pub fn default_handoff_blending() -> Self {
        Self::HandoffBlending {
            remaining_ms: DEFAULT_HANDOFF_BLENDING_MS,
            total_ms: DEFAULT_HANDOFF_BLENDING_MS,
            reset_action_chunk: true,
        }
    }
}

/// Compact node-level physical metrics digest used for fast A/B branch comparison.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MetricsDigest {
    pub max_contact_force_n: f64,
    pub max_contact_force_t_s: Option<f64>,
    pub max_contact_pair: Option<(String, String)>,
    pub total_impulse_ns: f64,
    pub impact_count: u64,
    pub first_impact_s: Option<f64>,
    pub settling_time_s: Option<f64>,
    pub max_speed_mps: f64,
    pub max_penetration_mm: f64,
    pub solver_iters_max: u32,
    pub e_initial_j: f64,
    pub e_final_j: f64,
    pub dissipated_j: f64,
    pub energy_drift_pct: f64,
    pub final_positions: BTreeMap<String, [f64; 3]>,
    pub final_speeds: BTreeMap<String, f64>,
    pub max_displacements_m: BTreeMap<String, f64>,
    pub upright_angles_deg: BTreeMap<String, f64>,
}

/// Event-Sourced DAG node (lightweight metadata supporting Git-like fork/checkout/replay).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TimelineNode {
    pub id: NodeId,
    pub parent: Option<NodeId>,
    pub root_hash: [u8; 32],
    pub step: u64,
    pub sim_time_ns: u64,
    pub seed: u64,
    /// Slice into append-only `TimelineStore::events` applied during this transition.
    pub event_range: Range<usize>,
    pub metrics_digest: MetricsDigest,
    /// SHA-256 of deterministic kernel state blob at this node.
    pub state_hash: [u8; 32],
}

/// Accelerated seek & fork snapshot (PRD Section 5.1).
#[derive(Debug, Clone)]
pub struct KeyframeSnapshot {
    pub node_id: NodeId,
    pub step: u64,
    pub kernel_state_blob: Arc<[u8]>,
    pub rng_state: [u8; 32],
    pub arbiter_state: ArbiterState,
    pub event_aggregator_state: AggregatorState,
}
