// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `TimelineStore`: Event-Sourced DAG, LRU KeyframeSnapshot pool, deterministic
//! ChaCha8Rng replay, branch fork, physical cherry-pick, and A/B metric comparison.

use crate::aggregator::{AggregatorState, ObserveSummary};
use crate::model::{
    ActiveSpringDrag, ArbiterState, BranchName, CompiledRoot, InterventionEvent,
    InterventionPayload, KeyframeSnapshot, MetricsDigest, NodeId, TimelineNode,
};
use actua_kernel::{
    compute_spring_damper_force, KernelError, KernelProvenance, Perturbation, SceneSpec, SimKernel,
    SimStateBlob, SpringDamperParams,
};
use lru::LruCache;
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, HashMap};
use std::num::NonZeroUsize;
use std::ops::Range;
use std::sync::Arc;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum TimelineError {
    #[error("unknown branch '{0}'")]
    UnknownBranch(String),
    #[error("unknown node {0}")]
    UnknownNode(NodeId),
    #[error("unknown compiled root")]
    UnknownRoot,
    #[error("branch '{0}' already exists")]
    BranchExists(String),
    #[error("no keyframe snapshot available for node {0}")]
    MissingSnapshot(NodeId),
    #[error("intervention step {step} out of valid range [{start_step}, {end_step})")]
    InterventionOutOfRange {
        step: u64,
        start_step: u64,
        end_step: u64,
    },
    #[error("invalid arbiter state transition: {0}")]
    InvalidArbiterTransition(String),
    #[error("invalid intervention payload: {0}")]
    InvalidIntervention(String),
    #[error("kernel error: {0}")]
    Kernel(#[from] KernelError),
}

/// Output of a deterministic replay from a `CompiledRoot`.
#[derive(Debug, Clone)]
pub struct ReplayResult {
    pub branch: BranchName,
    pub final_step: u64,
    pub sim_time_s: f64,
    pub final_state: SimStateBlob,
    pub state_hash: [u8; 32],
    pub telemetry_hash: [u8; 32],
    pub qpos: Vec<f64>,
    pub qvel: Vec<f64>,
    pub metrics: MetricsDigest,
    pub observe_summary: ObserveSummary,
    pub arbiter_state: ArbiterState,
}

/// Structured A/B metric delta between two timeline branches.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BranchComparison {
    pub branch_a: String,
    pub branch_b: String,
    pub node_a: NodeId,
    pub node_b: NodeId,
    pub step_a: u64,
    pub step_b: u64,
    pub peak_contact_force_delta_n: f64,
    pub peak_contact_force_delta_pct: Option<f64>,
    pub total_impulse_delta_ns: f64,
    pub first_impact_delta_s: Option<f64>,
    pub settling_time_delta_s: Option<f64>,
    pub energy_final_delta_j: f64,
    pub entity_position_deltas_m: BTreeMap<String, [f64; 3]>,
    pub entity_distance_deltas_m: BTreeMap<String, f64>,
    pub summary_lines: Vec<String>,
}

/// Event-Sourced Timeline DAG & KeyframeSnapshot LRU store (PRD Section 5.1).
pub struct TimelineStore {
    pub roots: HashMap<[u8; 32], Arc<CompiledRoot>>,
    /// Immutable step-0 kernel state blobs per `CompiledRoot` (never evicted by LRU)
    /// so any evicted snapshot can always be deterministically reconstructed via replay.
    root_initial_states: HashMap<[u8; 32], Arc<[u8]>>,
    pub nodes: HashMap<NodeId, TimelineNode>,
    pub branches: BTreeMap<BranchName, NodeId>,
    pub active_branch: BranchName,
    pub events: Vec<InterventionEvent>,
    pub keyframe_cache: LruCache<(NodeId, u64), KeyframeSnapshot>,
    pub keyframe_interval: u64,
    next_node_id: NodeId,
    next_event_id: u64,
}

impl TimelineStore {
    /// Create a new empty `TimelineStore` with the given LRU snapshot capacity and keyframe interval.
    pub fn new(cache_capacity: usize, keyframe_interval: u64) -> Self {
        let cap = NonZeroUsize::new(cache_capacity.max(1)).unwrap();
        Self {
            roots: HashMap::new(),
            root_initial_states: HashMap::new(),
            nodes: HashMap::new(),
            branches: BTreeMap::new(),
            active_branch: "main".to_string(),
            events: Vec::new(),
            keyframe_cache: LruCache::new(cap),
            keyframe_interval: keyframe_interval.max(1),
            next_node_id: 1,
            next_event_id: 1,
        }
    }

    /// Register an immutable `CompiledRoot` (deduplicated by content hash).
    pub fn register_root(
        &mut self,
        dsl_source: impl Into<String>,
        scene_spec: SceneSpec,
        provenance: &KernelProvenance,
    ) -> Arc<CompiledRoot> {
        let dsl_source = dsl_source.into();
        let mut h = Sha256::new();
        h.update(b"actua-root-v1:");
        h.update(dsl_source.as_bytes());
        h.update(provenance.abi_hash);
        h.update(scene_spec.world.dt_ns().to_le_bytes());
        if let Ok(spec_json) = serde_json::to_vec(&scene_spec) {
            h.update(&spec_json);
        }
        let root_hash: [u8; 32] = h.finalize().into();

        if let Some(existing) = self.roots.get(&root_hash) {
            return Arc::clone(existing);
        }

        let root = Arc::new(CompiledRoot {
            root_hash,
            dsl_source,
            kernel_abi_hash: provenance.abi_hash,
            provenance_tag: provenance.platform_tag.clone(),
            dt_ns: scene_spec.world.dt_ns(),
            scene_spec: Arc::new(scene_spec),
        });
        self.roots.insert(root_hash, Arc::clone(&root));
        root
    }

    /// Initialize a branch root node at `step = 0` from a freshly compiled kernel.
    pub fn init_branch(
        &mut self,
        branch: impl Into<String>,
        root: Arc<CompiledRoot>,
        seed: u64,
        kernel: &mut dyn SimKernel,
    ) -> Result<NodeId, TimelineError> {
        let branch = branch.into();
        kernel.reset_model_params(&root.scene_spec)?;
        kernel.forward()?;
        let state = kernel.capture_state()?;
        let state_hash = state.sha256();
        let state_arc: Arc<[u8]> = Arc::from(state.bytes.into_boxed_slice());
        self.root_initial_states
            .entry(root.root_hash)
            .or_insert_with(|| Arc::clone(&state_arc));

        let mut agg = AggregatorState::default();
        agg.observe_step(kernel, kernel.dt());
        let digest = agg.to_metrics_digest();

        let node_id = self.alloc_node_id();
        let node = TimelineNode {
            id: node_id,
            parent: None,
            root_hash: root.root_hash,
            step: 0,
            sim_time_ns: 0,
            seed,
            event_range: self.events.len()..self.events.len(),
            metrics_digest: digest,
            state_hash,
        };

        let rng_state = seed_to_rng_state(seed);
        let snap = KeyframeSnapshot {
            node_id,
            step: 0,
            kernel_state_blob: state_arc,
            rng_state,
            arbiter_state: ArbiterState::Idle,
            event_aggregator_state: agg,
            active_wrenches: BTreeMap::new(),
            active_spring_drags: BTreeMap::new(),
            friction_overrides: BTreeMap::new(),
            mass_overrides: BTreeMap::new(),
        };

        self.nodes.insert(node_id, node);
        self.keyframe_cache.put((node_id, 0), snap);
        self.branches.insert(branch.clone(), node_id);
        self.active_branch = branch;
        Ok(node_id)
    }

    /// Fetch or deterministically reconstruct a `KeyframeSnapshot` for `node_id`.
    ///
    /// If the requested snapshot was evicted from the LRU pool, replays deterministically
    /// from the nearest cached ancestor snapshot (or `CompiledRoot` step-0 state) and
    /// repopulates the cache.
    pub fn recover_snapshot(
        &mut self,
        node_id: NodeId,
        kernel: &mut dyn SimKernel,
    ) -> Result<KeyframeSnapshot, TimelineError> {
        let target_node = self
            .nodes
            .get(&node_id)
            .ok_or(TimelineError::UnknownNode(node_id))?
            .clone();

        if let Some(snap) = self
            .keyframe_cache
            .get(&(node_id, target_node.step))
            .cloned()
        {
            return Ok(snap);
        }

        let root = self
            .roots
            .get(&target_node.root_hash)
            .ok_or(TimelineError::UnknownRoot)?
            .clone();
        let chain = self.lineage(node_id)?;

        // Search backwards along lineage for nearest cached ancestor snapshot.
        let mut anchor_idx: Option<usize> = None;
        let mut anchor_snap: Option<KeyframeSnapshot> = None;
        for idx in (0..chain.len()).rev() {
            let n = &chain[idx];
            if let Some(s) = self.keyframe_cache.get(&(n.id, n.step)).cloned() {
                anchor_idx = Some(idx);
                anchor_snap = Some(s);
                break;
            }
        }

        let dt_s = kernel.dt();
        let (
            start_chain_idx,
            mut cur_step,
            mut agg,
            mut arbiter,
            mut rng_state,
            mut active_wrenches,
            mut active_spring_drags,
            mut friction_overrides,
            mut mass_overrides,
        ) = if let (Some(idx), Some(snap)) = (anchor_idx, anchor_snap) {
            restore_snapshot_into_kernel(&snap, &root, kernel)?;
            (
                idx + 1,
                snap.step,
                snap.event_aggregator_state,
                snap.arbiter_state,
                snap.rng_state,
                snap.active_wrenches,
                snap.active_spring_drags,
                snap.friction_overrides,
                snap.mass_overrides,
            )
        } else {
            let init_blob = self
                .root_initial_states
                .get(&root.root_hash)
                .ok_or(TimelineError::MissingSnapshot(node_id))?
                .clone();
            kernel.reset_model_params(&root.scene_spec)?;
            kernel.restore_state(&SimStateBlob {
                bytes: init_blob.to_vec(),
            })?;
            let mut init_agg = AggregatorState::default();
            init_agg.observe_step(kernel, dt_s);
            let root_seed = chain[0].seed;
            (
                1,
                0,
                init_agg,
                ArbiterState::Idle,
                seed_to_rng_state(root_seed),
                BTreeMap::new(),
                BTreeMap::new(),
                BTreeMap::new(),
                BTreeMap::new(),
            )
        };

        // Replay each remaining lineage segment deterministically.
        for seg_idx in start_chain_idx..chain.len() {
            let seg_node = &chain[seg_idx];
            if seg_idx > 0 && seg_node.seed != chain[seg_idx - 1].seed {
                rng_state = seed_to_rng_state(seg_node.seed);
            }
            let mut seg_events = self.events[seg_node.event_range.clone()].to_vec();
            seg_events.sort_by_key(|e| (e.step, e.event_id));
            let mut ev_cursor = 0usize;

            while cur_step < seg_node.step {
                clear_expired_forces(
                    cur_step,
                    kernel,
                    &mut active_wrenches,
                    &mut active_spring_drags,
                    &mut arbiter,
                )?;

                while ev_cursor < seg_events.len() && seg_events[ev_cursor].step <= cur_step {
                    let ev = &seg_events[ev_cursor];
                    ev_cursor += 1;
                    if ev.step == cur_step {
                        apply_intervention_event(
                            ev,
                            kernel,
                            &mut arbiter,
                            &mut active_wrenches,
                            &mut active_spring_drags,
                            &mut friction_overrides,
                            &mut mass_overrides,
                        )?;
                    }
                }

                apply_active_spring_drags(kernel, &active_spring_drags)?;

                rng_state = advance_rng_state(rng_state, cur_step);
                kernel.step()?;
                arbiter.step_countdown(dt_s * 1000.0);
                cur_step += 1;
                agg.observe_step(kernel, dt_s);
            }
        }

        let final_state = kernel.capture_state()?;
        let recovered = KeyframeSnapshot {
            node_id,
            step: target_node.step,
            kernel_state_blob: Arc::from(final_state.bytes.into_boxed_slice()),
            rng_state,
            arbiter_state: arbiter,
            event_aggregator_state: agg,
            active_wrenches,
            active_spring_drags,
            friction_overrides,
            mass_overrides,
        };
        self.keyframe_cache
            .put((node_id, target_node.step), recovered.clone());
        Ok(recovered)
    }

    /// Advance a branch by `steps`, applying any step-aligned `interventions` deterministically.
    pub fn advance_branch(
        &mut self,
        branch: &str,
        steps: u64,
        mut interventions: Vec<InterventionEvent>,
        kernel: &mut dyn SimKernel,
    ) -> Result<NodeId, TimelineError> {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let head_node = self
            .nodes
            .get(&head_id)
            .ok_or(TimelineError::UnknownNode(head_id))?
            .clone();
        let root = self
            .roots
            .get(&head_node.root_hash)
            .ok_or(TimelineError::UnknownRoot)?
            .clone();

        let start_step = head_node.step;
        let end_step = start_step + steps;

        // Validate all intervention steps lie strictly within [start_step, end_step) BEFORE mutating store.
        for ev in &interventions {
            if ev.step < start_step || ev.step >= end_step {
                return Err(TimelineError::InterventionOutOfRange {
                    step: ev.step,
                    start_step,
                    end_step,
                });
            }
        }

        // Recover head snapshot (replaying from nearest cached ancestor or CompiledRoot if LRU-evicted)
        // and restore baseline model params + branch overrides + kernel data state cleanly.
        let head_snap = self.recover_snapshot(head_id, kernel)?;
        restore_snapshot_into_kernel(&head_snap, &root, kernel)?;

        let mut agg = head_snap.event_aggregator_state;
        let mut arbiter = head_snap.arbiter_state;
        let mut rng_state = head_snap.rng_state;
        let mut active_wrenches = head_snap.active_wrenches;
        let mut active_spring_drags = head_snap.active_spring_drags;
        let mut friction_overrides = head_snap.friction_overrides;
        let mut mass_overrides = head_snap.mass_overrides;

        // Assign monotonic event IDs and sort deterministically by (step, event_id)
        for ev in &mut interventions {
            if ev.event_id == 0 {
                ev.event_id = self.alloc_event_id();
            }
        }
        interventions.sort_by_key(|e| (e.step, e.event_id));

        let new_node_id = self.alloc_node_id();
        let dt_s = kernel.dt();
        let mut ev_cursor = 0usize;
        let mut staged_keyframes: Vec<KeyframeSnapshot> = Vec::new();

        for cur_step in start_step..end_step {
            clear_expired_forces(
                cur_step,
                kernel,
                &mut active_wrenches,
                &mut active_spring_drags,
                &mut arbiter,
            )?;

            // Apply all interventions scheduled for `cur_step`
            while ev_cursor < interventions.len() && interventions[ev_cursor].step <= cur_step {
                let ev = &interventions[ev_cursor];
                ev_cursor += 1;
                if ev.step == cur_step {
                    // Snapshot right before intervention if not already staged/cached
                    if self.keyframe_cache.peek(&(new_node_id, cur_step)).is_none()
                        && staged_keyframes.last().map(|s| s.step) != Some(cur_step)
                    {
                        let pre = kernel.capture_state()?;
                        staged_keyframes.push(KeyframeSnapshot {
                            node_id: new_node_id,
                            step: cur_step,
                            kernel_state_blob: Arc::from(pre.bytes.into_boxed_slice()),
                            rng_state,
                            arbiter_state: arbiter,
                            event_aggregator_state: agg.clone(),
                            active_wrenches: active_wrenches.clone(),
                            active_spring_drags: active_spring_drags.clone(),
                            friction_overrides: friction_overrides.clone(),
                            mass_overrides: mass_overrides.clone(),
                        });
                    }
                    apply_intervention_event(
                        ev,
                        kernel,
                        &mut arbiter,
                        &mut active_wrenches,
                        &mut active_spring_drags,
                        &mut friction_overrides,
                        &mut mass_overrides,
                    )?;
                }
            }

            // Recompute & apply all active virtual spring-damper drags at this exact integer step
            apply_active_spring_drags(kernel, &active_spring_drags)?;

            // Advance deterministic PRNG state tied to step
            rng_state = advance_rng_state(rng_state, cur_step);

            kernel.step()?;
            arbiter.step_countdown(dt_s * 1000.0);
            let next_step = cur_step + 1;
            agg.observe_step(kernel, dt_s);

            // Periodic keyframe checkpointing
            if next_step % self.keyframe_interval == 0 && next_step < end_step {
                let blob = kernel.capture_state()?;
                staged_keyframes.push(KeyframeSnapshot {
                    node_id: new_node_id,
                    step: next_step,
                    kernel_state_blob: Arc::from(blob.bytes.into_boxed_slice()),
                    rng_state,
                    arbiter_state: arbiter,
                    event_aggregator_state: agg.clone(),
                    active_wrenches: active_wrenches.clone(),
                    active_spring_drags: active_spring_drags.clone(),
                    friction_overrides: friction_overrides.clone(),
                    mass_overrides: mass_overrides.clone(),
                });
            }
        }

        let final_state = kernel.capture_state()?;
        let state_hash = final_state.sha256();
        let digest = agg.to_metrics_digest();

        // Commit events, keyframes, node, and branch head atomically after execution succeeds.
        let ev_start = self.events.len();
        self.events.extend(interventions);
        let ev_end = self.events.len();

        for snap in staged_keyframes {
            self.keyframe_cache.put((snap.node_id, snap.step), snap);
        }

        let node = TimelineNode {
            id: new_node_id,
            parent: Some(head_id),
            root_hash: root.root_hash,
            step: end_step,
            sim_time_ns: end_step * root.dt_ns,
            seed: head_node.seed,
            event_range: ev_start..ev_end,
            metrics_digest: digest,
            state_hash,
        };

        self.keyframe_cache.put(
            (new_node_id, end_step),
            KeyframeSnapshot {
                node_id: new_node_id,
                step: end_step,
                kernel_state_blob: Arc::from(final_state.bytes.into_boxed_slice()),
                rng_state,
                arbiter_state: arbiter,
                event_aggregator_state: agg,
                active_wrenches,
                active_spring_drags,
                friction_overrides,
                mass_overrides,
            },
        );
        self.nodes.insert(new_node_id, node);
        self.branches.insert(branch.to_string(), new_node_id);
        Ok(new_node_id)
    }

    /// Immediately cancel an active virtual spring-damper drag (or wrench) on `entity`
    /// at the branch head snapshot (used when a user releases a viewport drag handle).
    pub fn clear_active_spring_drag(&mut self, branch: &str, entity: &str) {
        if let Some(&head_id) = self.branches.get(branch) {
            if let Some(node) = self.nodes.get(&head_id) {
                if let Some(snap) = self.keyframe_cache.get_mut(&(head_id, node.step)) {
                    snap.active_spring_drags.remove(entity);
                    snap.active_wrenches.remove(entity);
                    if snap.active_spring_drags.is_empty()
                        && snap.active_wrenches.is_empty()
                        && snap.arbiter_state == ArbiterState::PolicyUnderPerturbation
                    {
                        snap.arbiter_state = ArbiterState::PolicyAutonomous;
                    }
                }
            }
        }
    }

    /// Fork a new branch from an existing branch head (or a specific ancestor `NodeId`).
    pub fn fork_branch(
        &mut self,
        source_branch: &str,
        at_node: Option<NodeId>,
        new_branch: impl Into<String>,
        new_seed: Option<u64>,
    ) -> Result<NodeId, TimelineError> {
        let new_branch = new_branch.into();
        if self.branches.contains_key(&new_branch) {
            return Err(TimelineError::BranchExists(new_branch));
        }
        let src_node_id = match at_node {
            Some(id) => id,
            None => *self
                .branches
                .get(source_branch)
                .ok_or_else(|| TimelineError::UnknownBranch(source_branch.to_string()))?,
        };
        let src_node = self
            .nodes
            .get(&src_node_id)
            .ok_or(TimelineError::UnknownNode(src_node_id))?
            .clone();

        if let Some(seed) = new_seed {
            let fork_id = self.alloc_node_id();
            let fork_node = TimelineNode {
                id: fork_id,
                parent: Some(src_node_id),
                root_hash: src_node.root_hash,
                step: src_node.step,
                sim_time_ns: src_node.sim_time_ns,
                seed,
                event_range: self.events.len()..self.events.len(),
                metrics_digest: src_node.metrics_digest.clone(),
                state_hash: src_node.state_hash,
            };
            if let Some(mut snap) = self
                .keyframe_cache
                .get(&(src_node_id, src_node.step))
                .cloned()
            {
                snap.node_id = fork_id;
                snap.rng_state = seed_to_rng_state(seed);
                self.keyframe_cache.put((fork_id, fork_node.step), snap);
            }
            self.nodes.insert(fork_id, fork_node);
            self.branches.insert(new_branch, fork_id);
            Ok(fork_id)
        } else {
            self.branches.insert(new_branch, src_node_id);
            Ok(src_node_id)
        }
    }

    /// Switch the active branch.
    pub fn checkout_branch(&mut self, branch: &str) -> Result<NodeId, TimelineError> {
        let &id = self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        self.active_branch = branch.to_string();
        Ok(id)
    }

    /// Collect the full ordered lineage of `TimelineNode`s from root to `node_id`.
    pub fn lineage(&self, node_id: NodeId) -> Result<Vec<TimelineNode>, TimelineError> {
        let mut chain = Vec::new();
        let mut cur = Some(node_id);
        while let Some(id) = cur {
            let n = self
                .nodes
                .get(&id)
                .ok_or(TimelineError::UnknownNode(id))?
                .clone();
            cur = n.parent;
            chain.push(n);
        }
        chain.reverse();
        Ok(chain)
    }

    /// Collect all `InterventionEvent`s along a branch lineage from step 0 to head.
    pub fn branch_events(&self, branch: &str) -> Result<Vec<InterventionEvent>, TimelineError> {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let chain = self.lineage(head_id)?;
        let mut out = Vec::new();
        for node in chain {
            out.extend_from_slice(&self.events[node.event_range]);
        }
        out.sort_by_key(|e| (e.step, e.event_id));
        Ok(out)
    }

    /// Deterministically replay a branch from its `CompiledRoot` using a fresh kernel instance.
    pub fn replay_branch<K, F>(
        &self,
        branch: &str,
        mut make_kernel: F,
    ) -> Result<ReplayResult, TimelineError>
    where
        K: SimKernel,
        F: FnMut(&SceneSpec) -> Result<K, KernelError>,
    {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let head = self
            .nodes
            .get(&head_id)
            .ok_or(TimelineError::UnknownNode(head_id))?;
        let root = self
            .roots
            .get(&head.root_hash)
            .ok_or(TimelineError::UnknownRoot)?;
        let events = self.branch_events(branch)?;

        let mut kernel = make_kernel(&root.scene_spec)?;
        replay_from_root(
            branch,
            head_id,
            root,
            head.seed,
            head.step,
            &events,
            &mut kernel,
        )
    }

    /// Produce a structured A/B comparison between two branches (PRD Section 5.1).
    pub fn compare_branches(
        &self,
        branch_a: &str,
        branch_b: &str,
    ) -> Result<BranchComparison, TimelineError> {
        let id_a = *self
            .branches
            .get(branch_a)
            .ok_or_else(|| TimelineError::UnknownBranch(branch_a.to_string()))?;
        let id_b = *self
            .branches
            .get(branch_b)
            .ok_or_else(|| TimelineError::UnknownBranch(branch_b.to_string()))?;
        let na = self
            .nodes
            .get(&id_a)
            .ok_or(TimelineError::UnknownNode(id_a))?;
        let nb = self
            .nodes
            .get(&id_b)
            .ok_or(TimelineError::UnknownNode(id_b))?;
        let ma = &na.metrics_digest;
        let mb = &nb.metrics_digest;

        let peak_contact_force_delta_n = mb.max_contact_force_n - ma.max_contact_force_n;
        let peak_contact_force_delta_pct = if ma.max_contact_force_n > 1e-6 {
            Some((peak_contact_force_delta_n / ma.max_contact_force_n) * 100.0)
        } else {
            None
        };
        let total_impulse_delta_ns = mb.total_impulse_ns - ma.total_impulse_ns;
        let first_impact_delta_s = match (ma.first_impact_s, mb.first_impact_s) {
            (Some(ta), Some(tb)) => Some(tb - ta),
            _ => None,
        };
        let settling_time_delta_s = match (ma.settling_time_s, mb.settling_time_s) {
            (Some(ta), Some(tb)) => Some(tb - ta),
            _ => None,
        };
        let energy_final_delta_j = mb.e_final_j - ma.e_final_j;

        let mut entity_position_deltas_m = BTreeMap::new();
        let mut entity_distance_deltas_m = BTreeMap::new();
        for (name, pa) in &ma.final_positions {
            if let Some(pb) = mb.final_positions.get(name) {
                let d = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
                let dist = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                entity_position_deltas_m.insert(name.clone(), d);
                entity_distance_deltas_m.insert(name.clone(), dist);
            }
        }

        let mut summary_lines = Vec::new();
        if let Some(pct) = peak_contact_force_delta_pct {
            summary_lines.push(format!(
                "Peak contact force changed by {:+.2}N ({:+.1}%) from '{branch_a}' to '{branch_b}'.",
                peak_contact_force_delta_n, pct
            ));
        }
        if let Some(dt_imp) = first_impact_delta_s {
            summary_lines.push(format!("First impact time shifted by {:+.4}s.", dt_imp));
        }
        for (name, &dist) in &entity_distance_deltas_m {
            if dist > 1e-4 {
                summary_lines.push(format!(
                    "Entity '{name}' final position diverged by {:.4}m.",
                    dist
                ));
            }
        }

        Ok(BranchComparison {
            branch_a: branch_a.to_string(),
            branch_b: branch_b.to_string(),
            node_a: id_a,
            node_b: id_b,
            step_a: na.step,
            step_b: nb.step,
            peak_contact_force_delta_n,
            peak_contact_force_delta_pct,
            total_impulse_delta_ns,
            first_impact_delta_s,
            settling_time_delta_s,
            energy_final_delta_j,
            entity_position_deltas_m,
            entity_distance_deltas_m,
            summary_lines,
        })
    }

    /// Physical cherry-pick: extract `InterventionEvent`s in `step_range` from `source_branch`
    /// and replay them onto a fresh branch forked from `target_branch`'s root.
    pub fn cherry_pick<K, F>(
        &mut self,
        source_branch: &str,
        step_range: Range<u64>,
        target_branch: &str,
        new_branch: impl Into<String>,
        mut make_kernel: F,
    ) -> Result<NodeId, TimelineError>
    where
        K: SimKernel,
        F: FnMut(&SceneSpec) -> Result<K, KernelError>,
    {
        let new_branch = new_branch.into();
        if self.branches.contains_key(&new_branch) {
            return Err(TimelineError::BranchExists(new_branch));
        }

        let src_events: Vec<InterventionEvent> = self
            .branch_events(source_branch)?
            .into_iter()
            .filter(|e| step_range.contains(&e.step))
            .collect();
        let mut combined = self.branch_events(target_branch)?;
        combined.extend(src_events);

        let tgt_head_id = *self
            .branches
            .get(target_branch)
            .ok_or_else(|| TimelineError::UnknownBranch(target_branch.to_string()))?;
        let tgt_head = self
            .nodes
            .get(&tgt_head_id)
            .ok_or(TimelineError::UnknownNode(tgt_head_id))?
            .clone();
        let root = self
            .roots
            .get(&tgt_head.root_hash)
            .ok_or(TimelineError::UnknownRoot)?
            .clone();

        let prev_active = self.active_branch.clone();
        let mut kernel = make_kernel(&root.scene_spec)?;
        let root_node = self.init_branch(&new_branch, root, tgt_head.seed, &mut kernel);
        self.active_branch = prev_active.clone();
        let _root_node = root_node?;

        match self.advance_branch(&new_branch, tgt_head.step, combined, &mut kernel) {
            Ok(id) => {
                self.active_branch = prev_active;
                Ok(id)
            }
            Err(err) => {
                self.branches.remove(&new_branch);
                self.active_branch = prev_active;
                Err(err)
            }
        }
    }

    /// Fetch the low-token `ObserveSummary` for a branch head (powers `observe(detail="summary")`).
    pub fn observe_summary(
        &mut self,
        branch: &str,
        max_events: usize,
    ) -> Result<ObserveSummary, TimelineError> {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let head = self
            .nodes
            .get(&head_id)
            .ok_or(TimelineError::UnknownNode(head_id))?
            .clone();
        if let Some(snap) = self.keyframe_cache.get(&(head_id, head.step)) {
            return Ok(snap
                .event_aggregator_state
                .to_observe_summary(branch, head_id, max_events));
        }
        let end_t_s = (head.sim_time_ns as f64) * 1e-9;
        Ok(ObserveSummary::from_metrics_digest(
            branch,
            head_id,
            end_t_s,
            &head.metrics_digest,
        ))
    }

    /// Fetch the full `ObserveSummary` for a branch head, reconstructing evicted snapshots
    /// deterministically via replay using `kernel` if needed.
    pub fn observe_summary_with_kernel(
        &mut self,
        branch: &str,
        max_events: usize,
        kernel: &mut dyn SimKernel,
    ) -> Result<ObserveSummary, TimelineError> {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let snap = self.recover_snapshot(head_id, kernel)?;
        Ok(snap
            .event_aggregator_state
            .to_observe_summary(branch, head_id, max_events))
    }

    /// Inspect the current `ArbiterState` of a branch head (recovering via replay if evicted).
    pub fn branch_arbiter_state(
        &mut self,
        branch: &str,
        kernel: &mut dyn SimKernel,
    ) -> Result<ArbiterState, TimelineError> {
        let head_id = *self
            .branches
            .get(branch)
            .ok_or_else(|| TimelineError::UnknownBranch(branch.to_string()))?;
        let snap = self.recover_snapshot(head_id, kernel)?;
        Ok(snap.arbiter_state)
    }

    fn alloc_node_id(&mut self) -> NodeId {
        let id = self.next_node_id;
        self.next_node_id += 1;
        id
    }

    fn alloc_event_id(&mut self) -> u64 {
        let id = self.next_event_id;
        self.next_event_id += 1;
        id
    }
}

/// Reset `kernel` model parameters to `root` baseline, replay the snapshot's model-level
/// overrides (`friction_overrides`, `mass_overrides`), and restore the deterministic `mjData` state.
fn restore_snapshot_into_kernel(
    snap: &KeyframeSnapshot,
    root: &CompiledRoot,
    kernel: &mut dyn SimKernel,
) -> Result<(), TimelineError> {
    kernel.reset_model_params(&root.scene_spec)?;
    for (name, &friction) in &snap.friction_overrides {
        let geom = kernel
            .resolve_geom(name)
            .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
        kernel.apply_perturbation(&Perturbation::SetGeomFriction { geom, friction })?;
    }
    for (name, &mass_kg) in &snap.mass_overrides {
        let body = kernel
            .resolve_body(name)
            .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
        kernel.apply_perturbation(&Perturbation::SetBodyMass { body, mass_kg })?;
    }
    kernel.restore_state(&SimStateBlob {
        bytes: snap.kernel_state_blob.to_vec(),
    })?;
    Ok(())
}

fn clear_expired_forces(
    cur_step: u64,
    kernel: &mut dyn SimKernel,
    active_wrenches: &mut BTreeMap<String, u64>,
    active_spring_drags: &mut BTreeMap<String, ActiveSpringDrag>,
    arbiter: &mut ArbiterState,
) -> Result<(), TimelineError> {
    let expired_wrenches: Vec<String> = active_wrenches
        .iter()
        .filter(|&(_, &clear_step)| cur_step >= clear_step)
        .map(|(name, _)| name.clone())
        .collect();
    let expired_springs: Vec<String> = active_spring_drags
        .iter()
        .filter(|&(_, drag)| cur_step >= drag.clear_step)
        .map(|(name, _)| name.clone())
        .collect();
    if expired_wrenches.is_empty() && expired_springs.is_empty() {
        return Ok(());
    }
    for name in expired_wrenches {
        active_wrenches.remove(&name);
        if !active_spring_drags.contains_key(&name) {
            if let Some(body) = kernel.resolve_body(&name) {
                kernel.apply_perturbation(&Perturbation::ClearWrench { body })?;
            }
        }
    }
    for name in expired_springs {
        active_spring_drags.remove(&name);
        if !active_wrenches.contains_key(&name) {
            if let Some(body) = kernel.resolve_body(&name) {
                kernel.apply_perturbation(&Perturbation::ClearWrench { body })?;
            }
        }
    }
    if active_wrenches.is_empty() && active_spring_drags.is_empty() {
        arbiter.recover_from_perturbation();
    }
    Ok(())
}

fn apply_active_spring_drags(
    kernel: &mut dyn SimKernel,
    active_spring_drags: &BTreeMap<String, ActiveSpringDrag>,
) -> Result<(), TimelineError> {
    for (name, drag) in active_spring_drags {
        let body = kernel
            .resolve_body(name)
            .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
        if let Some(st) = kernel.body_state(name) {
            let params =
                SpringDamperParams::new(drag.target_pos, drag.kp, drag.kd, drag.max_force_n)
                    .map_err(TimelineError::InvalidIntervention)?;
            let force = compute_spring_damper_force(st.pos, st.lin_vel, params)
                .map_err(TimelineError::InvalidIntervention)?;
            kernel.apply_perturbation(&Perturbation::ApplyWrench {
                body,
                force,
                torque: [0.0; 3],
            })?;
        }
    }
    Ok(())
}

/// Pure deterministic replay function from a `CompiledRoot`, `seed`, `total_steps`, and sorted `events`.
pub fn replay_from_root(
    branch: &str,
    node_id: NodeId,
    root: &CompiledRoot,
    seed: u64,
    total_steps: u64,
    events: &[InterventionEvent],
    kernel: &mut dyn SimKernel,
) -> Result<ReplayResult, TimelineError> {
    kernel.reset_model_params(&root.scene_spec)?;
    kernel.forward()?;
    let mut agg = AggregatorState::default();
    agg.observe_step(kernel, kernel.dt());

    let mut arbiter = ArbiterState::Idle;
    let mut rng_state = seed_to_rng_state(seed);
    let mut active_wrenches: BTreeMap<String, u64> = BTreeMap::new();
    let mut active_spring_drags: BTreeMap<String, ActiveSpringDrag> = BTreeMap::new();
    let mut friction_overrides: BTreeMap<String, [f64; 3]> = BTreeMap::new();
    let mut mass_overrides: BTreeMap<String, f64> = BTreeMap::new();
    let mut sorted_events = events.to_vec();
    sorted_events.sort_by_key(|e| (e.step, e.event_id));
    let mut ev_cursor = 0usize;
    let dt_s = kernel.dt();

    for cur_step in 0..total_steps {
        clear_expired_forces(
            cur_step,
            kernel,
            &mut active_wrenches,
            &mut active_spring_drags,
            &mut arbiter,
        )?;

        while ev_cursor < sorted_events.len() && sorted_events[ev_cursor].step <= cur_step {
            let ev = &sorted_events[ev_cursor];
            ev_cursor += 1;
            if ev.step == cur_step {
                apply_intervention_event(
                    ev,
                    kernel,
                    &mut arbiter,
                    &mut active_wrenches,
                    &mut active_spring_drags,
                    &mut friction_overrides,
                    &mut mass_overrides,
                )?;
            }
        }

        apply_active_spring_drags(kernel, &active_spring_drags)?;

        rng_state = advance_rng_state(rng_state, cur_step);
        let _ = rng_state;
        kernel.step()?;
        arbiter.step_countdown(dt_s * 1000.0);
        agg.observe_step(kernel, dt_s);
    }

    let final_state = kernel.capture_state()?;
    let state_hash = final_state.sha256();
    let metrics = agg.to_metrics_digest();
    let observe_summary = agg.to_observe_summary(branch, node_id, 50);
    let telemetry_hash = observe_summary.sha256();

    Ok(ReplayResult {
        branch: branch.to_string(),
        final_step: total_steps,
        sim_time_s: kernel.sim_time(),
        final_state,
        state_hash,
        telemetry_hash,
        qpos: kernel.qpos(),
        qvel: kernel.qvel(),
        metrics,
        observe_summary,
        arbiter_state: arbiter,
    })
}

fn apply_intervention_event(
    ev: &InterventionEvent,
    kernel: &mut dyn SimKernel,
    arbiter: &mut ArbiterState,
    active_wrenches: &mut BTreeMap<String, u64>,
    active_spring_drags: &mut BTreeMap<String, ActiveSpringDrag>,
    friction_overrides: &mut BTreeMap<String, [f64; 3]>,
    mass_overrides: &mut BTreeMap<String, f64>,
) -> Result<(), TimelineError> {
    match &ev.payload {
        InterventionPayload::ApplyWrench {
            force,
            torque,
            duration_steps,
        } => {
            if !force.iter().all(|c| c.is_finite()) || !torque.iter().all(|c| c.is_finite()) {
                return Err(TimelineError::InvalidIntervention(
                    "non-finite wrench force or torque".to_string(),
                ));
            }
            if let Some(ref name) = ev.entity {
                let body = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                kernel.apply_perturbation(&Perturbation::ApplyWrench {
                    body,
                    force: *force,
                    torque: *torque,
                })?;
                active_wrenches.insert(name.clone(), ev.step + (*duration_steps).max(1));
                if *arbiter == ArbiterState::PolicyAutonomous {
                    *arbiter = ArbiterState::PolicyUnderPerturbation;
                }
            }
        }
        InterventionPayload::DragForce {
            target_pos,
            kp,
            kd,
            max_force_n,
            duration_steps,
        } => {
            let params = SpringDamperParams::new(*target_pos, *kp, *kd, *max_force_n)
                .map_err(TimelineError::InvalidIntervention)?;
            if let Some(ref name) = ev.entity {
                // Ensure body exists before registering active spring drag.
                let _ = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                let dur = (*duration_steps).max(1);
                active_spring_drags.insert(
                    name.clone(),
                    ActiveSpringDrag {
                        target_pos: params.target_pos,
                        kp: params.kp,
                        kd: params.kd,
                        max_force_n: params.max_force_n,
                        clear_step: ev.step.saturating_add(dur),
                    },
                );
                if *arbiter == ArbiterState::PolicyAutonomous {
                    *arbiter = ArbiterState::PolicyUnderPerturbation;
                }
            }
        }
        InterventionPayload::SetPose { pos, quat } => {
            if let Some(ref name) = ev.entity {
                let body = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                kernel.apply_perturbation(&Perturbation::SetBodyPose {
                    body,
                    pos: *pos,
                    quat: *quat,
                })?;
            }
        }
        InterventionPayload::SetVelocity { lin_vel, ang_vel } => {
            if let Some(ref name) = ev.entity {
                let body = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                kernel.apply_perturbation(&Perturbation::SetBodyVelocity {
                    body,
                    lin_vel: *lin_vel,
                    ang_vel: *ang_vel,
                })?;
            }
        }
        InterventionPayload::SetFriction { friction } => {
            if let Some(ref name) = ev.entity {
                let geom = kernel
                    .resolve_geom(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                kernel.apply_perturbation(&Perturbation::SetGeomFriction {
                    geom,
                    friction: *friction,
                })?;
                friction_overrides.insert(name.clone(), *friction);
            }
        }
        InterventionPayload::SetMass { mass_kg } => {
            if let Some(ref name) = ev.entity {
                let body = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                kernel.apply_perturbation(&Perturbation::SetBodyMass {
                    body,
                    mass_kg: *mass_kg,
                })?;
                mass_overrides.insert(name.clone(), *mass_kg);
            }
        }
        InterventionPayload::SetControl { actuator, value } => {
            let act = kernel
                .resolve_actuator(actuator)
                .ok_or_else(|| KernelError::InvalidHandle(actuator.clone()))?;
            kernel.apply_perturbation(&Perturbation::SetControl {
                actuator: act,
                value: *value,
            })?;
        }
        InterventionPayload::ControlTransition {
            new_state,
            reset_action_chunk,
        } => {
            *arbiter = arbiter
                .transition(*new_state, *reset_action_chunk)
                .map_err(TimelineError::InvalidArbiterTransition)?;
        }
    }
    Ok(())
}

fn seed_to_rng_state(seed: u64) -> [u8; 32] {
    let mut seed_bytes = [0u8; 32];
    seed_bytes[..8].copy_from_slice(&seed.to_le_bytes());
    let rng = ChaCha8Rng::from_seed(seed_bytes);
    rng.get_seed()
}

fn advance_rng_state(prev: [u8; 32], step: u64) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(prev);
    h.update(step.to_le_bytes());
    h.finalize().into()
}
