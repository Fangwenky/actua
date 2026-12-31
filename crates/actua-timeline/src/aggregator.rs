// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Physical event summary aggregator powering `observe(detail="summary")` and `MetricsDigest`.

use crate::model::MetricsDigest;
use actua_kernel::SimKernel;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};

/// Structured physical event emitted into the compact `event_timeline`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum PhysicalEvent {
    ContactStart {
        t_s: f64,
        pair: [String; 2],
        normal_n: f64,
    },
    ContactLost {
        t_s: f64,
        pair: [String; 2],
    },
    Impact {
        t_s: f64,
        pair: [String; 2],
        peak_force_n: f64,
        impulse_ns: f64,
        bounces: u32,
    },
}

/// Peak force/torque telemetry entry for `observe(detail="summary")`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactForcePeak {
    pub value: f64,
    pub t_s: f64,
    pub pair: [String; 2],
}

/// Energy and solver health summary for `observe(detail="summary")`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EnergyHealthSummary {
    pub e_initial_j: f64,
    pub e_final_j: f64,
    pub dissipated_j: f64,
    pub energy_drift_pct: f64,
    pub max_penetration_mm: f64,
    pub solver_iters_max: u32,
}

/// Compact per-entity final state summary.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EntityFinalSummary {
    pub pos: [f64; 3],
    pub speed_mps: f64,
    pub upright_deg: f64,
    pub max_displacement_m: f64,
}

/// Low-token structured physical summary matching PRD Section 3.2 `observe(detail="summary")`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ObserveSummary {
    pub branch: String,
    pub node_id: String,
    pub window_s: [f64; 2],
    pub event_timeline: Vec<PhysicalEvent>,
    pub max_contact_force_n: Option<ContactForcePeak>,
    pub energy_and_health: EnergyHealthSummary,
    pub settling_time_s: Option<f64>,
    pub final_states: BTreeMap<String, EntityFinalSummary>,
}

impl ObserveSummary {
    /// Deterministic SHA-256 hash of canonical summary telemetry for determinism verification.
    ///
    /// Handles `NaN`, `+Inf`, and `-Inf` cleanly via explicit canonical encoding instead of
    /// relying on `serde_json` (which fails on non-finite floats).
    pub fn sha256(&self) -> [u8; 32] {
        let mut h = Sha256::new();
        h.update(b"actua-observe-summary-v2:");
        hash_str(&mut h, &self.branch);
        hash_str(&mut h, &self.node_id);
        hash_f64(&mut h, self.window_s[0]);
        hash_f64(&mut h, self.window_s[1]);

        h.update((self.event_timeline.len() as u64).to_le_bytes());
        for ev in &self.event_timeline {
            match ev {
                PhysicalEvent::ContactStart {
                    t_s,
                    pair,
                    normal_n,
                } => {
                    h.update([1u8]);
                    hash_f64(&mut h, *t_s);
                    hash_str(&mut h, &pair[0]);
                    hash_str(&mut h, &pair[1]);
                    hash_f64(&mut h, *normal_n);
                }
                PhysicalEvent::ContactLost { t_s, pair } => {
                    h.update([2u8]);
                    hash_f64(&mut h, *t_s);
                    hash_str(&mut h, &pair[0]);
                    hash_str(&mut h, &pair[1]);
                }
                PhysicalEvent::Impact {
                    t_s,
                    pair,
                    peak_force_n,
                    impulse_ns,
                    bounces,
                } => {
                    h.update([3u8]);
                    hash_f64(&mut h, *t_s);
                    hash_str(&mut h, &pair[0]);
                    hash_str(&mut h, &pair[1]);
                    hash_f64(&mut h, *peak_force_n);
                    hash_f64(&mut h, *impulse_ns);
                    h.update(bounces.to_le_bytes());
                }
            }
        }

        match &self.max_contact_force_n {
            Some(peak) => {
                h.update([1u8]);
                hash_f64(&mut h, peak.value);
                hash_f64(&mut h, peak.t_s);
                hash_str(&mut h, &peak.pair[0]);
                hash_str(&mut h, &peak.pair[1]);
            }
            None => h.update([0u8]),
        }

        hash_f64(&mut h, self.energy_and_health.e_initial_j);
        hash_f64(&mut h, self.energy_and_health.e_final_j);
        hash_f64(&mut h, self.energy_and_health.dissipated_j);
        hash_f64(&mut h, self.energy_and_health.energy_drift_pct);
        hash_f64(&mut h, self.energy_and_health.max_penetration_mm);
        h.update(self.energy_and_health.solver_iters_max.to_le_bytes());

        match self.settling_time_s {
            Some(t) => {
                h.update([1u8]);
                hash_f64(&mut h, t);
            }
            None => h.update([0u8]),
        }

        h.update((self.final_states.len() as u64).to_le_bytes());
        for (name, st) in &self.final_states {
            hash_str(&mut h, name);
            for coord in st.pos {
                hash_f64(&mut h, coord);
            }
            hash_f64(&mut h, st.speed_mps);
            hash_f64(&mut h, st.upright_deg);
            hash_f64(&mut h, st.max_displacement_m);
        }

        h.finalize().into()
    }

    /// Build a compact `ObserveSummary` directly from a persisted `MetricsDigest`
    /// (used as a fallback if a keyframe snapshot has been evicted and no kernel is provided).
    pub fn from_metrics_digest(
        branch: &str,
        node_id: u64,
        end_t_s: f64,
        digest: &MetricsDigest,
    ) -> Self {
        let mut final_states = BTreeMap::new();
        for (name, &pos) in &digest.final_positions {
            final_states.insert(
                name.clone(),
                EntityFinalSummary {
                    pos,
                    speed_mps: digest.final_speeds.get(name).copied().unwrap_or(0.0),
                    upright_deg: digest.upright_angles_deg.get(name).copied().unwrap_or(0.0),
                    max_displacement_m: digest
                        .max_displacements_m
                        .get(name)
                        .copied()
                        .unwrap_or(0.0),
                },
            );
        }
        let max_contact_force_n = digest
            .max_contact_pair
            .as_ref()
            .map(|pair| ContactForcePeak {
                value: digest.max_contact_force_n,
                t_s: digest.max_contact_force_t_s.unwrap_or(end_t_s),
                pair: [pair.0.clone(), pair.1.clone()],
            });
        Self {
            branch: branch.to_string(),
            node_id: format!("n_{node_id:04}"),
            window_s: [0.0, end_t_s],
            event_timeline: Vec::new(),
            max_contact_force_n,
            energy_and_health: EnergyHealthSummary {
                e_initial_j: digest.e_initial_j,
                e_final_j: digest.e_final_j,
                dissipated_j: digest.dissipated_j,
                energy_drift_pct: digest.energy_drift_pct,
                max_penetration_mm: digest.max_penetration_mm,
                solver_iters_max: digest.solver_iters_max,
            },
            settling_time_s: digest.settling_time_s,
            final_states,
        }
    }
}

fn hash_str(h: &mut Sha256, s: &str) {
    h.update((s.len() as u64).to_le_bytes());
    h.update(s.as_bytes());
}

fn hash_f64(h: &mut Sha256, v: f64) {
    if v.is_nan() {
        h.update([0x01u8]);
    } else if v.is_infinite() {
        if v.is_sign_positive() {
            h.update([0x02u8]);
        } else {
            h.update([0x03u8]);
        }
    } else {
        h.update([0x00u8]);
        // Normalize -0.0 to +0.0 for canonical hashing.
        let canonical = if v == 0.0 { 0.0f64 } else { v };
        h.update(canonical.to_bits().to_le_bytes());
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
struct ActiveContactEpisode {
    start_t_s: f64,
    peak_force_n: f64,
    peak_t_s: f64,
    impulse_ns: f64,
}

/// Serializable, deterministic state of the physical event aggregator (stored inside `KeyframeSnapshot`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AggregatorState {
    pub initialized: bool,
    pub start_t_s: f64,
    pub last_t_s: f64,
    pub e_initial_j: f64,
    pub e_final_j: f64,
    pub max_penetration_mm: f64,
    pub solver_iters_max: u32,
    pub max_contact_force_n: f64,
    pub max_contact_force_t_s: Option<f64>,
    pub max_contact_pair: Option<(String, String)>,
    pub total_impulse_ns: f64,
    pub impact_count: u64,
    pub first_impact_s: Option<f64>,
    pub max_speed_mps: f64,
    pub settle_speed_threshold_mps: f64,
    pub settle_hold_s: f64,
    pub quiet_since_s: Option<f64>,
    pub settling_time_s: Option<f64>,
    pub initial_positions: BTreeMap<String, [f64; 3]>,
    pub final_positions: BTreeMap<String, [f64; 3]>,
    pub final_speeds: BTreeMap<String, f64>,
    pub max_displacements_m: BTreeMap<String, f64>,
    pub upright_angles_deg: BTreeMap<String, f64>,
    active_contacts: BTreeMap<(String, String), ActiveContactEpisode>,
    bounce_counts: BTreeMap<(String, String), u32>,
    pub events: Vec<PhysicalEvent>,
}

impl Default for AggregatorState {
    fn default() -> Self {
        Self {
            initialized: false,
            start_t_s: 0.0,
            last_t_s: 0.0,
            e_initial_j: 0.0,
            e_final_j: 0.0,
            max_penetration_mm: 0.0,
            solver_iters_max: 0,
            max_contact_force_n: 0.0,
            max_contact_force_t_s: None,
            max_contact_pair: None,
            total_impulse_ns: 0.0,
            impact_count: 0,
            first_impact_s: None,
            max_speed_mps: 0.0,
            settle_speed_threshold_mps: 0.01,
            settle_hold_s: 0.25,
            quiet_since_s: None,
            settling_time_s: None,
            initial_positions: BTreeMap::new(),
            final_positions: BTreeMap::new(),
            final_speeds: BTreeMap::new(),
            max_displacements_m: BTreeMap::new(),
            upright_angles_deg: BTreeMap::new(),
            active_contacts: BTreeMap::new(),
            bounce_counts: BTreeMap::new(),
            events: Vec::new(),
        }
    }
}

impl AggregatorState {
    /// Sample current state from `kernel` after a step (or at t=0 initialization).
    pub fn observe_step(&mut self, kernel: &dyn SimKernel, dt_s: f64) {
        let t_s = kernel.sim_time();
        let energy = kernel.energy();
        let bodies = kernel.body_states();
        let contacts = kernel.contacts();
        let solver_iters = kernel.solver_max_iters();

        if !self.initialized {
            self.initialized = true;
            self.start_t_s = t_s;
            self.e_initial_j = energy.total_j;
            for b in &bodies {
                self.initial_positions.insert(b.name.clone(), b.pos);
            }
        }
        self.last_t_s = t_s;
        self.e_final_j = energy.total_j;
        if solver_iters > self.solver_iters_max {
            self.solver_iters_max = solver_iters;
        }

        // Update per-body kinematics, displacement, upright angle, and global settling detector
        let mut all_dynamic_quiet = true;
        let mut has_dynamic = false;
        for b in &bodies {
            let speed = (b.lin_vel[0].powi(2) + b.lin_vel[1].powi(2) + b.lin_vel[2].powi(2)).sqrt();
            if speed > self.max_speed_mps {
                self.max_speed_mps = speed;
            }
            if b.mass_kg > 0.0 && b.mass_kg.is_finite() {
                has_dynamic = true;
                if speed >= self.settle_speed_threshold_mps {
                    all_dynamic_quiet = false;
                }
            }
            self.final_positions.insert(b.name.clone(), b.pos);
            self.final_speeds.insert(b.name.clone(), speed);

            if let Some(&p0) = self.initial_positions.get(&b.name) {
                let disp = ((b.pos[0] - p0[0]).powi(2)
                    + (b.pos[1] - p0[1]).powi(2)
                    + (b.pos[2] - p0[2]).powi(2))
                .sqrt();
                let entry = self
                    .max_displacements_m
                    .entry(b.name.clone())
                    .or_insert(0.0);
                if disp > *entry {
                    *entry = disp;
                }
            }
            let cos_up = b.up_world[2].clamp(-1.0, 1.0);
            let upright_deg = cos_up.acos().to_degrees();
            self.upright_angles_deg.insert(b.name.clone(), upright_deg);
        }

        if has_dynamic && t_s > self.start_t_s + dt_s {
            if all_dynamic_quiet {
                let start = *self.quiet_since_s.get_or_insert(t_s);
                if self.settling_time_s.is_none() && (t_s - start) >= self.settle_hold_s {
                    self.settling_time_s = Some(t_s);
                }
            } else {
                self.quiet_since_s = None;
            }
        }

        // Aggregate contact forces per canonical body pair
        let mut step_pair_force: BTreeMap<(String, String), f64> = BTreeMap::new();
        for c in &contacts {
            if c.dist_m < 0.0 {
                let pen_mm = -c.dist_m * 1000.0;
                if pen_mm > self.max_penetration_mm {
                    self.max_penetration_mm = pen_mm;
                }
            }
            let pair = if c.body_a <= c.body_b {
                (c.body_a.clone(), c.body_b.clone())
            } else {
                (c.body_b.clone(), c.body_a.clone())
            };
            *step_pair_force.entry(pair).or_insert(0.0) += c.normal_force_n;
        }

        let current_pairs: BTreeSet<(String, String)> = step_pair_force.keys().cloned().collect();
        let ended_pairs: Vec<(String, String)> = self
            .active_contacts
            .keys()
            .filter(|p| !current_pairs.contains(*p))
            .cloned()
            .collect();

        for pair in ended_pairs {
            if let Some(ep) = self.active_contacts.remove(&pair) {
                if ep.peak_force_n > 1.0 && ep.impulse_ns > 1e-4 {
                    let bounces = self.bounce_counts.entry(pair.clone()).or_insert(0);
                    *bounces += 1;
                    self.impact_count += 1;
                    if self.first_impact_s.is_none() {
                        self.first_impact_s = Some(ep.peak_t_s);
                    }
                    self.events.push(PhysicalEvent::Impact {
                        t_s: ep.peak_t_s,
                        pair: [pair.0.clone(), pair.1.clone()],
                        peak_force_n: ep.peak_force_n,
                        impulse_ns: ep.impulse_ns,
                        bounces: *bounces,
                    });
                }
                self.events.push(PhysicalEvent::ContactLost {
                    t_s,
                    pair: [pair.0, pair.1],
                });
            }
        }

        for (pair, force_n) in step_pair_force {
            self.total_impulse_ns += force_n * dt_s;
            if force_n > self.max_contact_force_n {
                self.max_contact_force_n = force_n;
                self.max_contact_force_t_s = Some(t_s);
                self.max_contact_pair = Some(pair.clone());
            }

            if let Some(ep) = self.active_contacts.get_mut(&pair) {
                ep.impulse_ns += force_n * dt_s;
                if force_n > ep.peak_force_n {
                    ep.peak_force_n = force_n;
                    ep.peak_t_s = t_s;
                }
            } else {
                self.events.push(PhysicalEvent::ContactStart {
                    t_s,
                    pair: [pair.0.clone(), pair.1.clone()],
                    normal_n: force_n,
                });
                self.active_contacts.insert(
                    pair,
                    ActiveContactEpisode {
                        start_t_s: t_s,
                        peak_force_n: force_n,
                        peak_t_s: t_s,
                        impulse_ns: force_n * dt_s,
                    },
                );
            }
        }
    }

    /// Build the compact `MetricsDigest` stored on `TimelineNode`.
    pub fn to_metrics_digest(&self) -> MetricsDigest {
        let dissipated_j = (self.e_initial_j - self.e_final_j).max(0.0);
        let energy_drift_pct = if self.e_initial_j.abs() > 1e-6 {
            ((self.e_final_j - self.e_initial_j) / self.e_initial_j.abs()) * 100.0
        } else {
            0.0
        };

        // Include any still-active high-force contact as an observed impact if none finalized yet
        let mut impact_count = self.impact_count;
        let mut first_impact_s = self.first_impact_s;
        for ep in self.active_contacts.values() {
            if ep.peak_force_n > 1.0 && ep.impulse_ns > 1e-4 {
                impact_count += 1;
                if first_impact_s.is_none() || Some(ep.peak_t_s) < first_impact_s {
                    first_impact_s = Some(ep.peak_t_s);
                }
            }
        }

        MetricsDigest {
            max_contact_force_n: self.max_contact_force_n,
            max_contact_force_t_s: self.max_contact_force_t_s,
            max_contact_pair: self.max_contact_pair.clone(),
            total_impulse_ns: self.total_impulse_ns,
            impact_count,
            first_impact_s,
            settling_time_s: self.settling_time_s,
            max_speed_mps: self.max_speed_mps,
            max_penetration_mm: self.max_penetration_mm,
            solver_iters_max: self.solver_iters_max,
            e_initial_j: self.e_initial_j,
            e_final_j: self.e_final_j,
            dissipated_j,
            energy_drift_pct,
            final_positions: self.final_positions.clone(),
            final_speeds: self.final_speeds.clone(),
            max_displacements_m: self.max_displacements_m.clone(),
            upright_angles_deg: self.upright_angles_deg.clone(),
        }
    }

    /// Build the low-token `ObserveSummary` for `observe(detail="summary")`.
    pub fn to_observe_summary(
        &self,
        branch: &str,
        node_id: u64,
        max_events: usize,
    ) -> ObserveSummary {
        let digest = self.to_metrics_digest();
        let mut final_states = BTreeMap::new();
        for (name, &pos) in &self.final_positions {
            final_states.insert(
                name.clone(),
                EntityFinalSummary {
                    pos,
                    speed_mps: self.final_speeds.get(name).copied().unwrap_or(0.0),
                    upright_deg: self.upright_angles_deg.get(name).copied().unwrap_or(0.0),
                    max_displacement_m: self.max_displacements_m.get(name).copied().unwrap_or(0.0),
                },
            );
        }

        let max_contact_force_n = self.max_contact_pair.as_ref().map(|pair| ContactForcePeak {
            value: self.max_contact_force_n,
            t_s: self.max_contact_force_t_s.unwrap_or(self.last_t_s),
            pair: [pair.0.clone(), pair.1.clone()],
        });

        ObserveSummary {
            branch: branch.to_string(),
            node_id: format!("n_{node_id:04}"),
            window_s: [self.start_t_s, self.last_t_s],
            event_timeline: self.events.iter().take(max_events).cloned().collect(),
            max_contact_force_n,
            energy_and_health: EnergyHealthSummary {
                e_initial_j: digest.e_initial_j,
                e_final_j: digest.e_final_j,
                dissipated_j: digest.dissipated_j,
                energy_drift_pct: digest.energy_drift_pct,
                max_penetration_mm: digest.max_penetration_mm,
                solver_iters_max: digest.solver_iters_max,
            },
            settling_time_s: digest.settling_time_s,
            final_states,
        }
    }
}
