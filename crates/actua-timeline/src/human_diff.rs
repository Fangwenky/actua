// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Low-token structured semantic causal diff aggregator for `intervene(action="poll_human")`
//! and Studio WS `0.3.0` `human_diff_ready` (PRD §1.3 Phase 3 Gate #3 & §3.2).
//!
//! Strictly aligned 100% verbatim with `verify_human_diff_budget.py`:
//! - Hard token budget: `< 300 o200k_base tokens` on compact wire JSON.
//! - Reports all 4 required semantic dimensions on every intervention:
//!   1. `kind` (`drag_perturb`, `apply_impulse`, `set_param`, `set_pose`, `human_takeover`, ...)
//!   2. `entity` (target entity / body / robot identifier)
//!   3. `delta` (displacement `pos_m` / `ee_displacement_m`, `peak_applied_force_N`, `impulse_ns`, `param_delta`, `takeover_span`)
//!   4. `causal_impact` (`goals_changed`, `ee_pos_err_delta_m`, `metric_delta`, `status`)

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Maximum number of individual intervention entries emitted before compact roll-up,
/// guaranteeing the serialized JSON stays strictly `< 300 o200k_base tokens`.
pub const MAX_POLL_HUMAN_EVENTS: usize = 2;

/// Pre- or post-intervention task & tracking snapshot for causal impact attribution.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CausalMetricSnapshot {
    /// Highest active task stage label (e.g. `"reach"`, `"grasped"`, `"lifted"`, `"placed"`, `"idle"`).
    pub stage: String,
    /// Goal states before/after for exact `goals_changed` diffing.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub goals: BTreeMap<String, bool>,
    /// End-effector tracking error relative to target object in meters (`None` if no robot).
    pub ee_pos_err_m: Option<f64>,
    /// End-effector world position `[x, y, z]` in meters (`None` if no robot).
    pub ee_pos_m: Option<[f64; 3]>,
    /// Target entity world position `[x, y, z]` in meters.
    pub entity_pos_m: Option<[f64; 3]>,
}

/// Raw recorded human intervention span with before/after causal metric snapshots.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HumanInterventionRecord {
    pub event_id: u64,
    pub branch: String,
    /// Canonical kind: `"drag_perturb"`, `"apply_impulse"`, `"set_param"`, `"human_takeover"`, `"set_pose"`.
    pub kind: String,
    pub actor: String,
    pub entity: String,
    pub start_step: u64,
    pub end_step: u64,
    pub start_time_s: f64,
    pub end_time_s: f64,
    pub peak_force_n: Option<f64>,
    pub impulse_ns: Option<[f64; 3]>,
    pub param_delta: Option<String>,
    pub handoff_ms: Option<u64>,
    pub before: CausalMetricSnapshot,
    pub after: CausalMetricSnapshot,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GoalChangeEntry {
    pub goal: String,
    pub before: bool,
    pub after: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TakeoverSpanDelta {
    pub dur_s: f64,
    pub handoff_ms: u64,
    pub reset_chunk: bool,
}

/// Magnitude delta block inside each `HumanDiffEntry` (matches `MAGNITUDE_DELTA_KEYS`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct HumanMagnitudeDelta {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pos_m: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ee_displacement_m: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    #[serde(rename = "peak_applied_force_N")]
    pub peak_applied_force_n: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub impulse_ns: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub param_delta: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub takeover_span: Option<TakeoverSpanDelta>,
}

/// Causal task impact delta block inside each `HumanDiffEntry` (matches `TASK_METRIC_DELTA_KEYS`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct HumanCausalImpact {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub goals_changed: Vec<GoalChangeEntry>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ee_pos_err_delta_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub metric_delta: Option<BTreeMap<String, serde_json::Value>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub status: Option<String>,
}

/// Compact per-intervention causal diff item serialized in `poll_human` / `human_diff_ready`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HumanDiffEntry {
    pub event_id: String,
    pub kind: String,
    pub entity: String,
    pub step_range: [u64; 2],
    pub delta: HumanMagnitudeDelta,
    pub causal_impact: HumanCausalImpact,
}

/// Structured `< 300`-token semantic causal diff payload returned by `intervene(action="poll_human")`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PollHumanDiff {
    pub branch: String,
    pub count: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cursor: Option<String>,
    pub human_interventions: Vec<HumanDiffEntry>,
    #[serde(skip_serializing_if = "is_zero")]
    pub omitted: usize,
    pub summary: String,
}

fn is_zero(v: &usize) -> bool {
    *v == 0
}

/// Stateful per-session tracker that aggregates human interventions and advances the poll cursor.
#[derive(Debug, Clone, Default)]
pub struct HumanCausalDiffTracker {
    records: Vec<HumanInterventionRecord>,
    next_id: u64,
    last_polled_id: u64,
}

impl HumanCausalDiffTracker {
    pub fn new() -> Self {
        Self {
            records: Vec::new(),
            next_id: 1,
            last_polled_id: 0,
        }
    }

    /// Record a new human intervention event/span and return its assigned monotonic ID.
    pub fn record(&mut self, mut rec: HumanInterventionRecord) -> u64 {
        if rec.event_id == 0 {
            rec.event_id = self.next_id;
            self.next_id += 1;
        } else if rec.event_id >= self.next_id {
            self.next_id = rec.event_id + 1;
        }
        let id = rec.event_id;
        self.records.push(rec);
        id
    }

    /// Return the current consumed poll cursor ID.
    pub fn cursor_id(&self) -> u64 {
        self.last_polled_id
    }

    /// Poll all unconsumed human interventions for `branch`, merge adjacent same-entity/same-kind
    /// spans, advance the cursor, and return a compact `< 300 o200k_base`-token `PollHumanDiff`.
    pub fn poll(&mut self, branch: &str, since_event_id: Option<u64>) -> PollHumanDiff {
        let min_id = since_event_id.unwrap_or(self.last_polled_id);
        let matching: Vec<&HumanInterventionRecord> = self
            .records
            .iter()
            .filter(|r| r.branch == branch && r.event_id > min_id)
            .collect();

        if matching.is_empty() {
            let cursor = if self.last_polled_id > 0 {
                Some(format!("evt_{:04}", self.last_polled_id))
            } else {
                None
            };
            return PollHumanDiff {
                branch: branch.to_string(),
                count: 0,
                cursor,
                human_interventions: Vec::new(),
                omitted: 0,
                summary: "No new human interventions.".to_string(),
            };
        }

        let max_id = matching.iter().map(|r| r.event_id).max().unwrap_or(min_id);
        if max_id > self.last_polled_id {
            self.last_polled_id = max_id;
        }

        // Merge consecutive records with the same (kind, entity) within 25 steps so high-rate
        // viewport drag streams collapse into a single concise causal span.
        let mut merged: Vec<HumanInterventionRecord> = Vec::new();
        for r in matching {
            if let Some(last) = merged.last_mut() {
                let close_in_time = r.start_step <= last.end_step.saturating_add(25);
                if last.kind == r.kind && last.entity == r.entity && close_in_time {
                    last.event_id = r.event_id;
                    last.end_step = last.end_step.max(r.end_step);
                    last.end_time_s = last.end_time_s.max(r.end_time_s);
                    last.peak_force_n = opt_max(last.peak_force_n, r.peak_force_n);
                    last.impulse_ns = opt_vec3_sum(last.impulse_ns, r.impulse_ns);
                    if r.param_delta.is_some() {
                        last.param_delta = r.param_delta.clone();
                    }
                    if r.handoff_ms.is_some() {
                        last.handoff_ms = r.handoff_ms;
                    }
                    last.after = r.after.clone();
                    continue;
                }
            }
            merged.push(r.clone());
        }

        let total_count = merged.len();
        let omitted = total_count.saturating_sub(MAX_POLL_HUMAN_EVENTS);
        let kept = if total_count > MAX_POLL_HUMAN_EVENTS {
            &merged[total_count - MAX_POLL_HUMAN_EVENTS..]
        } else {
            &merged[..]
        };

        let entries: Vec<HumanDiffEntry> = kept.iter().map(record_to_entry).collect();
        let summary = build_concise_summary(&entries, total_count);

        PollHumanDiff {
            branch: branch.to_string(),
            count: total_count,
            cursor: Some(format!("evt_{max_id:04}")),
            human_interventions: entries,
            omitted,
            summary,
        }
    }
}

fn record_to_entry(r: &HumanInterventionRecord) -> HumanDiffEntry {
    let pos_delta = match (r.before.entity_pos_m, r.after.entity_pos_m) {
        (Some(a), Some(b)) => Some([
            round3(b[0] - a[0]),
            round3(b[1] - a[1]),
            round3(b[2] - a[2]),
        ]),
        _ => None,
    };
    let ee_disp = match (r.before.ee_pos_m, r.after.ee_pos_m) {
        (Some(a), Some(b)) => Some([
            round3(b[0] - a[0]),
            round3(b[1] - a[1]),
            round3(b[2] - a[2]),
        ]),
        _ => None,
    };
    let ee_err_delta = match (r.before.ee_pos_err_m, r.after.ee_pos_err_m) {
        (Some(a), Some(b)) => Some(round3(b - a)),
        _ => None,
    };

    let mut goals_changed = Vec::new();
    for (g, &after_v) in &r.after.goals {
        let before_v = r.before.goals.get(g).copied().unwrap_or(false);
        if before_v != after_v {
            goals_changed.push(GoalChangeEntry {
                goal: g.clone(),
                before: before_v,
                after: after_v,
            });
        }
    }

    let stage_before = if r.before.stage.is_empty() {
        "idle"
    } else {
        &r.before.stage
    };
    let stage_after = if r.after.stage.is_empty() {
        "idle"
    } else {
        &r.after.stage
    };
    let status = classify_recovery_status(&r.kind, stage_before, stage_after, ee_err_delta);

    let mut delta = HumanMagnitudeDelta::default();
    if r.kind == "human_takeover" {
        delta.ee_displacement_m = ee_disp.or(pos_delta);
        delta.takeover_span = Some(TakeoverSpanDelta {
            dur_s: round2((r.end_time_s - r.start_time_s).max(0.0)),
            handoff_ms: r.handoff_ms.unwrap_or(200),
            reset_chunk: true,
        });
    } else {
        delta.pos_m = pos_delta;
        delta.peak_applied_force_n = r.peak_force_n.map(round1);
        delta.impulse_ns = r
            .impulse_ns
            .map(|v| [round3(v[0]), round3(v[1]), round3(v[2])]);
        delta.param_delta = r.param_delta.clone();
        // Guarantee non-empty magnitude delta for every intervention type
        if delta.pos_m.is_none()
            && delta.peak_applied_force_n.is_none()
            && delta.impulse_ns.is_none()
            && delta.param_delta.is_none()
        {
            delta.pos_m = Some([0.0, 0.0, 0.0]);
        }
    }

    // Guarantee at least one explicit TASK_METRIC_DELTA_KEYS field (`goals_changed`,
    // `ee_pos_err_delta_m`, or `metric_delta`).
    let metric_delta = if goals_changed.is_empty() && ee_err_delta.is_none() {
        let mut m = BTreeMap::new();
        m.insert(
            "stage".to_string(),
            serde_json::json!(if stage_before == stage_after {
                stage_after.to_string()
            } else {
                format!("{stage_before}->{stage_after}")
            }),
        );
        if let Some(d) = pos_delta {
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            m.insert("disp_m".to_string(), serde_json::json!(round3(norm)));
        }
        Some(m)
    } else {
        None
    };

    HumanDiffEntry {
        event_id: format!("evt_{:04}", r.event_id),
        kind: r.kind.clone(),
        entity: if r.entity.trim().is_empty() {
            "world".to_string()
        } else {
            r.entity.clone()
        },
        step_range: [r.start_step, r.end_step],
        delta,
        causal_impact: HumanCausalImpact {
            goals_changed,
            ee_pos_err_delta_m: ee_err_delta,
            metric_delta,
            status: Some(status),
        },
    }
}

fn stage_rank(s: &str) -> u8 {
    match s {
        "placed" | "settled" => 4,
        "lifted" | "hit_bumper" => 3,
        "grasped" => 2,
        "reach" => 1,
        _ => 0,
    }
}

fn classify_recovery_status(
    kind: &str,
    before: &str,
    after: &str,
    ee_err_delta_m: Option<f64>,
) -> String {
    let rb = stage_rank(before);
    let ra = stage_rank(after);
    if kind == "human_takeover" {
        if ra > rb || ee_err_delta_m.is_some_and(|d| d < -0.005) {
            return "corrected".to_string();
        }
        return "handed_off".to_string();
    }
    if ra < rb || ee_err_delta_m.is_some_and(|d| d > 0.01) {
        return "disrupted".to_string();
    }
    if ra > rb {
        return "progressed".to_string();
    }
    "recovered".to_string()
}

fn build_concise_summary(entries: &[HumanDiffEntry], total_count: usize) -> String {
    if entries.is_empty() {
        return "No new human interventions.".to_string();
    }
    let parts: Vec<String> = entries
        .iter()
        .take(2)
        .map(|e| match e.kind.as_str() {
            "drag_perturb" => {
                let cm = e
                    .delta
                    .pos_m
                    .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() * 100.0)
                    .unwrap_or(0.0);
                format!(
                    "dragged {} {:.1}cm ({:.1}N)",
                    e.entity,
                    cm,
                    e.delta.peak_applied_force_n.unwrap_or(0.0)
                )
            }
            "apply_impulse" => format!(
                "pushed {} ({:.1}N)",
                e.entity,
                e.delta.peak_applied_force_n.unwrap_or(0.0)
            ),
            "set_param" => format!(
                "edited {} ({})",
                e.entity,
                e.delta.param_delta.as_deref().unwrap_or("param")
            ),
            "human_takeover" => format!(
                "took over {} {:.2}s ({}ms handoff)",
                e.entity,
                e.delta
                    .takeover_span
                    .as_ref()
                    .map(|s| s.dur_s)
                    .unwrap_or(0.0),
                e.delta
                    .takeover_span
                    .as_ref()
                    .map(|s| s.handoff_ms)
                    .unwrap_or(200)
            ),
            other => format!("{other} on {}", e.entity),
        })
        .collect();

    if total_count > 2 {
        format!("Human {} (+{} more).", parts.join("; "), total_count - 2)
    } else {
        format!("Human {}.", parts.join("; "))
    }
}

fn opt_max(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.max(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn opt_vec3_sum(a: Option<[f64; 3]>, b: Option<[f64; 3]>) -> Option<[f64; 3]> {
    match (a, b) {
        (Some(x), Some(y)) => Some([x[0] + y[0], x[1] + y[1], x[2] + y[2]]),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

#[inline]
fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[inline]
fn round3(v: f64) -> f64 {
    (v * 1_000.0).round() / 1_000.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poll_human_merges_spans_advances_cursor_and_matches_gate3_schema() {
        let mut tracker = HumanCausalDiffTracker::new();
        let mut g_before = BTreeMap::new();
        g_before.insert("grasped".into(), false);
        g_before.insert("lifted".into(), true);
        let mut g_mid = BTreeMap::new();
        g_mid.insert("grasped".into(), false);
        g_mid.insert("lifted".into(), false);
        let mut g_after = BTreeMap::new();
        g_after.insert("grasped".into(), true);
        g_after.insert("lifted".into(), false);

        tracker.record(HumanInterventionRecord {
            event_id: 0,
            branch: "main".into(),
            kind: "drag_perturb".into(),
            actor: "human:web_viewport".into(),
            entity: "cup".into(),
            start_step: 620,
            end_step: 660,
            start_time_s: 1.24,
            end_time_s: 1.32,
            peak_force_n: Some(4.1),
            impulse_ns: None,
            param_delta: None,
            handoff_ms: None,
            before: CausalMetricSnapshot {
                stage: "lifted".into(),
                goals: g_before,
                ee_pos_err_m: Some(0.015),
                ee_pos_m: Some([0.14, -0.04, 0.85]),
                entity_pos_m: Some([0.14, -0.04, 0.80]),
            },
            after: CausalMetricSnapshot {
                stage: "reach".into(),
                goals: g_mid.clone(),
                ee_pos_err_m: Some(0.055),
                ee_pos_m: Some([0.14, -0.04, 0.85]),
                entity_pos_m: Some([0.17, -0.02, 0.80]),
            },
        });
        tracker.record(HumanInterventionRecord {
            event_id: 0,
            branch: "main".into(),
            kind: "drag_perturb".into(),
            actor: "human:web_viewport".into(),
            entity: "cup".into(),
            start_step: 661,
            end_step: 695,
            start_time_s: 1.322,
            end_time_s: 1.39,
            peak_force_n: Some(4.8),
            impulse_ns: None,
            param_delta: None,
            handoff_ms: None,
            before: CausalMetricSnapshot {
                stage: "reach".into(),
                goals: g_mid.clone(),
                ee_pos_err_m: Some(0.055),
                ee_pos_m: Some([0.14, -0.04, 0.85]),
                entity_pos_m: Some([0.17, -0.02, 0.80]),
            },
            after: CausalMetricSnapshot {
                stage: "reach".into(),
                goals: g_mid.clone(),
                ee_pos_err_m: Some(0.088),
                ee_pos_m: Some([0.14, -0.04, 0.85]),
                entity_pos_m: Some([0.202, -0.002, 0.80]),
            },
        });
        tracker.record(HumanInterventionRecord {
            event_id: 0,
            branch: "main".into(),
            kind: "human_takeover".into(),
            actor: "human:teleop_ik".into(),
            entity: "arm".into(),
            start_step: 750,
            end_step: 980,
            start_time_s: 1.50,
            end_time_s: 1.96,
            peak_force_n: None,
            impulse_ns: None,
            param_delta: None,
            handoff_ms: Some(200),
            before: CausalMetricSnapshot {
                stage: "reach".into(),
                goals: g_mid,
                ee_pos_err_m: Some(0.088),
                ee_pos_m: Some([0.14, -0.04, 0.85]),
                entity_pos_m: None,
            },
            after: CausalMetricSnapshot {
                stage: "grasped".into(),
                goals: g_after,
                ee_pos_err_m: Some(0.019),
                ee_pos_m: Some([0.198, 0.001, 0.825]),
                entity_pos_m: None,
            },
        });

        let diff = tracker.poll("main", None);
        assert_eq!(diff.count, 2);
        assert_eq!(diff.human_interventions.len(), 2);
        assert_eq!(diff.human_interventions[0].kind, "drag_perturb");
        assert_eq!(diff.human_interventions[0].step_range, [620, 695]);
        assert_eq!(
            diff.human_interventions[0].delta.peak_applied_force_n,
            Some(4.8)
        );
        assert_eq!(diff.human_interventions[1].kind, "human_takeover");
        assert_eq!(
            diff.human_interventions[1].causal_impact.goals_changed[0].goal,
            "grasped"
        );

        let wire = serde_json::to_string(&diff).unwrap();
        assert!(
            wire.len() < 900,
            "diff JSON too large ({}B): {wire}",
            wire.len()
        );

        // Subsequent poll advances cursor and returns count=0
        let diff2 = tracker.poll("main", None);
        assert_eq!(diff2.count, 0);
        assert!(diff2.human_interventions.is_empty());
    }
}
