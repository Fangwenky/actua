// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Self-contained `.actuabundle` deterministic ZIP archive & bit-exact offline replay
//! (PRD §1.3 Phase 3 Gate #1 & 100% verbatim compatible with SimQA PR #9 `verify_adversarial_replay.py`).
//!
//! Archive layout (deterministic sorted member order, fixed timestamp `2026-01-01 00:00:00`,
//! pure-Rust zero-dependency ZIP STORE + IEEE CRC-32, strict zip-slip protection):
//! - `actions.json`: step-aligned robot/control action schedule
//! - `intervention_log.json`: integer `sim_step`-quantized human/policy/agent `InterventionEvent`s
//! - `manifest.json`: format version, seed, dt_s, control_period_steps, platform provenance, SHA-256 table for all members
//! - `scene.actua`: Actua DSL v0.1 source
//! - `trajectory_hashes.json`: per-checkpoint `state_sha256`, `state_vec`, and canonical `trajectory_sha256`
//! - `vfs/<rel_path>` (optional): sanitized inline relative mesh / URDF / MJCF assets for 100% offline portability
//!
//! Legacy JSON `.actuabundle` files remain readable as a transparent fallback.

use crate::aggregator::ObserveSummary;
use crate::model::{
    ActiveSpringDrag, ActorKind, ArbiterState, InterventionEvent, InterventionKind,
    InterventionPayload,
};
use crate::store::TimelineError;
use actua_kernel::{
    compute_spring_damper_force, KernelError, KernelProvenance, Perturbation, SceneSpec, SimKernel,
    SpringDamperParams,
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Component, Path, PathBuf};
use thiserror::Error;

pub const ACTUABUNDLE_FORMAT: &str = "actuabundle";
pub const ACTUABUNDLE_VERSION: &str = "1.0";
/// Hard size ceiling for `.actuabundle` archives and aggregate inline `vfs_assets` (32 MiB).
pub const MAX_ACTUABUNDLE_BYTES: usize = 32 * 1024 * 1024;
/// Hard ceiling on number of archive entries per bundle.
pub const MAX_BUNDLE_VFS_FILES: usize = 128;

pub const REQUIRED_BUNDLE_MEMBERS: [&str; 5] = [
    "actions.json",
    "intervention_log.json",
    "manifest.json",
    "scene.actua",
    "trajectory_hashes.json",
];

#[derive(Debug, Error)]
pub enum BundleError {
    #[error("bundle I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("bundle JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("bundle size {actual} exceeds limit {limit} bytes")]
    SizeLimitExceeded { actual: usize, limit: usize },
    #[error("unsafe bundle entry path (zip-slip): '{0}'")]
    UnsafeAssetPath(String),
    #[error("invalid base64 in bundle VFS asset '{0}'")]
    InvalidBase64(String),
    #[error("invalid bundle format or corrupt ZIP archive: {0}")]
    InvalidFormat(String),
    #[error("bundle member SHA-256 mismatch for '{member}': expected {expected}, got {actual}")]
    ChecksumMismatch {
        member: String,
        expected: String,
        actual: String,
    },
    #[error("timeline replay error: {0}")]
    Timeline(#[from] TimelineError),
    #[error("kernel error: {0}")]
    Kernel(#[from] KernelError),
}

/// Reference state checkpoint stored inside an `.actuabundle` for trajectory verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleCheckpoint {
    pub step: u64,
    pub sim_time_s: f64,
    pub state_sha256: String,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub body_poses: BTreeMap<String, [f64; 7]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub qpos: Vec<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ee_pose: Option<[f64; 7]>,
    #[serde(default)]
    pub control_state: String,
    #[serde(default)]
    pub is_human_intervention: bool,
}

/// Per-checkpoint / per-control-step digest entry hashed into `trajectory_sha256`
/// (aligned 1:1 with `verify_adversarial_replay.py` `step_digests`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleStepRecord {
    #[serde(alias = "step")]
    pub sim_step: u64,
    pub control_state: String,
    #[serde(default)]
    pub is_human_intervention: bool,
    pub state_sha256: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub state_vec: Vec<f64>,
}

/// Versioned, self-contained `.actuabundle` model (serialized as a deterministic ZIP archive).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActuaBundle {
    #[serde(default = "default_format")]
    pub format: String,
    #[serde(default = "default_format_version")]
    pub format_version: String,
    #[serde(default)]
    pub scene_name: String,
    #[serde(default = "default_branch")]
    pub branch: String,
    #[serde(alias = "scene_dsl")]
    pub dsl_source: String,
    /// Inline sanitized relative asset path -> RFC 4648 base64 payload (stored as `vfs/<rel>` in ZIP).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub vfs_assets: BTreeMap<String, String>,
    pub seed: u64,
    #[serde(default = "default_dt_s")]
    pub dt_s: f64,
    #[serde(default = "default_control_period_steps")]
    pub control_period_steps: u64,
    #[serde(alias = "step", alias = "total_sim_steps")]
    pub steps: u64,
    pub provenance: KernelProvenance,
    pub state_sha256: String,
    #[serde(default)]
    pub trajectory_sha256: String,
    #[serde(default, alias = "interventions")]
    pub intervention_log: Vec<InterventionEvent>,
    #[serde(default, skip_serializing_if = "Vec::is_empty", alias = "step_digests")]
    pub step_records: Vec<BundleStepRecord>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub checkpoints: Vec<BundleCheckpoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub observe_summary: Option<ObserveSummary>,
}

fn default_format() -> String {
    ACTUABUNDLE_FORMAT.to_string()
}
fn default_format_version() -> String {
    ACTUABUNDLE_VERSION.to_string()
}
fn default_branch() -> String {
    "main".to_string()
}
fn default_dt_s() -> f64 {
    0.002
}
fn default_control_period_steps() -> u64 {
    10
}

/// Bit-exact offline replay verification summary returned by `replay_and_verify_bundle`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleReplayReport {
    pub steps: u64,
    pub sim_time_s: f64,
    pub recorded_state_sha256: String,
    pub replayed_state_sha256: String,
    pub state_exact: bool,
    pub recorded_trajectory_sha256: String,
    pub replayed_trajectory_sha256: String,
    pub trajectory_exact: bool,
    pub checkpoints_verified: usize,
    pub max_body_pos_error_m: f64,
    pub max_qpos_error: f64,
    pub max_ee_pos_error_m: f64,
    pub max_linf_error: f64,
    pub human_intervention_steps: usize,
    pub bit_exact: bool,
    pub step_digests: Vec<BundleStepRecord>,
    pub final_qpos: Vec<f64>,
    pub final_qvel: Vec<f64>,
    pub provenance: KernelProvenance,
}

impl ActuaBundle {
    /// Validate format identifier, size limits, and every relative `vfs_assets` path.
    pub fn validate(&self) -> Result<(), BundleError> {
        if !self.format.is_empty()
            && self.format != ACTUABUNDLE_FORMAT
            && !self.format.starts_with("actuabundle/")
        {
            return Err(BundleError::InvalidFormat(self.format.clone()));
        }
        if self.vfs_assets.len() > MAX_BUNDLE_VFS_FILES {
            return Err(BundleError::SizeLimitExceeded {
                actual: self.vfs_assets.len(),
                limit: MAX_BUNDLE_VFS_FILES,
            });
        }
        let mut total_decoded = self.dsl_source.len();
        for (rel_path, b64) in &self.vfs_assets {
            validate_bundle_asset_rel_path(rel_path)?;
            let est_bytes = (b64.len() / 4).saturating_mul(3);
            total_decoded = total_decoded.saturating_add(est_bytes);
            if total_decoded > MAX_ACTUABUNDLE_BYTES {
                return Err(BundleError::SizeLimitExceeded {
                    actual: total_decoded,
                    limit: MAX_ACTUABUNDLE_BYTES,
                });
            }
        }
        Ok(())
    }

    /// Encode this bundle as a deterministic ZIP archive matching `verify_adversarial_replay.py`
    /// verbatim (sorted member order, fixed timestamp `2026-01-01 00:00:00`, SHA-256 `manifest.json`).
    pub fn to_zip_bytes(&self) -> Result<Vec<u8>, BundleError> {
        self.validate()?;

        let mut members: BTreeMap<String, Vec<u8>> = BTreeMap::new();
        members.insert(
            "scene.actua".to_string(),
            self.dsl_source.as_bytes().to_vec(),
        );

        // Sort intervention events monotonically by (step, event_id) and serialize with BOTH
        // `sim_step` and `step` + non-empty `entity` for strict Gate 1 compatibility.
        let mut sorted_evs = self.intervention_log.clone();
        sorted_evs.sort_by_key(|e| (e.step, e.event_id));
        let wire_events: Vec<serde_json::Value> = sorted_evs
            .iter()
            .enumerate()
            .map(|(idx, ev)| {
                let eid = if ev.event_id > 0 {
                    ev.event_id
                } else {
                    (idx + 1) as u64
                };
                let kind_str = match ev.kind {
                    InterventionKind::DragForce => "drag_perturb",
                    InterventionKind::ApplyImpulse => "apply_impulse",
                    InterventionKind::SetPose => "set_pose",
                    InterventionKind::SetParam => "set_param",
                    InterventionKind::ActionCmd => "action_cmd",
                    InterventionKind::ControlTakeover => "control_takeover",
                };
                let ent = ev
                    .entity
                    .as_deref()
                    .filter(|s| !s.is_empty())
                    .unwrap_or("world");
                serde_json::json!({
                    "event_id": format!("evt_{eid:04}"),
                    "raw_event_id": eid,
                    "sim_step": ev.step,
                    "step": ev.step,
                    "actor": ev.actor,
                    "kind": kind_str,
                    "raw_kind": ev.kind,
                    "entity": ent,
                    "payload": ev.payload,
                })
            })
            .collect();
        let intervention_log_bytes = serde_json::to_vec(&serde_json::json!({
            "schema_version": 1,
            "events": wire_events,
            "raw_events": sorted_evs,
        }))?;
        members.insert("intervention_log.json".to_string(), intervention_log_bytes);

        // Extract control action events into `actions.json`
        let action_entries: Vec<serde_json::Value> = sorted_evs
            .iter()
            .filter_map(|ev| match &ev.payload {
                InterventionPayload::SetControl { actuator, value } => Some(serde_json::json!({
                    "sim_step": ev.step,
                    "actor": ev.actor,
                    "actuator": actuator,
                    "value": value,
                })),
                _ => None,
            })
            .collect();
        let actions_bytes = serde_json::to_vec(&serde_json::json!({
            "schema_version": 1,
            "control_period_steps": self.control_period_steps,
            "actions": action_entries,
        }))?;
        members.insert("actions.json".to_string(), actions_bytes);

        let traj_bytes = serde_json::to_vec(&serde_json::json!({
            "schema_version": 1,
            "state_sha256": self.state_sha256,
            "trajectory_sha256": self.trajectory_sha256,
            "step_digests": self.step_records,
            "checkpoints": self.checkpoints,
            "observe_summary": self.observe_summary,
        }))?;
        members.insert("trajectory_hashes.json".to_string(), traj_bytes);

        // Inline sanitized VFS assets under `vfs/<rel_path>`
        for (rel, b64) in &self.vfs_assets {
            validate_bundle_asset_rel_path(rel)?;
            let raw = decode_base64(b64).ok_or_else(|| BundleError::InvalidBase64(rel.clone()))?;
            members.insert(format!("vfs/{rel}"), raw);
        }

        // Compute deterministic SHA-256 table for every non-manifest archive member
        let mut files_sha: BTreeMap<String, String> = BTreeMap::new();
        for (name, data) in &members {
            files_sha.insert(name.clone(), sha256_hex(data));
        }

        let control_steps = self.steps.div_ceil(self.control_period_steps.max(1));
        let manifest_json = serde_json::json!({
            "format": ACTUABUNDLE_FORMAT,
            "format_version": ACTUABUNDLE_VERSION,
            "branch": self.branch,
            "scene_name": self.scene_name,
            "seed": self.seed,
            "dt_s": self.dt_s,
            "control_period_steps": self.control_period_steps,
            "control_steps": control_steps,
            "total_sim_steps": self.steps,
            "steps": self.steps,
            "state_sha256": self.state_sha256,
            "trajectory_sha256": self.trajectory_sha256,
            "platform_provenance": self.provenance.platform_tag,
            "provenance": self.provenance,
            "kernel_abi_hash": hex::encode(self.provenance.abi_hash),
            "files": files_sha,
        });
        members.insert(
            "manifest.json".to_string(),
            serde_json::to_vec(&manifest_json)?,
        );

        let zip_bytes = write_deterministic_zip(&members)?;
        if zip_bytes.len() > MAX_ACTUABUNDLE_BYTES {
            return Err(BundleError::SizeLimitExceeded {
                actual: zip_bytes.len(),
                limit: MAX_ACTUABUNDLE_BYTES,
            });
        }
        Ok(zip_bytes)
    }

    /// Parse an `.actuabundle` from either a deterministic ZIP archive (primary format)
    /// or legacy JSON bytes, validating zip-slip safety, required members, and SHA-256 checksums.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, BundleError> {
        if raw.len() > MAX_ACTUABUNDLE_BYTES {
            return Err(BundleError::SizeLimitExceeded {
                actual: raw.len(),
                limit: MAX_ACTUABUNDLE_BYTES,
            });
        }
        if raw.len() >= 4 && &raw[..4] == b"PK\x03\x04" {
            let entries = read_validated_zip(raw)?;
            for req in REQUIRED_BUNDLE_MEMBERS {
                if !entries.contains_key(req) {
                    return Err(BundleError::InvalidFormat(format!(
                        "missing required .actuabundle member '{req}'"
                    )));
                }
            }

            let manifest: serde_json::Value = serde_json::from_slice(&entries["manifest.json"])?;
            let files_map = manifest
                .get("files")
                .and_then(serde_json::Value::as_object)
                .ok_or_else(|| {
                    BundleError::InvalidFormat("manifest.json missing 'files' SHA-256 table".into())
                })?;
            if files_map.is_empty() {
                return Err(BundleError::InvalidFormat(
                    "manifest.json 'files' table is empty".into(),
                ));
            }
            for (fname, expected_v) in files_map {
                let expected = expected_v.as_str().ok_or_else(|| {
                    BundleError::InvalidFormat(format!("invalid SHA-256 string for '{fname}'"))
                })?;
                let data = entries.get(fname).ok_or_else(|| {
                    BundleError::InvalidFormat(format!(
                        "manifest.json references missing member '{fname}'"
                    ))
                })?;
                let actual = sha256_hex(data);
                if actual != expected {
                    return Err(BundleError::ChecksumMismatch {
                        member: fname.clone(),
                        expected: expected.to_string(),
                        actual,
                    });
                }
            }
            for member_name in entries.keys() {
                if member_name != "manifest.json" && !files_map.contains_key(member_name) {
                    return Err(BundleError::InvalidFormat(format!(
                        "unsigned extra archive member '{member_name}' missing from manifest.json 'files'"
                    )));
                }
            }

            let dsl_source = String::from_utf8(entries["scene.actua"].clone()).map_err(|e| {
                BundleError::InvalidFormat(format!("invalid UTF-8 scene.actua: {e}"))
            })?;

            let iv_doc: serde_json::Value =
                serde_json::from_slice(&entries["intervention_log.json"])?;
            let intervention_log: Vec<InterventionEvent> = if let Some(raw_evs) =
                iv_doc.get("raw_events")
            {
                serde_json::from_value(raw_evs.clone())?
            } else if let Some(evs) = iv_doc.get("events").and_then(serde_json::Value::as_array) {
                parse_wire_interventions(evs)?
            } else {
                Vec::new()
            };

            let traj_doc: serde_json::Value =
                serde_json::from_slice(&entries["trajectory_hashes.json"])?;
            let step_records: Vec<BundleStepRecord> = traj_doc
                .get("step_digests")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()?
                .unwrap_or_default();
            let checkpoints: Vec<BundleCheckpoint> = traj_doc
                .get("checkpoints")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()?
                .unwrap_or_default();
            let observe_summary: Option<ObserveSummary> = traj_doc
                .get("observe_summary")
                .filter(|v| !v.is_null())
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()?;

            let mut vfs_assets = BTreeMap::new();
            for (name, data) in &entries {
                if let Some(rel) = name.strip_prefix("vfs/") {
                    validate_bundle_asset_rel_path(rel)?;
                    vfs_assets.insert(rel.to_string(), encode_base64(data));
                }
            }

            let provenance: KernelProvenance = if let Some(pv) = manifest.get("provenance") {
                serde_json::from_value(pv.clone())?
            } else {
                let tag = manifest
                    .get("platform_provenance")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("unknown")
                    .to_string();
                KernelProvenance {
                    engine: "mujoco".to_string(),
                    version: "4.2.0".to_string(),
                    platform_tag: tag,
                    abi_hash: [0u8; 32],
                }
            };

            let bundle = Self {
                format: manifest
                    .get("format")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or(ACTUABUNDLE_FORMAT)
                    .to_string(),
                format_version: manifest
                    .get("format_version")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or(ACTUABUNDLE_VERSION)
                    .to_string(),
                scene_name: manifest
                    .get("scene_name")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or_default()
                    .to_string(),
                branch: manifest
                    .get("branch")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("main")
                    .to_string(),
                dsl_source,
                vfs_assets,
                seed: manifest
                    .get("seed")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(0),
                dt_s: manifest
                    .get("dt_s")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.002),
                control_period_steps: manifest
                    .get("control_period_steps")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(10),
                steps: manifest
                    .get("total_sim_steps")
                    .or_else(|| manifest.get("steps"))
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(0),
                provenance,
                state_sha256: traj_doc
                    .get("state_sha256")
                    .or_else(|| manifest.get("state_sha256"))
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or_default()
                    .to_string(),
                trajectory_sha256: traj_doc
                    .get("trajectory_sha256")
                    .or_else(|| manifest.get("trajectory_sha256"))
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or_default()
                    .to_string(),
                intervention_log,
                step_records,
                checkpoints,
                observe_summary,
            };
            bundle.validate()?;
            Ok(bundle)
        } else {
            // Backward-compatible JSON fallback
            let bundle: Self = serde_json::from_slice(raw)?;
            bundle.validate()?;
            Ok(bundle)
        }
    }

    /// Save `.actuabundle` deterministic ZIP archive to disk after validation & size checks.
    pub fn save_to_path(&self, path: &Path) -> Result<usize, BundleError> {
        let bytes = self.to_zip_bytes()?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        fs::write(path, &bytes)?;
        Ok(bytes.len())
    }

    /// Load and validate an `.actuabundle` (deterministic ZIP or legacy JSON) from disk.
    pub fn load_from_path(path: &Path) -> Result<Self, BundleError> {
        let meta = fs::metadata(path)?;
        if meta.len() > MAX_ACTUABUNDLE_BYTES as u64 {
            return Err(BundleError::SizeLimitExceeded {
                actual: usize::try_from(meta.len()).unwrap_or(usize::MAX),
                limit: MAX_ACTUABUNDLE_BYTES,
            });
        }
        let raw = fs::read(path)?;
        Self::from_bytes(&raw)
    }

    /// Safely materialize all inline `vfs_assets` inside `dest_dir` (which must be an isolated directory).
    pub fn materialize_vfs_assets(&self, dest_dir: &Path) -> Result<Vec<PathBuf>, BundleError> {
        self.validate()?;
        fs::create_dir_all(dest_dir)?;
        let mut written = Vec::with_capacity(self.vfs_assets.len());
        let mut total_bytes = 0usize;
        for (rel, b64) in &self.vfs_assets {
            validate_bundle_asset_rel_path(rel)?;
            let decoded =
                decode_base64(b64).ok_or_else(|| BundleError::InvalidBase64(rel.clone()))?;
            total_bytes = total_bytes.saturating_add(decoded.len());
            if total_bytes > MAX_ACTUABUNDLE_BYTES {
                return Err(BundleError::SizeLimitExceeded {
                    actual: total_bytes,
                    limit: MAX_ACTUABUNDLE_BYTES,
                });
            }
            let target = dest_dir.join(rel);
            if let Some(parent) = target.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::write(&target, &decoded)?;
            written.push(target);
        }
        Ok(written)
    }
}

fn parse_wire_interventions(
    evs: &[serde_json::Value],
) -> Result<Vec<InterventionEvent>, BundleError> {
    let mut out = Vec::with_capacity(evs.len());
    for (i, v) in evs.iter().enumerate() {
        let step = v
            .get("sim_step")
            .or_else(|| v.get("step"))
            .and_then(serde_json::Value::as_u64)
            .ok_or_else(|| {
                BundleError::InvalidFormat(format!("intervention[{i}] missing integer sim_step"))
            })?;
        let raw_id = v
            .get("raw_event_id")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or((i + 1) as u64);
        let actor: ActorKind = v
            .get("actor")
            .and_then(|a| serde_json::from_value(a.clone()).ok())
            .unwrap_or(ActorKind::HumanViewport);
        let kind: InterventionKind = v
            .get("raw_kind")
            .and_then(|k| serde_json::from_value(k.clone()).ok())
            .unwrap_or(InterventionKind::DragForce);
        let entity = v
            .get("entity")
            .and_then(serde_json::Value::as_str)
            .map(ToString::to_string);
        let payload: InterventionPayload =
            serde_json::from_value(v.get("payload").cloned().ok_or_else(|| {
                BundleError::InvalidFormat(format!("intervention[{i}] missing payload"))
            })?)?;
        out.push(InterventionEvent {
            event_id: raw_id,
            step,
            actor,
            kind,
            entity,
            payload,
        });
    }
    Ok(out)
}

/// Strictly validate that an archive entry / inline asset path is relative, normalized, and cannot traverse.
pub fn validate_bundle_asset_rel_path(rel: &str) -> Result<(), BundleError> {
    if rel.is_empty()
        || rel.len() > 256
        || rel.contains('\0')
        || rel.contains('\\')
        || rel.contains(':')
        || rel.starts_with('/')
    {
        return Err(BundleError::UnsafeAssetPath(rel.to_string()));
    }
    let p = Path::new(rel);
    if p.is_absolute() {
        return Err(BundleError::UnsafeAssetPath(rel.to_string()));
    }
    let mut has_normal = false;
    for comp in p.components() {
        match comp {
            Component::Normal(_) => has_normal = true,
            Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(BundleError::UnsafeAssetPath(rel.to_string()));
            }
        }
    }
    if !has_normal {
        return Err(BundleError::UnsafeAssetPath(rel.to_string()));
    }
    Ok(())
}

/// Extract relative `mesh("...")` and `robot("...")` asset paths from Actua DSL source and
/// inline them from allowed `search_roots` into a self-contained `vfs_assets` map.
pub fn collect_dsl_vfs_assets(
    dsl_source: &str,
    search_roots: &[PathBuf],
) -> Result<BTreeMap<String, String>, BundleError> {
    let mut assets = BTreeMap::new();
    let mut total_bytes = 0usize;

    let mut rel_refs = Vec::new();
    for needle in ["mesh(\"", "robot(\"", "source: \"", "source:\""] {
        let mut rest = dsl_source;
        while let Some(idx) = rest.find(needle) {
            let after = &rest[idx + needle.len()..];
            if let Some(end_q) = after.find('"') {
                let candidate = &after[..end_q];
                if !candidate.starts_with("builtin://")
                    && !candidate.is_empty()
                    && validate_bundle_asset_rel_path(candidate).is_ok()
                {
                    rel_refs.push(candidate.to_string());
                }
                rest = &after[end_q + 1..];
            } else {
                break;
            }
        }
    }

    for rel in rel_refs {
        if assets.contains_key(&rel) {
            continue;
        }
        for root in search_roots {
            let Ok(canon_root) = fs::canonicalize(root) else {
                continue;
            };
            let cand = canon_root.join(&rel);
            let Ok(canon_file) = fs::canonicalize(&cand) else {
                continue;
            };
            if !canon_file.starts_with(&canon_root) || !canon_file.is_file() {
                continue;
            }
            let raw = fs::read(&canon_file)?;
            total_bytes = total_bytes.saturating_add(raw.len());
            if total_bytes > MAX_ACTUABUNDLE_BYTES {
                return Err(BundleError::SizeLimitExceeded {
                    actual: total_bytes,
                    limit: MAX_ACTUABUNDLE_BYTES,
                });
            }
            assets.insert(rel.clone(), encode_base64(&raw));

            // If this is a robot MJCF/URDF XML, bundle its referenced sibling mesh/asset files
            // (e.g. `robots/franka_emika_panda/assets/*`) so offline isolated replay works self-contained!
            // P2-5: Never recursively sweep `canon_root` itself or dot/cache dirs (`.actua-cache/`, `.git/`).
            let is_xml = canon_file
                .extension()
                .and_then(|s| s.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("xml") || e.eq_ignore_ascii_case("urdf"));
            if is_xml {
                if let Some(xml_dir) = canon_file.parent() {
                    let mut candidate_files: Vec<PathBuf> = Vec::new();
                    if xml_dir == canon_root {
                        // Robot XML sits directly at root: ONLY collect files explicitly referenced by the XML.
                        let xml_text = String::from_utf8_lossy(&raw);
                        for ref_rel in extract_xml_referenced_asset_paths(&xml_text) {
                            let cand = xml_dir.join(&ref_rel);
                            if cand.is_file() {
                                candidate_files.push(cand);
                            }
                        }
                    } else {
                        // Robot XML sits inside a dedicated subdirectory: sweep its subtree while
                        // skipping symlinks and hidden/cache directories (`.actua-cache`, `.git`, etc.).
                        let mut stack = vec![xml_dir.to_path_buf()];
                        while let Some(dir) = stack.pop() {
                            let Ok(entries) = fs::read_dir(&dir) else {
                                continue;
                            };
                            let mut paths: Vec<PathBuf> =
                                entries.filter_map(Result::ok).map(|e| e.path()).collect();
                            paths.sort();
                            for p in paths {
                                let Ok(meta) = fs::symlink_metadata(&p) else {
                                    continue;
                                };
                                if meta.file_type().is_symlink() {
                                    continue;
                                }
                                let fname =
                                    p.file_name().and_then(|n| n.to_str()).unwrap_or_default();
                                if fname.starts_with('.') || fname == "target" {
                                    continue;
                                }
                                if meta.is_dir() {
                                    stack.push(p);
                                } else if meta.is_file() {
                                    candidate_files.push(p);
                                }
                            }
                        }
                    }

                    for p in candidate_files {
                        let Ok(meta) = fs::symlink_metadata(&p) else {
                            continue;
                        };
                        if meta.file_type().is_symlink() || !meta.is_file() {
                            continue;
                        }
                        let Ok(cp) = fs::canonicalize(&p) else {
                            continue;
                        };
                        if !cp.starts_with(&canon_root) || cp == canon_file {
                            continue;
                        }
                        let Ok(sub_rel_path) = cp.strip_prefix(&canon_root) else {
                            continue;
                        };
                        // Reject any path containing a hidden/cache directory component (e.g. `.actua-cache`)
                        if sub_rel_path
                            .components()
                            .any(|c| c.as_os_str().to_str().is_some_and(|s| s.starts_with('.')))
                        {
                            continue;
                        }
                        let sub_rel = sub_rel_path.to_string_lossy().replace('\\', "/");
                        if assets.contains_key(&sub_rel)
                            || validate_bundle_asset_rel_path(&sub_rel).is_err()
                        {
                            continue;
                        }
                        let sub_raw = fs::read(&cp)?;
                        total_bytes = total_bytes.saturating_add(sub_raw.len());
                        if total_bytes > MAX_ACTUABUNDLE_BYTES {
                            return Err(BundleError::SizeLimitExceeded {
                                actual: total_bytes,
                                limit: MAX_ACTUABUNDLE_BYTES,
                            });
                        }
                        assets.insert(sub_rel, encode_base64(&sub_raw));
                    }
                }
            }
            break;
        }
    }
    Ok(assets)
}

/// Extract relative asset paths (`file="..."`, `filename="..."`) referenced inside an MJCF/URDF XML,
/// respecting `<compiler meshdir="..." assetdir="..." texturedir="..."/>` prefixes.
fn extract_xml_referenced_asset_paths(xml: &str) -> Vec<String> {
    let mut dirs: Vec<String> = vec![String::new()];
    for attr in ["meshdir=\"", "assetdir=\"", "texturedir=\""] {
        let mut cursor = 0usize;
        while let Some(rel) = xml[cursor..].find(attr) {
            let start = cursor + rel + attr.len();
            let Some(end_rel) = xml[start..].find('"') else {
                break;
            };
            let val = xml[start..start + end_rel].trim().trim_end_matches('/');
            if !val.is_empty() && !val.starts_with('/') && !val.contains("..") {
                let d = val.to_string();
                if !dirs.contains(&d) {
                    dirs.push(d);
                }
            }
            cursor = start + end_rel + 1;
        }
    }

    let mut out: Vec<String> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for attr in ["file=\"", "filename=\""] {
        let mut cursor = 0usize;
        while let Some(rel) = xml[cursor..].find(attr) {
            let start = cursor + rel + attr.len();
            let Some(end_rel) = xml[start..].find('"') else {
                break;
            };
            let raw_val = xml[start..start + end_rel].trim();
            cursor = start + end_rel + 1;
            let stripped = if let Some(rest) = raw_val.strip_prefix("package://") {
                rest.split_once('/').map(|(_, p)| p).unwrap_or(rest)
            } else {
                raw_val
            };
            let norm = stripped.replace('\\', "/");
            if norm.is_empty() || norm.starts_with('/') || norm.contains("..") || norm.contains(':')
            {
                continue;
            }
            for d in &dirs {
                let cand = if d.is_empty() {
                    norm.clone()
                } else {
                    format!("{d}/{norm}")
                };
                if seen.insert(cand.clone()) {
                    out.push(cand);
                }
            }
        }
    }
    out
}

/// Compute canonical SHA-256 over a sequence of `BundleStepRecord`s matching
/// `verify_adversarial_replay.py`: `sha256(canonical_json([{"sim_step": s, "state_sha256": h}, ...]))`.
pub fn compute_bundle_trajectory_sha256(records: &[BundleStepRecord]) -> String {
    let mut h = Sha256::new();
    h.update(b"[");
    for (i, r) in records.iter().enumerate() {
        if i > 0 {
            h.update(b",");
        }
        let entry = format!(
            "{{\"sim_step\":{},\"state_sha256\":{}}}",
            r.sim_step,
            serde_json::to_string(&r.state_sha256).unwrap_or_else(|_| "\"\"".into()),
        );
        h.update(entry.as_bytes());
    }
    h.update(b"]");
    hex::encode(h.finalize())
}

/// Deterministically execute a scene + `intervention_log` from step 0 to `total_steps`,
/// recording canonical `BundleStepRecord`s and `BundleCheckpoint`s at every `control_period_steps`
/// boundary (and at the final step).
#[allow(clippy::too_many_arguments)]
pub fn record_actuabundle(
    scene_name: impl Into<String>,
    branch: impl Into<String>,
    dsl_source: impl Into<String>,
    scene: &SceneSpec,
    vfs_assets: BTreeMap<String, String>,
    seed: u64,
    total_steps: u64,
    intervention_log: &[InterventionEvent],
    kernel: &mut dyn SimKernel,
    observe_summary: Option<ObserveSummary>,
) -> Result<ActuaBundle, BundleError> {
    let dsl_source = dsl_source.into();
    let dt_s = kernel.dt();
    let control_period_steps = scene
        .world
        .control_rate_hz
        .map(|hz| ((1.0 / hz) / dt_s).round().max(1.0) as u64)
        .unwrap_or(10)
        .max(1);

    let trace = execute_bundle_trace(
        scene,
        total_steps,
        control_period_steps,
        intervention_log,
        kernel,
    )?;

    let trajectory_sha256 = compute_bundle_trajectory_sha256(&trace.step_records);
    let prov = kernel.provenance();

    let bundle = ActuaBundle {
        format: ACTUABUNDLE_FORMAT.to_string(),
        format_version: ACTUABUNDLE_VERSION.to_string(),
        scene_name: scene_name.into(),
        branch: branch.into(),
        dsl_source,
        vfs_assets,
        seed,
        dt_s,
        control_period_steps,
        steps: total_steps,
        provenance: prov,
        state_sha256: trace.final_state_sha256,
        trajectory_sha256,
        intervention_log: intervention_log.to_vec(),
        step_records: trace.step_records,
        checkpoints: trace.checkpoints,
        observe_summary,
    };
    bundle.validate()?;
    Ok(bundle)
}

/// Replay a loaded `ActuaBundle` offline into a fresh `kernel` and assert 100% bit-exactness
/// against the bundle's `state_sha256`, `trajectory_sha256`, and all recorded `checkpoints`.
pub fn replay_and_verify_bundle(
    bundle: &ActuaBundle,
    scene: &SceneSpec,
    kernel: &mut dyn SimKernel,
) -> Result<BundleReplayReport, BundleError> {
    bundle.validate()?;
    let period = bundle.control_period_steps.max(1);
    let trace = execute_bundle_trace(
        scene,
        bundle.steps,
        period,
        &bundle.intervention_log,
        kernel,
    )?;
    let replayed_traj = compute_bundle_trajectory_sha256(&trace.step_records);
    let state_exact = trace.final_state_sha256 == bundle.state_sha256;
    let trajectory_exact =
        bundle.trajectory_sha256.is_empty() || replayed_traj == bundle.trajectory_sha256;

    let mut max_body_pos_error_m = 0.0f64;
    let mut max_qpos_error = 0.0f64;
    let mut max_ee_pos_error_m = 0.0f64;
    let mut max_linf_error = 0.0f64;
    let mut checkpoints_verified = 0usize;

    for (rec, rep) in bundle.step_records.iter().zip(trace.step_records.iter()) {
        for (&a, &b) in rec.state_vec.iter().zip(rep.state_vec.iter()) {
            let err = (b - a).abs();
            if err > max_linf_error {
                max_linf_error = err;
            }
        }
    }

    let rep_cp_map: BTreeMap<u64, &BundleCheckpoint> =
        trace.checkpoints.iter().map(|c| (c.step, c)).collect();
    for rec_cp in &bundle.checkpoints {
        if let Some(rep_cp) = rep_cp_map.get(&rec_cp.step) {
            checkpoints_verified += 1;
            for (bname, rec_pose) in &rec_cp.body_poses {
                if let Some(rep_pose) = rep_cp.body_poses.get(bname) {
                    let dx = rep_pose[0] - rec_pose[0];
                    let dy = rep_pose[1] - rec_pose[1];
                    let dz = rep_pose[2] - rec_pose[2];
                    let err = (dx * dx + dy * dy + dz * dz).sqrt();
                    if err > max_body_pos_error_m {
                        max_body_pos_error_m = err;
                    }
                }
            }
            for (&a, &b) in rec_cp.qpos.iter().zip(rep_cp.qpos.iter()) {
                let err = (b - a).abs();
                if err > max_qpos_error {
                    max_qpos_error = err;
                }
            }
            if let (Some(a), Some(b)) = (rec_cp.ee_pose, rep_cp.ee_pose) {
                let dx = b[0] - a[0];
                let dy = b[1] - a[1];
                let dz = b[2] - a[2];
                let err = (dx * dx + dy * dy + dz * dz).sqrt();
                if err > max_ee_pos_error_m {
                    max_ee_pos_error_m = err;
                }
            }
        }
    }

    let human_intervention_steps = trace
        .step_records
        .iter()
        .filter(|r| r.is_human_intervention)
        .count();

    let bit_exact = state_exact
        && trajectory_exact
        && max_body_pos_error_m == 0.0
        && max_qpos_error == 0.0
        && max_ee_pos_error_m == 0.0
        && max_linf_error == 0.0;

    Ok(BundleReplayReport {
        steps: bundle.steps,
        sim_time_s: kernel.sim_time(),
        recorded_state_sha256: bundle.state_sha256.clone(),
        replayed_state_sha256: trace.final_state_sha256,
        state_exact,
        recorded_trajectory_sha256: bundle.trajectory_sha256.clone(),
        replayed_trajectory_sha256: replayed_traj,
        trajectory_exact,
        checkpoints_verified,
        max_body_pos_error_m,
        max_qpos_error,
        max_ee_pos_error_m,
        max_linf_error,
        human_intervention_steps,
        bit_exact,
        step_digests: trace.step_records,
        final_qpos: kernel.qpos(),
        final_qvel: kernel.qvel(),
        provenance: kernel.provenance(),
    })
}

struct BundleTrace {
    final_state_sha256: String,
    step_records: Vec<BundleStepRecord>,
    checkpoints: Vec<BundleCheckpoint>,
}

fn arbiter_state_label(state: ArbiterState) -> &'static str {
    match state {
        ArbiterState::Idle => "IDLE",
        ArbiterState::PolicyAutonomous => "POLICY_AUTONOMOUS",
        ArbiterState::PolicyUnderPerturbation => "POLICY_UNDER_PERTURBATION",
        ArbiterState::HumanPausedEdit => "HUMAN_PAUSED_EDIT",
        ArbiterState::HumanTakeover => "HUMAN_TAKEOVER",
        ArbiterState::HandoffBlending { .. } => "HANDOFF_BLENDING",
        ArbiterState::FaultEstop => "FAULT_ESTOP",
    }
}

fn execute_bundle_trace(
    scene: &SceneSpec,
    total_steps: u64,
    control_period_steps: u64,
    events: &[InterventionEvent],
    kernel: &mut dyn SimKernel,
) -> Result<BundleTrace, BundleError> {
    kernel.reset_model_params(scene)?;
    kernel.forward()?;

    let mut arbiter = ArbiterState::Idle;
    let mut active_wrenches: BTreeMap<String, u64> = BTreeMap::new();
    let mut active_spring_drags: BTreeMap<String, ActiveSpringDrag> = BTreeMap::new();
    let mut sorted_events = events.to_vec();
    sorted_events.sort_by_key(|e| (e.step, e.event_id));
    let mut ev_cursor = 0usize;
    let dt_s = kernel.dt();

    let ee_site_name: Option<String> = scene.entities.iter().find(|e| e.robot.is_some()).map(|r| {
        format!(
            "{}.{}",
            r.name,
            r.robot
                .as_ref()
                .and_then(|rs| rs.ee_site.as_deref())
                .unwrap_or("ee")
        )
    });

    let mut step_records = Vec::new();
    let mut checkpoints = Vec::new();
    let mut human_event_in_window = false;

    for cur_step in 0..total_steps {
        let exp_w: Vec<String> = active_wrenches
            .iter()
            .filter(|&(_, &cs)| cur_step >= cs)
            .map(|(n, _)| n.clone())
            .collect();
        let exp_s: Vec<String> = active_spring_drags
            .iter()
            .filter(|&(_, d)| cur_step >= d.clear_step)
            .map(|(n, _)| n.clone())
            .collect();
        for name in exp_w {
            active_wrenches.remove(&name);
            if !active_spring_drags.contains_key(&name) {
                if let Some(body) = kernel.resolve_body(&name) {
                    kernel.apply_perturbation(&Perturbation::ClearWrench { body })?;
                }
            }
        }
        for name in exp_s {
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

        while ev_cursor < sorted_events.len() && sorted_events[ev_cursor].step <= cur_step {
            let ev = &sorted_events[ev_cursor];
            ev_cursor += 1;
            if ev.step == cur_step {
                if matches!(ev.actor, ActorKind::HumanViewport | ActorKind::HumanTeleop) {
                    human_event_in_window = true;
                }
                apply_bundle_event(
                    ev,
                    kernel,
                    &mut arbiter,
                    &mut active_wrenches,
                    &mut active_spring_drags,
                )?;
            }
        }

        for (name, drag) in &active_spring_drags {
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
        if !active_spring_drags.is_empty()
            || matches!(
                arbiter,
                ArbiterState::HumanTakeover | ArbiterState::PolicyUnderPerturbation
            )
        {
            human_event_in_window = true;
        }

        kernel.step()?;
        arbiter.step_countdown(dt_s * 1000.0);
        let next_step = cur_step + 1;

        if next_step % control_period_steps == 0 || next_step == total_steps {
            let sha = kernel.capture_state()?.sha256_hex();
            let ctrl_str = arbiter_state_label(arbiter).to_string();
            let is_human = human_event_in_window
                || matches!(
                    arbiter,
                    ArbiterState::HumanTakeover | ArbiterState::PolicyUnderPerturbation
                );
            let qpos = kernel.qpos();
            let qvel = kernel.qvel();
            let mut state_vec = Vec::with_capacity(qpos.len() + qvel.len());
            state_vec.extend_from_slice(&qpos);
            state_vec.extend_from_slice(&qvel);

            step_records.push(BundleStepRecord {
                sim_step: next_step,
                control_state: ctrl_str.clone(),
                is_human_intervention: is_human,
                state_sha256: sha.clone(),
                state_vec,
            });

            let mut body_poses = BTreeMap::new();
            for ent in &scene.entities {
                if !ent.is_static && ent.robot.is_none() && ent.camera.is_none() {
                    if let Some(bs) = kernel.body_state(&ent.name) {
                        body_poses.insert(
                            ent.name.clone(),
                            [
                                bs.pos[0], bs.pos[1], bs.pos[2], bs.quat[0], bs.quat[1],
                                bs.quat[2], bs.quat[3],
                            ],
                        );
                    }
                }
            }
            let ee_pose = ee_site_name
                .as_deref()
                .and_then(|s| kernel.site_state(s))
                .map(|s| {
                    [
                        s.pos[0], s.pos[1], s.pos[2], s.quat[0], s.quat[1], s.quat[2], s.quat[3],
                    ]
                });
            checkpoints.push(BundleCheckpoint {
                step: next_step,
                sim_time_s: kernel.sim_time(),
                state_sha256: sha,
                body_poses,
                qpos,
                ee_pose,
                control_state: ctrl_str,
                is_human_intervention: is_human,
            });
            human_event_in_window = false;
        }
    }

    let final_state_sha256 = kernel.capture_state()?.sha256_hex();
    Ok(BundleTrace {
        final_state_sha256,
        step_records,
        checkpoints,
    })
}

fn apply_bundle_event(
    ev: &InterventionEvent,
    kernel: &mut dyn SimKernel,
    arbiter: &mut ArbiterState,
    active_wrenches: &mut BTreeMap<String, u64>,
    active_spring_drags: &mut BTreeMap<String, ActiveSpringDrag>,
) -> Result<(), BundleError> {
    match &ev.payload {
        InterventionPayload::ApplyWrench {
            force,
            torque,
            duration_steps,
        } => {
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
                let _ = kernel
                    .resolve_body(name)
                    .ok_or_else(|| KernelError::InvalidHandle(name.clone()))?;
                active_spring_drags.insert(
                    name.clone(),
                    ActiveSpringDrag {
                        target_pos: params.target_pos,
                        kp: params.kp,
                        kd: params.kd,
                        max_force_n: params.max_force_n,
                        clear_step: ev.step.saturating_add((*duration_steps).max(1)),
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

// ---- Zero-dependency deterministic PKWARE ZIP (STORE + IEEE CRC-32) ----

fn sha256_hex(data: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(data);
    hex::encode(h.finalize())
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Write a deterministic ZIP archive (sorted keys, STORE method=0, fixed DOS date `2026-01-01 00:00:00`).
fn write_deterministic_zip(members: &BTreeMap<String, Vec<u8>>) -> Result<Vec<u8>, BundleError> {
    // DOS time 00:00:00 = 0x0000; DOS date 2026-01-01 = ((2026 - 1980) << 9) | (1 << 5) | 1 = 0x5C21
    const DOS_TIME: u16 = 0x0000;
    const DOS_DATE: u16 = ((2026 - 1980) << 9) | (1 << 5) | 1;

    let mut out = Vec::new();
    let mut central_dir = Vec::new();
    let mut entry_count: u16 = 0;

    for (name, data) in members {
        validate_bundle_asset_rel_path(name)?;
        let name_bytes = name.as_bytes();
        let name_len = u16::try_from(name_bytes.len())
            .map_err(|_| BundleError::UnsafeAssetPath(name.clone()))?;
        let data_len = u32::try_from(data.len()).map_err(|_| BundleError::SizeLimitExceeded {
            actual: data.len(),
            limit: MAX_ACTUABUNDLE_BYTES,
        })?;
        let local_offset =
            u32::try_from(out.len()).map_err(|_| BundleError::SizeLimitExceeded {
                actual: out.len(),
                limit: MAX_ACTUABUNDLE_BYTES,
            })?;
        let crc = crc32_ieee(data);

        // Local file header (30 bytes + name + data)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed (2.0)
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        out.extend_from_slice(&0u16.to_le_bytes()); // compression method = STORE (0)
        out.extend_from_slice(&DOS_TIME.to_le_bytes());
        out.extend_from_slice(&DOS_DATE.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&data_len.to_le_bytes());
        out.extend_from_slice(&data_len.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(data);

        // Central directory header (46 bytes + name)
        central_dir.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central_dir.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central_dir.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // STORE
        central_dir.extend_from_slice(&DOS_TIME.to_le_bytes());
        central_dir.extend_from_slice(&DOS_DATE.to_le_bytes());
        central_dir.extend_from_slice(&crc.to_le_bytes());
        central_dir.extend_from_slice(&data_len.to_le_bytes());
        central_dir.extend_from_slice(&data_len.to_le_bytes());
        central_dir.extend_from_slice(&name_len.to_le_bytes());
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central_dir.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central_dir.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central_dir.extend_from_slice(&local_offset.to_le_bytes());
        central_dir.extend_from_slice(name_bytes);

        entry_count = entry_count
            .checked_add(1)
            .ok_or(BundleError::SizeLimitExceeded {
                actual: usize::from(u16::MAX) + 1,
                limit: MAX_BUNDLE_VFS_FILES,
            })?;
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| BundleError::SizeLimitExceeded {
        actual: out.len(),
        limit: MAX_ACTUABUNDLE_BYTES,
    })?;
    let cd_size = u32::try_from(central_dir.len()).map_err(|_| BundleError::SizeLimitExceeded {
        actual: central_dir.len(),
        limit: MAX_ACTUABUNDLE_BYTES,
    })?;
    out.extend_from_slice(&central_dir);

    // End of central directory record (22 bytes)
    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // disk num
    out.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
    out.extend_from_slice(&entry_count.to_le_bytes());
    out.extend_from_slice(&entry_count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // comment len

    Ok(out)
}

/// Parse a STORE ZIP archive with strict zip-slip rejection, entry count & total size caps, and CRC-32 checks.
fn read_validated_zip(raw: &[u8]) -> Result<BTreeMap<String, Vec<u8>>, BundleError> {
    if raw.len() < 22 {
        return Err(BundleError::InvalidFormat("truncated ZIP archive".into()));
    }
    // Locate EOCD signature `0x06054b50` scanning backward from end
    let min_eocd = raw.len().saturating_sub(65_557);
    let mut eocd_pos = None;
    for pos in (min_eocd..=raw.len() - 22).rev() {
        if &raw[pos..pos + 4] == b"PK\x05\x06" {
            eocd_pos = Some(pos);
            break;
        }
    }
    let eocd = eocd_pos
        .ok_or_else(|| BundleError::InvalidFormat("missing ZIP end-of-central-directory".into()))?;
    let total_entries = u16::from_le_bytes([raw[eocd + 10], raw[eocd + 11]]) as usize;
    let cd_size = u32::from_le_bytes(raw[eocd + 12..eocd + 16].try_into().unwrap()) as usize;
    let cd_offset = u32::from_le_bytes(raw[eocd + 16..eocd + 20].try_into().unwrap()) as usize;

    if total_entries > MAX_BUNDLE_VFS_FILES + 16 {
        return Err(BundleError::SizeLimitExceeded {
            actual: total_entries,
            limit: MAX_BUNDLE_VFS_FILES + 16,
        });
    }
    let cd_end = cd_offset.checked_add(cd_size).ok_or_else(|| {
        BundleError::InvalidFormat("ZIP central directory offset overflow".into())
    })?;
    if cd_end > eocd {
        return Err(BundleError::InvalidFormat(
            "corrupt ZIP central directory bounds".into(),
        ));
    }

    let mut entries = BTreeMap::new();
    let mut cursor = cd_offset;
    let mut total_uncompressed = 0usize;

    for _ in 0..total_entries {
        let name_start = cursor.checked_add(46).ok_or_else(|| {
            BundleError::InvalidFormat("ZIP central directory cursor overflow".into())
        })?;
        if name_start > cd_end || &raw[cursor..cursor + 4] != b"PK\x01\x02" {
            return Err(BundleError::InvalidFormat(
                "corrupt ZIP central directory entry".into(),
            ));
        }
        let method = u16::from_le_bytes([raw[cursor + 10], raw[cursor + 11]]);
        let expected_crc = u32::from_le_bytes(raw[cursor + 16..cursor + 20].try_into().unwrap());
        let comp_size =
            u32::from_le_bytes(raw[cursor + 20..cursor + 24].try_into().unwrap()) as usize;
        let uncomp_size =
            u32::from_le_bytes(raw[cursor + 24..cursor + 28].try_into().unwrap()) as usize;
        let name_len = u16::from_le_bytes([raw[cursor + 28], raw[cursor + 29]]) as usize;
        let extra_len = u16::from_le_bytes([raw[cursor + 30], raw[cursor + 31]]) as usize;
        let comment_len = u16::from_le_bytes([raw[cursor + 32], raw[cursor + 33]]) as usize;
        let external_attr = u32::from_le_bytes(raw[cursor + 38..cursor + 42].try_into().unwrap());
        let local_off =
            u32::from_le_bytes(raw[cursor + 42..cursor + 46].try_into().unwrap()) as usize;

        let name_end = name_start
            .checked_add(name_len)
            .ok_or_else(|| BundleError::InvalidFormat("ZIP entry name length overflow".into()))?;
        let next_cursor = name_end
            .checked_add(extra_len)
            .and_then(|v| v.checked_add(comment_len))
            .ok_or_else(|| {
                BundleError::InvalidFormat("ZIP central directory entry overflow".into())
            })?;
        if next_cursor > cd_end {
            return Err(BundleError::InvalidFormat(
                "ZIP central directory entry exceeds bounds".into(),
            ));
        }
        let name = std::str::from_utf8(&raw[name_start..name_end])
            .map_err(|_| BundleError::InvalidFormat("non-UTF-8 ZIP entry name".into()))?
            .to_string();
        validate_bundle_asset_rel_path(&name)?;

        // Reject UNIX symlinks (0o120000), directories, FIFOs, sockets, and device nodes.
        let unix_ftype = (external_attr >> 16) & 0o170000;
        if unix_ftype != 0 && unix_ftype != 0o100000 {
            return Err(BundleError::InvalidFormat(format!(
                "unsupported non-regular UNIX ZIP entry type 0o{unix_ftype:o} for '{name}'"
            )));
        }

        if entries.contains_key(&name) {
            return Err(BundleError::InvalidFormat(format!(
                "duplicate ZIP member '{name}'"
            )));
        }

        if method != 0 {
            return Err(BundleError::InvalidFormat(format!(
                "unsupported ZIP compression method {method} for '{name}' (expected STORE=0)"
            )));
        }
        if comp_size != uncomp_size {
            return Err(BundleError::InvalidFormat(format!(
                "ZIP STORE size mismatch for '{name}'"
            )));
        }
        total_uncompressed = total_uncompressed.saturating_add(uncomp_size);
        if total_uncompressed > MAX_ACTUABUNDLE_BYTES {
            return Err(BundleError::SizeLimitExceeded {
                actual: total_uncompressed,
                limit: MAX_ACTUABUNDLE_BYTES,
            });
        }

        let local_hdr_end = local_off
            .checked_add(30)
            .ok_or_else(|| BundleError::InvalidFormat("ZIP local header offset overflow".into()))?;
        if local_hdr_end > raw.len() || &raw[local_off..local_off + 4] != b"PK\x03\x04" {
            return Err(BundleError::InvalidFormat(format!(
                "corrupt ZIP local header for '{name}'"
            )));
        }
        let l_method = u16::from_le_bytes([raw[local_off + 8], raw[local_off + 9]]);
        if l_method != method {
            return Err(BundleError::InvalidFormat(format!(
                "ZIP local/central method mismatch for '{name}': local={l_method} central={method}"
            )));
        }
        let l_name_len = u16::from_le_bytes([raw[local_off + 26], raw[local_off + 27]]) as usize;
        let l_extra_len = u16::from_le_bytes([raw[local_off + 28], raw[local_off + 29]]) as usize;
        let l_name_end = local_hdr_end
            .checked_add(l_name_len)
            .ok_or_else(|| BundleError::InvalidFormat("ZIP local name offset overflow".into()))?;
        if l_name_end > raw.len() || &raw[local_hdr_end..l_name_end] != name.as_bytes() {
            return Err(BundleError::InvalidFormat(format!(
                "ZIP local/central filename mismatch for '{name}'"
            )));
        }
        let data_start = l_name_end
            .checked_add(l_extra_len)
            .ok_or_else(|| BundleError::InvalidFormat("ZIP local extra offset overflow".into()))?;
        let data_end = data_start
            .checked_add(comp_size)
            .ok_or_else(|| BundleError::InvalidFormat("ZIP data offset overflow".into()))?;
        if data_end > raw.len() {
            return Err(BundleError::InvalidFormat(format!(
                "ZIP entry '{name}' data out of bounds"
            )));
        }
        let data = raw[data_start..data_end].to_vec();
        let actual_crc = crc32_ieee(&data);
        if actual_crc != expected_crc {
            return Err(BundleError::InvalidFormat(format!(
                "ZIP CRC-32 mismatch for '{name}': expected 0x{expected_crc:08x}, got 0x{actual_crc:08x}"
            )));
        }
        entries.insert(name, data);
        cursor = next_cursor;
    }

    Ok(entries)
}

/// Pure-Rust RFC 4648 base64 encoder (zero extra dependencies).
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
        out.push(if chunk.len() > 1 {
            TABLE[((n >> 6) & 63) as usize] as char
        } else {
            '='
        });
        out.push(if chunk.len() > 2 {
            TABLE[(n & 63) as usize] as char
        } else {
            '='
        });
    }
    out
}

/// Pure-Rust RFC 4648 base64 decoder.
pub fn decode_base64(input: &str) -> Option<Vec<u8>> {
    let bytes: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if bytes.len() % 4 != 0 {
        return None;
    }
    let mut out = Vec::with_capacity((bytes.len() / 4) * 3);
    for chunk in bytes.chunks_exact(4) {
        let mut vals = [0u32; 4];
        let mut pad = 0usize;
        for (i, &c) in chunk.iter().enumerate() {
            if c == b'=' {
                if i < 2 {
                    return None;
                }
                pad += 1;
                vals[i] = 0;
            } else {
                if pad > 0 {
                    return None;
                }
                vals[i] = match c {
                    b'A'..=b'Z' => (c - b'A') as u32,
                    b'a'..=b'z' => (c - b'a' + 26) as u32,
                    b'0'..=b'9' => (c - b'0' + 52) as u32,
                    b'+' => 62,
                    b'/' => 63,
                    _ => return None,
                };
            }
        }
        let n = (vals[0] << 18) | (vals[1] << 12) | (vals[2] << 6) | vals[3];
        out.push(((n >> 16) & 0xFF) as u8);
        if pad < 2 {
            out.push(((n >> 8) & 0xFF) as u8);
        }
        if pad == 0 {
            out.push((n & 0xFF) as u8);
        }
    }
    Some(out)
}
