// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! LeRobot v2 and RLDS demonstration dataset exporters (Phase 3 / M3 PR 2).
//!
//! Strictly aligned 100% verbatim with `tests/human_loop_bench/verify_dataset_export.py`
//! (M3 Gate 4) and Studio WS `0.3.0` `export_dataset` / `export_result`:
//! - **LeRobot v2**: `meta/info.json`, `meta/episodes.jsonl`, `meta/tasks.jsonl`,
//!   `meta/episodes_stats.jsonl`, `data/chunk-000/episode_000000.parquet` (pure-Rust
//!   Apache Parquet v1 readable by `pyarrow.parquet.read_table()`), and optional aligned
//!   camera PNGs under `images/observation.images.<cam>/episode_000000/frame_000000.png`.
//! - **RLDS**: `dataset_info.json`, `features.json`, `episodes/episode_000000.jsonl`,
//!   and optional aligned camera PNGs under `images/<cam>/episode_000000/frame_000000.png`.
//! - **`is_human_intervention`**: `true` for BOTH `HUMAN_TAKEOVER` AND `HANDOFF_BLENDING`
//!   (plus human-actor intervention steps), `false` otherwise.

use crate::model::{ActorKind, ArbiterState, InterventionEvent, InterventionPayload};
use crate::parquet::{write_parquet_file, ParquetColumn};
use actua_kernel::{
    compute_spring_damper_force, evaluate_goal_expression, GoalEvalContext, KernelProvenance,
    Perturbation, SceneSpec, SimKernel, SpringDamperParams,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

/// Returns `true` when `control_state` represents a human takeover or handoff-blending
/// step that must be tagged `is_human_intervention = true` for DAgger fine-tuning.
pub fn is_human_intervention_state(control_state: &str) -> bool {
    matches!(control_state, "HUMAN_TAKEOVER" | "HANDOFF_BLENDING")
}

/// Camera specification metadata declared in LeRobot v2 `meta/info.json` and RLDS `features.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DatasetCameraSpec {
    pub name: String,
    pub width: u32,
    pub height: u32,
}

/// Single aligned demonstration step exported to LeRobot v2 Parquet and RLDS JSONL.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DatasetStep {
    pub frame_index: u64,
    pub sim_step: u64,
    pub timestamp_s: f64,
    pub observation_state: Vec<f64>,
    pub ee_pos: [f64; 3],
    pub ee_quat_wxyz: [f64; 4],
    pub action: Vec<f64>,
    pub reward: f64,
    pub discount: f64,
    pub is_first: bool,
    pub is_last: bool,
    pub is_terminal: bool,
    pub is_human_intervention: bool,
    pub control_state: String,
    /// Optional rendered PNG bytes keyed by camera name (e.g. `"cam_wrist"` -> PNG bytes).
    #[serde(skip)]
    pub camera_pngs: BTreeMap<String, Vec<u8>>,
}

/// Complete single-episode demonstration container ready for LeRobot v2 or RLDS export.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DatasetEpisode {
    pub dataset_name: String,
    pub robot_type: String,
    pub task_description: String,
    pub fps: f64,
    pub seed: u64,
    pub provenance: KernelProvenance,
    pub cameras: Vec<DatasetCameraSpec>,
    pub steps: Vec<DatasetStep>,
}

/// Result metadata returned by `export_lerobot_v2` and `export_rlds`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DatasetExportReport {
    pub format: String,
    pub output_dir: String,
    pub episode_steps: u64,
    pub human_intervention_steps: u64,
    pub files_written: usize,
    pub total_bytes: u64,
    pub cameras_included: bool,
    pub sha256: String,
}

/// Callback signature used to render per-frame PNG images keyed by camera name without
/// coupling `actua-timeline` directly to `actua-render`.
pub type CameraFrameRenderer<'a> =
    &'a mut dyn FnMut(&dyn SimKernel, u64) -> BTreeMap<String, Vec<u8>>;

/// Record an aligned `DatasetEpisode` by deterministically executing `events` on `kernel`
/// for `total_steps` physics steps, sampling one dataset frame every `control_period_steps`.
#[allow(clippy::too_many_arguments)]
pub fn record_dataset_episode(
    dataset_name: impl Into<String>,
    task_description: impl Into<String>,
    scene: &SceneSpec,
    seed: u64,
    total_steps: u64,
    control_period_steps: u64,
    events: &[InterventionEvent],
    kernel: &mut dyn SimKernel,
    mut camera_renderer: Option<CameraFrameRenderer<'_>>,
) -> Result<DatasetEpisode, String> {
    let dt_s = kernel.dt();
    let period = control_period_steps.max(1);
    let fps = (1.0 / (dt_s * period as f64)).max(1.0);
    let total_steps = total_steps.max(period);

    let (robot_type, arm_joints, ee_site_name, actuator_names) =
        extract_robot_layout(scene, kernel);
    let mut cameras = extract_camera_specs(scene);
    if cameras.is_empty() {
        // Ensure meta/info.json always declares at least one camera feature per LeRobot v2 Gate 4.
        cameras.push(DatasetCameraSpec {
            name: "cam_wrist".to_string(),
            width: 224,
            height: 224,
        });
    }

    let mut events_by_step: BTreeMap<u64, Vec<&InterventionEvent>> = BTreeMap::new();
    for ev in events {
        events_by_step.entry(ev.step).or_default().push(ev);
    }

    let mut active_wrenches: ActiveWrenchMap = BTreeMap::new();
    let mut active_springs: ActiveSpringMap = BTreeMap::new();
    let mut active_controls: BTreeMap<String, f64> = BTreeMap::new();
    for a in kernel.actuator_states() {
        active_controls.insert(a.name, a.ctrl);
    }

    let mut arbiter = ArbiterState::PolicyAutonomous;
    let mut steps_out: Vec<DatasetStep> = Vec::new();
    let mut historical_contacts: BTreeSet<(String, String)> = BTreeSet::new();
    let mut frame_index: u64 = 0;

    let mut cur_step: u64 = 0;
    while cur_step < total_steps {
        let mut frame_state: Option<&'static str> = None;

        let sub_end = (cur_step + period).min(total_steps);
        for s in cur_step..sub_end {
            // Expire completed wrenches and virtual spring-damper drags on integer step boundary.
            let expired_wrenches: Vec<String> = active_wrenches
                .iter()
                .filter(|(_, (_, _, end_s, _))| s >= *end_s)
                .map(|(k, _)| k.clone())
                .collect();
            for k in expired_wrenches {
                active_wrenches.remove(&k);
                if let Some(bh) = kernel.resolve_body(&k) {
                    let _ = kernel.apply_perturbation(&Perturbation::ClearWrench { body: bh });
                }
            }
            let expired_springs: Vec<String> = active_springs
                .iter()
                .filter(|(_, (_, end_s, _))| s >= *end_s)
                .map(|(k, _)| k.clone())
                .collect();
            for k in expired_springs {
                active_springs.remove(&k);
                if let Some(bh) = kernel.resolve_body(&k) {
                    let _ = kernel.apply_perturbation(&Perturbation::ClearWrench { body: bh });
                }
            }
            if active_wrenches.is_empty()
                && active_springs.is_empty()
                && arbiter == ArbiterState::PolicyUnderPerturbation
            {
                arbiter = ArbiterState::PolicyAutonomous;
            }

            if let Some(step_evs) = events_by_step.get(&s) {
                for ev in step_evs {
                    apply_dataset_event(
                        ev,
                        s,
                        kernel,
                        &mut arbiter,
                        &mut active_wrenches,
                        &mut active_springs,
                        &mut active_controls,
                    )?;
                }
            }

            // Re-apply active wrenches and deterministic spring-damper drags
            for (ent, &(force, torque, _, actor)) in &active_wrenches {
                if arbiter == ArbiterState::PolicyAutonomous
                    && matches!(actor, ActorKind::HumanViewport | ActorKind::HumanTeleop)
                {
                    arbiter = ArbiterState::PolicyUnderPerturbation;
                }
                if let Some(bh) = kernel.resolve_body(ent) {
                    let _ = kernel.apply_perturbation(&Perturbation::ApplyWrench {
                        body: bh,
                        force,
                        torque,
                    });
                }
            }
            for (ent, &(params, _, actor)) in &active_springs {
                if arbiter == ArbiterState::PolicyAutonomous
                    && matches!(actor, ActorKind::HumanViewport | ActorKind::HumanTeleop)
                {
                    arbiter = ArbiterState::PolicyUnderPerturbation;
                }
                if let (Some(bh), Some(bs)) = (kernel.resolve_body(ent), kernel.body_state(ent)) {
                    if let Ok(force) = compute_spring_damper_force(bs.pos, bs.lin_vel, params) {
                        let _ = kernel.apply_perturbation(&Perturbation::ApplyWrench {
                            body: bh,
                            force,
                            torque: [0.0; 3],
                        });
                    }
                }
            }

            // Capture active control state for this sim step BEFORE countdown completion so the
            // final step of HANDOFF_BLENDING is tagged accurately.
            let step_state_str = arbiter_state_str(arbiter);
            frame_state = match frame_state {
                None => Some(step_state_str),
                Some("HUMAN_TAKEOVER") => Some("HUMAN_TAKEOVER"),
                Some("HANDOFF_BLENDING") if step_state_str != "HUMAN_TAKEOVER" => {
                    Some("HANDOFF_BLENDING")
                }
                _ => Some(step_state_str),
            };

            kernel.step().map_err(|e| e.to_string())?;
            arbiter.step_countdown(dt_s * 1000.0);
            for c in kernel.contacts() {
                historical_contacts.insert(actua_kernel::canonical_pair(&c.body_a, &c.body_b));
            }
        }

        let step_control_state = frame_state
            .unwrap_or_else(|| arbiter_state_str(arbiter))
            .to_string();

        let obs_state = read_observation_state(kernel, &arm_joints);
        let action_vec =
            read_action_vector(kernel, &actuator_names, &active_controls, obs_state.len());
        let (ee_pos, ee_quat) = ee_site_name
            .as_deref()
            .and_then(|s| kernel.site_state(s))
            .map(|st| (st.pos, st.quat))
            .unwrap_or(([0.0; 3], [1.0, 0.0, 0.0, 0.0]));

        let bodies = kernel.body_states();
        let contacts = kernel.contacts();
        let peak_acc = BTreeMap::new();
        let ctx = GoalEvalContext {
            bodies: &bodies,
            contacts: &contacts,
            historical_contact_pairs: &historical_contacts,
            peak_accel_mps2: &peak_acc,
        };
        let goals_met = !scene.goals.is_empty()
            && scene
                .goals
                .iter()
                .all(|g| evaluate_goal_expression(&g.expression, &ctx));

        let camera_pngs = if let Some(ref mut render_fn) = camera_renderer {
            render_fn(kernel, frame_index)
        } else {
            BTreeMap::new()
        };

        let is_human = is_human_intervention_state(&step_control_state);
        let timestamp_s = ((frame_index as f64) / fps * 1_000_000.0).round() / 1_000_000.0;

        steps_out.push(DatasetStep {
            frame_index,
            sim_step: sub_end,
            timestamp_s,
            observation_state: obs_state,
            ee_pos,
            ee_quat_wxyz: ee_quat,
            action: action_vec,
            reward: if goals_met { 1.0 } else { 0.0 },
            discount: 1.0,
            is_first: frame_index == 0,
            is_last: false,
            is_terminal: false,
            is_human_intervention: is_human,
            control_state: step_control_state,
            camera_pngs,
        });

        frame_index += 1;
        cur_step = sub_end;
    }

    if let Some(last) = steps_out.last_mut() {
        last.is_last = true;
        last.is_terminal = true;
        last.discount = 0.0;
    }

    Ok(DatasetEpisode {
        dataset_name: dataset_name.into(),
        robot_type,
        task_description: task_description.into(),
        fps,
        seed,
        provenance: kernel.provenance(),
        cameras,
        steps: steps_out,
    })
}

/// Export a `DatasetEpisode` into standard **LeRobot v2** directory layout with pure-Rust
/// Apache Parquet v1 (`data/chunk-000/episode_000000.parquet`) and optional aligned camera PNGs.
pub fn export_lerobot_v2(
    out_dir: &Path,
    episode: &DatasetEpisode,
    include_cameras: bool,
) -> Result<DatasetExportReport, String> {
    if episode.steps.is_empty() {
        return Err("cannot export LeRobot v2 dataset with zero steps".to_string());
    }
    if !episode.fps.is_finite() || episode.fps <= 0.0 {
        return Err(format!("invalid fps {} for LeRobot v2 export", episode.fps));
    }

    let state_dim = episode.steps[0].observation_state.len();
    let action_dim = episode.steps[0].action.len();
    if state_dim == 0 || action_dim == 0 {
        return Err("observation.state and action must be non-empty numeric vectors".to_string());
    }

    let n = episode.steps.len();
    let mut obs_rows = Vec::with_capacity(n);
    let mut act_rows = Vec::with_capacity(n);
    let mut timestamps = Vec::with_capacity(n);
    let mut frame_indices = Vec::with_capacity(n);
    let mut episode_indices = Vec::with_capacity(n);
    let mut global_indices = Vec::with_capacity(n);
    let mut task_indices = Vec::with_capacity(n);
    let mut next_dones = Vec::with_capacity(n);
    let mut human_masks = Vec::with_capacity(n);
    let mut control_states = Vec::with_capacity(n);

    let mut human_steps: u64 = 0;
    for (idx, st) in episode.steps.iter().enumerate() {
        if st.observation_state.len() != state_dim {
            return Err(format!(
                "inconsistent observation.state dim at frame {idx}: {} != {state_dim}",
                st.observation_state.len()
            ));
        }
        if st.action.len() != action_dim {
            return Err(format!(
                "inconsistent action dim at frame {idx}: {} != {action_dim}",
                st.action.len()
            ));
        }
        let is_human = if st.control_state.is_empty() {
            st.is_human_intervention
        } else {
            is_human_intervention_state(&st.control_state)
        };
        if is_human {
            human_steps += 1;
        }
        obs_rows.push(st.observation_state.clone());
        act_rows.push(st.action.clone());
        timestamps.push((idx as f64) / episode.fps);
        frame_indices.push(idx as i64);
        episode_indices.push(0i64);
        global_indices.push(idx as i64);
        task_indices.push(0i64);
        next_dones.push(idx + 1 == n || st.is_last);
        human_masks.push(is_human);
        control_states.push(st.control_state.clone());
    }

    let meta_dir = out_dir.join("meta");
    let data_dir = out_dir.join("data").join("chunk-000");
    fs::create_dir_all(&meta_dir)
        .map_err(|e| format!("failed to create '{}': {e}", meta_dir.display()))?;
    fs::create_dir_all(&data_dir)
        .map_err(|e| format!("failed to create '{}': {e}", data_dir.display()))?;

    let mut features = serde_json::Map::new();
    features.insert(
        "observation.state".to_string(),
        json!({ "dtype": "float64", "shape": [state_dim] }),
    );
    features.insert(
        "action".to_string(),
        json!({ "dtype": "float64", "shape": [action_dim] }),
    );
    features.insert(
        "timestamp".to_string(),
        json!({ "dtype": "float64", "shape": [1] }),
    );
    features.insert(
        "frame_index".to_string(),
        json!({ "dtype": "int64", "shape": [1] }),
    );
    features.insert(
        "episode_index".to_string(),
        json!({ "dtype": "int64", "shape": [1] }),
    );
    features.insert(
        "index".to_string(),
        json!({ "dtype": "int64", "shape": [1] }),
    );
    features.insert(
        "task_index".to_string(),
        json!({ "dtype": "int64", "shape": [1] }),
    );
    features.insert(
        "next.done".to_string(),
        json!({ "dtype": "bool", "shape": [1] }),
    );
    features.insert(
        "is_human_intervention".to_string(),
        json!({ "dtype": "bool", "shape": [1] }),
    );
    features.insert(
        "control_state".to_string(),
        json!({ "dtype": "string", "shape": [1] }),
    );

    let cams: Vec<DatasetCameraSpec> = if episode.cameras.is_empty() {
        vec![DatasetCameraSpec {
            name: "cam_wrist".to_string(),
            width: 224,
            height: 224,
        }]
    } else {
        episode.cameras.clone()
    };
    for cam in &cams {
        features.insert(
            format!("observation.images.{}", cam.name),
            json!({ "dtype": "image", "shape": [cam.height, cam.width, 3] }),
        );
    }

    let info_json = json!({
        "codebase_version": "v2.1",
        "robot_type": episode.robot_type,
        "fps": episode.fps,
        "total_episodes": 1,
        "total_frames": n,
        "total_tasks": 1,
        "chunks_size": 1000,
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
        "provenance": episode.provenance,
        "seed": episode.seed,
        "features": features,
    });
    fs::write(
        meta_dir.join("info.json"),
        format!("{}\n", serde_json::to_string_pretty(&info_json).unwrap()),
    )
    .map_err(|e| format!("failed to write meta/info.json: {e}"))?;

    let task_line = serde_json::to_string(&json!({
        "task_index": 0,
        "task": episode.task_description,
    }))
    .unwrap();
    fs::write(meta_dir.join("tasks.jsonl"), format!("{task_line}\n"))
        .map_err(|e| format!("failed to write meta/tasks.jsonl: {e}"))?;

    let ep_line = serde_json::to_string(&json!({
        "episode_index": 0,
        "tasks": [episode.task_description],
        "length": n,
        "human_intervention_steps": human_steps,
    }))
    .unwrap();
    fs::write(meta_dir.join("episodes.jsonl"), format!("{ep_line}\n"))
        .map_err(|e| format!("failed to write meta/episodes.jsonl: {e}"))?;

    let human_ratio = (human_steps as f64) / (n as f64);
    let stats_line = serde_json::to_string(&json!({
        "episode_index": 0,
        "stats": {
            "is_human_intervention": {
                "mean": [(human_ratio * 10000.0).round() / 10000.0],
                "count": [n],
            }
        }
    }))
    .unwrap();
    fs::write(
        meta_dir.join("episodes_stats.jsonl"),
        format!("{stats_line}\n"),
    )
    .map_err(|e| format!("failed to write meta/episodes_stats.jsonl: {e}"))?;

    // Write spec-compliant Apache Parquet v1 shard
    let pq_path = data_dir.join("episode_000000.parquet");
    let columns = vec![
        ParquetColumn::ListFloat64 {
            name: "observation.state".to_string(),
            rows: obs_rows,
        },
        ParquetColumn::ListFloat64 {
            name: "action".to_string(),
            rows: act_rows,
        },
        ParquetColumn::Float64 {
            name: "timestamp".to_string(),
            values: timestamps,
        },
        ParquetColumn::Int64 {
            name: "frame_index".to_string(),
            values: frame_indices,
        },
        ParquetColumn::Int64 {
            name: "episode_index".to_string(),
            values: episode_indices,
        },
        ParquetColumn::Int64 {
            name: "index".to_string(),
            values: global_indices,
        },
        ParquetColumn::Int64 {
            name: "task_index".to_string(),
            values: task_indices,
        },
        ParquetColumn::Bool {
            name: "next.done".to_string(),
            values: next_dones,
        },
        ParquetColumn::Bool {
            name: "is_human_intervention".to_string(),
            values: human_masks,
        },
        ParquetColumn::Utf8String {
            name: "control_state".to_string(),
            values: control_states,
        },
    ];
    write_parquet_file(&pq_path, &columns)?;

    // Optional aligned camera PNG frames: images/observation.images.<cam>/episode_000000/frame_000000.png
    let mut actually_wrote_cameras = false;
    if include_cameras {
        for cam in &cams {
            let cam_dir = out_dir
                .join("images")
                .join(format!("observation.images.{}", cam.name))
                .join("episode_000000");
            fs::create_dir_all(&cam_dir)
                .map_err(|e| format!("failed to create '{}': {e}", cam_dir.display()))?;
            for (idx, st) in episode.steps.iter().enumerate() {
                let png_bytes = st
                    .camera_pngs
                    .get(&cam.name)
                    .map(Vec::as_slice)
                    .unwrap_or(FALLBACK_1X1_PNG);
                let fpath = cam_dir.join(format!("frame_{idx:06}.png"));
                fs::write(&fpath, png_bytes)
                    .map_err(|e| format!("failed to write '{}': {e}", fpath.display()))?;
            }
        }
        actually_wrote_cameras = true;
    }

    let (files_written, total_bytes, sha256) = compute_directory_sha256(out_dir)?;
    Ok(DatasetExportReport {
        format: "lerobot".to_string(),
        output_dir: out_dir.display().to_string(),
        episode_steps: n as u64,
        human_intervention_steps: human_steps,
        files_written,
        total_bytes,
        cameras_included: actually_wrote_cameras,
        sha256,
    })
}

/// Export a `DatasetEpisode` into structured **RLDS** directory layout (`dataset_info.json`,
/// `features.json`, `episodes/episode_000000.jsonl`, and optional aligned camera PNGs).
pub fn export_rlds(
    out_dir: &Path,
    episode: &DatasetEpisode,
    include_cameras: bool,
) -> Result<DatasetExportReport, String> {
    if episode.steps.is_empty() {
        return Err("cannot export RLDS dataset with zero steps".to_string());
    }
    if !episode.fps.is_finite() || episode.fps <= 0.0 {
        return Err(format!("invalid fps {} for RLDS export", episode.fps));
    }
    let state_dim = episode.steps[0].observation_state.len();
    let action_dim = episode.steps[0].action.len();
    if state_dim == 0 || action_dim == 0 {
        return Err("RLDS observation.state and action must be non-empty".to_string());
    }

    let episodes_dir = out_dir.join("episodes");
    fs::create_dir_all(&episodes_dir)
        .map_err(|e| format!("failed to create '{}': {e}", episodes_dir.display()))?;

    let cams: Vec<DatasetCameraSpec> = if episode.cameras.is_empty() {
        vec![DatasetCameraSpec {
            name: "cam_wrist".to_string(),
            width: 224,
            height: 224,
        }]
    } else {
        episode.cameras.clone()
    };

    let n = episode.steps.len();
    let mut human_steps: u64 = 0;
    let mut lines: Vec<String> = Vec::with_capacity(n);

    if include_cameras {
        for cam in &cams {
            let cam_dir = out_dir
                .join("images")
                .join(&cam.name)
                .join("episode_000000");
            fs::create_dir_all(&cam_dir)
                .map_err(|e| format!("failed to create '{}': {e}", cam_dir.display()))?;
        }
    }

    for (idx, st) in episode.steps.iter().enumerate() {
        if st.observation_state.len() != state_dim || st.action.len() != action_dim {
            return Err(format!("inconsistent RLDS dimensions at step {idx}"));
        }
        let is_human = if st.control_state.is_empty() {
            st.is_human_intervention
        } else {
            is_human_intervention_state(&st.control_state)
        };
        if is_human {
            human_steps += 1;
        }
        let ts = ((idx as f64) / episode.fps * 1_000_000.0).round() / 1_000_000.0;

        let mut img_refs = serde_json::Map::new();
        for cam in &cams {
            let rel_path = format!("images/{}/episode_000000/frame_{idx:06}.png", cam.name);
            if include_cameras {
                let png_bytes = st
                    .camera_pngs
                    .get(&cam.name)
                    .map(Vec::as_slice)
                    .unwrap_or(FALLBACK_1X1_PNG);
                fs::write(out_dir.join(&rel_path), png_bytes)
                    .map_err(|e| format!("failed to write RLDS frame '{rel_path}': {e}"))?;
            }
            img_refs.insert(cam.name.clone(), json!(rel_path));
        }

        let is_last = idx + 1 == n;
        let step_obj = json!({
            "is_first": idx == 0,
            "is_last": is_last,
            "is_terminal": is_last,
            "is_human_intervention": is_human,
            "control_state": st.control_state,
            "timestamp": ts,
            "observation": {
                "state": st.observation_state,
                "ee_pos": st.ee_pos,
                "ee_quat": st.ee_quat_wxyz,
                "images": img_refs,
                "timestamp": ts,
            },
            "action": st.action,
            "reward": if st.reward.is_finite() { st.reward } else { 0.0 },
            "discount": if is_last { 0.0 } else { st.discount.clamp(0.0, 1.0) },
        });
        lines.push(serde_json::to_string(&step_obj).unwrap());
    }

    fs::write(
        episodes_dir.join("episode_000000.jsonl"),
        format!("{}\n", lines.join("\n")),
    )
    .map_err(|e| format!("failed to write RLDS episode_000000.jsonl: {e}"))?;

    let mut cam_feat_map = serde_json::Map::new();
    for cam in &cams {
        cam_feat_map.insert(cam.name.clone(), json!("string"));
    }
    let features_json = json!({
        "steps": {
            "observation": {
                "state": format!("float64[{state_dim}]"),
                "ee_pos": "float64[3]",
                "ee_quat": "float64[4]",
                "images": cam_feat_map,
                "timestamp": "float64",
            },
            "action": format!("float64[{action_dim}]"),
            "reward": "float64",
            "discount": "float64",
            "timestamp": "float64",
            "is_first": "bool",
            "is_last": "bool",
            "is_terminal": "bool",
            "is_human_intervention": "bool",
            "control_state": "string",
        }
    });
    fs::write(
        out_dir.join("features.json"),
        format!(
            "{}\n",
            serde_json::to_string_pretty(&features_json).unwrap()
        ),
    )
    .map_err(|e| format!("failed to write RLDS features.json: {e}"))?;

    // Compute deterministic SHA-256 over episode & feature payloads first, then embed in dataset_info.json
    let (_, _, payload_sha) = compute_directory_sha256(out_dir)?;
    let info_json = json!({
        "name": episode.dataset_name,
        "version": "1.0.0",
        "description": episode.task_description,
        "robot_type": episode.robot_type,
        "fps": episode.fps,
        "seed": episode.seed,
        "splits": {
            "train": {
                "num_episodes": 1,
                "num_steps": n,
            }
        },
        "total_episodes": 1,
        "total_steps": n,
        "human_intervention_steps": human_steps,
        "cameras_included": include_cameras,
        "provenance": episode.provenance,
        "sha256": payload_sha,
    });
    fs::write(
        out_dir.join("dataset_info.json"),
        format!("{}\n", serde_json::to_string_pretty(&info_json).unwrap()),
    )
    .map_err(|e| format!("failed to write RLDS dataset_info.json: {e}"))?;

    let (files_written, total_bytes, final_sha) = compute_directory_sha256(out_dir)?;
    Ok(DatasetExportReport {
        format: "rlds".to_string(),
        output_dir: out_dir.display().to_string(),
        episode_steps: n as u64,
        human_intervention_steps: human_steps,
        files_written,
        total_bytes,
        cameras_included: include_cameras,
        sha256: final_sha,
    })
}

/// Deterministic SHA-256 digest over every regular file under `dir` sorted by relative path.
pub fn compute_directory_sha256(dir: &Path) -> Result<(usize, u64, String), String> {
    let mut files: Vec<(String, PathBuf)> = Vec::new();
    collect_files_recursive(dir, dir, &mut files)?;
    files.sort_by(|a, b| a.0.cmp(&b.0));

    let mut hasher = Sha256::new();
    let mut total_bytes: u64 = 0;
    for (rel, path) in &files {
        let bytes = fs::read(path)
            .map_err(|e| format!("failed to read '{}' for hashing: {e}", path.display()))?;
        total_bytes += bytes.len() as u64;
        hasher.update(rel.as_bytes());
        hasher.update([0u8]);
        hasher.update((bytes.len() as u64).to_le_bytes());
        hasher.update(&bytes);
    }
    Ok((files.len(), total_bytes, hex::encode(hasher.finalize())))
}

fn collect_files_recursive(
    root: &Path,
    cur: &Path,
    out: &mut Vec<(String, PathBuf)>,
) -> Result<(), String> {
    let rd =
        fs::read_dir(cur).map_err(|e| format!("failed to read dir '{}': {e}", cur.display()))?;
    for entry in rd {
        let entry = entry.map_err(|e| format!("read_dir entry error: {e}"))?;
        let p = entry.path();
        if p.is_dir() {
            collect_files_recursive(root, &p, out)?;
        } else if p.is_file() {
            let rel = p
                .strip_prefix(root)
                .map_err(|e| format!("strip_prefix error: {e}"))?
                .to_string_lossy()
                .replace('\\', "/");
            out.push((rel, p));
        }
    }
    Ok(())
}

fn extract_robot_layout(
    scene: &SceneSpec,
    kernel: &dyn SimKernel,
) -> (String, Vec<String>, Option<String>, Vec<String>) {
    if let Some(r_ent) = scene.entities.iter().find(|e| e.robot.is_some()) {
        let rspec = r_ent.robot.as_ref().unwrap();
        let mut arm_joints: Vec<String> = rspec
            .joint_groups
            .get("arm")
            .cloned()
            .unwrap_or_default()
            .into_iter()
            .map(|j| format!("{}.{j}", r_ent.name))
            .collect();
        if arm_joints.is_empty() {
            arm_joints = kernel.joint_states().into_iter().map(|j| j.name).collect();
        }
        let ee_site = Some(format!(
            "{}.{}",
            r_ent.name,
            rspec.ee_site.as_deref().unwrap_or("ee")
        ));
        let all_actuators = kernel.actuator_states();
        let mut acts: Vec<String> = Vec::new();
        for j in &arm_joints {
            if let Some(a) = all_actuators
                .iter()
                .find(|a| a.joint == *j || a.name == format!("{j}_act"))
            {
                acts.push(a.name.clone());
            }
        }
        if let Some(ref gspec) = rspec.gripper {
            let mut matched_gripper = false;
            for gj in &gspec.joints {
                let full_j = format!("{}.{gj}", r_ent.name);
                if let Some(a) = all_actuators
                    .iter()
                    .find(|a| a.joint == full_j || a.name == format!("{full_j}_act"))
                {
                    acts.push(a.name.clone());
                    matched_gripper = true;
                }
            }
            if !matched_gripper {
                if let Some(a) = all_actuators.iter().find(|a| a.tendon.is_some()) {
                    acts.push(a.name.clone());
                }
            }
        }
        if acts.is_empty() {
            acts = all_actuators.into_iter().map(|a| a.name).collect();
        }
        (r_ent.name.clone(), arm_joints, ee_site, acts)
    } else {
        let jnames: Vec<String> = kernel.joint_states().into_iter().map(|j| j.name).collect();
        let anames: Vec<String> = kernel
            .actuator_states()
            .into_iter()
            .map(|a| a.name)
            .collect();
        ("actua_rigid_scene".to_string(), jnames, None, anames)
    }
}

fn extract_camera_specs(scene: &SceneSpec) -> Vec<DatasetCameraSpec> {
    scene
        .entities
        .iter()
        .filter_map(|e| {
            e.camera.as_ref().map(|c| DatasetCameraSpec {
                name: e.name.clone(),
                width: c.res[0].max(1),
                height: c.res[1].max(1),
            })
        })
        .collect()
}

fn read_observation_state(kernel: &dyn SimKernel, arm_joints: &[String]) -> Vec<f64> {
    if !arm_joints.is_empty() {
        let jstates = kernel.joint_states();
        let mut qpos = Vec::with_capacity(arm_joints.len() * 2);
        let mut qvel = Vec::with_capacity(arm_joints.len());
        for jname in arm_joints {
            if let Some(js) = jstates.iter().find(|j| &j.name == jname) {
                qpos.push(if js.qpos.is_finite() { js.qpos } else { 0.0 });
                qvel.push(if js.qvel.is_finite() { js.qvel } else { 0.0 });
            } else {
                qpos.push(0.0);
                qvel.push(0.0);
            }
        }
        qpos.extend(qvel);
        return qpos;
    }
    let mut state: Vec<f64> = kernel
        .qpos()
        .into_iter()
        .map(|v| if v.is_finite() { v } else { 0.0 })
        .collect();
    if state.is_empty() {
        state.push(0.0);
    }
    state
}

fn read_action_vector(
    kernel: &dyn SimKernel,
    actuator_names: &[String],
    active_controls: &BTreeMap<String, f64>,
    fallback_dim: usize,
) -> Vec<f64> {
    if !actuator_names.is_empty() {
        let astates = kernel.actuator_states();
        let mut out = Vec::with_capacity(actuator_names.len());
        for aname in actuator_names {
            let v = active_controls
                .get(aname)
                .copied()
                .or_else(|| astates.iter().find(|a| &a.name == aname).map(|a| a.ctrl))
                .unwrap_or(0.0);
            out.push(if v.is_finite() { v } else { 0.0 });
        }
        return out;
    }
    vec![0.0; fallback_dim.clamp(1, 7)]
}

fn arbiter_state_str(state: ArbiterState) -> &'static str {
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

type ActiveWrenchMap = BTreeMap<String, ([f64; 3], [f64; 3], u64, ActorKind)>;
type ActiveSpringMap = BTreeMap<String, (SpringDamperParams, u64, ActorKind)>;

fn apply_dataset_event(
    ev: &InterventionEvent,
    cur_step: u64,
    kernel: &mut dyn SimKernel,
    arbiter: &mut ArbiterState,
    active_wrenches: &mut ActiveWrenchMap,
    active_springs: &mut ActiveSpringMap,
    active_controls: &mut BTreeMap<String, f64>,
) -> Result<(), String> {
    match &ev.payload {
        InterventionPayload::ApplyWrench {
            force,
            torque,
            duration_steps,
        } => {
            if let Some(ref ent) = ev.entity {
                let end_s = cur_step.saturating_add((*duration_steps).max(1));
                active_wrenches.insert(ent.clone(), (*force, *torque, end_s, ev.actor));
                if *arbiter == ArbiterState::PolicyAutonomous
                    && matches!(ev.actor, ActorKind::HumanViewport | ActorKind::HumanTeleop)
                {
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
            if let Some(ref ent) = ev.entity {
                if let Ok(params) = SpringDamperParams::new(*target_pos, *kp, *kd, *max_force_n) {
                    let end_s = cur_step.saturating_add((*duration_steps).max(1));
                    active_springs.insert(ent.clone(), (params, end_s, ev.actor));
                    if *arbiter == ArbiterState::PolicyAutonomous
                        && matches!(ev.actor, ActorKind::HumanViewport | ActorKind::HumanTeleop)
                    {
                        *arbiter = ArbiterState::PolicyUnderPerturbation;
                    }
                }
            }
        }
        InterventionPayload::SetControl { actuator, value } => {
            if matches!(ev.actor, ActorKind::HumanTeleop)
                && matches!(
                    *arbiter,
                    ArbiterState::Idle
                        | ArbiterState::PolicyAutonomous
                        | ArbiterState::PolicyUnderPerturbation
                )
            {
                *arbiter = ArbiterState::HumanTakeover;
            }
            if value.is_finite() {
                active_controls.insert(actuator.clone(), *value);
                if let Some(ah) = kernel.resolve_actuator(actuator) {
                    kernel
                        .apply_perturbation(&Perturbation::SetControl {
                            actuator: ah,
                            value: *value,
                        })
                        .map_err(|e| e.to_string())?;
                }
            }
        }
        InterventionPayload::SetPose { pos, quat } => {
            if let Some(ref ent) = ev.entity {
                if let Some(bh) = kernel.resolve_body(ent) {
                    let _ = kernel.apply_perturbation(&Perturbation::SetBodyPose {
                        body: bh,
                        pos: *pos,
                        quat: *quat,
                    });
                }
            }
        }
        InterventionPayload::SetVelocity { lin_vel, ang_vel } => {
            if let Some(ref ent) = ev.entity {
                if let Some(bh) = kernel.resolve_body(ent) {
                    let _ = kernel.apply_perturbation(&Perturbation::SetBodyVelocity {
                        body: bh,
                        lin_vel: *lin_vel,
                        ang_vel: *ang_vel,
                    });
                }
            }
        }
        InterventionPayload::SetFriction { friction } => {
            if let Some(ref ent) = ev.entity {
                if let Some(gh) = kernel.resolve_geom(ent) {
                    let _ = kernel.apply_perturbation(&Perturbation::SetGeomFriction {
                        geom: gh,
                        friction: *friction,
                    });
                }
            }
        }
        InterventionPayload::SetMass { mass_kg } => {
            if let Some(ref ent) = ev.entity {
                if let Some(bh) = kernel.resolve_body(ent) {
                    let _ = kernel.apply_perturbation(&Perturbation::SetBodyMass {
                        body: bh,
                        mass_kg: *mass_kg,
                    });
                }
            }
        }
        InterventionPayload::ControlTransition {
            new_state,
            reset_action_chunk,
        } => {
            *arbiter = arbiter
                .transition(*new_state, *reset_action_chunk)
                .unwrap_or(*new_state);
        }
    }
    Ok(())
}

/// Minimal valid 1x1 RGB PNG fallback used only if a camera renderer callback omits a declared camera.
const FALLBACK_1X1_PNG: &[u8] = &[
    0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x08, 0x02, 0x00, 0x00, 0x00, 0x90, 0x77, 0x53,
    0xDE, 0x00, 0x00, 0x00, 0x0C, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0xF8, 0x0F, 0x00, 0x00,
    0x01, 0x01, 0x00, 0x05, 0x18, 0xD8, 0x4E, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44, 0xAE,
    0x42, 0x60, 0x82,
];

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_episode() -> DatasetEpisode {
        let mut steps = Vec::new();
        for i in 0..20u64 {
            let cs = if (6..11).contains(&i) {
                "HUMAN_TAKEOVER"
            } else if (11..15).contains(&i) {
                "HANDOFF_BLENDING"
            } else {
                "POLICY_AUTONOMOUS"
            };
            steps.push(DatasetStep {
                frame_index: i,
                sim_step: (i + 1) * 10,
                timestamp_s: (i as f64) * 0.02,
                observation_state: vec![0.01 * i as f64; 6],
                ee_pos: [0.2, 0.0, 0.85],
                ee_quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                action: vec![0.02 * i as f64; 6],
                reward: if i == 19 { 1.0 } else { 0.0 },
                discount: if i == 19 { 0.0 } else { 1.0 },
                is_first: i == 0,
                is_last: i == 19,
                is_terminal: i == 19,
                is_human_intervention: is_human_intervention_state(cs),
                control_state: cs.to_string(),
                camera_pngs: BTreeMap::new(),
            });
        }
        DatasetEpisode {
            dataset_name: "unit_test_ep".into(),
            robot_type: "actua_arm6".into(),
            task_description: "grasp ceramic mug".into(),
            fps: 50.0,
            seed: 2026,
            provenance: KernelProvenance {
                engine: "mujoco".into(),
                version: "4.2.0".into(),
                platform_tag: "linux-x86_64-mj4.2.0".into(),
                abi_hash: [0u8; 32],
            },
            cameras: vec![DatasetCameraSpec {
                name: "cam_wrist".into(),
                width: 64,
                height: 64,
            }],
            steps,
        }
    }

    #[test]
    fn exports_lerobot_v2_and_rlds_with_human_takeover_and_handoff_mask() {
        let ep = sample_episode();
        let tmp = std::env::temp_dir().join(format!("actua-ds-unit-{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);

        let lr_dir = tmp.join("lerobot");
        let lr_rep = export_lerobot_v2(&lr_dir, &ep, true).unwrap();
        assert_eq!(lr_rep.episode_steps, 20);
        // 5 HUMAN_TAKEOVER + 4 HANDOFF_BLENDING = 9 human intervention steps!
        assert_eq!(lr_rep.human_intervention_steps, 9);
        assert!(lr_rep.cameras_included);
        assert_eq!(lr_rep.sha256.len(), 64);
        assert!(lr_dir.join("meta/info.json").exists());
        assert!(lr_dir.join("meta/episodes.jsonl").exists());
        assert!(lr_dir.join("meta/tasks.jsonl").exists());
        assert!(lr_dir
            .join("data/chunk-000/episode_000000.parquet")
            .exists());
        assert!(lr_dir
            .join("images/observation.images.cam_wrist/episode_000000/frame_000019.png")
            .exists());

        let rlds_dir = tmp.join("rlds");
        let rlds_rep = export_rlds(&rlds_dir, &ep, true).unwrap();
        assert_eq!(rlds_rep.episode_steps, 20);
        assert_eq!(rlds_rep.human_intervention_steps, 9);
        assert_eq!(rlds_rep.sha256.len(), 64);
        assert!(rlds_dir.join("dataset_info.json").exists());
        assert!(rlds_dir.join("features.json").exists());
        assert!(rlds_dir.join("episodes/episode_000000.jsonl").exists());
        assert!(rlds_dir
            .join("images/cam_wrist/episode_000000/frame_000019.png")
            .exists());

        let _ = fs::remove_dir_all(&tmp);
    }
}
