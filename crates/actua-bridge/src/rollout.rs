// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Deterministic Policy Rollout Recorder & Detached Offline Replayer (PRD §1.3 Gate #4 & §5.1).
//!
//! Records every policy action and quantized human intervention aligned to integer `sim_step`
//! boundaries into both `TimelineStore` (`InterventionLog`) and a canonical `RolloutLog` JSON
//! artifact compatible verbatim with `tests/embodied_bench/verify_rollout_replay.py`.

use crate::vla::{ActionChunkQueue, VlaHttpClient};
use actua_kernel::{
    blend_handoff_action, EntityHandle, HandoffBlendCurve, Perturbation, SceneSpec, SimKernel,
};
use actua_mj::MuJoCoKernel;
use actua_render::{RgbdCamera, RgbdFrame, RgbdRenderer};
use actua_timeline::{
    ActorKind, InterventionEvent, InterventionKind, InterventionPayload, TimelineStore,
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::path::Path;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum RolloutError {
    #[error("kernel error: {0}")]
    Kernel(String),
    #[error("timeline error: {0}")]
    Timeline(String),
    #[error("VLA error: {0}")]
    Vla(String),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

/// One step-aligned control action / intervention event in a deterministic `RolloutLog`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RolloutEvent {
    pub control_step: u64,
    pub sim_step_before: u64,
    pub actor: String,
    pub control_state: String,
    #[serde(default)]
    pub is_human_intervention: bool,
    pub q_target: Vec<f64>,
    pub gripper_target: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_drag_entity: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_drag_force: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_spring_target_pos: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_spring_kp: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_spring_kd: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_spring_max_force_n: Option<f64>,
}

/// Per-control-step deterministic physics state digest (matches `verify_rollout_replay.py`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepDigest {
    pub sim_step: u64,
    pub control_state: String,
    pub state_sha256: String,
}

/// Complete deterministic rollout recording log exportable to JSON and replayed offline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RolloutLog {
    pub schema_version: u32,
    pub seed: u64,
    pub dt_s: f64,
    pub control_period_steps: u64,
    pub control_steps: u64,
    pub vla_calls: u64,
    pub reset_action_chunk_events: u64,
    pub events: Vec<RolloutEvent>,
    pub step_digests: Vec<StepDigest>,
    pub trajectory_sha256: String,
}

/// Output of offline detached replay, optionally including re-rendered camera frames.
#[derive(Debug, Clone)]
pub struct DetachedReplayOutput {
    pub step_digests: Vec<StepDigest>,
    pub trajectory_sha256: String,
    pub final_sim_step: u64,
    pub final_state_sha256: String,
    pub rendered_frame: Option<RgbdFrame>,
}

/// Resolved robot actuator mapping for a `SceneSpec` + `MuJoCoKernel`.
#[derive(Debug, Clone)]
pub struct RobotActuatorMap {
    pub robot_name: String,
    pub arm_joint_names: Vec<String>,
    pub arm_actuator_names: Vec<String>,
    pub arm_actuator_handles: Vec<Option<EntityHandle>>,
    pub arm_joint_adrs: Vec<Option<(usize, usize)>>,
    pub gripper_joint_names: Vec<String>,
    pub gripper_actuator_names: Vec<String>,
    pub gripper_actuator_handles: Vec<Option<EntityHandle>>,
    pub gripper_joint_adrs: Vec<Option<(usize, usize)>>,
    pub gripper_open: f64,
    pub gripper_close: f64,
    pub gripper_ctrl_open: f64,
    pub gripper_ctrl_close: f64,
    pub ee_site_name: String,
    pub ee_site_id: Option<usize>,
    pub target_body_name: Option<String>,
}

impl RobotActuatorMap {
    pub fn from_scene_and_kernel(scene: &SceneSpec, kernel: &dyn SimKernel) -> Self {
        let mut robot_name = String::new();
        let mut arm_joints = Vec::new();
        let mut gripper_joints = Vec::new();
        let mut gripper_open = 0.035;
        let mut gripper_close = 0.004;
        let mut ee_site_name = "arm.ee".to_string();

        if let Some(robot_ent) = scene.entities.iter().find(|e| e.robot.is_some()) {
            robot_name = robot_ent.name.clone();
            if let Some(ref r) = robot_ent.robot {
                ee_site_name = format!(
                    "{}.{}",
                    robot_ent.name,
                    r.ee_site.as_deref().unwrap_or("ee")
                );
                if let Some(grp) = r.joint_groups.get("arm") {
                    for j in grp {
                        arm_joints.push(format!("{}.{j}", robot_ent.name));
                    }
                }
                if let Some(ref g) = r.gripper {
                    gripper_open = g.open_pos;
                    gripper_close = g.close_pos;
                    for j in &g.joints {
                        gripper_joints.push(format!("{}.{j}", robot_ent.name));
                    }
                } else if let Some(grp) = r.joint_groups.get("gripper") {
                    for j in grp {
                        gripper_joints.push(format!("{}.{j}", robot_ent.name));
                    }
                }
            }
        }

        let all_actuators = kernel.actuator_states();
        let mut arm_actuators = Vec::new();
        let mut gripper_actuators = Vec::new();
        let mut gripper_ctrl_open = gripper_open;
        let mut gripper_ctrl_close = gripper_close;
        if !arm_joints.is_empty() {
            for jname in &arm_joints {
                if let Some(a) = all_actuators
                    .iter()
                    .find(|a| a.joint == *jname || a.name.ends_with(jname))
                {
                    arm_actuators.push(a.name.clone());
                } else {
                    arm_actuators.push(format!("{jname}_act"));
                }
            }
        } else {
            for a in &all_actuators {
                if a.tendon.is_none()
                    && !a.joint.contains("finger")
                    && !a.joint.contains("gripper")
                    && !a.joint.to_ascii_lowercase().contains("jaw")
                {
                    arm_joints.push(a.joint.clone());
                    arm_actuators.push(a.name.clone());
                }
            }
        }

        if !gripper_joints.is_empty() {
            for jname in &gripper_joints {
                if let Some(a) = all_actuators
                    .iter()
                    .find(|a| a.joint == *jname || a.name.ends_with(jname))
                {
                    gripper_actuators.push(a.name.clone());
                }
            }
        }
        // Fallback for tendon-driven parallel grippers (e.g. Franka Panda `split` tendon `actuator8`)
        if gripper_actuators.is_empty() {
            if let Some(a) = all_actuators.iter().find(|a| a.tendon.is_some()) {
                gripper_actuators.push(a.name.clone());
                if a.ctrl_range[1] > a.ctrl_range[0] {
                    gripper_ctrl_close = a.ctrl_range[0];
                    gripper_ctrl_open = a.ctrl_range[1];
                }
            } else {
                for jname in &gripper_joints {
                    gripper_actuators.push(format!("{jname}_act"));
                }
            }
        }

        let target_body_name = scene
            .entities
            .iter()
            .find(|e| {
                !e.is_static && e.robot.is_none() && e.camera.is_none() && e.primitive.is_physical()
            })
            .map(|e| e.name.clone());

        let arm_actuator_handles: Vec<Option<EntityHandle>> = arm_actuators
            .iter()
            .map(|n| kernel.resolve_actuator(n))
            .collect();
        let gripper_actuator_handles: Vec<Option<EntityHandle>> = gripper_actuators
            .iter()
            .map(|n| kernel.resolve_actuator(n))
            .collect();
        let arm_joint_adrs = vec![None; arm_joints.len()];
        let gripper_joint_adrs = vec![None; gripper_joints.len()];

        Self {
            robot_name,
            arm_joint_names: arm_joints,
            arm_actuator_names: arm_actuators,
            arm_actuator_handles,
            arm_joint_adrs,
            gripper_joint_names: gripper_joints,
            gripper_actuator_names: gripper_actuators,
            gripper_actuator_handles,
            gripper_joint_adrs,
            gripper_open,
            gripper_close,
            gripper_ctrl_open,
            gripper_ctrl_close,
            ee_site_name,
            ee_site_id: None,
            target_body_name,
        }
    }

    /// Pre-resolve MuJoCo qpos/dof addresses and site ID for zero-alloc hot-path reads.
    pub fn with_mujoco_fast_indices(mut self, kernel: &MuJoCoKernel) -> Self {
        self.arm_joint_adrs = self
            .arm_joint_names
            .iter()
            .map(|n| kernel.resolve_joint_qpos_dof(n))
            .collect();
        self.gripper_joint_adrs = self
            .gripper_joint_names
            .iter()
            .map(|n| kernel.resolve_joint_qpos_dof(n))
            .collect();
        self.ee_site_id = kernel.resolve_site_id(&self.ee_site_name);
        self
    }

    /// Zero-alloc hot-path proprioception read directly from MuJoCo buffers.
    pub fn read_proprio_fast_into(
        &self,
        kernel: &MuJoCoKernel,
        qpos: &mut [f64],
        qvel: &mut [f64],
        qfrc: &mut [f64],
    ) -> ([f64; 7], f64) {
        qpos.fill(0.0);
        qvel.fill(0.0);
        qfrc.fill(0.0);
        for (i, adr) in self.arm_joint_adrs.iter().enumerate() {
            if i >= qpos.len() {
                break;
            }
            if let Some((qadr, dadr)) = *adr {
                if let Some((q, v, f)) = kernel.read_joint_fast(qadr, dadr) {
                    qpos[i] = q;
                    qvel[i] = v;
                    qfrc[i] = f;
                }
            }
        }
        let ee_pose = self
            .ee_site_id
            .and_then(|sid| kernel.read_site_pose_fast(sid))
            .unwrap_or([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);

        let span = (self.gripper_open - self.gripper_close).abs().max(1e-6);
        let mut grip_sum = 0.0;
        let mut grip_cnt = 0usize;
        for adr in &self.gripper_joint_adrs {
            if let Some((qadr, dadr)) = *adr {
                if let Some((q, _, _)) = kernel.read_joint_fast(qadr, dadr) {
                    grip_sum += ((q - self.gripper_close) / span).clamp(0.0, 1.0);
                    grip_cnt += 1;
                }
            }
        }
        let gripper = if grip_cnt > 0 {
            grip_sum / (grip_cnt as f64)
        } else {
            1.0
        };
        (ee_pose, gripper)
    }

    /// Read `(qpos[obs_dof], qvel[obs_dof], qfrc[obs_dof], ee_pose[7], gripper_0_to_1)` from kernel.
    pub fn read_proprio(
        &self,
        kernel: &dyn SimKernel,
        obs_dof: usize,
    ) -> (Vec<f64>, Vec<f64>, Vec<f64>, [f64; 7], f64) {
        let jstates = kernel.joint_states();
        let mut qpos = vec![0.0; obs_dof];
        let mut qvel = vec![0.0; obs_dof];
        let mut qfrc = vec![0.0; obs_dof];

        for (i, jname) in self.arm_joint_names.iter().enumerate() {
            if i >= obs_dof {
                break;
            }
            if let Some(js) = jstates.iter().find(|j| j.name == *jname) {
                qpos[i] = js.qpos;
                qvel[i] = js.qvel;
                qfrc[i] = js.qfrc_actuator;
            }
        }

        let ee_pose = if let Some(site) = kernel.site_state(&self.ee_site_name) {
            [
                site.pos[0],
                site.pos[1],
                site.pos[2],
                site.quat[0],
                site.quat[1],
                site.quat[2],
                site.quat[3],
            ]
        } else {
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        };

        let mut grip_sum = 0.0;
        let mut grip_cnt = 0usize;
        for gj in &self.gripper_joint_names {
            if let Some(js) = jstates.iter().find(|j| j.name == *gj) {
                let span = (self.gripper_open - self.gripper_close).abs().max(1e-6);
                let norm = ((js.qpos - self.gripper_close) / span).clamp(0.0, 1.0);
                grip_sum += norm;
                grip_cnt += 1;
            }
        }
        let gripper = if grip_cnt > 0 {
            grip_sum / (grip_cnt as f64)
        } else {
            1.0
        };

        (qpos, qvel, qfrc, ee_pose, gripper)
    }

    /// Build `TimelineStore` `InterventionEvent`s for one control step's action & optional wrench.
    #[allow(clippy::too_many_arguments)]
    pub fn build_timeline_events(
        &self,
        sim_step: u64,
        actor: ActorKind,
        q_target: &[f64],
        gripper_target: f64,
        human_drag_entity: Option<&str>,
        human_drag_force: Option<[f64; 3]>,
        control_period_steps: u64,
    ) -> Vec<InterventionEvent> {
        let mut out = Vec::with_capacity(
            self.arm_actuator_names.len() + self.gripper_actuator_names.len() + 1,
        );
        for (i, aname) in self.arm_actuator_names.iter().enumerate() {
            if let Some(&val) = q_target.get(i) {
                if val.is_finite() {
                    out.push(InterventionEvent {
                        event_id: 0,
                        step: sim_step,
                        actor,
                        kind: InterventionKind::ActionCmd,
                        entity: Some(self.robot_name.clone()),
                        payload: InterventionPayload::SetControl {
                            actuator: aname.clone(),
                            value: val,
                        },
                    });
                }
            }
        }
        let grip_clamped = if gripper_target.is_finite() {
            gripper_target.clamp(0.0, 1.0)
        } else {
            1.0
        };
        let grip_pos = self.gripper_ctrl_close
            + grip_clamped * (self.gripper_ctrl_open - self.gripper_ctrl_close);
        for aname in &self.gripper_actuator_names {
            out.push(InterventionEvent {
                event_id: 0,
                step: sim_step,
                actor,
                kind: InterventionKind::ActionCmd,
                entity: Some(self.robot_name.clone()),
                payload: InterventionPayload::SetControl {
                    actuator: aname.clone(),
                    value: grip_pos,
                },
            });
        }
        if let (Some(ent), Some(force)) = (human_drag_entity, human_drag_force) {
            out.push(InterventionEvent {
                event_id: 0,
                step: sim_step,
                actor: ActorKind::HumanViewport,
                kind: InterventionKind::ApplyImpulse,
                entity: Some(ent.to_string()),
                payload: InterventionPayload::ApplyWrench {
                    force,
                    torque: [0.0; 3],
                    duration_steps: control_period_steps.max(1),
                },
            });
        }
        out
    }

    /// Directly apply `(q_target, gripper_target)` controls to a live kernel (zero-alloc hot path).
    pub fn apply_controls_direct(
        &self,
        kernel: &mut dyn SimKernel,
        q_target: &[f64],
        gripper_target: f64,
    ) {
        for (i, handle) in self.arm_actuator_handles.iter().enumerate() {
            if let (Some(ah), Some(&val)) = (*handle, q_target.get(i)) {
                if val.is_finite() {
                    let _ = kernel.apply_perturbation(&Perturbation::SetControl {
                        actuator: ah,
                        value: val,
                    });
                }
            }
        }
        let grip_clamped = if gripper_target.is_finite() {
            gripper_target.clamp(0.0, 1.0)
        } else {
            1.0
        };
        let grip_pos = self.gripper_ctrl_close
            + grip_clamped * (self.gripper_ctrl_open - self.gripper_ctrl_close);
        for handle in &self.gripper_actuator_handles {
            if let Some(ah) = *handle {
                let _ = kernel.apply_perturbation(&Perturbation::SetControl {
                    actuator: ah,
                    value: grip_pos,
                });
            }
        }
    }
}

/// Compute canonical `trajectory_sha256` over a slice of `StepDigest`s (matches `verify_rollout_replay.py`).
pub fn compute_trajectory_sha256(step_digests: &[StepDigest]) -> String {
    let mut h = Sha256::new();
    // Exact canonical JSON matching Python `json.dumps(step_digests, sort_keys=True, separators=(",", ":"))`
    h.update(b"[");
    for (i, d) in step_digests.iter().enumerate() {
        if i > 0 {
            h.update(b",");
        }
        let entry = format!(
            "{{\"control_state\":{},\"sim_step\":{},\"state_sha256\":{}}}",
            serde_json::to_string(&d.control_state).unwrap_or_else(|_| "\"\"".into()),
            d.sim_step,
            serde_json::to_string(&d.state_sha256).unwrap_or_else(|_| "\"\"".into()),
        );
        h.update(entry.as_bytes());
    }
    h.update(b"]");
    hex::encode(h.finalize())
}

/// Record a deterministic closed-loop Scenario C rollout driven by an external VLA HTTP server
/// (or built-in scripted PD controller when `vla_url` is `None`), optionally exercising a
/// quantized human perturbation + takeover + 200ms handoff blending schedule.
#[allow(clippy::too_many_arguments)]
pub fn record_rollout(
    dsl_source: &str,
    scene: &SceneSpec,
    vla_url: Option<&str>,
    control_steps: u64,
    seed: u64,
    chunk_size: usize,
    simulate_human_handoff: bool,
) -> Result<RolloutLog, RolloutError> {
    let mut kernel =
        MuJoCoKernel::from_scene(scene).map_err(|e| RolloutError::Kernel(e.to_string()))?;
    let prov = kernel.provenance();
    let dt_s = scene.world.dt_s;
    let control_period_steps = scene
        .world
        .control_rate_hz
        .map(|hz| ((1.0 / hz) / dt_s).round().max(1.0) as u64)
        .unwrap_or(10);

    let mut store = TimelineStore::new(64, 100);
    let root = store.register_root(dsl_source, scene.clone(), &prov);
    store
        .init_branch("main", root, seed, &mut kernel)
        .map_err(|e| RolloutError::Timeline(e.to_string()))?;

    let act_map = RobotActuatorMap::from_scene_and_kernel(scene, &kernel);
    let dof = act_map.arm_joint_names.len().max(6);

    let mut vla_queue = match vla_url {
        Some(url) => {
            let client =
                VlaHttpClient::new(url, 5000).map_err(|e| RolloutError::Vla(e.to_string()))?;
            Some(ActionChunkQueue::new(
                client,
                chunk_size,
                "pick up the ceramic mug and place it in the target zone",
            ))
        }
        None => None,
    };

    let mut events = Vec::with_capacity(control_steps as usize);
    let mut step_digests = Vec::with_capacity(control_steps as usize);
    let mut handoff_start_qpos: Option<Vec<f64>> = None;
    let handoff_steps_total: u64 = 10; // 200ms at 50Hz
    let mut sim_step: u64 = 0;

    for c_step in 0..control_steps {
        let sim_step_before = sim_step;
        let (qpos, qvel, _qfrc, ee_pose, gripper) = act_map.read_proprio(&kernel, dof);
        let target_pos = act_map
            .target_body_name
            .as_deref()
            .and_then(|n| kernel.body_state(n))
            .map(|b| b.pos);

        let (state_str, human_drag_ent, human_drag_force) = if simulate_human_handoff {
            if (35..45).contains(&c_step) {
                (
                    "POLICY_UNDER_PERTURBATION",
                    act_map.target_body_name.clone(),
                    Some([0.35, 0.20, 0.0]),
                )
            } else if (55..65).contains(&c_step) {
                ("HUMAN_TAKEOVER", None, None)
            } else if (65..(65 + handoff_steps_total)).contains(&c_step) {
                ("HANDOFF_BLENDING", None, None)
            } else {
                ("POLICY_AUTONOMOUS", None, None)
            }
        } else {
            ("POLICY_AUTONOMOUS", None, None)
        };

        let (actor_label, actor_kind, q_cmd, grip_cmd) = if state_str == "HUMAN_TAKEOVER" {
            if let Some(ref mut q) = vla_queue {
                if c_step == 55 {
                    q.invalidate_and_reset(true)
                        .map_err(|e| RolloutError::Vla(e.to_string()))?;
                }
            }
            handoff_start_qpos = Some(qpos.clone());
            let mut q_teleop = qpos.clone();
            if q_teleop.len() >= 4 {
                q_teleop[0] = 0.05;
                q_teleop[1] = 0.50;
                q_teleop[2] = 1.20;
                q_teleop[3] = 1.40;
            }
            ("human:teleop", ActorKind::HumanTeleop, q_teleop, 0.25)
        } else {
            let (q_policy, grip_policy) = if let Some(ref mut q) = vla_queue {
                q.next_action(
                    c_step, state_str, &qpos, &qvel, ee_pose, gripper, target_pos, None,
                )
                .map_err(|e| RolloutError::Vla(e.to_string()))?
            } else {
                scripted_grasp_policy(c_step, &qpos)
            };

            let q_trimmed: Vec<f64> = (0..dof)
                .map(|i| q_policy.get(i).copied().unwrap_or(0.0))
                .collect();

            if state_str == "HANDOFF_BLENDING" {
                if let Some(ref start_q) = handoff_start_qpos {
                    let t = ((c_step - 65 + 1) as f64 / handoff_steps_total as f64).clamp(0.0, 1.0);
                    let (blended, blended_grip) = blend_handoff_action(
                        start_q,
                        0.25,
                        &q_trimmed,
                        grip_policy,
                        t,
                        HandoffBlendCurve::Smoothstep,
                    );
                    (
                        "arbiter:handoff_blend",
                        ActorKind::Policy,
                        blended,
                        blended_grip,
                    )
                } else {
                    ("policy:vla", ActorKind::Policy, q_trimmed, grip_policy)
                }
            } else {
                let lbl = if vla_queue.is_some() {
                    "policy:vla"
                } else {
                    "policy:scripted"
                };
                (lbl, ActorKind::Policy, q_trimmed, grip_policy)
            }
        };

        let tl_events = act_map.build_timeline_events(
            sim_step_before,
            actor_kind,
            &q_cmd,
            grip_cmd,
            human_drag_ent.as_deref(),
            human_drag_force,
            control_period_steps,
        );
        store
            .advance_branch("main", control_period_steps, tl_events, &mut kernel)
            .map_err(|e| RolloutError::Timeline(e.to_string()))?;
        sim_step += control_period_steps;

        let state_sha256 = hex::encode(
            kernel
                .capture_state()
                .map_err(|e| RolloutError::Kernel(e.to_string()))?
                .sha256(),
        );
        events.push(RolloutEvent {
            control_step: c_step,
            sim_step_before,
            actor: actor_label.to_string(),
            control_state: state_str.to_string(),
            is_human_intervention: matches!(state_str, "HUMAN_TAKEOVER" | "HANDOFF_BLENDING"),
            q_target: q_cmd,
            gripper_target: grip_cmd,
            human_drag_entity: human_drag_ent,
            human_drag_force,
            human_spring_target_pos: None,
            human_spring_kp: None,
            human_spring_kd: None,
            human_spring_max_force_n: None,
        });
        step_digests.push(StepDigest {
            sim_step,
            control_state: state_str.to_string(),
            state_sha256,
        });
    }

    let trajectory_sha256 = compute_trajectory_sha256(&step_digests);
    let (vla_calls, reset_events) = vla_queue
        .map(|q| (q.vla_calls, q.reset_count))
        .unwrap_or((0, 0));

    Ok(RolloutLog {
        schema_version: 1,
        seed,
        dt_s,
        control_period_steps,
        control_steps,
        vla_calls,
        reset_action_chunk_events: reset_events,
        events,
        step_digests,
        trajectory_sha256,
    })
}

/// Replay a recorded `RolloutLog` completely offline with NO external policy running,
/// returning bit-exact per-step `state_sha256` digests and optionally re-rendering any camera view.
pub fn replay_rollout_detached(
    dsl_source: &str,
    scene: &SceneSpec,
    log: &RolloutLog,
    render_camera: Option<&str>,
) -> Result<DetachedReplayOutput, RolloutError> {
    let mut kernel =
        MuJoCoKernel::from_scene(scene).map_err(|e| RolloutError::Kernel(e.to_string()))?;
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(64, 100);
    let root = store.register_root(dsl_source, scene.clone(), &prov);
    store
        .init_branch("main", root, log.seed, &mut kernel)
        .map_err(|e| RolloutError::Timeline(e.to_string()))?;

    let act_map = RobotActuatorMap::from_scene_and_kernel(scene, &kernel);
    let mut step_digests = Vec::with_capacity(log.events.len());
    let mut sim_step: u64 = 0;

    for ev in &log.events {
        let actor = if ev.actor.starts_with("human") {
            ActorKind::HumanTeleop
        } else {
            ActorKind::Policy
        };
        let mut tl_events = act_map.build_timeline_events(
            ev.sim_step_before,
            actor,
            &ev.q_target,
            ev.gripper_target,
            if ev.human_spring_target_pos.is_some() {
                None
            } else {
                ev.human_drag_entity.as_deref()
            },
            if ev.human_spring_target_pos.is_some() {
                None
            } else {
                ev.human_drag_force
            },
            log.control_period_steps,
        );
        if let (Some(ent), Some(target_pos)) =
            (ev.human_drag_entity.as_deref(), ev.human_spring_target_pos)
        {
            tl_events.push(InterventionEvent {
                event_id: 0,
                step: ev.sim_step_before,
                actor: ActorKind::HumanViewport,
                kind: InterventionKind::DragForce,
                entity: Some(ent.to_string()),
                payload: InterventionPayload::DragForce {
                    target_pos,
                    kp: ev
                        .human_spring_kp
                        .unwrap_or(actua_kernel::DEFAULT_SPRING_KP),
                    kd: ev
                        .human_spring_kd
                        .unwrap_or(actua_kernel::DEFAULT_SPRING_KD),
                    max_force_n: ev
                        .human_spring_max_force_n
                        .unwrap_or(actua_kernel::DEFAULT_SPRING_MAX_FORCE_N),
                    duration_steps: log.control_period_steps.max(1),
                },
            });
        }
        store
            .advance_branch("main", log.control_period_steps, tl_events, &mut kernel)
            .map_err(|e| RolloutError::Timeline(e.to_string()))?;
        sim_step += log.control_period_steps;

        let state_sha256 = hex::encode(
            kernel
                .capture_state()
                .map_err(|e| RolloutError::Kernel(e.to_string()))?
                .sha256(),
        );
        step_digests.push(StepDigest {
            sim_step,
            control_state: ev.control_state.clone(),
            state_sha256,
        });
    }

    let trajectory_sha256 = compute_trajectory_sha256(&step_digests);
    let final_sim_step = sim_step;
    let final_state_sha256 = hex::encode(
        kernel
            .capture_state()
            .map_err(|e| RolloutError::Kernel(e.to_string()))?
            .sha256(),
    );

    let rendered_frame = if let Some(cam_name) = render_camera {
        let snap = kernel.render_snapshot();
        let mut renderer = RgbdRenderer::new();
        let cam = snap
            .cameras
            .iter()
            .find(|c| c.name == cam_name)
            .map(RgbdCamera::from_extrinsics)
            .unwrap_or_else(|| {
                // Allow custom viewpoint re-rendering (e.g. "overview" / arbitrary camera name)
                RgbdCamera {
                    name: cam_name.to_string(),
                    width: 224,
                    height: 224,
                    fovy_deg: 55.0,
                    near: 0.05,
                    far: 3.0,
                    pos: [0.55, 0.45, 1.25],
                    quat: [0.75, 0.35, -0.25, -0.50],
                    convention: actua_render::CameraConvention::OpenGlMuJoCo,
                    render_seg: true,
                }
            });
        Some(renderer.render_rgbd(&snap, &cam))
    } else {
        None
    };

    Ok(DetachedReplayOutput {
        step_digests,
        trajectory_sha256,
        final_sim_step,
        final_state_sha256,
        rendered_frame,
    })
}

pub fn save_rollout_log(log: &RolloutLog, path: &Path) -> Result<(), RolloutError> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    let text = serde_json::to_string_pretty(log)?;
    std::fs::write(path, text)?;
    Ok(())
}

pub fn load_rollout_log(path: &Path) -> Result<RolloutLog, RolloutError> {
    let text = std::fs::read_to_string(path)?;
    Ok(serde_json::from_str(&text)?)
}

fn scripted_grasp_policy(c_step: u64, current_qpos: &[f64]) -> (Vec<f64>, f64) {
    let mut q = vec![0.0; current_qpos.len().max(6)];
    let home = [0.0, 0.45, 1.25, 1.44, 0.0, 0.0];
    let pre_grasp = [-0.10, 0.62, 1.18, 1.34, 0.0, 0.0];
    let grasp = [-0.10, 0.78, 1.22, 1.14, 0.0, 0.0];
    let lift = [-0.10, 0.48, 1.05, 1.55, 0.0, 0.0];
    let place = [0.38, 0.55, 1.12, 1.45, 0.0, 0.0];

    let (target, grip) = if c_step < 25 {
        let a = (c_step as f64) / 25.0;
        (lerp6(home, pre_grasp, a), 1.0)
    } else if c_step < 50 {
        let a = ((c_step - 25) as f64) / 25.0;
        (lerp6(pre_grasp, grasp, a), 1.0)
    } else if c_step < 70 {
        let a = ((c_step - 50) as f64) / 20.0;
        (grasp, (1.0 - a).clamp(0.0, 1.0))
    } else if c_step < 95 {
        let a = ((c_step - 70) as f64) / 25.0;
        (lerp6(grasp, lift, a), 0.0)
    } else {
        let a = ((c_step - 95) as f64 / 25.0).clamp(0.0, 1.0);
        (lerp6(lift, place, a), 0.0)
    };
    let n = 6.min(q.len());
    q[..n].copy_from_slice(&target[..n]);
    (q, grip)
}

fn lerp6(a: [f64; 6], b: [f64; 6], alpha: f64) -> [f64; 6] {
    let t = alpha.clamp(0.0, 1.0);
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
        a[4] + (b[4] - a[4]) * t,
        a[5] + (b[5] - a[5]) * t,
    ]
}
