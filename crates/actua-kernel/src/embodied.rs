// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Shared embodied robotics telemetry computation (PRD §3.2 `observe` & Studio WS 0.2.0).

use crate::kernel::SimKernel;
use crate::types::SceneSpec;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Per-joint telemetry sample (aligned 1:1 with Studio WS 0.2.0 `JointTelemetrySample`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EmbodiedJointSample {
    pub name: String,
    pub pos_rad: f64,
    pub vel_rad_s: f64,
    pub torque_nm: f64,
    pub torque_limit_nm: f64,
    pub limit_min_rad: f64,
    pub limit_max_rad: f64,
}

/// Aggregated embodied manipulation metrics for `observe` and Studio `joint_telemetry_frame`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EmbodiedMetrics {
    pub has_robot: bool,
    pub robot_name: Option<String>,
    pub grasp_slip_detected: bool,
    pub max_slip_mm: f64,
    pub ee_pos_err_m: f64,
    pub ee_rot_err_rad: f64,
    pub torque_saturation_pct: f64,
    pub saturated_joints: Vec<String>,
    pub stage_progress: f64,
    pub stages: BTreeMap<String, bool>,
    pub joints: Vec<EmbodiedJointSample>,
}

/// Compute live embodied manipulation metrics from a `SceneSpec`, `SimKernel`, and current goals.
pub fn compute_embodied_metrics(
    scene: &SceneSpec,
    kernel: &dyn SimKernel,
    goals: &BTreeMap<String, bool>,
) -> EmbodiedMetrics {
    let Some(robot_ent) = scene.entities.iter().find(|e| e.robot.is_some()) else {
        return EmbodiedMetrics::default();
    };
    let robot_name = robot_ent.name.clone();
    let robot_spec = robot_ent.robot.as_ref().unwrap();
    let ee_site_name = format!(
        "{}.{}",
        robot_name,
        robot_spec.ee_site.as_deref().unwrap_or("ee")
    );

    let jstates = kernel.joint_states();
    let astates = kernel.actuator_states();
    let contacts = kernel.contacts();

    // 1. Per-joint telemetry + torque saturation ratio
    let mut joints = Vec::new();
    let mut max_sat_ratio = 0.0f64;
    let mut saturated_joints = Vec::new();

    for js in &jstates {
        if !matches!(
            js.kind,
            crate::types::JointKind::Hinge | crate::types::JointKind::Slide
        ) {
            continue;
        }
        let act = astates
            .iter()
            .find(|a| a.joint == js.name || a.name.ends_with(&js.name));
        let torque_nm = act
            .map(|a| a.force)
            .filter(|v| v.is_finite())
            .unwrap_or(js.qfrc_actuator);
        let torque_limit_nm = act
            .and_then(|a| {
                if a.force_limited {
                    let lim = a.force_range[0].abs().max(a.force_range[1].abs());
                    if lim.is_finite() && lim > 1e-6 {
                        Some(lim)
                    } else {
                        None
                    }
                } else {
                    None
                }
            })
            .unwrap_or(25.0);

        let (limit_min_rad, limit_max_rad) = if js.limited && js.range[1] > js.range[0] {
            (js.range[0], js.range[1])
        } else {
            (-std::f64::consts::PI, std::f64::consts::PI)
        };

        let ratio = (torque_nm.abs() / torque_limit_nm).clamp(0.0, 1.5);
        if ratio > max_sat_ratio {
            max_sat_ratio = ratio;
        }
        if ratio >= 0.95 {
            saturated_joints.push(js.name.clone());
        }

        let short_name = js
            .name
            .strip_prefix(&format!("{robot_name}."))
            .unwrap_or(&js.name);
        // Studio protocol enforces name.len() <= 64 and joints.len() <= 128
        if joints.len() < 128 {
            let trimmed: String = short_name.chars().take(64).collect();
            joints.push(EmbodiedJointSample {
                name: if trimmed.is_empty() {
                    "joint".to_string()
                } else {
                    trimmed
                },
                pos_rad: if js.qpos.is_finite() { js.qpos } else { 0.0 },
                vel_rad_s: if js.qvel.is_finite() { js.qvel } else { 0.0 },
                torque_nm: if torque_nm.is_finite() {
                    torque_nm
                } else {
                    0.0
                },
                torque_limit_nm,
                limit_min_rad,
                limit_max_rad,
            });
        }
    }

    // 2. End-effector tracking error relative to primary manipulable object (e.g. `cup`)
    let target_body = scene
        .entities
        .iter()
        .find(|e| {
            !e.is_static && e.robot.is_none() && e.camera.is_none() && e.primitive.is_physical()
        })
        .map(|e| e.name.as_str());

    let (ee_pos_err_m, ee_rot_err_rad) = if let Some(ee) = kernel.site_state(&ee_site_name) {
        let ee_pos = DVec3::from_array(ee.pos);
        let pos_err = target_body
            .and_then(|tb| kernel.body_state(tb))
            .map(|b| ee_pos.distance(DVec3::from_array(b.pos)))
            .unwrap_or(0.0);
        // Reference downward grasp orientation: local +Z pointing -Z world -> quat [0, 1, 0, 0] (w,x,y,z)
        let ee_q = DQuat::from_xyzw(ee.quat[1], ee.quat[2], ee.quat[3], ee.quat[0]).normalize();
        let ref_q = DQuat::from_xyzw(1.0, 0.0, 0.0, 0.0);
        let dot = ee_q.dot(ref_q).abs().clamp(0.0, 1.0);
        let rot_err = 2.0 * dot.acos();
        (pos_err.max(0.0), rot_err.max(0.0))
    } else {
        (0.0, 0.0)
    };

    // 3. Grasp slip detection: inspect contacts between gripper pads and manipulable target object
    let pad_names: Vec<String> = robot_spec
        .gripper
        .as_ref()
        .map(|g| g.pads.iter().map(|p| format!("{robot_name}.{p}")).collect())
        .unwrap_or_default();
    let mut grasp_slip_detected = false;
    let mut max_slip_mm = 0.0f64;

    if let Some(tb) = target_body {
        let obj_state = kernel.body_state(tb);
        for c in &contacts {
            let is_gripper_obj = (c.body_a == tb
                && (pad_names.iter().any(|p| p == &c.body_b)
                    || c.body_b.contains("gripper")
                    || c.body_b.contains("finger")))
                || (c.body_b == tb
                    && (pad_names.iter().any(|p| p == &c.body_a)
                        || c.body_a.contains("gripper")
                        || c.body_a.contains("finger")));
            if !is_gripper_obj {
                continue;
            }
            let pad_name = if c.body_a == tb { &c.body_b } else { &c.body_a };
            let pad_vel = kernel
                .body_state(pad_name)
                .map(|b| DVec3::from_array(b.lin_vel))
                .unwrap_or(DVec3::ZERO);
            let obj_vel = obj_state
                .as_ref()
                .map(|b| DVec3::from_array(b.lin_vel))
                .unwrap_or(DVec3::ZERO);
            let rel_vel = obj_vel - pad_vel;
            let normal = DVec3::from_array(c.normal).normalize_or_zero();
            let tang_vel = rel_vel - normal * rel_vel.dot(normal);
            let slip_mm = tang_vel.length() * kernel.dt() * 1000.0;
            if slip_mm > max_slip_mm {
                max_slip_mm = slip_mm;
            }
            // Coulomb cone saturation or measurable tangential slip during grasp contact
            let mu_est = 0.65;
            if (c.normal_force_n > 0.1 && c.tangent_force_n > c.normal_force_n * mu_est * 0.92)
                || tang_vel.length() > 0.02
            {
                grasp_slip_detected = true;
            }
        }
    }

    // 4. Staged task progress (`0.0..=1.0`)
    let stages = goals.clone();
    let stage_progress = if !stages.is_empty() {
        let met_count = stages.values().filter(|&&v| v).count();
        let base = (met_count as f64) / (stages.len() as f64);
        // Smooth proximity credit inside the first stage (never exceeding next stage boundary)
        let prox = if met_count == 0 && ee_pos_err_m.is_finite() {
            (1.0 - (ee_pos_err_m / 0.5).clamp(0.0, 1.0)) * (0.25 / stages.len() as f64)
        } else {
            0.0
        };
        (base + prox).clamp(0.0, 1.0)
    } else {
        0.0
    };

    EmbodiedMetrics {
        has_robot: true,
        robot_name: Some(robot_name),
        grasp_slip_detected,
        max_slip_mm,
        ee_pos_err_m,
        ee_rot_err_rad,
        torque_saturation_pct: (max_sat_ratio * 100.0).clamp(0.0, 100.0),
        saturated_joints,
        stage_progress,
        stages,
        joints,
    }
}
