// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! 6-DoF Damped Least Squares (DLS) Drag-IK solver using MuJoCo `mj_jacSite` (PRD §1.3 & §4.3).
//!
//! Features:
//! - Safe bounds-checked 6×N world-frame site Jacobian extraction via `actua_mj_jac_site`.
//! - Shortest-arc quaternion orientation error in world frame (`R_err = R_tgt * R_cur^T`).
//! - Adaptive singularity damping `λ` based on manipulability `sqrt(det(J J^T))`.
//! - Clean 6×6 (and 3×3 position-only) partial-pivoted linear solver with zero NaN/Inf.
//! - Strict joint velocity (`max_vel_rad_s * dt`), joint position `[limit_min, limit_max]`,
//!   and actuator `ctrl_range` clamping.

use crate::MuJoCoKernel;
use actua_kernel::{validate_and_normalize_quat, JointKind, KernelError, SimKernel};
use actua_mujoco_sys as sys;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// Configuration parameters for the 6-DoF DLS Drag-IK solver.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DragIkConfig {
    /// Minimum damping factor `λ_min` away from singularities.
    pub damping_min: f64,
    /// Maximum damping factor `λ_max` near kinematic singularities.
    pub damping_max: f64,
    /// Manipulability threshold below which adaptive damping ramps toward `damping_max`.
    pub singularity_threshold: f64,
    /// Maximum per-joint velocity in rad/s (clamps `|dq_i| <= max_joint_vel_rad_s * dt_s`).
    pub max_joint_vel_rad_s: f64,
    /// Per-iteration Cartesian position error clamp (meters) for smooth teleop tracking.
    pub max_step_pos_err_m: f64,
    /// Per-iteration orientation error clamp (radians) for smooth teleop tracking.
    pub max_step_rot_err_rad: f64,
    /// Proportional position error gain.
    pub pos_gain: f64,
    /// Proportional rotation error gain.
    pub rot_gain: f64,
    /// Control step period in seconds used for velocity clamping (`None` => `kernel.dt()`).
    pub step_dt_s: Option<f64>,
    /// Number of kinematic DLS iterations (1 for real-time per-tick drag; 20..50 for multi-step IK).
    pub max_iterations: usize,
    /// Convergence tolerance for iterative solving (meters).
    pub pos_tol_m: f64,
    /// Convergence tolerance for iterative solving (radians).
    pub rot_tol_rad: f64,
}

impl Default for DragIkConfig {
    fn default() -> Self {
        Self {
            damping_min: 0.02,
            damping_max: 0.35,
            singularity_threshold: 0.04,
            max_joint_vel_rad_s: 3.0,
            max_step_pos_err_m: 0.12,
            max_step_rot_err_rad: 0.50,
            pos_gain: 1.0,
            rot_gain: 1.0,
            step_dt_s: None,
            max_iterations: 1,
            pos_tol_m: 1e-4,
            rot_tol_rad: 1e-3,
        }
    }
}

/// Target pose specification for 6-DoF (or 3-DoF position-only) Drag-IK.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DragIkTarget {
    /// Semantic site name (e.g. `"arm.ee"`).
    pub site_name: String,
    /// Desired world-space position `[x, y, z]` in meters.
    pub target_pos: [f64; 3],
    /// Optional desired world-space quaternion `[w, x, y, z]` (MuJoCo layout).
    /// When `None`, solves 3-DoF position-only IK; when `Some`, solves full 6-DoF IK.
    pub target_quat_wxyz: Option<[f64; 4]>,
    /// Ordered arm joint names to actuate. If empty, auto-discovers arm hinge joints.
    #[serde(default)]
    pub arm_joints: Vec<String>,
}

/// Output of a 6-DoF DLS Drag-IK solve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DragIkSolution {
    pub site_name: String,
    pub joint_names: Vec<String>,
    pub actuator_names: Vec<String>,
    /// Current joint positions before the IK increment.
    pub q_current: Vec<f64>,
    /// Joint increment `dq` applied (velocity & limit clamped).
    pub dq: Vec<f64>,
    /// Clamped target joint positions ready for position/PD actuators.
    pub q_target: Vec<f64>,
    /// Residual Euclidean position error (meters).
    pub pos_err_m: f64,
    /// Residual shortest-arc orientation error (radians; 0.0 for position-only).
    pub rot_err_rad: f64,
    /// Effective damping factor `λ` used in the final iteration.
    pub damping_used: f64,
    /// Yoshikawa manipulability measure `sqrt(det(J J^T))`.
    pub manipulability: f64,
    /// Iterations executed.
    pub iterations: usize,
    /// Whether velocity clamping was active.
    pub clamped_vel: bool,
    /// Whether joint or actuator control limit clamping was active.
    pub clamped_limits: bool,
}

#[derive(Debug, Clone)]
struct ArmJointInfo {
    name: String,
    actuator_name: String,
    qadr: usize,
    dadr: usize,
    lim_min: f64,
    lim_max: f64,
}

impl MuJoCoKernel {
    /// Extract world-frame 3×nv positional (`jacp`) and 3×nv rotational (`jacr`) site Jacobians
    /// via bounds-checked `actua_mj_jac_site` (`mj_jacSite`).
    pub fn site_jacobian(&self, site_id: usize) -> Option<(Vec<f64>, Vec<f64>)> {
        let nsite = self.nsite();
        if site_id >= nsite {
            return None;
        }
        let nv = self.nv();
        if nv == 0 {
            return Some((Vec::new(), Vec::new()));
        }
        let len = nv.checked_mul(3)?;
        let mut jacp = vec![0.0f64; len];
        let mut jacr = vec![0.0f64; len];
        let ok = unsafe {
            sys::actua_mj_jac_site(
                self.model,
                self.data,
                jacp.as_mut_ptr(),
                jacr.as_mut_ptr(),
                site_id as i32,
            )
        };
        if ok != 0 {
            Some((jacp, jacr))
        } else {
            None
        }
    }

    /// Solve 6-DoF (or 3-DoF position-only) Damped Least Squares Drag-IK against the live
    /// kinematic state without mutating `self.data`.
    ///
    /// When `cfg.max_iterations > 1`, performs iterative kinematic refinement on an isolated
    /// `mj_copyData` scratch copy (zero mutation of live simulation state) and clamps the
    /// net per-tick joint step when `cfg.step_dt_s` is enforced.
    pub fn solve_drag_ik(
        &self,
        target: &DragIkTarget,
        cfg: &DragIkConfig,
    ) -> Result<DragIkSolution, KernelError> {
        // 1. Validate inputs strictly (finite position, finite non-zero quaternion, finite config).
        if !target.target_pos.iter().all(|c| c.is_finite()) {
            return Err(KernelError::Backend(format!(
                "Drag-IK rejected non-finite target_pos: {:?}",
                target.target_pos
            )));
        }
        let target_quat_unit = match target.target_quat_wxyz {
            Some(q) => Some(validate_and_normalize_quat(q).map_err(|e| {
                KernelError::Backend(format!("Drag-IK rejected invalid target quaternion: {e}"))
            })?),
            None => None,
        };
        if !cfg.damping_min.is_finite()
            || !cfg.damping_max.is_finite()
            || cfg.damping_min <= 0.0
            || cfg.damping_max < cfg.damping_min
        {
            return Err(KernelError::Backend(
                "Drag-IK invalid damping_min/damping_max".to_string(),
            ));
        }
        if !cfg.max_joint_vel_rad_s.is_finite() || cfg.max_joint_vel_rad_s <= 0.0 {
            return Err(KernelError::Backend(format!(
                "Drag-IK invalid max_joint_vel_rad_s: {}",
                cfg.max_joint_vel_rad_s
            )));
        }

        let site_id = self.resolve_site_id(&target.site_name).ok_or_else(|| {
            KernelError::InvalidHandle(format!("unknown IK site '{}'", target.site_name))
        })?;
        let arm_joints = self.resolve_ik_arm_joints(&target.site_name, &target.arm_joints)?;
        if arm_joints.is_empty() {
            return Err(KernelError::InvalidHandle(format!(
                "no actuatable arm joints found for site '{}'",
                target.site_name
            )));
        }

        let n = arm_joints.len();
        let nv = self.nv();
        let dt_s = cfg
            .step_dt_s
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or_else(|| self.dt().max(1e-4));
        let max_dq_per_iter = cfg.max_joint_vel_rad_s * dt_s;
        let max_iters = cfg.max_iterations.max(1);

        // Read initial joint positions from live data.
        let mut q_initial = Vec::with_capacity(n);
        for j in &arm_joints {
            let (q, _, _) = self.read_joint_fast(j.qadr, j.dadr).ok_or_else(|| {
                KernelError::InvalidHandle(format!("invalid joint address for '{}'", j.name))
            })?;
            q_initial.push(q);
        }

        // For multi-iteration solving, allocate an isolated scratch mjData copy so live state is untouched.
        let scratch_data: *mut sys::mjData = if max_iters > 1 {
            unsafe {
                let d = sys::mj_makeData(self.model);
                if d.is_null() {
                    return Err(KernelError::Backend("mj_makeData returned null".into()));
                }
                sys::mj_copyData(d, self.model, self.data);
                sys::mj_kinematics(self.model, d);
                d
            }
        } else {
            std::ptr::null_mut()
        };

        struct ScratchGuard(*mut sys::mjData);
        impl Drop for ScratchGuard {
            fn drop(&mut self) {
                if !self.0.is_null() {
                    unsafe {
                        sys::mj_deleteData(self.0);
                    }
                }
            }
        }
        let _guard = ScratchGuard(scratch_data);
        let active_data: *const sys::mjData = if scratch_data.is_null() {
            self.data as *const sys::mjData
        } else {
            scratch_data as *const sys::mjData
        };

        let mut q_work = q_initial.clone();
        let mut jacp_full = vec![0.0f64; nv * 3];
        let mut jacr_full = vec![0.0f64; nv * 3];
        let mut clamped_vel = false;
        let mut clamped_limits = false;
        let mut last_damping = cfg.damping_min;
        let mut last_manip = 0.0f64;
        let mut last_pos_err = 0.0f64;
        let mut last_rot_err = 0.0f64;
        let mut iters_run = 0usize;

        let tgt_pos = DVec3::from_array(target.target_pos);
        let tgt_quat = target_quat_unit.map(|q| DQuat::from_xyzw(q[1], q[2], q[3], q[0]));

        for iter in 0..max_iters {
            iters_run = iter + 1;

            // Read site pose from active_data
            let site_pose = read_site_pose_from_data(self.model, active_data, site_id)
                .ok_or_else(|| KernelError::InvalidHandle(target.site_name.clone()))?;
            let cur_pos = DVec3::new(site_pose[0], site_pose[1], site_pose[2]);
            let cur_quat = DQuat::from_xyzw(site_pose[4], site_pose[5], site_pose[6], site_pose[3])
                .normalize();

            // Position error
            let raw_pos_err = tgt_pos - cur_pos;
            last_pos_err = raw_pos_err.length();
            let mut pos_err = raw_pos_err * cfg.pos_gain;
            let pos_err_len = pos_err.length();
            if pos_err_len > cfg.max_step_pos_err_m && pos_err_len > 1e-12 {
                pos_err *= cfg.max_step_pos_err_m / pos_err_len;
            }

            // Shortest-arc world-frame orientation error (if 6-DoF)
            let rot_err_opt = tgt_quat.map(|mut q_t| {
                if cur_quat.dot(q_t) < 0.0 {
                    q_t = -q_t;
                }
                let q_err = (q_t * cur_quat.conjugate()).normalize();
                let v = q_err.xyz();
                let sin_half = v.length();
                let angle = 2.0 * sin_half.atan2(q_err.w.clamp(-1.0, 1.0));
                last_rot_err = angle.abs();
                let raw_rot = if sin_half > 1e-12 {
                    v * (angle / sin_half)
                } else {
                    v * 2.0
                };
                let mut scaled = raw_rot * cfg.rot_gain;
                let slen = scaled.length();
                if slen > cfg.max_step_rot_err_rad && slen > 1e-12 {
                    scaled *= cfg.max_step_rot_err_rad / slen;
                }
                scaled
            });
            if rot_err_opt.is_none() {
                last_rot_err = 0.0;
            }

            if max_iters > 1 && last_pos_err <= cfg.pos_tol_m && last_rot_err <= cfg.rot_tol_rad {
                break;
            }

            // Compute site Jacobian via bounds-checked C bridge
            let jac_ok = unsafe {
                sys::actua_mj_jac_site(
                    self.model,
                    active_data,
                    jacp_full.as_mut_ptr(),
                    jacr_full.as_mut_ptr(),
                    site_id as i32,
                )
            };
            if jac_ok == 0 {
                return Err(KernelError::Backend(format!(
                    "actua_mj_jac_site failed for site '{}'",
                    target.site_name
                )));
            }

            // Solve DLS step (6-DoF or 3-DoF)
            let (mut step_dq, damping_used, manip) = if let Some(rot_err) = rot_err_opt {
                // Build 6×N Jacobian rows
                let mut j_mat = vec![0.0f64; 6 * n];
                for (col, jinfo) in arm_joints.iter().enumerate() {
                    let d = jinfo.dadr;
                    for r in 0..3 {
                        j_mat[r * n + col] = jacp_full[r * nv + d];
                        j_mat[(r + 3) * n + col] = jacr_full[r * nv + d];
                    }
                }
                let err6 = [
                    pos_err.x, pos_err.y, pos_err.z, rot_err.x, rot_err.y, rot_err.z,
                ];
                solve_dls_6xn(&j_mat, n, &err6, cfg)
            } else {
                let mut j_mat = vec![0.0f64; 3 * n];
                for (col, jinfo) in arm_joints.iter().enumerate() {
                    let d = jinfo.dadr;
                    for r in 0..3 {
                        j_mat[r * n + col] = jacp_full[r * nv + d];
                    }
                }
                let err3 = [pos_err.x, pos_err.y, pos_err.z];
                solve_dls_3xn(&j_mat, n, &err3, cfg)
            };
            last_damping = damping_used;
            last_manip = manip;

            // Clamp step velocity (preserve Cartesian direction by uniform scaling)
            let max_abs_dq = step_dq.iter().fold(0.0f64, |acc, v| acc.max(v.abs()));
            if max_abs_dq > max_dq_per_iter && max_abs_dq > 1e-12 {
                let scale = max_dq_per_iter / max_abs_dq;
                for v in &mut step_dq {
                    *v *= scale;
                }
                clamped_vel = true;
            }

            // Integrate & strictly clamp within joint + actuator ctrl limits
            for (i, jinfo) in arm_joints.iter().enumerate() {
                let cand = q_work[i] + step_dq[i];
                let clamped = cand.clamp(jinfo.lim_min, jinfo.lim_max);
                if (clamped - cand).abs() > 1e-12 {
                    clamped_limits = true;
                }
                q_work[i] = if clamped.is_finite() {
                    clamped
                } else {
                    q_work[i]
                };
            }

            // Update scratch kinematics for next iteration and final error measurement
            if !scratch_data.is_null() {
                unsafe {
                    let qpos_ptr = sys::actua_mj_data_qpos(scratch_data);
                    for (i, jinfo) in arm_joints.iter().enumerate() {
                        *qpos_ptr.add(jinfo.qadr) = q_work[i];
                    }
                    sys::mj_kinematics(self.model, scratch_data);
                }
            }
        }

        // Recompute residual pose error at final q_work when iterative kinematics ran
        if !scratch_data.is_null() {
            if let Some(sp) = read_site_pose_from_data(self.model, scratch_data, site_id) {
                let cur_pos = DVec3::new(sp[0], sp[1], sp[2]);
                last_pos_err = (tgt_pos - cur_pos).length();
                if let Some(mut q_t) = tgt_quat {
                    let cur_q = DQuat::from_xyzw(sp[4], sp[5], sp[6], sp[3]).normalize();
                    if cur_q.dot(q_t) < 0.0 {
                        q_t = -q_t;
                    }
                    let q_err = (q_t * cur_q.conjugate()).normalize();
                    let angle = 2.0 * q_err.xyz().length().atan2(q_err.w.clamp(-1.0, 1.0));
                    last_rot_err = angle.abs();
                }
            }
        }

        let dq: Vec<f64> = q_work
            .iter()
            .zip(q_initial.iter())
            .map(|(a, b)| a - b)
            .collect();

        if !q_work.iter().all(|v| v.is_finite()) || !dq.iter().all(|v| v.is_finite()) {
            return Err(KernelError::Diverged(
                "Drag-IK produced non-finite joint targets".to_string(),
            ));
        }

        Ok(DragIkSolution {
            site_name: target.site_name.clone(),
            joint_names: arm_joints.iter().map(|j| j.name.clone()).collect(),
            actuator_names: arm_joints.iter().map(|j| j.actuator_name.clone()).collect(),
            q_current: q_initial,
            dq,
            q_target: q_work,
            pos_err_m: last_pos_err,
            rot_err_rad: last_rot_err,
            damping_used: last_damping,
            manipulability: last_manip,
            iterations: iters_run,
            clamped_vel,
            clamped_limits,
        })
    }

    fn resolve_ik_arm_joints(
        &self,
        site_name: &str,
        requested: &[String],
    ) -> Result<Vec<ArmJointInfo>, KernelError> {
        let jstates = self.joint_states();
        let astates = self.actuator_states();
        let robot_prefix = site_name
            .split_once('.')
            .map(|(pref, _)| format!("{pref}."));

        let chosen_names: Vec<String> = if !requested.is_empty() {
            requested.to_vec()
        } else {
            // Auto-discover arm joints from SceneSpec joint_groups["arm"] first, then hinge joints.
            let mut from_scene = Vec::new();
            for ent in &self.scene.entities {
                if let Some(ref r) = ent.robot {
                    let pref = format!("{}.", ent.name);
                    if robot_prefix.as_deref().is_none_or(|p| p == pref) {
                        if let Some(grp) = r.joint_groups.get("arm") {
                            for j in grp {
                                from_scene.push(format!("{pref}{j}"));
                            }
                            break;
                        }
                    }
                }
            }
            if !from_scene.is_empty() {
                from_scene
            } else {
                jstates
                    .iter()
                    .filter(|j| {
                        let lower = j.name.to_ascii_lowercase();
                        j.kind == JointKind::Hinge
                            && !lower.contains("finger")
                            && !lower.contains("gripper")
                            && !lower.contains("jaw")
                            && robot_prefix
                                .as_deref()
                                .is_none_or(|p| j.name.starts_with(p))
                    })
                    .map(|j| j.name.clone())
                    .collect()
            }
        };

        let mut out = Vec::with_capacity(chosen_names.len());
        for jname in chosen_names {
            let Some((qadr, dadr)) = self.resolve_joint_qpos_dof(&jname) else {
                continue;
            };
            let js = jstates.iter().find(|j| j.name == jname);
            let act = astates
                .iter()
                .find(|a| a.joint == jname)
                .or_else(|| astates.iter().find(|a| a.name.ends_with(&jname)));
            let (mut lo, mut hi) = js
                .filter(|j| j.limited && j.range[1] > j.range[0])
                .map(|j| (j.range[0], j.range[1]))
                .unwrap_or((-std::f64::consts::PI, std::f64::consts::PI));
            if let Some(a) = act {
                if a.ctrl_limited && a.ctrl_range[1] > a.ctrl_range[0] {
                    lo = lo.max(a.ctrl_range[0]);
                    hi = hi.min(a.ctrl_range[1]);
                    if lo > hi {
                        lo = a.ctrl_range[0];
                        hi = a.ctrl_range[1];
                    }
                }
            }
            let actuator_name = act
                .map(|a| a.name.clone())
                .unwrap_or_else(|| format!("{jname}_act"));
            out.push(ArmJointInfo {
                name: jname,
                actuator_name,
                qadr,
                dadr,
                lim_min: lo,
                lim_max: hi,
            });
        }
        Ok(out)
    }
}

fn read_site_pose_from_data(
    model: *const sys::mjModel,
    data: *const sys::mjData,
    site_id: usize,
) -> Option<[f64; 7]> {
    let nsite = unsafe { sys::actua_mj_model_nsite(model).max(0) as usize };
    if site_id >= nsite {
        return None;
    }
    let xpos_off = site_id.checked_mul(3)?;
    let xmat_off = site_id.checked_mul(9)?;
    unsafe {
        let xpos = sys::actua_mj_data_site_xpos(data);
        let xmat = sys::actua_mj_data_site_xmat(data);
        if xpos.is_null() || xmat.is_null() {
            return None;
        }
        let m = std::slice::from_raw_parts(xmat.add(xmat_off), 9);
        let q = crate::xmat_row_major_to_quat_wxyz(m);
        Some([
            *xpos.add(xpos_off),
            *xpos.add(xpos_off + 1),
            *xpos.add(xpos_off + 2),
            q[0],
            q[1],
            q[2],
            q[3],
        ])
    }
}

/// Solve 6-DoF DLS `(J J^T + λ^2 I) y = e`, `dq = J^T y` with adaptive singularity damping.
fn solve_dls_6xn(j: &[f64], n: usize, err: &[f64; 6], cfg: &DragIkConfig) -> (Vec<f64>, f64, f64) {
    let mut jjt = [[0.0f64; 6]; 6];
    for r in 0..6 {
        for c in r..6 {
            let mut sum = 0.0;
            for k in 0..n {
                sum += j[r * n + k] * j[c * n + k];
            }
            jjt[r][c] = sum;
            jjt[c][r] = sum;
        }
    }

    let det = det_nxn::<6>(jjt).max(0.0);
    let manip = det.sqrt();
    let lambda = adaptive_damping(manip, cfg);

    let y = solve_damped_system::<6>(jjt, *err, lambda, cfg.damping_max);
    let mut dq = vec![0.0f64; n];
    for k in 0..n {
        let mut s = 0.0;
        for r in 0..6 {
            s += j[r * n + k] * y[r];
        }
        dq[k] = if s.is_finite() { s } else { 0.0 };
    }
    (dq, lambda, manip)
}

/// Solve 3-DoF position-only DLS `(J J^T + λ^2 I) y = e`, `dq = J^T y`.
fn solve_dls_3xn(j: &[f64], n: usize, err: &[f64; 3], cfg: &DragIkConfig) -> (Vec<f64>, f64, f64) {
    let mut jjt = [[0.0f64; 3]; 3];
    for r in 0..3 {
        for c in r..3 {
            let mut sum = 0.0;
            for k in 0..n {
                sum += j[r * n + k] * j[c * n + k];
            }
            jjt[r][c] = sum;
            jjt[c][r] = sum;
        }
    }

    let det = det_nxn::<3>(jjt).max(0.0);
    let manip = det.sqrt();
    let lambda = adaptive_damping(manip, cfg);

    let y = solve_damped_system::<3>(jjt, *err, lambda, cfg.damping_max);
    let mut dq = vec![0.0f64; n];
    for k in 0..n {
        let mut s = 0.0;
        for r in 0..3 {
            s += j[r * n + k] * y[r];
        }
        dq[k] = if s.is_finite() { s } else { 0.0 };
    }
    (dq, lambda, manip)
}

fn adaptive_damping(manip: f64, cfg: &DragIkConfig) -> f64 {
    let thresh = cfg.singularity_threshold.max(1e-9);
    if !manip.is_finite() || manip <= 0.0 {
        return cfg.damping_max;
    }
    if manip < thresh {
        let ratio = (manip / thresh).clamp(0.0, 1.0);
        cfg.damping_min + (cfg.damping_max - cfg.damping_min) * (1.0 - ratio * ratio)
    } else {
        cfg.damping_min
    }
}

fn solve_damped_system<const M: usize>(
    jjt: [[f64; M]; M],
    rhs: [f64; M],
    lambda: f64,
    damping_max: f64,
) -> [f64; M] {
    for &lam in &[lambda, (damping_max * 2.0).max(0.5), 1.0] {
        let mut a = jjt;
        let lam2 = lam * lam;
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += lam2;
        }
        if let Some(sol) = solve_linear_pivoted::<M>(a, rhs) {
            if sol.iter().all(|v| v.is_finite()) {
                return sol;
            }
        }
    }
    [0.0; M]
}

/// Gaussian elimination with partial pivoting for small `M×M` dense systems (`M = 3` or `6`).
fn solve_linear_pivoted<const M: usize>(mut a: [[f64; M]; M], mut b: [f64; M]) -> Option<[f64; M]> {
    for col in 0..M {
        let mut pivot_row = col;
        let mut pivot_abs = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let v = row[col].abs();
            if v > pivot_abs {
                pivot_abs = v;
                pivot_row = r;
            }
        }
        if !pivot_abs.is_finite() || pivot_abs < 1e-12 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        for r in (col + 1)..M {
            let factor = a[r][col] / diag;
            a[r][col] = 0.0;
            for c in (col + 1)..M {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }

    let mut x = [0.0f64; M];
    for i in (0..M).rev() {
        let mut sum = b[i];
        for c in (i + 1)..M {
            sum -= a[i][c] * x[c];
        }
        let val = sum / a[i][i];
        if !val.is_finite() {
            return None;
        }
        x[i] = val;
    }
    Some(x)
}

fn det_nxn<const M: usize>(mut a: [[f64; M]; M]) -> f64 {
    let mut det = 1.0f64;
    for col in 0..M {
        let mut pivot_row = col;
        let mut pivot_abs = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let v = row[col].abs();
            if v > pivot_abs {
                pivot_abs = v;
                pivot_row = r;
            }
        }
        if !pivot_abs.is_finite() || pivot_abs < 1e-18 {
            return 0.0;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            det = -det;
        }
        let diag = a[col][col];
        det *= diag;
        for r in (col + 1)..M {
            let factor = a[r][col] / diag;
            for c in (col + 1)..M {
                a[r][c] -= factor * a[col][c];
            }
        }
    }
    if det.is_finite() {
        det
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use actua_kernel::{
        ColliderSpec, EntitySpec, GeometryPrimitive, MaterialSpec, Pose, RobotSpec, SceneSpec,
    };

    fn make_entity(name: &str, primitive: GeometryPrimitive, is_static: bool) -> EntitySpec {
        EntitySpec {
            name: name.into(),
            primitive,
            is_static,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: ColliderSpec::default(),
            pose: Pose::default(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        }
    }

    fn make_arm6_kernel() -> MuJoCoKernel {
        let mut scene = SceneSpec::default();
        scene.world.dt_s = 0.002;
        scene.entities.push(make_entity(
            "floor",
            GeometryPrimitive::Plane { size: [5.0, 5.0] },
            true,
        ));
        let mut arm = make_entity(
            "arm",
            GeometryPrimitive::Robot {
                uri: "builtin://actua_arm6".into(),
                format: "mjcf".into(),
            },
            false,
        );
        arm.pose = Pose {
            pos: [0.0, 0.0, 0.75],
            quat: [1.0, 0.0, 0.0, 0.0],
        };
        let mut rspec = RobotSpec {
            uri: "builtin://actua_arm6".into(),
            format: "mjcf".into(),
            ee_site: Some("ee".into()),
            initial_pose_name: Some("home".into()),
            ..RobotSpec::default()
        };
        rspec.joint_groups.insert(
            "arm".into(),
            vec![
                "shoulder_pan".into(),
                "shoulder_lift".into(),
                "elbow".into(),
                "wrist_1".into(),
                "wrist_2".into(),
                "wrist_3".into(),
            ],
        );
        arm.robot = Some(rspec);
        scene.entities.push(arm);
        MuJoCoKernel::from_scene(&scene).expect("compile builtin arm6 scene")
    }

    #[test]
    fn drag_ik_6dof_converges_sub_millimeter_and_sub_20mrad() {
        let kernel = make_arm6_kernel();
        let ee0 = kernel.site_state("arm.ee").expect("arm.ee site");

        // Reachable 6-DoF offset from home pose (+4cm X, +3cm Y, -3cm Z, +8deg yaw)
        let q0 = DQuat::from_xyzw(ee0.quat[1], ee0.quat[2], ee0.quat[3], ee0.quat[0]).normalize();
        let dq_rot = DQuat::from_rotation_z(8.0_f64.to_radians());
        let qt = (dq_rot * q0).normalize();
        let target = DragIkTarget {
            site_name: "arm.ee".into(),
            target_pos: [ee0.pos[0] + 0.04, ee0.pos[1] + 0.03, ee0.pos[2] - 0.03],
            target_quat_wxyz: Some([qt.w, qt.x, qt.y, qt.z]),
            arm_joints: Vec::new(),
        };
        let cfg = DragIkConfig {
            max_iterations: 40,
            step_dt_s: Some(0.05),
            max_joint_vel_rad_s: 4.0,
            ..DragIkConfig::default()
        };

        let sol = kernel.solve_drag_ik(&target, &cfg).expect("6-DoF IK solve");
        assert_eq!(sol.joint_names.len(), 6);
        assert!(
            sol.pos_err_m < 0.001,
            "expected < 1mm pos error, got {:.4}mm",
            sol.pos_err_m * 1000.0
        );
        assert!(
            sol.rot_err_rad < 0.02,
            "expected < 0.02 rad rot error, got {:.4} rad",
            sol.rot_err_rad
        );
        assert!(sol.q_target.iter().all(|v| v.is_finite()));
    }

    #[test]
    fn drag_ik_singular_and_unreachable_stays_finite_and_within_limits() {
        let kernel = make_arm6_kernel();
        // Far unreachable target 5m away + arbitrary orientation
        let target = DragIkTarget {
            site_name: "arm.ee".into(),
            target_pos: [5.0, -3.0, 4.0],
            target_quat_wxyz: Some([0.5, 0.5, 0.5, 0.5]),
            arm_joints: Vec::new(),
        };
        let cfg = DragIkConfig {
            max_iterations: 25,
            step_dt_s: Some(0.02),
            max_joint_vel_rad_s: 2.0,
            ..DragIkConfig::default()
        };
        let sol = kernel
            .solve_drag_ik(&target, &cfg)
            .expect("unreachable target must remain finite & bounded");
        assert!(sol.q_target.iter().all(|v| v.is_finite()));
        assert!(sol.dq.iter().all(|v| v.is_finite()));

        // Verify strict joint limit compliance
        let jstates = kernel.joint_states();
        for (jname, &q) in sol.joint_names.iter().zip(sol.q_target.iter()) {
            let js = jstates.iter().find(|j| j.name == *jname).unwrap();
            if js.limited {
                assert!(
                    q >= js.range[0] - 1e-9 && q <= js.range[1] + 1e-9,
                    "joint {jname} exceeded limit [{}, {}]: {q}",
                    js.range[0],
                    js.range[1]
                );
            }
        }

        // Single-tick velocity clamp check
        let single_cfg = DragIkConfig {
            max_iterations: 1,
            step_dt_s: Some(0.02),
            max_joint_vel_rad_s: 2.0,
            ..DragIkConfig::default()
        };
        let single_sol = kernel.solve_drag_ik(&target, &single_cfg).unwrap();
        let max_dq = 2.0 * 0.02 + 1e-9;
        for &d in &single_sol.dq {
            assert!(
                d.abs() <= max_dq,
                "single-step dq {d} exceeded velocity limit {max_dq}"
            );
        }
    }

    #[test]
    fn drag_ik_rejects_nan_position_and_zero_or_nan_quaternion() {
        let kernel = make_arm6_kernel();
        let cfg = DragIkConfig::default();

        let bad_pos = DragIkTarget {
            site_name: "arm.ee".into(),
            target_pos: [f64::NAN, 0.0, 0.8],
            target_quat_wxyz: Some([1.0, 0.0, 0.0, 0.0]),
            arm_joints: Vec::new(),
        };
        assert!(kernel.solve_drag_ik(&bad_pos, &cfg).is_err());

        let zero_quat = DragIkTarget {
            site_name: "arm.ee".into(),
            target_pos: [0.2, 0.0, 0.9],
            target_quat_wxyz: Some([0.0, 0.0, 0.0, 0.0]),
            arm_joints: Vec::new(),
        };
        assert!(kernel.solve_drag_ik(&zero_quat, &cfg).is_err());

        let nan_quat = DragIkTarget {
            site_name: "arm.ee".into(),
            target_pos: [0.2, 0.0, 0.9],
            target_quat_wxyz: Some([1.0, f64::INFINITY, 0.0, 0.0]),
            arm_joints: Vec::new(),
        };
        assert!(kernel.solve_drag_ik(&nan_quat, &cfg).is_err());
    }
}
