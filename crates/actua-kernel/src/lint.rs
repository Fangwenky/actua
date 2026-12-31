// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Physics Lint Gate (all 7 ERROR + 6 WARN rules) and Copy-on-Write transactional commit/rollback.
//!
//! Strictly implements PRD Section 2.4 (`PHY-E001`..`PHY-E007`, `PHY-W001`..`PHY-W006`)
//! and Section 2.5 (Transactional Define Semantics).

use crate::kernel::{ContactRecord, KernelError, SimKernel, SimStateBlob};
use crate::types::{
    ColliderMode, Diagnostic, GeometryPrimitive, LintSeverity, SceneSpec, StaticStabilityReport,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Returns `true` if `sandbox_roots` is empty OR `path` canonicalizes inside at least one root.
pub fn is_path_within_sandbox(path: &Path, sandbox_roots: &[PathBuf]) -> bool {
    if sandbox_roots.is_empty() {
        return true;
    }
    let Ok(canon) = path.canonicalize() else {
        return false;
    };
    sandbox_roots.iter().any(|r| {
        r.canonicalize()
            .map(|rc| canon.starts_with(rc))
            .unwrap_or(false)
    })
}

/// Configurable thresholds for the Physics Lint engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LintConfig {
    /// `PHY-E001`: deep initial penetration error threshold (default: 2mm = 0.002m).
    pub max_penetration_error_m: f64,
    /// `PHY-W001`: minor initial penetration warn threshold (default: 0.2mm = 0.0002m).
    pub minor_penetration_warn_m: f64,
    /// `PHY-E005`: CFL/stiffness stability limit `omega_max * dt` (default: 1.2).
    pub max_omega_dt: f64,
    /// `PHY-E005`: absolute hard ceiling on timestep `world.dt` (default: 0.05s = 50ms).
    pub max_dt_s: f64,
    /// `PHY-W002`: extreme mass ratio warning threshold (default: 500.0).
    pub max_mass_ratio_warn: f64,
    /// `PHY-W003`: convex hull volume inflation ratio threshold (default: 0.25 = +25%).
    pub max_hull_inflation_warn: f64,
    /// `PHY-W005`: minimum damping ratio zeta before underdamped warning (default: 0.2).
    pub min_damping_ratio_warn: f64,
    /// Optional sandbox roots (`--root`) for `PHY-E006` path validation.
    pub sandbox_roots: Vec<PathBuf>,
}

impl Default for LintConfig {
    fn default() -> Self {
        Self {
            max_penetration_error_m: 0.002,
            minor_penetration_warn_m: 0.0002,
            max_omega_dt: 1.2,
            max_dt_s: 0.05,
            max_mass_ratio_warn: 500.0,
            max_hull_inflation_warn: 0.25,
            min_damping_ratio_warn: 0.2,
            sandbox_roots: Vec::new(),
        }
    }
}

/// Complete Physics Lint report from static + zero-step forward analysis.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LintReport {
    pub diagnostics: Vec<Diagnostic>,
}

impl LintReport {
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == LintSeverity::Error)
    }

    pub fn error_codes(&self) -> Vec<&str> {
        self.diagnostics
            .iter()
            .filter(|d| d.severity == LintSeverity::Error)
            .map(|d| d.code.as_str())
            .collect()
    }

    pub fn warn_codes(&self) -> Vec<&str> {
        self.diagnostics
            .iter()
            .filter(|d| d.severity == LintSeverity::Warn)
            .map(|d| d.code.as_str())
            .collect()
    }
}

/// Run Stage 1 (static AST/geometry/parameter lint) on a compiled `SceneSpec`.
pub fn lint_scene_static(scene: &SceneSpec, cfg: &LintConfig) -> LintReport {
    let mut diags = Vec::new();

    check_e002_mass_and_inertia(scene, &mut diags);
    check_e003_joint_limits(scene, &mut diags);
    check_e004_degenerate_geometry(scene, &mut diags);
    check_e005_timestep_static(scene, cfg, &mut diags);
    check_e006_references_and_assets(scene, cfg, &mut diags);
    check_e007_control_rate(scene, &mut diags);

    // Static warnings
    check_w002_mass_ratio_joints(scene, cfg, &mut diags);
    check_w003_w004_meshes(scene, cfg, &mut diags);
    check_w005_actuator_gains(scene, cfg, &mut diags);
    check_w006_camera_clip_and_occlusion(scene, &mut diags);

    LintReport { diagnostics: diags }
}

/// Run Stage 2 (zero-step `mj_forward` physical invariant checks) against a live kernel.
pub fn lint_zero_step_kernel(
    scene: &SceneSpec,
    kernel: &mut dyn SimKernel,
    cfg: &LintConfig,
    report: &mut LintReport,
) {
    if let Err(err) = kernel.forward() {
        report.diagnostics.push(Diagnostic {
            code: "PHY-E005".to_string(),
            severity: LintSeverity::Error,
            category: "numerical_instability".to_string(),
            entity: Some("world".to_string()),
            related_entity: None,
            span: None,
            measured: json!({ "dt_s": scene.world.dt_s }),
            limit: json!({ "max_dt_s": cfg.max_dt_s, "max_cfl": cfg.max_omega_dt }),
            message: format!("Zero-step forward solver failed: {err}"),
            hint: "Reduce world.dt (e.g. to 1ms) or lower joint stiffness kp.".to_string(),
        });
        return;
    }

    if kernel.has_non_finite_state() {
        report.diagnostics.push(Diagnostic {
            code: "PHY-E005".to_string(),
            severity: LintSeverity::Error,
            category: "numerical_instability".to_string(),
            entity: Some("world".to_string()),
            related_entity: None,
            span: None,
            measured: json!({ "non_finite": true, "dt_s": scene.world.dt_s }),
            limit: json!({ "max_omega_dt": cfg.max_omega_dt, "max_cfl": cfg.max_omega_dt }),
            message: "Zero-step constraint solver diverged (NaN/Inf in physics state).".to_string(),
            hint: "Reduce world.dt (e.g. from 5ms to 1ms) or reduce contact/actuator stiffness."
                .to_string(),
        });
    }

    let contacts = kernel.contacts();
    check_contacts_e001_w001_w002(scene, &contacts, cfg, &mut report.diagnostics);

    // Check compiled robot / model joint limits at t=0 (PHY-E003)
    for j in kernel.joint_states() {
        if j.limited {
            let lo = j.range[0];
            let hi = j.range[1];
            if !lo.is_finite() || !hi.is_finite() || lo >= hi {
                report.diagnostics.push(Diagnostic {
                    code: "PHY-E003".to_string(),
                    severity: LintSeverity::Error,
                    category: "joint_limit_conflict".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(j.body.clone()),
                    span: None,
                    measured: json!({ "limit_min": lo, "limit_max": hi, "qpos": j.qpos }),
                    limit: json!({ "requires": "limit_min < limit_max" }),
                    message: format!(
                        "Compiled joint '{}' has invalid limits [{lo:.4}, {hi:.4}].",
                        j.name
                    ),
                    hint: "Fix joint lower/upper limits in the URDF/MJCF robot description."
                        .to_string(),
                });
            } else if j.qpos < lo - 1e-6 || j.qpos > hi + 1e-6 {
                report.diagnostics.push(Diagnostic {
                    code: "PHY-E003".to_string(),
                    severity: LintSeverity::Error,
                    category: "joint_limit_conflict".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(j.body.clone()),
                    span: None,
                    measured: json!({ "initial_q": j.qpos, "limit_min": lo, "limit_max": hi }),
                    limit: json!({ "limit_min": lo, "limit_max": hi }),
                    message: format!(
                        "Compiled joint '{}' initial qpos={:.4} is outside limits [{:.4}, {:.4}].",
                        j.name, j.qpos, lo, hi
                    ),
                    hint: format!(
                        "Clamp initial pose for '{}' into [{:.4}, {:.4}].",
                        j.name, lo, hi
                    ),
                });
            }
        }
    }
}

fn check_contacts_e001_w001_w002(
    scene: &SceneSpec,
    contacts: &[ContactRecord],
    cfg: &LintConfig,
    diags: &mut Vec<Diagnostic>,
) {
    let mut worst_pair_pen: HashMap<(String, String), f64> = HashMap::new();
    for c in contacts {
        if c.dist_m < 0.0 {
            let pen = -c.dist_m;
            let (a, b) = if c.body_a <= c.body_b {
                (c.body_a.clone(), c.body_b.clone())
            } else {
                (c.body_b.clone(), c.body_a.clone())
            };
            let entry = worst_pair_pen.entry((a, b)).or_insert(0.0);
            if pen > *entry {
                *entry = pen;
            }
        }
    }

    let mut pairs: Vec<_> = worst_pair_pen.into_iter().collect();
    pairs.sort_by(|a, b| a.0.cmp(&b.0));

    for ((body_a, body_b), pen_m) in pairs {
        // Prefer non-static entity as the primary entity for PHY-E001 / PHY-W001.
        let a_is_static = scene
            .find_entity(&body_a)
            .map(|e| e.is_static)
            .unwrap_or(true);
        let b_is_static = scene
            .find_entity(&body_b)
            .map(|e| e.is_static)
            .unwrap_or(true);
        let (primary, related) = if a_is_static && !b_is_static {
            (&body_b, &body_a)
        } else {
            (&body_a, &body_b)
        };

        let span = scene
            .find_entity(primary)
            .or_else(|| scene.find_entity(related))
            .and_then(|e| e.source_span);

        if pen_m > cfg.max_penetration_error_m {
            diags.push(Diagnostic {
                code: "PHY-E001".to_string(),
                severity: LintSeverity::Error,
                category: "interpenetration".to_string(),
                entity: Some(primary.clone()),
                related_entity: Some(related.clone()),
                span,
                measured: json!({ "penetration_m": pen_m }),
                limit: json!({ "max_penetration_m": cfg.max_penetration_error_m }),
                message: format!(
                    "Entity '{primary}' penetrates '{related}' by {:.2}mm at t=0.",
                    pen_m * 1000.0
                ),
                hint: format!(
                    "Use `on({related}.top)` or increase offset.z by at least +{:.4}m.",
                    pen_m + 0.0005
                ),
            });
        } else if pen_m > cfg.minor_penetration_warn_m {
            diags.push(Diagnostic {
                code: "PHY-W001".to_string(),
                severity: LintSeverity::Warn,
                category: "minor_interpenetration".to_string(),
                entity: Some(primary.clone()),
                related_entity: Some(related.clone()),
                span,
                measured: json!({ "penetration_m": pen_m }),
                limit: json!({
                    "warn_threshold_m": cfg.minor_penetration_warn_m,
                    "error_threshold_m": cfg.max_penetration_error_m
                }),
                message: format!(
                    "Entity '{primary}' has minor initial contact penetration ({:.2}mm) with '{related}'.",
                    pen_m * 1000.0
                ),
                hint: "Minor initial penetration may cause an elastic micro-bounce; use `on(...)` clearance if undesired.".to_string(),
            });
        }

        // PHY-W002: extreme mass ratio between contacting dynamic bodies
        if let (Some(ea), Some(eb)) = (scene.find_entity(&body_a), scene.find_entity(&body_b)) {
            if !ea.is_static && !eb.is_static {
                if let (Some(ma), Some(mb)) = (ea.estimated_mass_kg(), eb.estimated_mass_kg()) {
                    if ma > 0.0 && mb > 0.0 {
                        let ratio = (ma / mb).max(mb / ma);
                        if ratio > cfg.max_mass_ratio_warn {
                            diags.push(Diagnostic {
                                code: "PHY-W002".to_string(),
                                severity: LintSeverity::Warn,
                                category: "extreme_mass_ratio".to_string(),
                                entity: Some(ea.name.clone()),
                                related_entity: Some(eb.name.clone()),
                                span: ea.source_span,
                                measured: json!({ "mass_ratio": ratio, "mass_a_kg": ma, "mass_b_kg": mb }),
                                limit: json!({ "max_mass_ratio": cfg.max_mass_ratio_warn }),
                                message: format!(
                                    "Contacting dynamic bodies '{}' and '{}' have extreme mass ratio {:.1}:1.",
                                    ea.name, eb.name, ratio
                                ),
                                hint: "Increase `world.solver_iters` or add virtual joint `armature` to avoid constraint drift.".to_string(),
                            });
                        }
                    }
                }
            }
        }
    }
}

/// `PHY-E002`: invalid mass (<= 0, NaN/Inf) or invalid/non-PD/triangle-violating inertia.
fn check_e002_mass_and_inertia(scene: &SceneSpec, diags: &mut Vec<Diagnostic>) {
    for e in &scene.entities {
        if !e.primitive.is_physical() || matches!(e.primitive, GeometryPrimitive::Plane { .. }) {
            continue;
        }
        if let Some(m) = e.mass_override {
            if !m.is_finite() || m <= 0.0 {
                diags.push(Diagnostic {
                    code: "PHY-E002".to_string(),
                    severity: LintSeverity::Error,
                    category: "invalid_mass_inertia".to_string(),
                    entity: Some(e.name.clone()),
                    related_entity: None,
                    span: e.source_span,
                    measured: json!({ "mass_kg": if m.is_finite() { json!(m) } else { json!("non_finite") } }),
                    limit: json!({ "min_mass_kg": 1e-9 }),
                    message: format!("Entity '{}' has invalid mass ({m} kg).", e.name),
                    hint: "Specify a strictly positive finite mass(...) or positive material density.".to_string(),
                });
                continue;
            }
        } else if !e.is_static
            && (!e.material.density_kg_m3.is_finite() || e.material.density_kg_m3 <= 0.0)
        {
            diags.push(Diagnostic {
                code: "PHY-E002".to_string(),
                severity: LintSeverity::Error,
                category: "invalid_mass_inertia".to_string(),
                entity: Some(e.name.clone()),
                related_entity: None,
                span: e.source_span,
                measured: json!({ "density_kg_m3": e.material.density_kg_m3 }),
                limit: json!({ "min_density_kg_m3": 1e-6 }),
                message: format!(
                    "Entity '{}' has non-positive material density ({}).",
                    e.name, e.material.density_kg_m3
                ),
                hint: "Provide a positive density in mat(...) or an explicit mass(...)."
                    .to_string(),
            });
            continue;
        }

        if let Some(inertia) = e.inertia_override.or_else(|| {
            e.mesh_analysis
                .as_ref()
                .map(|m| m.mass_props.principal_inertia)
        }) {
            if !is_valid_principal_inertia(inertia) {
                diags.push(Diagnostic {
                    code: "PHY-E002".to_string(),
                    severity: LintSeverity::Error,
                    category: "invalid_mass_inertia".to_string(),
                    entity: Some(e.name.clone()),
                    related_entity: None,
                    span: e.source_span,
                    measured: json!({ "principal_inertia": inertia }),
                    limit: json!({ "positive_definite": true, "triangle_inequality": true }),
                    message: format!(
                        "Entity '{}' has invalid inertia tensor {:?} (non-positive-definite or violates triangle inequality).",
                        e.name, inertia
                    ),
                    hint: "Verify mesh watertightness, enable `repair=\"auto\"`, or supply physically valid principal moments.".to_string(),
                });
            }
        }
    }
}

/// Checks positive-definiteness (`I > 0`, finite) and triangle inequality (`Ix + Iy >= Iz`, etc.).
pub fn is_valid_principal_inertia(i: [f64; 3]) -> bool {
    if !i.iter().all(|v| v.is_finite() && *v > 0.0) {
        return false;
    }
    let eps = 1e-9 * (i[0] + i[1] + i[2]);
    i[0] + i[1] + eps >= i[2] && i[0] + i[2] + eps >= i[1] && i[1] + i[2] + eps >= i[0]
}

/// `PHY-E003`: joint limit conflict (`limit_min >= limit_max` or `q0` outside `[limit_min, limit_max]`).
fn check_e003_joint_limits(scene: &SceneSpec, diags: &mut Vec<Diagnostic>) {
    for j in &scene.joints {
        if let (Some(lo), Some(hi)) = (j.limit_min, j.limit_max) {
            let lo_deg = lo.to_degrees();
            let hi_deg = hi.to_degrees();
            let q0_deg = j.initial_q.to_degrees();
            let invalid_bounds = !lo.is_finite() || !hi.is_finite() || lo >= hi;

            if invalid_bounds {
                diags.push(Diagnostic {
                    code: "PHY-E003".to_string(),
                    severity: LintSeverity::Error,
                    category: "joint_limit_conflict".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(j.child.clone()),
                    span: j.source_span,
                    measured: json!({
                        "limit_min": lo,
                        "limit_max": hi,
                        "limit_min_deg": lo_deg,
                        "limit_max_deg": hi_deg,
                        "initial_q": j.initial_q,
                        "initial_q_deg": q0_deg
                    }),
                    limit: json!({ "requires": "limit_min < limit_max" }),
                    message: format!(
                        "Joint '{}' has invalid limits [{lo:.4}, {hi:.4}] (limit_min >= limit_max) with q0={:.4}.",
                        j.name, j.initial_q
                    ),
                    hint: format!(
                        "Set joint '{}' limits so limit_min < limit_max (e.g. limit=({:.1}deg, {:.1}deg)) and ensure q0 ({:.1}deg) lies within bounds.",
                        j.name,
                        lo_deg.min(hi_deg),
                        lo_deg.max(hi_deg),
                        q0_deg
                    ),
                });
            }

            let (min_b, max_b) = if lo <= hi { (lo, hi) } else { (hi, lo) };
            if lo.is_finite()
                && hi.is_finite()
                && (!j.initial_q.is_finite() || j.initial_q < min_b || j.initial_q > max_b)
            {
                diags.push(Diagnostic {
                    code: "PHY-E003".to_string(),
                    severity: LintSeverity::Error,
                    category: "joint_limit_conflict".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(j.child.clone()),
                    span: j.source_span,
                    measured: json!({
                        "initial_q": j.initial_q,
                        "initial_q_deg": q0_deg,
                        "limit_min": lo,
                        "limit_max": hi,
                        "limit_min_deg": lo_deg,
                        "limit_max_deg": hi_deg
                    }),
                    limit: json!({ "limit_min": min_b, "limit_max": max_b }),
                    message: format!(
                        "Joint '{}' initial position q0={:.4} ({:.1}deg) is outside limits [{:.4}, {:.4}].",
                        j.name, j.initial_q, q0_deg, min_b, max_b
                    ),
                    hint: format!(
                        "Clamp q0 on joint '{}' into [{:.4}, {:.4}] or widen valid limit_min < limit_max bounds.",
                        j.name, min_b, max_b
                    ),
                });
            }
        }
    }
}

/// `PHY-E004`: degenerate or illegal geometry (size <= 0, non-finite, zero-volume mesh, invalid hull).
fn check_e004_degenerate_geometry(scene: &SceneSpec, diags: &mut Vec<Diagnostic>) {
    for e in &scene.entities {
        let mut bad_reason: Option<String> = None;
        match &e.primitive {
            GeometryPrimitive::Box { size } => {
                if !size.iter().all(|s| s.is_finite() && *s > 0.0) {
                    bad_reason = Some(format!("box dimensions {:?} must be > 0", size));
                }
            }
            GeometryPrimitive::Sphere { radius } => {
                if !radius.is_finite() || *radius <= 0.0 {
                    bad_reason = Some(format!("sphere radius {radius} must be > 0"));
                }
            }
            GeometryPrimitive::Cylinder { radius, height } => {
                if !radius.is_finite() || *radius <= 0.0 || !height.is_finite() || *height <= 0.0 {
                    bad_reason = Some(format!(
                        "cylinder radius={radius}, height={height} must be > 0"
                    ));
                }
            }
            GeometryPrimitive::Ramp {
                length,
                width,
                angle_deg,
            } => {
                if !length.is_finite()
                    || *length <= 0.0
                    || !width.is_finite()
                    || *width <= 0.0
                    || !angle_deg.is_finite()
                    || *angle_deg <= 0.0
                    || *angle_deg >= 89.0
                {
                    bad_reason = Some(format!(
                        "ramp length={length}, width={width}, angle={angle_deg}deg is degenerate"
                    ));
                }
            }
            GeometryPrimitive::Mesh { mesh, .. } => {
                if let Some(ref analysis) = e.mesh_analysis {
                    if analysis.has_non_finite
                        || analysis.triangle_count == 0
                        || analysis.mesh_volume_m3 <= 1e-12
                        || analysis.hulls.is_empty()
                    {
                        bad_reason = Some(format!(
                            "mesh has non_finite={}, triangles={}, volume={:.3e}m^3, hulls={}",
                            analysis.has_non_finite,
                            analysis.triangle_count,
                            analysis.mesh_volume_m3,
                            analysis.hulls.len()
                        ));
                    }
                } else if let Some(ref tri) = mesh {
                    let has_bad_vert = tri
                        .vertices
                        .iter()
                        .any(|v| !v.iter().all(|c| c.is_finite()));
                    if tri.vertices.len() < 4 || tri.triangles.is_empty() || has_bad_vert {
                        bad_reason = Some(
                            "mesh has < 4 vertices, no triangles, or non-finite coordinates"
                                .to_string(),
                        );
                    }
                }
            }
            _ => {}
        }

        if let Some(reason) = bad_reason {
            diags.push(Diagnostic {
                code: "PHY-E004".to_string(),
                severity: LintSeverity::Error,
                category: "degenerate_geometry".to_string(),
                entity: Some(e.name.clone()),
                related_entity: None,
                span: e.source_span,
                measured: json!({ "reason": reason }),
                limit: json!({ "min_dimension_m": 1e-6 }),
                message: format!("Entity '{}' has degenerate geometry: {reason}.", e.name),
                hint: "Check dimensions and unit scaling (`mm` vs `m`) or repair the input mesh."
                    .to_string(),
            });
        }
    }
}

/// `PHY-E005`: CFL/stiffness stability check (`omega_max * dt > 1.2` or invalid/excessive `world.dt`).
fn check_e005_timestep_static(scene: &SceneSpec, cfg: &LintConfig, diags: &mut Vec<Diagnostic>) {
    let dt = scene.world.dt_s;
    if !dt.is_finite() || dt <= 0.0 || dt > cfg.max_dt_s {
        diags.push(Diagnostic {
            code: "PHY-E005".to_string(),
            severity: LintSeverity::Error,
            category: "numerical_instability".to_string(),
            entity: Some("world".to_string()),
            related_entity: None,
            span: None,
            measured: json!({ "dt_s": dt }),
            limit: json!({ "max_dt_s": cfg.max_dt_s, "max_cfl": cfg.max_omega_dt }),
            message: format!(
                "World timestep dt={:.4}s exceeds numerical stability ceiling ({:.4}s).",
                dt, cfg.max_dt_s
            ),
            hint: "Lower `world.dt` to 1ms..5ms (e.g. `dt: 2ms`) or lower joint stiffness kp."
                .to_string(),
        });
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
    }

    // Check joint & actuator natural frequency omega = sqrt(k / I_eff)
    for j in &scene.joints {
        let k = j.kp.unwrap_or(0.0).max(j.stiffness);
        if k > 0.0 {
            let eff_inertia = scene
                .find_entity(&j.child)
                .and_then(|e| e.estimated_inertia())
                .map(|i| i[0].min(i[1]).min(i[2]))
                .unwrap_or(0.01)
                + j.armature;
            let omega = (k / eff_inertia.max(1e-9)).sqrt();
            let omega_dt = omega * dt;
            if omega_dt > cfg.max_omega_dt {
                diags.push(Diagnostic {
                    code: "PHY-E005".to_string(),
                    severity: LintSeverity::Error,
                    category: "numerical_instability".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(j.child.clone()),
                    span: j.source_span,
                    measured: json!({ "omega_dt": omega_dt, "dt_s": dt, "stiffness": k }),
                    limit: json!({ "max_omega_dt": cfg.max_omega_dt, "max_cfl": cfg.max_omega_dt }),
                    message: format!(
                        "Joint '{}' stiffness violates CFL stability (omega*dt = {:.2} > {:.2}).",
                        j.name, omega_dt, cfg.max_omega_dt
                    ),
                    hint: format!(
                        "Reduce `world.dt` below {:.4}s or lower stiffness/kp.",
                        cfg.max_omega_dt / omega
                    ),
                });
            }
        }
    }

    for e in &scene.entities {
        // Multi-link robot assemblies carry per-joint inertias and armatures in URDF/MJCF;
        // skip naive single-body scalar inertia approximation for Robot primitives.
        if matches!(e.primitive, GeometryPrimitive::Robot { .. }) {
            continue;
        }
        if let Some(ref act) = e.actuator {
            if act.kp > 0.0 {
                let eff_i = e
                    .estimated_inertia()
                    .map(|i| i[0].min(i[1]).min(i[2]))
                    .unwrap_or(0.01);
                let omega = (act.kp / eff_i.max(1e-9)).sqrt();
                let omega_dt = omega * dt;
                if omega_dt > cfg.max_omega_dt {
                    diags.push(Diagnostic {
                        code: "PHY-E005".to_string(),
                        severity: LintSeverity::Error,
                        category: "numerical_instability".to_string(),
                        entity: Some(e.name.clone()),
                        related_entity: None,
                        span: e.source_span,
                        measured: json!({ "omega_dt": omega_dt, "dt_s": dt, "kp": act.kp }),
                        limit: json!({
                            "max_omega_dt": cfg.max_omega_dt,
                            "max_cfl": cfg.max_omega_dt
                        }),
                        message: format!(
                            "Actuator on '{}' is unstable at dt={:.4}s (omega*dt = {:.2} > {:.2}).",
                            e.name, dt, omega_dt, cfg.max_omega_dt
                        ),
                        hint: format!(
                            "Reduce `world.dt` below {:.4}s or lower `kp`.",
                            cfg.max_omega_dt / omega
                        ),
                    });
                }
            }
        }
    }
}

/// `PHY-E006`: dangling references (`on`/`mount`/`facing` target missing) or asset outside sandbox / missing.
fn check_e006_references_and_assets(
    scene: &SceneSpec,
    cfg: &LintConfig,
    diags: &mut Vec<Diagnostic>,
) {
    let available: Vec<String> = scene.anchors.keys().cloned().collect();

    for uref in &scene.unresolved_refs {
        let top3 = fuzzy_top_k(&uref.target, &available, 3);
        diags.push(Diagnostic {
            code: "PHY-E006".to_string(),
            severity: LintSeverity::Error,
            category: "dangling_reference".to_string(),
            entity: Some(uref.entity.clone()),
            related_entity: Some(uref.target.clone()),
            span: uref.span,
            measured: json!({ "reference": uref.target, "kind": uref.kind }),
            limit: json!({ "candidates": top3 }),
            message: format!(
                "Unresolved {} target '{}' referenced by '{}'.",
                uref.kind, uref.target, uref.entity
            ),
            hint: if top3.is_empty() {
                "Define the target entity before referencing its anchor.".to_string()
            } else {
                format!("Did you mean one of: {}?", top3.join(", "))
            },
        });
    }

    // Check joint parent/child existence
    for j in &scene.joints {
        for (role, target) in [("parent", &j.parent), ("child", &j.child)] {
            if target != "world" && scene.find_entity(target).is_none() {
                let entity_names: Vec<String> =
                    scene.entities.iter().map(|e| e.name.clone()).collect();
                let top3 = fuzzy_top_k(target, &entity_names, 3);
                diags.push(Diagnostic {
                    code: "PHY-E006".to_string(),
                    severity: LintSeverity::Error,
                    category: "dangling_reference".to_string(),
                    entity: Some(j.name.clone()),
                    related_entity: Some(target.clone()),
                    span: j.source_span,
                    measured: json!({ "role": role, "target": target }),
                    limit: json!({ "candidates": top3 }),
                    message: format!(
                        "Joint '{}' references unknown {role} entity '{target}'.",
                        j.name
                    ),
                    hint: if top3.is_empty() {
                        "Declare the entity before declaring the joint.".to_string()
                    } else {
                        format!("Available entities near '{target}': {}", top3.join(", "))
                    },
                });
            }
        }
    }

    // Always enforce sandbox roots for mesh AND robot file assets (even if already loaded in-memory),
    // and check file existence when not loaded yet.
    for e in &scene.entities {
        match &e.primitive {
            GeometryPrimitive::Mesh { path, mesh, .. } => {
                if !path.is_empty() {
                    let p = PathBuf::from(path);
                    let outside_sandbox = !is_path_within_sandbox(&p, &cfg.sandbox_roots);
                    let missing = mesh.is_none() && !p.exists();

                    if outside_sandbox || missing {
                        diags.push(Diagnostic {
                            code: "PHY-E006".to_string(),
                            severity: LintSeverity::Error,
                            category: "dangling_reference".to_string(),
                            entity: Some(e.name.clone()),
                            related_entity: None,
                            span: e.source_span,
                            measured: json!({ "asset_path": path, "outside_sandbox": outside_sandbox }),
                            limit: json!({ "must_exist_in_sandbox": true }),
                            message: format!(
                                "Asset '{}' for entity '{}' is missing or outside allowed sandbox roots.",
                                path, e.name
                            ),
                            hint: "Check the file path and ensure it resides within a configured `--root` directory.".to_string(),
                        });
                    }
                }
            }
            GeometryPrimitive::Robot { uri, .. } => {
                let robot_spec = e.robot.as_ref();
                if let Some(load_err) = robot_spec.and_then(|r| r.load_error.as_deref()) {
                    diags.push(Diagnostic {
                        code: "PHY-E006".to_string(),
                        severity: LintSeverity::Error,
                        category: "dangling_reference".to_string(),
                        entity: Some(e.name.clone()),
                        related_entity: None,
                        span: e.source_span,
                        measured: json!({ "robot_uri": uri, "load_error": load_err }),
                        limit: json!({ "must_exist_in_sandbox": true, "sanitized_xml": true }),
                        message: format!(
                            "Robot asset '{}' for entity '{}' failed sandbox/XML validation: {load_err}",
                            uri, e.name
                        ),
                        hint: "Ensure the URDF/MJCF file and all nested <include>/<mesh> assets are regular UTF-8 files (<= 16 MiB) inside `--root` without <!DOCTYPE>/<!ENTITY>.".to_string(),
                    });
                    continue;
                }

                let loaded_xml = robot_spec.and_then(|r| r.xml_content.as_deref());
                if let Some(xml) = loaded_xml {
                    let empty = std::collections::BTreeMap::new();
                    let vfs_assets = robot_spec.map(|r| &r.vfs_assets).unwrap_or(&empty);
                    if let Err(err) = crate::robot_xml::verify_sanitized_xml(xml, vfs_assets) {
                        diags.push(Diagnostic {
                            code: "PHY-E006".to_string(),
                            severity: LintSeverity::Error,
                            category: "dangling_reference".to_string(),
                            entity: Some(e.name.clone()),
                            related_entity: None,
                            span: e.source_span,
                            measured: json!({ "robot_uri": uri, "sandbox_error": err.to_string() }),
                            limit: json!({ "sanitized_xml": true }),
                            message: format!(
                                "Robot XML '{}' for entity '{}' contains forbidden or unsanitized external references: {err}",
                                uri, e.name
                            ),
                            hint: "Remove <!DOCTYPE>/<!ENTITY> and ensure all nested <include>/<mesh>/<texture> references stay within `--root`.".to_string(),
                        });
                        continue;
                    }
                }

                if !uri.is_empty() && !uri.starts_with("builtin://") {
                    let check_path = robot_spec
                        .and_then(|r| r.resolved_path.as_deref())
                        .unwrap_or(uri.as_str());
                    let p = PathBuf::from(check_path);
                    let outside_sandbox = !is_path_within_sandbox(&p, &cfg.sandbox_roots);
                    let missing_or_not_file = loaded_xml.is_none() && !p.is_file();
                    if outside_sandbox || missing_or_not_file {
                        diags.push(Diagnostic {
                            code: "PHY-E006".to_string(),
                            severity: LintSeverity::Error,
                            category: "dangling_reference".to_string(),
                            entity: Some(e.name.clone()),
                            related_entity: None,
                            span: e.source_span,
                            measured: json!({ "robot_uri": uri, "outside_sandbox": outside_sandbox }),
                            limit: json!({ "must_exist_in_sandbox": true }),
                            message: format!(
                                "Robot asset '{}' for entity '{}' is missing, not a regular file, or outside allowed sandbox roots.",
                                uri, e.name
                            ),
                            hint: "Check the URDF/MJCF path and ensure it resides within a configured `--root` directory.".to_string(),
                        });
                    } else if loaded_xml.is_none() && p.is_file() {
                        if let Err(err) =
                            crate::robot_xml::load_and_sanitize_robot_xml(&p, &cfg.sandbox_roots)
                        {
                            diags.push(Diagnostic {
                                code: "PHY-E006".to_string(),
                                severity: LintSeverity::Error,
                                category: "dangling_reference".to_string(),
                                entity: Some(e.name.clone()),
                                related_entity: None,
                                span: e.source_span,
                                measured: json!({ "robot_uri": uri, "load_error": err.to_string() }),
                                limit: json!({ "must_exist_in_sandbox": true, "sanitized_xml": true }),
                                message: format!(
                                    "Robot asset '{}' for entity '{}' failed sandbox/XML validation: {err}",
                                    uri, e.name
                                ),
                                hint: "Ensure the URDF/MJCF file and all nested assets are valid UTF-8 (<= 16 MiB) inside `--root`.".to_string(),
                            });
                        }
                    }
                }
            }
            _ => {}
        }
    }
}

/// `PHY-E007`: `1 / control_rate` must be an integer multiple of `world.dt`.
fn check_e007_control_rate(scene: &SceneSpec, diags: &mut Vec<Diagnostic>) {
    if let Some(rate_hz) = scene.world.control_rate_hz {
        let dt = scene.world.dt_s;
        if !rate_hz.is_finite() || rate_hz <= 0.0 || dt <= 0.0 {
            diags.push(Diagnostic {
                code: "PHY-E007".to_string(),
                severity: LintSeverity::Error,
                category: "control_rate_mismatch".to_string(),
                entity: Some("world".to_string()),
                related_entity: None,
                span: None,
                measured: json!({ "control_rate_hz": rate_hz, "dt_s": dt }),
                limit: json!({ "integer_substeps": true }),
                message: format!("Invalid control_rate={rate_hz}Hz with dt={dt}s."),
                hint: "Provide a positive control_rate such that 1 / (control_rate * dt) is an integer.".to_string(),
            });
            return;
        }
        let substeps = (1.0 / rate_hz) / dt;
        let nearest = substeps.round().max(1.0);
        if (substeps - nearest).abs() > 1e-4 {
            let suggested_rate = 1.0 / (nearest * dt);
            diags.push(Diagnostic {
                code: "PHY-E007".to_string(),
                severity: LintSeverity::Error,
                category: "control_rate_mismatch".to_string(),
                entity: Some("world".to_string()),
                related_entity: None,
                span: None,
                measured: json!({ "control_rate_hz": rate_hz, "dt_s": dt, "substeps": substeps }),
                limit: json!({ "nearest_integer_substeps": nearest as u64 }),
                message: format!(
                    "Control period (1/{rate_hz}Hz = {:.4}ms) is not an integer multiple of dt ({:.4}ms; ratio={:.4}).",
                    1000.0 / rate_hz,
                    dt * 1000.0,
                    substeps
                ),
                hint: format!(
                    "Use `control_rate: {:.2}Hz` ({} substeps) or adjust `world.dt`.",
                    suggested_rate, nearest as u64
                ),
            });
        }
    }
}

/// `PHY-W002`: extreme mass ratio across joint-connected dynamic bodies.
fn check_w002_mass_ratio_joints(scene: &SceneSpec, cfg: &LintConfig, diags: &mut Vec<Diagnostic>) {
    for j in &scene.joints {
        if let (Some(p), Some(c)) = (scene.find_entity(&j.parent), scene.find_entity(&j.child)) {
            if !p.is_static && !c.is_static {
                if let (Some(mp), Some(mc)) = (p.estimated_mass_kg(), c.estimated_mass_kg()) {
                    if mp > 0.0 && mc > 0.0 {
                        let ratio = (mp / mc).max(mc / mp);
                        if ratio > cfg.max_mass_ratio_warn {
                            diags.push(Diagnostic {
                                code: "PHY-W002".to_string(),
                                severity: LintSeverity::Warn,
                                category: "extreme_mass_ratio".to_string(),
                                entity: Some(p.name.clone()),
                                related_entity: Some(c.name.clone()),
                                span: j.source_span,
                                measured: json!({ "mass_ratio": ratio, "parent_mass_kg": mp, "child_mass_kg": mc }),
                                limit: json!({ "max_mass_ratio": cfg.max_mass_ratio_warn }),
                                message: format!(
                                    "Joint '{}' links dynamic bodies '{}' and '{}' with mass ratio {:.1}:1.",
                                    j.name, p.name, c.name, ratio
                                ),
                                hint: "Increase `solver_iters` or add joint `armature` to balance inertia.".to_string(),
                            });
                        }
                    }
                }
            }
        }
    }
}

/// `PHY-W003` (concave single hull distortion > 25%) and `PHY-W004` (non-watertight mesh auto-repaired).
fn check_w003_w004_meshes(scene: &SceneSpec, cfg: &LintConfig, diags: &mut Vec<Diagnostic>) {
    for e in &scene.entities {
        if let Some(ref analysis) = e.mesh_analysis {
            if e.collider.mode == ColliderMode::Hull
                && analysis.hull_inflation_ratio > cfg.max_hull_inflation_warn
            {
                diags.push(Diagnostic {
                    code: "PHY-W003".to_string(),
                    severity: LintSeverity::Warn,
                    category: "concave_hull_distortion".to_string(),
                    entity: Some(e.name.clone()),
                    related_entity: None,
                    span: e.source_span,
                    measured: json!({
                        "hull_inflation_pct": analysis.hull_inflation_ratio * 100.0,
                        "mesh_volume_m3": analysis.mesh_volume_m3,
                        "single_hull_volume_m3": analysis.single_hull_volume_m3
                    }),
                    limit: json!({ "max_inflation_pct": cfg.max_hull_inflation_warn * 100.0 }),
                    message: format!(
                        "Concave mesh '{}' uses single convex hull (volume inflated by +{:.1}%).",
                        e.name,
                        analysis.hull_inflation_ratio * 100.0
                    ),
                    hint: "Switch to `collider(\"coacd\", max_hulls=16, threshold=0.04)` to preserve cavities and handles.".to_string(),
                });
            }

            if !analysis.is_watertight {
                diags.push(Diagnostic {
                    code: "PHY-W004".to_string(),
                    severity: LintSeverity::Warn,
                    category: "non_watertight_repaired".to_string(),
                    entity: Some(e.name.clone()),
                    related_entity: None,
                    span: e.source_span,
                    measured: json!({
                        "open_boundary_edges": analysis.open_boundary_edges,
                        "non_manifold_edges": analysis.non_manifold_edges,
                        "repaired": analysis.repaired
                    }),
                    limit: json!({ "open_boundary_edges": 0 }),
                    message: format!(
                        "Mesh '{}' is not watertight ({} open edges); mass/CoM estimated with reduced confidence.",
                        e.name, analysis.open_boundary_edges
                    ),
                    hint: "Provide an explicit `mass(...)` override or export a watertight solid mesh.".to_string(),
                });
            }
        }
    }
}

/// `PHY-W005`: actuator gain overload (`zeta < 0.2` underdamped oscillation).
fn check_w005_actuator_gains(scene: &SceneSpec, cfg: &LintConfig, diags: &mut Vec<Diagnostic>) {
    for e in &scene.entities {
        if matches!(e.primitive, GeometryPrimitive::Robot { .. }) {
            continue;
        }
        if let Some(ref act) = e.actuator {
            if act.kp > 0.0 {
                let eff_i = e
                    .estimated_inertia()
                    .map(|i| (i[0] + i[1] + i[2]) / 3.0)
                    .unwrap_or(0.05)
                    .max(1e-6);
                let critical_kd = 2.0 * (act.kp * eff_i).sqrt();
                let zeta = act.kd / critical_kd.max(1e-9);
                if zeta < cfg.min_damping_ratio_warn {
                    diags.push(Diagnostic {
                        code: "PHY-W005".to_string(),
                        severity: LintSeverity::Warn,
                        category: "actuator_overgain".to_string(),
                        entity: Some(e.name.clone()),
                        related_entity: None,
                        span: e.source_span,
                        measured: json!({ "zeta": zeta, "kp": act.kp, "kd": act.kd }),
                        limit: json!({ "min_zeta": cfg.min_damping_ratio_warn }),
                        message: format!(
                            "Actuator on '{}' is underdamped (zeta={:.3} < {:.2}).",
                            e.name, zeta, cfg.min_damping_ratio_warn
                        ),
                        hint: format!(
                            "Increase `kd` into the recommended range [{:.2}, {:.2}] for stable tracking.",
                            0.5 * critical_kd,
                            1.0 * critical_kd
                        ),
                    });
                }
            }
        }
    }

    for j in &scene.joints {
        if let Some(kp) = j.kp {
            if kp > 0.0 {
                let kd = j.kd.unwrap_or(j.damping);
                let eff_i = scene
                    .find_entity(&j.child)
                    .and_then(|e| e.estimated_inertia())
                    .map(|i| (i[0] + i[1] + i[2]) / 3.0)
                    .unwrap_or(0.05)
                    + j.armature;
                let critical_kd = 2.0 * (kp * eff_i.max(1e-6)).sqrt();
                let zeta = kd / critical_kd.max(1e-9);
                if zeta < cfg.min_damping_ratio_warn {
                    diags.push(Diagnostic {
                        code: "PHY-W005".to_string(),
                        severity: LintSeverity::Warn,
                        category: "actuator_overgain".to_string(),
                        entity: Some(j.name.clone()),
                        related_entity: Some(j.child.clone()),
                        span: j.source_span,
                        measured: json!({ "zeta": zeta, "kp": kp, "kd": kd }),
                        limit: json!({ "min_zeta": cfg.min_damping_ratio_warn }),
                        message: format!(
                            "Joint '{}' actuator is underdamped (zeta={:.3} < {:.2}).",
                            j.name, zeta, cfg.min_damping_ratio_warn
                        ),
                        hint: format!(
                            "Increase `kd` to [{:.2}, {:.2}].",
                            0.5 * critical_kd,
                            1.0 * critical_kd
                        ),
                    });
                }
            }
        }
    }
}

/// `PHY-W006`: camera near-plane clipping or severe geometric occlusion (`> 80%`).
fn check_w006_camera_clip_and_occlusion(scene: &SceneSpec, diags: &mut Vec<Diagnostic>) {
    for cam_entity in &scene.entities {
        let Some(ref cam) = cam_entity.camera else {
            continue;
        };
        let cam_pos = DVec3::from_array(cam_entity.pose.pos);

        let mut nearest_dist = f64::INFINITY;
        let mut nearest_name: Option<&str> = None;
        let mut occluded_by: Option<&str> = None;

        for other in &scene.entities {
            if other.name == cam_entity.name || !other.primitive.is_physical() {
                continue;
            }
            if matches!(other.primitive, GeometryPrimitive::Plane { .. }) {
                continue;
            }
            // Wrist/link-mounted cameras are intentionally close to their parent robot assembly.
            if let Some(ref mp) = cam_entity.mount_parent {
                let mount_root = mp.split('.').next().unwrap_or(mp);
                if mount_root == other.name {
                    continue;
                }
            }
            let other_pos = DVec3::from_array(other.pose.pos);
            let other_q = match crate::validate_and_normalize_quat(other.pose.quat) {
                Ok(q) => glam::DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
                Err(_) => glam::DQuat::IDENTITY,
            };
            let local_p = other_q.inverse() * (cam_pos - other_pos);
            let (inside, surface_dist) = match &other.primitive {
                GeometryPrimitive::Box { size } => {
                    let hx = size[0] * 0.5;
                    let hy = size[1] * 0.5;
                    let hz = size[2] * 0.5;
                    let qx = local_p.x.abs() - hx;
                    let qy = local_p.y.abs() - hy;
                    let qz = local_p.z.abs() - hz;
                    let inside = qx < -1e-4 && qy < -1e-4 && qz < -1e-4;
                    let out =
                        (qx.max(0.0).powi(2) + qy.max(0.0).powi(2) + qz.max(0.0).powi(2)).sqrt();
                    (inside, if inside { 0.0 } else { out })
                }
                _ => {
                    let approx_r = approx_bounding_radius(&other.primitive);
                    let center_dist = cam_pos.distance(other_pos);
                    let inside = center_dist < approx_r * 0.95;
                    (inside, (center_dist - approx_r).max(0.0))
                }
            };

            if inside {
                occluded_by = Some(&other.name);
            }
            if surface_dist < nearest_dist {
                nearest_dist = surface_dist;
                nearest_name = Some(&other.name);
            }
        }

        if let Some(occ) = occluded_by {
            diags.push(Diagnostic {
                code: "PHY-W006".to_string(),
                severity: LintSeverity::Warn,
                category: "camera_occlusion_or_clip".to_string(),
                entity: Some(cam_entity.name.clone()),
                related_entity: Some(occ.to_string()),
                span: cam_entity.source_span,
                measured: json!({ "occluded_pct": 100.0, "near_m": cam.near }),
                limit: json!({ "max_occluded_pct": 80.0 }),
                message: format!(
                    "Camera '{}' is embedded inside or >80% occluded by '{}'.",
                    cam_entity.name, occ
                ),
                hint: "Adjust camera `offset(...)` outside the parent/occluding link.".to_string(),
            });
        } else if nearest_dist.is_finite() && cam.near > nearest_dist {
            diags.push(Diagnostic {
                code: "PHY-W006".to_string(),
                severity: LintSeverity::Warn,
                category: "camera_occlusion_or_clip".to_string(),
                entity: Some(cam_entity.name.clone()),
                related_entity: nearest_name.map(ToString::to_string),
                span: cam_entity.source_span,
                measured: json!({ "near_m": cam.near, "nearest_surface_m": nearest_dist }),
                limit: json!({ "max_near_m": nearest_dist }),
                message: format!(
                    "Camera '{}' near clip plane ({:.3}m) exceeds nearest object distance ({:.3}m).",
                    cam_entity.name, cam.near, nearest_dist
                ),
                hint: format!(
                    "Decrease camera `near` below {:.3}m or move the camera further back.",
                    (nearest_dist * 0.5).max(0.005)
                ),
            });
        }
    }
}

fn approx_bounding_radius(prim: &GeometryPrimitive) -> f64 {
    match prim {
        GeometryPrimitive::Box { size } => {
            0.5 * (size[0] * size[0] + size[1] * size[1] + size[2] * size[2]).sqrt()
        }
        GeometryPrimitive::Sphere { radius } => *radius,
        GeometryPrimitive::Cylinder { radius, height } => {
            (radius * radius + 0.25 * height * height).sqrt()
        }
        GeometryPrimitive::Ramp { length, width, .. } => {
            0.5 * (length * length + width * width).sqrt()
        }
        _ => 0.1,
    }
}

fn fuzzy_top_k(query: &str, candidates: &[String], k: usize) -> Vec<String> {
    let mut scored: Vec<(usize, &String)> = candidates
        .iter()
        .map(|c| (levenshtein(query, c), c))
        .collect();
    scored.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    scored.into_iter().take(k).map(|(_, s)| s.clone()).collect()
}

fn levenshtein(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut curr = vec![0; b.len() + 1];
    for (i, &ca) in a.iter().enumerate() {
        curr[0] = i + 1;
        for (j, &cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[b.len()]
}

/// Summary returned by a transactional `define` commit/rollback attempt.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DefineOutcome {
    pub committed: bool,
    pub rolled_back: bool,
    pub bodies: usize,
    pub dof: usize,
    pub actuators: usize,
    pub dt_ms: f64,
    pub static_stability: Vec<StaticStabilityReport>,
    pub lints: Vec<Diagnostic>,
}

/// Copy-on-Write transactional wrapper guaranteeing 100% rollback on lint/compile failure.
pub struct TransactionalWorld<K: SimKernel> {
    scene: Option<Arc<SceneSpec>>,
    kernel: Option<K>,
    state_snapshot: Option<SimStateBlob>,
    lint_config: LintConfig,
}

impl<K: SimKernel> TransactionalWorld<K> {
    pub fn new(lint_config: LintConfig) -> Self {
        Self {
            scene: None,
            kernel: None,
            state_snapshot: None,
            lint_config,
        }
    }

    pub fn active_scene(&self) -> Option<&Arc<SceneSpec>> {
        self.scene.as_ref()
    }

    pub fn kernel(&self) -> Option<&K> {
        self.kernel.as_ref()
    }

    pub fn kernel_mut(&mut self) -> Option<&mut K> {
        self.kernel.as_mut()
    }

    /// Atomically validate, compile, zero-step lint, and commit `new_scene`.
    ///
    /// When `strict == true`, any `ERROR` lint or compilation failure rolls back completely
    /// to the previous `Arc<SceneSpec>` and kernel state without mutating active state.
    pub fn define(&mut self, new_scene: SceneSpec, strict: bool) -> DefineOutcome {
        // Stage 1: static Physics Lint
        let mut report = lint_scene_static(&new_scene, &self.lint_config);
        if strict && report.has_errors() {
            return self.rolled_back_outcome(report.diagnostics);
        }

        // Stage 2: compile candidate kernel in isolation (never mutates self.kernel until commit)
        let mut candidate_kernel = match K::compile_scene(&new_scene) {
            Ok(k) => k,
            Err(KernelError::Compile(msg)) | Err(KernelError::Backend(msg)) => {
                report.diagnostics.push(Diagnostic {
                    code: "PHY-E004".to_string(),
                    severity: LintSeverity::Error,
                    category: "kernel_compile_failed".to_string(),
                    entity: None,
                    related_entity: None,
                    span: None,
                    measured: json!({ "error": msg }),
                    limit: json!({ "valid_model": true }),
                    message: format!("Physics kernel failed to compile scene: {msg}"),
                    hint: "Check geometry dimensions, masses, and joint definitions.".to_string(),
                });
                return self.rolled_back_outcome(report.diagnostics);
            }
            Err(e) => {
                report.diagnostics.push(Diagnostic {
                    code: "PHY-E005".to_string(),
                    severity: LintSeverity::Error,
                    category: "kernel_error".to_string(),
                    entity: None,
                    related_entity: None,
                    span: None,
                    measured: json!({ "error": e.to_string() }),
                    limit: json!({ "valid_model": true }),
                    message: format!("Kernel initialization failed: {e}"),
                    hint: "Inspect diagnostics and adjust scene parameters.".to_string(),
                });
                return self.rolled_back_outcome(report.diagnostics);
            }
        };

        // Stage 3: zero-step forward invariant lint
        lint_zero_step_kernel(
            &new_scene,
            &mut candidate_kernel,
            &self.lint_config,
            &mut report,
        );

        if strict && report.has_errors() {
            // Candidate kernel is simply dropped; previous scene + kernel remain untouched.
            return self.rolled_back_outcome(report.diagnostics);
        }

        let snapshot = candidate_kernel.capture_state().ok();
        let bodies = candidate_kernel.nbody();
        let dof = candidate_kernel.nv();
        let actuators = candidate_kernel.nu();
        let dt_ms = candidate_kernel.dt() * 1000.0;
        let static_stability = candidate_kernel.static_stability();

        self.scene = Some(Arc::new(new_scene));
        self.kernel = Some(candidate_kernel);
        self.state_snapshot = snapshot;

        DefineOutcome {
            committed: true,
            rolled_back: false,
            bodies,
            dof,
            actuators,
            dt_ms,
            static_stability,
            lints: report.diagnostics,
        }
    }

    fn rolled_back_outcome(&self, lints: Vec<Diagnostic>) -> DefineOutcome {
        let (bodies, dof, actuators, dt_ms, static_stability) = match &self.kernel {
            Some(k) => (
                k.nbody(),
                k.nv(),
                k.nu(),
                k.dt() * 1000.0,
                k.static_stability(),
            ),
            None => (0, 0, 0, 0.0, Vec::new()),
        };
        DefineOutcome {
            committed: false,
            rolled_back: true,
            bodies,
            dof,
            actuators,
            dt_ms,
            static_stability,
            lints,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{
        ActuatorSpec, CameraSpec, EntitySpec, JointKind, JointSpec, MaterialSpec, Pose,
    };

    fn base_scene() -> SceneSpec {
        let mut s = SceneSpec::default();
        s.anchors.insert(
            "floor.top".to_string(),
            crate::types::AnchorFrame {
                pos: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                tangent: [1.0, 0.0, 0.0],
                quat: [1.0, 0.0, 0.0, 0.0],
            },
        );
        s.anchors.insert(
            "table.top".to_string(),
            crate::types::AnchorFrame {
                pos: [0.0, 0.0, 0.75],
                normal: [0.0, 0.0, 1.0],
                tangent: [1.0, 0.0, 0.0],
                quat: [1.0, 0.0, 0.0, 0.0],
            },
        );
        s
    }

    fn box_entity(name: &str, size: [f64; 3], mass: Option<f64>) -> EntitySpec {
        EntitySpec {
            name: name.to_string(),
            primitive: GeometryPrimitive::Box { size },
            is_static: false,
            material: MaterialSpec::default(),
            mass_override: mass,
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::from_pos([0.0, 0.0, 1.0]),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: Some(crate::types::SourceSpan { line: 10, col: 1 }),
            mesh_analysis: None,
            robot: None,
        }
    }

    #[test]
    fn lint_catches_all_static_error_and_warn_codes() {
        let cfg = LintConfig::default();

        // PHY-E002: negative mass & triangle-inequality inertia violation
        let mut s = base_scene();
        s.entities
            .push(box_entity("neg_mass", [0.1, 0.1, 0.1], Some(-2.0)));
        let mut bad_i = box_entity("bad_inertia", [0.1, 0.1, 0.1], Some(1.0));
        bad_i.inertia_override = Some([0.1, 0.1, 1.0]); // 0.1 + 0.1 < 1.0
        s.entities.push(bad_i);
        let r = lint_scene_static(&s, &cfg);
        assert_eq!(
            r.error_codes().iter().filter(|&&c| c == "PHY-E002").count(),
            2
        );

        // PHY-E003: limit_min >= limit_max AND q0 out of range
        let mut s = base_scene();
        s.entities.push(box_entity("a", [0.1, 0.1, 0.1], Some(1.0)));
        s.entities.push(box_entity("b", [0.1, 0.1, 0.1], Some(1.0)));
        s.joints.push(JointSpec {
            name: "j_inv".to_string(),
            kind: JointKind::Hinge,
            parent: "a".to_string(),
            child: "b".to_string(),
            anchor: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            limit_min: Some(1.0),
            limit_max: Some(-1.0),
            initial_q: 0.0,
            damping: 0.1,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        s.joints.push(JointSpec {
            name: "j_oob".to_string(),
            kind: JointKind::Hinge,
            parent: "a".to_string(),
            child: "b".to_string(),
            anchor: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            limit_min: Some(-0.5),
            limit_max: Some(0.5),
            initial_q: 1.2,
            damping: 0.1,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        let r = lint_scene_static(&s, &cfg);
        assert_eq!(
            r.error_codes().iter().filter(|&&c| c == "PHY-E003").count(),
            2
        );

        // PHY-E004: degenerate geometry
        let mut s = base_scene();
        s.entities
            .push(box_entity("zero_box", [0.0, 0.1, 0.1], Some(1.0)));
        let r = lint_scene_static(&s, &cfg);
        assert!(r.error_codes().contains(&"PHY-E004"));

        // PHY-E005: excessive timestep
        let mut s = base_scene();
        s.world.dt_s = 0.25;
        let r = lint_scene_static(&s, &cfg);
        assert!(r.error_codes().contains(&"PHY-E005"));

        // PHY-E006: dangling reference with fuzzy suggestions
        let mut s = base_scene();
        s.unresolved_refs.push(crate::types::UnresolvedRef {
            entity: "cup".to_string(),
            kind: "on".to_string(),
            target: "tabel.top".to_string(),
            span: None,
        });
        let r = lint_scene_static(&s, &cfg);
        assert!(r.error_codes().contains(&"PHY-E006"));
        assert!(r.diagnostics[0].hint.contains("table.top"));

        // PHY-E007: control rate not integer multiple of dt
        let mut s = base_scene();
        s.world.dt_s = 0.003;
        s.world.control_rate_hz = Some(50.0); // 20ms / 3ms = 6.6667
        let r = lint_scene_static(&s, &cfg);
        assert!(r.error_codes().contains(&"PHY-E007"));

        // PHY-W002 (mass ratio > 500:1), PHY-W005 (underdamped actuator), PHY-W006 (camera near clip)
        let mut s = base_scene();
        let heavy = box_entity("heavy", [0.5, 0.5, 0.5], Some(1000.0));
        let mut light = box_entity("light", [0.05, 0.05, 0.05], Some(0.5));
        light.actuator = Some(ActuatorSpec {
            mode: "joint_pos".to_string(),
            kp: 20.0,
            kd: 0.001,
            max_torque: 10.0,
        });
        s.entities.push(heavy);
        s.entities.push(light);
        s.joints.push(JointSpec {
            name: "link".to_string(),
            kind: JointKind::Hinge,
            parent: "heavy".to_string(),
            child: "light".to_string(),
            anchor: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            limit_min: Some(-1.0),
            limit_max: Some(1.0),
            initial_q: 0.0,
            damping: 0.0,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        let mut cam = box_entity("cam_wrist", [0.01, 0.01, 0.01], None);
        cam.primitive = GeometryPrimitive::Camera;
        cam.pose = Pose::from_pos([0.0, 0.0, 1.6]); // ~0.16m from heavy surface
        cam.camera = Some(CameraSpec {
            res: [224, 224],
            fov_deg: 65.0,
            channels: vec!["rgb".to_string()],
            near: 0.5,
            far: 2.0,
            mount_offset: [0.0; 3],
            mount_quat: [1.0, 0.0, 0.0, 0.0],
        });
        s.entities.push(cam);

        let r = lint_scene_static(&s, &cfg);
        assert!(
            r.warn_codes().contains(&"PHY-W002"),
            "missing PHY-W002: {:?}",
            r.diagnostics
        );
        assert!(
            r.warn_codes().contains(&"PHY-W005"),
            "missing PHY-W005: {:?}",
            r.diagnostics
        );
        assert!(
            r.warn_codes().contains(&"PHY-W006"),
            "missing PHY-W006: {:?}",
            r.diagnostics
        );

        // PHY-W003 (concave single hull > 25% inflation) and PHY-W004 (non-watertight open mesh)
        let mut s_mesh = base_scene();
        let mut mesh_e = box_entity("mug", [0.1, 0.1, 0.1], Some(0.3));
        mesh_e.collider.mode = ColliderMode::Hull;
        mesh_e.mesh_analysis = Some(crate::types::MeshAnalysis {
            vertex_count: 16,
            triangle_count: 24,
            open_boundary_edges: 4,
            non_manifold_edges: 0,
            is_watertight: false,
            has_non_finite: false,
            mesh_volume_m3: 0.0004,
            single_hull_volume_m3: 0.0007,
            hull_inflation_ratio: 0.75,
            repaired: true,
            mass_props: crate::types::MassProperties {
                volume_m3: 0.0004,
                mass_kg: 0.3,
                com: [0.0; 3],
                inertia_com: [[0.001, 0.0, 0.0], [0.0, 0.001, 0.0], [0.0, 0.0, 0.001]],
                principal_inertia: [0.001, 0.001, 0.001],
                is_valid: true,
            },
            hulls: Vec::new(),
            cache_hit: false,
            content_sha256: "test".to_string(),
        });
        s_mesh.entities.push(mesh_e);
        let rm = lint_scene_static(&s_mesh, &cfg);
        assert!(
            rm.warn_codes().contains(&"PHY-W003"),
            "missing PHY-W003: {:?}",
            rm.diagnostics
        );
        assert!(
            rm.warn_codes().contains(&"PHY-W004"),
            "missing PHY-W004: {:?}",
            rm.diagnostics
        );
    }

    #[test]
    fn lint_aligns_categories_entity_ordering_e003_e005_and_preloaded_mesh_sandbox() {
        let cfg = LintConfig::default();

        // 1. PHY-E001 prefers non-static entity even when static entity sorts earlier alphabetically
        let mut s = base_scene();
        let mut static_table = box_entity("alpha_table", [1.0, 1.0, 0.1], None);
        static_table.is_static = true;
        let dyn_slider = box_entity("zeta_slider", [0.2, 0.2, 0.2], Some(0.5));
        s.entities.push(static_table);
        s.entities.push(dyn_slider);
        let contacts = vec![ContactRecord {
            geom_a: "alpha_table_geom".to_string(),
            geom_b: "zeta_slider_geom".to_string(),
            body_a: "alpha_table".to_string(),
            body_b: "zeta_slider".to_string(),
            dist_m: -0.02,
            pos: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            normal_force_n: 10.0,
            tangent_force_n: 0.0,
        }];
        let mut diags = Vec::new();
        check_contacts_e001_w001_w002(&s, &contacts, &cfg, &mut diags);
        let e001 = diags.iter().find(|d| d.code == "PHY-E001").unwrap();
        assert_eq!(e001.category, "interpenetration");
        assert_eq!(e001.entity.as_deref(), Some("zeta_slider"));
        assert_eq!(e001.related_entity.as_deref(), Some("alpha_table"));

        // Minor penetration -> PHY-W001 category == minor_interpenetration
        let minor_contacts = vec![ContactRecord {
            dist_m: -0.001,
            ..contacts[0].clone()
        }];
        let mut minor_diags = Vec::new();
        check_contacts_e001_w001_w002(&s, &minor_contacts, &cfg, &mut minor_diags);
        let w001 = minor_diags.iter().find(|d| d.code == "PHY-W001").unwrap();
        assert_eq!(w001.category, "minor_interpenetration");
        assert_eq!(w001.entity.as_deref(), Some("zeta_slider"));

        // 2. PHY-E003 reports BOTH inverted limits AND concurrent q0 out-of-bounds
        let mut s3 = base_scene();
        s3.entities.push(box_entity("base", [0.3, 0.3, 0.1], None));
        s3.entities
            .push(box_entity("arm_link", [0.08, 0.08, 0.4], Some(1.2)));
        s3.joints.push(JointSpec {
            name: "elbow".to_string(),
            kind: JointKind::Hinge,
            parent: "base".to_string(),
            child: "arm_link".to_string(),
            anchor: [0.0, 0.0, -0.2],
            axis: [0.0, 1.0, 0.0],
            limit_min: Some(45.0_f64.to_radians()),
            limit_max: Some((-30.0_f64).to_radians()),
            initial_q: 60.0_f64.to_radians(),
            damping: 0.0,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        let r3 = lint_scene_static(&s3, &cfg);
        let e003s: Vec<_> = r3
            .diagnostics
            .iter()
            .filter(|d| d.code == "PHY-E003")
            .collect();
        assert_eq!(
            e003s.len(),
            2,
            "inverted limits and concurrent out-of-bounds q0 must both emit PHY-E003: {e003s:?}"
        );
        assert!(e003s.iter().all(|d| d.category == "joint_limit_conflict"
            && d.entity.as_deref() == Some("elbow")
            && d.measured.get("limit_min_deg").is_some()
            && d.measured.get("limit_max_deg").is_some()));

        // 3. PHY-E005 emits world diagnostic with max_cfl AND does not skip joint CFL check
        let mut s5 = base_scene();
        s5.world.dt_s = 0.5;
        s5.world.control_rate_hz = Some(3.0); // also triggers PHY-E007
        s5.entities.push(box_entity("base", [0.2, 0.2, 0.1], None));
        s5.entities
            .push(box_entity("pendulum", [0.05, 0.05, 0.2], Some(0.1)));
        s5.joints.push(JointSpec {
            name: "stiff_pivot".to_string(),
            kind: JointKind::Hinge,
            parent: "base".to_string(),
            child: "pendulum".to_string(),
            anchor: [0.0, 0.0, -0.1],
            axis: [0.0, 1.0, 0.0],
            limit_min: Some(-1.5),
            limit_max: Some(1.5),
            initial_q: 0.0,
            damping: 0.0,
            stiffness: 0.0,
            armature: 0.0,
            kp: Some(50000.0),
            kd: Some(1.0),
            max_torque: None,
            source_span: None,
        });
        let r5 = lint_scene_static(&s5, &cfg);
        let e005_world = r5
            .diagnostics
            .iter()
            .find(|d| d.code == "PHY-E005" && d.entity.as_deref() == Some("world"))
            .expect("PHY-E005 must include entity='world'");
        assert_eq!(e005_world.category, "numerical_instability");
        assert!(e005_world.limit.get("max_cfl").is_some());
        let e005_joint = r5
            .diagnostics
            .iter()
            .find(|d| d.code == "PHY-E005" && d.entity.as_deref() == Some("stiff_pivot"))
            .expect("PHY-E005 must NOT skip joint CFL check when dt > max_dt_s");
        assert_eq!(e005_joint.category, "numerical_instability");
        assert!(e005_joint.limit.get("max_cfl").is_some());

        let e007 = r5
            .diagnostics
            .iter()
            .find(|d| d.code == "PHY-E007")
            .expect("expected PHY-E007");
        assert_eq!(e007.category, "control_rate_mismatch");
        let w005 = r5
            .diagnostics
            .iter()
            .find(|d| d.code == "PHY-W005")
            .expect("expected PHY-W005");
        assert_eq!(w005.category, "actuator_overgain");

        // 4. PHY-W003 / PHY-W004 exact manifest categories
        let mut s_mesh = base_scene();
        let mut mug = box_entity("mug", [0.1, 0.1, 0.1], Some(0.3));
        mug.collider.mode = ColliderMode::Hull;
        mug.mesh_analysis = Some(crate::types::MeshAnalysis {
            vertex_count: 8,
            triangle_count: 12,
            open_boundary_edges: 2,
            non_manifold_edges: 0,
            is_watertight: false,
            has_non_finite: false,
            mesh_volume_m3: 0.001,
            single_hull_volume_m3: 0.002,
            hull_inflation_ratio: 1.0,
            repaired: true,
            mass_props: crate::types::MassProperties {
                volume_m3: 0.001,
                mass_kg: 0.3,
                com: [0.0; 3],
                inertia_com: [[0.001, 0.0, 0.0], [0.0, 0.001, 0.0], [0.0, 0.0, 0.001]],
                principal_inertia: [0.001, 0.001, 0.001],
                is_valid: true,
            },
            hulls: Vec::new(),
            cache_hit: false,
            content_sha256: "test".to_string(),
        });
        s_mesh.entities.push(mug);
        let rm = lint_scene_static(&s_mesh, &cfg);
        assert_eq!(
            rm.diagnostics
                .iter()
                .find(|d| d.code == "PHY-W003")
                .unwrap()
                .category,
            "concave_hull_distortion"
        );
        assert_eq!(
            rm.diagnostics
                .iter()
                .find(|d| d.code == "PHY-W004")
                .unwrap()
                .category,
            "non_watertight_repaired"
        );

        // 5. P1-2: Sandbox check MUST run even when `mesh` is already loaded in memory
        let sandbox_dir =
            std::env::temp_dir().join(format!("actua-lint-sandbox-{}", std::process::id()));
        let outside_dir =
            std::env::temp_dir().join(format!("actua-lint-outside-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&sandbox_dir);
        let _ = std::fs::create_dir_all(&outside_dir);
        let outside_file = outside_dir.join("escape.stl");
        std::fs::write(&outside_file, b"solid x\nendsolid x\n").unwrap();

        let mut s_box = base_scene();
        let mut preloaded = box_entity("preloaded_part", [0.1, 0.1, 0.1], Some(1.0));
        preloaded.primitive = GeometryPrimitive::Mesh {
            path: outside_file.to_string_lossy().into_owned(),
            unit_scale: 1.0,
            repair: false,
            mesh: Some(crate::types::TriangleMesh {
                vertices: vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                ],
                triangles: vec![[0, 1, 2], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
            }),
        };
        s_box.entities.push(preloaded);

        let sandbox_cfg = LintConfig {
            sandbox_roots: vec![sandbox_dir.clone()],
            ..Default::default()
        };
        let rs = lint_scene_static(&s_box, &sandbox_cfg);
        assert!(
            rs.diagnostics
                .iter()
                .any(|d| d.code == "PHY-E006" && d.entity.as_deref() == Some("preloaded_part")),
            "sandbox violation on preloaded mesh must emit PHY-E006: {:?}",
            rs.diagnostics
        );

        let _ = std::fs::remove_dir_all(&sandbox_dir);
        let _ = std::fs::remove_dir_all(&outside_dir);
    }
}
