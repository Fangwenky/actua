// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Deterministic virtual spring-damper drag force law and C1-smooth handoff blending
//! shared across `actua-timeline`, `actua-mj`, `actua-bridge`, `actua-server`, and `actua-mcp`.

use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Default virtual spring-damper stiffness (N/m).
pub const DEFAULT_SPRING_KP: f64 = 120.0;
/// Default virtual spring-damper damping (N*s/m).
pub const DEFAULT_SPRING_KD: f64 = 12.0;
/// Default virtual spring-damper force clamp (N).
pub const DEFAULT_SPRING_MAX_FORCE_N: f64 = 25.0;

/// Validated parameters for the deterministic virtual spring-damper drag applicator.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SpringDamperParams {
    pub target_pos: [f64; 3],
    pub kp: f64,
    pub kd: f64,
    pub max_force_n: f64,
}

impl SpringDamperParams {
    /// Construct and strictly validate virtual spring-damper parameters.
    ///
    /// Enforces:
    /// - finite `target_pos` coordinates
    /// - finite `kp > 0.0`
    /// - finite `kd >= 0.0`
    /// - finite `max_force_n > 0.0`
    pub fn new(target_pos: [f64; 3], kp: f64, kd: f64, max_force_n: f64) -> Result<Self, String> {
        if !target_pos.iter().all(|c| c.is_finite()) {
            return Err(format!("non-finite spring target_pos: {target_pos:?}"));
        }
        if !kp.is_finite() || kp <= 0.0 {
            return Err(format!(
                "invalid spring stiffness kp={kp} (must be finite > 0)"
            ));
        }
        if !kd.is_finite() || kd < 0.0 {
            return Err(format!(
                "invalid spring damping kd={kd} (must be finite >= 0)"
            ));
        }
        if !max_force_n.is_finite() || max_force_n <= 0.0 {
            return Err(format!(
                "invalid spring max_force_n={max_force_n} (must be finite > 0)"
            ));
        }
        Ok(Self {
            target_pos,
            kp,
            kd,
            max_force_n,
        })
    }
}

/// Evaluate deterministic virtual spring-damper force law:
/// `F = k_p * (x_target - x) - k_d * v`, clamped to `|F| <= max_force_n`.
///
/// Rejects any non-finite inputs and never teleports bodies.
pub fn compute_spring_damper_force(
    pos: [f64; 3],
    lin_vel: [f64; 3],
    params: SpringDamperParams,
) -> Result<[f64; 3], String> {
    if !pos.iter().all(|c| c.is_finite()) {
        return Err(format!("non-finite body position: {pos:?}"));
    }
    if !lin_vel.iter().all(|c| c.is_finite()) {
        return Err(format!("non-finite body velocity: {lin_vel:?}"));
    }
    // Re-validate params in case constructed via serde deserialization.
    let p = SpringDamperParams::new(params.target_pos, params.kp, params.kd, params.max_force_n)?;

    let x = DVec3::from_array(pos);
    let v = DVec3::from_array(lin_vel);
    let x_tgt = DVec3::from_array(p.target_pos);
    let mut f = p.kp * (x_tgt - x) - p.kd * v;
    let mag = f.length();
    if !mag.is_finite() {
        return Err("non-finite spring-damper force".to_string());
    }
    if mag > p.max_force_n && mag > 1e-12 {
        f *= p.max_force_n / mag;
    }
    Ok(f.to_array())
}

/// C1-continuous blending curve for `HUMAN_TAKEOVER -> HANDOFF_BLENDING -> POLICY_AUTONOMOUS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HandoffBlendCurve {
    /// Cubic Hermite smoothstep `3t^2 - 2t^3` (zero slope at `t=0` and `t=1`).
    #[default]
    Smoothstep,
    /// Raised cosine `(1 - cos(pi * t)) / 2` (zero slope at `t=0` and `t=1`).
    Cosine,
}

impl HandoffBlendCurve {
    /// Evaluate smooth interpolation factor `alpha(t) in [0, 1]` for normalized progress `t in [0, 1]`.
    #[inline]
    pub fn eval(self, t: f64) -> f64 {
        let u = if t.is_finite() {
            t.clamp(0.0, 1.0)
        } else {
            0.0
        };
        match self {
            Self::Smoothstep => u * u * (3.0 - 2.0 * u),
            Self::Cosine => 0.5 * (1.0 - (std::f64::consts::PI * u).cos()),
        }
    }
}

/// Smoothly blend joint targets `(q_human, g_human)` -> `(q_policy, g_policy)` at progress `t in [0, 1]`.
pub fn blend_handoff_action(
    q_human: &[f64],
    g_human: f64,
    q_policy: &[f64],
    g_policy: f64,
    t: f64,
    curve: HandoffBlendCurve,
) -> (Vec<f64>, f64) {
    let alpha = curve.eval(t);
    let n = q_human.len().max(q_policy.len());
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let a = q_human.get(i).copied().unwrap_or(0.0);
        let b = q_policy.get(i).copied().unwrap_or(a);
        out.push(a + (b - a) * alpha);
    }
    let g = g_human + (g_policy - g_human) * alpha;
    (out, g)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spring_damper_force_law_clamps_and_rejects_invalid_inputs() {
        let p = SpringDamperParams::new([1.0, 0.0, 0.0], 100.0, 10.0, 20.0).unwrap();
        // Unclamped: 100*(1 - 0.9) - 10*(0.2) = 10 - 2 = 8 N
        let f_lin = compute_spring_damper_force([0.9, 0.0, 0.0], [0.2, 0.0, 0.0], p).unwrap();
        assert!((f_lin[0] - 8.0).abs() < 1e-12);
        assert!(f_lin[1].abs() < 1e-12);

        // Clamped: 100*(1 - 0) = 100 N -> clamped to 20 N
        let f_clamp = compute_spring_damper_force([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], p).unwrap();
        assert!((f_clamp[0] - 20.0).abs() < 1e-12);

        // Validation rejections
        assert!(SpringDamperParams::new([f64::NAN, 0.0, 0.0], 100.0, 10.0, 20.0).is_err());
        assert!(SpringDamperParams::new([0.0, 0.0, 0.0], 0.0, 10.0, 20.0).is_err());
        assert!(SpringDamperParams::new([0.0, 0.0, 0.0], -5.0, 10.0, 20.0).is_err());
        assert!(SpringDamperParams::new([0.0, 0.0, 0.0], 100.0, -1.0, 20.0).is_err());
        assert!(SpringDamperParams::new([0.0, 0.0, 0.0], 100.0, 10.0, 0.0).is_err());
        assert!(compute_spring_damper_force([f64::INFINITY, 0.0, 0.0], [0.0; 3], p).is_err());
    }

    #[test]
    fn handoff_blend_curves_have_smooth_endpoints() {
        for curve in [HandoffBlendCurve::Smoothstep, HandoffBlendCurve::Cosine] {
            assert_eq!(curve.eval(0.0), 0.0);
            assert!((curve.eval(0.5) - 0.5).abs() < 1e-12);
            assert!((curve.eval(1.0) - 1.0).abs() < 1e-12);
            // Zero derivative at boundaries: small step near 0 gives O(dt^2) displacement
            assert!(curve.eval(0.01) < 0.001);
            assert!(1.0 - curve.eval(0.99) < 0.001);
        }
    }
}
