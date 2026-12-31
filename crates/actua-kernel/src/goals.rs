// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Accurate Actua DSL goal predicate evaluator shared by `actua-mcp` and `actua-server`.
//!
//! Strictly returns `false` for unknown or unparseable predicates (no false positives).

use crate::kernel::{BodyState, ContactRecord};
use std::collections::{BTreeMap, BTreeSet};

/// Validate that a quaternion has finite components and non-zero norm (`>= 1e-6`),
/// returning the normalized unit quaternion.
pub fn validate_and_normalize_quat(q: [f64; 4]) -> Result<[f64; 4], String> {
    if !q.iter().all(|c| c.is_finite()) {
        return Err(format!("quaternion contains non-finite component: {q:?}"));
    }
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !norm.is_finite() || norm < 1e-6 {
        return Err(format!(
            "quaternion norm ({norm:.3e}) is too close to zero: {q:?}"
        ));
    }
    Ok([q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm])
}

/// Snapshot of physical state used to evaluate DSL goal predicates accurately.
pub struct GoalEvalContext<'a> {
    pub bodies: &'a [BodyState],
    pub contacts: &'a [ContactRecord],
    pub historical_contact_pairs: &'a BTreeSet<(String, String)>,
    pub peak_accel_mps2: &'a BTreeMap<String, f64>,
}

/// Evaluate a canonical Actua DSL goal expression (`and`, `or`, `contact`, `speed`,
/// `ang_speed`, `angle`, `peak_accel`, comparisons).
///
/// Unknown or malformed expressions strictly return `false`.
pub fn evaluate_goal_expression(expr: &str, ctx: &GoalEvalContext<'_>) -> bool {
    let trimmed = expr.trim();
    if trimmed.is_empty() {
        return false;
    }

    // Split top-level ` or `
    let or_parts = split_top_level_keyword(trimmed, "or");
    if or_parts.len() > 1 {
        return or_parts.iter().any(|p| evaluate_goal_expression(p, ctx));
    }

    // Split top-level ` and `
    let and_parts = split_top_level_keyword(trimmed, "and");
    if and_parts.len() > 1 {
        return and_parts.iter().all(|p| evaluate_goal_expression(p, ctx));
    }

    // Contact predicate: `contact(entity_a, entity_b)`
    if let Some(inner) = strip_call(trimmed, "contact") {
        let parts: Vec<&str> = inner.split(',').map(str::trim).collect();
        if parts.len() != 2 || parts[0].is_empty() || parts[1].is_empty() {
            return false;
        }
        let a = parts[0];
        let b = parts[1];
        let active_match = ctx
            .contacts
            .iter()
            .any(|c| (c.body_a == a && c.body_b == b) || (c.body_a == b && c.body_b == a));
        if active_match {
            return true;
        }
        let key = canonical_pair(a, b);
        return ctx.historical_contact_pairs.contains(&key);
    }

    // Comparison predicates: `<lhs> <op> <rhs>`
    if let Some((lhs, op, rhs)) = split_comparison(trimmed) {
        let Some(lhs_val) = eval_metric(lhs, ctx) else {
            return false;
        };
        let Some(rhs_val) = parse_quantity(rhs, lhs) else {
            return false;
        };
        return match op {
            "<" => lhs_val < rhs_val,
            "<=" => lhs_val <= rhs_val,
            ">" => lhs_val > rhs_val,
            ">=" => lhs_val >= rhs_val,
            "==" => (lhs_val - rhs_val).abs() <= 1e-6,
            "!=" => (lhs_val - rhs_val).abs() > 1e-6,
            _ => false,
        };
    }

    // Unknown predicate -> strictly false (never false-positive!)
    false
}

pub fn canonical_pair(a: &str, b: &str) -> (String, String) {
    if a <= b {
        (a.to_string(), b.to_string())
    } else {
        (b.to_string(), a.to_string())
    }
}

fn eval_metric(lhs: &str, ctx: &GoalEvalContext<'_>) -> Option<f64> {
    let lhs = lhs.trim();
    if let Some(ent) = strip_call(lhs, "speed") {
        let b = ctx.bodies.iter().find(|b| b.name == ent.trim())?;
        return Some((b.lin_vel[0].powi(2) + b.lin_vel[1].powi(2) + b.lin_vel[2].powi(2)).sqrt());
    }
    if let Some(ent) = strip_call(lhs, "ang_speed") {
        let b = ctx.bodies.iter().find(|b| b.name == ent.trim())?;
        return Some((b.ang_vel[0].powi(2) + b.ang_vel[1].powi(2) + b.ang_vel[2].powi(2)).sqrt());
    }
    if let Some(inner) = strip_call(lhs, "angle") {
        let parts: Vec<&str> = inner.split(',').map(str::trim).collect();
        if parts.len() == 2 {
            let ent = parts[0].split('.').next()?.trim();
            let b = ctx.bodies.iter().find(|b| b.name == ent)?;
            let deg = b.up_world[2].clamp(-1.0, 1.0).acos().to_degrees();
            return Some(deg);
        }
    }
    if let Some(ent) = strip_call(lhs, "peak_accel") {
        let ent = ent.trim();
        if let Some(&val) = ctx.peak_accel_mps2.get(ent) {
            return Some(val);
        }
        // Only return 0.0 if the named entity actually exists in the scene
        if ctx.bodies.iter().any(|b| b.name == ent) {
            return Some(0.0);
        }
    }
    // Support dotted position components like `cup.pos.z` or `cup.com.z`
    let parts: Vec<&str> = lhs.split('.').map(str::trim).collect();
    if parts.len() == 3 && matches!(parts[1], "pos" | "com") {
        let b = ctx.bodies.iter().find(|b| b.name == parts[0])?;
        let vec = if parts[1] == "com" { b.com } else { b.pos };
        return match parts[2] {
            "x" => Some(vec[0]),
            "y" => Some(vec[1]),
            "z" => Some(vec[2]),
            _ => None,
        };
    }
    None
}

fn parse_quantity(rhs: &str, lhs_hint: &str) -> Option<f64> {
    let s = rhs.trim();
    // Extract leading float and optional unit suffix
    let mut split_at = 0usize;
    for (idx, ch) in s.char_indices() {
        if ch.is_ascii_digit() || matches!(ch, '.' | '+' | '-' | 'e' | 'E') {
            split_at = idx + ch.len_utf8();
        } else {
            break;
        }
    }
    if split_at == 0 {
        return None;
    }
    let val: f64 = s[..split_at].parse().ok()?;
    if !val.is_finite() {
        return None;
    }
    let unit = s[split_at..].trim();
    if lhs_hint.trim_start().starts_with("angle(") {
        return Some(if unit == "rad" { val.to_degrees() } else { val });
    }
    match unit {
        "" | "m/s" | "rad/s" | "m/s^2" | "m" | "s" | "deg" => Some(val),
        "deg/s" => Some(val.to_radians()),
        "mm" => Some(val * 0.001),
        "cm" => Some(val * 0.01),
        "ms" => Some(val * 0.001),
        "rad" => Some(val),
        _ => None,
    }
}

fn strip_call<'a>(s: &'a str, fn_name: &str) -> Option<&'a str> {
    let rest = s.strip_prefix(fn_name)?.trim_start();
    let rest = rest.strip_prefix('(')?;
    let inner = rest.strip_suffix(')')?;
    Some(inner)
}

fn split_comparison(s: &str) -> Option<(&str, &str, &str)> {
    let mut depth = 0i32;
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'(' => depth += 1,
            b')' => depth -= 1,
            _ if depth == 0 => {
                for op in ["<=", ">=", "==", "!=", "<", ">"] {
                    if s[i..].starts_with(op) {
                        return Some((&s[..i], op, &s[i + op.len()..]));
                    }
                }
            }
            _ => {}
        }
        i += 1;
    }
    None
}

fn split_top_level_keyword<'a>(s: &'a str, kw: &str) -> Vec<&'a str> {
    let mut out = Vec::new();
    let mut depth = 0i32;
    let mut start = 0usize;
    let bytes = s.as_bytes();
    let kw_len = kw.len();
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'(' => depth += 1,
            b')' => depth -= 1,
            _ if depth == 0 && i + kw_len <= bytes.len() && &s[i..i + kw_len] == kw => {
                let prev_ws = i > 0 && bytes[i - 1].is_ascii_whitespace();
                let next_ws = i + kw_len < bytes.len() && bytes[i + kw_len].is_ascii_whitespace();
                if prev_ws && next_ws {
                    out.push(s[start..i].trim());
                    start = i + kw_len;
                    i += kw_len;
                    continue;
                }
            }
            _ => {}
        }
        i += 1;
    }
    out.push(s[start..].trim());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_evaluator_exact_pairs_thresholds_and_unknown_false() {
        let bodies = vec![BodyState {
            name: "slider".into(),
            pos: [0.5, 0.0, 0.1],
            quat: [1.0, 0.0, 0.0, 0.0],
            lin_vel: [0.005, 0.0, 0.0],
            ang_vel: [0.0, 0.02, 0.0],
            mass_kg: 0.5,
            com: [0.5, 0.0, 0.1],
            up_world: [0.0, 0.0, 1.0],
        }];
        let contacts = vec![ContactRecord {
            geom_a: "slider_geom".into(),
            geom_b: "ramp_geom".into(),
            body_a: "slider".into(),
            body_b: "ramp".into(),
            dist_m: -0.0001,
            pos: [0.5, 0.0, 0.06],
            normal: [0.0, 0.0, 1.0],
            normal_force_n: 5.0,
            tangent_force_n: 0.5,
        }];
        let hist = BTreeSet::new();
        let mut peak_acc = BTreeMap::new();
        peak_acc.insert("slider".into(), 120.0);
        let ctx = GoalEvalContext {
            bodies: &bodies,
            contacts: &contacts,
            historical_contact_pairs: &hist,
            peak_accel_mps2: &peak_acc,
        };

        assert!(evaluate_goal_expression("contact(slider, ramp)", &ctx));
        assert!(!evaluate_goal_expression("contact(slider, bumper)", &ctx));
        assert!(evaluate_goal_expression("speed(slider) < 0.01 m/s", &ctx));
        assert!(!evaluate_goal_expression("speed(slider) < 0.001 m/s", &ctx));
        assert!(evaluate_goal_expression(
            "speed(slider) < 0.02 m/s and ang_speed(slider) < 0.1 rad/s",
            &ctx
        ));
        assert!(evaluate_goal_expression(
            "angle(slider.up, world.up) < 20deg",
            &ctx
        ));
        assert!(evaluate_goal_expression(
            "peak_accel(slider) < 785 m/s^2",
            &ctx
        ));
        // Unknown / malformed predicates MUST return false
        assert!(!evaluate_goal_expression(
            "within(cup.com, target_zone)",
            &ctx
        ));
        assert!(!evaluate_goal_expression("bogus_predicate(x)", &ctx));
    }

    #[test]
    fn quat_validation_rejects_nan_inf_zero_and_normalizes_valid() {
        assert!(validate_and_normalize_quat([0.0, 0.0, 0.0, 0.0]).is_err());
        assert!(validate_and_normalize_quat([f64::NAN, 0.0, 0.0, 1.0]).is_err());
        assert!(validate_and_normalize_quat([f64::INFINITY, 0.0, 0.0, 0.0]).is_err());
        let norm = validate_and_normalize_quat([2.0, 0.0, 0.0, 0.0]).unwrap();
        assert!((norm[0] - 1.0).abs() < 1e-12);
    }
}
