// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-dsl`: Actua DSL v0.1 lexer, parser, semantic anchor layout solver,
//! 18 built-in physical materials, and embedded `actua.gbnf` grammar.

pub mod ast;
pub mod compiler;
pub mod lexer;
pub mod materials;
pub mod parser;

/// Embedded llama.cpp-compatible GBNF grammar for Actua DSL v0.1.
pub const ACTUA_GBNF: &str = include_str!("../actua.gbnf");

pub use compiler::{
    compile_dsl, compile_program, convert_to_si, look_at_quat, patch_dsl, CompileError,
    CompileOptions,
};
pub use materials::{builtin_materials, lookup_material};
pub use parser::{parse_dsl, ParseError};

#[cfg(test)]
mod tests {
    use super::*;
    use actua_kernel::{ColliderMode, Integrator};
    use glam::{DQuat, DVec3};

    const SCENARIO_A_DSL: &str = r#"
# Scenario A: Ramp slider friction and elastic bumper impact
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

param slope_deg = 25deg range(10deg .. 45deg)
param block_mu  = 0.25  range(0.05 .. 0.80)

floor = plane() | mat("concrete")

ramp = ramp(length=1.6m, width=0.4m, angle=slope_deg)
  | static
  | mat("wood", mu=0.30)
  | on(floor.top, at=(0, 0))

bumper = box(0.04m, 0.40m, 0.12m)
  | static
  | mat("rubber", restitution=0.65)
  | mount(ramp.bottom_edge, offset=(0.02m, 0, 0.06m))
  | probe(contact_force, impulse)

slider = box(0.12m, 0.10m, 0.08m)
  | mat("aluminum", mu=block_mu)
  | mass(0.5kg)
  | on(ramp.slope, along=0.20m)
  | probe(pos, vel, energy, contact_force)

goal hit_bumper: contact(slider, bumper)
goal settled:    speed(slider) < 0.01 m/s hold(0.5s)
"#;

    const SCENARIO_B_DSL: &str = r#"
# Scenario B: External STL part CoM and drop stability test
world {
  gravity: -9.81 m/s^2
  dt: 1ms
  solver_iters: 80
  seed: 101
}

param drop_height = 0.80m range(0.10m .. 2.00m)
param drop_pitch  = 15deg range(0deg .. 90deg)

test_plate = box(1.5m, 1.5m, 0.05m)
  | static
  | mat("steel", mu=0.45, restitution=0.20)
  | at(0, 0, -0.025m)
  | probe(contact_force)

bracket = mesh("assets/l_bracket.stl", unit="mm", repair="auto")
  | mat("pla", density=1240 kg/m^3, mu=0.35, restitution=0.18)
  | collider("coacd", max_hulls=16, threshold=0.04)
  | on(test_plate.top, offset=(0, 0, drop_height))
  | rot(ry=drop_pitch, rx=5deg)
  | probe(com, inertia, pos, vel, ang_vel, contact_force, peak_accel, upright_angle)

goal landed_stable:  speed(bracket) < 0.02 m/s and ang_speed(bracket) < 0.1 rad/s hold(0.4s)
goal upright_ok:     angle(bracket.up, world.up) < 20deg
goal impact_safe:    peak_accel(bracket) < 785 m/s^2
"#;

    const SCENARIO_C_DSL: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  control_rate: 50Hz
  seed: 2026
}

floor = plane() | mat("concrete")
table = box(1.20m, 0.80m, 0.75m)
  | static
  | mat("wood", mu=0.50)
  | on(floor.top, at=(0, 0))

arm = robot("builtin://so_arm100", format="mjcf")
  | mount(table.top, offset=(-0.30m, 0, 0))
  | pose("home")
  | actuator(mode="joint_pos", kp=80, kd=8, max_torque=12 N*m)
  | probe(qpos, qvel, qfrc, ee_pose)

cam_wrist = camera(res=(224, 224), fov=65deg, channels=["rgb", "depth"], near=0.03m, far=1.5m)
  | mount(arm.wrist_cam_mount, offset=(0, 0, 0.01m))

cam_front = camera(res=(320, 240), fov=55deg, channels=["rgb", "depth"])
  | at(0.65m, 0.0, 1.30m)
  | facing(table.top, offset=(0.05m, 0, 0.08m))

target_zone = region_circle(radius=0.08m)
  | on(table.top, offset=(0.12m, 0.18m, 0))

goal lifted: cup.pos.z > table.top.z + 0.12m hold(0.5s)
"#;

    #[test]
    fn parses_and_compiles_scenario_a_with_semantic_anchors() {
        let scene = compile_dsl(SCENARIO_A_DSL, &CompileOptions::default()).unwrap();
        assert_eq!(scene.world.dt_s, 0.002);
        assert_eq!(scene.world.integrator, Integrator::Rk4);
        assert_eq!(scene.world.seed, 42);
        assert_eq!(scene.params.len(), 2);
        assert_eq!(scene.entities.len(), 4);
        assert_eq!(scene.goals.len(), 2);
        assert!(scene.unresolved_refs.is_empty());

        let slider = scene.find_entity("slider").unwrap();
        assert_eq!(slider.mass_override, Some(0.5));
        assert!((slider.material.mu_slide - 0.25).abs() < 1e-12);

        // Verify slider orientation matches 25deg ramp slope normal
        let q = DQuat::from_xyzw(
            slider.pose.quat[1],
            slider.pose.quat[2],
            slider.pose.quat[3],
            slider.pose.quat[0],
        );
        let slider_up = q * DVec3::Z;
        let expected_n = DVec3::new(
            25.0_f64.to_radians().sin(),
            0.0,
            25.0_f64.to_radians().cos(),
        );
        assert!(
            slider_up.distance(expected_n) < 1e-9,
            "slider up {slider_up:?} must align with ramp slope normal {expected_n:?}"
        );
        assert!(slider.pose.pos[2] > 0.5, "slider must sit near top of ramp");
    }

    #[test]
    fn parses_and_compiles_scenario_b_and_c_and_facing() {
        let sb = compile_dsl(SCENARIO_B_DSL, &CompileOptions::default()).unwrap();
        assert_eq!(sb.world.dt_s, 0.001);
        assert_eq!(sb.world.solver_iters, 80);
        let bracket = sb.find_entity("bracket").unwrap();
        assert_eq!(bracket.collider.mode, ColliderMode::Coacd);
        assert_eq!(bracket.collider.max_hulls, 16);
        assert!((bracket.pose.pos[2] - 0.8001).abs() < 1e-4);
        assert_eq!(sb.goals.len(), 3);
        assert_eq!(sb.goals[0].hold_s, Some(0.4));

        // Scenario C: verify facing() aims cam_front -Z axis directly at table.top + offset
        let sc = compile_dsl(SCENARIO_C_DSL, &CompileOptions::default()).unwrap();
        assert_eq!(sc.world.control_rate_hz, Some(50.0));
        let cam = sc.find_entity("cam_front").unwrap();
        let cam_q = DQuat::from_xyzw(
            cam.pose.quat[1],
            cam.pose.quat[2],
            cam.pose.quat[3],
            cam.pose.quat[0],
        );
        let look_dir = cam_q * (-DVec3::Z);
        let target = DVec3::new(0.05, 0.0, 0.7501 + 0.08);
        let expected_dir = (target - DVec3::from_array(cam.pose.pos)).normalize();
        assert!(
            look_dir.dot(expected_dir) > 0.9999,
            "cam_front look_dir={look_dir:?} expected={expected_dir:?}"
        );
    }

    #[test]
    fn builtin_materials_count_and_properties() {
        let mats = builtin_materials();
        assert!(
            mats.len() >= 15,
            "PRD requires >= 15 built-in materials, found {}",
            mats.len()
        );
        for name in [
            "steel", "wood", "rubber", "pla", "ceramic", "aluminum", "concrete", "ptfe", "teflon",
        ] {
            let m = lookup_material(name).unwrap_or_else(|| panic!("missing material '{name}'"));
            assert!(m.density_kg_m3 > 0.0);
            assert!(m.mu_slide > 0.0);
        }
    }

    #[test]
    fn degrees_default_and_explicit_radians_supported() {
        let dsl = r#"
a = box(0.1m, 0.1m, 0.1m) | rot(0, 90, 0)
b = box(0.1m, 0.1m, 0.1m) | rot(ry=1.5707963267948966rad)
"#;
        let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
        let qa = scene.find_entity("a").unwrap().pose.quat;
        let qb = scene.find_entity("b").unwrap().pose.quat;
        for k in 0..4 {
            assert!((qa[k] - qb[k]).abs() < 1e-9);
        }
    }

    #[test]
    fn embedded_actua_gbnf_contains_all_core_rules() {
        assert!(!ACTUA_GBNF.trim().is_empty());
        for rule in [
            "root",
            "world-stmt",
            "param-stmt",
            "entity-stmt",
            "primitive",
            "modifier",
            "joint-stmt",
            "goal-stmt",
            "unit-suffix",
            "compound-unit",
        ] {
            assert!(
                ACTUA_GBNF.contains(rule),
                "actua.gbnf missing rule '{rule}'"
            );
        }
    }
}
