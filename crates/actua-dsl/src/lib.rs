// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-dsl`: Actua DSL v0.1 lexer, parser, semantic anchor layout solver,
//! 18 built-in physical materials, and embedded `actua.gbnf` grammar.

pub mod ast;
pub mod compiler;
pub mod lexer;
pub mod loader;
pub mod materials;
pub mod parser;

/// Embedded llama.cpp-compatible GBNF grammar for Actua DSL v0.1.
pub const ACTUA_GBNF: &str = include_str!("../actua.gbnf");

pub use compiler::{
    compile_dsl, compile_program, convert_to_si, look_at_quat, patch_dsl, CompileError,
    CompileOptions,
};
pub use loader::{
    detect_model_kind, load_any_model, AutoStageOptions, LoadedModel, ModelInputKind,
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

    #[test]
    fn binary_expression_non_si_units_do_not_double_convert() {
        let dsl = r#"
world {
  dt: 2ms + 3ms
}
p1 = box(10mm + 20mm, 2cm + 30mm, 1in + 1in)
  | mass(500g + 250g)
  | at(2 * 15mm, 100mm - 40mm, 0.5m)
"#;
        let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
        assert!(
            (scene.world.dt_s - 0.005).abs() < 1e-12,
            "2ms + 3ms must be 0.005s, got {}",
            scene.world.dt_s
        );
        let p1 = scene.find_entity("p1").unwrap();
        match p1.primitive {
            actua_kernel::GeometryPrimitive::Box { size } => {
                assert!(
                    (size[0] - 0.03).abs() < 1e-12,
                    "10mm + 20mm must be 0.03m, got {}",
                    size[0]
                );
                assert!(
                    (size[1] - 0.05).abs() < 1e-12,
                    "2cm + 30mm must be 0.05m, got {}",
                    size[1]
                );
                assert!(
                    (size[2] - 0.0508).abs() < 1e-12,
                    "1in + 1in must be 0.0508m, got {}",
                    size[2]
                );
            }
            _ => panic!("expected box"),
        }
        assert!(
            (p1.mass_override.unwrap() - 0.75).abs() < 1e-12,
            "500g + 250g must be 0.75kg, got {:?}",
            p1.mass_override
        );
        assert!((p1.pose.pos[0] - 0.03).abs() < 1e-12);
        assert!((p1.pose.pos[1] - 0.06).abs() < 1e-12);
    }

    #[test]
    fn joint_accepts_singular_limit_and_resolves_anchor_into_child_local_pos() {
        let dsl = r#"
floor = plane() | mat("concrete")
base = box(0.30m, 0.30m, 0.10m) | static | on(floor.top, at=(0, 0))
arm_link = box(0.08m, 0.08m, 0.40m) | mass(1.2kg) | on(base.top, at=(0, 0))
joint elbow: hinge(base.top, arm_link.bottom, axis=(0, 1, 0), limit=(45deg, -30deg), q0=60deg)
"#;
        let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
        assert_eq!(scene.joints.len(), 1);
        let j = &scene.joints[0];
        assert_eq!(j.name, "elbow");
        assert!((j.limit_min.unwrap() - 45.0_f64.to_radians()).abs() < 1e-9);
        assert!((j.limit_max.unwrap() - (-30.0_f64).to_radians()).abs() < 1e-9);
        assert!((j.initial_q - 60.0_f64.to_radians()).abs() < 1e-9);
        // arm_link.bottom in arm_link local frame is (0, 0, -0.20)
        assert!((j.anchor[0]).abs() < 1e-9);
        assert!((j.anchor[1]).abs() < 1e-9);
        assert!(
            (j.anchor[2] - (-0.20)).abs() < 1e-9,
            "expected local anchor z=-0.20, got {:?}",
            j.anchor
        );
    }

    #[test]
    fn mesh_sandbox_enforced_before_loading_from_disk() {
        let pid = std::process::id();
        let root_dir = std::env::temp_dir().join(format!("actua-dsl-sandbox-in-{pid}"));
        let outside_dir = std::env::temp_dir().join(format!("actua-dsl-sandbox-out-{pid}"));
        let _ = std::fs::remove_dir_all(&root_dir);
        let _ = std::fs::remove_dir_all(&outside_dir);
        std::fs::create_dir_all(&root_dir).unwrap();
        std::fs::create_dir_all(&outside_dir).unwrap();

        let stl_text = "\
solid tetra
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 1 0 0
      vertex 0 1 0
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 0 0 1
      vertex 1 0 0
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 1 0
      vertex 0 0 1
    endloop
  endfacet
  facet normal 1 1 1
    outer loop
      vertex 1 0 0
      vertex 0 0 1
      vertex 0 1 0
    endloop
  endfacet
endsolid tetra
";
        let in_file = root_dir.join("ok.stl");
        let out_file = outside_dir.join("secret.stl");
        std::fs::write(&in_file, stl_text).unwrap();
        std::fs::write(&out_file, stl_text).unwrap();

        // Attempt to load mesh outside sandbox with load_meshes=true -> MUST NOT load
        let out_file_dsl = out_file.to_string_lossy().replace('\\', "/");
        let dsl_out = format!("part = mesh(\"{out_file_dsl}\", unit=\"m\") | at(0, 0, 0.5m)\n");
        let opts = CompileOptions {
            sandbox_roots: vec![root_dir.clone()],
            cache_dir: Some(root_dir.join(".actua-cache")),
            load_meshes: true,
            ..Default::default()
        };
        let scene_out = compile_dsl(&dsl_out, &opts).unwrap();
        let part_out = scene_out.find_entity("part").unwrap();
        assert!(
            part_out.mesh_analysis.is_none(),
            "outside-sandbox mesh must NOT be loaded or analyzed"
        );
        if let actua_kernel::GeometryPrimitive::Mesh { ref mesh, .. } = part_out.primitive {
            assert!(mesh.is_none(), "outside-sandbox mesh must remain None");
        } else {
            panic!("expected Mesh primitive");
        }
        let lint_out = actua_kernel::lint_scene_static(
            &scene_out,
            &actua_kernel::LintConfig {
                sandbox_roots: vec![root_dir.clone()],
                ..Default::default()
            },
        );
        assert!(lint_out.error_codes().contains(&"PHY-E006"));

        // Mesh inside sandbox loads cleanly
        let in_file_dsl = in_file.to_string_lossy().replace('\\', "/");
        let dsl_in = format!("part = mesh(\"{in_file_dsl}\", unit=\"m\") | at(0, 0, 0.5m)\n");
        let scene_in = compile_dsl(&dsl_in, &opts).unwrap();
        let part_in = scene_in.find_entity("part").unwrap();
        assert!(part_in.mesh_analysis.is_some());

        // Windows drive-relative paths (e.g. `C:foo`, `d:bar/baz`) are rejected upfront on all OSes
        for drive_rel in ["C:ok.stl", "d:sub/secret.stl"] {
            let dsl_dr = format!("part = mesh(\"{drive_rel}\", unit=\"m\") | at(0, 0, 0.5m)\n");
            let scene_dr = compile_dsl(
                &dsl_dr,
                &CompileOptions {
                    base_dir: Some(root_dir.clone()),
                    ..opts.clone()
                },
            )
            .unwrap();
            let part_dr = scene_dr.find_entity("part").unwrap();
            assert!(
                part_dr.mesh_analysis.is_none(),
                "drive-relative path '{drive_rel}' must not load"
            );
            let lint_dr = actua_kernel::lint_scene_static(
                &scene_dr,
                &actua_kernel::LintConfig {
                    sandbox_roots: vec![root_dir.clone()],
                    ..Default::default()
                },
            );
            assert!(
                lint_dr.error_codes().contains(&"PHY-E006"),
                "expected PHY-E006 for drive-relative path '{drive_rel}', got {:?}",
                lint_dr.diagnostics
            );
        }

        let _ = std::fs::remove_dir_all(&root_dir);
        let _ = std::fs::remove_dir_all(&outside_dir);
    }

    #[test]
    fn lexer_handles_multibyte_utf8_escape_and_parser_guards_recursion_depth() {
        // P2-1: backslash followed by multi-byte UTF-8 character must not panic
        let dsl = "box_a = box(1m, 1m, 1m) | mat(\"caf\\é\\中\")\n";
        let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
        assert_eq!(scene.find_entity("box_a").unwrap().material.name, "café中");

        // P2-2: deeply nested parens and unary chains return clean ParseError instead of stack overflow
        let deep_parens = format!("param x = {}1{}\n", "(".repeat(300), ")".repeat(300));
        assert!(
            matches!(parse_dsl(&deep_parens), Err(ParseError::Syntax { .. })),
            "deeply nested parens must return ParseError::Syntax"
        );

        let deep_unary = format!("param x = {}1\n", "-".repeat(300));
        assert!(
            matches!(parse_dsl(&deep_unary), Err(ParseError::Syntax { .. })),
            "deeply nested unary ops must return ParseError::Syntax"
        );
    }

    #[test]
    fn robot_xml_nested_escape_and_invalid_files_emit_explicit_phy_e006() {
        let pid = std::process::id();
        let root_dir = std::env::temp_dir().join(format!("actua-dsl-robot-p0-p2-{pid}"));
        let _ = std::fs::remove_dir_all(&root_dir);
        std::fs::create_dir_all(&root_dir).unwrap();

        let opts = CompileOptions {
            sandbox_roots: vec![root_dir.clone()],
            base_dir: Some(root_dir.clone()),
            load_meshes: true,
            ..Default::default()
        };
        let lint_cfg = actua_kernel::LintConfig {
            sandbox_roots: vec![root_dir.clone()],
            ..Default::default()
        };

        // P0-1: Nested <include file="/etc/passwd"/> inside sandboxed robot XML -> PHY-E006
        std::fs::write(
            root_dir.join("evil_inc.xml"),
            "<mujoco><include file=\"/etc/passwd\"/><worldbody/></mujoco>",
        )
        .unwrap();
        let s_evil =
            compile_dsl("arm = robot(\"evil_inc.xml\", format=\"mjcf\")\n", &opts).unwrap();
        assert!(
            s_evil
                .find_entity("arm")
                .unwrap()
                .robot
                .as_ref()
                .unwrap()
                .load_error
                .is_some(),
            "nested /etc/passwd include must record explicit load_error"
        );
        let r_evil = actua_kernel::lint_scene_static(&s_evil, &lint_cfg);
        assert!(
            r_evil.error_codes().contains(&"PHY-E006"),
            "expected PHY-E006 for nested include escape, got {:?}",
            r_evil.diagnostics
        );

        // P2-1a: Directory path passed to robot() -> PHY-E006 (never silent fallback)
        std::fs::create_dir_all(root_dir.join("robot_dir")).unwrap();
        let s_dir = compile_dsl("arm = robot(\"robot_dir\", format=\"urdf\")\n", &opts).unwrap();
        let r_dir = actua_kernel::lint_scene_static(&s_dir, &lint_cfg);
        assert!(
            r_dir.error_codes().contains(&"PHY-E006"),
            "expected PHY-E006 for directory robot path, got {:?}",
            r_dir.diagnostics
        );

        // P2-1b: Non-UTF-8 robot XML -> PHY-E006
        std::fs::write(root_dir.join("non_utf8.xml"), [0xFFu8, 0xFE, 0xC0, 0xAF]).unwrap();
        let s_utf8 =
            compile_dsl("arm = robot(\"non_utf8.xml\", format=\"mjcf\")\n", &opts).unwrap();
        let r_utf8 = actua_kernel::lint_scene_static(&s_utf8, &lint_cfg);
        assert!(
            r_utf8.error_codes().contains(&"PHY-E006"),
            "expected PHY-E006 for non-UTF-8 robot XML, got {:?}",
            r_utf8.diagnostics
        );

        // P2-1c: >16 MiB robot XML -> PHY-E006
        {
            let f = std::fs::File::create(root_dir.join("oversize.xml")).unwrap();
            f.set_len((actua_kernel::MAX_ROBOT_XML_FILE_BYTES as u64) + 1)
                .unwrap();
        }
        let s_big = compile_dsl("arm = robot(\"oversize.xml\", format=\"mjcf\")\n", &opts).unwrap();
        let r_big = actua_kernel::lint_scene_static(&s_big, &lint_cfg);
        assert!(
            r_big.error_codes().contains(&"PHY-E006"),
            "expected PHY-E006 for >16 MiB robot XML, got {:?}",
            r_big.diagnostics
        );

        let _ = std::fs::remove_dir_all(&root_dir);
    }

    #[test]
    fn dsl_v02_on_top_of_robot_block_assembly_and_weld_compile_cleanly() {
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let src = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  seed: 42
}
floor = plane() | mat("concrete")
table = box(1.2m, 0.8m, 0.75m) | static | mat("wood") | on_top_of(floor)

robot "panda" {
  source: "examples/robots/franka_emika_panda/panda.xml"
  keyframe: "home"
  mount_on: "table"
  base_pos: (-0.30m, 0.0, 0.0)
}

assembly "fixture_stand" {
  place: on_top_of("table", offset=(0.25m, 0.0, 0.0))
  static: true
  part base_plate = box(0.24m, 0.18m, 0.02m) | mat("aluminum") | at(0, 0, 0.01m)
  part pillar     = cyl(0.025m, 0.20m)       | mat("steel")    | on_top_of(base_plate)
}

lid = box(0.12m, 0.10m, 0.015m) | mat("pla") | on_top_of(fixture_stand.pillar)
joint lid_hinge : hinge(fixture_stand.pillar.top, lid.back, axis=(0, 1, 0), range=(0deg, 110deg), damping=0.4)
block_a = box(0.05m, 0.05m, 0.05m) | mat("steel") | resting_on(table, offset=(0.0, 0.2m, 0.0))
joint lock_a : weld(table, block_a)
"#;
        let opts = CompileOptions {
            base_dir: Some(repo_root.clone()),
            sandbox_roots: vec![repo_root],
            load_meshes: true,
            ..Default::default()
        };
        let scene = compile_dsl(src, &opts).expect("compile DSL v0.2");

        // Table top is at z = 0.75m; panda base seated cleanly on table.top (< 0.5mm error)
        let table = scene.find_entity("table").expect("table entity");
        assert!((table.pose.pos[2] - 0.375).abs() < 5e-4);
        let panda = scene.find_entity("panda").expect("panda entity");
        assert!((panda.pose.pos[2] - 0.75).abs() < 5e-4);
        assert_eq!(
            panda.robot.as_ref().unwrap().initial_pose_name.as_deref(),
            Some("home")
        );

        // Composite assembly compiled with 2 sub-parts & seated flush on table.top
        let stand = scene.find_entity("fixture_stand").expect("fixture_stand");
        match &stand.primitive {
            actua_kernel::GeometryPrimitive::Assembly { parts } => {
                assert_eq!(parts.len(), 2);
                assert_eq!(parts[0].name, "base_plate");
                assert_eq!(parts[1].name, "pillar");
            }
            other => panic!("expected Assembly primitive, got {other:?}"),
        }
        assert!(scene.anchors.contains_key("fixture_stand.pillar.top"));

        // Lid seated cleanly on top of fixture_stand.pillar (table 0.75 + plate 0.02 + pillar 0.20 + lid_half 0.0075 = 0.9775m)
        let lid = scene.find_entity("lid").expect("lid");
        assert!(
            (lid.pose.pos[2] - 0.9775).abs() < 1e-3,
            "lid seated z={}",
            lid.pose.pos[2]
        );

        // Both hinge and weld joints compiled
        assert!(scene
            .joints
            .iter()
            .any(|j| j.name == "lid_hinge" && j.kind == actua_kernel::JointKind::Hinge));
        assert!(scene
            .joints
            .iter()
            .any(|j| j.name == "lock_a" && j.kind == actua_kernel::JointKind::Weld));

        // GBNF grammar synced with v0.2 keywords
        for kw in [
            "robot-stmt",
            "assembly-stmt",
            "on_top_of",
            "resting_on",
            "weld",
        ] {
            assert!(
                ACTUA_GBNF.contains(kw),
                "actua.gbnf missing DSL v0.2 rule '{kw}'"
            );
        }
    }

    #[test]
    fn p0_1_probe_robot_base_min_z_handles_short_and_malformed_xml_vectors_without_panic() {
        let tmp =
            std::env::temp_dir().join(format!("actua-p0-1-short-xml-vec-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        let cases = [
            (
                "sphere_1elem.xml",
                r#"<mujoco model="s1"><worldbody><body name="base"><geom type="sphere" size="0.05"/></body></worldbody></mujoco>"#,
                0.05_f64,
            ),
            (
                "cyl_2elem.xml",
                r#"<mujoco model="c2"><worldbody><body name="base"><geom type="cylinder" size="0.04 0.12"/></body></worldbody></mujoco>"#,
                0.12_f64,
            ),
            (
                "capsule_2elem.xml",
                r#"<mujoco model="cap2"><worldbody><body name="base"><geom type="capsule" size="0.03 0.07"/></body></worldbody></mujoco>"#,
                0.10_f64,
            ),
            (
                "malformed_short_box_and_pos.xml",
                r#"<mujoco model="bad"><worldbody><body name="base"><geom type="box" pos="0.1 0.2" size="0.05"/><geom type="box" pos="0.1" size="0.05 0.06"/><geom type="sphere" pos="0.0" size="bad"/><geom type="cylinder" size="0.08"/></body></worldbody></mujoco>"#,
                0.08_f64,
            ),
        ];

        let opts = CompileOptions {
            base_dir: Some(tmp.clone()),
            cache_dir: Some(tmp.join(".actua-cache")),
            sandbox_roots: vec![std::fs::canonicalize(&tmp).unwrap()],
            load_meshes: true,
            ..Default::default()
        };

        for (fname, xml, expected_lift) in cases {
            std::fs::write(tmp.join(fname), xml).unwrap();
            let dsl = format!(
                r#"
world {{ gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }}
table = box(1m, 1m, 0.5m) | static | at(0, 0, 0.25m)
bot = robot("{fname}", format="mjcf") | on_top_of(table, at=(0, 0))
"#
            );
            let scene = compile_dsl(&dsl, &opts)
                .unwrap_or_else(|e| panic!("case '{fname}' failed to compile: {e}"));
            let bot = scene.find_entity("bot").expect("bot entity");
            assert!(
                (bot.pose.pos[2] - (0.5 + expected_lift)).abs() < 5e-4,
                "case '{fname}': expected z={} (+0.15mm clearance), got {}",
                0.5 + expected_lift,
                bot.pose.pos[2]
            );
        }

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
