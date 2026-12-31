// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! End-to-end 100x bit-exact determinism, branch fork, A/B comparison,
//! physical cherry-pick, and `observe(detail="summary")` aggregator tests
//! running on real MuJoCo 4.2.0 (`actua-mj`) + `actua-dsl` + `actua-timeline`.

use actua_dsl::{compile_dsl, CompileOptions};
use actua_kernel::SimKernel;
use actua_mj::MuJoCoKernel;
use actua_timeline::{
    ActorKind, ArbiterState, InterventionEvent, InterventionKind, InterventionPayload,
    TimelineStore, DEFAULT_HANDOFF_BLENDING_MS,
};

const SCENARIO_A_RAMP: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

param slope_deg = 25deg range(10deg .. 45deg)
param block_mu  = 0.15  range(0.05 .. 0.80)

floor = plane() | mat("concrete")

ramp = ramp(length=1.6m, width=0.4m, angle=slope_deg)
  | static
  | mat("wood", mu=0.15)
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

#[test]
fn determinism_100x_bit_exact_with_interventions_on_mujoco_4_2() {
    let scene = compile_dsl(SCENARIO_A_RAMP, &CompileOptions::default()).unwrap();
    let mut base_kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = base_kernel.provenance();
    assert!(
        prov.version.starts_with("4.2."),
        "must run on real MuJoCo 4.2.x, got {}",
        prov.version
    );

    let mut store = TimelineStore::new(64, 100);
    let root = store.register_root(SCENARIO_A_RAMP, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut base_kernel)
        .unwrap();

    // Schedule deterministic interventions at exact integer steps
    let interventions = vec![
        InterventionEvent {
            event_id: 0,
            step: 30,
            actor: ActorKind::Agent,
            kind: InterventionKind::ApplyImpulse,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::ApplyWrench {
                force: [1.5, 0.0, 0.0],
                torque: [0.0, 0.0, 0.0],
                duration_steps: 5,
            },
        },
        InterventionEvent {
            event_id: 0,
            step: 80,
            actor: ActorKind::HumanViewport,
            kind: InterventionKind::SetParam,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::SetFriction {
                friction: [0.22, 0.005, 0.0001],
            },
        },
    ];

    let head = store
        .advance_branch("main", 250, interventions, &mut base_kernel)
        .unwrap();
    let recorded_node = store.nodes.get(&head).unwrap().clone();

    // Replay 100 independent times from CompiledRoot on real MuJoCo 4.2.0
    let baseline = store
        .replay_branch("main", MuJoCoKernel::from_scene)
        .unwrap();

    assert_eq!(
        baseline.state_hash, recorded_node.state_hash,
        "replayed state hash must match original branch execution bit-for-bit"
    );

    let baseline_qpos_bits: Vec<u64> = baseline.qpos.iter().map(|v| v.to_bits()).collect();
    let baseline_qvel_bits: Vec<u64> = baseline.qvel.iter().map(|v| v.to_bits()).collect();

    for run_idx in 1..100 {
        let replay = store
            .replay_branch("main", MuJoCoKernel::from_scene)
            .unwrap();

        assert_eq!(
            replay.final_state.bytes, baseline.final_state.bytes,
            "run #{run_idx}: raw mj_getState bytes diverged"
        );
        assert_eq!(
            replay.state_hash, baseline.state_hash,
            "run #{run_idx}: state SHA-256 hash diverged"
        );
        assert_eq!(
            replay.telemetry_hash, baseline.telemetry_hash,
            "run #{run_idx}: telemetry summary SHA-256 hash diverged"
        );
        assert_eq!(
            replay.qpos.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            baseline_qpos_bits,
            "run #{run_idx}: qpos bits diverged"
        );
        assert_eq!(
            replay.qvel.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            baseline_qvel_bits,
            "run #{run_idx}: qvel bits diverged"
        );
    }

    // Also verify slider actually slid significantly down the ramp & produced contacts
    let summary = store.observe_summary("main", 50).unwrap();
    let slider_summary = summary.final_states.get("slider").unwrap();
    assert!(
        slider_summary.max_displacement_m > 0.15,
        "slider should slide down ramp, got displacement {}m",
        slider_summary.max_displacement_m
    );
    assert!(
        summary.max_contact_force_n.is_some(),
        "event aggregator should record ramp/bumper contacts"
    );
    assert!(!summary.event_timeline.is_empty());
}

#[test]
fn branch_fork_ab_comparison_and_arbiter_defaults() {
    let handoff = ArbiterState::default_handoff_blending();
    match handoff {
        ArbiterState::HandoffBlending {
            remaining_ms,
            total_ms,
            reset_action_chunk,
        } => {
            assert_eq!(remaining_ms, DEFAULT_HANDOFF_BLENDING_MS);
            assert_eq!(total_ms, 200.0);
            assert!(reset_action_chunk);
        }
        _ => panic!("expected HandoffBlending"),
    }

    let scene = compile_dsl(SCENARIO_A_RAMP, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(64, 50);
    let root = store.register_root(SCENARIO_A_RAMP, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();

    // Advance shared prefix 50 steps
    let mid_node = store
        .advance_branch("main", 50, Vec::new(), &mut kernel)
        .unwrap();

    // Fork branch B ("high_friction") at step 50
    store
        .fork_branch("main", Some(mid_node), "high_friction", None)
        .unwrap();

    // Advance "main" 300 more steps untouched
    store
        .advance_branch("main", 300, Vec::new(), &mut kernel)
        .unwrap();

    // Advance "high_friction" 300 more steps with high friction intervention at step 50
    let hi_fric_events = vec![InterventionEvent {
        event_id: 0,
        step: 50,
        actor: ActorKind::Agent,
        kind: InterventionKind::SetParam,
        entity: Some("slider".to_string()),
        payload: InterventionPayload::SetFriction {
            friction: [0.95, 0.01, 0.0005],
        },
    }];
    store
        .advance_branch("high_friction", 300, hi_fric_events, &mut kernel)
        .unwrap();

    let cmp = store.compare_branches("main", "high_friction").unwrap();
    let slider_delta = cmp
        .entity_distance_deltas_m
        .get("slider")
        .copied()
        .unwrap_or(0.0);
    assert!(
        slider_delta > 0.05,
        "high_friction branch should diverge significantly from main, delta={slider_delta}m"
    );
    assert!(!cmp.summary_lines.is_empty());

    // Replay both branches from root and confirm zero divergence vs stored heads
    let replay_main = store
        .replay_branch("main", MuJoCoKernel::from_scene)
        .unwrap();
    let replay_hi = store
        .replay_branch("high_friction", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(
        replay_main.state_hash,
        store.nodes[&store.branches["main"]].state_hash
    );
    assert_eq!(
        replay_hi.state_hash,
        store.nodes[&store.branches["high_friction"]].state_hash
    );
    assert_ne!(replay_main.state_hash, replay_hi.state_hash);

    // Physical cherry-pick: apply the high_friction intervention window onto main -> new branch
    store
        .cherry_pick(
            "high_friction",
            45..55,
            "main",
            "cherry_picked",
            MuJoCoKernel::from_scene,
        )
        .unwrap();
    let replay_cp = store
        .replay_branch("cherry_picked", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(
        replay_cp.state_hash, replay_hi.state_hash,
        "cherry-picking identical intervention onto main must match high_friction bit-for-bit"
    );
}

#[test]
fn scenario_b_stl_mesh_drop_end_to_end() {
    // Write a valid ASCII STL box (in mm) to temp dir, compile via DSL with CoACD + cache, and drop on MuJoCo 4.2.0
    let tmp_dir = std::env::temp_dir().join(format!("actua-scen-b-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let stl_path = tmp_dir.join("part.stl");

    // 100mm x 60mm x 40mm solid box centered at origin
    let hx = 50.0;
    let hy = 30.0;
    let hz = 20.0;
    let verts = [
        [-hx, -hy, -hz],
        [hx, -hy, -hz],
        [hx, hy, -hz],
        [-hx, hy, -hz],
        [-hx, -hy, hz],
        [hx, -hy, hz],
        [hx, hy, hz],
        [-hx, hy, hz],
    ];
    let tris = [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [2, 3, 7],
        [2, 7, 6],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    let mut stl = String::from("solid part\n");
    for [a, b, c] in tris {
        stl.push_str("  facet normal 0 0 1\n    outer loop\n");
        for i in [a, b, c] {
            stl.push_str(&format!(
                "      vertex {} {} {}\n",
                verts[i][0], verts[i][1], verts[i][2]
            ));
        }
        stl.push_str("    endloop\n  endfacet\n");
    }
    stl.push_str("endsolid part\n");
    std::fs::write(&stl_path, stl).unwrap();

    let dsl = r#"
world {
  gravity: -9.81 m/s^2
  dt: 1ms
  solver_iters: 80
  seed: 101
}
test_plate = box(1.5m, 1.5m, 0.05m) | static | mat("steel") | at(0, 0, -0.025m)
bracket = mesh("part.stl", unit="mm", repair="auto")
  | mat("pla", density=1240 kg/m^3, mu=0.35, restitution=0.18)
  | collider("coacd", max_hulls=8, threshold=0.04)
  | on(test_plate.top, offset=(0, 0, 0.25m))
  | rot(ry=15deg, rx=5deg)
"#;

    let opts = CompileOptions {
        base_dir: Some(tmp_dir.clone()),
        cache_dir: Some(tmp_dir.join(".actua-cache")),
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(dsl, &opts).unwrap();
    let bracket = scene.find_entity("bracket").unwrap();
    let analysis = bracket
        .mesh_analysis
        .as_ref()
        .expect("mesh should be analyzed");
    assert!(analysis.is_watertight);
    assert!((analysis.mass_props.volume_m3 - 0.00024).abs() < 1e-6);

    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();
    let mut store = TimelineStore::new(32, 100);
    let root = store.register_root(dsl, scene, &prov);
    store.init_branch("drop", root, 101, &mut kernel).unwrap();
    store
        .advance_branch("drop", 350, Vec::new(), &mut kernel)
        .unwrap();

    let summary = store.observe_summary("drop", 30).unwrap();
    assert!(
        summary.max_contact_force_n.is_some(),
        "dropped STL bracket should impact test_plate within 0.35s"
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}
