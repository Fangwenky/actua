// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Targeted regression tests for SimQA PR #3 review findings (P0, P1, P2).

use actua_dsl::{compile_dsl, CompileOptions};
use actua_kernel::{LintConfig, LintSeverity, SimKernel, TransactionalWorld};
use actua_mj::MuJoCoKernel;
use actua_timeline::{
    ActorKind, ArbiterState, EnergyHealthSummary, EntityFinalSummary, InterventionEvent,
    InterventionKind, InterventionPayload, ObserveSummary, TimelineError, TimelineStore,
    MAX_HANDOFF_BLENDING_MS, MIN_HANDOFF_BLENDING_MS,
};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;

const SIMPLE_RAMP_DSL: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

floor = plane() | mat("concrete")
ramp = ramp(length=1.6m, width=0.4m, angle=25deg)
  | static
  | mat("wood", mu=0.15)
  | on(floor.top, at=(0, 0))
slider = box(0.12m, 0.10m, 0.08m)
  | mat("aluminum", mu=0.15)
  | mass(0.5kg)
  | on(ramp.slope, along=0.20m)
"#;

// Exact Gate 3 negative fixtures from PR #1 (`tests/dsl_lint/fixtures/01..04`)
const PR1_FIXTURE_01_PENETRATION: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

floor = plane() | mat("concrete")

table = box(1.00m, 1.00m, 0.10m)
  | static
  | mat("wood")
  | at(0, 0, 0.05m)

slider = box(0.20m, 0.20m, 0.20m)
  | mat("aluminum")
  | mass(0.5kg)
  | at(0, 0, 0.18m)
"#;

const PR1_FIXTURE_02_NEGATIVE_MASS: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

floor = plane() | mat("concrete")

bad_block = box(0.15m, 0.15m, 0.15m)
  | mat("steel")
  | mass(-2.5kg)
  | on(floor.top, at=(0, 0))
"#;

const PR1_FIXTURE_03_JOINT_LIMIT_CONFLICT: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}

floor = plane() | mat("concrete")

base = box(0.30m, 0.30m, 0.10m)
  | static
  | mat("steel")
  | on(floor.top, at=(0, 0))

arm_link = box(0.08m, 0.08m, 0.40m)
  | mat("aluminum")
  | mass(1.2kg)
  | on(base.top, at=(0, 0))

joint elbow: hinge(base.top, arm_link.bottom, axis=(0, 1, 0), limit=(45deg, -30deg), q0=60deg)
"#;

const PR1_FIXTURE_04_OVERSIZED_TIMESTEP: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 500ms
  integrator: "euler"
  seed: 42
}

floor = plane() | mat("concrete")

base = box(0.20m, 0.20m, 0.10m)
  | static
  | mat("steel")
  | on(floor.top, at=(0, 0))

pendulum = box(0.05m, 0.05m, 0.20m)
  | mat("steel")
  | mass(0.1kg)
  | on(base.top, at=(0, 0))

joint stiff_pivot: hinge(base.top, pendulum.bottom, axis=(0, 1, 0), limit=(-90deg, 90deg), kp=50000, kd=1)
"#;

#[test]
fn gate3_all_four_pr1_negative_fixtures_match_manifest_strictly() {
    let mut world = TransactionalWorld::<MuJoCoKernel>::new(LintConfig::default());

    // Fixture 01: PHY-E001 interpenetration, entity=slider, related_entity=table
    let s1 = compile_dsl(PR1_FIXTURE_01_PENETRATION, &CompileOptions::default()).unwrap();
    let o1 = world.define(s1, true);
    assert!(!o1.committed && o1.rolled_back);
    let d1 = o1
        .lints
        .iter()
        .find(|d| d.code == "PHY-E001")
        .expect("Fixture 01 must emit PHY-E001");
    assert_eq!(d1.severity, LintSeverity::Error);
    assert_eq!(d1.category, "interpenetration");
    assert_eq!(d1.entity.as_deref(), Some("slider"));
    assert_eq!(d1.related_entity.as_deref(), Some("table"));
    assert!(d1.measured.get("penetration_m").is_some());
    assert!(d1.limit.get("max_penetration_m").is_some());

    // Fixture 02: PHY-E002 invalid_mass_inertia, entity=bad_block
    let s2 = compile_dsl(PR1_FIXTURE_02_NEGATIVE_MASS, &CompileOptions::default()).unwrap();
    let o2 = world.define(s2, true);
    assert!(!o2.committed && o2.rolled_back);
    let d2 = o2
        .lints
        .iter()
        .find(|d| d.code == "PHY-E002")
        .expect("Fixture 02 must emit PHY-E002");
    assert_eq!(d2.severity, LintSeverity::Error);
    assert_eq!(d2.category, "invalid_mass_inertia");
    assert_eq!(d2.entity.as_deref(), Some("bad_block"));
    assert!(d2.measured.get("mass_kg").is_some());
    assert!(d2.limit.get("min_mass_kg").is_some());

    // Fixture 03: PHY-E003 joint_limit_conflict, entity=elbow, singular limit=(...) parsed
    let s3 = compile_dsl(
        PR1_FIXTURE_03_JOINT_LIMIT_CONFLICT,
        &CompileOptions::default(),
    )
    .unwrap();
    let o3 = world.define(s3, true);
    assert!(!o3.committed && o3.rolled_back);
    let d3s: Vec<_> = o3.lints.iter().filter(|d| d.code == "PHY-E003").collect();
    assert_eq!(
        d3s.len(),
        2,
        "Fixture 03 must emit PHY-E003 for both inverted limits and q0 out-of-bounds: {d3s:?}"
    );
    for d3 in &d3s {
        assert_eq!(d3.severity, LintSeverity::Error);
        assert_eq!(d3.category, "joint_limit_conflict");
        assert_eq!(d3.entity.as_deref(), Some("elbow"));
        assert!(d3.measured.get("limit_min_deg").is_some());
        assert!(d3.measured.get("limit_max_deg").is_some());
    }

    // Fixture 04: PHY-E005 numerical_instability, entity=world with max_cfl + stiff_pivot CFL
    let s4 = compile_dsl(
        PR1_FIXTURE_04_OVERSIZED_TIMESTEP,
        &CompileOptions::default(),
    )
    .unwrap();
    let o4 = world.define(s4, true);
    assert!(!o4.committed && o4.rolled_back);
    let d4_world = o4
        .lints
        .iter()
        .find(|d| d.code == "PHY-E005" && d.entity.as_deref() == Some("world"))
        .expect("Fixture 04 must emit PHY-E005 on entity='world'");
    assert_eq!(d4_world.severity, LintSeverity::Error);
    assert_eq!(d4_world.category, "numerical_instability");
    assert!(d4_world.measured.get("dt_s").is_some());
    assert!(d4_world.limit.get("max_cfl").is_some());
    assert!(
        o4.lints
            .iter()
            .any(|d| d.code == "PHY-E005" && d.entity.as_deref() == Some("stiff_pivot")),
        "Fixture 04 must also check joint CFL on stiff_pivot"
    );
}

#[test]
fn cross_branch_friction_and_mass_isolation_zero_pollution() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut shared_kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = shared_kernel.provenance();

    let mut store = TimelineStore::new(32, 25);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut shared_kernel)
        .unwrap();
    let fork_pt = store
        .advance_branch("main", 20, Vec::new(), &mut shared_kernel)
        .unwrap();

    store
        .fork_branch("main", Some(fork_pt), "polluter", None)
        .unwrap();
    store
        .fork_branch("main", Some(fork_pt), "clean_b", None)
        .unwrap();

    // Branch "polluter" mutates BOTH geom_friction AND body_mass on the shared kernel
    let polluter_events = vec![
        InterventionEvent {
            event_id: 0,
            step: 20,
            actor: ActorKind::Agent,
            kind: InterventionKind::SetParam,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::SetFriction {
                friction: [0.99, 0.05, 0.01],
            },
        },
        InterventionEvent {
            event_id: 0,
            step: 20,
            actor: ActorKind::Agent,
            kind: InterventionKind::SetParam,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::SetMass { mass_kg: 12.0 },
        },
    ];
    store
        .advance_branch("polluter", 120, polluter_events, &mut shared_kernel)
        .unwrap();

    // Now advance "clean_b" on the SAME shared_kernel without any overrides
    let clean_head = store
        .advance_branch("clean_b", 120, Vec::new(), &mut shared_kernel)
        .unwrap();
    // Advance "polluter" in a second segment to verify its own overrides persist across segments!
    let polluter_head_2 = store
        .advance_branch("polluter", 60, Vec::new(), &mut shared_kernel)
        .unwrap();

    // Replay both branches from clean fresh kernels and assert BIT-EXACT equality!
    let replay_clean = store
        .replay_branch("clean_b", MuJoCoKernel::from_scene)
        .unwrap();
    let replay_polluter = store
        .replay_branch("polluter", MuJoCoKernel::from_scene)
        .unwrap();

    assert_eq!(
        store.nodes[&clean_head].state_hash, replay_clean.state_hash,
        "clean_b suffered cross-branch mjModel parameter pollution from polluter!"
    );
    assert_eq!(
        store.nodes[&polluter_head_2].state_hash, replay_polluter.state_hash,
        "polluter lost its SetFriction/SetMass overrides across segmented advance_branch!"
    );
    assert_ne!(replay_clean.state_hash, replay_polluter.state_hash);
}

#[test]
fn segmented_advance_with_active_wrenches_matches_continuous_replay_bit_exact() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(32, 50);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();

    // Apply a 30-step wrench starting at step 10 (active during steps 10..40).
    // Split advance_branch right in the middle at step 25!
    let wrench_ev = vec![InterventionEvent {
        event_id: 0,
        step: 10,
        actor: ActorKind::Agent,
        kind: InterventionKind::ApplyImpulse,
        entity: Some("slider".to_string()),
        payload: InterventionPayload::ApplyWrench {
            force: [4.0, 0.0, 0.0],
            torque: [0.0, 0.0, 0.02],
            duration_steps: 30,
        },
    }];
    store
        .advance_branch("main", 25, wrench_ev, &mut kernel)
        .unwrap();
    // Second segment continues steps 25..80 — must clear wrench at step 40!
    let final_node = store
        .advance_branch("main", 55, Vec::new(), &mut kernel)
        .unwrap();

    let replay = store
        .replay_branch("main", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(
        store.nodes[&final_node].state_hash, replay.state_hash,
        "segmented advance_branch with active_wrenches must be bit-exact equal to continuous replay"
    );
    let seg_summary = store.observe_summary("main", 50).unwrap();
    assert_eq!(seg_summary.sha256(), replay.telemetry_hash);
}

#[test]
fn arbiter_state_validation_clamp_reset_check_and_blending_countdown() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(32, 25);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();

    // 1. Transition Idle -> FaultEstop, then attempt illegal FaultEstop -> PolicyAutonomous
    let estop_ev = vec![InterventionEvent {
        event_id: 0,
        step: 0,
        actor: ActorKind::Script,
        kind: InterventionKind::ControlTakeover,
        entity: None,
        payload: InterventionPayload::ControlTransition {
            new_state: ArbiterState::FaultEstop,
            reset_action_chunk: false,
        },
    }];
    store
        .advance_branch("main", 5, estop_ev, &mut kernel)
        .unwrap();
    assert_eq!(
        store.branch_arbiter_state("main", &mut kernel).unwrap(),
        ArbiterState::FaultEstop
    );

    let illegal = store.advance_branch(
        "main",
        5,
        vec![InterventionEvent {
            event_id: 0,
            step: 5,
            actor: ActorKind::Policy,
            kind: InterventionKind::ControlTakeover,
            entity: None,
            payload: InterventionPayload::ControlTransition {
                new_state: ArbiterState::PolicyAutonomous,
                reset_action_chunk: true,
            },
        }],
        &mut kernel,
    );
    assert!(
        matches!(illegal, Err(TimelineError::InvalidArbiterTransition(_))),
        "FaultEstop -> PolicyAutonomous must be rejected, got {illegal:?}"
    );

    // 2. Clear FaultEstop -> Idle -> HumanTakeover
    store
        .advance_branch(
            "main",
            5,
            vec![
                InterventionEvent {
                    event_id: 0,
                    step: 5,
                    actor: ActorKind::HumanTeleop,
                    kind: InterventionKind::ControlTakeover,
                    entity: None,
                    payload: InterventionPayload::ControlTransition {
                        new_state: ArbiterState::Idle,
                        reset_action_chunk: false,
                    },
                },
                InterventionEvent {
                    event_id: 0,
                    step: 6,
                    actor: ActorKind::HumanTeleop,
                    kind: InterventionKind::ControlTakeover,
                    entity: None,
                    payload: InterventionPayload::ControlTransition {
                        new_state: ArbiterState::HumanTakeover,
                        reset_action_chunk: false,
                    },
                },
            ],
            &mut kernel,
        )
        .unwrap();

    // 3. Reject HandoffBlending when reset_action_chunk == false
    let no_reset = store.advance_branch(
        "main",
        5,
        vec![InterventionEvent {
            event_id: 0,
            step: 10,
            actor: ActorKind::HumanTeleop,
            kind: InterventionKind::ControlTakeover,
            entity: None,
            payload: InterventionPayload::ControlTransition {
                new_state: ArbiterState::HandoffBlending {
                    remaining_ms: 200.0,
                    total_ms: 200.0,
                    reset_action_chunk: true,
                },
                reset_action_chunk: false,
            },
        }],
        &mut kernel,
    );
    assert!(
        matches!(no_reset, Err(TimelineError::InvalidArbiterTransition(_))),
        "HandoffBlending with reset_action_chunk=false must be rejected"
    );

    // 4. Verify [100, 500]ms clamp directly
    let clamped_lo = ArbiterState::handoff_blending(15.0);
    assert_eq!(
        clamped_lo,
        ArbiterState::HandoffBlending {
            remaining_ms: MIN_HANDOFF_BLENDING_MS,
            total_ms: MIN_HANDOFF_BLENDING_MS,
            reset_action_chunk: true,
        }
    );
    let clamped_hi = ArbiterState::handoff_blending(999.0);
    assert_eq!(
        clamped_hi,
        ArbiterState::HandoffBlending {
            remaining_ms: MAX_HANDOFF_BLENDING_MS,
            total_ms: MAX_HANDOFF_BLENDING_MS,
            reset_action_chunk: true,
        }
    );

    // 5. Enter HandoffBlending with 50ms (clamped to 100ms), step 25 steps (50ms at dt=2ms)
    //    -> still blending with remaining_ms ~= 50ms; step 25 more -> PolicyAutonomous!
    store
        .advance_branch(
            "main",
            25,
            vec![InterventionEvent {
                event_id: 0,
                step: 10,
                actor: ActorKind::HumanTeleop,
                kind: InterventionKind::ControlTakeover,
                entity: None,
                payload: InterventionPayload::ControlTransition {
                    new_state: ArbiterState::HandoffBlending {
                        remaining_ms: 50.0,
                        total_ms: 50.0,
                        reset_action_chunk: true,
                    },
                    reset_action_chunk: true,
                },
            }],
            &mut kernel,
        )
        .unwrap();
    match store.branch_arbiter_state("main", &mut kernel).unwrap() {
        ArbiterState::HandoffBlending {
            remaining_ms,
            total_ms,
            reset_action_chunk,
        } => {
            assert_eq!(total_ms, 100.0);
            assert!((remaining_ms - 50.0).abs() < 1e-6);
            assert!(reset_action_chunk);
        }
        other => panic!("expected HandoffBlending midway through blend, got {other:?}"),
    }

    store
        .advance_branch("main", 25, Vec::new(), &mut kernel)
        .unwrap();
    assert_eq!(
        store.branch_arbiter_state("main", &mut kernel).unwrap(),
        ArbiterState::PolicyAutonomous
    );
    let replay = store
        .replay_branch("main", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(replay.arbiter_state, ArbiterState::PolicyAutonomous);
}

#[test]
fn out_of_range_intervention_rejected_and_lru_eviction_recovers_via_replay() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    // Tiny LRU cache capacity = 1 so advancing another branch guaranteed-evicts the first branch's snapshot
    let mut store = TimelineStore::new(1, 50);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    let root_id = store
        .init_branch("branch_a", root, scene.world.seed, &mut kernel)
        .unwrap();
    store
        .fork_branch("branch_a", Some(root_id), "branch_b", None)
        .unwrap();

    // Out-of-range intervention tests (step >= end_step and step < start_step)
    let events_before = store.events.len();
    let oob_hi = store.advance_branch(
        "branch_a",
        20,
        vec![InterventionEvent {
            event_id: 0,
            step: 20, // end_step is exclusive!
            actor: ActorKind::Agent,
            kind: InterventionKind::ApplyImpulse,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::ApplyWrench {
                force: [1.0, 0.0, 0.0],
                torque: [0.0; 3],
                duration_steps: 1,
            },
        }],
        &mut kernel,
    );
    assert!(matches!(
        oob_hi,
        Err(TimelineError::InterventionOutOfRange {
            step: 20,
            start_step: 0,
            end_step: 20
        })
    ));
    assert_eq!(store.events.len(), events_before);

    // Advance branch_a to step 30 with an intervention at step 10
    let a_head_1 = store
        .advance_branch(
            "branch_a",
            30,
            vec![InterventionEvent {
                event_id: 0,
                step: 10,
                actor: ActorKind::Agent,
                kind: InterventionKind::SetParam,
                entity: Some("slider".to_string()),
                payload: InterventionPayload::SetFriction {
                    friction: [0.4, 0.005, 0.0001],
                },
            }],
            &mut kernel,
        )
        .unwrap();

    // Reject step < start_step (step 5 when branch_a is already at step 30)
    let oob_lo = store.advance_branch(
        "branch_a",
        10,
        vec![InterventionEvent {
            event_id: 0,
            step: 5,
            actor: ActorKind::Agent,
            kind: InterventionKind::SetParam,
            entity: Some("slider".to_string()),
            payload: InterventionPayload::SetFriction {
                friction: [0.2, 0.005, 0.0001],
            },
        }],
        &mut kernel,
    );
    assert!(matches!(
        oob_lo,
        Err(TimelineError::InterventionOutOfRange {
            step: 5,
            start_step: 30,
            end_step: 40
        })
    ));

    // Advance branch_b -> evicts branch_a's snapshot from LRU cache (cap=1)
    store
        .advance_branch("branch_b", 25, Vec::new(), &mut kernel)
        .unwrap();
    assert!(
        store.keyframe_cache.peek(&(a_head_1, 30)).is_none(),
        "branch_a head snapshot must have been evicted by LRU"
    );

    // observe_summary without kernel must NOT return MissingSnapshot
    let fallback_summary = store.observe_summary("branch_a", 20).unwrap();
    assert!(fallback_summary.final_states.contains_key("slider"));

    // Advancing evicted branch_a must transparently recover via deterministic replay and match full replay bit-exact
    let a_head_2 = store
        .advance_branch("branch_a", 40, Vec::new(), &mut kernel)
        .unwrap();
    let replay_a = store
        .replay_branch("branch_a", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(
        store.nodes[&a_head_2].state_hash, replay_a.state_hash,
        "LRU-evicted snapshot recovery must be bit-exact equal to full replay"
    );
}

#[test]
fn cherry_pick_refuses_overwrite_and_preserves_active_branch() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(32, 50);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    let r0 = store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();
    store.fork_branch("main", Some(r0), "exp", None).unwrap();
    store
        .advance_branch("main", 30, Vec::new(), &mut kernel)
        .unwrap();
    store
        .advance_branch(
            "exp",
            30,
            vec![InterventionEvent {
                event_id: 0,
                step: 10,
                actor: ActorKind::Agent,
                kind: InterventionKind::SetParam,
                entity: Some("slider".to_string()),
                payload: InterventionPayload::SetFriction {
                    friction: [0.8, 0.005, 0.0001],
                },
            }],
            &mut kernel,
        )
        .unwrap();

    store.checkout_branch("main").unwrap();
    assert_eq!(store.active_branch, "main");

    // Refuses overwriting existing branch "main" or "exp"
    let overwrite_err = store.cherry_pick("exp", 5..15, "main", "main", MuJoCoKernel::from_scene);
    assert!(matches!(overwrite_err, Err(TimelineError::BranchExists(_))));
    assert_eq!(store.active_branch, "main");

    // Valid cherry_pick into fresh branch MUST NOT change active_branch
    store
        .cherry_pick("exp", 5..15, "main", "picked", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(
        store.active_branch, "main",
        "cherry_pick must not switch active_branch"
    );
    assert!(store.branches.contains_key("picked"));
}

#[test]
fn observe_summary_sha256_handles_nan_and_inf_cleanly() {
    let empty_hash: [u8; 32] = Sha256::digest(b"").into();

    let make_summary = |pos_x: f64, speed: f64| ObserveSummary {
        branch: "main".to_string(),
        node_id: "n_0001".to_string(),
        window_s: [0.0, 0.1],
        event_timeline: Vec::new(),
        max_contact_force_n: None,
        energy_and_health: EnergyHealthSummary {
            e_initial_j: 1.0,
            e_final_j: f64::NAN,
            dissipated_j: 0.0,
            energy_drift_pct: f64::INFINITY,
            max_penetration_mm: 0.0,
            solver_iters_max: 10,
        },
        settling_time_s: None,
        final_states: BTreeMap::from([(
            "slider".to_string(),
            EntityFinalSummary {
                pos: [pos_x, 0.0, 0.0],
                speed_mps: speed,
                upright_deg: 0.0,
                max_displacement_m: 0.0,
            },
        )]),
    };

    let h_nan_a = make_summary(1.0, f64::NAN).sha256();
    let h_nan_a_dup = make_summary(1.0, f64::NAN).sha256();
    let h_nan_b = make_summary(2.0, f64::NAN).sha256();
    let h_pos_inf = make_summary(1.0, f64::INFINITY).sha256();
    let h_neg_inf = make_summary(1.0, f64::NEG_INFINITY).sha256();

    assert_ne!(
        h_nan_a, empty_hash,
        "NaN summary must not hash to empty sha256"
    );
    assert_eq!(
        h_nan_a, h_nan_a_dup,
        "identical NaN summaries must hash identically"
    );
    assert_ne!(
        h_nan_a, h_nan_b,
        "summaries differing in finite fields alongside NaN must have distinct hashes"
    );
    assert_ne!(
        h_pos_inf, h_neg_inf,
        "+Inf and -Inf must have distinct hashes"
    );
    assert_ne!(h_pos_inf, h_nan_a, "+Inf and NaN must have distinct hashes");
}

#[test]
fn policy_under_perturbation_auto_recovers_to_policy_autonomous_deterministically() {
    let scene = compile_dsl(SIMPLE_RAMP_DSL, &CompileOptions::default()).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let mut store = TimelineStore::new(32, 25);
    let root = store.register_root(SIMPLE_RAMP_DSL, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();

    // 1. Enter PolicyAutonomous at step 0, then apply a 5-step wrench at step 2 (active steps 2..7).
    store
        .advance_branch(
            "main",
            5,
            vec![
                InterventionEvent {
                    event_id: 0,
                    step: 0,
                    actor: ActorKind::Policy,
                    kind: InterventionKind::ControlTakeover,
                    entity: None,
                    payload: InterventionPayload::ControlTransition {
                        new_state: ArbiterState::PolicyAutonomous,
                        reset_action_chunk: false,
                    },
                },
                InterventionEvent {
                    event_id: 0,
                    step: 2,
                    actor: ActorKind::HumanViewport,
                    kind: InterventionKind::ApplyImpulse,
                    entity: Some("slider".to_string()),
                    payload: InterventionPayload::ApplyWrench {
                        force: [3.0, 0.0, 0.0],
                        torque: [0.0; 3],
                        duration_steps: 5,
                    },
                },
            ],
            &mut kernel,
        )
        .unwrap();

    // At step 5, wrench is still active (clears at step 7) -> must be PolicyUnderPerturbation!
    assert_eq!(
        store.branch_arbiter_state("main", &mut kernel).unwrap(),
        ArbiterState::PolicyUnderPerturbation
    );

    // 2. Advance past step 7 (to step 12) -> wrench expires and arbiter auto-recovers to PolicyAutonomous!
    store
        .advance_branch("main", 7, Vec::new(), &mut kernel)
        .unwrap();
    assert_eq!(
        store.branch_arbiter_state("main", &mut kernel).unwrap(),
        ArbiterState::PolicyAutonomous
    );

    // 3. Full replay from CompiledRoot must produce the exact same recovered arbiter state!
    let replay = store
        .replay_branch("main", MuJoCoKernel::from_scene)
        .unwrap();
    assert_eq!(replay.arbiter_state, ArbiterState::PolicyAutonomous);
}
