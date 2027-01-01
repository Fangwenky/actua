// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Phase 3 (M3) PR 1 live TCP Policy Bridge integration test:
//! Verifies 7-state arbitration (`POLICY_AUTONOMOUS -> HUMAN_TAKEOVER [Shadow Observe] ->
//! HANDOFF_BLENDING [200ms smoothstep, MSG_CTRL_EVENT reset_action_chunk=true] ->
//! POLICY_AUTONOMOUS`), zero policy actuation leak during takeover, smooth joint continuity,
//! and `is_human_intervention` rollout log tagging.

use actua_bridge::{
    encode_action_cmd, load_rollout_log, read_frame_into, spawn_tcp_bridge, write_frame,
    ActionCmdPayload, BridgeArbiterCommand, BridgeConfig, ClockMode, ControlStateCode,
    CtrlEventPayload, HelloPayload, MSG_ACTION_CMD, MSG_CTRL_EVENT, MSG_HELLO, MSG_HELLO_ACK,
    MSG_OBS_FRAME,
};
use actua_dsl::{compile_dsl, CompileOptions};
use std::net::TcpStream;
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn parse_obs_meta(payload: &[u8]) -> (u8, usize, Vec<f64>, Vec<f64>) {
    assert!(payload.len() >= 24);
    let cs = payload[16];
    let dof = u16::from_le_bytes(payload[20..22].try_into().unwrap()) as usize;
    let mut qpos = Vec::with_capacity(dof);
    let mut qvel = Vec::with_capacity(dof);
    for i in 0..dof {
        let off = 24 + i * 8;
        qpos.push(f64::from_le_bytes(
            payload[off..off + 8].try_into().unwrap(),
        ));
    }
    for i in 0..dof {
        let off = 24 + (dof + i) * 8;
        qvel.push(f64::from_le_bytes(
            payload[off..off + 8].try_into().unwrap(),
        ));
    }
    (cs, dof, qpos, qvel)
}

#[test]
fn m3_bridge_shadow_observe_takeover_and_200ms_smoothstep_handoff_with_reset_chunk() {
    let examples_dir = repo_root().join("examples");
    let sc_path = examples_dir.join("scenario_c_grasp.actua");
    let src = std::fs::read_to_string(&sc_path).unwrap();
    let opts = CompileOptions {
        base_dir: Some(examples_dir.clone()),
        cache_dir: Some(std::env::temp_dir().join("actua-m3-bridge-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&examples_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &opts).unwrap();

    let log_path = std::env::temp_dir().join(format!(
        "actua_m3_bridge_shadow_log_{}.json",
        std::process::id()
    ));
    let _ = std::fs::remove_file(&log_path);

    let mut cfg = BridgeConfig::from_scene(src, scene);
    cfg.clock_mode = ClockMode::Lockstep;
    cfg.record_log_path = Some(log_path.clone());
    cfg.max_connections = Some(1);

    let mut srv = spawn_tcp_bridge("127.0.0.1:0", cfg).unwrap();
    let arbiter = srv.arbiter.clone();

    let mut stream = TcpStream::connect(&srv.endpoint).unwrap();
    stream.set_nodelay(true).unwrap();
    stream
        .set_read_timeout(Some(std::time::Duration::from_secs(20)))
        .unwrap();

    // 1. HELLO handshake (proprio-only 50Hz control loop, 20ms per control tick)
    let hello = HelloPayload {
        client_id: "m3-shadow-test".into(),
        protocol_ver: 1,
        control_mode: "joint_pos".into(),
        requested_cameras: vec![],
        clock_mode: "lockstep".into(),
        supports_chunking: true,
        depth_format: None,
    };
    write_frame(
        &mut stream,
        MSG_HELLO,
        0,
        &serde_json::to_vec(&hello).unwrap(),
    )
    .unwrap();
    let mut rx = Vec::new();
    let ack_hdr = read_frame_into(&mut stream, &mut rx).unwrap();
    assert_eq!(ack_hdr.msg_type, MSG_HELLO_ACK);

    let mut ctrl_events_received: Vec<CtrlEventPayload> = Vec::new();
    let mut states_observed: Vec<u8> = Vec::new();
    let mut q_home = vec![0.0f64; 7];
    let mut human_override_q = vec![0.0f64; 7];
    let mut prev_qvel: Option<Vec<f64>> = None;
    let mut max_delta_qvel_handoff = 0.0f64;

    let read_obs_skipping_ctrl = |s: &mut TcpStream,
                                  buf: &mut Vec<u8>,
                                  evs: &mut Vec<CtrlEventPayload>|
     -> (u8, usize, Vec<f64>, Vec<f64>) {
        loop {
            let hdr = read_frame_into(s, buf).unwrap();
            match hdr.msg_type {
                MSG_CTRL_EVENT => {
                    let ev: CtrlEventPayload = serde_json::from_slice(buf).unwrap();
                    evs.push(ev);
                }
                MSG_OBS_FRAME => {
                    return parse_obs_meta(buf);
                }
                other => panic!("unexpected ACTB msg_type {other}"),
            }
        }
    };

    // Total 35 control steps (50Hz -> 20ms each):
    //   [0..8):   POLICY_AUTONOMOUS (pre-takeover)
    //   [8..16):  HUMAN_TAKEOVER (Shadow Observe: policy sends wild 1.2 rad targets that MUST be ignored!)
    //   [16..26): HANDOFF_BLENDING (200ms = 10 control ticks @ 50Hz, smoothstep blend)
    //   [26..35): POLICY_AUTONOMOUS (post-handoff)
    for step in 0..35usize {
        if step == 8 {
            arbiter.start_takeover(Some("m3_shadow_test".into()));
            human_override_q = q_home.clone();
            human_override_q[0] += 0.04;
            arbiter.set_human_joint_target(human_override_q.clone(), 0.5);
        } else if step == 16 {
            arbiter.push(BridgeArbiterCommand::StartHandoff {
                blend_duration_ms: 200.0,
            });
        }

        let (cs, dof, qpos, qvel) =
            read_obs_skipping_ctrl(&mut stream, &mut rx, &mut ctrl_events_received);
        states_observed.push(cs);
        if step == 0 {
            q_home = qpos.clone();
        }
        if step >= 15 {
            if let Some(ref pv) = prev_qvel {
                for j in 0..dof.min(6) {
                    let dv = (qvel[j] - pv[j]).abs();
                    if dv > max_delta_qvel_handoff {
                        max_delta_qvel_handoff = dv;
                    }
                }
            }
            prev_qvel = Some(qvel.clone());
        }

        // During HUMAN_TAKEOVER, send a deliberately divergent policy action (+1.2 rad on joint 0)
        // to prove Shadow Observe receives OBS_FRAME cleanly AND discards policy actuation!
        let cmd_q: Vec<f64> = if cs == ControlStateCode::HumanTakeover as u8 {
            let mut wild = vec![0.0; dof];
            wild[0] = 1.2;
            wild[1] = -0.8;
            wild
        } else {
            let mut tgt = if step >= 16 {
                human_override_q.clone()
            } else {
                q_home.clone()
            };
            tgt[0] += 0.01 * ((step as f64) * 0.1).sin();
            tgt
        };
        let action_payload = encode_action_cmd(&ActionCmdPayload {
            seq_id: step as u64,
            target_step: (step as u64) * 10,
            mode: 1,
            chunk_len: 1,
            dof: dof as u16,
            actions: vec![cmd_q],
            grippers: vec![1.0],
        });
        write_frame(&mut stream, MSG_ACTION_CMD, 0, &action_payload).unwrap();
    }

    // Drain final OBS_FRAME and disconnect cleanly so rollout log flushes
    let _ = read_obs_skipping_ctrl(&mut stream, &mut rx, &mut ctrl_events_received);
    let disc = CtrlEventPayload {
        event_kind: "disconnect".into(),
        new_state: None,
        reason: Some("test_done".into()),
        reset_action_chunk: false,
        sim_step: 0,
    };
    write_frame(
        &mut stream,
        MSG_CTRL_EVENT,
        0,
        &serde_json::to_vec(&disc).unwrap(),
    )
    .unwrap();
    drop(stream);

    // Wait briefly for server to finish flushing rollout log
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
    while !srv.is_finished() && std::time::Instant::now() < deadline {
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let stats = srv.stats.lock().unwrap().clone();
    srv.stop();

    // 1. Verify full 7-state arbitration transitions observed on wire OBS_FRAME
    assert!(states_observed.contains(&(ControlStateCode::PolicyAutonomous as u8)));
    assert!(states_observed.contains(&(ControlStateCode::HumanTakeover as u8)));
    assert!(states_observed.contains(&(ControlStateCode::HandoffBlending as u8)));
    assert_eq!(
        *states_observed.last().unwrap(),
        ControlStateCode::PolicyAutonomous as u8,
        "must automatically transition HANDOFF_BLENDING -> POLICY_AUTONOMOUS after 200ms"
    );

    // 2. Verify Shadow Observe counted discarded policy actions during HUMAN_TAKEOVER
    assert!(
        stats.shadowed_action_count >= 5,
        "expected >= 5 shadowed policy actions during HUMAN_TAKEOVER, got {}",
        stats.shadowed_action_count
    );

    // 3. Verify mandatory MSG_CTRL_EVENT(reset_action_chunk=true) emitted on takeover AND handoff
    assert!(
        ctrl_events_received
            .iter()
            .any(|e| e.reset_action_chunk && e.new_state.as_deref() == Some("HUMAN_TAKEOVER")),
        "missing CTRL_EVENT(HUMAN_TAKEOVER, reset_action_chunk=true): {ctrl_events_received:?}"
    );
    assert!(
        ctrl_events_received
            .iter()
            .any(|e| e.reset_action_chunk && e.new_state.as_deref() == Some("HANDOFF_BLENDING")),
        "missing CTRL_EVENT(HANDOFF_BLENDING, reset_action_chunk=true): {ctrl_events_received:?}"
    );
    assert!(
        stats.reset_action_chunk_count >= 2,
        "expected >= 2 reset_action_chunk flushes, got {}",
        stats.reset_action_chunk_count
    );

    // 4. Verify rollout log persisted `is_human_intervention = true` on BOTH
    //    HUMAN_TAKEOVER and HANDOFF_BLENDING steps, and NEVER applied the shadowed
    //    +1.2 rad policy target during HUMAN_TAKEOVER!
    let log = load_rollout_log(&log_path).expect("rollout log saved");
    let human_events: Vec<_> = log
        .events
        .iter()
        .filter(|e| e.is_human_intervention)
        .collect();
    assert!(
        human_events.len() >= 5,
        "expected >= 5 logged human intervention steps, got {}",
        human_events.len()
    );
    let mut saw_takeover = false;
    let mut saw_blending = false;
    for he in &human_events {
        assert!(
            matches!(
                he.control_state.as_str(),
                "HUMAN_TAKEOVER" | "HANDOFF_BLENDING"
            ),
            "unexpected control_state '{}' flagged as is_human_intervention",
            he.control_state
        );
        if he.control_state == "HUMAN_TAKEOVER" {
            saw_takeover = true;
            assert!(
                (he.q_target[0] - 1.2).abs() > 0.5,
                "shadowed policy target (1.2 rad) must NEVER leak onto actuators during HUMAN_TAKEOVER!"
            );
        } else if he.control_state == "HANDOFF_BLENDING" {
            saw_blending = true;
        }
    }
    assert!(
        saw_takeover && saw_blending,
        "expected both HUMAN_TAKEOVER and HANDOFF_BLENDING tagged is_human_intervention"
    );
    assert!(
        max_delta_qvel_handoff.is_finite() && max_delta_qvel_handoff < 1.0,
        "handoff velocity delta must remain bounded and finite (got {max_delta_qvel_handoff})"
    );

    let _ = std::fs::remove_file(&log_path);
}
