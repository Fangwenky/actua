// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! End-to-end async WebSocket integration tests connecting a real WS client to
//! an ephemeral-port `actua-server` and validating SimWeb PR #2 wire compatibility.

use actua_dsl::{compile_dsl, CompileOptions};
use actua_server::{
    spawn_server, AuthoritySource, ClientCapabilities, ClientInterveneAction,
    ClientToServerMessage, ControlState, PlaybackAction, ServerToClientMessage, StudioSession,
    DEFAULT_HANDOFF_BLEND_MS, STUDIO_PROTOCOL_VERSION,
};
use futures_util::{SinkExt, StreamExt};
use serde_json::json;
use tokio_tungstenite::tungstenite::Message;

const TEST_DSL: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}
floor = plane() | mat("concrete")
ramp = ramp(length=1.6m, width=0.4m, angle=25deg) | static | mat("wood", mu=0.15) | on(floor.top, at=(0, 0))
slider = box(0.12m, 0.10m, 0.08m) | mat("aluminum", mu=0.15) | mass(0.5kg) | on(ramp.slope, along=0.20m)
"#;

async fn recv_msg(
    ws: &mut (impl StreamExt<Item = Result<Message, tokio_tungstenite::tungstenite::Error>> + Unpin),
) -> ServerToClientMessage {
    loop {
        let item = tokio::time::timeout(std::time::Duration::from_secs(15), ws.next())
            .await
            .expect("WS recv timed out")
            .expect("WS closed")
            .expect("WS error");
        if let Message::Text(t) = item {
            return serde_json::from_str(&t).expect("valid ServerToClientMessage JSON");
        }
    }
}

#[tokio::test]
async fn ws_studio_handshake_stream_perturb_fork_and_200ms_handoff() {
    let scene = compile_dsl(TEST_DSL, &CompileOptions::default()).unwrap();
    let session =
        StudioSession::from_scene("scene_a_inclined_plane", "Scenario A Ramp", TEST_DSL, scene)
            .unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let url = server.ws_url();

    let (mut ws, _resp) = tokio_tungstenite::connect_async(&url).await.unwrap();

    // 1. Handshake: client_hello -> session_hello + authority_handoff + timeline_sync + pose_frame
    let hello = ClientToServerMessage::ClientHello {
        client_id: "test-studio".into(),
        protocol_ver: STUDIO_PROTOCOL_VERSION.into(),
        capabilities: ClientCapabilities {
            supports_handoff_blending: true,
            default_handoff_blend_ms: DEFAULT_HANDOFF_BLEND_MS,
            supports_human_perturb: true,
            supports_drag_ik: Some(true),
            supports_dataset_export: Some(true),
            supports_scene_graph: Some(true),
        },
    };
    ws.send(Message::Text(serde_json::to_string(&hello).unwrap()))
        .await
        .unwrap();

    let m1 = recv_msg(&mut ws).await;
    match m1 {
        ServerToClientMessage::SessionHello {
            protocol_ver,
            authority,
            platform_tag,
            ..
        } => {
            assert_eq!(protocol_ver, STUDIO_PROTOCOL_VERSION);
            assert_eq!(authority, AuthoritySource::Native);
            assert!(platform_tag.unwrap().contains("mj4.2."));
        }
        other => panic!("expected session_hello, got {other:?}"),
    }

    let m2 = recv_msg(&mut ws).await;
    match m2 {
        ServerToClientMessage::AuthorityHandoff {
            from_authority,
            to_authority,
            blend_duration_ms,
            reset_action_chunk,
            authoritative_bodies,
            ..
        } => {
            assert_eq!(from_authority, AuthoritySource::Preview);
            assert_eq!(to_authority, AuthoritySource::Native);
            assert_eq!(blend_duration_ms, 200);
            assert_eq!(reset_action_chunk, Some(true));
            assert!(!authoritative_bodies.is_empty());
        }
        other => panic!("expected authority_handoff, got {other:?}"),
    }

    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::TimelineSync { .. }
    ));
    let initial_pose = recv_msg(&mut ws).await;
    assert!(matches!(
        initial_pose,
        ServerToClientMessage::PoseFrame { sim_step: 0, .. }
    ));

    // 2. Ping/Pong
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::Ping {
            client_ts_ms: 12345,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::Pong {
            client_ts_ms,
            server_ts_ms,
        } => {
            assert_eq!(client_ts_ms, 12345);
            assert!(server_ts_ms > 0);
        }
        other => panic!("expected pong, got {other:?}"),
    }

    // 3. Step forward 20 steps
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(20),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 20),
        other => panic!("expected pose_frame at step 20, got {other:?}"),
    }

    // 4. Fork branch via intervene_cmd
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::Fork,
            branch: "main".into(),
            target_branch: Some("human_test".into()),
            at_step: 20,
            entity: None,
            actor: "human:web_viewport".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::EventAppended { .. }
    ));
    match recv_msg(&mut ws).await {
        ServerToClientMessage::TimelineSync {
            active_branch_id,
            branches,
            ..
        } => {
            assert_eq!(active_branch_id, "human_test");
            assert_eq!(branches.len(), 2);
        }
        other => panic!("expected timeline_sync after fork, got {other:?}"),
    }
    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::PoseFrame { .. }
    ));

    // 5. Apply impulse perturbation -> POLICY_UNDER_PERTURBATION
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::ApplyImpulse,
            branch: "human_test".into(),
            target_branch: None,
            at_step: 20,
            entity: Some("slider".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({ "force": [3.0, 0.0, 0.0] })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange { new_state, .. } => {
            assert_eq!(new_state, ControlState::PolicyUnderPerturbation);
        }
        other => panic!("expected control_state_change, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // 6. Human Takeover -> 200ms HANDOFF_BLENDING (reset_action_chunk=true) -> POLICY_AUTONOMOUS
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverStart,
            branch: "human_test".into(),
            target_branch: None,
            at_step: 21,
            entity: Some("slider".into()),
            actor: "human:teleop_ik".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    loop {
        match recv_msg(&mut ws).await {
            ServerToClientMessage::ControlStateChange {
                new_state: ControlState::PolicyAutonomous,
                ..
            } => continue,
            ServerToClientMessage::ControlStateChange {
                new_state,
                reset_action_chunk,
                ..
            } => {
                assert_eq!(new_state, ControlState::HumanTakeover);
                assert!(reset_action_chunk);
                break;
            }
            other => panic!("expected HUMAN_TAKEOVER state change, got {other:?}"),
        }
    }
    let _ = recv_msg(&mut ws).await; // event_appended

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverHandoff,
            branch: "human_test".into(),
            target_branch: None,
            at_step: 21,
            entity: Some("slider".into()),
            actor: "human:teleop_ik".into(),
            payload: Some(json!({ "blend_duration_ms": 200 })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            reset_action_chunk,
            blend_duration_ms,
            ..
        } => {
            assert_eq!(prev_state, ControlState::HumanTakeover);
            assert_eq!(new_state, ControlState::HandoffBlending);
            assert!(reset_action_chunk);
            assert_eq!(blend_duration_ms, 200);
        }
        other => panic!("expected HANDOFF_BLENDING state change, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync

    // Wait for automatic completion broadcast back to POLICY_AUTONOMOUS after 200ms
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            ..
        } => {
            assert_eq!(prev_state, ControlState::HandoffBlending);
            assert_eq!(new_state, ControlState::PolicyAutonomous);
        }
        other => panic!("expected POLICY_AUTONOMOUS completion, got {other:?}"),
    }

    server.shutdown();
}

#[tokio::test]
async fn ws_security_origin_health_cors_and_multiclient_broadcast() {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio_tungstenite::tungstenite::client::IntoClientRequest;

    let scene = compile_dsl(TEST_DSL, &CompileOptions::default()).unwrap();
    let session = StudioSession::from_scene("scene_sec", "Security Test", TEST_DSL, scene).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let url = server.ws_url();

    // 1. Non-localhost Origin on WS upgrade must be rejected with HTTP 403
    let mut bad_req = url.as_str().into_client_request().unwrap();
    bad_req
        .headers_mut()
        .insert("Origin", "https://evil.example".parse().unwrap());
    let bad_res = tokio_tungstenite::connect_async(bad_req).await;
    assert!(
        bad_res.is_err(),
        "non-localhost WS Origin should be rejected"
    );

    // 2. /health must NOT return wildcard Access-Control-Allow-Origin: *
    {
        let mut s = tokio::net::TcpStream::connect(server.addr).await.unwrap();
        s.write_all(
            b"GET /health HTTP/1.1\r\nHost: 127.0.0.1\r\nOrigin: https://evil.example\r\n\r\n",
        )
        .await
        .unwrap();
        let mut buf = Vec::new();
        s.read_to_end(&mut buf).await.unwrap();
        let resp = String::from_utf8_lossy(&buf);
        assert!(resp.starts_with("HTTP/1.1 200 OK"), "got {resp}");
        assert!(!resp.contains("Access-Control-Allow-Origin: *"));
        assert!(!resp.contains("https://evil.example"));
    }
    {
        let mut s = tokio::net::TcpStream::connect(server.addr).await.unwrap();
        s.write_all(
            b"GET /health HTTP/1.1\r\nHost: 127.0.0.1\r\nOrigin: http://localhost:5173\r\n\r\n",
        )
        .await
        .unwrap();
        let mut buf = Vec::new();
        s.read_to_end(&mut buf).await.unwrap();
        let resp = String::from_utf8_lossy(&buf);
        assert!(resp.contains("Access-Control-Allow-Origin: http://localhost:5173"));
    }

    // 3. Valid localhost Origin connects and receives multi-client broadcasts
    let mut good_req = url.as_str().into_client_request().unwrap();
    good_req
        .headers_mut()
        .insert("Origin", "http://localhost:5173".parse().unwrap());
    let (mut ws_a, _) = tokio_tungstenite::connect_async(good_req).await.unwrap();
    let (mut ws_b, _) = tokio_tungstenite::connect_async(&url).await.unwrap();

    // Client A steps forward 5 steps -> Client B MUST receive the broadcast PoseFrame
    ws_a.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(5),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    match recv_msg(&mut ws_a).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 5),
        other => panic!("client A expected PoseFrame step 5, got {other:?}"),
    }
    match recv_msg(&mut ws_b).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 5),
        other => panic!("client B expected broadcast PoseFrame step 5, got {other:?}"),
    }

    // 4. Clean shutdown closes active WS connections promptly
    server.shutdown();
    let closed = tokio::time::timeout(std::time::Duration::from_secs(2), ws_b.next())
        .await
        .expect("WS did not close promptly on server shutdown");
    assert!(
        matches!(closed, None | Some(Ok(Message::Close(_))) | Some(Err(_))),
        "expected close on shutdown, got {closed:?}"
    );
}

#[tokio::test]
async fn ws_seek_stepback_setpose_setparam_fork_and_takeover_play_guard() {
    let scene = compile_dsl(TEST_DSL, &CompileOptions::default()).unwrap();
    let session =
        StudioSession::from_scene("scene_cursor", "Cursor & Replay Test", TEST_DSL, scene).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(&server.ws_url())
        .await
        .unwrap();

    // Step forward 20 steps
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(20),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 20),
        other => panic!("expected step 20, got {other:?}"),
    }

    // Seek back to step 5 -> sim_step must be 5
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::Seek,
            branch_id: "main".into(),
            step: Some(5),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 5),
        other => panic!("expected step 5 after Seek, got {other:?}"),
    }

    // StepForward 3 from cursor 5 -> sim_step must be 8
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(3),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 8),
        other => panic!("expected step 8 after StepForward(3) from 5, got {other:?}"),
    }

    // StepBack (no step specified) -> sim_step must be 7
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepBack,
            branch_id: "main".into(),
            step: None,
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 7),
        other => panic!("expected step 7 after StepBack, got {other:?}"),
    }

    // SetPose with valid position + unnormalized quaternion (persists in TimelineStore)
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::SetPose,
            branch: "main".into(),
            target_branch: None,
            at_step: 20,
            entity: Some("slider".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({ "pos": [0.35, 0.25, 0.85], "quat": [0.0, 0.0, 0.0, 2.0] })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::EventAppended { .. }
    ));
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let after_set_pose = match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame {
            sim_step, bodies, ..
        } => {
            assert_eq!(sim_step, 21);
            bodies
                .into_iter()
                .find(|b| b.entity == "slider")
                .expect("slider body")
        }
        other => panic!("expected PoseFrame after SetPose, got {other:?}"),
    };
    assert!((after_set_pose.pos[0] - 0.35).abs() < 0.05);
    assert!((after_set_pose.pos[1] - 0.25).abs() < 0.05);

    // Seek to step 0 and back to step 21 -> SetPose must persist across full replay!
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::Seek,
            branch_id: "main".into(),
            step: Some(0),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    let _ = recv_msg(&mut ws).await;

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::Seek,
            branch_id: "main".into(),
            step: Some(21),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame {
            sim_step, bodies, ..
        } => {
            assert_eq!(sim_step, 21);
            let s = bodies.into_iter().find(|b| b.entity == "slider").unwrap();
            assert!((s.pos[0] - after_set_pose.pos[0]).abs() < 1e-6);
            assert!((s.pos[1] - after_set_pose.pos[1]).abs() < 1e-6);
        }
        other => panic!("expected PoseFrame at 21 after replay, got {other:?}"),
    }

    // SetParam routes through TimelineStore cleanly
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::SetParam,
            branch: "main".into(),
            target_branch: None,
            at_step: 21,
            entity: Some("slider".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({ "mu": 0.75 })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::EventAppended { .. }
    ));
    let _ = recv_msg(&mut ws).await; // timeline_sync
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 22),
        other => panic!("expected step 22 after SetParam, got {other:?}"),
    }

    // Fork at intermediate at_step = 10 -> forked branch must start at step 10
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::Fork,
            branch: "main".into(),
            target_branch: Some("mid_branch".into()),
            at_step: 10,
            entity: None,
            actor: "human:web_viewport".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    let _ = recv_msg(&mut ws).await; // event_appended
    match recv_msg(&mut ws).await {
        ServerToClientMessage::TimelineSync { branches, .. } => {
            let mb = branches.iter().find(|b| b.id == "mid_branch").unwrap();
            assert_eq!(mb.fork_step, 10);
        }
        other => panic!("expected TimelineSync after intermediate fork, got {other:?}"),
    }
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { sim_step, .. } => assert_eq!(sim_step, 10),
        other => panic!("expected PoseFrame at step 10 after intermediate fork, got {other:?}"),
    }

    // TakeoverStart + Play must NOT resume autonomous policy playback (P2-3)
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverStart,
            branch: "mid_branch".into(),
            target_branch: None,
            at_step: 10,
            entity: Some("slider".into()),
            actor: "human:teleop_ik".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    assert!(matches!(
        recv_msg(&mut ws).await,
        ServerToClientMessage::ControlStateChange {
            new_state: ControlState::HumanTakeover,
            ..
        }
    ));
    let _ = recv_msg(&mut ws).await; // event_appended

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::Play,
            branch_id: "mid_branch".into(),
            step: None,
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame {
            sim_step,
            control_state,
            ..
        } => {
            assert_eq!(sim_step, 10);
            assert_eq!(control_state, ControlState::HumanTakeover);
        }
        other => panic!("expected static PoseFrame in HumanTakeover, got {other:?}"),
    }
    // Wait briefly and verify no ticker frames advance sim_step while in HumanTakeover
    let maybe_next = tokio::time::timeout(std::time::Duration::from_millis(80), ws.next()).await;
    assert!(
        maybe_next.is_err(),
        "Play during HumanTakeover must not stream autonomous ticker frames"
    );

    server.shutdown();
}

#[tokio::test]
async fn ws_policy_under_perturbation_auto_recovers_to_policy_autonomous() {
    let scene = compile_dsl(TEST_DSL, &CompileOptions::default()).unwrap();
    let session = StudioSession::from_scene(
        "scene_perturb_recover",
        "Perturbation Recovery Test",
        TEST_DSL,
        scene,
    )
    .unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(&server.ws_url())
        .await
        .unwrap();

    // 1. Trigger DragPerturb -> enters POLICY_UNDER_PERTURBATION
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::DragPerturb,
            branch: "main".into(),
            target_branch: None,
            at_step: 0,
            entity: Some("slider".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({ "force": [2.5, 0.0, 0.0], "duration_steps": 5 })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            ..
        } => {
            assert_eq!(prev_state, ControlState::PolicyAutonomous);
            assert_eq!(new_state, ControlState::PolicyUnderPerturbation);
        }
        other => panic!("expected POLICY_UNDER_PERTURBATION ControlStateChange, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // 2. Step forward past duration_steps (5 steps) -> automatic recovery ControlStateChange emitted!
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(6),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            reason,
            ..
        } => {
            assert_eq!(prev_state, ControlState::PolicyUnderPerturbation);
            assert_eq!(new_state, ControlState::PolicyAutonomous);
            assert_eq!(reason.as_deref(), Some("perturbation_recovered"));
        }
        other => panic!("expected automatic recovery to POLICY_AUTONOMOUS, got {other:?}"),
    }
    match recv_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame { control_state, .. } => {
            assert_eq!(control_state, ControlState::PolicyAutonomous);
        }
        other => panic!("expected PoseFrame in POLICY_AUTONOMOUS, got {other:?}"),
    }

    // 3. Also test wall-clock settle recovery (no StepForward sent): ApplyImpulse -> auto-recovers via ticker
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::ApplyImpulse,
            branch: "main".into(),
            target_branch: None,
            at_step: 7,
            entity: Some("slider".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({ "force": [1.5, 0.0, 0.0] })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange { new_state, .. } => {
            assert_eq!(new_state, ControlState::PolicyUnderPerturbation);
        }
        other => panic!("expected POLICY_UNDER_PERTURBATION, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // Wait for automatic wall-clock settle broadcast back to POLICY_AUTONOMOUS
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            ..
        } => {
            assert_eq!(prev_state, ControlState::PolicyUnderPerturbation);
            assert_eq!(new_state, ControlState::PolicyAutonomous);
        }
        other => panic!("expected wall-clock recovery to POLICY_AUTONOMOUS, got {other:?}"),
    }

    server.shutdown();
}

#[tokio::test]
async fn p2_3_overlapping_perturbations_max_clear_step_and_long_wrench_not_cut_off_at_120ms() {
    let scene = compile_dsl(TEST_DSL, &CompileOptions::default()).unwrap();
    let mut session = StudioSession::from_scene(
        "scene_p2_3_perturb",
        "P2-3 Perturbation Overlap & Duration Test",
        TEST_DSL,
        scene,
    )
    .unwrap();

    // 1. Apply a long-duration wrench (200 steps @ dt=2ms = 400ms sim time) at step 0 -> clear_step = 200
    let (_, bcast1) = session.handle_message(ClientToServerMessage::InterveneCmd {
        action: ClientInterveneAction::DragPerturb,
        branch: "main".into(),
        target_branch: None,
        at_step: 0,
        entity: Some("slider".into()),
        actor: "human:web_viewport".into(),
        payload: Some(json!({ "force": [2.0, 0.0, 0.0], "duration_steps": 200 })),
    });
    assert!(bcast1.iter().any(|m| matches!(
        m,
        ServerToClientMessage::ControlStateChange {
            new_state: ControlState::PolicyUnderPerturbation,
            ..
        }
    )));
    assert_eq!(session.control_state, ControlState::PolicyUnderPerturbation);

    // 2. Apply a shorter overlapping wrench (5 steps) at step 1 -> clear_step MUST remain max(200, 6) = 200!
    let _ = session.handle_message(ClientToServerMessage::InterveneCmd {
        action: ClientInterveneAction::ApplyImpulse,
        branch: "main".into(),
        target_branch: None,
        at_step: 1,
        entity: Some("slider".into()),
        actor: "human:web_viewport".into(),
        payload: Some(json!({ "force": [1.0, 0.0, 0.0], "duration_steps": 5 })),
    });

    // Wait 140ms (> old 120ms wall-clock cutoff!): long 400ms wrench must NOT be prematurely cut off!
    std::thread::sleep(std::time::Duration::from_millis(140));
    assert!(
        session.poll_perturbation_recovery().is_none(),
        "long-duration wrench (400ms sim) must NOT be cut off by 120ms wall-clock timer"
    );
    assert_eq!(session.control_state, ControlState::PolicyUnderPerturbation);

    // Also verify while playing=true, stepping to step 100 (< 200) does NOT recover early
    // even if a shorter overlapping perturbation (duration_steps=5) was injected!
    session.playing = true;
    session.step_active(98).unwrap();
    assert!(session.current_step() >= 100 && session.current_step() < 200);
    assert!(
        session.poll_perturbation_recovery().is_none(),
        "shorter overlapping perturbation must NOT shorten perturbation_clear_step below 200"
    );

    // 3. Apply a longer overlapping wrench extending clear_step from 200 to current_step + 150 (250)
    let cur = session.current_step();
    let _ = session.handle_message(ClientToServerMessage::InterveneCmd {
        action: ClientInterveneAction::DragPerturb,
        branch: "main".into(),
        target_branch: None,
        at_step: cur,
        entity: Some("slider".into()),
        actor: "human:web_viewport".into(),
        payload: Some(json!({ "force": [1.5, 0.0, 0.0], "duration_steps": 150 })),
    });
    let expected_clear = cur + 150;

    // Advancing past original clear_step=200 but before expected_clear must still be perturbed
    let advance_to_210 = 210u64.saturating_sub(session.current_step());
    if advance_to_210 > 0 {
        session.step_active(advance_to_210).unwrap();
    }
    assert!(session.current_step() < expected_clear);
    assert!(
        session.poll_perturbation_recovery().is_none(),
        "longer overlapping perturbation must extend perturbation_clear_step via .max()"
    );

    // Advancing to expected_clear recovers cleanly to PolicyAutonomous
    let remaining = expected_clear - session.current_step();
    session.step_active(remaining).unwrap();
    let rec = session
        .poll_perturbation_recovery()
        .expect("must recover once current_step reaches extended perturbation_clear_step");
    assert!(matches!(
        rec,
        ServerToClientMessage::ControlStateChange {
            prev_state: ControlState::PolicyUnderPerturbation,
            new_state: ControlState::PolicyAutonomous,
            ..
        }
    ));
    assert_eq!(session.control_state, ControlState::PolicyAutonomous);
}

#[tokio::test]
async fn ws_0_2_0_embodied_camera_pip_joint_telemetry_and_policy_status() {
    let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let sc_path = repo_root.join("examples").join("scenario_c_grasp.actua");
    let src = std::fs::read_to_string(&sc_path).unwrap();
    let base_dir = sc_path.parent().unwrap().to_path_buf();
    let opts = CompileOptions {
        base_dir: Some(base_dir.clone()),
        cache_dir: Some(std::env::temp_dir().join("actua-server-m2-test-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&base_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &opts).unwrap();
    let mut session =
        StudioSession::from_scene("scene_c_tabletop_grasp", "Scenario C", src, scene).unwrap();
    let _ = session.update_policy_status(
        "mock-vla-chunk16",
        true,
        50.0,
        1.42,
        actua_server::PolicyClockMode::Lockstep,
        16,
        3,
        1,
    );
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(server.ws_url())
        .await
        .unwrap();

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ClientHello {
            client_id: "studio-m2-test".into(),
            protocol_ver: "0.2.0".into(),
            capabilities: ClientCapabilities {
                supports_handoff_blending: true,
                default_handoff_blend_ms: 200,
                supports_human_perturb: true,
                supports_drag_ik: None,
                supports_dataset_export: None,
                supports_scene_graph: None,
            },
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    // Expect M1 4-frame handshake first (backward-compatible M2 client receiving WS 0.4.0)
    match recv_msg(&mut ws).await {
        ServerToClientMessage::SessionHello { protocol_ver, .. } => {
            assert_eq!(protocol_ver, STUDIO_PROTOCOL_VERSION);
            assert_eq!(protocol_ver, "0.4.0");
        }
        other => panic!("expected SessionHello, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // authority_handoff
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // Next come M2 v0.2.0 frames: joint_telemetry_frame, 4x camera_pip_frame (wrist+third_person RGB+Depth), policy_status
    let mut saw_joint_telemetry = false;
    let mut pip_keys: Vec<(String, actua_server::CameraPipEncoding)> = Vec::new();
    let mut saw_policy_status = false;

    for _ in 0..6 {
        match recv_msg(&mut ws).await {
            ServerToClientMessage::JointTelemetryFrame {
                joints,
                ee_pos_err_m,
                stage_progress,
                ..
            } => {
                saw_joint_telemetry = true;
                assert!(
                    !joints.is_empty() && joints.len() <= actua_server::MAX_JOINT_TELEMETRY_COUNT
                );
                for j in &joints {
                    assert!(!j.name.trim().is_empty() && j.name.len() <= 64);
                    assert!(j.torque_limit_nm > 0.0);
                    assert!(j.limit_max_rad > j.limit_min_rad);
                }
                assert!(ee_pos_err_m >= 0.0);
                assert!((0.0..=1.0).contains(&stage_progress));
            }
            ServerToClientMessage::CameraPipFrame {
                camera_id,
                encoding,
                width,
                height,
                data_b64,
                depth_min_m,
                depth_max_m,
                ..
            } => {
                assert!(actua_server::is_safe_camera_id(&camera_id));
                assert!((1..=actua_server::MAX_CAMERA_PIP_DIMENSION).contains(&width));
                assert!((1..=actua_server::MAX_CAMERA_PIP_DIMENSION).contains(&height));
                assert!(!data_b64.is_empty() && data_b64.len() % 4 == 0);
                assert!(data_b64.len() <= actua_server::MAX_CAMERA_PIP_B64_LENGTH);
                if encoding == actua_server::CameraPipEncoding::Depth16PngB64 {
                    let lo = depth_min_m.expect("depth_min_m");
                    let hi = depth_max_m.expect("depth_max_m");
                    assert!(lo >= 0.0 && hi > lo);
                }
                pip_keys.push((camera_id, encoding));
            }
            ServerToClientMessage::PolicyStatus {
                policy_name,
                connected,
                control_hz,
                p99_latency_ms,
                action_chunk_len,
                action_chunk_idx,
                reset_action_chunk_count,
                ..
            } => {
                saw_policy_status = true;
                assert_eq!(policy_name, "mock-vla-chunk16");
                assert!(connected);
                assert!(control_hz >= 0.0 && p99_latency_ms >= 0.0);
                assert!(action_chunk_len >= 1);
                assert_eq!(action_chunk_idx, 3);
                assert_eq!(reset_action_chunk_count, 1);
            }
            other => panic!("unexpected M2 stream frame: {other:?}"),
        }
    }

    assert!(saw_joint_telemetry);
    assert!(saw_policy_status);
    assert_eq!(pip_keys.len(), 4);
    assert!(pip_keys.contains(&("wrist".into(), actua_server::CameraPipEncoding::Rgb8PngB64)));
    assert!(pip_keys.contains(&(
        "wrist".into(),
        actua_server::CameraPipEncoding::Depth16PngB64
    )));
    assert!(pip_keys.contains(&(
        "third_person".into(),
        actua_server::CameraPipEncoding::Rgb8PngB64
    )));
    assert!(pip_keys.contains(&(
        "third_person".into(),
        actua_server::CameraPipEncoding::Depth16PngB64
    )));

    server.shutdown();
}

#[tokio::test]
async fn ws_0_3_0_spring_drag_ik_takeover_human_diff_and_sandboxed_export() {
    let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let examples_dir = repo_root.join("examples");
    let sc_path = examples_dir.join("scenario_c_grasp.actua");
    let src = std::fs::read_to_string(&sc_path).unwrap();
    let opts = CompileOptions {
        base_dir: Some(examples_dir.clone()),
        cache_dir: Some(std::env::temp_dir().join("actua-server-m3-test-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&examples_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &opts).unwrap();

    let export_dir =
        std::env::temp_dir().join(format!("actua-server-m3-export-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&export_dir);
    std::fs::create_dir_all(&export_dir).unwrap();

    let session = StudioSession::from_scene("scene_c_tabletop_grasp", "Scenario C", src, scene)
        .unwrap()
        .with_export_root(export_dir.clone())
        .with_asset_search_roots(vec![examples_dir]);
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(server.ws_url())
        .await
        .unwrap();

    // 1. WS 0.3.0 client_hello with M3 capabilities
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ClientHello {
            client_id: "studio-m3-test".into(),
            protocol_ver: "0.3.0".into(),
            capabilities: ClientCapabilities {
                supports_handoff_blending: true,
                default_handoff_blend_ms: 200,
                supports_human_perturb: true,
                supports_drag_ik: Some(true),
                supports_dataset_export: Some(true),
                supports_scene_graph: Some(true),
            },
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    // Drain 10 handshake frames (4 M1 + 6 M2)
    let mut cup_init_pos = [0.14, -0.04, 0.80];
    for _ in 0..10 {
        if let ServerToClientMessage::PoseFrame { bodies, .. } = recv_msg(&mut ws).await {
            if let Some(cup) = bodies.iter().find(|b| b.entity == "cup") {
                cup_init_pos = cup.pos;
            }
        }
    }

    // 2. Deterministic virtual spring-damper drag_perturb on `cup`
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::DragPerturb,
            branch: "main".into(),
            target_branch: None,
            at_step: 0,
            entity: Some("cup".into()),
            actor: "human:web_viewport".into(),
            payload: Some(json!({
                "target_pos": [cup_init_pos[0] + 0.06, cup_init_pos[1] + 0.04, cup_init_pos[2] + 0.02],
                "kp": 180.0,
                "kd": 18.0,
                "max_force": 15.0,
                "duration_steps": 15
            })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange { new_state, .. } => {
            assert_eq!(new_state, ControlState::PolicyUnderPerturbation);
        }
        other => panic!("expected PolicyUnderPerturbation, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // 3. WS 0.3.0 `drag_ik_target` (SimWeb PR #10 exact JSON shape!)
    let drag_ik_json = json!({
        "type": "drag_ik_target",
        "target_pos": [0.12, 0.02, 0.92],
        "target_quat": [0.0, 0.0, 0.0, 1.0],
        "gripper_open": 0.65,
        "max_linear_vel_m_s": 0.8,
        "source": "mouse_gizmo"
    });
    ws.send(Message::Text(drag_ik_json.to_string()))
        .await
        .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            new_state,
            reset_action_chunk,
            ..
        } => {
            assert_eq!(new_state, ControlState::HumanTakeover);
            assert!(reset_action_chunk);
        }
        other => panic!("expected HUMAN_TAKEOVER from drag_ik_target, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // pose_frame
    let _ = recv_msg(&mut ws).await; // joint_telemetry_frame

    // 4. Takeover handoff (200ms smoothstep -> POLICY_AUTONOMOUS)
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverHandoff,
            branch: "main".into(),
            target_branch: None,
            at_step: 16,
            entity: Some("arm".into()),
            actor: "human:teleop_ik".into(),
            payload: Some(json!({ "blend_duration_ms": 200 })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            prev_state,
            new_state,
            reset_action_chunk,
            blend_duration_ms,
            ..
        } => {
            assert_eq!(prev_state, ControlState::HumanTakeover);
            assert_eq!(new_state, ControlState::HandoffBlending);
            assert!(reset_action_chunk);
            assert_eq!(blend_duration_ms, 200);
        }
        other => panic!("expected HANDOFF_BLENDING, got {other:?}"),
    }
    let _ = recv_msg(&mut ws).await; // event_appended
    let _ = recv_msg(&mut ws).await; // timeline_sync
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            new_state: ControlState::PolicyAutonomous,
            ..
        } => {}
        other => panic!("expected POLICY_AUTONOMOUS completion, got {other:?}"),
    }

    // 5. `send_diff` -> emits SimWeb PR #10 exact `human_diff_ready` frame
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::SendDiff,
            branch: "main".into(),
            target_branch: None,
            at_step: 16,
            entity: Some("cup".into()),
            actor: "human:web_viewport".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    let _ = recv_msg(&mut ws).await; // event_appended
    match recv_msg(&mut ws).await {
        ServerToClientMessage::HumanDiffReady {
            diff_id,
            intervention_kind,
            entity,
            step_range,
            delta_summary,
            metric_deltas,
            token_estimate,
            cause_summary,
        } => {
            assert!(actua_server::is_safe_diff_id(&diff_id));
            assert!(!intervention_kind.is_empty() && intervention_kind.len() <= 64);
            assert!(!entity.is_empty() && entity.len() <= 128);
            assert!(step_range[1] >= step_range[0]);
            assert!(!delta_summary.is_empty());
            assert!(metric_deltas.len() <= actua_server::MAX_HUMAN_DIFF_METRIC_KEYS);
            assert!(token_estimate > 0 && token_estimate < 300);
            assert!(!cause_summary.is_empty());
        }
        other => panic!("expected HumanDiffReady, got {other:?}"),
    }

    // 6. WS 0.3.0 `export_dataset` (SimWeb PR #10 exact JSON shape!)
    // 6a. actuabundle -> ok=true with valid SHA-256 and readable ZIP file inside export_root
    let exp_bundle = json!({
        "type": "export_dataset",
        "format": "actuabundle",
        "branch_id": "main",
        "include_cameras": false
    });
    ws.send(Message::Text(exp_bundle.to_string()))
        .await
        .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ExportResult {
            format,
            ok,
            output_path,
            episode_steps,
            human_intervention_steps,
            sha256,
            error,
        } => {
            assert_eq!(format, actua_server::DatasetExportFormat::Actuabundle);
            assert!(ok, "export_dataset actuabundle failed: {error:?}");
            assert!(!output_path.is_empty());
            assert!(episode_steps > 0);
            assert!(human_intervention_steps > 0);
            assert_eq!(sha256.len(), 64);
            assert!(error.is_none());
            let loaded =
                actua_timeline::ActuaBundle::load_from_path(std::path::Path::new(&output_path))
                    .expect("exported bundle must be valid ZIP ActuaBundle");
            assert_eq!(loaded.trajectory_sha256, sha256);
        }
        other => panic!("expected ExportResult(actuabundle), got {other:?}"),
    }

    // 6b. lerobot (with include_cameras=true) -> ok=true with LeRobot v2 Parquet + aligned PNGs
    let exp_lerobot = json!({
        "type": "export_dataset",
        "format": "lerobot",
        "branch_id": "main",
        "include_cameras": true
    });
    ws.send(Message::Text(exp_lerobot.to_string()))
        .await
        .unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ExportResult {
            format,
            ok,
            output_path,
            episode_steps,
            human_intervention_steps,
            sha256,
            error,
        } => {
            assert_eq!(format, actua_server::DatasetExportFormat::Lerobot);
            assert!(ok, "export_dataset lerobot failed: {error:?}");
            assert!(!output_path.is_empty());
            assert!(episode_steps > 0);
            assert!(human_intervention_steps > 0);
            assert_eq!(sha256.len(), 64);
            assert!(error.is_none());
            let lr_root = std::path::Path::new(&output_path);
            assert!(lr_root.join("meta/info.json").exists());
            assert!(lr_root.join("meta/episodes.jsonl").exists());
            assert!(lr_root.join("meta/tasks.jsonl").exists());
            assert!(lr_root
                .join("data/chunk-000/episode_000000.parquet")
                .exists());
            assert!(lr_root
                .join("images/observation.images.cam_wrist/episode_000000/frame_000000.png")
                .exists());
        }
        other => panic!("expected ExportResult(lerobot), got {other:?}"),
    }

    // 6c. rlds (with include_cameras=false) -> ok=true with RLDS manifest + JSONL episode
    let exp_rlds = json!({
        "type": "export_dataset",
        "format": "rlds",
        "branch_id": "main",
        "include_cameras": false
    });
    ws.send(Message::Text(exp_rlds.to_string())).await.unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ExportResult {
            format,
            ok,
            output_path,
            episode_steps,
            human_intervention_steps,
            sha256,
            error,
        } => {
            assert_eq!(format, actua_server::DatasetExportFormat::Rlds);
            assert!(ok, "export_dataset rlds failed: {error:?}");
            assert!(!output_path.is_empty());
            assert!(episode_steps > 0);
            assert!(human_intervention_steps > 0);
            assert_eq!(sha256.len(), 64);
            assert!(error.is_none());
            let rlds_root = std::path::Path::new(&output_path);
            assert!(rlds_root.join("dataset_info.json").exists());
            assert!(rlds_root.join("features.json").exists());
            assert!(rlds_root.join("episodes/episode_000000.jsonl").exists());
        }
        other => panic!("expected ExportResult(rlds), got {other:?}"),
    }

    // 6d. unsafe branch_id ("../escape") -> rejected cleanly with ok=false
    let exp_bad = json!({
        "type": "export_dataset",
        "format": "actuabundle",
        "branch_id": "../escape",
        "include_cameras": false
    });
    ws.send(Message::Text(exp_bad.to_string())).await.unwrap();
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ExportResult { ok, error, .. } => {
            assert!(!ok);
            assert!(error.is_some());
        }
        other => panic!("expected ExportResult(error) for unsafe branch_id, got {other:?}"),
    }

    server.shutdown();
    let _ = std::fs::remove_dir_all(&export_dir);
}

#[tokio::test]
async fn p2_1_drag_perturb_released_clears_without_extra_steps_and_apply_impulse_converts_ns_to_newtons(
) {
    let dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, seed: 42 }
floor = plane() | mat("concrete")
box_a = box(0.2m, 0.2m, 0.2m) | mass(1.0 kg) | mat("wood") | on(floor.top, at=(0, 0))
"#;
    let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
    let session =
        StudioSession::from_scene("p2_1_test", "P2-1 Test", dsl.to_string(), scene).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();

    let (mut ws, _) = tokio_tungstenite::connect_async(server.ws_url())
        .await
        .unwrap();
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ClientHello {
            client_id: "p2_1_test".into(),
            protocol_ver: "0.3.0".into(),
            capabilities: ClientCapabilities {
                supports_handoff_blending: true,
                default_handoff_blend_ms: 200,
                supports_human_perturb: true,
                supports_drag_ik: Some(true),
                supports_dataset_export: Some(true),
                supports_scene_graph: Some(true),
            },
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    let _ = recv_msg(&mut ws).await; // server_hello
    let _ = recv_msg(&mut ws).await; // scene_init
    let _ = recv_msg(&mut ws).await; // timeline_sync
    let _ = recv_msg(&mut ws).await; // pose_frame

    // 1. Start a DragPerturb -> enters POLICY_UNDER_PERTURBATION and advances 1 step
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::DragPerturb,
            branch: "main".into(),
            target_branch: None,
            at_step: 0,
            entity: Some("box_a".into()),
            actor: "human:viewport_drag".into(),
            payload: Some(json!({
                "target_pos": [0.3, 0.0, 0.12],
                "kp": 80.0,
                "kd": 8.0,
                "max_force_n": 25.0,
                "duration_steps": 20
            })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    let mut step_after_drag = 0u64;
    let mut saw_perturbed = false;
    for _ in 0..5 {
        match recv_msg(&mut ws).await {
            ServerToClientMessage::ControlStateChange { new_state, .. } => {
                if new_state == ControlState::PolicyUnderPerturbation {
                    saw_perturbed = true;
                }
            }
            ServerToClientMessage::PoseFrame { sim_step, .. } => {
                step_after_drag = sim_step;
                break;
            }
            _ => {}
        }
    }
    assert!(saw_perturbed, "expected PolicyUnderPerturbation on drag");
    assert_eq!(step_after_drag, 1);

    // 2. Send DragPerturb with released=true -> must immediately clear active spring and return
    //    to PolicyAutonomous WITHOUT advancing any extra drag steps!
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::DragPerturb,
            branch: "main".into(),
            target_branch: None,
            at_step: step_after_drag,
            entity: Some("box_a".into()),
            actor: "human:viewport_drag".into(),
            payload: Some(json!({ "released": true })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    let mut saw_released_auto = false;
    let mut step_after_release = u64::MAX;
    for _ in 0..4 {
        match recv_msg(&mut ws).await {
            ServerToClientMessage::ControlStateChange {
                prev_state,
                new_state,
                reason,
                ..
            } => {
                assert_eq!(prev_state, ControlState::PolicyUnderPerturbation);
                assert_eq!(new_state, ControlState::PolicyAutonomous);
                assert_eq!(reason.as_deref(), Some("drag_perturb_released"));
                saw_released_auto = true;
            }
            ServerToClientMessage::PoseFrame { sim_step, .. } => {
                step_after_release = sim_step;
                break;
            }
            _ => {}
        }
    }
    assert!(
        saw_released_auto,
        "released=true must transition back to PolicyAutonomous"
    );
    assert_eq!(
        step_after_release, step_after_drag,
        "released=true must NOT advance extra drag steps"
    );

    // 3. ApplyImpulse with impulse_ns=[0.5, 0.0, 0.0] over duration_steps=5 (dt=2ms -> dur=10ms => F=50N)
    //    On a 1 kg box over 1 step (2ms), F=50N yields dv_x ~= 0.1 m/s (vs 0.001 m/s if attenuated 100x!).
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::ApplyImpulse,
            branch: "main".into(),
            target_branch: None,
            at_step: step_after_release,
            entity: Some("box_a".into()),
            actor: "human:viewport_impulse".into(),
            payload: Some(json!({
                "impulse_ns": [0.5, 0.0, 0.0],
                "duration_steps": 5
            })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    let mut box_vx_after_step1 = 0.0f64;
    let mut logged_desc = String::new();
    for _ in 0..6 {
        match recv_msg(&mut ws).await {
            ServerToClientMessage::EventAppended { event } => {
                logged_desc = event.description;
            }
            ServerToClientMessage::PoseFrame { bodies, .. } => {
                if let Some(b) = bodies.iter().find(|b| b.entity == "box_a") {
                    box_vx_after_step1 = b.lin_vel[0];
                }
                break;
            }
            _ => {}
        }
    }
    assert!(
        logged_desc.contains("50.00"),
        "expected converted force 50.00 N in event description, got: {logged_desc}"
    );
    assert!(
        box_vx_after_step1 > 0.05,
        "expected physical velocity from converted 50N force (dv_x ~ 0.1 m/s), got {box_vx_after_step1}"
    );

    server.shutdown();
}

#[cfg(unix)]
#[tokio::test]
async fn p0_1_ws_export_dataset_blocks_file_and_directory_dangling_symlinks_all_three_formats() {
    use std::os::unix::fs::symlink;

    let dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, control_rate: 50Hz, seed: 42 }
floor = plane() | mat("concrete")
box_a = box(0.2m, 0.2m, 0.2m) | mass(1.0 kg) | mat("wood") | on(floor.top, at=(0, 0))
"#;
    let scene = compile_dsl(dsl, &CompileOptions::default()).unwrap();
    let export_root =
        std::env::temp_dir().join(format!("actua-p0-1-sandbox-root-{}", std::process::id()));
    let outside_base =
        std::env::temp_dir().join(format!("actua-p0-1-outside-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&export_root);
    let _ = std::fs::remove_dir_all(&outside_base);
    std::fs::create_dir_all(&export_root).unwrap();

    let outside_file = outside_base.join("pwn_bundle.actuabundle");
    let outside_lr_dir = outside_base.join("pwn_lerobot");
    let outside_rlds_dir = outside_base.join("pwn_rlds");

    // Plant both a file dangling symlink and directory dangling symlinks inside --root!
    symlink(&outside_file, export_root.join("dangling_file.actuabundle")).unwrap();
    symlink(&outside_lr_dir, export_root.join("dangling_lr_dir")).unwrap();
    symlink(&outside_rlds_dir, export_root.join("dangling_rlds_dir")).unwrap();

    let session = StudioSession::from_scene("p0_1_test", "P0-1 Test", dsl.to_string(), scene)
        .unwrap()
        .with_export_root(export_root.clone());
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(server.ws_url())
        .await
        .unwrap();

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ClientHello {
            client_id: "p0_1_client".into(),
            protocol_ver: "0.3.0".into(),
            capabilities: ClientCapabilities {
                supports_handoff_blending: true,
                default_handoff_blend_ms: 200,
                supports_human_perturb: true,
                supports_drag_ik: Some(true),
                supports_dataset_export: Some(true),
                supports_scene_graph: Some(true),
            },
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    for _ in 0..4 {
        let _ = recv_msg(&mut ws).await;
    }

    let attacks = [
        ("actuabundle", "dangling_file.actuabundle"),
        ("lerobot", "dangling_lr_dir"),
        ("rlds", "dangling_rlds_dir/nested_export"),
    ];
    for (fmt, out_rel) in attacks {
        let req = json!({
            "type": "export_dataset",
            "format": fmt,
            "branch_id": "main",
            "include_cameras": false,
            "out": out_rel
        });
        ws.send(Message::Text(req.to_string())).await.unwrap();
        match recv_msg(&mut ws).await {
            ServerToClientMessage::ExportResult { ok, error, .. } => {
                assert!(
                    !ok,
                    "WS export_dataset({fmt}, out={out_rel}) MUST reject dangling symlink"
                );
                assert!(
                    error.as_deref().unwrap_or("").contains("symlink"),
                    "expected symlink error for {fmt}, got {error:?}"
                );
            }
            other => panic!("expected ExportResult(error) for {fmt}, got {other:?}"),
        }
    }

    assert!(
        !outside_base.exists()
            && !outside_file.exists()
            && !outside_lr_dir.exists()
            && !outside_rlds_dir.exists(),
        "ZERO files or directories may be created outside --root sandbox!"
    );

    server.shutdown();
    let _ = std::fs::remove_dir_all(&export_root);
    let _ = std::fs::remove_dir_all(&outside_base);
}

#[tokio::test]
async fn p1_1_ws_export_preserves_multi_frame_human_takeover_and_200ms_handoff_blending_masks() {
    let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let examples_dir = repo_root.join("examples");
    let sc_path = examples_dir.join("scenario_c_grasp.actua");
    let src = std::fs::read_to_string(&sc_path).unwrap();
    let opts = CompileOptions {
        base_dir: Some(examples_dir.clone()),
        cache_dir: Some(std::env::temp_dir().join("actua-server-p1-1-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&examples_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &opts).unwrap();

    let export_dir =
        std::env::temp_dir().join(format!("actua-server-p1-1-export-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&export_dir);
    std::fs::create_dir_all(&export_dir).unwrap();

    let session = StudioSession::from_scene("p1_1_scene", "P1-1 Scenario C", src, scene)
        .unwrap()
        .with_export_root(export_dir.clone())
        .with_asset_search_roots(vec![examples_dir]);
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();
    let (mut ws, _) = tokio_tungstenite::connect_async(server.ws_url())
        .await
        .unwrap();

    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ClientHello {
            client_id: "p1_1_client".into(),
            protocol_ver: "0.3.0".into(),
            capabilities: ClientCapabilities {
                supports_handoff_blending: true,
                default_handoff_blend_ms: 200,
                supports_human_perturb: true,
                supports_drag_ik: Some(true),
                supports_dataset_export: Some(true),
                supports_scene_graph: Some(true),
            },
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    for _ in 0..10 {
        let _ = recv_msg(&mut ws).await;
    }

    // Helper: step forward N sim steps and drain until the resulting PoseFrame arrives.
    async fn step_forward(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        sim_steps: u64,
    ) {
        ws.send(Message::Text(
            serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
                action: PlaybackAction::StepForward,
                branch_id: "main".into(),
                step: Some(sim_steps),
                time_s: None,
                speed: None,
            })
            .unwrap(),
        ))
        .await
        .unwrap();
        // Wait for PoseFrame + embodied stream frames (drain until PolicyStatusFrame)
        loop {
            if matches!(
                recv_msg(ws).await,
                ServerToClientMessage::PolicyStatus { .. }
            ) {
                break;
            }
        }
    }

    // 1. 20 autonomous control frames (200 sim steps at dt=2ms, 50Hz => period=10)
    step_forward(&mut ws, 200).await;

    // 2. Engage HUMAN_TAKEOVER -> run 15 takeover control frames (150 sim steps)
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverStart,
            branch: "main".into(),
            target_branch: None,
            at_step: 200,
            entity: Some("arm".into()),
            actor: "human:teleop_ik".into(),
            payload: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    loop {
        if matches!(
            recv_msg(&mut ws).await,
            ServerToClientMessage::EventAppended { .. }
        ) {
            break;
        }
    }
    // Drive 2 Drag-IK frames (20 steps) + 13 plain takeover frames (130 steps) = 15 HUMAN_TAKEOVER frames!
    let ik_msg = json!({
        "type": "drag_ik_target",
        "target_pos": [0.22, 0.02, 0.90],
        "target_quat": [0.0, 0.0, 0.0, 1.0],
        "gripper_open": 0.4,
        "max_linear_vel_m_s": 0.5,
        "source": "mouse_gizmo",
        "steps": 20
    });
    ws.send(Message::Text(ik_msg.to_string())).await.unwrap();
    loop {
        if matches!(
            recv_msg(&mut ws).await,
            ServerToClientMessage::JointTelemetryFrame { .. }
        ) {
            break;
        }
    }
    step_forward(&mut ws, 130).await;

    // 3. Trigger 200ms HANDOFF_BLENDING -> step 10 blending frames (100 sim steps = 200ms)
    //    + 5 autonomous tail frames (50 sim steps) = 50 total frames!
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::InterveneCmd {
            action: ClientInterveneAction::TakeoverHandoff,
            branch: "main".into(),
            target_branch: None,
            at_step: 350,
            entity: Some("arm".into()),
            actor: "human:teleop_ik".into(),
            payload: Some(json!({ "blend_duration_ms": 200 })),
        })
        .unwrap(),
    ))
    .await
    .unwrap();
    loop {
        if matches!(
            recv_msg(&mut ws).await,
            ServerToClientMessage::TimelineSync { .. }
        ) {
            break;
        }
    }
    // Step 100 sim steps (200ms HANDOFF_BLENDING) + 50 sim steps (POLICY_AUTONOMOUS tail)
    step_forward(&mut ws, 100).await;
    step_forward(&mut ws, 50).await;

    // 4. Export BOTH LeRobot v2 and RLDS via live WS `export_dataset`
    ws.send(Message::Text(
        json!({
            "type": "export_dataset",
            "format": "lerobot",
            "branch_id": "main",
            "include_cameras": false
        })
        .to_string(),
    ))
    .await
    .unwrap();
    let lr_out_path = loop {
        if let ServerToClientMessage::ExportResult {
            format,
            ok,
            output_path,
            episode_steps,
            human_intervention_steps,
            error,
            ..
        } = recv_msg(&mut ws).await
        {
            assert_eq!(format, actua_server::DatasetExportFormat::Lerobot);
            assert!(ok, "lerobot export failed: {error:?}");
            assert_eq!(episode_steps, 50, "expected 50 total control frames");
            assert_eq!(
                human_intervention_steps, 25,
                "expected 15 HUMAN_TAKEOVER + 10 HANDOFF_BLENDING = 25 human_intervention_steps"
            );
            break output_path;
        }
    };
    let pq_bytes = std::fs::read(
        std::path::Path::new(&lr_out_path).join("data/chunk-000/episode_000000.parquet"),
    )
    .expect("exported LeRobot Parquet readable");
    assert_eq!(&pq_bytes[..4], b"PAR1");
    assert_eq!(&pq_bytes[pq_bytes.len() - 4..], b"PAR1");
    let pq_lossy = String::from_utf8_lossy(&pq_bytes);
    assert!(pq_lossy.contains("HUMAN_TAKEOVER"));
    assert!(pq_lossy.contains("HANDOFF_BLENDING"));
    assert!(pq_lossy.contains("POLICY_AUTONOMOUS"));

    ws.send(Message::Text(
        json!({
            "type": "export_dataset",
            "format": "rlds",
            "branch_id": "main",
            "include_cameras": false
        })
        .to_string(),
    ))
    .await
    .unwrap();
    let rlds_out_path = loop {
        if let ServerToClientMessage::ExportResult {
            format,
            ok,
            output_path,
            episode_steps,
            human_intervention_steps,
            error,
            ..
        } = recv_msg(&mut ws).await
        {
            assert_eq!(format, actua_server::DatasetExportFormat::Rlds);
            assert!(ok, "rlds export failed: {error:?}");
            assert_eq!(episode_steps, 50);
            assert_eq!(human_intervention_steps, 25);
            break output_path;
        }
    };

    // Parse RLDS episode_000000.jsonl frame-by-frame to verify exact labels across all 50 frames!
    let rlds_lines: Vec<serde_json::Value> = std::fs::read_to_string(
        std::path::Path::new(&rlds_out_path).join("episodes/episode_000000.jsonl"),
    )
    .unwrap()
    .lines()
    .filter(|l| !l.trim().is_empty())
    .map(|l| serde_json::from_str(l).unwrap())
    .collect();
    assert_eq!(rlds_lines.len(), 50);
    for (idx, row) in rlds_lines.iter().enumerate() {
        let cs = row["control_state"].as_str().unwrap();
        let hi = row["is_human_intervention"].as_bool().unwrap();
        if idx < 20 {
            assert_eq!(cs, "POLICY_AUTONOMOUS", "frame {idx}");
            assert!(
                !hi,
                "frame {idx} autonomous must have is_human_intervention=false"
            );
        } else if idx < 35 {
            assert_eq!(cs, "HUMAN_TAKEOVER", "frame {idx}");
            assert!(
                hi,
                "frame {idx} HUMAN_TAKEOVER must have is_human_intervention=true"
            );
        } else if idx < 45 {
            assert_eq!(cs, "HANDOFF_BLENDING", "frame {idx}");
            assert!(
                hi,
                "frame {idx} HANDOFF_BLENDING must have is_human_intervention=true"
            );
        } else {
            assert_eq!(cs, "POLICY_AUTONOMOUS", "frame {idx}");
            assert!(
                !hi,
                "frame {idx} post-handoff autonomous must have is_human_intervention=false"
            );
        }
    }

    // Verify P2-3: RLDS dataset_info.json includes cameras_included
    let info: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(std::path::Path::new(&rlds_out_path).join("dataset_info.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(info["cameras_included"], false);

    server.shutdown();
    let _ = std::fs::remove_dir_all(&export_dir);
}
