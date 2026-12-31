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
        let item = tokio::time::timeout(std::time::Duration::from_secs(3), ws.next())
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
    match recv_msg(&mut ws).await {
        ServerToClientMessage::ControlStateChange {
            new_state,
            reset_action_chunk,
            ..
        } => {
            assert_eq!(new_state, ControlState::HumanTakeover);
            assert!(reset_action_chunk);
        }
        other => panic!("expected HUMAN_TAKEOVER state change, got {other:?}"),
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
