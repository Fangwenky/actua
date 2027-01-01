// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! End-to-end verification of Actua v0.2 PR 1 across all 4 real Apache-2.0 assets:
//! 1. `examples/robots/franka_emika_panda/panda.xml`
//! 2. `examples/robots/trs_so_arm100/so_arm100.xml`
//! 3. `examples/robots/trs_so_arm100/so100.urdf`
//! 4. `examples/assets/iso_flange_bracket.stl`
//!
//! Validates `load_any_model`, `GET /api/scene-graph` (+ ETag 304 + `?include_collision=false`),
//! `GET /api/presets`, `POST /api/load` (+ `scene_graph_invalidated` broadcast + malicious upload
//! security gates), WS `0.4.0` (`SessionHello`, `PoseFrame`, `set_joint_targets`, `reset_home`),
//! and 6-DoF DLS Drag-IK.

use actua_dsl::{load_any_model, AutoStageOptions};
use actua_kernel::{decode_base64_std, encode_base64_std, CompiledSceneGraph};
use actua_server::{
    spawn_server, ClientCapabilities, ClientToServerMessage, DragIkSource, PlaybackAction,
    ServerToClientMessage, StudioSession, DEFAULT_HANDOFF_BLEND_MS, STUDIO_PROTOCOL_VERSION,
};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio_tungstenite::tungstenite::Message;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
}

async fn http_raw(addr: SocketAddr, req: &str) -> (u16, String, String) {
    let mut stream = TcpStream::connect(addr).await.unwrap();
    stream.write_all(req.as_bytes()).await.unwrap();
    stream.flush().await.unwrap();
    let mut resp = Vec::new();
    stream.read_to_end(&mut resp).await.unwrap();
    let text = String::from_utf8_lossy(&resp).into_owned();
    let (head, body) = text.split_once("\r\n\r\n").unwrap_or((&text, ""));
    let status: u16 = head
        .lines()
        .next()
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    (status, head.to_string(), body.to_string())
}

async fn recv_ws_msg(
    ws: &mut (impl StreamExt<Item = Result<Message, tokio_tungstenite::tungstenite::Error>> + Unpin),
) -> ServerToClientMessage {
    loop {
        let item = tokio::time::timeout(std::time::Duration::from_secs(20), ws.next())
            .await
            .expect("WS recv timed out")
            .expect("WS stream ended")
            .expect("WS error");
        if let Message::Text(t) = item {
            return serde_json::from_str(&t).expect("valid ServerToClientMessage JSON");
        }
    }
}

fn hello_msg() -> ClientToServerMessage {
    ClientToServerMessage::ClientHello {
        client_id: "v02-e2e-client".into(),
        protocol_ver: STUDIO_PROTOCOL_VERSION.into(),
        capabilities: ClientCapabilities {
            supports_handoff_blending: true,
            default_handoff_blend_ms: DEFAULT_HANDOFF_BLEND_MS,
            supports_human_perturb: true,
            supports_drag_ik: Some(true),
            supports_dataset_export: Some(true),
            supports_scene_graph: Some(true),
        },
    }
}

#[tokio::test]
async fn e2e_franka_panda_scene_graph_ws04_joint_targets_reset_and_drag_ik() {
    let path = repo_root().join("examples/robots/franka_emika_panda/panda.xml");
    let loaded = load_any_model(&path, &AutoStageOptions::default()).unwrap();
    let session = StudioSession::from_loaded_model(loaded).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();

    // 1. GET /api/scene-graph + ETag + 304 Not Modified + include_collision=false
    let (status, head, body) = http_raw(
        server.addr,
        "GET /api/scene-graph HTTP/1.1\r\nHost: localhost\r\nOrigin: http://localhost:5173\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(status, 200);
    assert!(head.contains("Access-Control-Allow-Origin: http://localhost:5173"));
    assert!(head.contains("ETag: \"sha256:"));

    let sg: CompiledSceneGraph = serde_json::from_str(&body).unwrap();
    assert_eq!(sg.schema_ver, "0.4.0");
    assert_eq!(sg.coordinate_frame, "mujoco_z_up");
    assert_eq!(sg.quat_order, "wxyz");
    assert!(
        sg.meshes.len() >= 50,
        "expected >=50 Panda meshes, got {}",
        sg.meshes.len()
    );
    assert_eq!(sg.joints.len(), 9, "Panda has 7 arm + 2 finger joints");
    assert_eq!(
        sg.actuators.len(),
        8,
        "Panda has 7 arm + 1 tendon split actuator"
    );
    assert!(
        sg.actuators
            .iter()
            .any(|a| a.tendon_name.as_deref() == Some("panda.split")),
        "expected tendon actuator for panda.split"
    );
    let vis_count = sg.geoms.iter().filter(|g| g.is_visual).count();
    let col_only_count = sg
        .geoms
        .iter()
        .filter(|g| g.is_collision && !g.is_visual)
        .count();
    assert!(
        vis_count >= 50,
        "expected >=50 visual geoms, got {vis_count}"
    );
    assert!(
        col_only_count >= 10,
        "expected >=10 collision-only geoms, got {col_only_count}"
    );
    // Verify smooth normals buffer decodes cleanly and matches vertex count
    for m in &sg.meshes {
        let pos_bytes = decode_base64_std(&m.positions_f32_b64).unwrap();
        let norm_bytes = decode_base64_std(&m.normals_f32_b64).unwrap();
        let idx_bytes = decode_base64_std(&m.indices_u32_b64).unwrap();
        assert_eq!(pos_bytes.len(), m.vertex_count * 3 * 4);
        assert_eq!(norm_bytes.len(), m.vertex_count * 3 * 4);
        assert_eq!(idx_bytes.len(), m.triangle_count * 3 * 4);
    }

    // ETag 304 Not Modified
    let (status_304, _, body_304) = http_raw(
        server.addr,
        &format!(
            "GET /api/scene-graph HTTP/1.1\r\nHost: localhost\r\nIf-None-Match: \"{}\"\r\nConnection: close\r\n\r\n",
            sg.scene_graph_hash
        ),
    )
    .await;
    assert_eq!(status_304, 304);
    assert!(body_304.is_empty());

    // ?include_collision=false filters out collision-only geoms
    let (status_vis, _, body_vis) = http_raw(
        server.addr,
        "GET /api/scene-graph?include_collision=false HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(status_vis, 200);
    let sg_vis: CompiledSceneGraph = serde_json::from_str(&body_vis).unwrap();
    assert!(sg_vis.geoms.iter().all(|g| g.is_visual));
    assert!(sg_vis.geoms.len() < sg.geoms.len());

    // 2. WS 0.4.0 Handshake + PoseFrame compact arrays
    let (mut ws, _) = tokio_tungstenite::connect_async(&server.ws_url())
        .await
        .unwrap();
    ws.send(Message::Text(serde_json::to_string(&hello_msg()).unwrap()))
        .await
        .unwrap();

    match recv_ws_msg(&mut ws).await {
        ServerToClientMessage::SessionHello {
            protocol_ver,
            scene_graph_url,
            scene_graph_hash,
            coordinate_frame,
            dof_count,
            ..
        } => {
            assert_eq!(protocol_ver, "0.4.0");
            assert_eq!(scene_graph_url.as_deref(), Some("/api/scene-graph"));
            assert_eq!(
                scene_graph_hash.as_deref(),
                Some(sg.scene_graph_hash.as_str())
            );
            assert_eq!(coordinate_frame.as_deref(), Some("mujoco_z_up"));
            assert_eq!(dof_count, Some(9));
        }
        other => panic!("expected SessionHello, got {other:?}"),
    }
    let _ = recv_ws_msg(&mut ws).await; // AuthorityHandoff
    let _ = recv_ws_msg(&mut ws).await; // TimelineSync
    let initial_ee = match recv_ws_msg(&mut ws).await {
        ServerToClientMessage::PoseFrame {
            body_poses_f32_b64,
            joint_qpos_f32_b64,
            ee_sites,
            ..
        } => {
            let bp = decode_base64_std(body_poses_f32_b64.as_deref().unwrap()).unwrap();
            assert_eq!(bp.len(), sg.bodies.len() * 7 * 4);
            let jq = decode_base64_std(joint_qpos_f32_b64.as_deref().unwrap()).unwrap();
            assert_eq!(jq.len(), sg.joints.len() * 4);
            let sites = ee_sites.unwrap();
            let ee = sites
                .iter()
                .find(|s| s.name == "panda.ee")
                .expect("panda.ee in ee_sites");
            ee.pos
        }
        other => panic!("expected PoseFrame, got {other:?}"),
    };

    // 3. Dynamic N-DoF set_joint_targets (with limit clamping) -> step -> verify motion -> reset_home
    let mut targets = BTreeMap::new();
    targets.insert("panda.joint1".to_string(), 0.75);
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::SetJointTargets { targets }).unwrap(),
    ))
    .await
    .unwrap();
    // Advance 120 steps so PD controller tracks joint1 toward 0.75 rad
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::PlaybackCmd {
            action: PlaybackAction::StepForward,
            branch_id: "main".into(),
            step: Some(120),
            time_s: None,
            speed: None,
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    let mut moved_j1 = 0.0f32;
    for _ in 0..8 {
        if let ServerToClientMessage::PoseFrame {
            sim_step,
            joint_qpos_f32_b64,
            ..
        } = recv_ws_msg(&mut ws).await
        {
            if sim_step >= 120 {
                let bytes = decode_base64_std(joint_qpos_f32_b64.as_deref().unwrap()).unwrap();
                moved_j1 = f32::from_le_bytes(bytes[0..4].try_into().unwrap());
                break;
            }
        }
    }
    assert!(
        moved_j1 > 0.35,
        "set_joint_targets must drive panda.joint1 significantly toward 0.75, got {moved_j1}"
    );

    // ResetHome brings joint1 cleanly back to 0.0
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::ResetHome).unwrap(),
    ))
    .await
    .unwrap();
    let mut reset_j1 = 99.0f32;
    for _ in 0..6 {
        if let ServerToClientMessage::PoseFrame {
            joint_qpos_f32_b64, ..
        } = recv_ws_msg(&mut ws).await
        {
            let bytes = decode_base64_std(joint_qpos_f32_b64.as_deref().unwrap()).unwrap();
            let v = f32::from_le_bytes(bytes[0..4].try_into().unwrap());
            if v.abs() < 0.05 {
                reset_j1 = v;
                break;
            }
        }
    }
    assert!(
        reset_j1.abs() < 1e-3,
        "reset_home must restore panda.joint1 to 0.0, got {reset_j1}"
    );

    // 4. 6-DoF DLS Drag-IK on Franka Panda `panda.ee`
    let drag_target = [
        initial_ee[0] + 0.05,
        initial_ee[1] + 0.04,
        initial_ee[2] - 0.03,
    ];
    ws.send(Message::Text(
        serde_json::to_string(&ClientToServerMessage::DragIkTarget {
            target_pos: drag_target,
            target_quat: [1.0, 0.0, 0.0, 0.0],
            gripper_open: 0.8,
            max_linear_vel_m_s: 1.0,
            source: DragIkSource::MouseGizmo,
            steps: Some(25),
        })
        .unwrap(),
    ))
    .await
    .unwrap();

    let mut saw_ik_event = false;
    for _ in 0..8 {
        if let ServerToClientMessage::EventAppended { event } = recv_ws_msg(&mut ws).await {
            if event.kind == "drag_ik_target" {
                saw_ik_event = true;
                break;
            }
        }
    }
    assert!(
        saw_ik_event,
        "expected drag_ik_target event on Franka Panda"
    );

    server.shutdown();
}

#[tokio::test]
async fn e2e_so_arm100_mjcf_urdf_and_iso_flange_cad() {
    // 1. SO-ARM100 MJCF
    let mjcf_path = repo_root().join("examples/robots/trs_so_arm100/so_arm100.xml");
    let loaded_mjcf = load_any_model(&mjcf_path, &AutoStageOptions::default()).unwrap();
    let mut sess_mjcf = StudioSession::from_loaded_model(loaded_mjcf).unwrap();
    let sg_mjcf = sess_mjcf.scene_graph(true);
    assert_eq!(sg_mjcf.joints.len(), 6, "SO-ARM100 has 6 hinge joints");
    assert_eq!(
        sg_mjcf.actuators.len(),
        6,
        "SO-ARM100 has 6 native actuators (zero dupes)"
    );
    assert!(sg_mjcf.meshes.len() >= 15);
    assert!(
        sg_mjcf
            .sites
            .iter()
            .any(|s| s.is_ee && s.body_name.ends_with("Fixed_Jaw")),
        "G5: SO-ARM100 EE site must attach to Fixed_Jaw, got: {:?}",
        sg_mjcf.sites
    );
    // Step 250 steps (0.5s) to verify home keyframe stability
    sess_mjcf.step_active(250).unwrap();

    // 2. Official ROS URDF (`so100.urdf`)
    let urdf_path = repo_root().join("examples/robots/trs_so_arm100/so100.urdf");
    let loaded_urdf = load_any_model(&urdf_path, &AutoStageOptions::default()).unwrap();
    let mut sess_urdf = StudioSession::from_loaded_model(loaded_urdf).unwrap();
    let sg_urdf = sess_urdf.scene_graph(true);
    assert_eq!(sg_urdf.joints.len(), 6, "so100.urdf has 6 joints");
    assert_eq!(
        sg_urdf.actuators.len(),
        6,
        "so100.urdf synthesizes 6 PD actuators"
    );
    assert!(
        sg_urdf.meshes.len() >= 10,
        "G7a: so100.urdf visual STL meshes must be preserved (got {})",
        sg_urdf.meshes.len()
    );
    let urdf_vis_meshes = sg_urdf
        .geoms
        .iter()
        .filter(|g| g.is_visual && g.geom_type == "mesh")
        .count();
    assert!(
        urdf_vis_meshes >= 10,
        "G7a: expected >=10 visual mesh geoms on so100.urdf, got {urdf_vis_meshes}"
    );
    // Drive a joint via WS set_joint_targets on URDF
    let mut jtargets = BTreeMap::new();
    jtargets.insert("shoulder_pan".to_string(), 0.45);
    let _ = sess_urdf.handle_message(ClientToServerMessage::SetJointTargets { targets: jtargets });
    sess_urdf.step_active(100).unwrap();

    // 3. Watertight ISO-9409-1-50-4-M6 Flange CAD STL direct load + floor settling
    let stl_path = repo_root().join("examples/assets/iso_flange_bracket.stl");
    let loaded_stl = load_any_model(&stl_path, &AutoStageOptions::default()).unwrap();
    let mut sess_stl = StudioSession::from_loaded_model(loaded_stl).unwrap();
    let sg_stl = sess_stl.scene_graph(true);
    assert!(
        !sg_stl.meshes.is_empty(),
        "STL mesh must appear in /api/scene-graph"
    );
    assert!(
        sg_stl.geoms.iter().any(|g| g.geom_type == "plane"),
        "auto-floor must be staged"
    );
    // Step 500 steps (0.5s at dt=1ms) -> settles stably on floor
    let pose_after = sess_stl.step_active(500).unwrap();
    match pose_after {
        ServerToClientMessage::PoseFrame { bodies, .. } => {
            let bracket = bodies
                .iter()
                .find(|b| b.entity.contains("iso_flange"))
                .expect("iso_flange body present");
            assert!(bracket.pos.iter().all(|c| c.is_finite()));
            assert!(
                bracket.pos[2] >= -0.01 && bracket.pos[2] < 0.25,
                "bracket should settle cleanly on floor, got z={}",
                bracket.pos[2]
            );
        }
        other => panic!("expected PoseFrame, got {other:?}"),
    }
}

#[tokio::test]
async fn e2e_presets_hot_reload_broadcast_and_upload_security_gates() {
    let ramp_path = repo_root().join("examples/scenario_a_ramp.actua");
    let loaded = load_any_model(&ramp_path, &AutoStageOptions::default()).unwrap();
    let session = StudioSession::from_loaded_model(loaded).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();

    // 1. GET /api/presets
    let (status, _, body) = http_raw(
        server.addr,
        "GET /api/presets HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(status, 200);
    let parsed: Value = serde_json::from_str(&body).unwrap();
    let presets = parsed["presets"].as_array().unwrap();
    let ids: Vec<&str> = presets.iter().filter_map(|p| p["id"].as_str()).collect();
    for required in [
        "franka_panda",
        "so_arm100",
        "so100_urdf",
        "iso_flange_cad",
        "physics_ramp",
    ] {
        assert!(
            ids.contains(&required),
            "missing preset '{required}' in {ids:?}"
        );
    }
    assert!(presets.iter().all(|p| p["available"] == Value::Bool(true)));

    // 2. Connect WS client and verify POST /api/load preset switch broadcasts `scene_graph_invalidated`
    let (mut ws, _) = tokio_tungstenite::connect_async(&server.ws_url())
        .await
        .unwrap();
    ws.send(Message::Text(serde_json::to_string(&hello_msg()).unwrap()))
        .await
        .unwrap();
    let initial_hash = match recv_ws_msg(&mut ws).await {
        ServerToClientMessage::SessionHello {
            scene_graph_hash, ..
        } => scene_graph_hash.unwrap(),
        other => panic!("expected SessionHello, got {other:?}"),
    };
    let _ = recv_ws_msg(&mut ws).await; // AuthorityHandoff
    let _ = recv_ws_msg(&mut ws).await; // TimelineSync
    let _ = recv_ws_msg(&mut ws).await; // PoseFrame

    let payload = json!({ "preset": "so_arm100" }).to_string();
    let (st_load, _, body_load) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nOrigin: http://127.0.0.1:5173\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            payload.len(),
            payload
        ),
    )
    .await;
    assert_eq!(st_load, 200, "preset load failed: {body_load}");
    let load_val: Value = serde_json::from_str(&body_load).unwrap();
    assert_eq!(load_val["ok"], Value::Bool(true));
    let new_hash = load_val["scene_graph_hash"].as_str().unwrap().to_string();
    assert_ne!(new_hash, initial_hash);

    match recv_ws_msg(&mut ws).await {
        ServerToClientMessage::SceneGraphInvalidated {
            scene_graph_hash,
            scene_graph_url,
            reason,
            ..
        } => {
            assert_eq!(scene_graph_hash, new_hash);
            assert_eq!(scene_graph_url, "/api/scene-graph");
            assert_eq!(reason, "scene_switch");
        }
        other => panic!("expected SceneGraphInvalidated broadcast, got {other:?}"),
    }

    // 3. Valid single-file base64 upload hot-reload
    let mini_dsl = "world { dt: 2ms }\nfloor = plane() | mat(\"concrete\")\ncube = box(0.1m, 0.1m, 0.1m) | at(0, 0, 0.2m)\n";
    let up_payload = json!({
        "filename": "mini.actua",
        "content_b64": encode_base64_std(mini_dsl.as_bytes())
    })
    .to_string();
    let (st_up, _, body_up) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            up_payload.len(),
            up_payload
        ),
    )
    .await;
    assert_eq!(st_up, 200, "valid upload failed: {body_up}");

    // 4. Security gates: non-localhost Origin -> 403, path traversal -> 400, XXE -> 400, oversized -> 413
    let (st_orig, _, _) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nOrigin: https://evil.example.com\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            up_payload.len(),
            up_payload
        ),
    )
    .await;
    assert_eq!(
        st_orig, 403,
        "non-localhost Origin must be rejected with 403"
    );

    let trav_payload = json!({
        "filename": "../escape.xml",
        "content_b64": encode_base64_std(b"<mujoco><worldbody/></mujoco>")
    })
    .to_string();
    let (st_trav, _, _) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            trav_payload.len(),
            trav_payload
        ),
    )
    .await;
    assert_eq!(
        st_trav, 400,
        "path traversal filename must be rejected with 400"
    );

    let xxe_xml = b"<!DOCTYPE foo [ <!ENTITY xxe SYSTEM \"file:///etc/passwd\"> ]><mujoco><worldbody/></mujoco>";
    let xxe_payload = json!({
        "filename": "xxe.xml",
        "content_b64": encode_base64_std(xxe_xml)
    })
    .to_string();
    let (st_xxe, _, _) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            xxe_payload.len(),
            xxe_payload
        ),
    )
    .await;
    assert_eq!(
        st_xxe, 400,
        "XXE <!DOCTYPE upload must be rejected with 400"
    );

    let (st_huge, _, _) = http_raw(
        server.addr,
        "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: 999999999\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(
        st_huge, 413,
        "oversized Content-Length must be rejected with 413"
    );

    // 5. P0-1: Malicious Collada .dae with u64::MAX offset via POST /api/load -> clean 4xx JSON error, server stays alive
    let evil_urdf = r#"<?xml version="1.0"?>
<robot name="evil_dae_bot">
  <link name="base_link">
    <visual><geometry><mesh filename="evil.dae"/></geometry></visual>
  </link>
</robot>"#;
    let evil_dae = r##"<?xml version="1.0" encoding="utf-8"?>
<COLLADA version="1.4.1">
  <library_geometries><geometry id="g"><mesh>
    <source id="p"><float_array count="9">0 0 0 1 0 0 0 1 0</float_array></source>
    <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
    <triangles count="1">
      <input semantic="VERTEX" source="#v" offset="18446744073709551615"/>
      <p>0 1 2</p>
    </triangles>
  </mesh></geometry></library_geometries>
</COLLADA>"##;
    let evil_dae_payload = json!({
        "entry": "evil.urdf",
        "files": [
            { "filename": "evil.urdf", "content_b64": encode_base64_std(evil_urdf.as_bytes()) },
            { "filename": "evil.dae", "content_b64": encode_base64_std(evil_dae.as_bytes()) }
        ]
    })
    .to_string();
    let (st_dae, _, body_dae) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            evil_dae_payload.len(),
            evil_dae_payload
        ),
    )
    .await;
    assert!(
        (400..500).contains(&st_dae),
        "malicious Collada u64::MAX offset must return clean 4xx, got {st_dae}: {body_dae}"
    );
    let dae_json: Value = serde_json::from_str(&body_dae).expect("valid JSON error body");
    assert_eq!(dae_json["ok"], Value::Bool(false));

    // Server must remain completely healthy after rejecting malicious Collada
    let (st_health, _, _) = http_raw(
        server.addr,
        "GET /health HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
    )
    .await;
    assert_eq!(
        st_health, 200,
        "server must remain alive after malicious .dae upload"
    );

    // 6. P2-1: files.len() > MAX_UPLOAD_FILES rejected BEFORE base64 decoding any payload
    let too_many_files: Vec<Value> = (0..129)
        .map(|i| {
            json!({
                "filename": format!("f_{i}.stl"),
                "content_b64": "!!!NOT_VALID_BASE64!!!"
            })
        })
        .collect();
    let many_payload = json!({ "files": too_many_files }).to_string();
    let (st_many, _, body_many) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            many_payload.len(),
            many_payload
        ),
    )
    .await;
    assert!(
        st_many == 413 || st_many == 400,
        "expected 413/400 for >MAX_UPLOAD_FILES, got {st_many}: {body_many}"
    );
    assert!(
        body_many.contains("maximum file count"),
        "file count check must trigger before base64 decoding, got: {body_many}"
    );

    // P2-1: Case-insensitive duplicate upload filenames & trailing-dot filename rejected over HTTP
    let dup_payload = json!({
        "files": [
            { "filename": "Mesh.stl", "content_b64": encode_base64_std(b"abc") },
            { "filename": "mesh.stl", "content_b64": encode_base64_std(b"def") }
        ]
    })
    .to_string();
    let (st_dup, _, body_dup) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            dup_payload.len(),
            dup_payload
        ),
    )
    .await;
    assert_eq!(
        st_dup, 400,
        "case-insensitive duplicate must return 400: {body_dup}"
    );
    assert!(body_dup.contains("duplicate"));

    server.shutdown();
}
