// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-bridge`: High-frequency Policy Bridge (`ACTB` v1 over UDS, TCP, Binary WebSocket),
//! HTTP/1.1 VLA Action-Chunk Adapter, and Deterministic Detached Rollout Replay.

pub mod protocol;
pub mod rollout;
pub mod server;
pub mod vla;

pub use protocol::{
    decode_action_cmd, encode_action_cmd, encode_obs_frame_into, pack_header, read_frame_into,
    unpack_header, write_frame, ActionCmdPayload, ClockMode, ControlStateCode, CtrlEventPayload,
    DepthWireFormat, FrameHeader, HelloAckPayload, HelloPayload, ProtocolError, ResetAckPayload,
    ResetReqPayload, ACTB_HEADER_SIZE, ACTB_MAGIC, ACTB_VERSION, MSG_ACTION_CMD, MSG_CTRL_EVENT,
    MSG_HELLO, MSG_HELLO_ACK, MSG_OBS_FRAME, MSG_RESET_ACK, MSG_RESET_REQ,
};
pub use rollout::{
    compute_trajectory_sha256, load_rollout_log, record_rollout, replay_rollout_detached,
    save_rollout_log, DetachedReplayOutput, RobotActuatorMap, RolloutError, RolloutEvent,
    RolloutLog, StepDigest,
};
pub use server::{
    spawn_tcp_bridge, spawn_uds_bridge, spawn_ws_bridge, BridgeArbiterCommand, BridgeArbiterHandle,
    BridgeConfig, BridgeStats, RunningBridgeServer,
};
pub use vla::{
    ActionChunkQueue, VlaActionChunk, VlaError, VlaHealth, VlaHttpClient, VlaObservationRequest,
    MAX_VLA_RESPONSE_BYTES,
};

#[cfg(test)]
mod tests {
    use super::*;
    use actua_dsl::{compile_dsl, CompileOptions};
    use futures_util::{SinkExt, StreamExt};
    use std::io::{BufRead, BufReader, Read, Write};
    use std::net::{TcpListener, TcpStream};
    use std::path::PathBuf;
    use std::thread;
    use std::time::Instant;

    fn load_scenario_c() -> (String, actua_kernel::SceneSpec) {
        let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let sc_path = repo_root.join("examples").join("scenario_c_grasp.actua");
        let src = std::fs::read_to_string(&sc_path).expect("read scenario_c_grasp.actua");
        let base_dir = sc_path.parent().unwrap().to_path_buf();
        let opts = CompileOptions {
            base_dir: Some(base_dir.clone()),
            cache_dir: Some(std::env::temp_dir().join("actua-bridge-test-cache")),
            sandbox_roots: vec![std::fs::canonicalize(&base_dir).unwrap()],
            load_meshes: true,
            ..Default::default()
        };
        let scene = compile_dsl(&src, &opts).expect("compile Scenario C");
        (src, scene)
    }

    #[test]
    fn actb_v1_header_and_action_cmd_roundtrip() {
        let hdr = pack_header(MSG_OBS_FRAME, 0x0003, 1024);
        assert_eq!(&hdr[0..4], b"ACTB");
        assert_eq!(hdr[4], 1);
        assert_eq!(hdr[5], MSG_OBS_FRAME);
        let parsed = unpack_header(&hdr).unwrap();
        assert_eq!(parsed.msg_type, MSG_OBS_FRAME);
        assert_eq!(parsed.flags, 3);
        assert_eq!(parsed.payload_len, 1024);

        let cmd = ActionCmdPayload {
            seq_id: 42,
            target_step: 420,
            mode: 1,
            chunk_len: 2,
            dof: 7,
            actions: vec![vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0], vec![0.0; 7]],
            grippers: vec![0.8, 0.2],
        };
        let encoded = encode_action_cmd(&cmd);
        let decoded = decode_action_cmd(&encoded).unwrap();
        assert_eq!(decoded, cmd);
    }

    #[test]
    fn tcp_bridge_proprio_and_dual_rgbd_lockstep_and_reset() {
        let (src, scene) = load_scenario_c();
        let mut cfg = BridgeConfig::from_scene(src, scene);
        cfg.clock_mode = ClockMode::Lockstep;
        let mut srv = spawn_tcp_bridge("127.0.0.1:0", cfg).expect("spawn TCP bridge");

        let mut sock = TcpStream::connect(&srv.endpoint).expect("connect TCP bridge");
        sock.set_nodelay(true).unwrap();

        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "rust-test".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec!["cam_wrist".into(), "cam_front".into()],
            clock_mode: "lockstep".into(),
            supports_chunking: true,
            depth_format: Some("Depth16".into()),
        })
        .unwrap();
        write_frame(&mut sock, MSG_HELLO, 0, &hello).unwrap();

        let mut rx = Vec::new();
        let ack_hdr = read_frame_into(&mut sock, &mut rx).unwrap();
        assert_eq!(ack_hdr.msg_type, MSG_HELLO_ACK);
        let ack: HelloAckPayload = serde_json::from_slice(&rx).unwrap();
        assert_eq!(ack.dof_names.len(), 7);
        assert_eq!(ack.cameras.len(), 2);

        // Run 3 dual-camera RGB-D steps
        for step in 0..3u64 {
            let obs_hdr = read_frame_into(&mut sock, &mut rx).unwrap();
            assert_eq!(obs_hdr.msg_type, MSG_OBS_FRAME);
            let cam_count = u16::from_le_bytes(rx[22..24].try_into().unwrap());
            assert_eq!(cam_count, 2);
            // 24 meta + 29*8 proprio + 2 * (16 + 224*224*3 + 224*224*2)
            assert_eq!(rx.len(), 24 + 232 + 2 * (16 + 224 * 224 * 5));

            let cmd = encode_action_cmd(&ActionCmdPayload {
                seq_id: step,
                target_step: step * 10,
                mode: 1,
                chunk_len: 1,
                dof: 7,
                actions: vec![vec![0.0, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0]],
                grippers: vec![1.0],
            });
            write_frame(&mut sock, MSG_ACTION_CMD, 0, &cmd).unwrap();
        }

        // Test deterministic RESET_REQ -> RESET_ACK
        let _ = read_frame_into(&mut sock, &mut rx).unwrap();
        write_frame(&mut sock, MSG_RESET_REQ, 0, br#"{"seed":2026}"#).unwrap();
        let rack_hdr = read_frame_into(&mut sock, &mut rx).unwrap();
        assert_eq!(rack_hdr.msg_type, MSG_RESET_ACK);
        let rack: ResetAckPayload = serde_json::from_slice(&rx).unwrap();
        assert!(rack.ok);
        assert_eq!(rack.sim_step, 0);

        let _ = read_frame_into(&mut sock, &mut rx).unwrap();
        write_frame(
            &mut sock,
            MSG_CTRL_EVENT,
            0,
            br#"{"event_kind":"disconnect"}"#,
        )
        .unwrap();
        drop(sock);
        srv.stop();
    }

    #[cfg(unix)]
    #[test]
    fn uds_bridge_paced_and_lockstep_roundtrip() {
        let (src, scene) = load_scenario_c();
        let sock_path =
            std::env::temp_dir().join(format!("actua_bridge_test_{}.sock", std::process::id()));
        let mut cfg = BridgeConfig::from_scene(src, scene);
        cfg.clock_mode = ClockMode::Paced;
        cfg.target_hz = 250.0;
        let mut srv = spawn_uds_bridge(&sock_path, cfg).expect("spawn UDS bridge");

        let mut sock = std::os::unix::net::UnixStream::connect(&sock_path).expect("connect UDS");
        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "uds-paced-test".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec![],
            clock_mode: "paced".into(),
            supports_chunking: true,
            depth_format: None,
        })
        .unwrap();
        write_frame(&mut sock, MSG_HELLO, 0, &hello).unwrap();
        let mut rx = Vec::new();
        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_HELLO_ACK
        );

        let t0 = Instant::now();
        for step in 0..5u64 {
            assert_eq!(
                read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
                MSG_OBS_FRAME
            );
            let cmd = encode_action_cmd(&ActionCmdPayload {
                seq_id: step,
                target_step: step * 10,
                mode: 1,
                chunk_len: 1,
                dof: 7,
                actions: vec![vec![0.0, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0]],
                grippers: vec![1.0],
            });
            write_frame(&mut sock, MSG_ACTION_CMD, 0, &cmd).unwrap();
        }
        // Paced at 250Hz -> 5 steps should take >= ~15ms
        assert!(t0.elapsed().as_millis() >= 12);
        let _ = read_frame_into(&mut sock, &mut rx).unwrap();
        write_frame(
            &mut sock,
            MSG_CTRL_EVENT,
            0,
            br#"{"event_kind":"disconnect"}"#,
        )
        .unwrap();
        drop(sock);
        srv.stop();
    }

    #[tokio::test]
    async fn binary_ws_bridge_roundtrip() {
        let (src, scene) = load_scenario_c();
        let cfg = BridgeConfig::from_scene(src, scene);
        let (addr, shutdown_tx) = spawn_ws_bridge("127.0.0.1:0", cfg).await.unwrap();
        let url = format!("ws://{addr}");
        let (mut ws, _) = tokio_tungstenite::connect_async(&url).await.unwrap();

        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "ws-bin-test".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec![],
            clock_mode: "lockstep".into(),
            supports_chunking: true,
            depth_format: None,
        })
        .unwrap();
        let mut framed = Vec::with_capacity(ACTB_HEADER_SIZE + hello.len());
        framed.extend_from_slice(&pack_header(MSG_HELLO, 0, hello.len() as u32));
        framed.extend_from_slice(&hello);
        ws.send(tokio_tungstenite::tungstenite::Message::Binary(framed))
            .await
            .unwrap();

        let ack_msg = ws.next().await.unwrap().unwrap();
        let tokio_tungstenite::tungstenite::Message::Binary(ack_bytes) = ack_msg else {
            panic!("expected binary HELLO_ACK");
        };
        assert_eq!(
            unpack_header(ack_bytes[..ACTB_HEADER_SIZE].try_into().unwrap())
                .unwrap()
                .msg_type,
            MSG_HELLO_ACK
        );

        let obs_msg = ws.next().await.unwrap().unwrap();
        let tokio_tungstenite::tungstenite::Message::Binary(obs_bytes) = obs_msg else {
            panic!("expected binary OBS_FRAME");
        };
        assert_eq!(
            unpack_header(obs_bytes[..ACTB_HEADER_SIZE].try_into().unwrap())
                .unwrap()
                .msg_type,
            MSG_OBS_FRAME
        );

        let _ = shutdown_tx.send(true);
    }

    #[test]
    fn vla_http_client_and_detached_bit_exact_rollout_replay() {
        // Spin up a tiny deterministic mock VLA HTTP/1.1 server matching mock_vla_server.py
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop_bg = std::sync::Arc::clone(&stop);
        let srv_thread = thread::spawn(move || {
            listener.set_nonblocking(true).unwrap();
            let mut resets = 0u64;
            let mut served = 0u64;
            while !stop_bg.load(std::sync::atomic::Ordering::SeqCst) {
                match listener.accept() {
                    Ok((mut stream, _)) => {
                        let _ = stream.set_nonblocking(false);
                        let mut reader = BufReader::new(stream.try_clone().unwrap());
                        let mut req_line = String::new();
                        if reader.read_line(&mut req_line).unwrap_or(0) == 0 {
                            continue;
                        }
                        let mut content_len = 0usize;
                        loop {
                            let mut line = String::new();
                            let n = reader.read_line(&mut line).unwrap_or(0);
                            if n == 0 || line == "\r\n" || line == "\n" {
                                break;
                            }
                            if let Some((k, v)) = line.split_once(':') {
                                if k.eq_ignore_ascii_case("content-length") {
                                    content_len = v.trim().parse().unwrap_or(0);
                                }
                            }
                        }
                        let mut body = vec![0u8; content_len];
                        if content_len > 0 {
                            let _ = reader.read_exact(&mut body);
                        }
                        let resp_body = if req_line.starts_with("GET /health") {
                            serde_json::json!({
                                "status": "ok",
                                "service": "test-mock-vla",
                                "protocol_version": 1,
                                "chunk_size": 8,
                                "dof": 6,
                                "requests_served": served,
                                "reset_count": resets,
                            })
                            .to_string()
                        } else if req_line.starts_with("POST /reset") {
                            resets += 1;
                            serde_json::json!({
                                "status": "reset",
                                "reset_acknowledged": true,
                                "reset_count": resets,
                            })
                            .to_string()
                        } else {
                            served += 1;
                            let v: serde_json::Value =
                                serde_json::from_slice(&body).unwrap_or_default();
                            let step = v["step"].as_u64().unwrap_or(0);
                            let cs = v["chunk_size"].as_u64().unwrap_or(8) as usize;
                            let reset_req = v["reset_action_chunk"].as_bool().unwrap_or(false);
                            let actions: Vec<Vec<f64>> = (0..cs)
                                .map(|h| {
                                    let t = (step + h as u64) as f64 * 0.01;
                                    vec![0.05 * t.sin(), 0.45, 1.25, 1.44, 0.0, 0.0]
                                })
                                .collect();
                            let grippers = vec![1.0; cs];
                            serde_json::json!({
                                "chunk_id": format!("chk_{step:04}"),
                                "step": step,
                                "chunk_size": cs,
                                "dof": 6,
                                "control_mode": "joint_pos",
                                "control_state": v["control_state"].as_str().unwrap_or("POLICY_AUTONOMOUS"),
                                "reset_acknowledged": reset_req,
                                "phase": "reach",
                                "phases": vec!["reach"; cs],
                                "actions": actions,
                                "gripper": grippers,
                                "simulated_latency_ms": 0.0,
                            })
                            .to_string()
                        };
                        let resp = format!(
                            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                            resp_body.len(),
                            resp_body
                        );
                        let _ = stream.write_all(resp.as_bytes());
                    }
                    Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(std::time::Duration::from_millis(2));
                    }
                    Err(_) => break,
                }
            }
        });

        let url = format!("http://{addr}");
        let client = VlaHttpClient::new(&url, 3000).unwrap();
        let health = client.health().unwrap();
        assert_eq!(health.status, "ok");

        // Record 80-step rollout with human perturbation + takeover + handoff reset_action_chunk=true
        let (src, scene) = load_scenario_c();
        let recorded = record_rollout(&src, &scene, Some(&url), 80, 2026, 8, true).unwrap();
        assert!(recorded.vla_calls >= 5);
        assert_eq!(recorded.reset_action_chunk_events, 1);

        // Shut down VLA server completely (proves detached replay uses zero network!)
        stop.store(true, std::sync::atomic::Ordering::SeqCst);
        let _ = TcpStream::connect(addr);
        srv_thread.join().unwrap();
        assert!(client.health().is_err(), "VLA server must be stopped");

        // Detached offline replay + re-render cam_wrist
        let replayed = replay_rollout_detached(&src, &scene, &recorded, Some("cam_wrist")).unwrap();
        assert_eq!(replayed.step_digests, recorded.step_digests);
        assert_eq!(replayed.trajectory_sha256, recorded.trajectory_sha256);
        let frame = replayed.rendered_frame.expect("cam_wrist re-rendered");
        assert_eq!(frame.width, 224);
        assert_eq!(frame.height, 224);

        // Negative 1-ULP tamper test: flipping 1 ULP in a single action must change trajectory SHA
        let mut tampered = recorded.clone();
        let orig = tampered.events[20].q_target[0];
        tampered.events[20].q_target[0] = f64::from_bits(orig.to_bits() + 1);
        let tampered_rep = replay_rollout_detached(&src, &scene, &tampered, None).unwrap();
        assert_ne!(tampered_rep.trajectory_sha256, recorded.trajectory_sha256);
    }

    #[cfg(not(unix))]
    #[test]
    fn uds_bridge_returns_clear_unsupported_error_on_windows() {
        let (src, scene) = load_scenario_c();
        let cfg = BridgeConfig::from_scene(src, scene);
        let err = spawn_uds_bridge("actua_test.sock", cfg)
            .err()
            .expect("UDS bridge must return Unsupported error on Windows");
        assert_eq!(err.kind(), std::io::ErrorKind::Unsupported);
        assert!(
            err.to_string().contains("--tcp"),
            "expected actionable TCP guidance in error, got: {err}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn p1_2_uds_refuses_non_socket_and_symlink_and_sets_0600_perms() {
        use std::os::unix::fs::PermissionsExt;

        let (src, scene) = load_scenario_c();
        let tmp = std::env::temp_dir().join(format!("actua_p1_2_uds_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        // 1. Existing regular file MUST NOT be deleted and MUST fail with Err
        let reg_file = tmp.join("precious.txt");
        std::fs::write(&reg_file, b"do-not-delete").unwrap();
        let err_reg = spawn_uds_bridge(
            &reg_file,
            BridgeConfig::from_scene(src.clone(), scene.clone()),
        );
        assert!(
            err_reg.is_err(),
            "spawn_uds_bridge must refuse regular file"
        );
        assert_eq!(
            std::fs::read(&reg_file).unwrap(),
            b"do-not-delete",
            "regular file must remain untouched"
        );

        // 2. Existing symlink MUST NOT be followed or deleted and MUST fail with Err
        let sym_path = tmp.join("link.sock");
        std::os::unix::fs::symlink(&reg_file, &sym_path).unwrap();
        let err_sym = spawn_uds_bridge(
            &sym_path,
            BridgeConfig::from_scene(src.clone(), scene.clone()),
        );
        assert!(err_sym.is_err(), "spawn_uds_bridge must refuse symlink");
        assert!(
            std::fs::symlink_metadata(&sym_path).is_ok(),
            "symlink must remain untouched"
        );
        assert_eq!(
            std::fs::read(&reg_file).unwrap(),
            b"do-not-delete",
            "symlink target must remain untouched"
        );

        // 3. Fresh UDS bind succeeds with exact 0o600 permissions
        let sock_path = tmp.join("secure.sock");
        let mut srv = spawn_uds_bridge(&sock_path, BridgeConfig::from_scene(src, scene))
            .expect("bind secure UDS");
        let mode = std::fs::symlink_metadata(&sock_path)
            .unwrap()
            .permissions()
            .mode()
            & 0o777;
        assert_eq!(
            mode, 0o600,
            "UDS socket must have 0o600 permissions, got {:o}",
            mode
        );
        srv.stop();
        assert!(!sock_path.exists(), "stop() should clean up Unix socket");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[tokio::test]
    async fn p1_2_ws_origin_check_payload_len_validation_and_ctrl_event() {
        use tokio_tungstenite::tungstenite::client::IntoClientRequest;
        use tokio_tungstenite::tungstenite::http::HeaderValue;
        use tokio_tungstenite::tungstenite::Error as WsError;
        use tokio_tungstenite::tungstenite::Message as WsMessage;

        let (src, scene) = load_scenario_c();
        let cfg = BridgeConfig::from_scene(src, scene);
        let (addr, shutdown_tx) = spawn_ws_bridge("127.0.0.1:0", cfg).await.unwrap();
        let url = format!("ws://{addr}");

        // 1. Cross-site Origin MUST be rejected with HTTP 403 Forbidden
        let mut evil_req = url.as_str().into_client_request().unwrap();
        evil_req
            .headers_mut()
            .insert("Origin", HeaderValue::from_static("https://evil.example"));
        let evil_res = tokio_tungstenite::connect_async(evil_req).await;
        match evil_res {
            Err(WsError::Http(resp)) => assert_eq!(resp.status().as_u16(), 403),
            other => panic!("expected HTTP 403 for cross-site Origin, got {:?}", other),
        }

        // 2. Localhost Origin is allowed; mismatched payload_len closes cleanly
        let mut local_req = url.as_str().into_client_request().unwrap();
        local_req
            .headers_mut()
            .insert("Origin", HeaderValue::from_static("http://localhost:5173"));
        let (mut ws_bad, _) = tokio_tungstenite::connect_async(local_req).await.unwrap();
        // Header claims 100 bytes, actual payload is 2 bytes -> server must reject & close
        let mut bad_frame = Vec::new();
        bad_frame.extend_from_slice(&pack_header(MSG_HELLO, 0, 100));
        bad_frame.extend_from_slice(b"{}");
        ws_bad.send(WsMessage::Binary(bad_frame)).await.unwrap();
        let bad_resp = ws_bad.next().await;
        assert!(
            matches!(
                bad_resp,
                None | Some(Ok(WsMessage::Close(_))) | Some(Err(_))
            ),
            "mismatched payload_len must close connection, got {:?}",
            bad_resp
        );

        // 3. Native client (no Origin) handles MSG_CTRL_EVENT(reset_action_chunk=true) WITHOUT disconnecting
        let (mut ws, _) = tokio_tungstenite::connect_async(&url).await.unwrap();
        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "ws-ctrl-test".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec![],
            clock_mode: "lockstep".into(),
            supports_chunking: true,
            depth_format: None,
        })
        .unwrap();
        let mut hello_frame = Vec::with_capacity(ACTB_HEADER_SIZE + hello.len());
        hello_frame.extend_from_slice(&pack_header(MSG_HELLO, 0, hello.len() as u32));
        hello_frame.extend_from_slice(&hello);
        ws.send(WsMessage::Binary(hello_frame)).await.unwrap();
        let _ = ws.next().await.unwrap().unwrap(); // HELLO_ACK
        let _ = ws.next().await.unwrap().unwrap(); // OBS_FRAME #0

        let ctrl = br#"{"event_kind":"human_handoff","reset_action_chunk":true,"sim_step":0}"#;
        let mut ctrl_frame = Vec::with_capacity(ACTB_HEADER_SIZE + ctrl.len());
        ctrl_frame.extend_from_slice(&pack_header(MSG_CTRL_EVENT, 0, ctrl.len() as u32));
        ctrl_frame.extend_from_slice(ctrl);
        ws.send(WsMessage::Binary(ctrl_frame)).await.unwrap();

        // Server must stay connected and send the next OBS_FRAME
        let next_obs = ws
            .next()
            .await
            .expect("WS must remain open after CTRL_EVENT")
            .unwrap();
        let WsMessage::Binary(obs_bytes) = next_obs else {
            panic!("expected binary OBS_FRAME after CTRL_EVENT");
        };
        assert_eq!(
            unpack_header(obs_bytes[..ACTB_HEADER_SIZE].try_into().unwrap())
                .unwrap()
                .msg_type,
            MSG_OBS_FRAME
        );

        let _ = shutdown_tx.send(true);
    }

    #[test]
    fn p1_3_vla_http_rejects_oversized_content_length_chunked_and_eof_bodies() {
        // Spawn a one-shot HTTP test server helper for each oversized response mode
        let spawn_raw_http = |raw_response: Vec<u8>| -> String {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            thread::spawn(move || {
                if let Ok((mut stream, _)) = listener.accept() {
                    let mut buf = [0u8; 512];
                    let _ = stream.read(&mut buf);
                    let _ = stream.write_all(&raw_response);
                    let _ = stream.flush();
                }
            });
            format!("http://{addr}")
        };

        // 1. Oversized Content-Length (> MAX_VLA_RESPONSE_BYTES = 16 MiB) rejected immediately without allocating
        let huge_cl = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            MAX_VLA_RESPONSE_BYTES + 1
        );
        let url1 = spawn_raw_http(huge_cl.into_bytes());
        let err1 = VlaHttpClient::new(&url1, 2000).unwrap().health();
        assert!(err1.is_err(), "oversized Content-Length must be rejected");
        assert!(
            err1.unwrap_err().to_string().contains("exceeds max"),
            "error should cite max response size"
        );

        // 2. Oversized chunked transfer-encoding rejected before allocating
        let chunk_hex = format!("{:x}", MAX_VLA_RESPONSE_BYTES + 16);
        let huge_chunked = format!(
            "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n{chunk_hex}\r\n"
        );
        let url2 = spawn_raw_http(huge_chunked.into_bytes());
        let err2 = VlaHttpClient::new(&url2, 2000).unwrap().health();
        assert!(err2.is_err(), "oversized chunked body must be rejected");
        assert!(err2.unwrap_err().to_string().contains("exceeds max"));

        // 3. Oversized EOF-terminated response (no Content-Length) rejected by Read::take cap
        let mut eof_resp = b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n".to_vec();
        eof_resp.extend(std::iter::repeat_n(b'A', 2048));
        let url3 = spawn_raw_http(eof_resp);
        let err3 = VlaHttpClient::new(&url3, 2000)
            .unwrap()
            .with_max_response_bytes(1024)
            .health();
        assert!(err3.is_err(), "oversized EOF body must be rejected");
        assert!(err3.unwrap_err().to_string().contains("exceeds max"));
    }

    #[test]
    fn p1_4_multi_step_action_chunk_executes_all_steps_and_clears_on_reset() {
        let (src, scene) = load_scenario_c();
        let tmp = std::env::temp_dir().join(format!("actua_p1_4_chunk_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let log_path = tmp.join("chunk_rollout.json");

        let mut cfg = BridgeConfig::from_scene(src, scene);
        cfg.clock_mode = ClockMode::Lockstep;
        cfg.record_log_path = Some(log_path.clone());
        let mut srv = spawn_tcp_bridge("127.0.0.1:0", cfg).expect("spawn TCP bridge");

        let mut sock = TcpStream::connect(&srv.endpoint).unwrap();
        sock.set_nodelay(true).unwrap();
        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "chunk-test".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec![],
            clock_mode: "lockstep".into(),
            supports_chunking: true,
            depth_format: None,
        })
        .unwrap();
        write_frame(&mut sock, MSG_HELLO, 0, &hello).unwrap();
        let mut rx = Vec::new();
        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_HELLO_ACK
        );

        // Step 0: send a 3-step Action Chunk [a0, a1, a2]
        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        let a0 = vec![0.11, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0];
        let a1 = vec![0.22, 0.46, 1.24, 1.43, 0.0, 0.0, 0.0];
        let a2 = vec![0.33, 0.47, 1.23, 1.42, 0.0, 0.0, 0.0];
        let chunk_cmd = encode_action_cmd(&ActionCmdPayload {
            seq_id: 1,
            target_step: 0,
            mode: 1,
            chunk_len: 3,
            dof: 7,
            actions: vec![a0.clone(), a1.clone(), a2.clone()],
            grippers: vec![1.0, 0.5, 0.0],
        });
        write_frame(&mut sock, MSG_ACTION_CMD, 0, &chunk_cmd).unwrap();

        // Steps 1 and 2: send chunk_len=0 continue ticks to pop queued a1 and a2 in exact order
        for seq in 2..=3u64 {
            assert_eq!(
                read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
                MSG_OBS_FRAME
            );
            let tick = encode_action_cmd(&ActionCmdPayload {
                seq_id: seq,
                target_step: seq * 10,
                mode: 1,
                chunk_len: 0,
                dof: 0,
                actions: vec![],
                grippers: vec![],
            });
            write_frame(&mut sock, MSG_ACTION_CMD, 0, &tick).unwrap();
        }

        // Now enqueue a 3-step chunk [b0, b1, b2], then immediately send reset_action_chunk=true
        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        let b0 = vec![0.44, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0];
        let b1 = vec![0.99, 0.99, 0.99, 0.99, 0.0, 0.0, 0.0]; // MUST NOT execute after reset!
        let b2 = vec![-0.99, -0.99, -0.99, -0.99, 0.0, 0.0, 0.0];
        let chunk2 = encode_action_cmd(&ActionCmdPayload {
            seq_id: 4,
            target_step: 30,
            mode: 1,
            chunk_len: 3,
            dof: 7,
            actions: vec![b0.clone(), b1.clone(), b2],
            grippers: vec![0.25, 0.9, 0.9],
        });
        write_frame(&mut sock, MSG_ACTION_CMD, 0, &chunk2).unwrap();

        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        write_frame(
            &mut sock,
            MSG_CTRL_EVENT,
            0,
            br#"{"event_kind":"human_handoff","reset_action_chunk":true,"sim_step":40}"#,
        )
        .unwrap();

        // Next continue tick MUST hold b0 (not apply flushed b1 = 0.99!)
        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        let post_reset_tick = encode_action_cmd(&ActionCmdPayload {
            seq_id: 5,
            target_step: 40,
            mode: 1,
            chunk_len: 0,
            dof: 0,
            actions: vec![],
            grippers: vec![],
        });
        write_frame(&mut sock, MSG_ACTION_CMD, 0, &post_reset_tick).unwrap();

        assert_eq!(
            read_frame_into(&mut sock, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        write_frame(
            &mut sock,
            MSG_CTRL_EVENT,
            0,
            br#"{"event_kind":"disconnect"}"#,
        )
        .unwrap();
        drop(sock);
        srv.stop();

        let log = load_rollout_log(&log_path).expect("load recorded rollout log");
        assert_eq!(log.events.len(), 5);
        assert_eq!(log.events[0].q_target, a0);
        assert_eq!(log.events[0].gripper_target, 1.0);
        assert_eq!(log.events[1].q_target, a1);
        assert_eq!(log.events[1].gripper_target, 0.5);
        assert_eq!(log.events[2].q_target, a2);
        assert_eq!(log.events[2].gripper_target, 0.0);
        assert_eq!(log.events[3].q_target, b0);
        assert_eq!(
            log.events[4].q_target, b0,
            "b1 must have been cleared by reset_action_chunk"
        );
        assert_ne!(log.events[4].q_target, b1);
        assert_eq!(log.reset_action_chunk_events, 1);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn p2_1_and_p2_2_prompt_stop_live_stats_and_non_destructive_record_log() {
        let (src, scene) = load_scenario_c();
        let tmp = std::env::temp_dir().join(format!("actua_p2_bridge_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let log_path = tmp.join("session.json");

        let mut cfg = BridgeConfig::from_scene(src, scene);
        cfg.record_log_path = Some(log_path.clone());
        let mut srv = spawn_tcp_bridge("127.0.0.1:0", cfg).expect("spawn TCP bridge");

        // Connection 1: run 2 steps, verify live stats update BEFORE disconnect
        let mut s1 = TcpStream::connect(&srv.endpoint).unwrap();
        s1.set_nodelay(true).unwrap();
        let hello = serde_json::to_vec(&HelloPayload {
            client_id: "live-stats-client".into(),
            protocol_ver: 1,
            control_mode: "joint_pos".into(),
            requested_cameras: vec![],
            clock_mode: "lockstep".into(),
            supports_chunking: true,
            depth_format: None,
        })
        .unwrap();
        write_frame(&mut s1, MSG_HELLO, 0, &hello).unwrap();
        let mut rx = Vec::new();
        assert_eq!(
            read_frame_into(&mut s1, &mut rx).unwrap().msg_type,
            MSG_HELLO_ACK
        );
        for step in 0..2u64 {
            assert_eq!(
                read_frame_into(&mut s1, &mut rx).unwrap().msg_type,
                MSG_OBS_FRAME
            );
            let cmd = encode_action_cmd(&ActionCmdPayload {
                seq_id: step,
                target_step: step * 10,
                mode: 1,
                chunk_len: 1,
                dof: 7,
                actions: vec![vec![0.0; 7]],
                grippers: vec![1.0],
            });
            write_frame(&mut s1, MSG_ACTION_CMD, 0, &cmd).unwrap();
        }
        assert_eq!(
            read_frame_into(&mut s1, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        // Live stats MUST reflect connected=true and total_steps >= 1 while still connected
        let live = srv.snapshot_stats();
        assert!(live.connected);
        assert!(live.total_steps >= 1);
        assert!(live.control_hz > 0.0);
        drop(s1);

        // Wait briefly for Connection 1 to flush log_path
        let wait_t0 = Instant::now();
        while !log_path.exists() && wait_t0.elapsed().as_millis() < 1500 {
            thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(log_path.exists(), "first session rollout log must exist");
        let first_bytes = std::fs::read(&log_path).unwrap();

        // Connection 2: connect, run 1 step, then stay IDLE -> stop() MUST exit promptly (<1s)
        // AND must write sibling file without overwriting Connection 1's log_path!
        let mut s2 = TcpStream::connect(&srv.endpoint).unwrap();
        s2.set_nodelay(true).unwrap();
        write_frame(&mut s2, MSG_HELLO, 0, &hello).unwrap();
        assert_eq!(
            read_frame_into(&mut s2, &mut rx).unwrap().msg_type,
            MSG_HELLO_ACK
        );
        assert_eq!(
            read_frame_into(&mut s2, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );
        let cmd2 = encode_action_cmd(&ActionCmdPayload {
            seq_id: 99,
            target_step: 0,
            mode: 1,
            chunk_len: 1,
            dof: 7,
            actions: vec![vec![0.25; 7]],
            grippers: vec![0.5],
        });
        write_frame(&mut s2, MSG_ACTION_CMD, 0, &cmd2).unwrap();
        assert_eq!(
            read_frame_into(&mut s2, &mut rx).unwrap().msg_type,
            MSG_OBS_FRAME
        );

        // Leave s2 open and idle, then stop() the server -> must finish promptly!
        let stop_t0 = Instant::now();
        srv.stop();
        assert!(
            stop_t0.elapsed().as_millis() < 1500,
            "stop() must wake idle client promptly via read_timeout"
        );
        drop(s2);

        // Original log_path must be untouched AND sibling log for conn 2 must exist
        assert_eq!(
            std::fs::read(&log_path).unwrap(),
            first_bytes,
            "second connection must NOT overwrite first connection rollout log"
        );
        assert!(
            tmp.join("session.conn1.json").exists(),
            "second connection should write non-destructive sibling log"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
