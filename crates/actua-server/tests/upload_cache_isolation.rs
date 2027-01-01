// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Dedicated single-process regression test for P1-1:
//! Verifies that `POST /api/load` STL uploads and `load_any_model` NEVER leak
//! `.actua-cache/` artifacts into an unrelated process CWD outside the sandbox.

use actua_dsl::{load_any_model, AutoStageOptions};
use actua_kernel::{encode_base64_std, SceneSpec};
use actua_server::{spawn_server, StudioSession};
use serde_json::{json, Value};
use std::fs;
use std::net::SocketAddr;
use std::path::PathBuf;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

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

#[tokio::test]
async fn post_api_load_stl_does_not_leak_actua_cache_to_unrelated_process_cwd() {
    let stl_bytes = fs::read(repo_root().join("examples/assets/iso_flange_bracket.stl"))
        .expect("read iso_flange_bracket.stl");

    let base =
        std::env::temp_dir().join(format!("actua-p1-1-cache-isolation-{}", std::process::id()));
    let unrelated_cwd = base.join("unrelated_cwd");
    let direct_stl_dir = base.join("direct_stl");
    let _ = fs::remove_dir_all(&base);
    fs::create_dir_all(&unrelated_cwd).unwrap();
    fs::create_dir_all(&direct_stl_dir).unwrap();

    let orig_cwd = std::env::current_dir().unwrap();
    std::env::set_current_dir(&unrelated_cwd).unwrap();

    // 1. Upload STL via POST /api/load while CWD is `unrelated_cwd`
    let session = StudioSession::from_scene("empty", "empty", "", SceneSpec::default()).unwrap();
    let server = spawn_server("127.0.0.1:0", session).await.unwrap();

    let payload = json!({
        "filename": "uploaded_flange.stl",
        "content_b64": encode_base64_std(&stl_bytes)
    })
    .to_string();
    let (status, _, body) = http_raw(
        server.addr,
        &format!(
            "POST /api/load HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            payload.len(),
            payload
        ),
    )
    .await;
    assert_eq!(status, 200, "STL upload failed: {body}");
    let parsed: Value = serde_json::from_str(&body).unwrap();
    assert_eq!(parsed["ok"], Value::Bool(true));

    assert!(
        !unrelated_cwd.join(".actua-cache").exists(),
        "POST /api/load MUST NOT write .actua-cache into unrelated process CWD"
    );

    // 2. Direct load_any_model with default AutoStageOptions writes cache next to STL, NOT in CWD
    let local_stl = direct_stl_dir.join("part.stl");
    fs::write(&local_stl, &stl_bytes).unwrap();
    let loaded = load_any_model(&local_stl, &AutoStageOptions::default()).unwrap();
    assert_eq!(loaded.scene_id, "part");
    assert!(
        !unrelated_cwd.join(".actua-cache").exists(),
        "load_any_model MUST NOT write .actua-cache into unrelated process CWD"
    );
    assert!(
        direct_stl_dir.join(".actua-cache").exists(),
        "load_any_model default cache_dir must fall back to canon.parent()/.actua-cache"
    );

    server.shutdown();
    let _ = std::env::set_current_dir(&orig_cwd);
    let _ = fs::remove_dir_all(&base);
}
