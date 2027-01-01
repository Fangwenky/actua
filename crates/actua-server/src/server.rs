// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Async HTTP + WebSocket server (`GET /health`, `GET /api/scene-graph`, `GET /api/presets`,
//! `POST /api/load`, `WS /ws/studio`, `WS /ws`) with localhost Origin validation, bounded WS
//! framing, multi-client broadcast, and clean graceful shutdown across ticker, acceptor, and
//! session tasks.

use crate::protocol::{
    ClientToServerMessage, MAX_UPLOAD_FILES, MAX_UPLOAD_TOTAL_BYTES, STUDIO_PROTOCOL_VERSION,
};
use crate::session::StudioSession;
use actua_kernel::{decode_base64_std, MAX_SCENE_GRAPH_JSON_BYTES};
use futures_util::{SinkExt, StreamExt};
use serde::Deserialize;
use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{broadcast, watch, Mutex};
use tokio::time::{interval, Duration};
use tokio_tungstenite::tungstenite::handshake::server::{ErrorResponse, Request, Response};
use tokio_tungstenite::tungstenite::http::StatusCode;
use tokio_tungstenite::tungstenite::protocol::WebSocketConfig;
use tokio_tungstenite::tungstenite::Message;

const HTTP_PEEK_BUF_BYTES: usize = 8192;
const HTTP_HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(5);
const HTTP_BODY_TIMEOUT: Duration = Duration::from_secs(30);
/// Base64 expands 32 MiB binary to ~42.7 MiB JSON; cap raw HTTP POST body at 48 MiB.
const HTTP_MAX_POST_BODY_BYTES: usize = 48 * 1024 * 1024;
const WS_MAX_MESSAGE_BYTES: usize = 4 * 1024 * 1024;
const WS_MAX_FRAME_BYTES: usize = 1024 * 1024;
/// Emit camera PiP frames every N 60Hz Play ticks (~12 Hz) so 60fps PoseFrame streaming stays smooth.
const PLAY_TICK_CAMERA_PIP_INTERVAL: u64 = 5;

/// Configuration options for `actua-server`.
#[derive(Debug, Clone, Default)]
pub struct ServerConfig {
    /// Allow binding to non-loopback network interfaces (e.g. `0.0.0.0` or LAN IPs).
    /// Defaults to `false` because `POST /api/load` and `WS /ws/studio` are unauthenticated.
    pub allow_non_loopback: bool,
}

/// Validate that `bind_addr` targets a loopback interface unless `allow_non_loopback` is `true`.
///
/// Returns `Ok(true)` when binding to a non-loopback interface with `allow_non_loopback == true`,
/// `Ok(false)` for loopback addresses (`127.0.0.1`, `::1`, `localhost`), or `PermissionDenied` if
/// non-loopback binding was requested without `--allow-non-loopback`.
pub fn validate_bind_addr(
    bind_addr: &str,
    allow_non_loopback: bool,
) -> Result<bool, std::io::Error> {
    let trimmed = bind_addr.trim();
    let is_loopback = if let Ok(sa) = trimmed.parse::<SocketAddr>() {
        sa.ip().is_loopback()
    } else if let Ok(ip) = trimmed.parse::<IpAddr>() {
        ip.is_loopback()
    } else {
        let host = if let Some(rest) = trimmed.strip_prefix('[') {
            rest.split(']').next().unwrap_or("")
        } else if let Some((h, port)) = trimmed.rsplit_once(':') {
            if !port.is_empty() && port.chars().all(|c| c.is_ascii_digit()) {
                h
            } else {
                trimmed
            }
        } else {
            trimmed
        };
        if host.eq_ignore_ascii_case("localhost") {
            true
        } else if let Ok(ip) = host.parse::<IpAddr>() {
            ip.is_loopback()
        } else {
            false
        }
    };

    if !is_loopback {
        if !allow_non_loopback {
            return Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                format!(
                    "refusing to bind actua-server to non-loopback address '{bind_addr}' without --allow-non-loopback (unauthenticated POST /api/load and WS /ws/studio would be exposed on the network)"
                ),
            ));
        }
        return Ok(true);
    }
    Ok(false)
}

/// Running server handle exposing the bound address (supports ephemeral `:0` port in tests).
pub struct RunningServer {
    pub addr: SocketAddr,
    shutdown_tx: watch::Sender<bool>,
}

impl RunningServer {
    pub fn ws_url(&self) -> String {
        format!("ws://{}/ws/studio", self.addr)
    }

    pub fn shutdown(self) {
        let _ = self.shutdown_tx.send(true);
    }
}

/// Returns `true` iff `origin` is a localhost HTTP/HTTPS origin (`localhost`, `127.0.0.1`, `[::1]`).
pub fn is_allowed_localhost_origin(origin: &str) -> bool {
    let trimmed = origin.trim();
    let rest = trimmed
        .strip_prefix("http://")
        .or_else(|| trimmed.strip_prefix("https://"));
    let Some(authority) = rest else {
        return false;
    };
    if authority.contains('/') || authority.contains('@') {
        return false;
    }
    if let Some(ipv6_rest) = authority.strip_prefix("[::1]") {
        return ipv6_rest.is_empty()
            || ipv6_rest
                .strip_prefix(':')
                .map(|p| !p.is_empty() && p.chars().all(|c| c.is_ascii_digit()))
                .unwrap_or(false);
    }
    let host = match authority.split_once(':') {
        Some((h, port)) => {
            if port.is_empty() || !port.chars().all(|c| c.is_ascii_digit()) {
                return false;
            }
            h
        }
        None => authority,
    };
    host.eq_ignore_ascii_case("localhost") || host == "127.0.0.1"
}

/// Spawn the Actua Studio HTTP + WebSocket server on `bind_addr` (e.g. `127.0.0.1:7310` or `127.0.0.1:0`)
/// using default loopback-only security configuration.
pub async fn spawn_server(
    bind_addr: &str,
    session: StudioSession,
) -> Result<RunningServer, std::io::Error> {
    spawn_server_with_config(bind_addr, session, ServerConfig::default()).await
}

/// Spawn the Actua Studio HTTP + WebSocket server with explicit [`ServerConfig`].
pub async fn spawn_server_with_config(
    bind_addr: &str,
    session: StudioSession,
    config: ServerConfig,
) -> Result<RunningServer, std::io::Error> {
    if validate_bind_addr(bind_addr, config.allow_non_loopback)? {
        eprintln!(
            "SECURITY WARNING: actua-server is binding to non-loopback address '{bind_addr}' (--allow-non-loopback enabled). Unauthenticated POST /api/load and WS /ws/studio endpoints will be exposed on the network!"
        );
    }
    let listener = TcpListener::bind(bind_addr).await?;
    let addr = listener.local_addr()?;
    let state = Arc::new(Mutex::new(session));
    let (bcast_tx, _) = broadcast::channel::<String>(256);
    let (shutdown_tx, mut accept_shutdown_rx) = watch::channel(false);

    // Background 60Hz simulation & handoff completion loop (wired to shutdown_rx!)
    let tick_state = Arc::clone(&state);
    let tick_tx = bcast_tx.clone();
    let mut tick_shutdown_rx = shutdown_tx.subscribe();
    tokio::spawn(async move {
        let mut ticker = interval(Duration::from_millis(16));
        let mut play_tick_counter: u64 = 0;
        loop {
            tokio::select! {
                _ = tick_shutdown_rx.changed() => {
                    if *tick_shutdown_rx.borrow() {
                        break;
                    }
                }
                _ = ticker.tick() => {
                    let mut sess = tick_state.lock().await;
                    if let Some(done_msg) = sess.poll_handoff_completion() {
                        if let Ok(text) = serde_json::to_string(&done_msg) {
                            let _ = tick_tx.send(text);
                        }
                    }
                    if let Some(rec_msg) = sess.poll_perturbation_recovery() {
                        if let Ok(text) = serde_json::to_string(&rec_msg) {
                            let _ = tick_tx.send(text);
                        }
                    }
                    if sess.playing {
                        let dt_ms = (sess.dt_ns as f64) * 1e-6;
                        let steps = ((16.0 * sess.speed) / dt_ms.max(0.1)).round().max(1.0) as u64;
                        if sess.step_active(steps).is_ok() {
                            if let Some(rec_msg) = sess.poll_perturbation_recovery() {
                                if let Ok(text) = serde_json::to_string(&rec_msg) {
                                    let _ = tick_tx.send(text);
                                }
                            }
                            let frame = sess.build_pose_frame();
                            if let Ok(text) = serde_json::to_string(&frame) {
                                let _ = tick_tx.send(text);
                            }
                            let include_pip = play_tick_counter
                                .is_multiple_of(PLAY_TICK_CAMERA_PIP_INTERVAL);
                            play_tick_counter = play_tick_counter.wrapping_add(1);
                            for emb_msg in sess.build_embodied_stream_frames_with_pip(include_pip) {
                                if let Ok(text) = serde_json::to_string(&emb_msg) {
                                    let _ = tick_tx.send(text);
                                }
                            }
                        }
                    }
                }
            }
        }
    });

    // Accept loop (wired to shutdown_rx!)
    let conn_shutdown_parent = shutdown_tx.clone();
    tokio::spawn(async move {
        loop {
            tokio::select! {
                _ = accept_shutdown_rx.changed() => {
                    if *accept_shutdown_rx.borrow() {
                        break;
                    }
                }
                accepted = listener.accept() => {
                    if let Ok((stream, _peer)) = accepted {
                        let st = Arc::clone(&state);
                        let tx = bcast_tx.clone();
                        let rx = conn_shutdown_parent.subscribe();
                        tokio::spawn(async move {
                            let _ = handle_connection(stream, st, tx, rx).await;
                        });
                    }
                }
            }
        }
    });

    Ok(RunningServer { addr, shutdown_tx })
}

async fn peek_header_with_timeout(
    stream: &mut TcpStream,
    buf: &mut [u8],
    timeout_dur: Duration,
) -> std::io::Result<usize> {
    match tokio::time::timeout(timeout_dur, stream.peek(buf)).await {
        Ok(res) => res,
        Err(_) => Err(std::io::Error::new(
            std::io::ErrorKind::TimedOut,
            "HTTP handshake peek timed out",
        )),
    }
}

async fn handle_connection(
    mut stream: TcpStream,
    state: Arc<Mutex<StudioSession>>,
    bcast_tx: broadcast::Sender<String>,
    mut shutdown_rx: watch::Receiver<bool>,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    // 8 KiB peek buffer for HTTP/WS upgrade headers, bounded by a 5s timeout so
    // 0-byte idle or slowloris connections cleanly drop without leaking tasks/FDs.
    let mut peek_buf = vec![0u8; HTTP_PEEK_BUF_BYTES];
    let n = match peek_header_with_timeout(&mut stream, &mut peek_buf, HTTP_HANDSHAKE_TIMEOUT).await
    {
        Ok(0) => return Ok(()),
        Ok(n) => n,
        Err(e) if e.kind() == std::io::ErrorKind::TimedOut => return Ok(()),
        Err(e) => return Err(Box::new(e)),
    };
    let head = std::str::from_utf8(&peek_buf[..n]).unwrap_or("");
    let is_upgrade = head.to_ascii_lowercase().contains("upgrade: websocket");

    if !is_upgrade {
        return handle_http_request(stream, state, bcast_tx).await;
    }

    let ws_cfg = WebSocketConfig {
        max_message_size: Some(WS_MAX_MESSAGE_BYTES),
        max_frame_size: Some(WS_MAX_FRAME_BYTES),
        ..Default::default()
    };

    // Accept WebSocket upgrade on `/ws/studio` (primary) or `/ws` (alias), rejecting non-localhost browser Origins.
    let ws_stream = tokio_tungstenite::accept_hdr_async_with_config(
        stream,
        |req: &Request, response: Response| -> Result<Response, ErrorResponse> {
            let path = req.uri().path();
            if path != "/ws/studio" && path != "/ws" && path != "/" {
                let mut err = ErrorResponse::new(Some(format!(
                    "unsupported WS path '{path}'; expected /ws/studio"
                )));
                *err.status_mut() = StatusCode::NOT_FOUND;
                return Err(err);
            }
            if let Some(origin_hdr) = req.headers().get("origin") {
                let origin_str = origin_hdr.to_str().unwrap_or("");
                if !is_allowed_localhost_origin(origin_str) {
                    let mut err = ErrorResponse::new(Some(format!(
                        "forbidden non-localhost WebSocket Origin: '{origin_str}'"
                    )));
                    *err.status_mut() = StatusCode::FORBIDDEN;
                    return Err(err);
                }
            }
            Ok(response)
        },
        Some(ws_cfg),
    )
    .await?;

    let (mut ws_write, mut ws_read) = ws_stream.split();
    let mut bcast_rx = bcast_tx.subscribe();

    loop {
        tokio::select! {
            _ = shutdown_rx.changed() => {
                if *shutdown_rx.borrow() {
                    let _ = ws_write.send(Message::Close(None)).await;
                    break;
                }
            }
            incoming = ws_read.next() => {
                match incoming {
                    Some(Ok(Message::Text(txt))) => {
                        if let Ok(cmd) = serde_json::from_str::<ClientToServerMessage>(&txt) {
                            let (direct_replies, bcast_replies) = {
                                let mut sess = state.lock().await;
                                sess.handle_message(cmd)
                            };
                            for msg in direct_replies {
                                if let Ok(encoded) = serde_json::to_string(&msg) {
                                    ws_write.send(Message::Text(encoded)).await?;
                                }
                            }
                            for msg in bcast_replies {
                                if let Ok(encoded) = serde_json::to_string(&msg) {
                                    let _ = bcast_tx.send(encoded);
                                }
                            }
                        }
                    }
                    Some(Ok(Message::Ping(p))) => {
                        ws_write.send(Message::Pong(p)).await?;
                    }
                    Some(Ok(Message::Close(_))) | None => break,
                    _ => {}
                }
            }
            broadcast_msg = bcast_rx.recv() => {
                match broadcast_msg {
                    Ok(encoded) => {
                        ws_write.send(Message::Text(encoded)).await?;
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }
    Ok(())
}

#[derive(Debug, Deserialize)]
struct UploadFileItem {
    filename: String,
    content_b64: String,
}

#[derive(Debug, Deserialize)]
struct LoadRequestBody {
    #[serde(default)]
    preset: Option<String>,
    #[serde(default)]
    filename: Option<String>,
    #[serde(default)]
    content_b64: Option<String>,
    #[serde(default)]
    files: Option<Vec<UploadFileItem>>,
    #[serde(default)]
    entry: Option<String>,
}

async fn handle_http_request(
    mut stream: TcpStream,
    state: Arc<Mutex<StudioSession>>,
    bcast_tx: broadcast::Sender<String>,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    // 1. Read HTTP headers up to `\r\n\r\n` (max 16 KiB)
    let mut raw_buf: Vec<u8> = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = find_header_end(&raw_buf) {
            break pos;
        }
        if raw_buf.len() > 16 * 1024 {
            write_http_response(
                &mut stream,
                "431 Request Header Fields Too Large",
                "",
                r#"{"ok":false,"error":"request headers exceed 16 KiB"}"#,
            )
            .await?;
            return Ok(());
        }
        let n = match tokio::time::timeout(HTTP_HANDSHAKE_TIMEOUT, stream.read(&mut tmp)).await {
            Ok(Ok(0)) => return Ok(()),
            Ok(Ok(n)) => n,
            Ok(Err(e)) => return Err(Box::new(e)),
            Err(_) => return Ok(()),
        };
        raw_buf.extend_from_slice(&tmp[..n]);
    };

    let head = std::str::from_utf8(&raw_buf[..header_end]).unwrap_or("");
    let req_line = head.lines().next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET");
    let raw_target = parts.next().unwrap_or("/");
    let (path, query) = match raw_target.split_once('?') {
        Some((p, q)) => (p, q),
        None => (raw_target, ""),
    };

    let req_origin = extract_header_value(head, "origin");
    let origin_allowed = req_origin
        .as_deref()
        .map(is_allowed_localhost_origin)
        .unwrap_or(true);
    let cors_headers = match req_origin {
        Some(ref orig) if is_allowed_localhost_origin(orig) => {
            format!(
                "Access-Control-Allow-Origin: {orig}\r\nAccess-Control-Allow-Methods: GET, POST, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type, If-None-Match\r\nVary: Origin\r\n"
            )
        }
        _ => String::new(),
    };

    if method.eq_ignore_ascii_case("OPTIONS") {
        if !origin_allowed {
            write_http_response(
                &mut stream,
                "403 Forbidden",
                "",
                r#"{"ok":false,"error":"non-localhost Origin rejected"}"#,
            )
            .await?;
            return Ok(());
        }
        write_http_response(&mut stream, "204 No Content", &cors_headers, "").await?;
        return Ok(());
    }

    if !origin_allowed && !(method == "GET" && (path == "/health" || path == "/")) {
        write_http_response(
            &mut stream,
            "403 Forbidden",
            "",
            r#"{"ok":false,"error":"forbidden non-localhost Origin"}"#,
        )
        .await?;
        return Ok(());
    }

    match (method, path) {
        ("GET", "/health") | ("GET", "/") => {
            let body = {
                let s = state.lock().await;
                serde_json::json!({
                    "status": "ok",
                    "protocol_ver": STUDIO_PROTOCOL_VERSION,
                    "authority": "native",
                    "platform_tag": s.platform_tag,
                    "scene_id": s.scene_id,
                    "scene_graph_hash": s.scene_graph_hash(),
                    "ws_endpoint": "/ws/studio"
                })
                .to_string()
            };
            write_http_response(&mut stream, "200 OK", &cors_headers, &body).await?;
        }
        ("GET", "/api/scene-graph") => {
            let include_collision = !query.split('&').any(|kv| {
                kv.eq_ignore_ascii_case("include_collision=false") || kv == "include_collision=0"
            });
            let if_none_match = extract_header_value(head, "if-none-match");
            let (hash, sg_json) = {
                let s = state.lock().await;
                let hash = s.scene_graph_hash().to_string();
                let etag_matches = if_none_match.as_deref().is_some_and(|inm| {
                    let cleaned = inm.trim().trim_start_matches("W/").trim_matches('"');
                    cleaned == hash
                });
                if etag_matches && include_collision {
                    let extra =
                        format!("{cors_headers}ETag: \"{hash}\"\r\nCache-Control: no-cache\r\n");
                    write_http_response(&mut stream, "304 Not Modified", &extra, "").await?;
                    return Ok(());
                }
                let sg = s.scene_graph(include_collision);
                let json = serde_json::to_string(&sg).unwrap_or_else(|_| "{}".to_string());
                (hash, json)
            };
            if sg_json.len() > MAX_SCENE_GRAPH_JSON_BYTES {
                let body = serde_json::json!({
                    "ok": false,
                    "error": format!(
                        "compiled scene graph ({} bytes) exceeds 32 MiB limit",
                        sg_json.len()
                    )
                })
                .to_string();
                write_http_response(&mut stream, "413 Payload Too Large", &cors_headers, &body)
                    .await?;
                return Ok(());
            }
            let extra = format!("{cors_headers}ETag: \"{hash}\"\r\nCache-Control: no-cache\r\n");
            write_http_response(&mut stream, "200 OK", &extra, &sg_json).await?;
        }
        ("GET", "/api/presets") => {
            let body = {
                let s = state.lock().await;
                serde_json::json!({ "presets": s.list_presets() }).to_string()
            };
            write_http_response(&mut stream, "200 OK", &cors_headers, &body).await?;
        }
        ("POST", "/api/load") => {
            let content_len: usize = match extract_header_value(head, "content-length")
                .and_then(|v| v.parse::<usize>().ok())
            {
                Some(len) => len,
                None => {
                    write_http_response(
                        &mut stream,
                        "411 Length Required",
                        &cors_headers,
                        r#"{"ok":false,"error":"Content-Length header required for POST /api/load"}"#,
                    )
                    .await?;
                    return Ok(());
                }
            };
            if content_len > HTTP_MAX_POST_BODY_BYTES {
                write_http_response(
                    &mut stream,
                    "413 Payload Too Large",
                    &cors_headers,
                    r#"{"ok":false,"error":"POST /api/load body exceeds maximum allowed size"}"#,
                )
                .await?;
                return Ok(());
            }

            let body_start = header_end + 4;
            let mut body_bytes = Vec::with_capacity(content_len.min(1024 * 1024));
            if raw_buf.len() > body_start {
                let avail = (raw_buf.len() - body_start).min(content_len);
                body_bytes.extend_from_slice(&raw_buf[body_start..body_start + avail]);
            }
            let read_res = tokio::time::timeout(HTTP_BODY_TIMEOUT, async {
                while body_bytes.len() < content_len {
                    let remaining = content_len - body_bytes.len();
                    let to_read = remaining.min(tmp.len());
                    let n = stream.read(&mut tmp[..to_read]).await?;
                    if n == 0 {
                        return Err(std::io::Error::new(
                            std::io::ErrorKind::UnexpectedEof,
                            "truncated POST body",
                        ));
                    }
                    body_bytes.extend_from_slice(&tmp[..n]);
                }
                Ok::<(), std::io::Error>(())
            })
            .await;

            match read_res {
                Ok(Ok(())) => {}
                Ok(Err(_)) | Err(_) => {
                    write_http_response(
                        &mut stream,
                        "400 Bad Request",
                        &cors_headers,
                        r#"{"ok":false,"error":"incomplete or timed-out POST /api/load body"}"#,
                    )
                    .await?;
                    return Ok(());
                }
            }

            let req: LoadRequestBody = match serde_json::from_slice(&body_bytes) {
                Ok(r) => r,
                Err(e) => {
                    let resp_body = serde_json::json!({
                        "ok": false,
                        "error": format!("invalid JSON payload: {e}")
                    })
                    .to_string();
                    write_http_response(&mut stream, "400 Bad Request", &cors_headers, &resp_body)
                        .await?;
                    return Ok(());
                }
            };

            let load_result = if let Some(preset_id) = req.preset {
                let mut sess = state.lock().await;
                sess.load_preset(&preset_id).map(|bcast| {
                    (
                        bcast,
                        sess.scene_id.clone(),
                        sess.scene_name.clone(),
                        sess.scene_graph_hash().to_string(),
                        sess.dof_count(),
                    )
                })
            } else if let Some(file_items) = req.files {
                if file_items.len() > MAX_UPLOAD_FILES {
                    Err(format!(
                        "upload exceeds maximum file count limit ({MAX_UPLOAD_FILES})"
                    ))
                } else {
                    let mut decoded_files = Vec::with_capacity(file_items.len());
                    let mut total_decoded = 0usize;
                    let mut decode_err: Option<String> = None;
                    for item in file_items {
                        match decode_base64_std(&item.content_b64) {
                            Ok(bytes) => {
                                total_decoded = total_decoded.saturating_add(bytes.len());
                                if total_decoded > MAX_UPLOAD_TOTAL_BYTES {
                                    decode_err = Some(
                                        "total decoded upload exceeds 32 MiB limit".to_string(),
                                    );
                                    break;
                                }
                                decoded_files.push((item.filename, bytes));
                            }
                            Err(e) => {
                                decode_err =
                                    Some(format!("invalid base64 for '{}': {e}", item.filename));
                                break;
                            }
                        }
                    }
                    if let Some(err) = decode_err {
                        Err(err)
                    } else {
                        let mut sess = state.lock().await;
                        sess.load_uploaded_files(decoded_files, req.entry)
                            .map(|bcast| {
                                (
                                    bcast,
                                    sess.scene_id.clone(),
                                    sess.scene_name.clone(),
                                    sess.scene_graph_hash().to_string(),
                                    sess.dof_count(),
                                )
                            })
                    }
                }
            } else if let (Some(filename), Some(content_b64)) = (req.filename, req.content_b64) {
                match decode_base64_std(&content_b64) {
                    Ok(bytes) => {
                        let mut sess = state.lock().await;
                        sess.load_uploaded_files(vec![(filename, bytes)], req.entry)
                            .map(|bcast| {
                                (
                                    bcast,
                                    sess.scene_id.clone(),
                                    sess.scene_name.clone(),
                                    sess.scene_graph_hash().to_string(),
                                    sess.dof_count(),
                                )
                            })
                    }
                    Err(e) => Err(format!("invalid base64 content: {e}")),
                }
            } else {
                Err("expected { \"preset\": ... }, { \"filename\", \"content_b64\" }, or { \"files\": [...] }".to_string())
            };

            match load_result {
                Ok((bcast_msgs, scene_id, scene_name, scene_graph_hash, dof_count)) => {
                    for msg in bcast_msgs {
                        if let Ok(encoded) = serde_json::to_string(&msg) {
                            let _ = bcast_tx.send(encoded);
                        }
                    }
                    let resp_body = serde_json::json!({
                        "ok": true,
                        "scene_id": scene_id,
                        "scene_name": scene_name,
                        "scene_graph_hash": scene_graph_hash,
                        "scene_graph_url": "/api/scene-graph",
                        "dof_count": dof_count,
                    })
                    .to_string();
                    write_http_response(&mut stream, "200 OK", &cors_headers, &resp_body).await?;
                }
                Err(err) => {
                    let status = if err.contains("exceeds") && err.contains("limit") {
                        "413 Payload Too Large"
                    } else {
                        "400 Bad Request"
                    };
                    let resp_body = serde_json::json!({
                        "ok": false,
                        "error": err
                    })
                    .to_string();
                    write_http_response(&mut stream, status, &cors_headers, &resp_body).await?;
                }
            }
        }
        _ => {
            write_http_response(
                &mut stream,
                "404 Not Found",
                &cors_headers,
                r#"{"ok":false,"error":"not found"}"#,
            )
            .await?;
        }
    }
    Ok(())
}

fn find_header_end(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

async fn write_http_response(
    stream: &mut TcpStream,
    status: &str,
    extra_headers: &str,
    body: &str,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let resp = if body.is_empty() {
        format!(
            "HTTP/1.1 {status}\r\n{extra_headers}Content-Length: 0\r\nConnection: close\r\n\r\n"
        )
    } else {
        format!(
            "HTTP/1.1 {status}\r\nContent-Type: application/json\r\n{extra_headers}Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        )
    };
    let io_res = tokio::time::timeout(HTTP_BODY_TIMEOUT, async {
        stream.write_all(resp.as_bytes()).await?;
        stream.flush().await?;
        stream.shutdown().await
    })
    .await;
    match io_res {
        Ok(Ok(())) => Ok(()),
        Ok(Err(e)) => Err(Box::new(e)),
        Err(_) => Ok(()),
    }
}

fn extract_header_value(head: &str, header_name: &str) -> Option<String> {
    for line in head.lines().skip(1) {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case(header_name) {
                return Some(v.trim().to_string());
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn idle_zero_byte_connection_times_out_cleanly() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        // 1. 0-byte idle client triggers TimedOut cleanly within timeout budget
        let _idle_client = TcpStream::connect(addr).await.unwrap();
        let (mut srv_idle, _) = listener.accept().await.unwrap();
        let mut buf = [0u8; 64];
        let err = peek_header_with_timeout(&mut srv_idle, &mut buf, Duration::from_millis(80))
            .await
            .expect_err("0-byte idle connection must time out");
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);

        // 2. Normal request bytes arrive immediately without timing out
        let mut active_client = TcpStream::connect(addr).await.unwrap();
        active_client
            .write_all(b"GET /health HTTP/1.1\r\n\r\n")
            .await
            .unwrap();
        let (mut srv_active, _) = listener.accept().await.unwrap();
        let n = peek_header_with_timeout(&mut srv_active, &mut buf, Duration::from_secs(1))
            .await
            .expect("normal HTTP request should peek cleanly");
        assert!(n > 0);
        assert!(std::str::from_utf8(&buf[..n])
            .unwrap()
            .starts_with("GET /health"));
    }

    #[test]
    fn validate_bind_addr_blocks_non_loopback_by_default_and_allows_with_opt_in() {
        // Loopback addresses always allowed by default
        assert!(!validate_bind_addr("127.0.0.1:7310", false).unwrap());
        assert!(!validate_bind_addr("[::1]:7310", false).unwrap());
        assert!(!validate_bind_addr("localhost:7310", false).unwrap());
        assert!(!validate_bind_addr("127.0.0.1", false).unwrap());
        assert!(!validate_bind_addr("::1", false).unwrap());

        // Non-loopback addresses rejected by default
        for bad in [
            "0.0.0.0:7310",
            "0.0.0.0",
            "[::]:7310",
            "::",
            "192.168.1.10:7310",
            "example.com:7310",
        ] {
            let err = validate_bind_addr(bad, false).unwrap_err();
            assert_eq!(err.kind(), std::io::ErrorKind::PermissionDenied);
            assert!(
                err.to_string().contains("--allow-non-loopback"),
                "error for '{bad}' should mention --allow-non-loopback: {err}"
            );
            // Accepted when explicitly opted in (returns true = warn on stderr)
            assert!(
                validate_bind_addr(bad, true).unwrap(),
                "expected '{bad}' to be accepted with allow_non_loopback=true"
            );
        }
    }

    #[tokio::test]
    async fn spawn_server_rejects_zero_zero_zero_zero_unless_opted_in() {
        let scene = actua_kernel::SceneSpec::default();
        let sess1 = StudioSession::from_scene("t1", "t1", "", scene.clone()).unwrap();
        let err = match spawn_server("0.0.0.0:0", sess1).await {
            Ok(_) => panic!("0.0.0.0:0 must be rejected by default"),
            Err(e) => e,
        };
        assert_eq!(err.kind(), std::io::ErrorKind::PermissionDenied);
        assert!(err.to_string().contains("--allow-non-loopback"));

        let sess2 = StudioSession::from_scene("t2", "t2", "", scene).unwrap();
        let srv = spawn_server_with_config(
            "0.0.0.0:0",
            sess2,
            ServerConfig {
                allow_non_loopback: true,
            },
        )
        .await
        .expect("0.0.0.0:0 must be accepted when allow_non_loopback=true");
        srv.shutdown();
    }
}
