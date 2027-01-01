// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Async HTTP + WebSocket server (`GET /health`, `WS /ws/studio`, `WS /ws`)
//! with localhost Origin validation, bounded WS framing, multi-client broadcast,
//! and clean graceful shutdown across ticker, acceptor, and session tasks.

use crate::protocol::{ClientToServerMessage, STUDIO_PROTOCOL_VERSION};
use crate::session::StudioSession;
use futures_util::{SinkExt, StreamExt};
use std::net::SocketAddr;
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
const WS_MAX_MESSAGE_BYTES: usize = 4 * 1024 * 1024;
const WS_MAX_FRAME_BYTES: usize = 1024 * 1024;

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

/// Spawn the Actua Studio HTTP + WebSocket server on `bind_addr` (e.g. `127.0.0.1:7310` or `127.0.0.1:0`).
pub async fn spawn_server(
    bind_addr: &str,
    session: StudioSession,
) -> Result<RunningServer, std::io::Error> {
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
                            for emb_msg in sess.build_embodied_stream_frames() {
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
        let req_origin = extract_header_value(head, "origin");
        let cors_header = match req_origin {
            Some(ref orig) if is_allowed_localhost_origin(orig) => {
                format!("Access-Control-Allow-Origin: {orig}\r\nVary: Origin\r\n")
            }
            _ => String::new(),
        };
        let body = {
            let s = state.lock().await;
            serde_json::json!({
                "status": "ok",
                "protocol_ver": STUDIO_PROTOCOL_VERSION,
                "authority": "native",
                "platform_tag": s.platform_tag,
                "scene_id": s.scene_id,
                "ws_endpoint": "/ws/studio"
            })
            .to_string()
        };
        let resp = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n{cors_header}Content-Length: {}\r\nConnection: close\r\n\r\n{}",
            body.len(),
            body
        );
        let io_res = tokio::time::timeout(HTTP_HANDSHAKE_TIMEOUT, async {
            // Drain the peeked HTTP request from the kernel receive buffer before closing,
            // preventing BSD/macOS TCP from emitting a RST (ECONNRESET) on close with unread data.
            if n > 0 {
                let _ = stream.read(&mut peek_buf[..n]).await;
            }
            stream.write_all(resp.as_bytes()).await?;
            stream.flush().await?;
            stream.shutdown().await
        })
        .await;
        match io_res {
            Ok(Ok(())) => return Ok(()),
            Ok(Err(e)) => return Err(Box::new(e)),
            Err(_) => return Ok(()),
        }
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
}
