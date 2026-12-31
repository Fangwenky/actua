// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Async HTTP + WebSocket server (`GET /health`, `WS /ws/studio`, `WS /ws`).

use crate::protocol::{ClientToServerMessage, ServerToClientMessage, STUDIO_PROTOCOL_VERSION};
use crate::session::StudioSession;
use futures_util::{SinkExt, StreamExt};
use std::net::SocketAddr;
use std::sync::Arc;
use tokio::io::AsyncWriteExt;
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{broadcast, Mutex};
use tokio::time::{interval, Duration};
use tokio_tungstenite::tungstenite::handshake::server::{ErrorResponse, Request, Response};
use tokio_tungstenite::tungstenite::Message;

/// Running server handle exposing the bound address (supports ephemeral `:0` port in tests).
pub struct RunningServer {
    pub addr: SocketAddr,
    shutdown_tx: tokio::sync::oneshot::Sender<()>,
}

impl RunningServer {
    pub fn ws_url(&self) -> String {
        format!("ws://{}/ws/studio", self.addr)
    }

    pub fn shutdown(self) {
        let _ = self.shutdown_tx.send(());
    }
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
    let (shutdown_tx, mut shutdown_rx) = tokio::sync::oneshot::channel::<()>();

    // Background 60Hz simulation & handoff completion loop
    let tick_state = Arc::clone(&state);
    let tick_tx = bcast_tx.clone();
    tokio::spawn(async move {
        let mut ticker = interval(Duration::from_millis(16));
        loop {
            ticker.tick().await;
            let mut sess = tick_state.lock().await;
            if let Some(done_msg) = sess.poll_handoff_completion() {
                if let Ok(text) = serde_json::to_string(&done_msg) {
                    let _ = tick_tx.send(text);
                }
            }
            if sess.playing {
                // Advance ~16ms of physics per tick (scaled by playback speed)
                let dt_ms = (sess.dt_ns as f64) * 1e-6;
                let steps = ((16.0 * sess.speed) / dt_ms.max(0.1)).round().max(1.0) as u64;
                if let Ok(frame) = sess.step_active(steps) {
                    if let Ok(text) = serde_json::to_string(&frame) {
                        let _ = tick_tx.send(text);
                    }
                }
            }
        }
    });

    // Accept loop
    tokio::spawn(async move {
        loop {
            tokio::select! {
                _ = &mut shutdown_rx => break,
                accepted = listener.accept() => {
                    if let Ok((stream, _peer)) = accepted {
                        let st = Arc::clone(&state);
                        let tx = bcast_tx.clone();
                        tokio::spawn(async move {
                            let _ = handle_connection(stream, st, tx).await;
                        });
                    }
                }
            }
        }
    });

    Ok(RunningServer { addr, shutdown_tx })
}

async fn handle_connection(
    mut stream: TcpStream,
    state: Arc<Mutex<StudioSession>>,
    bcast_tx: broadcast::Sender<String>,
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    // Peek initial HTTP request line to handle plain HTTP `GET /health` without failing WS handshake
    let mut peek_buf = [0u8; 512];
    let n = stream.peek(&mut peek_buf).await?;
    let head = std::str::from_utf8(&peek_buf[..n]).unwrap_or("");
    let is_upgrade = head.to_ascii_lowercase().contains("upgrade: websocket");
    if !is_upgrade {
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
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            body.len(),
            body
        );
        stream.write_all(resp.as_bytes()).await?;
        stream.shutdown().await?;
        return Ok(());
    }

    // Accept WebSocket upgrade on `/ws/studio` (primary) or `/ws` (alias)
    let ws_stream = tokio_tungstenite::accept_hdr_async(
        stream,
        |req: &Request, response: Response| -> Result<Response, ErrorResponse> {
            let path = req.uri().path();
            if path == "/ws/studio" || path == "/ws" || path == "/" {
                Ok(response)
            } else {
                let mut err = ErrorResponse::new(Some(format!(
                    "unsupported WS path '{path}'; expected /ws/studio"
                )));
                *err.status_mut() = tokio_tungstenite::tungstenite::http::StatusCode::NOT_FOUND;
                Err(err)
            }
        },
    )
    .await?;

    let (mut ws_write, mut ws_read) = ws_stream.split();
    let mut bcast_rx = bcast_tx.subscribe();

    loop {
        tokio::select! {
            incoming = ws_read.next() => {
                match incoming {
                    Some(Ok(Message::Text(txt))) => {
                        if let Ok(cmd) = serde_json::from_str::<ClientToServerMessage>(&txt) {
                            let replies: Vec<ServerToClientMessage> = {
                                let mut sess = state.lock().await;
                                sess.handle_message(cmd)
                            };
                            for msg in replies {
                                if let Ok(encoded) = serde_json::to_string(&msg) {
                                    ws_write.send(Message::Text(encoded)).await?;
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
                if let Ok(encoded) = broadcast_msg {
                    ws_write.send(Message::Text(encoded)).await?;
                }
            }
        }
    }
    Ok(())
}
