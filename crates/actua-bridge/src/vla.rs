// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! HTTP/1.1 VLA Action-Chunk Adapter (`GET /health`, `POST /act` | `/predict` | `/v1/action-chunk`,
//! `POST /reset`) compatible verbatim with `tests/embodied_bench/mock_vla_server.py` and PRD §4.1.

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};
use thiserror::Error;

/// Hard upper bound on HTTP VLA response body size (16 MiB) to prevent OOM DoS.
pub const MAX_VLA_RESPONSE_BYTES: usize = 16 * 1024 * 1024;
const MAX_HTTP_LINE_BYTES: usize = 16 * 1024;
const MAX_HTTP_HEADERS: usize = 128;

#[derive(Debug, Error)]
pub enum VlaError {
    #[error("invalid VLA endpoint URL '{0}': {1}")]
    InvalidUrl(String, String),
    #[error("HTTP transport I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("HTTP protocol error: {0}")]
    Http(String),
    #[error("VLA server returned HTTP {status}: {body}")]
    ServerStatus { status: u16, body: String },
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
}

/// Parsed `/health` response from a VLA server.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VlaHealth {
    pub status: String,
    #[serde(default)]
    pub service: String,
    #[serde(default)]
    pub protocol_version: u32,
    #[serde(default)]
    pub chunk_size: usize,
    #[serde(default)]
    pub dof: usize,
    #[serde(default)]
    pub requests_served: u64,
    #[serde(default)]
    pub reset_count: u64,
}

/// Parsed `/act` action-chunk response from a VLA server.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VlaActionChunk {
    pub chunk_id: String,
    pub step: u64,
    pub chunk_size: usize,
    pub dof: usize,
    #[serde(default)]
    pub control_mode: String,
    #[serde(default)]
    pub control_state: String,
    #[serde(default)]
    pub reset_acknowledged: bool,
    #[serde(default)]
    pub phase: String,
    #[serde(default)]
    pub phases: Vec<String>,
    pub actions: Vec<Vec<f64>>,
    pub gripper: Vec<f64>,
    #[serde(default)]
    pub ee_targets: Vec<Vec<f64>>,
    #[serde(default)]
    pub simulated_latency_ms: f64,
}

/// Observation envelope sent to a VLA HTTP server (`POST /act`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VlaObservationRequest {
    pub step: u64,
    pub chunk_size: usize,
    pub control_mode: String,
    pub control_state: String,
    pub reset_action_chunk: bool,
    pub instruction: String,
    pub proprio: Value,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cameras: Option<Value>,
}

/// Zero-heavy-dependency HTTP/1.1 VLA client (pure Rust `std::net::TcpStream`).
#[derive(Debug, Clone)]
pub struct VlaHttpClient {
    base_url: String,
    host: String,
    port: u16,
    act_path: String,
    timeout: Duration,
    max_response_bytes: usize,
}

impl VlaHttpClient {
    /// Construct a client pointing to `base_url` (e.g. `http://127.0.0.1:8000` or
    /// `http://127.0.0.1:8000/act`).
    pub fn new(base_url: impl Into<String>, timeout_ms: u64) -> Result<Self, VlaError> {
        let raw = base_url.into();
        let trimmed = raw.trim().trim_end_matches('/');
        let without_scheme = trimmed.strip_prefix("http://").ok_or_else(|| {
            VlaError::InvalidUrl(
                raw.clone(),
                "only http:// endpoints are supported by the local VLA adapter".into(),
            )
        })?;
        let (host_port, path_part) = match without_scheme.find('/') {
            Some(idx) => (&without_scheme[..idx], &without_scheme[idx..]),
            None => (without_scheme, ""),
        };
        let (host, port) = match host_port.rsplit_once(':') {
            Some((h, p)) => {
                let port_num = p
                    .parse::<u16>()
                    .map_err(|e| VlaError::InvalidUrl(raw.clone(), format!("invalid port: {e}")))?;
                (h.to_string(), port_num)
            }
            None => (host_port.to_string(), 80),
        };
        if host.is_empty() {
            return Err(VlaError::InvalidUrl(raw, "missing host".into()));
        }
        let act_path = if path_part.is_empty() {
            "/act".to_string()
        } else {
            path_part.to_string()
        };
        Ok(Self {
            base_url: format!("http://{host}:{port}"),
            host,
            port,
            act_path,
            timeout: Duration::from_millis(timeout_ms.max(50)),
            max_response_bytes: MAX_VLA_RESPONSE_BYTES,
        })
    }

    pub fn with_max_response_bytes(mut self, max_bytes: usize) -> Self {
        self.max_response_bytes = max_bytes.clamp(1, MAX_VLA_RESPONSE_BYTES);
        self
    }

    pub fn base_url(&self) -> &str {
        &self.base_url
    }

    pub fn act_path(&self) -> &str {
        &self.act_path
    }

    pub fn with_act_path(mut self, path: impl Into<String>) -> Self {
        let p = path.into();
        self.act_path = if p.starts_with('/') {
            p
        } else {
            format!("/{p}")
        };
        self
    }

    pub fn health(&self) -> Result<VlaHealth, VlaError> {
        let (status, body) = self.request("GET", "/health", None)?;
        if status != 200 {
            return Err(VlaError::ServerStatus { status, body });
        }
        Ok(serde_json::from_str(&body)?)
    }

    pub fn reset(&self) -> Result<Value, VlaError> {
        let (status, body) = self.request("POST", "/reset", Some(b"{}"))?;
        if status != 200 {
            return Err(VlaError::ServerStatus { status, body });
        }
        Ok(serde_json::from_str(&body)?)
    }

    pub fn act(&self, req: &VlaObservationRequest) -> Result<(VlaActionChunk, f64), VlaError> {
        let body_bytes = serde_json::to_vec(req)?;
        let t0 = Instant::now();
        let (status, body) = self.request("POST", &self.act_path, Some(&body_bytes))?;
        let rtt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        if status != 200 {
            return Err(VlaError::ServerStatus { status, body });
        }
        let chunk: VlaActionChunk = serde_json::from_str(&body)?;
        Ok((chunk, rtt_ms))
    }

    fn request(
        &self,
        method: &str,
        path: &str,
        body: Option<&[u8]>,
    ) -> Result<(u16, String), VlaError> {
        let mut stream = TcpStream::connect((self.host.as_str(), self.port))?;
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(self.timeout));
        let _ = stream.set_write_timeout(Some(self.timeout));

        let payload = body.unwrap_or(&[]);
        let mut req_bytes = Vec::with_capacity(256 + payload.len());
        write!(
            req_bytes,
            "{method} {path} HTTP/1.1\r\nHost: {}:{}\r\nConnection: close\r\nAccept: application/json\r\n",
            self.host, self.port
        )
        .map_err(|e| VlaError::Http(e.to_string()))?;
        if body.is_some() {
            write!(
                req_bytes,
                "Content-Type: application/json\r\nContent-Length: {}\r\n",
                payload.len()
            )
            .map_err(|e| VlaError::Http(e.to_string()))?;
        }
        req_bytes.extend_from_slice(b"\r\n");
        req_bytes.extend_from_slice(payload);
        stream.write_all(&req_bytes)?;
        stream.flush()?;

        let mut reader = BufReader::new(stream);
        read_http_response(&mut reader, self.max_response_bytes)
    }
}

fn read_bounded_line<R: BufRead>(reader: &mut R, max_len: usize) -> Result<String, VlaError> {
    let mut buf = Vec::new();
    let mut limited = reader.by_ref().take((max_len as u64) + 1);
    let n = limited.read_until(b'\n', &mut buf)?;
    if n > max_len {
        return Err(VlaError::Http(format!(
            "HTTP header/chunk line exceeds limit of {max_len} bytes"
        )));
    }
    Ok(String::from_utf8_lossy(&buf).into_owned())
}

fn read_http_response<R: BufRead>(
    reader: &mut R,
    max_response_bytes: usize,
) -> Result<(u16, String), VlaError> {
    let status_line = read_bounded_line(reader, MAX_HTTP_LINE_BYTES)?;
    let status_code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .ok_or_else(|| VlaError::Http(format!("malformed HTTP status line: {status_line:?}")))?;

    let mut content_length: Option<usize> = None;
    let mut is_chunked = false;
    for header_idx in 0..=MAX_HTTP_HEADERS {
        let line = read_bounded_line(reader, MAX_HTTP_LINE_BYTES)?;
        if line.is_empty() || line == "\r\n" || line == "\n" {
            break;
        }
        if header_idx == MAX_HTTP_HEADERS {
            return Err(VlaError::Http(format!(
                "HTTP response exceeds max header count ({MAX_HTTP_HEADERS})"
            )));
        }
        if let Some((k, v)) = line.split_once(':') {
            if k.eq_ignore_ascii_case("content-length") {
                let parsed = v.trim().parse::<usize>().map_err(|_| {
                    VlaError::Http(format!("invalid Content-Length header: {:?}", v.trim()))
                })?;
                if parsed > max_response_bytes {
                    return Err(VlaError::Http(format!(
                        "Content-Length {parsed} exceeds max VLA response size {max_response_bytes}"
                    )));
                }
                content_length = Some(parsed);
            } else if k.eq_ignore_ascii_case("transfer-encoding")
                && v.to_ascii_lowercase().contains("chunked")
            {
                is_chunked = true;
            }
        }
    }

    let body_bytes = if is_chunked {
        read_chunked_body(reader, max_response_bytes)?
    } else if let Some(len) = content_length {
        if len > max_response_bytes {
            return Err(VlaError::Http(format!(
                "Content-Length {len} exceeds max VLA response size {max_response_bytes}"
            )));
        }
        let mut buf = vec![0u8; len];
        reader.read_exact(&mut buf)?;
        buf
    } else {
        let mut buf = Vec::new();
        reader
            .by_ref()
            .take((max_response_bytes as u64) + 1)
            .read_to_end(&mut buf)?;
        if buf.len() > max_response_bytes {
            return Err(VlaError::Http(format!(
                "HTTP response body exceeds max VLA response size {max_response_bytes}"
            )));
        }
        buf
    };

    let body_str = String::from_utf8_lossy(&body_bytes).into_owned();
    Ok((status_code, body_str))
}

fn read_chunked_body<R: BufRead>(
    reader: &mut R,
    max_response_bytes: usize,
) -> Result<Vec<u8>, VlaError> {
    let mut out = Vec::new();
    loop {
        let size_line = read_bounded_line(reader, MAX_HTTP_LINE_BYTES)?;
        if size_line.is_empty() {
            break;
        }
        let hex_str = size_line.trim().split(';').next().unwrap_or("0").trim();
        let chunk_len = usize::from_str_radix(hex_str, 16)
            .map_err(|e| VlaError::Http(format!("invalid chunk size '{hex_str}': {e}")))?;
        if chunk_len == 0 {
            let _ = read_bounded_line(reader, MAX_HTTP_LINE_BYTES);
            break;
        }
        let start = out.len();
        let new_len = start
            .checked_add(chunk_len)
            .ok_or_else(|| VlaError::Http("chunked HTTP response length overflow".into()))?;
        if new_len > max_response_bytes {
            return Err(VlaError::Http(format!(
                "chunked HTTP response length {new_len} exceeds max VLA response size {max_response_bytes}"
            )));
        }
        out.resize(new_len, 0);
        reader.read_exact(&mut out[start..])?;
        let mut crlf = [0u8; 2];
        let _ = reader.read_exact(&mut crlf);
    }
    Ok(out)
}

/// Action-chunk receding-horizon queue with explicit `reset_action_chunk=true` handoff semantics.
#[derive(Debug, Clone)]
pub struct ActionChunkQueue {
    client: VlaHttpClient,
    chunk_size: usize,
    instruction: String,
    actions: Vec<Vec<f64>>,
    grippers: Vec<f64>,
    idx: usize,
    pending_reset: bool,
    pub vla_calls: u64,
    pub reset_count: u64,
    pub last_rtt_ms: f64,
    pub last_chunk_id: Option<String>,
}

impl ActionChunkQueue {
    pub fn new(client: VlaHttpClient, chunk_size: usize, instruction: impl Into<String>) -> Self {
        Self {
            client,
            chunk_size: chunk_size.max(1),
            instruction: instruction.into(),
            actions: Vec::new(),
            grippers: Vec::new(),
            idx: 0,
            pending_reset: false,
            vla_calls: 0,
            reset_count: 0,
            last_rtt_ms: 0.0,
            last_chunk_id: None,
        }
    }

    pub fn chunk_len(&self) -> usize {
        self.actions.len().max(1)
    }

    pub fn chunk_idx(&self) -> usize {
        self.idx
    }

    /// Flush cached actions and mark `reset_action_chunk=true` for the next VLA inference
    /// (called on `HUMAN_TAKEOVER` / `HANDOFF_BLENDING` transitions per PRD §4.3).
    pub fn invalidate_and_reset(&mut self, notify_server: bool) -> Result<(), VlaError> {
        self.actions.clear();
        self.grippers.clear();
        self.idx = 0;
        self.pending_reset = true;
        self.reset_count += 1;
        if notify_server {
            let _ = self.client.reset()?;
        }
        Ok(())
    }

    /// Pop the next `(q_target, gripper_target)` from the active action chunk, transparently
    /// querying `POST /act` whenever the chunk is exhausted or `invalidate_and_reset()` was called.
    #[allow(clippy::too_many_arguments)]
    pub fn next_action(
        &mut self,
        control_step: u64,
        control_state: &str,
        qpos: &[f64],
        qvel: &[f64],
        ee_pose: [f64; 7],
        gripper: f64,
        target_pos: Option<[f64; 3]>,
        cameras: Option<Value>,
    ) -> Result<(Vec<f64>, f64), VlaError> {
        if self.pending_reset || self.idx >= self.actions.len() {
            let reset_flag = self.pending_reset;
            let mut proprio = json!({
                "qpos": qpos,
                "qvel": qvel,
                "ee_pose": ee_pose,
                "gripper": gripper,
            });
            if let Some(tp) = target_pos {
                if let Some(obj) = proprio.as_object_mut() {
                    obj.insert("target_pos".to_string(), json!(tp));
                }
            }
            let req = VlaObservationRequest {
                step: control_step,
                chunk_size: self.chunk_size,
                control_mode: "joint_pos".to_string(),
                control_state: control_state.to_string(),
                reset_action_chunk: reset_flag,
                instruction: self.instruction.clone(),
                proprio,
                cameras,
            };
            let (chunk, rtt_ms) = self.client.act(&req)?;
            if reset_flag && !chunk.reset_acknowledged {
                return Err(VlaError::Http(
                    "VLA server did not acknowledge reset_action_chunk=true".into(),
                ));
            }
            self.actions = chunk.actions;
            self.grippers = chunk.gripper;
            self.idx = 0;
            self.pending_reset = false;
            self.vla_calls += 1;
            self.last_rtt_ms = rtt_ms;
            self.last_chunk_id = Some(chunk.chunk_id);
        }

        let q_target = self
            .actions
            .get(self.idx)
            .cloned()
            .unwrap_or_else(|| qpos.to_vec());
        let grip = self.grippers.get(self.idx).copied().unwrap_or(gripper);
        self.idx += 1;
        Ok((q_target, grip))
    }
}
