// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! High-frequency `ACTB` v1 Policy Bridge server supporting UDS, TCP (`TCP_NODELAY`), and
//! Binary WebSocket transports in both `lockstep` and `paced` clock modes.

use crate::protocol::{
    decode_action_cmd, encode_obs_frame_into, unpack_header, write_frame, ClockMode,
    ControlStateCode, CtrlEventPayload, DepthWireFormat, FrameHeader, HelloAckPayload,
    HelloPayload, ProtocolError, ResetAckPayload, ResetReqPayload, ACTB_HEADER_SIZE,
    MAX_ACTB_PAYLOAD_BYTES, MSG_ACTION_CMD, MSG_CTRL_EVENT, MSG_HELLO, MSG_HELLO_ACK,
    MSG_RESET_ACK, MSG_RESET_REQ,
};
use crate::rollout::{
    compute_trajectory_sha256, save_rollout_log, RobotActuatorMap, RolloutEvent, RolloutLog,
    StepDigest,
};
use actua_kernel::{
    blend_handoff_action, compute_spring_damper_force, HandoffBlendCurve, Perturbation, SceneSpec,
    SimKernel, SpringDamperParams,
};
use actua_mj::{DragIkConfig, DragIkTarget, MuJoCoKernel};
use actua_render::{RgbdCamera, RgbdFrame, RgbdRenderer, SceneGeometry};
use actua_timeline::{
    ActorKind, ArbiterState, InterventionEvent, InterventionKind, InterventionPayload,
    TimelineStore, DEFAULT_HANDOFF_BLENDING_MS,
};
use futures_util::{SinkExt, StreamExt};
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener};
#[cfg(unix)]
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
#[cfg(unix)]
use std::os::unix::net::UnixListener;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use tokio::net::TcpListener as TokioTcpListener;
use tokio_tungstenite::tungstenite::handshake::server::{ErrorResponse, Request, Response};
use tokio_tungstenite::tungstenite::http::StatusCode;
use tokio_tungstenite::tungstenite::protocol::WebSocketConfig;
use tokio_tungstenite::tungstenite::Message as WsMessage;

const SYNC_SOCKET_READ_TIMEOUT: Duration = Duration::from_millis(100);
const STATS_PUBLISH_INTERVAL: Duration = Duration::from_millis(200);
const LATENCY_WINDOW_CAP: usize = 256;

/// Real-time external arbitration command injected into a live `PolicyBridgeServer`.
#[derive(Debug, Clone)]
pub enum BridgeArbiterCommand {
    /// Engage `HUMAN_TAKEOVER`, flushing policy action chunks & entering Shadow Observe.
    StartTakeover { reason: Option<String> },
    /// Command explicit joint targets during `HUMAN_TAKEOVER`.
    SetHumanJointTarget { q_target: Vec<f64>, gripper: f64 },
    /// Solve 6-DoF DLS Drag-IK live during `HUMAN_TAKEOVER`.
    SetHumanDragIk {
        site_name: String,
        target_pos: [f64; 3],
        target_quat_wxyz: Option<[f64; 4]>,
        gripper: f64,
    },
    /// Apply a deterministic virtual spring-damper perturbation on an environment body.
    ApplySpringDrag {
        entity: String,
        target_pos: [f64; 3],
        kp: f64,
        kd: f64,
        max_force_n: f64,
        duration_steps: u64,
    },
    /// Transition `HUMAN_TAKEOVER -> HANDOFF_BLENDING` (clamped 100..=500ms, default 200ms)
    /// with mandatory `reset_action_chunk = true` broadcast to connected policy clients.
    StartHandoff { blend_duration_ms: f64 },
    /// Emergency stop (`FAULT_ESTOP`).
    FaultEstop { reason: String },
    /// Clear `FAULT_ESTOP` back to `POLICY_AUTONOMOUS`.
    ClearEstop,
}

/// Thread-safe handle allowing Studio / tests to drive 7-state arbitration on a live Policy Bridge.
#[derive(Debug, Clone, Default)]
pub struct BridgeArbiterHandle {
    queue: Arc<Mutex<VecDeque<BridgeArbiterCommand>>>,
}

impl BridgeArbiterHandle {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&self, cmd: BridgeArbiterCommand) {
        if let Ok(mut q) = self.queue.lock() {
            q.push_back(cmd);
        }
    }

    pub fn start_takeover(&self, reason: Option<String>) {
        self.push(BridgeArbiterCommand::StartTakeover { reason });
    }

    pub fn set_human_joint_target(&self, q_target: Vec<f64>, gripper: f64) {
        self.push(BridgeArbiterCommand::SetHumanJointTarget { q_target, gripper });
    }

    pub fn set_human_drag_ik(
        &self,
        site_name: impl Into<String>,
        target_pos: [f64; 3],
        target_quat_wxyz: Option<[f64; 4]>,
        gripper: f64,
    ) {
        self.push(BridgeArbiterCommand::SetHumanDragIk {
            site_name: site_name.into(),
            target_pos,
            target_quat_wxyz,
            gripper,
        });
    }

    pub fn apply_spring_drag(
        &self,
        entity: impl Into<String>,
        target_pos: [f64; 3],
        kp: f64,
        kd: f64,
        max_force_n: f64,
        duration_steps: u64,
    ) {
        self.push(BridgeArbiterCommand::ApplySpringDrag {
            entity: entity.into(),
            target_pos,
            kp,
            kd,
            max_force_n,
            duration_steps,
        });
    }

    pub fn start_handoff(&self, blend_duration_ms: f64) {
        self.push(BridgeArbiterCommand::StartHandoff { blend_duration_ms });
    }

    fn drain(&self) -> Vec<BridgeArbiterCommand> {
        if let Ok(mut q) = self.queue.lock() {
            q.drain(..).collect()
        } else {
            Vec::new()
        }
    }
}

/// Runtime configuration for `PolicyBridgeServer`.
#[derive(Debug, Clone)]
pub struct BridgeConfig {
    pub dsl_source: String,
    pub scene: SceneSpec,
    pub clock_mode: ClockMode,
    pub target_hz: f64,
    pub depth_format: DepthWireFormat,
    /// Optional fixed observation DOF count (defaults to 7 for ACTB v1 compatibility with 7-DOF clients).
    pub obs_dof: usize,
    /// Optional path to write a deterministic `RolloutLog` JSON upon session completion.
    pub record_log_path: Option<PathBuf>,
    /// Optional maximum number of connections before exiting cleanly (`None` = serve until stopped).
    pub max_connections: Option<usize>,
    /// Shared arbiter command queue enabling live human takeover / Shadow Observe / handoff blending.
    pub arbiter: BridgeArbiterHandle,
}

impl BridgeConfig {
    pub fn from_scene(dsl_source: impl Into<String>, scene: SceneSpec) -> Self {
        let target_hz = scene.world.control_rate_hz.unwrap_or(50.0);
        Self {
            dsl_source: dsl_source.into(),
            scene,
            clock_mode: ClockMode::Lockstep,
            target_hz,
            depth_format: DepthWireFormat::Depth16,
            obs_dof: 7,
            record_log_path: None,
            max_connections: None,
            arbiter: BridgeArbiterHandle::new(),
        }
    }
}

/// Live telemetry snapshot of the Policy Bridge (consumed by `actua-server` `policy_status` frame).
#[derive(Debug, Clone, Default)]
pub struct BridgeStats {
    pub policy_name: String,
    pub connected: bool,
    pub control_hz: f64,
    pub p99_latency_ms: f64,
    pub clock_mode: String,
    pub control_state: String,
    pub action_chunk_len: usize,
    pub action_chunk_idx: usize,
    pub reset_action_chunk_count: u64,
    pub shadowed_action_count: u64,
    pub total_steps: u64,
}

/// Handle to a running background UDS or TCP `PolicyBridgeServer`.
pub struct RunningBridgeServer {
    pub endpoint: String,
    pub transport: String,
    pub stats: Arc<Mutex<BridgeStats>>,
    pub arbiter: BridgeArbiterHandle,
    stop_flag: Arc<AtomicBool>,
    finished_flag: Arc<AtomicBool>,
    join_handle: Option<thread::JoinHandle<()>>,
    #[cfg(unix)]
    uds_cleanup_path: Option<PathBuf>,
}

impl RunningBridgeServer {
    /// Returns `true` once the background accept loop has terminated (e.g., after reaching
    /// `max_connections` or after `stop()` was called).
    pub fn is_finished(&self) -> bool {
        self.finished_flag.load(Ordering::SeqCst)
    }

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        // Nudge listener accept loop cleanly only if it is still running.
        if !self.is_finished() {
            if self.transport == "tcp" {
                let _ = std::net::TcpStream::connect(&self.endpoint);
            }
            #[cfg(unix)]
            if self.transport == "uds" {
                let _ = std::os::unix::net::UnixStream::connect(&self.endpoint);
            }
        }
        if let Some(h) = self.join_handle.take() {
            let _ = h.join();
        }
        #[cfg(unix)]
        if let Some(ref p) = self.uds_cleanup_path {
            if let Ok(meta) = std::fs::symlink_metadata(p) {
                if meta.file_type().is_socket() {
                    let _ = std::fs::remove_file(p);
                }
            }
        }
    }

    pub fn snapshot_stats(&self) -> BridgeStats {
        self.stats.lock().map(|g| g.clone()).unwrap_or_default()
    }
}

impl Drop for RunningBridgeServer {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Spawn a native blocking-I/O TCP `ACTB` v1 Policy Bridge server (`TCP_NODELAY` enabled).
pub fn spawn_tcp_bridge(
    bind_addr: &str,
    config: BridgeConfig,
) -> Result<RunningBridgeServer, std::io::Error> {
    let listener = TcpListener::bind(bind_addr)?;
    let local_addr: SocketAddr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    let stop_flag = Arc::new(AtomicBool::new(false));
    let finished_flag = Arc::new(AtomicBool::new(false));
    let stats = Arc::new(Mutex::new(BridgeStats {
        policy_name: "actua-bridge".to_string(),
        clock_mode: config.clock_mode.as_str().to_string(),
        action_chunk_len: 1,
        ..Default::default()
    }));

    let stop_bg = Arc::clone(&stop_flag);
    let finished_bg = Arc::clone(&finished_flag);
    let stats_bg = Arc::clone(&stats);
    let arbiter_ret = config.arbiter.clone();
    let cfg = Arc::new(config);

    let handle = thread::spawn(move || {
        let mut handled = 0usize;
        while !stop_bg.load(Ordering::SeqCst) {
            match listener.accept() {
                Ok((stream, _)) => {
                    if stop_bg.load(Ordering::SeqCst) {
                        break;
                    }
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_nodelay(true);
                    let _ = stream.set_read_timeout(Some(SYNC_SOCKET_READ_TIMEOUT));
                    let _ = handle_sync_connection(stream, &cfg, &stop_bg, &stats_bg, handled);
                    handled += 1;
                    if let Some(max_c) = cfg.max_connections {
                        if handled >= max_c {
                            break;
                        }
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(2));
                }
                Err(_) => break,
            }
        }
        finished_bg.store(true, Ordering::SeqCst);
    });

    Ok(RunningBridgeServer {
        endpoint: local_addr.to_string(),
        transport: "tcp".to_string(),
        stats,
        arbiter: arbiter_ret,
        stop_flag,
        finished_flag,
        join_handle: Some(handle),
        #[cfg(unix)]
        uds_cleanup_path: None,
    })
}

/// Spawn a native blocking-I/O Unix Domain Socket `ACTB` v1 Policy Bridge server.
#[cfg(unix)]
pub fn spawn_uds_bridge(
    sock_path: impl Into<PathBuf>,
    config: BridgeConfig,
) -> Result<RunningBridgeServer, std::io::Error> {
    let sock_path = sock_path.into();
    if let Some(parent) = sock_path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    match std::fs::symlink_metadata(&sock_path) {
        Ok(meta) => {
            if meta.file_type().is_socket() {
                std::fs::remove_file(&sock_path)?;
            } else {
                return Err(io::Error::new(
                    io::ErrorKind::AlreadyExists,
                    format!(
                        "refusing to unlink non-socket path '{}' (file type is not a Unix domain socket)",
                        sock_path.display()
                    ),
                ));
            }
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    let listener = UnixListener::bind(&sock_path)?;
    std::fs::set_permissions(&sock_path, std::fs::Permissions::from_mode(0o600))?;
    listener.set_nonblocking(true)?;
    let endpoint = sock_path.to_string_lossy().into_owned();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let finished_flag = Arc::new(AtomicBool::new(false));
    let stats = Arc::new(Mutex::new(BridgeStats {
        policy_name: "actua-bridge".to_string(),
        clock_mode: config.clock_mode.as_str().to_string(),
        action_chunk_len: 1,
        ..Default::default()
    }));

    let stop_bg = Arc::clone(&stop_flag);
    let finished_bg = Arc::clone(&finished_flag);
    let stats_bg = Arc::clone(&stats);
    let arbiter_ret = config.arbiter.clone();
    let cfg = Arc::new(config);

    let handle = thread::spawn(move || {
        let mut handled = 0usize;
        while !stop_bg.load(Ordering::SeqCst) {
            match listener.accept() {
                Ok((stream, _)) => {
                    if stop_bg.load(Ordering::SeqCst) {
                        break;
                    }
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_read_timeout(Some(SYNC_SOCKET_READ_TIMEOUT));
                    let _ = handle_sync_connection(stream, &cfg, &stop_bg, &stats_bg, handled);
                    handled += 1;
                    if let Some(max_c) = cfg.max_connections {
                        if handled >= max_c {
                            break;
                        }
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(2));
                }
                Err(_) => break,
            }
        }
        finished_bg.store(true, Ordering::SeqCst);
    });

    Ok(RunningBridgeServer {
        endpoint,
        transport: "uds".to_string(),
        stats,
        arbiter: arbiter_ret,
        stop_flag,
        finished_flag,
        join_handle: Some(handle),
        uds_cleanup_path: Some(sock_path),
    })
}

/// On non-Unix platforms (such as Windows), Unix Domain Sockets are not supported.
/// Returns `io::ErrorKind::Unsupported` with guidance to use TCP (`127.0.0.1`) or WebSocket transport.
#[cfg(not(unix))]
pub fn spawn_uds_bridge(
    sock_path: impl Into<PathBuf>,
    _config: BridgeConfig,
) -> Result<RunningBridgeServer, std::io::Error> {
    let sock_path = sock_path.into();
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        format!(
            "Unix domain sockets (--uds '{}') are not supported on this platform; use --tcp 127.0.0.1:<port> or Binary WebSocket transport instead",
            sock_path.display()
        ),
    ))
}

/// Returns `true` iff `origin` is a strict localhost `http://` or `https://` origin.
fn is_allowed_local_origin(origin: &str) -> bool {
    let trimmed = origin.trim();
    let rest = if let Some(r) = trimmed.strip_prefix("http://") {
        r
    } else if let Some(r) = trimmed.strip_prefix("https://") {
        r
    } else {
        return false;
    };
    if rest.is_empty() || rest.contains('/') || rest.contains('?') || rest.contains('#') {
        return false;
    }
    if let Some(after_v6) = rest.strip_prefix("[::1]") {
        return after_v6.is_empty()
            || after_v6
                .strip_prefix(':')
                .is_some_and(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()));
    }
    let (host, port_opt) = match rest.rsplit_once(':') {
        Some((h, p)) => (h, Some(p)),
        None => (rest, None),
    };
    if host != "localhost" && host != "127.0.0.1" {
        return false;
    }
    match port_opt {
        None => true,
        Some(p) => !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()),
    }
}

/// Serve a Binary WebSocket `ACTB` v1 Policy Bridge endpoint (e.g. `ws://127.0.0.1:0`).
pub async fn spawn_ws_bridge(
    bind_addr: &str,
    config: BridgeConfig,
) -> Result<(SocketAddr, tokio::sync::watch::Sender<bool>), std::io::Error> {
    let listener = TokioTcpListener::bind(bind_addr).await?;
    let addr = listener.local_addr()?;
    let (shutdown_tx, mut shutdown_rx) = tokio::sync::watch::channel(false);
    let cfg = Arc::new(config);
    let conn_counter = Arc::new(AtomicUsize::new(0));

    tokio::spawn(async move {
        loop {
            tokio::select! {
                _ = shutdown_rx.changed() => {
                    if *shutdown_rx.borrow() {
                        break;
                    }
                }
                accept_res = listener.accept() => {
                    let Ok((stream, _)) = accept_res else { break; };
                    let _ = stream.set_nodelay(true);
                    let cfg_conn = Arc::clone(&cfg);
                    let conn_idx = conn_counter.fetch_add(1, Ordering::SeqCst);
                    tokio::spawn(async move {
                        let ws_cfg = WebSocketConfig {
                            max_message_size: Some(MAX_ACTB_PAYLOAD_BYTES + ACTB_HEADER_SIZE + 64),
                            max_frame_size: Some(MAX_ACTB_PAYLOAD_BYTES + ACTB_HEADER_SIZE + 64),
                            ..Default::default()
                        };
                        let origin_callback = |req: &Request, resp: Response| -> Result<Response, ErrorResponse> {
                            if let Some(origin_val) = req.headers().get("origin") {
                                let allowed = origin_val
                                    .to_str()
                                    .map(is_allowed_local_origin)
                                    .unwrap_or(false);
                                if !allowed {
                                    let err = tokio_tungstenite::tungstenite::http::Response::builder()
                                        .status(StatusCode::FORBIDDEN)
                                        .body(Some("Forbidden Origin".to_string()))
                                        .expect("valid HTTP 403 response");
                                    return Err(err);
                                }
                            }
                            Ok(resp)
                        };
                        let Ok(ws) = tokio_tungstenite::accept_hdr_async_with_config(
                            stream,
                            origin_callback,
                            Some(ws_cfg),
                        )
                        .await else {
                            return;
                        };
                        let _ = handle_ws_connection(ws, &cfg_conn, conn_idx).await;
                    });
                }
            }
        }
    });

    Ok((addr, shutdown_tx))
}

struct BridgeConnectionState {
    kernel: MuJoCoKernel,
    store: TimelineStore,
    act_map: RobotActuatorMap,
    renderer: Option<RgbdRenderer>,
    requested_cameras: Vec<String>,
    clock_mode: ClockMode,
    depth_format: DepthWireFormat,
    control_period_steps: u64,
    obs_dof: usize,
    dt_ns: u64,
    seed: u64,
    record_events: Option<Vec<RolloutEvent>>,
    record_digests: Option<Vec<StepDigest>>,
    qpos_scratch: Vec<f64>,
    qvel_scratch: Vec<f64>,
    qfrc_scratch: Vec<f64>,
    tx_buf: Vec<u8>,
    frame_scratch: Vec<RgbdFrame>,
    latencies_ms: VecDeque<f64>,
    pending_action_chunk: VecDeque<(Vec<f64>, f64)>,
    last_action: (Vec<f64>, f64),
    active_chunk_len: usize,
    active_chunk_idx: usize,
    reset_action_chunk_count: u64,
    shadowed_action_count: u64,
    control_step: u64,
    sim_step: u64,
    arbiter_state: ArbiterState,
    human_override: Option<(Vec<f64>, f64)>,
    handoff_start_qpos: Vec<f64>,
    handoff_start_gripper: f64,
    handoff_elapsed_ms: f64,
    handoff_total_ms: f64,
    active_spring_drag: Option<(String, SpringDamperParams, u64)>,
    outbound_ctrl_events: VecDeque<CtrlEventPayload>,
}

impl BridgeConnectionState {
    fn new(config: &BridgeConfig, hello: &HelloPayload) -> Result<Self, ProtocolError> {
        let mut kernel = MuJoCoKernel::from_scene(&config.scene)
            .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
        let prov = kernel.provenance();
        let dt_ns = config.scene.world.dt_ns();
        let dt_s = config.scene.world.dt_s;
        let control_period_steps =
            ((1.0 / config.target_hz.max(1.0)) / dt_s).round().max(1.0) as u64;

        let mut store = TimelineStore::new(32, 250);
        let root = store.register_root(&config.dsl_source, config.scene.clone(), &prov);
        store
            .init_branch("main", root, config.scene.world.seed, &mut kernel)
            .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;

        let act_map = RobotActuatorMap::from_scene_and_kernel(&config.scene, &kernel)
            .with_mujoco_fast_indices(&kernel);
        let obs_dof = config.obs_dof.max(act_map.arm_joint_names.len()).max(1);

        let clock_mode = ClockMode::parse(&hello.clock_mode).unwrap_or(config.clock_mode);
        let depth_format = hello
            .depth_format
            .as_deref()
            .and_then(DepthWireFormat::parse)
            .unwrap_or(config.depth_format);

        let renderer = if hello.requested_cameras.is_empty() {
            None
        } else {
            Some(RgbdRenderer::new())
        };

        let record_enabled = config.record_log_path.is_some();

        Ok(Self {
            kernel,
            store,
            act_map,
            renderer,
            requested_cameras: hello.requested_cameras.clone(),
            clock_mode,
            depth_format,
            control_period_steps,
            obs_dof,
            dt_ns,
            seed: config.scene.world.seed,
            record_events: record_enabled.then(Vec::new),
            record_digests: record_enabled.then(Vec::new),
            qpos_scratch: vec![0.0; obs_dof],
            qvel_scratch: vec![0.0; obs_dof],
            qfrc_scratch: vec![0.0; obs_dof],
            tx_buf: Vec::with_capacity(512 * 1024),
            frame_scratch: Vec::with_capacity(hello.requested_cameras.len()),
            latencies_ms: VecDeque::with_capacity(LATENCY_WINDOW_CAP),
            pending_action_chunk: VecDeque::new(),
            last_action: (vec![0.0; obs_dof], 1.0),
            active_chunk_len: 1,
            active_chunk_idx: 0,
            reset_action_chunk_count: 0,
            shadowed_action_count: 0,
            control_step: 0,
            sim_step: 0,
            arbiter_state: ArbiterState::PolicyAutonomous,
            human_override: None,
            handoff_start_qpos: vec![0.0; obs_dof],
            handoff_start_gripper: 1.0,
            handoff_elapsed_ms: 0.0,
            handoff_total_ms: DEFAULT_HANDOFF_BLENDING_MS,
            active_spring_drag: None,
            outbound_ctrl_events: VecDeque::new(),
        })
    }

    fn build_hello_ack(&self) -> HelloAckPayload {
        let mut dof_names: Vec<String> = self.act_map.arm_joint_names.clone();
        while dof_names.len() < self.obs_dof {
            dof_names.push(format!("aux_joint_{}", dof_names.len()));
        }
        let jstates = self.kernel.joint_states();
        let action_limits: Vec<[f64; 2]> = dof_names
            .iter()
            .map(|n| {
                jstates
                    .iter()
                    .find(|j| j.name == *n)
                    .map(|j| {
                        if j.limited {
                            j.range
                        } else {
                            [-std::f64::consts::PI, std::f64::consts::PI]
                        }
                    })
                    .unwrap_or([-std::f64::consts::PI, std::f64::consts::PI])
            })
            .collect();

        HelloAckPayload {
            session_id: "actua-bridge-01".to_string(),
            branch: "main".to_string(),
            dt_ns: self.dt_ns,
            control_period_steps: self.control_period_steps,
            dof_names,
            action_limits,
            cameras: self.requested_cameras.clone(),
            clock_mode: self.clock_mode.as_str().to_string(),
            depth_format: self.depth_format.as_str().to_string(),
        }
    }

    fn control_state_code(&self) -> ControlStateCode {
        match self.arbiter_state {
            ArbiterState::Idle => ControlStateCode::Idle,
            ArbiterState::PolicyAutonomous => ControlStateCode::PolicyAutonomous,
            ArbiterState::PolicyUnderPerturbation => ControlStateCode::PolicyUnderPerturbation,
            ArbiterState::HumanPausedEdit => ControlStateCode::HumanPausedEdit,
            ArbiterState::HumanTakeover => ControlStateCode::HumanTakeover,
            ArbiterState::HandoffBlending { .. } => ControlStateCode::HandoffBlending,
            ArbiterState::FaultEstop => ControlStateCode::FaultEstop,
        }
    }

    fn drain_external_arbiter_commands(&mut self, handle: &BridgeArbiterHandle) {
        let cmds = handle.drain();
        if cmds.is_empty() {
            return;
        }
        let (_, cur_grip) = self.act_map.read_proprio_fast_into(
            &self.kernel,
            &mut self.qpos_scratch,
            &mut self.qvel_scratch,
            &mut self.qfrc_scratch,
        );
        for cmd in cmds {
            match cmd {
                BridgeArbiterCommand::StartTakeover { reason } => {
                    if let Ok(next) = self
                        .arbiter_state
                        .transition(ArbiterState::HumanTakeover, true)
                    {
                        self.arbiter_state = next;
                        self.clear_action_chunk();
                        self.human_override = Some((self.qpos_scratch.clone(), cur_grip));
                        self.outbound_ctrl_events.push_back(CtrlEventPayload {
                            event_kind: "control_state_change".to_string(),
                            new_state: Some("HUMAN_TAKEOVER".to_string()),
                            reason: reason.or_else(|| Some("human_takeover_engaged".to_string())),
                            reset_action_chunk: true,
                            sim_step: self.sim_step,
                        });
                    }
                }
                BridgeArbiterCommand::SetHumanJointTarget { q_target, gripper } => {
                    let g = if gripper.is_finite() {
                        gripper.clamp(0.0, 1.0)
                    } else {
                        cur_grip
                    };
                    self.human_override = Some((q_target, g));
                }
                BridgeArbiterCommand::SetHumanDragIk {
                    site_name,
                    target_pos,
                    target_quat_wxyz,
                    gripper,
                } => {
                    let target = DragIkTarget {
                        site_name,
                        target_pos,
                        target_quat_wxyz,
                        arm_joints: self.act_map.arm_joint_names.clone(),
                    };
                    let dt_s = (self.dt_ns as f64) * 1e-9 * (self.control_period_steps as f64);
                    let cfg = DragIkConfig {
                        step_dt_s: Some(dt_s.max(0.002)),
                        max_iterations: 4,
                        ..DragIkConfig::default()
                    };
                    if let Ok(sol) = self.kernel.solve_drag_ik(&target, &cfg) {
                        let mut q_full = self.qpos_scratch.clone();
                        for (i, &v) in sol.q_target.iter().enumerate() {
                            if i < q_full.len() {
                                q_full[i] = v;
                            }
                        }
                        let g = if gripper.is_finite() {
                            gripper.clamp(0.0, 1.0)
                        } else {
                            cur_grip
                        };
                        self.human_override = Some((q_full, g));
                    }
                }
                BridgeArbiterCommand::ApplySpringDrag {
                    entity,
                    target_pos,
                    kp,
                    kd,
                    max_force_n,
                    duration_steps,
                } => {
                    if let Ok(params) = SpringDamperParams::new(target_pos, kp, kd, max_force_n) {
                        let clear_step = self.sim_step.saturating_add(duration_steps.max(1));
                        self.active_spring_drag = Some((entity, params, clear_step));
                        if self.arbiter_state == ArbiterState::PolicyAutonomous {
                            self.arbiter_state = ArbiterState::PolicyUnderPerturbation;
                            self.outbound_ctrl_events.push_back(CtrlEventPayload {
                                event_kind: "control_state_change".to_string(),
                                new_state: Some("POLICY_UNDER_PERTURBATION".to_string()),
                                reason: Some("human_spring_drag".to_string()),
                                reset_action_chunk: false,
                                sim_step: self.sim_step,
                            });
                        }
                    }
                }
                BridgeArbiterCommand::StartHandoff { blend_duration_ms } => {
                    let target_state = ArbiterState::handoff_blending(blend_duration_ms);
                    if let Ok(next) = self.arbiter_state.transition(target_state, true) {
                        let total_ms = match next {
                            ArbiterState::HandoffBlending { total_ms, .. } => total_ms,
                            _ => DEFAULT_HANDOFF_BLENDING_MS,
                        };
                        self.arbiter_state = next;
                        self.clear_action_chunk();
                        let (start_q, start_g) = self
                            .human_override
                            .clone()
                            .unwrap_or_else(|| (self.qpos_scratch.clone(), cur_grip));
                        self.handoff_start_qpos = start_q;
                        self.handoff_start_gripper = start_g;
                        self.handoff_elapsed_ms = 0.0;
                        self.handoff_total_ms = total_ms;
                        self.outbound_ctrl_events.push_back(CtrlEventPayload {
                            event_kind: "handoff_ready".to_string(),
                            new_state: Some("HANDOFF_BLENDING".to_string()),
                            reason: Some(format!("handoff_blending_{:.0}ms", total_ms)),
                            reset_action_chunk: true,
                            sim_step: self.sim_step,
                        });
                    }
                }
                BridgeArbiterCommand::FaultEstop { reason } => {
                    self.arbiter_state = ArbiterState::FaultEstop;
                    self.clear_action_chunk();
                    self.outbound_ctrl_events.push_back(CtrlEventPayload {
                        event_kind: "control_state_change".to_string(),
                        new_state: Some("FAULT_ESTOP".to_string()),
                        reason: Some(reason),
                        reset_action_chunk: true,
                        sim_step: self.sim_step,
                    });
                }
                BridgeArbiterCommand::ClearEstop => {
                    if self.arbiter_state == ArbiterState::FaultEstop {
                        self.arbiter_state = ArbiterState::PolicyAutonomous;
                        self.outbound_ctrl_events.push_back(CtrlEventPayload {
                            event_kind: "control_state_change".to_string(),
                            new_state: Some("POLICY_AUTONOMOUS".to_string()),
                            reason: Some("estop_cleared".to_string()),
                            reset_action_chunk: true,
                            sim_step: self.sim_step,
                        });
                    }
                }
            }
        }
    }

    fn encode_current_obs(&mut self) {
        let sim_step = self.sim_step;
        let sim_time_ns = sim_step * self.dt_ns;
        let (ee_pose, gripper) = self.act_map.read_proprio_fast_into(
            &self.kernel,
            &mut self.qpos_scratch,
            &mut self.qvel_scratch,
            &mut self.qfrc_scratch,
        );

        self.frame_scratch.clear();
        if let Some(ref mut renderer) = self.renderer {
            let snap = self.kernel.render_snapshot();
            let geom = SceneGeometry::from_snapshot_policy_fast(&snap);
            for req_name in &self.requested_cameras {
                if let Some(ext) = snap.cameras.iter().find(|c| {
                    c.name == *req_name
                        || (*req_name == "wrist" && c.name == "cam_wrist")
                        || (*req_name == "third_person" && c.name == "cam_front")
                }) {
                    let mut cam = RgbdCamera::from_extrinsics(ext);
                    cam.render_seg = false; // Hot path skips unused seg buffer
                    self.frame_scratch
                        .push(renderer.render_geometry(&geom, &cam));
                }
            }
        }

        let wire_state = self.control_state_code();
        encode_obs_frame_into(
            &mut self.tx_buf,
            sim_step,
            sim_time_ns,
            wire_state,
            &self.qpos_scratch,
            &self.qvel_scratch,
            &self.qfrc_scratch,
            ee_pose,
            gripper,
            &self.frame_scratch,
            self.depth_format,
        );
    }

    fn record_latency(&mut self, lat_ms: f64) {
        if self.latencies_ms.len() >= LATENCY_WINDOW_CAP {
            self.latencies_ms.pop_front();
        }
        self.latencies_ms.push_back(lat_ms);
    }

    fn clear_action_chunk(&mut self) {
        self.pending_action_chunk.clear();
        self.active_chunk_len = 1;
        self.active_chunk_idx = 0;
        self.reset_action_chunk_count += 1;
    }

    fn step_with_action(
        &mut self,
        q_target: &[f64],
        grip: f64,
        actor_kind: ActorKind,
        actor_label: &str,
    ) -> Result<(), ProtocolError> {
        let sim_step_before = self.sim_step;
        let state_str = self.control_state_code().as_str().to_string();
        let is_human_intervention = matches!(
            self.arbiter_state,
            ArbiterState::HumanTakeover | ArbiterState::HandoffBlending { .. }
        ) || matches!(actor_kind, ActorKind::HumanTeleop);

        let active_drag_snapshot = self.active_spring_drag.clone();

        if self.record_events.is_some() {
            let mut tl_events = self.act_map.build_timeline_events(
                sim_step_before,
                actor_kind,
                q_target,
                grip,
                None,
                None,
                self.control_period_steps,
            );
            let mut drag_ent_out = None;
            let mut drag_tgt_out = None;
            let mut drag_kp_out = None;
            let mut drag_kd_out = None;
            let mut drag_mf_out = None;
            if let Some((ref ent, params, clear_step)) = active_drag_snapshot {
                if sim_step_before < clear_step {
                    let rem = (clear_step - sim_step_before).min(self.control_period_steps);
                    tl_events.push(InterventionEvent {
                        event_id: 0,
                        step: sim_step_before,
                        actor: ActorKind::HumanViewport,
                        kind: InterventionKind::DragForce,
                        entity: Some(ent.clone()),
                        payload: InterventionPayload::DragForce {
                            target_pos: params.target_pos,
                            kp: params.kp,
                            kd: params.kd,
                            max_force_n: params.max_force_n,
                            duration_steps: rem.max(1),
                        },
                    });
                    drag_ent_out = Some(ent.clone());
                    drag_tgt_out = Some(params.target_pos);
                    drag_kp_out = Some(params.kp);
                    drag_kd_out = Some(params.kd);
                    drag_mf_out = Some(params.max_force_n);
                }
            }
            self.store
                .advance_branch(
                    "main",
                    self.control_period_steps,
                    tl_events,
                    &mut self.kernel,
                )
                .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
            self.sim_step += self.control_period_steps;

            let sha = hex::encode(
                self.kernel
                    .capture_state()
                    .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?
                    .sha256(),
            );
            if let Some(ref mut evs) = self.record_events {
                evs.push(RolloutEvent {
                    control_step: self.control_step,
                    sim_step_before,
                    actor: actor_label.to_string(),
                    control_state: state_str.clone(),
                    is_human_intervention,
                    q_target: q_target.to_vec(),
                    gripper_target: grip,
                    human_drag_entity: drag_ent_out,
                    human_drag_force: None,
                    human_spring_target_pos: drag_tgt_out,
                    human_spring_kp: drag_kp_out,
                    human_spring_kd: drag_kd_out,
                    human_spring_max_force_n: drag_mf_out,
                });
            }
            if let Some(ref mut digs) = self.record_digests {
                digs.push(StepDigest {
                    sim_step: self.sim_step,
                    control_state: state_str,
                    state_sha256: sha,
                });
            }
        } else {
            // Ultra-low-latency direct stepping path (zero TimelineStore heap allocations per step)
            self.act_map
                .apply_controls_direct(&mut self.kernel, q_target, grip);
            for sub in 0..self.control_period_steps {
                let cur_s = sim_step_before + sub;
                if let Some((ref ent, params, clear_step)) = active_drag_snapshot {
                    if let Some(body) = self.kernel.resolve_body(ent) {
                        if cur_s < clear_step {
                            if let Some(bs) = self.kernel.body_state(ent) {
                                if let Ok(f) =
                                    compute_spring_damper_force(bs.pos, bs.lin_vel, params)
                                {
                                    let _ = self.kernel.apply_perturbation(
                                        &Perturbation::ApplyWrench {
                                            body,
                                            force: f,
                                            torque: [0.0; 3],
                                        },
                                    );
                                }
                            }
                        } else {
                            let _ = self
                                .kernel
                                .apply_perturbation(&Perturbation::ClearWrench { body });
                        }
                    }
                }
                self.kernel
                    .step()
                    .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
            }
            self.sim_step += self.control_period_steps;
        }

        // Clear expired spring drag & recover PolicyUnderPerturbation -> PolicyAutonomous
        if let Some((ref ent, _, clear_step)) = self.active_spring_drag {
            if self.sim_step >= clear_step {
                if let Some(body) = self.kernel.resolve_body(ent) {
                    let _ = self
                        .kernel
                        .apply_perturbation(&Perturbation::ClearWrench { body });
                }
                self.active_spring_drag = None;
                if self.arbiter_state.recover_from_perturbation() {
                    self.outbound_ctrl_events.push_back(CtrlEventPayload {
                        event_kind: "control_state_change".to_string(),
                        new_state: Some("POLICY_AUTONOMOUS".to_string()),
                        reason: Some("perturbation_recovered".to_string()),
                        reset_action_chunk: false,
                        sim_step: self.sim_step,
                    });
                }
            }
        }

        self.control_step += 1;
        Ok(())
    }

    fn apply_action_and_step(&mut self, payload: &[u8]) -> Result<(usize, usize), ProtocolError> {
        let cmd = decode_action_cmd(payload)?;

        // Shadow Observe during HUMAN_TAKEOVER: accept & shadow policy ACTION_CMD without
        // disconnecting, keep pending_action_chunk empty, and execute human Drag-IK/override target.
        if self.arbiter_state == ArbiterState::HumanTakeover {
            self.shadowed_action_count += 1;
            self.pending_action_chunk.clear();
            let (q_human, g_human) = self
                .human_override
                .clone()
                .unwrap_or_else(|| self.last_action.clone());
            self.step_with_action(&q_human, g_human, ActorKind::HumanTeleop, "human:teleop_ik")?;
            self.last_action = (q_human, g_human);
            self.active_chunk_len = 1;
            self.active_chunk_idx = 0;
            return Ok((1, 0));
        }

        // Resolve the raw incoming policy action (supports single-step, multi-step chunk, or continue tick)
        let (q_policy, grip_policy) = if cmd.chunk_len == 0 {
            if let Some((q_target, grip)) = self.pending_action_chunk.pop_front() {
                self.active_chunk_idx = (self.active_chunk_idx + 1).min(self.active_chunk_len);
                (q_target, grip)
            } else {
                self.last_action.clone()
            }
        } else {
            self.pending_action_chunk.clear();
            if cmd.actions.len() == 1 {
                self.active_chunk_len = 1;
                self.active_chunk_idx = 0;
                (
                    cmd.actions[0].clone(),
                    cmd.grippers.first().copied().unwrap_or(1.0),
                )
            } else {
                let mut iter = cmd.actions.into_iter().zip(cmd.grippers);
                let first = iter
                    .next()
                    .unwrap_or_else(|| (self.last_action.0.clone(), self.last_action.1));
                for (q_i, g_i) in iter {
                    self.pending_action_chunk.push_back((q_i, g_i));
                }
                self.active_chunk_len = (cmd.chunk_len as usize).max(1);
                self.active_chunk_idx = 1;
                first
            }
        };

        // Smooth C1 HANDOFF_BLENDING (default 200ms smoothstep 3t^2 - 2t^3) -> POLICY_AUTONOMOUS
        if let ArbiterState::HandoffBlending { total_ms, .. } = self.arbiter_state {
            let period_ms = (self.dt_ns as f64) * 1e-6 * (self.control_period_steps as f64);
            self.handoff_elapsed_ms += period_ms;
            let t = (self.handoff_elapsed_ms / total_ms.max(1.0)).clamp(0.0, 1.0);
            let (q_blend, g_blend) = blend_handoff_action(
                &self.handoff_start_qpos,
                self.handoff_start_gripper,
                &q_policy,
                grip_policy,
                t,
                HandoffBlendCurve::Smoothstep,
            );
            self.step_with_action(
                &q_blend,
                g_blend,
                ActorKind::Policy,
                "arbiter:handoff_blend",
            )?;
            self.last_action = (q_blend, g_blend);

            self.arbiter_state.step_countdown(period_ms);
            if self.arbiter_state == ArbiterState::PolicyAutonomous {
                self.human_override = None;
                self.outbound_ctrl_events.push_back(CtrlEventPayload {
                    event_kind: "control_state_change".to_string(),
                    new_state: Some("POLICY_AUTONOMOUS".to_string()),
                    reason: Some("handoff_blend_completed".to_string()),
                    reset_action_chunk: false,
                    sim_step: self.sim_step,
                });
            }
            return Ok((self.active_chunk_len, self.active_chunk_idx));
        }

        // Standard POLICY_AUTONOMOUS / POLICY_UNDER_PERTURBATION execution
        self.step_with_action(&q_policy, grip_policy, ActorKind::Policy, "policy:bridge")?;
        self.last_action = (q_policy, grip_policy);
        Ok((self.active_chunk_len, self.active_chunk_idx))
    }

    fn reset_kernel(
        &mut self,
        config: &BridgeConfig,
        req: &ResetReqPayload,
    ) -> Result<ResetAckPayload, ProtocolError> {
        let seed = req.seed.unwrap_or(config.scene.world.seed);
        let mut fresh_kernel = MuJoCoKernel::from_scene(&config.scene)
            .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
        let prov = fresh_kernel.provenance();
        let mut fresh_store = TimelineStore::new(32, 250);
        let root = fresh_store.register_root(&config.dsl_source, config.scene.clone(), &prov);
        fresh_store
            .init_branch("main", root, seed, &mut fresh_kernel)
            .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
        let state_sha256 = hex::encode(
            fresh_kernel
                .capture_state()
                .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?
                .sha256(),
        );
        self.kernel = fresh_kernel;
        self.store = fresh_store;
        self.act_map = RobotActuatorMap::from_scene_and_kernel(&config.scene, &self.kernel)
            .with_mujoco_fast_indices(&self.kernel);
        self.seed = seed;
        self.control_step = 0;
        self.sim_step = 0;
        self.arbiter_state = ArbiterState::PolicyAutonomous;
        self.human_override = None;
        self.active_spring_drag = None;
        self.outbound_ctrl_events.clear();
        self.pending_action_chunk.clear();
        self.active_chunk_len = 1;
        self.active_chunk_idx = 0;
        self.last_action = (vec![0.0; self.obs_dof], 1.0);
        if let Some(ref mut evs) = self.record_events {
            evs.clear();
        }
        if let Some(ref mut digs) = self.record_digests {
            digs.clear();
        }
        Ok(ResetAckPayload {
            ok: true,
            branch: req.branch.clone().unwrap_or_else(|| "main".to_string()),
            sim_step: 0,
            seed,
            state_sha256,
        })
    }

    fn flush_rollout_log(&self, config: &BridgeConfig, conn_idx: usize) {
        let Some(ref path) = config.record_log_path else {
            return;
        };
        let (Some(ref evs), Some(ref digs)) = (&self.record_events, &self.record_digests) else {
            return;
        };
        if evs.is_empty() {
            // Never overwrite an earlier recorded rollout log on a 0-step probe/disconnect.
            return;
        }
        let target_path = resolve_non_destructive_log_path(path, conn_idx);
        let log = RolloutLog {
            schema_version: 1,
            seed: self.seed,
            dt_s: config.scene.world.dt_s,
            control_period_steps: self.control_period_steps,
            control_steps: evs.len() as u64,
            vla_calls: 0,
            reset_action_chunk_events: self.reset_action_chunk_count,
            events: evs.clone(),
            step_digests: digs.clone(),
            trajectory_sha256: compute_trajectory_sha256(digs),
        };
        let _ = save_rollout_log(&log, &target_path);
    }
}

fn resolve_non_destructive_log_path(base: &Path, conn_idx: usize) -> PathBuf {
    let exists_non_empty = std::fs::metadata(base)
        .map(|m| m.len() > 0)
        .unwrap_or(false);
    if !exists_non_empty {
        return base.to_path_buf();
    }
    let parent = base.parent().unwrap_or_else(|| Path::new(""));
    let stem = base
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("rollout");
    let ext = base.extension().and_then(|s| s.to_str());
    let mut suffix = conn_idx.max(1);
    loop {
        let candidate = match ext {
            Some(e) => parent.join(format!("{stem}.conn{suffix}.{e}")),
            None => parent.join(format!("{stem}.conn{suffix}")),
        };
        if !candidate.exists() {
            return candidate;
        }
        suffix += 1;
    }
}

fn read_exact_interruptible<R: Read>(
    r: &mut R,
    buf: &mut [u8],
    stop_flag: &AtomicBool,
) -> Result<bool, ProtocolError> {
    let mut filled = 0usize;
    while filled < buf.len() {
        match r.read(&mut buf[filled..]) {
            Ok(0) => {
                return Err(ProtocolError::Io(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "peer closed connection",
                )));
            }
            Ok(n) => filled += n,
            Err(ref e)
                if e.kind() == io::ErrorKind::WouldBlock
                    || e.kind() == io::ErrorKind::TimedOut
                    || e.kind() == io::ErrorKind::Interrupted =>
            {
                if stop_flag.load(Ordering::SeqCst) {
                    return Ok(false);
                }
            }
            Err(e) => return Err(ProtocolError::Io(e)),
        }
    }
    Ok(true)
}

fn read_frame_interruptible<R: Read>(
    r: &mut R,
    payload_buf: &mut Vec<u8>,
    stop_flag: &AtomicBool,
) -> Result<Option<FrameHeader>, ProtocolError> {
    let mut hdr_bytes = [0u8; ACTB_HEADER_SIZE];
    if !read_exact_interruptible(r, &mut hdr_bytes, stop_flag)? {
        return Ok(None);
    }
    let hdr = unpack_header(&hdr_bytes)?;
    let len = hdr.payload_len as usize;
    payload_buf.resize(len, 0);
    if len > 0 && !read_exact_interruptible(r, payload_buf, stop_flag)? {
        return Ok(None);
    }
    Ok(Some(hdr))
}

fn handle_sync_connection<S: Read + Write>(
    mut stream: S,
    config: &BridgeConfig,
    stop_flag: &AtomicBool,
    stats: &Arc<Mutex<BridgeStats>>,
    conn_idx: usize,
) -> Result<(), ProtocolError> {
    let mut rx_buf = Vec::with_capacity(4096);
    let Some(hdr) = read_frame_interruptible(&mut stream, &mut rx_buf, stop_flag)? else {
        return Ok(());
    };
    if hdr.msg_type != MSG_HELLO {
        return Err(ProtocolError::MalformedPayload(format!(
            "expected HELLO (0x01), got 0x{:02x}",
            hdr.msg_type
        )));
    }
    let hello: HelloPayload = serde_json::from_slice(&rx_buf)?;
    let mut conn = BridgeConnectionState::new(config, &hello)?;
    let ack = conn.build_hello_ack();
    let ack_bytes = serde_json::to_vec(&ack)?;
    write_frame(&mut stream, MSG_HELLO_ACK, 0, &ack_bytes)?;

    if let Ok(mut st) = stats.lock() {
        st.policy_name = hello.client_id.clone();
        st.connected = true;
        st.clock_mode = conn.clock_mode.as_str().to_string();
        st.action_chunk_len = 1;
        st.action_chunk_idx = 0;
    }

    let step_period = Duration::from_secs_f64(1.0 / config.target_hz.max(1.0));
    let session_start = Instant::now();
    let mut last_stats_publish = Instant::now();

    while !stop_flag.load(Ordering::SeqCst) {
        let step_t0 = Instant::now();
        conn.drain_external_arbiter_commands(&config.arbiter);
        while let Some(evt) = conn.outbound_ctrl_events.pop_front() {
            let evt_bytes = serde_json::to_vec(&evt)?;
            write_frame(&mut stream, MSG_CTRL_EVENT, 0, &evt_bytes)?;
        }
        conn.encode_current_obs();
        stream.write_all(&conn.tx_buf)?;

        let frame_hdr = match read_frame_interruptible(&mut stream, &mut rx_buf, stop_flag) {
            Ok(Some(h)) => h,
            Ok(None) => break,
            Err(ProtocolError::Io(_)) => break,
            Err(e) => return Err(e),
        };

        match frame_hdr.msg_type {
            MSG_ACTION_CMD => {
                let (chunk_len, chunk_idx) = conn.apply_action_and_step(&rx_buf)?;
                let elapsed = step_t0.elapsed();
                if conn.clock_mode == ClockMode::Paced && elapsed < step_period {
                    thread::sleep(step_period - elapsed);
                }
                let lat_ms = step_t0.elapsed().as_secs_f64() * 1000.0;
                conn.record_latency(lat_ms);
                if conn.control_step == 1 || last_stats_publish.elapsed() >= STATS_PUBLISH_INTERVAL
                {
                    update_shared_stats(stats, &conn, session_start, chunk_len, chunk_idx);
                    last_stats_publish = Instant::now();
                }
            }
            MSG_RESET_REQ => {
                let req: ResetReqPayload = if rx_buf.is_empty() {
                    ResetReqPayload::default()
                } else {
                    serde_json::from_slice(&rx_buf)?
                };
                let ack = conn.reset_kernel(config, &req)?;
                let ack_bytes = serde_json::to_vec(&ack)?;
                write_frame(&mut stream, MSG_RESET_ACK, 0, &ack_bytes)?;
                update_shared_stats(
                    stats,
                    &conn,
                    session_start,
                    conn.active_chunk_len,
                    conn.active_chunk_idx,
                );
                last_stats_publish = Instant::now();
            }
            MSG_CTRL_EVENT => {
                if let Ok(evt) = serde_json::from_slice::<CtrlEventPayload>(&rx_buf) {
                    if evt.event_kind == "disconnect" {
                        break;
                    }
                    if evt.reset_action_chunk {
                        conn.clear_action_chunk();
                        update_shared_stats(
                            stats,
                            &conn,
                            session_start,
                            conn.active_chunk_len,
                            conn.active_chunk_idx,
                        );
                        last_stats_publish = Instant::now();
                    }
                } else {
                    break;
                }
            }
            _ => break,
        }
    }

    conn.flush_rollout_log(config, conn_idx);
    update_shared_stats(
        stats,
        &conn,
        session_start,
        conn.active_chunk_len,
        conn.active_chunk_idx,
    );
    if let Ok(mut st) = stats.lock() {
        st.connected = false;
    }
    Ok(())
}

fn validate_ws_binary_frame(frame: &[u8]) -> Result<(FrameHeader, &[u8]), ProtocolError> {
    if frame.len() < ACTB_HEADER_SIZE {
        return Err(ProtocolError::MalformedPayload("short WS frame".into()));
    }
    let hdr = unpack_header(frame[..ACTB_HEADER_SIZE].try_into().unwrap())?;
    let payload = &frame[ACTB_HEADER_SIZE..];
    if payload.len() != hdr.payload_len as usize {
        return Err(ProtocolError::MalformedPayload(format!(
            "WS frame payload length mismatch: header declares {} bytes, received {} bytes",
            hdr.payload_len,
            payload.len()
        )));
    }
    Ok((hdr, payload))
}

async fn handle_ws_connection(
    mut ws: tokio_tungstenite::WebSocketStream<tokio::net::TcpStream>,
    config: &BridgeConfig,
    conn_idx: usize,
) -> Result<(), ProtocolError> {
    let first = match ws.next().await {
        Some(Ok(WsMessage::Binary(b))) => b,
        _ => return Ok(()),
    };
    let (hdr, hello_payload) = validate_ws_binary_frame(&first)?;
    if hdr.msg_type != MSG_HELLO {
        return Err(ProtocolError::MalformedPayload("expected HELLO".into()));
    }
    let hello: HelloPayload = serde_json::from_slice(hello_payload)?;
    let mut conn = BridgeConnectionState::new(config, &hello)?;
    let ack_bytes = serde_json::to_vec(&conn.build_hello_ack())?;
    let mut ack_framed = Vec::with_capacity(ACTB_HEADER_SIZE + ack_bytes.len());
    ack_framed.extend_from_slice(&crate::protocol::pack_header(
        MSG_HELLO_ACK,
        0,
        ack_bytes.len() as u32,
    ));
    ack_framed.extend_from_slice(&ack_bytes);
    if ws.send(WsMessage::Binary(ack_framed)).await.is_err() {
        return Ok(());
    }

    loop {
        conn.drain_external_arbiter_commands(&config.arbiter);
        while let Some(evt) = conn.outbound_ctrl_events.pop_front() {
            let evt_bytes = serde_json::to_vec(&evt)?;
            let mut framed = Vec::with_capacity(ACTB_HEADER_SIZE + evt_bytes.len());
            framed.extend_from_slice(&crate::protocol::pack_header(
                MSG_CTRL_EVENT,
                0,
                evt_bytes.len() as u32,
            ));
            framed.extend_from_slice(&evt_bytes);
            if ws.send(WsMessage::Binary(framed)).await.is_err() {
                break;
            }
        }
        conn.encode_current_obs();
        if ws
            .send(WsMessage::Binary(conn.tx_buf.clone()))
            .await
            .is_err()
        {
            break;
        }
        let next = match ws.next().await {
            Some(Ok(WsMessage::Binary(b))) => b,
            _ => break,
        };
        let (fhdr, payload) = match validate_ws_binary_frame(&next) {
            Ok(x) => x,
            Err(_) => break,
        };
        match fhdr.msg_type {
            MSG_ACTION_CMD => {
                conn.apply_action_and_step(payload)?;
            }
            MSG_RESET_REQ => {
                let req: ResetReqPayload = if payload.is_empty() {
                    ResetReqPayload::default()
                } else {
                    serde_json::from_slice(payload)?
                };
                let ack = conn.reset_kernel(config, &req)?;
                let ack_bytes = serde_json::to_vec(&ack)?;
                let mut framed = Vec::with_capacity(ACTB_HEADER_SIZE + ack_bytes.len());
                framed.extend_from_slice(&crate::protocol::pack_header(
                    MSG_RESET_ACK,
                    0,
                    ack_bytes.len() as u32,
                ));
                framed.extend_from_slice(&ack_bytes);
                if ws.send(WsMessage::Binary(framed)).await.is_err() {
                    break;
                }
            }
            MSG_CTRL_EVENT => {
                if let Ok(evt) = serde_json::from_slice::<CtrlEventPayload>(payload) {
                    if evt.event_kind == "disconnect" {
                        break;
                    }
                    if evt.reset_action_chunk {
                        conn.clear_action_chunk();
                    }
                } else {
                    break;
                }
            }
            _ => break,
        }
    }
    conn.flush_rollout_log(config, conn_idx);
    Ok(())
}

fn update_shared_stats(
    stats: &Arc<Mutex<BridgeStats>>,
    conn: &BridgeConnectionState,
    session_start: Instant,
    chunk_len: usize,
    chunk_idx: usize,
) {
    let elapsed_s = session_start.elapsed().as_secs_f64().max(1e-6);
    let hz = (conn.control_step as f64) / elapsed_s;
    let p99 = if conn.latencies_ms.is_empty() {
        0.0
    } else {
        let mut sorted: Vec<f64> = conn.latencies_ms.iter().copied().collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let idx = ((sorted.len() - 1) as f64 * 0.99).ceil() as usize;
        sorted[idx.min(sorted.len() - 1)]
    };
    if let Ok(mut st) = stats.lock() {
        st.control_hz = hz;
        st.p99_latency_ms = p99;
        st.control_state = conn.control_state_code().as_str().to_string();
        st.action_chunk_len = chunk_len.max(1);
        st.action_chunk_idx = chunk_idx;
        st.reset_action_chunk_count = conn.reset_action_chunk_count;
        st.shadowed_action_count = conn.shadowed_action_count;
        st.total_steps = conn.control_step;
    }
}
