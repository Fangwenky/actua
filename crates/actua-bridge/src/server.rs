// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! High-frequency `ACTB` v1 Policy Bridge server supporting UDS, TCP (`TCP_NODELAY`), and
//! Binary WebSocket transports in both `lockstep` and `paced` clock modes.

use crate::protocol::{
    decode_action_cmd, encode_obs_frame_into, read_frame_into, unpack_header, write_frame,
    ClockMode, ControlStateCode, CtrlEventPayload, DepthWireFormat, HelloAckPayload, HelloPayload,
    ProtocolError, ResetAckPayload, ResetReqPayload, ACTB_HEADER_SIZE, MSG_ACTION_CMD,
    MSG_CTRL_EVENT, MSG_HELLO, MSG_HELLO_ACK, MSG_RESET_ACK, MSG_RESET_REQ,
};
use crate::rollout::{
    compute_trajectory_sha256, save_rollout_log, RobotActuatorMap, RolloutEvent, RolloutLog,
    StepDigest,
};
use actua_kernel::{SceneSpec, SimKernel};
use actua_mj::MuJoCoKernel;
use actua_render::{RgbdCamera, RgbdFrame, RgbdRenderer};
use actua_timeline::{ActorKind, TimelineStore};
use futures_util::{SinkExt, StreamExt};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener};
#[cfg(unix)]
use std::os::unix::net::UnixListener;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use tokio::net::TcpListener as TokioTcpListener;
use tokio_tungstenite::tungstenite::Message as WsMessage;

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
    pub action_chunk_len: usize,
    pub action_chunk_idx: usize,
    pub reset_action_chunk_count: u64,
    pub total_steps: u64,
}

/// Handle to a running background UDS or TCP `PolicyBridgeServer`.
pub struct RunningBridgeServer {
    pub endpoint: String,
    pub transport: String,
    pub stats: Arc<Mutex<BridgeStats>>,
    stop_flag: Arc<AtomicBool>,
    join_handle: Option<thread::JoinHandle<()>>,
    #[cfg(unix)]
    uds_cleanup_path: Option<PathBuf>,
}

impl RunningBridgeServer {
    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        // Nudge listener accept loop cleanly
        if self.transport == "tcp" {
            let _ = std::net::TcpStream::connect(&self.endpoint);
        }
        #[cfg(unix)]
        if self.transport == "uds" {
            let _ = std::os::unix::net::UnixStream::connect(&self.endpoint);
        }
        if let Some(h) = self.join_handle.take() {
            let _ = h.join();
        }
        #[cfg(unix)]
        if let Some(ref p) = self.uds_cleanup_path {
            let _ = std::fs::remove_file(p);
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
    let stats = Arc::new(Mutex::new(BridgeStats {
        policy_name: "actua-bridge".to_string(),
        clock_mode: config.clock_mode.as_str().to_string(),
        action_chunk_len: 1,
        ..Default::default()
    }));

    let stop_bg = Arc::clone(&stop_flag);
    let stats_bg = Arc::clone(&stats);
    let cfg = Arc::new(config);

    let handle = thread::spawn(move || {
        let mut handled = 0usize;
        while !stop_bg.load(Ordering::SeqCst) {
            match listener.accept() {
                Ok((stream, _)) => {
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_nodelay(true);
                    let _ = handle_sync_connection(stream, &cfg, &stop_bg, &stats_bg);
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
    });

    Ok(RunningBridgeServer {
        endpoint: local_addr.to_string(),
        transport: "tcp".to_string(),
        stats,
        stop_flag,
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
    if sock_path.exists() {
        let _ = std::fs::remove_file(&sock_path);
    }
    let listener = UnixListener::bind(&sock_path)?;
    listener.set_nonblocking(true)?;
    let endpoint = sock_path.to_string_lossy().into_owned();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let stats = Arc::new(Mutex::new(BridgeStats {
        policy_name: "actua-bridge".to_string(),
        clock_mode: config.clock_mode.as_str().to_string(),
        action_chunk_len: 1,
        ..Default::default()
    }));

    let stop_bg = Arc::clone(&stop_flag);
    let stats_bg = Arc::clone(&stats);
    let cfg = Arc::new(config);

    let handle = thread::spawn(move || {
        let mut handled = 0usize;
        while !stop_bg.load(Ordering::SeqCst) {
            match listener.accept() {
                Ok((stream, _)) => {
                    let _ = stream.set_nonblocking(false);
                    let _ = handle_sync_connection(stream, &cfg, &stop_bg, &stats_bg);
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
    });

    Ok(RunningBridgeServer {
        endpoint,
        transport: "uds".to_string(),
        stats,
        stop_flag,
        join_handle: Some(handle),
        uds_cleanup_path: Some(sock_path),
    })
}

/// Serve a single Binary WebSocket `ACTB` v1 Policy Bridge endpoint (e.g. `ws://127.0.0.1:0`).
pub async fn spawn_ws_bridge(
    bind_addr: &str,
    config: BridgeConfig,
) -> Result<(SocketAddr, tokio::sync::watch::Sender<bool>), std::io::Error> {
    let listener = TokioTcpListener::bind(bind_addr).await?;
    let addr = listener.local_addr()?;
    let (shutdown_tx, mut shutdown_rx) = tokio::sync::watch::channel(false);
    let cfg = Arc::new(config);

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
                    tokio::spawn(async move {
                        let Ok(ws) = tokio_tungstenite::accept_async(stream).await else { return; };
                        let _ = handle_ws_connection(ws, &cfg_conn).await;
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
    latencies_ms: Vec<f64>,
    control_step: u64,
    sim_step: u64,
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
            latencies_ms: Vec::with_capacity(2048),
            control_step: 0,
            sim_step: 0,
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
            for req_name in &self.requested_cameras {
                if let Some(ext) = snap.cameras.iter().find(|c| {
                    c.name == *req_name
                        || (*req_name == "wrist" && c.name == "cam_wrist")
                        || (*req_name == "third_person" && c.name == "cam_front")
                }) {
                    let mut cam = RgbdCamera::from_extrinsics(ext);
                    cam.render_seg = false; // Hot path skips unused seg buffer
                    self.frame_scratch.push(renderer.render_rgbd(&snap, &cam));
                }
            }
        }

        encode_obs_frame_into(
            &mut self.tx_buf,
            sim_step,
            sim_time_ns,
            ControlStateCode::PolicyAutonomous,
            &self.qpos_scratch,
            &self.qvel_scratch,
            &self.qfrc_scratch,
            ee_pose,
            gripper,
            &self.frame_scratch,
            self.depth_format,
        );
    }

    fn apply_action_and_step(&mut self, payload: &[u8]) -> Result<(usize, usize), ProtocolError> {
        let cmd = decode_action_cmd(payload)?;
        let q_target = cmd.actions.first().map(|v| v.as_slice()).unwrap_or(&[]);
        let grip = cmd.grippers.first().copied().unwrap_or(1.0);

        let sim_step_before = self.sim_step;
        if self.record_events.is_some() {
            let tl_events = self.act_map.build_timeline_events(
                sim_step_before,
                ActorKind::Policy,
                q_target,
                grip,
                None,
                None,
                self.control_period_steps,
            );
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
                    actor: "policy:bridge".to_string(),
                    control_state: "POLICY_AUTONOMOUS".to_string(),
                    q_target: q_target.to_vec(),
                    gripper_target: grip,
                    human_drag_entity: None,
                    human_drag_force: None,
                });
            }
            if let Some(ref mut digs) = self.record_digests {
                digs.push(StepDigest {
                    sim_step: self.sim_step,
                    control_state: "POLICY_AUTONOMOUS".to_string(),
                    state_sha256: sha,
                });
            }
        } else {
            // Ultra-low-latency direct stepping path (zero TimelineStore heap allocations per step)
            self.act_map
                .apply_controls_direct(&mut self.kernel, q_target, grip);
            for _ in 0..self.control_period_steps {
                self.kernel
                    .step()
                    .map_err(|e| ProtocolError::MalformedPayload(e.to_string()))?;
            }
            self.sim_step += self.control_period_steps;
        }
        self.control_step += 1;
        Ok((cmd.chunk_len.max(1) as usize, 0))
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

    fn flush_rollout_log(&self, config: &BridgeConfig) {
        let Some(ref path) = config.record_log_path else {
            return;
        };
        let (Some(ref evs), Some(ref digs)) = (&self.record_events, &self.record_digests) else {
            return;
        };
        let log = RolloutLog {
            schema_version: 1,
            seed: self.seed,
            dt_s: config.scene.world.dt_s,
            control_period_steps: self.control_period_steps,
            control_steps: evs.len() as u64,
            vla_calls: 0,
            reset_action_chunk_events: 0,
            events: evs.clone(),
            step_digests: digs.clone(),
            trajectory_sha256: compute_trajectory_sha256(digs),
        };
        let _ = save_rollout_log(&log, path);
    }
}

fn handle_sync_connection<S: Read + Write>(
    mut stream: S,
    config: &BridgeConfig,
    stop_flag: &AtomicBool,
    stats: &Arc<Mutex<BridgeStats>>,
) -> Result<(), ProtocolError> {
    let mut rx_buf = Vec::with_capacity(4096);
    let hdr = read_frame_into(&mut stream, &mut rx_buf)?;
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
    }

    let step_period = Duration::from_secs_f64(1.0 / config.target_hz.max(1.0));
    let session_start = Instant::now();

    while !stop_flag.load(Ordering::SeqCst) {
        let step_t0 = Instant::now();
        conn.encode_current_obs();
        stream.write_all(&conn.tx_buf)?;

        let frame_hdr = match read_frame_into(&mut stream, &mut rx_buf) {
            Ok(h) => h,
            Err(ProtocolError::Io(_)) => break,
            Err(e) => return Err(e),
        };

        match frame_hdr.msg_type {
            MSG_ACTION_CMD => {
                let (_chunk_len, _chunk_idx) = conn.apply_action_and_step(&rx_buf)?;
                let elapsed = step_t0.elapsed();
                if conn.clock_mode == ClockMode::Paced && elapsed < step_period {
                    thread::sleep(step_period - elapsed);
                }
                let lat_ms = step_t0.elapsed().as_secs_f64() * 1000.0;
                if conn.latencies_ms.len() < 4096 {
                    conn.latencies_ms.push(lat_ms);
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
            }
            MSG_CTRL_EVENT => {
                if let Ok(evt) = serde_json::from_slice::<CtrlEventPayload>(&rx_buf) {
                    if evt.event_kind == "disconnect" {
                        break;
                    }
                    if evt.reset_action_chunk {
                        if let Ok(mut st) = stats.lock() {
                            st.reset_action_chunk_count += 1;
                        }
                    }
                } else {
                    break;
                }
            }
            _ => break,
        }
    }

    conn.flush_rollout_log(config);
    update_shared_stats(stats, &conn, session_start, 1, 0);
    if let Ok(mut st) = stats.lock() {
        st.connected = false;
    }
    Ok(())
}

async fn handle_ws_connection(
    mut ws: tokio_tungstenite::WebSocketStream<tokio::net::TcpStream>,
    config: &BridgeConfig,
) -> Result<(), ProtocolError> {
    let first = match ws.next().await {
        Some(Ok(WsMessage::Binary(b))) => b,
        _ => return Ok(()),
    };
    if first.len() < ACTB_HEADER_SIZE {
        return Err(ProtocolError::MalformedPayload("short WS frame".into()));
    }
    let hdr = unpack_header(first[..ACTB_HEADER_SIZE].try_into().unwrap())?;
    if hdr.msg_type != MSG_HELLO {
        return Err(ProtocolError::MalformedPayload("expected HELLO".into()));
    }
    let hello: HelloPayload = serde_json::from_slice(&first[ACTB_HEADER_SIZE..])?;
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
        if next.len() < ACTB_HEADER_SIZE {
            break;
        }
        let fhdr = unpack_header(next[..ACTB_HEADER_SIZE].try_into().unwrap())?;
        let payload = &next[ACTB_HEADER_SIZE..];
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
            MSG_CTRL_EVENT => break,
            _ => break,
        }
    }
    conn.flush_rollout_log(config);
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
        let mut sorted = conn.latencies_ms.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let idx = ((sorted.len() - 1) as f64 * 0.99).ceil() as usize;
        sorted[idx.min(sorted.len() - 1)]
    };
    if let Ok(mut st) = stats.lock() {
        st.control_hz = hz;
        st.p99_latency_ms = p99;
        st.action_chunk_len = chunk_len.max(1);
        st.action_chunk_idx = chunk_idx;
        st.total_steps = conn.control_step;
    }
}
