// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Stateful native MuJoCo simulation session managed by `actua-server`.

use crate::protocol::{
    clamp_handoff_blend_ms, encode_base64, is_safe_camera_id, mujoco_quat_to_studio,
    studio_quat_to_mujoco, AuthoritySource, CameraPipEncoding, ClientInterveneAction,
    ClientToServerMessage, ContactForceSample, ControlState, GoalStatus, JointTelemetrySample,
    PerturbationOp, PlaybackAction, PolicyClockMode, RigidBodyPose, ServerToClientMessage,
    SimEventRecord, TakeoverSpan, TelemetrySnapshot, TimelineBranch, TimelineMarker,
    DEFAULT_HANDOFF_BLEND_MS, MAX_CAMERA_PIP_B64_LENGTH, MAX_CAMERA_PIP_DIMENSION,
    MAX_JOINT_TELEMETRY_COUNT, STUDIO_PROTOCOL_VERSION,
};
use actua_kernel::{
    canonical_pair, compute_embodied_metrics, evaluate_goal_expression,
    validate_and_normalize_quat, GoalEvalContext, SceneSpec, SimKernel, SimStateBlob,
};
use actua_mj::MuJoCoKernel;
use actua_render::{RgbdCamera, RgbdRenderer};
use actua_timeline::{
    replay_from_root, ActorKind, ArbiterState, InterventionEvent, InterventionKind,
    InterventionPayload, TimelineStore,
};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

/// Live simulation & timeline session backing WebSocket studio connections.
pub struct StudioSession {
    pub session_id: String,
    pub scene_id: String,
    pub scene_name: String,
    pub platform_tag: String,
    pub duration_s: f64,
    pub dt_ns: u64,
    pub control_state: ControlState,
    pub arbiter: ArbiterState,
    pub playing: bool,
    pub speed: f64,
    pub active_branch_id: String,
    pub compare_branch_id: Option<String>,
    last_handoff_tick: Option<Instant>,
    takeover_started: Option<(u64, f64)>,
    perturbation_clear_step: Option<u64>,
    perturbation_settle_deadline: Option<Instant>,

    scene: SceneSpec,
    store: TimelineStore,
    kernels: HashMap<String, MuJoCoKernel>,
    /// Exact per-branch playback cursor matching the live kernel step (including after Seek/StepBack).
    branch_step_cursor: HashMap<String, u64>,
    /// Latched first-achievement timestamps keyed by `(branch_id, goal_name)`.
    goal_first_met_s: HashMap<(String, String), f64>,
    /// Historical contact pairs observed per branch for accurate `contact(a, b)` goals.
    branch_contact_pairs: HashMap<String, BTreeSet<(String, String)>>,
    branch_meta: BTreeMap<String, TimelineBranch>,
    events_log: Vec<SimEventRecord>,
    next_evt_seq: u64,
    // Phase 2 (M2) embodied PiP camera & Policy Bridge telemetry state
    rgbd_renderer: Option<RgbdRenderer>,
    pub policy_name: String,
    pub policy_connected: bool,
    pub policy_control_hz: f64,
    pub policy_p99_latency_ms: f64,
    pub policy_clock_mode: PolicyClockMode,
    pub action_chunk_len: u32,
    pub action_chunk_idx: u32,
    pub reset_action_chunk_count: u64,
}

impl StudioSession {
    pub fn from_scene(
        scene_id: impl Into<String>,
        scene_name: impl Into<String>,
        dsl_source: impl Into<String>,
        scene: SceneSpec,
    ) -> Result<Self, String> {
        let mut kernel = MuJoCoKernel::from_scene(&scene).map_err(|e| e.to_string())?;
        let prov = kernel.provenance();
        let dt_ns = scene.world.dt_ns();
        let mut store = TimelineStore::new(128, 250);
        let root = store.register_root(dsl_source, scene.clone(), &prov);
        store
            .init_branch("main", root, scene.world.seed, &mut kernel)
            .map_err(|e| e.to_string())?;

        let mut params = BTreeMap::new();
        for (k, p) in &scene.params {
            params.insert(k.clone(), p.value);
        }

        let main_branch = TimelineBranch {
            id: "main".to_string(),
            name: "main".to_string(),
            parent_id: None,
            fork_step: 0,
            fork_time_s: 0.0,
            origin: "baseline".to_string(),
            params,
            perturbations: Vec::new(),
            takeover_spans: Vec::new(),
            markers: vec![TimelineMarker {
                id: "m_0000".to_string(),
                step: 0,
                t_s: 0.0,
                kind: "keyframe".to_string(),
                label: "t=0".to_string(),
            }],
        };

        let mut kernels = HashMap::new();
        kernels.insert("main".to_string(), kernel);
        let mut branch_step_cursor = HashMap::new();
        branch_step_cursor.insert("main".to_string(), 0);
        let mut branch_meta = BTreeMap::new();
        branch_meta.insert("main".to_string(), main_branch);

        Ok(Self {
            session_id: format!("sess_{:x}", now_unix_ms() & 0xFFFF_FFFF),
            scene_id: scene_id.into(),
            scene_name: scene_name.into(),
            platform_tag: prov.platform_tag,
            duration_s: 5.0,
            dt_ns,
            control_state: ControlState::PolicyAutonomous,
            arbiter: ArbiterState::PolicyAutonomous,
            playing: false,
            speed: 1.0,
            active_branch_id: "main".to_string(),
            compare_branch_id: None,
            last_handoff_tick: None,
            takeover_started: None,
            perturbation_clear_step: None,
            perturbation_settle_deadline: None,
            scene,
            store,
            kernels,
            branch_step_cursor,
            goal_first_met_s: HashMap::new(),
            branch_contact_pairs: HashMap::new(),
            branch_meta,
            events_log: Vec::new(),
            next_evt_seq: 1,
            rgbd_renderer: None,
            policy_name: "actua-local-pd".to_string(),
            policy_connected: false,
            policy_control_hz: 0.0,
            policy_p99_latency_ms: 0.0,
            policy_clock_mode: PolicyClockMode::Lockstep,
            action_chunk_len: 1,
            action_chunk_idx: 0,
            reset_action_chunk_count: 0,
        })
    }

    pub fn current_step(&self) -> u64 {
        self.branch_step_cursor
            .get(&self.active_branch_id)
            .copied()
            .unwrap_or_else(|| self.branch_head_step(&self.active_branch_id))
    }

    fn branch_head_step(&self, branch: &str) -> u64 {
        self.store
            .branches
            .get(branch)
            .and_then(|nid| self.store.nodes.get(nid))
            .map(|n| n.step)
            .unwrap_or(0)
    }

    pub fn current_time_s(&self) -> f64 {
        (self.current_step() * self.dt_ns) as f64 * 1e-9
    }

    pub fn build_session_hello(&self) -> ServerToClientMessage {
        ServerToClientMessage::SessionHello {
            protocol_ver: STUDIO_PROTOCOL_VERSION.to_string(),
            session_id: self.session_id.clone(),
            scene_id: self.scene_id.clone(),
            scene_name: self.scene_name.clone(),
            authority: AuthoritySource::Native,
            platform_tag: Some(self.platform_tag.clone()),
            dt_ns: self.dt_ns,
            duration_s: self.duration_s,
            control_state: self.control_state,
            active_branch_id: self.active_branch_id.clone(),
        }
    }

    pub fn build_authority_handoff(&self, blend_ms: u64) -> ServerToClientMessage {
        ServerToClientMessage::AuthorityHandoff {
            from_authority: AuthoritySource::Preview,
            to_authority: AuthoritySource::Native,
            platform_tag: Some(self.platform_tag.clone()),
            sim_step: self.current_step(),
            blend_duration_ms: clamp_handoff_blend_ms(Some(blend_ms)),
            reset_action_chunk: Some(true),
            authoritative_bodies: self.collect_rigid_body_poses(),
        }
    }

    pub fn build_timeline_sync(&self) -> ServerToClientMessage {
        ServerToClientMessage::TimelineSync {
            active_branch_id: self.active_branch_id.clone(),
            compare_branch_id: self.compare_branch_id.clone(),
            branches: self.branch_meta.values().cloned().collect(),
            events: self.events_log.clone(),
        }
    }

    pub fn has_embodied_stream(&self) -> bool {
        self.scene
            .entities
            .iter()
            .any(|e| e.robot.is_some() || e.camera.is_some())
    }

    /// Update external Policy Bridge status (emitted via WS 0.2.0 `policy_status`).
    #[allow(clippy::too_many_arguments)]
    pub fn update_policy_status(
        &mut self,
        policy_name: impl Into<String>,
        connected: bool,
        control_hz: f64,
        p99_latency_ms: f64,
        clock_mode: PolicyClockMode,
        action_chunk_len: u32,
        action_chunk_idx: u32,
        reset_action_chunk_count: u64,
    ) -> ServerToClientMessage {
        let name: String = policy_name.into().trim().chars().take(128).collect();
        self.policy_name = if name.is_empty() {
            "actua-policy".to_string()
        } else {
            name
        };
        self.policy_connected = connected;
        self.policy_control_hz = if control_hz.is_finite() {
            control_hz.max(0.0)
        } else {
            0.0
        };
        self.policy_p99_latency_ms = if p99_latency_ms.is_finite() {
            p99_latency_ms.max(0.0)
        } else {
            0.0
        };
        self.policy_clock_mode = clock_mode;
        self.action_chunk_len = action_chunk_len.max(1);
        self.action_chunk_idx = action_chunk_idx;
        self.reset_action_chunk_count = reset_action_chunk_count;
        self.build_policy_status()
    }

    pub fn build_policy_status(&self) -> ServerToClientMessage {
        ServerToClientMessage::PolicyStatus {
            policy_name: self.policy_name.clone(),
            connected: self.policy_connected,
            control_hz: self.policy_control_hz.max(0.0),
            p99_latency_ms: self.policy_p99_latency_ms.max(0.0),
            clock_mode: self.policy_clock_mode,
            action_chunk_len: self.action_chunk_len.max(1),
            action_chunk_idx: self.action_chunk_idx,
            reset_action_chunk_count: self.reset_action_chunk_count,
        }
    }

    pub fn build_joint_telemetry_frame(&mut self) -> Option<ServerToClientMessage> {
        let goals_map = self.collect_goals();
        let goal_bools: BTreeMap<String, bool> =
            goals_map.iter().map(|(k, g)| (k.clone(), g.met)).collect();
        let kernel = self.kernels.get(&self.active_branch_id)?;
        let emb = compute_embodied_metrics(&self.scene, kernel, &goal_bools);
        if !emb.has_robot {
            return None;
        }
        let step = self.current_step();
        let joints: Vec<JointTelemetrySample> = emb
            .joints
            .into_iter()
            .take(MAX_JOINT_TELEMETRY_COUNT)
            .map(|j| JointTelemetrySample {
                name: j.name,
                pos_rad: j.pos_rad,
                vel_rad_s: j.vel_rad_s,
                torque_nm: j.torque_nm,
                torque_limit_nm: j.torque_limit_nm.max(1e-3),
                limit_min_rad: j.limit_min_rad,
                limit_max_rad: if j.limit_max_rad > j.limit_min_rad {
                    j.limit_max_rad
                } else {
                    j.limit_min_rad + 1e-3
                },
            })
            .collect();
        Some(ServerToClientMessage::JointTelemetryFrame {
            sim_step: step,
            sim_time_ns: step * self.dt_ns,
            joints,
            ee_pos_err_m: emb.ee_pos_err_m.max(0.0),
            grasp_slip_detected: emb.grasp_slip_detected,
            stage_progress: emb.stage_progress.clamp(0.0, 1.0),
        })
    }

    pub fn build_camera_pip_frames(&mut self) -> Vec<ServerToClientMessage> {
        let Some(kernel) = self.kernels.get(&self.active_branch_id) else {
            return Vec::new();
        };
        let snap = kernel.render_snapshot();
        if snap.cameras.is_empty() {
            return Vec::new();
        }
        let step = self.current_step();
        let sim_time_ns = step * self.dt_ns;
        let renderer = self.rgbd_renderer.get_or_insert_with(RgbdRenderer::new);
        let mut out = Vec::with_capacity(snap.cameras.len() * 2);

        for ext in &snap.cameras {
            let studio_cam_id = match ext.name.as_str() {
                "cam_wrist" => "wrist".to_string(),
                "cam_front" => "third_person".to_string(),
                other => other.to_string(),
            };
            if !is_safe_camera_id(&studio_cam_id) {
                continue;
            }
            let mut cam = RgbdCamera::from_extrinsics(ext);
            cam.width = cam.width.clamp(1, MAX_CAMERA_PIP_DIMENSION);
            cam.height = cam.height.clamp(1, MAX_CAMERA_PIP_DIMENSION);
            cam.render_seg = false;
            let frame = renderer.render_rgbd(&snap, &cam);

            let rgb_b64 = encode_base64(&frame.to_rgb_png());
            if !rgb_b64.is_empty() && rgb_b64.len() <= MAX_CAMERA_PIP_B64_LENGTH {
                out.push(ServerToClientMessage::CameraPipFrame {
                    camera_id: studio_cam_id.clone(),
                    encoding: CameraPipEncoding::Rgb8PngB64,
                    width: frame.width,
                    height: frame.height,
                    sim_step: step,
                    sim_time_ns,
                    data_b64: rgb_b64,
                    depth_min_m: None,
                    depth_max_m: None,
                });
            }

            let d_min = cam.near.max(0.0);
            let d_max = cam.far.max(d_min + 0.05);
            let depth_b64 = encode_base64(&frame.to_depth_png(d_min as f32, d_max as f32));
            if !depth_b64.is_empty() && depth_b64.len() <= MAX_CAMERA_PIP_B64_LENGTH {
                out.push(ServerToClientMessage::CameraPipFrame {
                    camera_id: studio_cam_id,
                    encoding: CameraPipEncoding::Depth16PngB64,
                    width: frame.width,
                    height: frame.height,
                    sim_step: step,
                    sim_time_ns,
                    data_b64: depth_b64,
                    depth_min_m: Some(d_min),
                    depth_max_m: Some(d_max),
                });
            }
        }
        out
    }

    pub fn build_embodied_stream_frames(&mut self) -> Vec<ServerToClientMessage> {
        if !self.has_embodied_stream() {
            return Vec::new();
        }
        let mut msgs = Vec::new();
        if let Some(jtf) = self.build_joint_telemetry_frame() {
            msgs.push(jtf);
        }
        msgs.extend(self.build_camera_pip_frames());
        msgs.push(self.build_policy_status());
        msgs
    }

    pub fn build_pose_frame(&mut self) -> ServerToClientMessage {
        let step = self.current_step();
        let bodies = self.collect_rigid_body_poses();
        let (contacts, telemetry) = self.collect_contacts_and_telemetry();
        let goals = self.collect_goals();

        ServerToClientMessage::PoseFrame {
            sim_step: step,
            sim_time_ns: step * self.dt_ns,
            branch_id: self.active_branch_id.clone(),
            authority: AuthoritySource::Native,
            platform_tag: Some(self.platform_tag.clone()),
            control_state: self.control_state,
            bodies,
            contacts,
            telemetry,
            goals: Some(goals),
        }
    }

    fn transition_arbiter(
        &mut self,
        target: ArbiterState,
        reset_action_chunk: bool,
    ) -> Result<(ControlState, ControlState), String> {
        let prev = arbiter_to_wire(self.arbiter);
        let next = self.arbiter.transition(target, reset_action_chunk)?;
        self.arbiter = next;
        let next_wire = arbiter_to_wire(next);
        self.control_state = next_wire;
        Ok((prev, next_wire))
    }

    /// Advance `ArbiterState::step_countdown()` using elapsed wall-clock ms and emit
    /// `ControlStateChange` when `HANDOFF_BLENDING` finishes into `POLICY_AUTONOMOUS`.
    pub fn poll_handoff_completion(&mut self) -> Option<ServerToClientMessage> {
        let ArbiterState::HandoffBlending { total_ms, .. } = self.arbiter else {
            self.last_handoff_tick = None;
            return None;
        };
        let now = Instant::now();
        let dt_ms = self
            .last_handoff_tick
            .map(|prev| now.saturating_duration_since(prev).as_secs_f64() * 1000.0)
            .unwrap_or(0.0);
        self.last_handoff_tick = Some(now);
        self.arbiter.step_countdown(dt_ms);
        if self.arbiter == ArbiterState::PolicyAutonomous {
            self.last_handoff_tick = None;
            self.control_state = ControlState::PolicyAutonomous;
            return Some(ServerToClientMessage::ControlStateChange {
                prev_state: ControlState::HandoffBlending,
                new_state: ControlState::PolicyAutonomous,
                sim_step: self.current_step(),
                reset_action_chunk: false,
                blend_duration_ms: total_ms.round() as u64,
                reason: Some("handoff_blend_completed".to_string()),
            });
        }
        None
    }

    /// Automatically recover from `POLICY_UNDER_PERTURBATION` back to `POLICY_AUTONOMOUS`
    /// once the active perturbation duration steps have completed or the settle window elapses.
    pub fn poll_perturbation_recovery(&mut self) -> Option<ServerToClientMessage> {
        if self.arbiter != ArbiterState::PolicyUnderPerturbation {
            self.perturbation_clear_step = None;
            self.perturbation_settle_deadline = None;
            return None;
        }
        let step_done = self
            .perturbation_clear_step
            .is_some_and(|clear_s| self.current_step() >= clear_s);
        let wall_done = !self.playing
            && self
                .perturbation_settle_deadline
                .is_some_and(|dl| Instant::now() >= dl);
        if step_done || wall_done {
            self.perturbation_clear_step = None;
            self.perturbation_settle_deadline = None;
            if let Ok((prev, new_state)) =
                self.transition_arbiter(ArbiterState::PolicyAutonomous, false)
            {
                return Some(ServerToClientMessage::ControlStateChange {
                    prev_state: prev,
                    new_state,
                    sim_step: self.current_step(),
                    reset_action_chunk: false,
                    blend_duration_ms: 0,
                    reason: Some("perturbation_recovered".to_string()),
                });
            }
        }
        None
    }

    /// Deterministically position `branch`'s live kernel & playback cursor at `target_step`.
    fn replay_branch_kernel_to(&mut self, branch: &str, target_step: u64) -> Result<(), String> {
        let head_id = *self
            .store
            .branches
            .get(branch)
            .ok_or_else(|| format!("unknown branch '{branch}'"))?;
        let head = self.store.nodes[&head_id].clone();
        let root = self
            .store
            .roots
            .get(&head.root_hash)
            .ok_or_else(|| "missing CompiledRoot".to_string())?
            .clone();
        let events = self
            .store
            .branch_events(branch)
            .map_err(|e| e.to_string())?;
        let mut k = MuJoCoKernel::from_scene(&self.scene).map_err(|e| e.to_string())?;
        let rep = replay_from_root(
            branch,
            head_id,
            &root,
            head.seed,
            target_step,
            &events,
            &mut k,
        )
        .map_err(|e| e.to_string())?;
        k.restore_state(&rep.final_state)
            .map_err(|e| e.to_string())?;
        self.kernels.insert(branch.to_string(), k);
        self.branch_step_cursor
            .insert(branch.to_string(), target_step);
        self.record_active_contacts(branch);
        Ok(())
    }

    fn ensure_kernel_at_head(&mut self, branch: &str) -> Result<u64, String> {
        let head_step = self.branch_head_step(branch);
        let cursor = self
            .branch_step_cursor
            .get(branch)
            .copied()
            .unwrap_or(head_step);
        if cursor != head_step {
            self.replay_branch_kernel_to(branch, head_step)?;
        }
        Ok(head_step)
    }

    /// Advance active simulation by `steps` from the current playback cursor.
    ///
    /// - If cursor is behind the branch head (after `Seek`/`StepBack`), deterministically
    ///   advances along recorded history up to head, then extends head via `TimelineStore`.
    pub fn step_active(&mut self, steps: u64) -> Result<ServerToClientMessage, String> {
        let steps = steps.max(1);
        let branch = self.active_branch_id.clone();
        let cursor = self.current_step();
        let head_step = self.branch_head_step(&branch);
        let target_step = cursor + steps;

        if target_step <= head_step {
            self.replay_branch_kernel_to(&branch, target_step)?;
            return Ok(self.build_pose_frame());
        }

        // If cursor was behind head, fast-forward cleanly to head first, then extend head.
        if cursor < head_step {
            self.replay_branch_kernel_to(&branch, head_step)?;
        }
        let extra_steps = target_step - head_step;
        let mut kernel = self
            .kernels
            .remove(&branch)
            .ok_or_else(|| format!("missing kernel for branch '{branch}'"))?;
        let res = self
            .store
            .advance_branch(&branch, extra_steps, Vec::new(), &mut kernel);
        self.kernels.insert(branch.clone(), kernel);
        res.map_err(|e| e.to_string())?;
        self.branch_step_cursor.insert(branch.clone(), target_step);
        self.record_active_contacts(&branch);
        Ok(self.build_pose_frame())
    }

    /// Handle an incoming `ClientToServerMessage` and return `(direct_replies, broadcast_replies)`.
    pub fn handle_message(
        &mut self,
        msg: ClientToServerMessage,
    ) -> (Vec<ServerToClientMessage>, Vec<ServerToClientMessage>) {
        match msg {
            ClientToServerMessage::ClientHello { capabilities, .. } => {
                let blend_ms = clamp_handoff_blend_ms(Some(capabilities.default_handoff_blend_ms));
                let mut direct = vec![
                    self.build_session_hello(),
                    self.build_authority_handoff(blend_ms),
                    self.build_timeline_sync(),
                    self.build_pose_frame(),
                ];
                direct.extend(self.build_embodied_stream_frames());
                (direct, Vec::new())
            }
            ClientToServerMessage::Ping { client_ts_ms } => (
                vec![ServerToClientMessage::Pong {
                    client_ts_ms,
                    server_ts_ms: now_unix_ms(),
                }],
                Vec::new(),
            ),
            ClientToServerMessage::PlaybackCmd {
                action,
                branch_id,
                step,
                time_s,
                speed,
            } => (
                Vec::new(),
                self.handle_playback(action, &branch_id, step, time_s, speed),
            ),
            ClientToServerMessage::InterveneCmd {
                action,
                branch,
                target_branch,
                at_step,
                entity,
                actor,
                payload,
            } => (
                Vec::new(),
                self.handle_intervene(
                    action,
                    &branch,
                    target_branch,
                    at_step,
                    entity,
                    actor,
                    payload,
                ),
            ),
        }
    }

    fn handle_playback(
        &mut self,
        action: PlaybackAction,
        branch_id: &str,
        step: Option<u64>,
        time_s: Option<f64>,
        speed: Option<f64>,
    ) -> Vec<ServerToClientMessage> {
        if self.kernels.contains_key(branch_id) && branch_id != self.active_branch_id {
            let _ = self.store.checkout_branch(branch_id);
            self.active_branch_id = branch_id.to_string();
        }
        match action {
            PlaybackAction::Play => {
                // P2-3: While in HumanTakeover, Play must NOT start autonomous policy playback.
                if self.arbiter == ArbiterState::HumanTakeover {
                    self.playing = false;
                    return vec![self.build_pose_frame()];
                }
                self.playing = true;
                if matches!(
                    self.arbiter,
                    ArbiterState::HumanPausedEdit | ArbiterState::Idle
                ) {
                    if let Ok((prev, new_state)) =
                        self.transition_arbiter(ArbiterState::PolicyAutonomous, true)
                    {
                        return vec![
                            ServerToClientMessage::ControlStateChange {
                                prev_state: prev,
                                new_state,
                                sim_step: self.current_step(),
                                reset_action_chunk: true,
                                blend_duration_ms: 0,
                                reason: Some("playback_resumed".to_string()),
                            },
                            self.build_pose_frame(),
                        ];
                    }
                }
                vec![self.build_pose_frame()]
            }
            PlaybackAction::Pause => {
                self.playing = false;
                self.last_handoff_tick = None;
                self.perturbation_clear_step = None;
                self.perturbation_settle_deadline = None;
                if let Ok((prev, new_state)) =
                    self.transition_arbiter(ArbiterState::HumanPausedEdit, false)
                {
                    return vec![ServerToClientMessage::ControlStateChange {
                        prev_state: prev,
                        new_state,
                        sim_step: self.current_step(),
                        reset_action_chunk: false,
                        blend_duration_ms: 0,
                        reason: Some("human_paused".to_string()),
                    }];
                }
                vec![]
            }
            PlaybackAction::StepForward => {
                self.playing = false;
                let n = step.unwrap_or(1).max(1);
                match self.step_active(n) {
                    Ok(_) => {
                        let mut msgs = Vec::new();
                        if let Some(rec) = self.poll_perturbation_recovery() {
                            msgs.push(rec);
                        }
                        msgs.push(self.build_pose_frame());
                        msgs.extend(self.build_embodied_stream_frames());
                        msgs
                    }
                    Err(_) => vec![],
                }
            }
            PlaybackAction::StepBack | PlaybackAction::Seek => {
                self.playing = false;
                let dt_s = (self.dt_ns as f64) * 1e-9;
                let target_step = if let Some(s) = step {
                    s
                } else if let Some(ts) = time_s {
                    (ts.max(0.0) / dt_s).round() as u64
                } else {
                    self.current_step().saturating_sub(1)
                };
                let branch = self.active_branch_id.clone();
                let clamped_target = target_step.min(self.branch_head_step(&branch));
                let _ = self.replay_branch_kernel_to(&branch, clamped_target);
                vec![self.build_pose_frame()]
            }
            PlaybackAction::SetSpeed => {
                if let Some(sp) = speed {
                    if sp.is_finite() {
                        self.speed = sp.clamp(0.1, 10.0);
                    }
                }
                vec![]
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_intervene(
        &mut self,
        action: ClientInterveneAction,
        branch: &str,
        target_branch: Option<String>,
        at_step: u64,
        entity: Option<String>,
        actor: String,
        payload: Option<Value>,
    ) -> Vec<ServerToClientMessage> {
        let mut out = Vec::new();
        let active = if self.kernels.contains_key(branch) {
            branch.to_string()
        } else {
            self.active_branch_id.clone()
        };

        match action {
            ClientInterveneAction::Fork => {
                let new_name =
                    target_branch.unwrap_or_else(|| format!("{active}_fork_{}", self.next_evt_seq));
                let src_head_id = match self.store.branches.get(&active).copied() {
                    Some(id) => id,
                    None => return out,
                };
                let src_head_step = self.store.nodes[&src_head_id].step;
                let fork_step = at_step.min(src_head_step);

                let lineage = match self.store.lineage(src_head_id) {
                    Ok(l) => l,
                    Err(_) => return out,
                };
                let exact_node = lineage.iter().find(|n| n.step == fork_step).map(|n| n.id);

                let created_ok = if let Some(exact_id) = exact_node {
                    if let Ok(node_id) =
                        self.store
                            .fork_branch(&active, Some(exact_id), &new_name, None)
                    {
                        if let Ok(mut k) = MuJoCoKernel::from_scene(&self.scene) {
                            if let Some(snap) = self.store.keyframe_cache.get(&(node_id, fork_step))
                            {
                                let _ = k.restore_state(&SimStateBlob {
                                    bytes: snap.kernel_state_blob.to_vec(),
                                });
                            } else {
                                // Cache miss: replay deterministically from CompiledRoot up to fork_step
                                let head = &self.store.nodes[&node_id];
                                if let Some(root) = self.store.roots.get(&head.root_hash).cloned() {
                                    if let Ok(evs) = self.store.branch_events(&new_name) {
                                        if let Ok(rep) = replay_from_root(
                                            &new_name, node_id, &root, head.seed, fork_step, &evs,
                                            &mut k,
                                        ) {
                                            let _ = k.restore_state(&rep.final_state);
                                        }
                                    }
                                }
                            }
                            self.kernels.insert(new_name.clone(), k);
                            true
                        } else {
                            false
                        }
                    } else {
                        false
                    }
                } else {
                    // Intermediate `at_step` between stored nodes: deterministically replay from CompiledRoot
                    let head = &self.store.nodes[&src_head_id];
                    let root_hash = head.root_hash;
                    let seed = head.seed;
                    if let Some(root) = self.store.roots.get(&root_hash).cloned() {
                        let evs: Vec<InterventionEvent> = self
                            .store
                            .branch_events(&active)
                            .unwrap_or_default()
                            .into_iter()
                            .filter(|e| e.step < fork_step)
                            .collect();
                        if let Ok(mut k) = MuJoCoKernel::from_scene(&self.scene) {
                            if self
                                .store
                                .init_branch(&new_name, root, seed, &mut k)
                                .is_ok()
                            {
                                let adv_ok = if fork_step > 0 {
                                    self.store
                                        .advance_branch(&new_name, fork_step, evs, &mut k)
                                        .is_ok()
                                } else {
                                    true
                                };
                                if adv_ok {
                                    self.kernels.insert(new_name.clone(), k);
                                    true
                                } else {
                                    false
                                }
                            } else {
                                false
                            }
                        } else {
                            false
                        }
                    } else {
                        false
                    }
                };

                if created_ok {
                    self.branch_step_cursor.insert(new_name.clone(), fork_step);
                    let fork_t = (fork_step * self.dt_ns) as f64 * 1e-9;
                    let params = self
                        .branch_meta
                        .get(&active)
                        .map(|b| b.params.clone())
                        .unwrap_or_default();
                    self.branch_meta.insert(
                        new_name.clone(),
                        TimelineBranch {
                            id: new_name.clone(),
                            name: new_name.clone(),
                            parent_id: Some(active.clone()),
                            fork_step,
                            fork_time_s: fork_t,
                            origin: if actor.starts_with("human") {
                                "human".to_string()
                            } else {
                                "agent".to_string()
                            },
                            params,
                            perturbations: Vec::new(),
                            takeover_spans: Vec::new(),
                            markers: vec![TimelineMarker {
                                id: format!("m_{:04}", self.next_evt_seq),
                                step: fork_step,
                                t_s: fork_t,
                                kind: "keyframe".to_string(),
                                label: format!("fork:{new_name}"),
                            }],
                        },
                    );
                    let ev = self.push_event(
                        fork_step,
                        &new_name,
                        &actor,
                        "human",
                        "fork",
                        None,
                        format!("Forked branch '{new_name}'"),
                        format!("Forked from '{active}' at step {fork_step}."),
                        payload,
                    );
                    self.active_branch_id = new_name;
                    let _ = self.store.checkout_branch(&self.active_branch_id);
                    out.push(ServerToClientMessage::EventAppended { event: ev });
                    out.push(self.build_timeline_sync());
                    out.push(self.build_pose_frame());
                }
            }
            ClientInterveneAction::Checkout => {
                let target = target_branch.unwrap_or(active);
                if self.store.checkout_branch(&target).is_ok() {
                    self.active_branch_id = target.clone();
                    let target_step = self
                        .branch_step_cursor
                        .get(&target)
                        .copied()
                        .unwrap_or_else(|| self.branch_head_step(&target));
                    self.branch_step_cursor.insert(target, target_step);
                    out.push(self.build_timeline_sync());
                    out.push(self.build_pose_frame());
                }
            }
            ClientInterveneAction::ApplyImpulse | ClientInterveneAction::DragPerturb => {
                let ent = entity.unwrap_or_else(|| {
                    self.scene
                        .entities
                        .iter()
                        .find(|e| !e.is_static)
                        .map(|e| e.name.clone())
                        .unwrap_or_default()
                });
                let force = extract_vec3(payload.as_ref(), "force")
                    .or_else(|| extract_vec3(payload.as_ref(), "impulse_ns"))
                    .unwrap_or([2.0, 0.0, 0.0]);
                if self.arbiter == ArbiterState::PolicyAutonomous {
                    if let Ok((prev, new_state)) =
                        self.transition_arbiter(ArbiterState::PolicyUnderPerturbation, false)
                    {
                        out.push(ServerToClientMessage::ControlStateChange {
                            prev_state: prev,
                            new_state,
                            sim_step: self.current_step(),
                            reset_action_chunk: false,
                            blend_duration_ms: 0,
                            reason: Some("human_environment_perturbation".to_string()),
                        });
                    }
                }

                let head_step = match self.ensure_kernel_at_head(&active) {
                    Ok(s) => s,
                    Err(_) => return out,
                };
                let duration_steps = payload
                    .as_ref()
                    .and_then(|v| v.get("duration_steps"))
                    .and_then(Value::as_u64)
                    .unwrap_or(5)
                    .max(1);
                let new_clear_step = head_step.saturating_add(duration_steps);
                self.perturbation_clear_step = Some(
                    self.perturbation_clear_step
                        .map_or(new_clear_step, |prev| prev.max(new_clear_step)),
                );
                let ev_payload = InterventionPayload::ApplyWrench {
                    force,
                    torque: [0.0; 3],
                    duration_steps,
                };
                let tl_ev = InterventionEvent {
                    event_id: 0,
                    step: head_step,
                    actor: map_actor(&actor),
                    kind: if action == ClientInterveneAction::DragPerturb {
                        InterventionKind::DragForce
                    } else {
                        InterventionKind::ApplyImpulse
                    },
                    entity: Some(ent.clone()),
                    payload: ev_payload,
                };
                if let Some(mut k) = self.kernels.remove(&active) {
                    if self
                        .store
                        .advance_branch(&active, 1, vec![tl_ev], &mut k)
                        .is_ok()
                    {
                        self.branch_step_cursor
                            .insert(active.clone(), head_step + 1);
                    }
                    self.kernels.insert(active.clone(), k);
                    self.record_active_contacts(&active);
                }
                let remaining_steps = self
                    .perturbation_clear_step
                    .unwrap_or(new_clear_step)
                    .saturating_sub(self.current_step());
                let settle_dur =
                    std::time::Duration::from_nanos(remaining_steps.saturating_mul(self.dt_ns))
                        .max(std::time::Duration::from_millis(200));
                let new_deadline = Instant::now() + settle_dur;
                self.perturbation_settle_deadline = Some(
                    self.perturbation_settle_deadline
                        .map_or(new_deadline, |prev| prev.max(new_deadline)),
                );
                let t_s = self.current_time_s();
                let op_id = format!("op_{:04}", self.next_evt_seq);
                if let Some(bm) = self.branch_meta.get_mut(&active) {
                    bm.perturbations.push(PerturbationOp {
                        id: op_id,
                        kind: if action == ClientInterveneAction::DragPerturb {
                            "drag_perturb".to_string()
                        } else {
                            "apply_impulse".to_string()
                        },
                        step: head_step,
                        t_s,
                        entity: Some(ent.clone()),
                        actor: actor.clone(),
                        delta_pos: extract_vec3(payload.as_ref(), "delta_pos"),
                        impulse_ns: Some(force),
                        param_key: None,
                        param_from: None,
                        param_to: None,
                    });
                }
                let ev = self.push_event(
                    head_step,
                    &active,
                    &actor,
                    "force",
                    if action == ClientInterveneAction::DragPerturb {
                        "drag_perturb"
                    } else {
                        "apply_impulse"
                    },
                    Some(ent.clone()),
                    format!("Applied force to '{ent}'"),
                    format!(
                        "Wrench [{:.2}, {:.2}, {:.2}] N applied at step {head_step}.",
                        force[0], force[1], force[2]
                    ),
                    payload,
                );
                out.push(ServerToClientMessage::EventAppended { event: ev });
                out.push(self.build_timeline_sync());
                out.push(self.build_pose_frame());
            }
            ClientInterveneAction::SetPose => {
                if let Some(ent) = entity {
                    let pos = extract_vec3(payload.as_ref(), "pos").unwrap_or([0.0, 0.0, 0.5]);
                    if !pos.iter().all(|c| c.is_finite()) {
                        return out;
                    }
                    let quat_studio =
                        if let Some(qval) = payload.as_ref().and_then(|v| v.get("quat")) {
                            let Some(arr) = qval.as_array().filter(|a| a.len() == 4) else {
                                return out;
                            };
                            let (Some(x), Some(y), Some(z), Some(w)) = (
                                arr[0].as_f64(),
                                arr[1].as_f64(),
                                arr[2].as_f64(),
                                arr[3].as_f64(),
                            ) else {
                                return out;
                            };
                            match validate_and_normalize_quat([x, y, z, w]) {
                                Ok(norm) => norm,
                                Err(_) => return out,
                            }
                        } else {
                            [0.0, 0.0, 0.0, 1.0]
                        };
                    let quat_mj = studio_quat_to_mujoco(quat_studio);

                    // Route SetPose through TimelineStore so it persists across seeks & replays!
                    let head_step = match self.ensure_kernel_at_head(&active) {
                        Ok(s) => s,
                        Err(_) => return out,
                    };
                    let tl_ev = InterventionEvent {
                        event_id: 0,
                        step: head_step,
                        actor: map_actor(&actor),
                        kind: InterventionKind::SetPose,
                        entity: Some(ent.clone()),
                        payload: InterventionPayload::SetPose { pos, quat: quat_mj },
                    };
                    if let Some(mut k) = self.kernels.remove(&active) {
                        if self
                            .store
                            .advance_branch(&active, 1, vec![tl_ev], &mut k)
                            .is_ok()
                        {
                            self.branch_step_cursor
                                .insert(active.clone(), head_step + 1);
                        }
                        self.kernels.insert(active.clone(), k);
                        self.record_active_contacts(&active);
                    }
                    let ev = self.push_event(
                        head_step,
                        &active,
                        &actor,
                        "human",
                        "set_pose",
                        Some(ent.clone()),
                        format!("Set pose on '{ent}'"),
                        format!(
                            "Set pose to [{:.3}, {:.3}, {:.3}] at step {head_step}.",
                            pos[0], pos[1], pos[2]
                        ),
                        payload,
                    );
                    out.push(ServerToClientMessage::EventAppended { event: ev });
                    out.push(self.build_timeline_sync());
                    out.push(self.build_pose_frame());
                }
            }
            ClientInterveneAction::SetParam => {
                let ent = entity.unwrap_or_default();
                let ev_payload = if let Some(mu) = payload
                    .as_ref()
                    .and_then(|v| v.get("mu"))
                    .and_then(Value::as_f64)
                    .filter(|v| v.is_finite() && *v > 0.0)
                {
                    Some(InterventionPayload::SetFriction {
                        friction: [mu, 0.005, 0.0001],
                    })
                } else {
                    payload
                        .as_ref()
                        .and_then(|v| v.get("mass"))
                        .and_then(Value::as_f64)
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .map(|mass_kg| InterventionPayload::SetMass { mass_kg })
                };

                // Route SetParam through TimelineStore so parameter edits persist across seeks & replays!
                let head_step = match self.ensure_kernel_at_head(&active) {
                    Ok(s) => s,
                    Err(_) => return out,
                };
                if let Some(ip) = ev_payload {
                    let tl_ev = InterventionEvent {
                        event_id: 0,
                        step: head_step,
                        actor: map_actor(&actor),
                        kind: InterventionKind::SetParam,
                        entity: Some(ent.clone()),
                        payload: ip,
                    };
                    if let Some(mut k) = self.kernels.remove(&active) {
                        if self
                            .store
                            .advance_branch(&active, 1, vec![tl_ev], &mut k)
                            .is_ok()
                        {
                            self.branch_step_cursor
                                .insert(active.clone(), head_step + 1);
                        }
                        self.kernels.insert(active.clone(), k);
                        self.record_active_contacts(&active);
                    }
                }
                let ev = self.push_event(
                    head_step,
                    &active,
                    &actor,
                    "human",
                    "set_param",
                    Some(ent.clone()),
                    format!("Updated param on '{ent}'"),
                    "Applied in-place parameter update recorded to TimelineStore.".to_string(),
                    payload,
                );
                out.push(ServerToClientMessage::EventAppended { event: ev });
                out.push(self.build_timeline_sync());
                out.push(self.build_pose_frame());
            }
            ClientInterveneAction::TakeoverStart => {
                let step = self.current_step();
                if let Ok((prev, new_state)) =
                    self.transition_arbiter(ArbiterState::HumanTakeover, true)
                {
                    self.playing = false;
                    self.last_handoff_tick = None;
                    self.perturbation_clear_step = None;
                    self.perturbation_settle_deadline = None;
                    self.takeover_started = Some((step, self.current_time_s()));
                    out.push(ServerToClientMessage::ControlStateChange {
                        prev_state: prev,
                        new_state,
                        sim_step: step,
                        reset_action_chunk: true,
                        blend_duration_ms: 0,
                        reason: Some("human_takeover_engaged".to_string()),
                    });
                    let ev = self.push_event(
                        step,
                        &active,
                        &actor,
                        "human",
                        "human_takeover",
                        entity,
                        "Human takeover engaged".to_string(),
                        "Control transferred to human operator; VLA action chunk flushed."
                            .to_string(),
                        payload,
                    );
                    out.push(ServerToClientMessage::EventAppended { event: ev });
                }
            }
            ClientInterveneAction::TakeoverHandoff => {
                let requested_ms = payload
                    .as_ref()
                    .and_then(|v| v.get("blend_duration_ms"))
                    .and_then(Value::as_u64);
                let blend_ms = clamp_handoff_blend_ms(requested_ms);
                let step = self.current_step();
                let t_s = self.current_time_s();

                let target = ArbiterState::handoff_blending(blend_ms as f64);
                if let Ok((prev, new_state)) = self.transition_arbiter(target, true) {
                    self.last_handoff_tick = Some(Instant::now());

                    if let Some((start_step, start_s)) = self.takeover_started.take() {
                        if let Some(bm) = self.branch_meta.get_mut(&active) {
                            bm.takeover_spans.push(TakeoverSpan {
                                start_s,
                                end_s: t_s,
                                start_step,
                                end_step: step,
                                handoff_blend_ms: blend_ms,
                            });
                        }
                    }

                    out.push(ServerToClientMessage::ControlStateChange {
                        prev_state: prev,
                        new_state,
                        sim_step: step,
                        reset_action_chunk: true,
                        blend_duration_ms: blend_ms,
                        reason: Some(format!("handoff_blending_{blend_ms}ms_reset_action_chunk")),
                    });
                    let ev = self.push_event(
                        step,
                        &active,
                        &actor,
                        "human",
                        "handoff_blending",
                        entity,
                        format!("Handoff blending ({blend_ms}ms)"),
                        "Smooth control handoff to policy with reset_action_chunk=true."
                            .to_string(),
                        payload,
                    );
                    out.push(ServerToClientMessage::EventAppended { event: ev });
                    out.push(self.build_timeline_sync());
                }
            }
            ClientInterveneAction::SendDiff => {
                let step = self.current_step();
                let ev = self.push_event(
                    step,
                    &active,
                    &actor,
                    "human",
                    "human_diff",
                    entity,
                    "Human intervention diff sent to agent".to_string(),
                    "Structured human perturbation diff dispatched.".to_string(),
                    payload,
                );
                out.push(ServerToClientMessage::EventAppended { event: ev });
            }
        }

        out
    }

    fn record_active_contacts(&mut self, branch: &str) {
        if let Some(k) = self.kernels.get(branch) {
            let entry = self
                .branch_contact_pairs
                .entry(branch.to_string())
                .or_default();
            for c in k.contacts() {
                entry.insert(canonical_pair(&c.body_a, &c.body_b));
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_event(
        &mut self,
        step: u64,
        branch_id: &str,
        actor: &str,
        category: &str,
        kind: &str,
        entity: Option<String>,
        title: String,
        description: String,
        payload: Option<Value>,
    ) -> SimEventRecord {
        let id = format!("evt_{:04}", self.next_evt_seq);
        self.next_evt_seq += 1;
        let rec = SimEventRecord {
            event_id: id,
            step,
            t_s: (step * self.dt_ns) as f64 * 1e-9,
            branch_id: branch_id.to_string(),
            actor: actor.to_string(),
            actor_label: actor.to_string(),
            category: category.to_string(),
            kind: kind.to_string(),
            entity,
            title,
            description,
            payload,
        };
        self.events_log.push(rec.clone());
        rec
    }

    fn collect_rigid_body_poses(&self) -> Vec<RigidBodyPose> {
        let Some(k) = self.kernels.get(&self.active_branch_id) else {
            return Vec::new();
        };
        k.body_states()
            .into_iter()
            .map(|b| RigidBodyPose {
                entity: b.name,
                pos: b.pos,
                quat: mujoco_quat_to_studio(b.quat),
                lin_vel: b.lin_vel,
                ang_vel: b.ang_vel,
                com_world: b.com,
                mass_kg: Some(b.mass_kg),
                sleeping: Some(false),
            })
            .collect()
    }

    fn collect_contacts_and_telemetry(&self) -> (Vec<ContactForceSample>, TelemetrySnapshot) {
        let Some(k) = self.kernels.get(&self.active_branch_id) else {
            return (
                Vec::new(),
                TelemetrySnapshot {
                    contact_force_n: 0.0,
                    speed_mps: 0.0,
                    mechanical_energy_j: 0.0,
                    kinetic_energy_j: 0.0,
                    potential_energy_j: 0.0,
                    stability_margin_pct: 100.0,
                    tilt_deg: 0.0,
                    grasp_progress_pct: 0.0,
                    slip_detected: false,
                },
            );
        };
        let raw_contacts = k.contacts();
        let mut max_fn = 0.0f64;
        let contacts: Vec<ContactForceSample> = raw_contacts
            .into_iter()
            .map(|c| {
                max_fn = max_fn.max(c.normal_force_n);
                let pen = (-c.dist_m).max(0.0);
                ContactForceSample {
                    pair: [c.body_a, c.body_b],
                    point: c.pos,
                    normal: c.normal,
                    normal_force_n: c.normal_force_n,
                    tangent_force_n: c.tangent_force_n,
                    penetration_m: pen,
                    overload: Some(c.normal_force_n > 50.0),
                }
            })
            .collect();

        let bodies = k.body_states();
        let mut max_speed = 0.0f64;
        let mut max_tilt = 0.0f64;
        for b in &bodies {
            let sp = (b.lin_vel[0].powi(2) + b.lin_vel[1].powi(2) + b.lin_vel[2].powi(2)).sqrt();
            max_speed = max_speed.max(sp);
            let tilt = b.up_world[2].clamp(-1.0, 1.0).acos().to_degrees();
            if b.mass_kg > 0.0 {
                max_tilt = max_tilt.max(tilt);
            }
        }
        let energy = k.energy();
        let telemetry = TelemetrySnapshot {
            contact_force_n: max_fn,
            speed_mps: max_speed,
            mechanical_energy_j: energy.total_j,
            kinetic_energy_j: energy.kinetic_j,
            potential_energy_j: energy.potential_j,
            stability_margin_pct: (100.0 - max_tilt).clamp(0.0, 100.0),
            tilt_deg: max_tilt,
            grasp_progress_pct: 0.0,
            slip_detected: false,
        };
        (contacts, telemetry)
    }

    fn collect_goals(&mut self) -> BTreeMap<String, GoalStatus> {
        let mut out = BTreeMap::new();
        let branch = self.active_branch_id.clone();
        let Some(k) = self.kernels.get(&branch) else {
            return out;
        };
        let bodies = k.body_states();
        let contacts = k.contacts();
        let hist = self
            .branch_contact_pairs
            .get(&branch)
            .cloned()
            .unwrap_or_default();
        let peak_acc = BTreeMap::new();
        let ctx = GoalEvalContext {
            bodies: &bodies,
            contacts: &contacts,
            historical_contact_pairs: &hist,
            peak_accel_mps2: &peak_acc,
        };
        let cur_t = self.current_time_s();

        for g in &self.scene.goals {
            let met = evaluate_goal_expression(&g.expression, &ctx);
            let key = (branch.clone(), g.name.clone());
            // P2-3: Latch the FIRST achievement timestamp instead of overwriting every frame.
            let first_s = if met {
                Some(*self.goal_first_met_s.entry(key).or_insert(cur_t))
            } else {
                self.goal_first_met_s.get(&key).copied()
            };
            out.insert(
                g.name.clone(),
                GoalStatus {
                    met,
                    first_s,
                    progress: Some(if met { 1.0 } else { 0.0 }),
                    reason: None,
                },
            );
        }
        out
    }
}

pub fn default_handoff_ms() -> u64 {
    DEFAULT_HANDOFF_BLEND_MS
}

fn arbiter_to_wire(state: ArbiterState) -> ControlState {
    match state {
        ArbiterState::Idle => ControlState::Idle,
        ArbiterState::PolicyAutonomous => ControlState::PolicyAutonomous,
        ArbiterState::PolicyUnderPerturbation => ControlState::PolicyUnderPerturbation,
        ArbiterState::HumanPausedEdit => ControlState::HumanPausedEdit,
        ArbiterState::HumanTakeover => ControlState::HumanTakeover,
        ArbiterState::HandoffBlending { .. } => ControlState::HandoffBlending,
        ArbiterState::FaultEstop => ControlState::FaultEstop,
    }
}

fn map_actor(s: &str) -> ActorKind {
    match s {
        "agent" => ActorKind::Agent,
        "human:web_viewport" => ActorKind::HumanViewport,
        "human:teleop_ik" => ActorKind::HumanTeleop,
        "policy" => ActorKind::Policy,
        _ => ActorKind::Script,
    }
}

fn extract_vec3(v: Option<&Value>, key: &str) -> Option<[f64; 3]> {
    let arr = v?.get(key)?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}
