// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Stateful native MuJoCo simulation session managed by `actua-server`.

use crate::protocol::{
    clamp_handoff_blend_ms, mujoco_quat_to_studio, studio_quat_to_mujoco, AuthoritySource,
    ClientInterveneAction, ClientToServerMessage, ContactForceSample, ControlState, GoalStatus,
    PerturbationOp, PlaybackAction, RigidBodyPose, ServerToClientMessage, SimEventRecord,
    TakeoverSpan, TelemetrySnapshot, TimelineBranch, TimelineMarker, DEFAULT_HANDOFF_BLEND_MS,
    STUDIO_PROTOCOL_VERSION,
};
use actua_kernel::{Perturbation, SceneSpec, SimKernel, SimStateBlob};
use actua_mj::MuJoCoKernel;
use actua_timeline::{
    ActorKind, ArbiterState, InterventionEvent, InterventionKind, InterventionPayload,
    TimelineStore,
};
use serde_json::Value;
use std::collections::{BTreeMap, HashMap};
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

    scene: SceneSpec,
    store: TimelineStore,
    kernels: HashMap<String, MuJoCoKernel>,
    branch_meta: BTreeMap<String, TimelineBranch>,
    events_log: Vec<SimEventRecord>,
    next_evt_seq: u64,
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
            scene,
            store,
            kernels,
            branch_meta,
            events_log: Vec::new(),
            next_evt_seq: 1,
        })
    }

    pub fn current_step(&self) -> u64 {
        self.store
            .branches
            .get(&self.active_branch_id)
            .and_then(|nid| self.store.nodes.get(nid))
            .map(|n| n.step)
            .unwrap_or(0)
    }

    pub fn current_time_s(&self) -> f64 {
        self.kernels
            .get(&self.active_branch_id)
            .map(|k| k.sim_time())
            .unwrap_or(0.0)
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

    pub fn build_pose_frame(&self) -> ServerToClientMessage {
        let step = self.current_step();
        let bodies = self.collect_rigid_body_poses();
        let (contacts, telemetry) = self.collect_contacts_and_telemetry();
        let goals = self.collect_goals(&bodies, &contacts);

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

    /// Advance active simulation by `steps` when playing and return a fresh `PoseFrame`.
    pub fn step_active(&mut self, steps: u64) -> Result<ServerToClientMessage, String> {
        let branch = self.active_branch_id.clone();
        let mut kernel = self
            .kernels
            .remove(&branch)
            .ok_or_else(|| format!("missing kernel for branch '{branch}'"))?;
        let res = self
            .store
            .advance_branch(&branch, steps.max(1), Vec::new(), &mut kernel);
        self.kernels.insert(branch, kernel);
        res.map_err(|e| e.to_string())?;
        Ok(self.build_pose_frame())
    }

    /// Handle an incoming `ClientToServerMessage` and return zero or more `ServerToClientMessage`s.
    pub fn handle_message(&mut self, msg: ClientToServerMessage) -> Vec<ServerToClientMessage> {
        match msg {
            ClientToServerMessage::ClientHello { capabilities, .. } => {
                let blend_ms = clamp_handoff_blend_ms(Some(capabilities.default_handoff_blend_ms));
                vec![
                    self.build_session_hello(),
                    self.build_authority_handoff(blend_ms),
                    self.build_timeline_sync(),
                    self.build_pose_frame(),
                ]
            }
            ClientToServerMessage::Ping { client_ts_ms } => vec![ServerToClientMessage::Pong {
                client_ts_ms,
                server_ts_ms: now_unix_ms(),
            }],
            ClientToServerMessage::PlaybackCmd {
                action,
                branch_id,
                step,
                time_s,
                speed,
            } => self.handle_playback(action, &branch_id, step, time_s, speed),
            ClientToServerMessage::InterveneCmd {
                action,
                branch,
                target_branch,
                at_step,
                entity,
                actor,
                payload,
            } => self.handle_intervene(
                action,
                &branch,
                target_branch,
                at_step,
                entity,
                actor,
                payload,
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
                    Ok(frame) => vec![frame],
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
                // Deterministically replay branch from root up to `target_step`
                if let Ok(events) = self.store.branch_events(&self.active_branch_id) {
                    let branch = self.active_branch_id.clone();
                    if let Ok(mut k) = MuJoCoKernel::from_scene(&self.scene) {
                        let root_hash = self.store.nodes[&self.store.branches[&branch]].root_hash;
                        let seed = self.store.nodes[&self.store.branches[&branch]].seed;
                        if let Some(root) = self.store.roots.get(&root_hash).cloned() {
                            if let Ok(res) = actua_timeline::replay_from_root(
                                &branch,
                                0,
                                &root,
                                seed,
                                target_step,
                                &events,
                                &mut k,
                            ) {
                                let _ = k.restore_state(&res.final_state);
                                self.kernels.insert(branch, k);
                                return vec![self.build_pose_frame()];
                            }
                        }
                    }
                }
                vec![self.build_pose_frame()]
            }
            PlaybackAction::SetSpeed => {
                if let Some(sp) = speed {
                    self.speed = sp.clamp(0.1, 10.0);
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
                if let Ok(node_id) = self.store.fork_branch(&active, None, &new_name, None) {
                    if let Ok(mut k) = MuJoCoKernel::from_scene(&self.scene) {
                        let step = self.store.nodes[&node_id].step;
                        if let Some(snap) = self.store.keyframe_cache.get(&(node_id, step)) {
                            let _ = k.restore_state(&SimStateBlob {
                                bytes: snap.kernel_state_blob.to_vec(),
                            });
                        }
                        self.kernels.insert(new_name.clone(), k);
                    }
                    let fork_step = self.store.nodes[&node_id].step;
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
                    self.active_branch_id = target;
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

                let cur_step = self.current_step();
                let ev_payload = InterventionPayload::ApplyWrench {
                    force,
                    torque: [0.0; 3],
                    duration_steps: 5,
                };
                let tl_ev = InterventionEvent {
                    event_id: 0,
                    step: cur_step,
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
                    let _ = self.store.advance_branch(&active, 1, vec![tl_ev], &mut k);
                    self.kernels.insert(active.clone(), k);
                }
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
                        step: cur_step,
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
                    cur_step,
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
                        "Wrench [{:.2}, {:.2}, {:.2}] N applied at step {cur_step}.",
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
                    let quat_studio = payload
                        .as_ref()
                        .and_then(|v| v.get("quat"))
                        .and_then(Value::as_array)
                        .filter(|a| a.len() == 4)
                        .map(|a| {
                            [
                                a[0].as_f64().unwrap_or(0.0),
                                a[1].as_f64().unwrap_or(0.0),
                                a[2].as_f64().unwrap_or(0.0),
                                a[3].as_f64().unwrap_or(1.0),
                            ]
                        })
                        .unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    let quat_mj = studio_quat_to_mujoco(quat_studio);
                    if let Some(k) = self.kernels.get_mut(&active) {
                        if let Some(body) = k.resolve_body(&ent) {
                            let _ = k.apply_perturbation(&Perturbation::SetBodyPose {
                                body,
                                pos,
                                quat: quat_mj,
                            });
                            let _ = k.forward();
                        }
                    }
                    out.push(self.build_pose_frame());
                }
            }
            ClientInterveneAction::SetParam => {
                let ent = entity.unwrap_or_default();
                if let Some(k) = self.kernels.get_mut(&active) {
                    if let Some(mu) = payload
                        .as_ref()
                        .and_then(|v| v.get("mu"))
                        .and_then(Value::as_f64)
                    {
                        if let Some(geom) = k.resolve_geom(&ent) {
                            let _ = k.apply_perturbation(&Perturbation::SetGeomFriction {
                                geom,
                                friction: [mu, 0.005, 0.0001],
                            });
                        }
                    }
                }
                let ev = self.push_event(
                    at_step,
                    &active,
                    &actor,
                    "human",
                    "set_param",
                    Some(ent.clone()),
                    format!("Updated param on '{ent}'"),
                    "Applied in-place parameter update.".to_string(),
                    payload,
                );
                out.push(ServerToClientMessage::EventAppended { event: ev });
                out.push(self.build_pose_frame());
            }
            ClientInterveneAction::TakeoverStart => {
                let step = self.current_step();
                if let Ok((prev, new_state)) =
                    self.transition_arbiter(ArbiterState::HumanTakeover, true)
                {
                    self.last_handoff_tick = None;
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

    fn collect_goals(
        &self,
        bodies: &[RigidBodyPose],
        contacts: &[ContactForceSample],
    ) -> BTreeMap<String, GoalStatus> {
        let mut out = BTreeMap::new();
        for g in &self.scene.goals {
            let met = if g.expression.contains("contact(") {
                !contacts.is_empty()
            } else if g.expression.contains("speed(") {
                bodies.iter().all(|b| {
                    (b.lin_vel[0].powi(2) + b.lin_vel[1].powi(2) + b.lin_vel[2].powi(2)).sqrt()
                        < 0.02
                })
            } else {
                false
            };
            out.insert(
                g.name.clone(),
                GoalStatus {
                    met,
                    first_s: if met {
                        Some(self.current_time_s())
                    } else {
                        None
                    },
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
