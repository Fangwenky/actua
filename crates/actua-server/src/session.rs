// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Stateful native MuJoCo simulation session managed by `actua-server`.

use crate::protocol::{
    clamp_handoff_blend_ms, encode_base64, is_safe_branch_id, is_safe_camera_id,
    mujoco_quat_to_studio, studio_quat_to_mujoco, AuthoritySource, CameraPipEncoding,
    ClientInterveneAction, ClientToServerMessage, ContactForceSample, ControlState,
    DatasetExportFormat, DragIkSource, GoalStatus, JointTelemetrySample, PerturbationOp,
    PlaybackAction, PolicyClockMode, PresetDescriptor, RigidBodyPose, ServerToClientMessage,
    SimEventRecord, SitePoseCompact, TakeoverSpan, TelemetrySnapshot, TimelineBranch,
    TimelineMarker, DEFAULT_HANDOFF_BLEND_MS, MAX_CAMERA_PIP_B64_LENGTH, MAX_CAMERA_PIP_DIMENSION,
    MAX_DRAG_IK_LINEAR_VEL_M_S, MAX_EXPORT_PATH_LEN, MAX_HUMAN_DIFF_METRIC_KEYS,
    MAX_HUMAN_DIFF_SUMMARY_LEN, MAX_JOINT_TELEMETRY_COUNT, MAX_UPLOAD_FILES,
    MAX_UPLOAD_SINGLE_FILE_BYTES, MAX_UPLOAD_TOTAL_BYTES, STUDIO_PROTOCOL_VERSION,
};
use actua_dsl::{load_any_model, AutoStageOptions, LoadedModel};
use actua_kernel::{
    blend_handoff_action, canonical_pair, compute_embodied_metrics, compute_spring_damper_force,
    encode_f32_le_b64, evaluate_goal_expression, validate_and_normalize_quat, CompiledSceneGraph,
    GoalEvalContext, HandoffBlendCurve, Perturbation, RenderSnapshot, SanitizedRobotXml, SceneSpec,
    SimKernel, SimStateBlob, SpringDamperParams, DEFAULT_SPRING_KD, DEFAULT_SPRING_KP,
    DEFAULT_SPRING_MAX_FORCE_N,
};
use actua_mj::{DragIkConfig, DragIkTarget, MuJoCoKernel};
use actua_render::{RgbdCamera, RgbdRenderer, SceneGeometry};
use actua_timeline::{
    collect_dsl_vfs_assets, export_lerobot_v2, export_rlds, record_actuabundle,
    record_dataset_episode, replay_from_root, ActorKind, ArbiterState, CausalMetricSnapshot,
    HumanCausalDiffTracker, HumanInterventionRecord, InterventionEvent, InterventionKind,
    InterventionPayload, PollHumanDiff, TimelineStore,
};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::fs;
use std::path::{Component, Path, PathBuf};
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
    // Phase 3 (M3) Drag-IK takeover, smoothstep handoff, causal diff, and sandboxed export state
    dsl_source: String,
    export_root: Option<PathBuf>,
    asset_search_roots: Vec<PathBuf>,
    human_diff_tracker: HumanCausalDiffTracker,
    takeover_before_snapshot: Option<CausalMetricSnapshot>,
    takeover_entity: Option<String>,
    last_human_joint_targets: BTreeMap<String, f64>,
    handoff_start_targets: BTreeMap<String, f64>,
    handoff_goal_targets: BTreeMap<String, f64>,
    next_diff_seq: u64,
    /// Pending `ControlTransition` events per branch flushed on the next `advance_branch`
    /// so `TimelineStore` and dataset exporters retain exact multi-frame `HUMAN_TAKEOVER`
    /// and `HANDOFF_BLENDING` state spans.
    pending_control_transitions: HashMap<String, Vec<InterventionEvent>>,
    // v0.2 / WS 0.4.0 compiled scene graph & hot-reload support
    cached_scene_graph: CompiledSceneGraph,
    cached_render_snapshot: Option<RenderSnapshot>,
    standalone_mjcf: Option<SanitizedRobotXml>,
    keyframe_override: Option<String>,
    next_upload_seq: u64,
}

impl StudioSession {
    pub fn from_scene(
        scene_id: impl Into<String>,
        scene_name: impl Into<String>,
        dsl_source: impl Into<String>,
        scene: SceneSpec,
    ) -> Result<Self, String> {
        let sid = scene_id.into();
        let sname = scene_name.into();
        let dsl_str = dsl_source.into();
        let kernel = MuJoCoKernel::from_scene(&scene).map_err(|e| e.to_string())?;
        Self::from_compiled_parts(sid, sname, dsl_str, scene, kernel, None, None)
    }

    /// Construct a `StudioSession` from any `LoadedModel` produced by `actua_dsl::load_any_model`
    /// (`.actua`, `.xml`/`.mjcf`, `.urdf`, `.stl`, `.obj`, `.glb`).
    pub fn from_loaded_model(loaded: LoadedModel) -> Result<Self, String> {
        let kernel = if let Some(ref mjcf) = loaded.standalone_mjcf {
            MuJoCoKernel::from_sanitized_mjcf(
                mjcf,
                loaded.scene.clone(),
                loaded.keyframe.as_deref(),
            )
            .map_err(|e| e.to_string())?
        } else {
            MuJoCoKernel::from_scene(&loaded.scene).map_err(|e| e.to_string())?
        };
        Self::from_compiled_parts(
            loaded.scene_id,
            loaded.scene_name,
            loaded.dsl_source,
            loaded.scene,
            kernel,
            loaded.standalone_mjcf,
            loaded.keyframe,
        )
    }

    fn from_compiled_parts(
        scene_id: String,
        scene_name: String,
        dsl_str: String,
        scene: SceneSpec,
        mut kernel: MuJoCoKernel,
        standalone_mjcf: Option<SanitizedRobotXml>,
        keyframe_override: Option<String>,
    ) -> Result<Self, String> {
        let prov = kernel.provenance();
        let dt_ns = ((kernel.dt() * 1_000_000_000.0).round().max(1.0)) as u64;
        let cached_scene_graph = kernel.extract_scene_graph(&scene_id, &scene_name);
        let mut store = TimelineStore::new(128, 250);
        let root = store.register_root(dsl_str.clone(), scene.clone(), &prov);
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
            scene_id,
            scene_name,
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
            dsl_source: dsl_str,
            export_root: None,
            asset_search_roots: Vec::new(),
            human_diff_tracker: HumanCausalDiffTracker::new(),
            takeover_before_snapshot: None,
            takeover_entity: None,
            last_human_joint_targets: BTreeMap::new(),
            handoff_start_targets: BTreeMap::new(),
            handoff_goal_targets: BTreeMap::new(),
            next_diff_seq: 1,
            pending_control_transitions: {
                let mut m = HashMap::new();
                m.insert(
                    "main".to_string(),
                    vec![InterventionEvent {
                        event_id: 0,
                        step: 0,
                        actor: ActorKind::Policy,
                        kind: InterventionKind::ControlTakeover,
                        entity: None,
                        payload: InterventionPayload::ControlTransition {
                            new_state: ArbiterState::PolicyAutonomous,
                            reset_action_chunk: false,
                        },
                    }],
                );
                m
            },
            cached_scene_graph,
            cached_render_snapshot: None,
            standalone_mjcf,
            keyframe_override,
            next_upload_seq: 1,
        })
    }

    fn rebuild_fresh_kernel(&self) -> Result<MuJoCoKernel, String> {
        if let Some(ref mjcf) = self.standalone_mjcf {
            MuJoCoKernel::from_sanitized_mjcf(
                mjcf,
                self.scene.clone(),
                self.keyframe_override.as_deref(),
            )
            .map_err(|e| e.to_string())
        } else {
            MuJoCoKernel::from_scene(&self.scene).map_err(|e| e.to_string())
        }
    }

    /// Return the compiled scene graph (`schema_ver = "0.4.0"`), optionally filtering collision-only geoms.
    pub fn scene_graph(&self, include_collision: bool) -> CompiledSceneGraph {
        self.cached_scene_graph
            .filtered_for_collision(include_collision)
    }

    /// Current compiled scene graph SHA-256 hash (`"sha256:..."`).
    pub fn scene_graph_hash(&self) -> &str {
        &self.cached_scene_graph.scene_graph_hash
    }

    /// Active model degrees of freedom (`nv`).
    pub fn dof_count(&self) -> usize {
        self.kernels
            .get(&self.active_branch_id)
            .map(|k| k.nv())
            .unwrap_or(0)
    }

    /// Return built-in presets catalog matching SimArchitect §1.4.
    pub fn list_presets(&self) -> Vec<PresetDescriptor> {
        let base = self.discover_examples_root();
        let defs = [
            (
                "franka_panda",
                "Franka Emika Panda (7-DoF)",
                "7-DoF industrial cobot arm + 2-finger tendon split gripper (Apache-2.0)",
                "mjcf",
                "robots/franka_emika_panda/panda.xml",
                "Apache-2.0",
            ),
            (
                "so_arm100",
                "SO-ARM100 (6-DoF MJCF)",
                "LeRobot desktop 5-DoF arm + 1-DoF jaw gripper MJCF (Apache-2.0)",
                "mjcf",
                "robots/trs_so_arm100/so_arm100.xml",
                "Apache-2.0",
            ),
            (
                "so100_urdf",
                "SO-ARM100 (Official ROS URDF)",
                "Official TheRobotStudio SO-100 ROS URDF with visual/collision meshes (Apache-2.0)",
                "urdf",
                "robots/trs_so_arm100/so100.urdf",
                "Apache-2.0",
            ),
            (
                "iso_flange_cad",
                "ISO-9409-1-50-4-M6 Vision Flange CAD",
                "Watertight eccentric robot vision flange & gusseted bracket STL (Apache-2.0)",
                "mesh",
                "assets/iso_flange_bracket.stl",
                "Apache-2.0",
            ),
            (
                "physics_ramp",
                "Physics Lab Ramp",
                "Actua DSL inclined ramp slider friction & bumper impact lab (Apache-2.0)",
                "actua",
                "scenario_a_ramp.actua",
                "Apache-2.0",
            ),
        ];
        defs.iter()
            .map(|(id, name, desc, kind, rel, lic)| {
                let available = base
                    .as_ref()
                    .map(|root| root.join(rel).is_file())
                    .unwrap_or(false);
                PresetDescriptor {
                    id: (*id).to_string(),
                    name: (*name).to_string(),
                    description: (*desc).to_string(),
                    kind: (*kind).to_string(),
                    path: format!("examples/{rel}"),
                    license: (*lic).to_string(),
                    available,
                }
            })
            .collect()
    }

    fn discover_examples_root(&self) -> Option<PathBuf> {
        let mut candidates: Vec<PathBuf> = Vec::new();
        if let Some(ref root) = self.export_root {
            candidates.push(root.join("examples"));
            candidates.push(root.clone());
        }
        for r in &self.asset_search_roots {
            candidates.push(r.join("examples"));
            candidates.push(r.clone());
            if let Some(p) = r.parent() {
                candidates.push(p.join("examples"));
                candidates.push(p.to_path_buf());
                if let Some(gp) = p.parent() {
                    candidates.push(gp.join("examples"));
                    candidates.push(gp.to_path_buf());
                }
            }
        }
        if let Ok(cwd) = std::env::current_dir() {
            candidates.push(cwd.join("examples"));
            candidates.push(cwd);
        }
        // Workspace compile-time fallback for cargo tests / local runs
        let manifest_examples = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("examples");
        candidates.push(manifest_examples);

        candidates.into_iter().find(|c| {
            c.join("robots/franka_emika_panda/panda.xml").is_file()
                || c.join("scenario_a_ramp.actua").is_file()
        })
    }

    /// Hot-reload the live session from a built-in preset ID (`POST /api/load { "preset": ... }`).
    pub fn load_preset(&mut self, preset_id: &str) -> Result<Vec<ServerToClientMessage>, String> {
        let presets = self.list_presets();
        let Some(desc) = presets.into_iter().find(|p| p.id == preset_id) else {
            return Err(format!("unknown preset '{preset_id}'"));
        };
        let Some(examples_root) = self.discover_examples_root() else {
            return Err("examples directory not found for preset loading".to_string());
        };
        let rel = desc.path.strip_prefix("examples/").unwrap_or(&desc.path);
        let target = examples_root.join(rel);
        if !target.is_file() {
            return Err(format!(
                "preset '{preset_id}' asset not found at '{}'",
                target.display()
            ));
        }
        let canon_examples =
            fs::canonicalize(&examples_root).unwrap_or_else(|_| examples_root.clone());
        let opts = AutoStageOptions {
            sandbox_roots: vec![canon_examples],
            ..AutoStageOptions::default()
        };
        let mut loaded = load_any_model(&target, &opts)?;
        loaded.scene_id = desc.id;
        loaded.scene_name = desc.name;
        self.reload_from_loaded_model(loaded, "scene_switch")
    }

    /// Hot-reload the live session from sandboxed uploaded file buffers (`POST /api/load`).
    ///
    /// Enforces strict per-file (`<= 16 MiB`), total (`<= 32 MiB`), file count (`<= 128`),
    /// anti-traversal, anti-symlink, and anti-XXE sandboxing before compiling.
    pub fn load_uploaded_files(
        &mut self,
        files: Vec<(String, Vec<u8>)>,
        entry_override: Option<String>,
    ) -> Result<Vec<ServerToClientMessage>, String> {
        if files.is_empty() {
            return Err("upload must contain at least one file".to_string());
        }
        if files.len() > MAX_UPLOAD_FILES {
            return Err(format!(
                "upload exceeds maximum file count ({MAX_UPLOAD_FILES})"
            ));
        }
        let mut total_bytes = 0usize;
        let mut seen_filenames_ci: HashSet<String> = HashSet::with_capacity(files.len());
        for (fname, bytes) in &files {
            validate_upload_relative_path(fname)?;
            let norm_ci = fname.to_ascii_lowercase();
            if !seen_filenames_ci.insert(norm_ci) {
                return Err(format!(
                    "duplicate upload filename '{fname}' (case-insensitive collision)"
                ));
            }
            if bytes.len() > MAX_UPLOAD_SINGLE_FILE_BYTES {
                return Err(format!(
                    "uploaded file '{fname}' exceeds 16 MiB limit ({} bytes)",
                    bytes.len()
                ));
            }
            total_bytes = total_bytes.saturating_add(bytes.len());
            if total_bytes > MAX_UPLOAD_TOTAL_BYTES {
                return Err(format!(
                    "total upload payload exceeds 32 MiB limit ({total_bytes} bytes)"
                ));
            }
        }
        if let Some(ref entry) = entry_override {
            validate_upload_relative_path(entry)?;
        }

        let seq = self.next_upload_seq;
        self.next_upload_seq += 1;
        let sandbox_dir = std::env::temp_dir().join(format!(
            "actua-upload-{}-{}-{seq}",
            std::process::id(),
            now_unix_ms()
        ));
        let _ = fs::remove_dir_all(&sandbox_dir);
        fs::create_dir_all(&sandbox_dir)
            .map_err(|e| format!("failed to create upload sandbox: {e}"))?;

        struct TempDirGuard(PathBuf);
        impl Drop for TempDirGuard {
            fn drop(&mut self) {
                let _ = fs::remove_dir_all(&self.0);
            }
        }
        let _guard = TempDirGuard(sandbox_dir.clone());
        let canon_sandbox = fs::canonicalize(&sandbox_dir)
            .map_err(|e| format!("failed to canonicalize upload sandbox: {e}"))?;

        let mut written_paths: Vec<(String, PathBuf)> = Vec::with_capacity(files.len());
        for (fname, bytes) in files {
            let dest = canon_sandbox.join(&fname);
            if !dest.starts_with(&canon_sandbox) {
                return Err(format!("upload path '{fname}' escapes sandbox"));
            }
            if let Some(parent) = dest.parent() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("failed to stage upload subdirectory: {e}"))?;
            }
            fs::write(&dest, bytes)
                .map_err(|e| format!("failed to stage uploaded file '{fname}': {e}"))?;
            written_paths.push((fname, dest));
        }

        let entry_path = if let Some(entry_name) = entry_override {
            written_paths
                .iter()
                .find(|(n, _)| n == &entry_name)
                .map(|(_, p)| p.clone())
                .ok_or_else(|| format!("entry file '{entry_name}' not found in uploaded files"))?
        } else {
            // Auto-select primary entry file (.actua > .xml/.mjcf > .urdf > mesh)
            let priority = |name: &str| -> u8 {
                let l = name.to_ascii_lowercase();
                if l.ends_with(".actua") {
                    0
                } else if l.ends_with(".xml") || l.ends_with(".mjcf") {
                    1
                } else if l.ends_with(".urdf") {
                    2
                } else if l.ends_with(".stl") || l.ends_with(".obj") || l.ends_with(".glb") {
                    3
                } else {
                    9
                }
            };
            written_paths
                .iter()
                .min_by_key(|(n, _)| priority(n))
                .map(|(_, p)| p.clone())
                .ok_or_else(|| "no loadable entry file in upload".to_string())?
        };

        let opts = AutoStageOptions {
            sandbox_roots: vec![canon_sandbox.clone()],
            cache_dir: Some(canon_sandbox.join(".actua-cache")),
            ..AutoStageOptions::default()
        };
        let loaded = load_any_model(&entry_path, &opts)?;
        self.reload_from_loaded_model(loaded, "scene_switch")
    }

    /// Atomically hot-reload the live session with `loaded` and return WS broadcast frames
    /// starting with `scene_graph_invalidated`.
    pub fn reload_from_loaded_model(
        &mut self,
        loaded: LoadedModel,
        reason: &str,
    ) -> Result<Vec<ServerToClientMessage>, String> {
        let mut new_sess = Self::from_loaded_model(loaded)?;
        new_sess.session_id = self.session_id.clone();
        new_sess.export_root = self.export_root.clone();
        new_sess.asset_search_roots = self.asset_search_roots.clone();
        new_sess.next_upload_seq = self.next_upload_seq;
        *self = new_sess;

        let mut bcast = vec![
            ServerToClientMessage::SceneGraphInvalidated {
                scene_graph_hash: self.cached_scene_graph.scene_graph_hash.clone(),
                scene_graph_url: "/api/scene-graph".to_string(),
                reason: reason.to_string(),
                sim_step: self.current_step(),
            },
            self.build_session_hello(),
            self.build_timeline_sync(),
            self.build_pose_frame(),
        ];
        bcast.extend(self.build_embodied_stream_frames());
        Ok(bcast)
    }

    /// Configure the `--root` sandbox directory allowed for `export_dataset` writes.
    pub fn with_export_root(mut self, root: PathBuf) -> Self {
        self.export_root = Some(root);
        self
    }

    /// Configure search roots used to inline relative DSL assets into `.actuabundle` exports.
    pub fn with_asset_search_roots(mut self, roots: Vec<PathBuf>) -> Self {
        self.asset_search_roots = roots;
        self
    }

    /// Poll structured `< 300`-token causal diff of human interventions on the active branch.
    pub fn poll_human_diff(&mut self, since_event_id: Option<u64>) -> PollHumanDiff {
        self.human_diff_tracker
            .poll(&self.active_branch_id, since_event_id)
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
            scene_graph_url: Some("/api/scene-graph".to_string()),
            scene_graph_hash: Some(self.cached_scene_graph.scene_graph_hash.clone()),
            coordinate_frame: Some("mujoco_z_up".to_string()),
            dof_count: Some(self.dof_count()),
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
        let snap = self
            .cached_render_snapshot
            .get_or_insert_with(RenderSnapshot::default);
        kernel.update_render_snapshot(snap);
        if snap.cameras.is_empty() {
            return Vec::new();
        }
        let step = self.current_step();
        let sim_time_ns = step * self.dt_ns;
        let renderer = self.rgbd_renderer.get_or_insert_with(RgbdRenderer::new);
        let snap = self
            .cached_render_snapshot
            .as_ref()
            .expect("cached_render_snapshot initialized above");
        let geom = SceneGeometry::from_snapshot(snap);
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
            let frame = renderer.render_geometry(&geom, &cam);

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

    #[allow(clippy::too_many_arguments)]
    fn handle_drag_ik_target(
        &mut self,
        target_pos: [f64; 3],
        target_quat_studio: [f64; 4],
        gripper_open: f64,
        max_linear_vel_m_s: f64,
        source: DragIkSource,
        steps: Option<u64>,
    ) -> Vec<ServerToClientMessage> {
        let mut out = Vec::new();
        if !target_pos.iter().all(|c| c.is_finite()) {
            return out;
        }
        let target_quat_wxyz = match validate_and_normalize_quat(target_quat_studio) {
            Ok(norm_xyzw) => Some(studio_quat_to_mujoco(norm_xyzw)),
            Err(_) => return out,
        };
        if !gripper_open.is_finite() || !(0.0..=1.0).contains(&gripper_open) {
            return out;
        }
        if !max_linear_vel_m_s.is_finite()
            || max_linear_vel_m_s <= 0.0
            || max_linear_vel_m_s > MAX_DRAG_IK_LINEAR_VEL_M_S
        {
            return out;
        }
        let active = self.active_branch_id.clone();

        let actor_str = "human:teleop_ik";
        let robot_ent = self
            .scene
            .entities
            .iter()
            .find(|e| e.robot.is_some())
            .map(|e| e.name.clone())
            .unwrap_or_else(|| "arm".to_string());
        let site_name = self
            .scene
            .entities
            .iter()
            .find(|e| e.name == robot_ent)
            .and_then(|e| e.robot.as_ref())
            .and_then(|r| r.ee_site.as_deref())
            .map(|s| format!("{robot_ent}.{s}"))
            .or_else(|| {
                self.cached_scene_graph
                    .sites
                    .iter()
                    .find(|s| s.is_ee)
                    .map(|s| s.name.clone())
            })
            .unwrap_or_else(|| format!("{robot_ent}.ee"));

        // Auto-engage HUMAN_TAKEOVER with reset_action_chunk=true when operator drags EE gizmo (PRD §4.3)
        if self.arbiter != ArbiterState::HumanTakeover {
            let step = self.current_step();
            if let Ok((prev, new_state)) =
                self.transition_arbiter(ArbiterState::HumanTakeover, true)
            {
                self.playing = false;
                self.last_handoff_tick = None;
                self.perturbation_clear_step = None;
                self.perturbation_settle_deadline = None;
                self.reset_action_chunk_count += 1;
                self.takeover_started = Some((step, self.current_time_s()));
                self.takeover_entity = Some(robot_ent.clone());
                self.takeover_before_snapshot =
                    Some(self.capture_causal_snapshot(&active, Some(&robot_ent)));
                self.snapshot_current_actuator_targets(&active);
                out.push(ServerToClientMessage::ControlStateChange {
                    prev_state: prev,
                    new_state,
                    sim_step: step,
                    reset_action_chunk: true,
                    blend_duration_ms: 0,
                    reason: Some("drag_ik_takeover_engaged".to_string()),
                });
            } else {
                return out;
            }
        }

        let head_step = match self.ensure_kernel_at_head(&active) {
            Ok(s) => s,
            Err(_) => return out,
        };
        let n_steps = steps.unwrap_or(1).clamp(1, 50);
        let dt_s = (self.dt_ns as f64) * 1e-9;

        // Convert linear end-effector velocity cap (m/s) into safe per-step target & joint velocity limit.
        let clamped_target_pos = if let Some(cur_ee) = self
            .kernels
            .get(&active)
            .and_then(|k| k.site_state(&site_name))
            .map(|s| s.pos)
        {
            let max_step_dist = (max_linear_vel_m_s * dt_s * (n_steps as f64)).max(0.005);
            let dx = target_pos[0] - cur_ee[0];
            let dy = target_pos[1] - cur_ee[1];
            let dz = target_pos[2] - cur_ee[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist > max_step_dist && dist > 1e-9 {
                let s = max_step_dist / dist;
                [cur_ee[0] + dx * s, cur_ee[1] + dy * s, cur_ee[2] + dz * s]
            } else {
                target_pos
            }
        } else {
            target_pos
        };
        let max_joint_vel = (max_linear_vel_m_s / 0.25).clamp(0.25, 6.0);

        let ik_target = DragIkTarget {
            site_name: site_name.clone(),
            target_pos: clamped_target_pos,
            target_quat_wxyz,
            arm_joints: Vec::new(),
        };
        let ik_cfg = DragIkConfig {
            max_joint_vel_rad_s: max_joint_vel,
            step_dt_s: Some((dt_s * (n_steps as f64)).max(dt_s)),
            max_iterations: 6,
            ..DragIkConfig::default()
        };

        let sol = {
            let Some(k) = self.kernels.get(&active) else {
                return out;
            };
            match k.solve_drag_ik(&ik_target, &ik_cfg) {
                Ok(s) => s,
                Err(_) => return out,
            }
        };

        let mut tl_events = self.drain_control_transitions(&active, head_step);
        tl_events.reserve(sol.actuator_names.len() + 2);
        for (aname, &q_val) in sol.actuator_names.iter().zip(sol.q_target.iter()) {
            self.last_human_joint_targets.insert(aname.clone(), q_val);
            tl_events.push(InterventionEvent {
                event_id: 0,
                step: head_step,
                actor: ActorKind::HumanTeleop,
                kind: InterventionKind::ActionCmd,
                entity: Some(robot_ent.clone()),
                payload: InterventionPayload::SetControl {
                    actuator: aname.clone(),
                    value: q_val,
                },
            });
        }
        let g_clamped = gripper_open.clamp(0.0, 1.0);
        if let Some(r_ent) = self.scene.entities.iter().find(|e| e.name == robot_ent) {
            if let Some(gspec) = r_ent.robot.as_ref().and_then(|r| r.gripper.as_ref()) {
                let g_pos = gspec.close_pos + g_clamped * (gspec.open_pos - gspec.close_pos);
                let live_acts = self
                    .kernels
                    .get(&active)
                    .map(|k| k.actuator_states())
                    .unwrap_or_default();
                let mut matched_any = false;
                for gj in &gspec.joints {
                    let full_j = format!("{robot_ent}.{gj}");
                    if let Some(a) = live_acts
                        .iter()
                        .find(|a| a.joint == full_j || a.name == format!("{full_j}_act"))
                    {
                        matched_any = true;
                        self.last_human_joint_targets.insert(a.name.clone(), g_pos);
                        tl_events.push(InterventionEvent {
                            event_id: 0,
                            step: head_step,
                            actor: ActorKind::HumanTeleop,
                            kind: InterventionKind::ActionCmd,
                            entity: Some(robot_ent.clone()),
                            payload: InterventionPayload::SetControl {
                                actuator: a.name.clone(),
                                value: g_pos,
                            },
                        });
                    }
                }
                // Fallback for tendon-driven parallel grippers (e.g. Franka Panda `split` tendon `actuator8`).
                if !matched_any {
                    let robot_prefix = format!("{robot_ent}.");
                    if let Some(a) = live_acts.iter().find(|a| {
                        a.tendon.is_some()
                            && (a.name.starts_with(&robot_prefix)
                                || !sol.actuator_names.contains(&a.name))
                    }) {
                        let val = if a.ctrl_range[1] > a.ctrl_range[0] {
                            a.ctrl_range[0] + g_clamped * (a.ctrl_range[1] - a.ctrl_range[0])
                        } else {
                            g_pos
                        };
                        self.last_human_joint_targets.insert(a.name.clone(), val);
                        tl_events.push(InterventionEvent {
                            event_id: 0,
                            step: head_step,
                            actor: ActorKind::HumanTeleop,
                            kind: InterventionKind::ActionCmd,
                            entity: Some(robot_ent.clone()),
                            payload: InterventionPayload::SetControl {
                                actuator: a.name.clone(),
                                value: val,
                            },
                        });
                    }
                }
            }
        }

        if let Some(mut k) = self.kernels.remove(&active) {
            if self
                .store
                .advance_branch(&active, n_steps, tl_events, &mut k)
                .is_ok()
            {
                self.branch_step_cursor
                    .insert(active.clone(), head_step + n_steps);
            }
            self.kernels.insert(active.clone(), k);
            self.record_active_contacts(&active);
        }

        let source_str = match source {
            DragIkSource::MouseGizmo => "mouse_gizmo",
            DragIkSource::Keyboard => "keyboard",
            DragIkSource::Gamepad => "gamepad",
        };
        let ev = self.push_event(
            head_step,
            &active,
            actor_str,
            "human",
            "drag_ik_target",
            Some(site_name),
            format!("Drag-IK target on '{robot_ent}' ({source_str})"),
            format!(
                "6-DoF DLS IK pos_err={:.1}mm rot_err={:.3}rad (lambda={:.3}).",
                sol.pos_err_m * 1000.0,
                sol.rot_err_rad,
                sol.damping_used
            ),
            Some(serde_json::json!({
                "target_pos": target_pos,
                "gripper_open": g_clamped,
                "max_linear_vel_m_s": max_linear_vel_m_s,
                "source": source_str,
                "pos_err_m": sol.pos_err_m,
                "rot_err_rad": sol.rot_err_rad,
                "damping": sol.damping_used,
            })),
        );
        out.push(ServerToClientMessage::EventAppended { event: ev });
        out.push(self.build_pose_frame());
        if let Some(jtf) = self.build_joint_telemetry_frame() {
            out.push(jtf);
        }
        out
    }

    fn handle_export_dataset(
        &mut self,
        format: DatasetExportFormat,
        branch_id: &str,
        include_cameras: bool,
        out_override: Option<&str>,
    ) -> ServerToClientMessage {
        let count_human_steps = |events: &[InterventionEvent]| -> u64 {
            events
                .iter()
                .filter(|e| matches!(e.actor, ActorKind::HumanViewport | ActorKind::HumanTeleop))
                .map(|e| e.step)
                .collect::<BTreeSet<u64>>()
                .len() as u64
        };

        let make_err = |episode_steps: u64, human_steps: u64, msg: String| {
            let err_trunc: String = msg.chars().take(MAX_EXPORT_PATH_LEN).collect();
            ServerToClientMessage::ExportResult {
                format,
                ok: false,
                output_path: String::new(),
                episode_steps,
                human_intervention_steps: human_steps,
                sha256: String::new(),
                error: Some(err_trunc),
            }
        };

        if !is_safe_branch_id(branch_id) {
            return make_err(
                0,
                0,
                format!("invalid branch_id '{branch_id}' (fails Studio safe branch regex)"),
            );
        }
        let Some(&head_id) = self.store.branches.get(branch_id) else {
            return make_err(0, 0, format!("unknown branch '{branch_id}'"));
        };
        let head = self.store.nodes[&head_id].clone();
        let events = match self.store.branch_events(branch_id) {
            Ok(e) => e,
            Err(e) => return make_err(head.step, 0, e.to_string()),
        };
        let human_steps = count_human_steps(&events);

        let Some(ref root) = self.export_root else {
            return make_err(
                head.step,
                human_steps,
                "export_dataset disabled: no --root export sandbox configured on actua-server"
                    .to_string(),
            );
        };
        let default_rel = match format {
            DatasetExportFormat::Actuabundle => format!(
                "{}_{}_step{}.actuabundle",
                sanitize_export_token(&self.scene_name),
                sanitize_export_token(branch_id),
                head.step
            ),
            DatasetExportFormat::Lerobot => format!(
                "{}_{}_step{}_lerobot",
                sanitize_export_token(&self.scene_name),
                sanitize_export_token(branch_id),
                head.step
            ),
            DatasetExportFormat::Rlds => format!(
                "{}_{}_step{}_rlds",
                sanitize_export_token(&self.scene_name),
                sanitize_export_token(branch_id),
                head.step
            ),
        };
        let rel_out = out_override.unwrap_or(&default_rel);
        let dest = match resolve_sandboxed_export_path(root, rel_out) {
            Ok(p) => p,
            Err(e) => return make_err(head.step, human_steps, e),
        };

        let mut replay_kernel = match MuJoCoKernel::from_scene(&self.scene) {
            Ok(k) => k,
            Err(e) => return make_err(head.step, human_steps, e.to_string()),
        };

        match format {
            DatasetExportFormat::Actuabundle => {
                let summary = self.store.observe_summary(branch_id, 100).ok();
                let vfs_assets =
                    match collect_dsl_vfs_assets(&self.dsl_source, &self.asset_search_roots) {
                        Ok(v) => v,
                        Err(e) => return make_err(head.step, human_steps, e.to_string()),
                    };
                let bundle = match record_actuabundle(
                    self.scene_name.clone(),
                    branch_id.to_string(),
                    self.dsl_source.clone(),
                    &self.scene,
                    vfs_assets,
                    head.seed,
                    head.step,
                    &events,
                    &mut replay_kernel,
                    summary,
                ) {
                    Ok(b) => b,
                    Err(e) => return make_err(head.step, human_steps, e.to_string()),
                };
                match bundle.save_to_path(&dest) {
                    Ok(_bytes) => {
                        let out_str: String = dest
                            .display()
                            .to_string()
                            .chars()
                            .take(MAX_EXPORT_PATH_LEN)
                            .collect();
                        ServerToClientMessage::ExportResult {
                            format,
                            ok: true,
                            output_path: out_str,
                            episode_steps: head.step,
                            human_intervention_steps: human_steps,
                            sha256: bundle.trajectory_sha256,
                            error: None,
                        }
                    }
                    Err(e) => make_err(head.step, human_steps, e.to_string()),
                }
            }
            DatasetExportFormat::Lerobot | DatasetExportFormat::Rlds => {
                let dt_s = replay_kernel.dt();
                let period = self
                    .scene
                    .world
                    .control_rate_hz
                    .map(|hz| ((1.0 / hz.max(1.0)) / dt_s).round().max(1.0) as u64)
                    .unwrap_or(10)
                    .max(1);
                let mut renderer = include_cameras.then(RgbdRenderer::new);
                let mut render_cb = |k: &dyn SimKernel, _frame_idx: u64| {
                    let mut out = BTreeMap::new();
                    if let Some(ref mut r) = renderer {
                        let snap = k.render_snapshot();
                        let geom = SceneGeometry::from_snapshot(&snap);
                        for ext in &snap.cameras {
                            let mut cam = RgbdCamera::from_extrinsics(ext);
                            cam.render_seg = false;
                            let frame = r.render_geometry(&geom, &cam);
                            out.insert(ext.name.clone(), frame.to_rgb_png());
                        }
                    }
                    out
                };
                let cb_opt = if include_cameras {
                    Some(&mut render_cb as actua_timeline::CameraFrameRenderer<'_>)
                } else {
                    None
                };
                let episode = match record_dataset_episode(
                    self.scene_name.clone(),
                    format!("actua studio demonstration: {}", self.scene_name),
                    &self.scene,
                    head.seed,
                    head.step.max(period),
                    period,
                    &events,
                    &mut replay_kernel,
                    cb_opt,
                ) {
                    Ok(ep) => ep,
                    Err(e) => return make_err(head.step, human_steps, e),
                };
                let rep = if format == DatasetExportFormat::Lerobot {
                    export_lerobot_v2(&dest, &episode, include_cameras)
                } else {
                    export_rlds(&dest, &episode, include_cameras)
                };
                match rep {
                    Ok(r) => {
                        let out_str: String =
                            r.output_dir.chars().take(MAX_EXPORT_PATH_LEN).collect();
                        ServerToClientMessage::ExportResult {
                            format,
                            ok: true,
                            output_path: out_str,
                            episode_steps: r.episode_steps,
                            human_intervention_steps: r.human_intervention_steps,
                            sha256: r.sha256,
                            error: None,
                        }
                    }
                    Err(e) => make_err(head.step, human_steps, e),
                }
            }
        }
    }

    fn build_human_diff_ready_msg(&mut self, diff: &PollHumanDiff) -> ServerToClientMessage {
        let diff_id = format!("diff_{:04}", self.next_diff_seq);
        self.next_diff_seq += 1;

        let cur_step = self.current_step();
        let (intervention_kind, entity, step_range, delta_summary, mut metric_deltas) =
            if let Some(last) = diff.human_interventions.last() {
                let first_start = diff
                    .human_interventions
                    .first()
                    .map(|e| e.step_range[0])
                    .unwrap_or(cur_step);
                let last_end = last.step_range[1].max(first_start);
                let mut md = BTreeMap::new();
                if let Some(v) = last.delta.peak_applied_force_n {
                    if v.is_finite() {
                        md.insert("peak_applied_force_N".to_string(), v);
                    }
                }
                if let Some(p) = last.delta.pos_m {
                    let norm = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
                    if norm.is_finite() {
                        md.insert(
                            "pos_delta_m".to_string(),
                            (norm * 10000.0).round() / 10000.0,
                        );
                    }
                }
                if let Some(ee) = last.delta.ee_displacement_m {
                    let norm = (ee[0] * ee[0] + ee[1] * ee[1] + ee[2] * ee[2]).sqrt();
                    if norm.is_finite() {
                        md.insert(
                            "ee_displacement_m".to_string(),
                            (norm * 10000.0).round() / 10000.0,
                        );
                    }
                }
                if let Some(imp) = last.delta.impulse_ns {
                    let norm = (imp[0] * imp[0] + imp[1] * imp[1] + imp[2] * imp[2]).sqrt();
                    if norm.is_finite() {
                        md.insert("impulse_ns".to_string(), (norm * 1000.0).round() / 1000.0);
                    }
                }
                if let Some(ref pd) = last.delta.param_delta {
                    if let Some((lhs, rhs)) = pd.split_once("->") {
                        let from_str = lhs.split('=').nth(1).unwrap_or(lhs).trim();
                        if let (Ok(from_v), Ok(to_v)) =
                            (from_str.parse::<f64>(), rhs.trim().parse::<f64>())
                        {
                            if from_v.is_finite() && to_v.is_finite() {
                                md.insert("param_delta".to_string(), to_v - from_v);
                            }
                        }
                    }
                }
                if let Some(ref ts) = last.delta.takeover_span {
                    if ts.dur_s.is_finite() {
                        md.insert("takeover_duration_s".to_string(), ts.dur_s);
                    }
                    md.insert("handoff_blend_ms".to_string(), ts.handoff_ms as f64);
                }
                if let Some(v) = last.causal_impact.ee_pos_err_delta_m {
                    if v.is_finite() {
                        md.insert("ee_pos_err_delta_m".to_string(), v);
                    }
                }
                let kind_s: String = last.kind.trim().chars().take(64).collect();
                let ent_s: String = last.entity.trim().chars().take(128).collect();
                let d_sum = serde_json::to_string(&last.delta).unwrap_or_default();
                (
                    if kind_s.is_empty() {
                        "human_intervention".to_string()
                    } else {
                        kind_s
                    },
                    if ent_s.is_empty() {
                        "scene".to_string()
                    } else {
                        ent_s
                    },
                    [first_start, last_end],
                    d_sum.chars().take(MAX_HUMAN_DIFF_SUMMARY_LEN).collect(),
                    md,
                )
            } else {
                (
                    "none".to_string(),
                    "scene".to_string(),
                    [cur_step, cur_step],
                    "No unconsumed human interventions.".to_string(),
                    BTreeMap::new(),
                )
            };

        while metric_deltas.len() > MAX_HUMAN_DIFF_METRIC_KEYS {
            if let Some(k) = metric_deltas.keys().next_back().cloned() {
                metric_deltas.remove(&k);
            } else {
                break;
            }
        }
        let cause_summary: String = diff
            .summary
            .chars()
            .take(MAX_HUMAN_DIFF_SUMMARY_LEN)
            .collect();
        let serialized_len = serde_json::to_string(diff)
            .map(|s| s.len())
            .unwrap_or(cause_summary.len());
        let token_estimate = serialized_len.div_ceil(4).max(1) as u64;

        ServerToClientMessage::HumanDiffReady {
            diff_id,
            intervention_kind,
            entity,
            step_range,
            delta_summary,
            metric_deltas,
            token_estimate,
            cause_summary,
        }
    }

    fn snapshot_current_actuator_targets(&mut self, branch: &str) {
        if let Some(k) = self.kernels.get(branch) {
            self.last_human_joint_targets.clear();
            for a in k.actuator_states() {
                self.last_human_joint_targets.insert(a.name, a.ctrl);
            }
            if self.handoff_goal_targets.is_empty() {
                self.handoff_goal_targets = self.last_human_joint_targets.clone();
            }
        }
    }

    fn capture_causal_snapshot(
        &mut self,
        branch: &str,
        entity: Option<&str>,
    ) -> CausalMetricSnapshot {
        let goals = self.collect_goals();
        let goal_bools: BTreeMap<String, bool> =
            goals.iter().map(|(k, v)| (k.clone(), v.met)).collect();
        let stage = if goal_bools.get("placed").copied().unwrap_or(false) {
            "placed".to_string()
        } else if goal_bools.get("lifted").copied().unwrap_or(false) {
            "lifted".to_string()
        } else if goal_bools.get("grasped").copied().unwrap_or(false) {
            "grasped".to_string()
        } else if goal_bools.values().any(|&v| v) {
            goal_bools
                .iter()
                .find(|(_, &v)| v)
                .map(|(k, _)| k.clone())
                .unwrap_or_else(|| "active".to_string())
        } else if self.scene.entities.iter().any(|e| e.robot.is_some()) {
            "reach".to_string()
        } else {
            "idle".to_string()
        };

        let Some(k) = self.kernels.get(branch) else {
            return CausalMetricSnapshot {
                stage,
                goals: goal_bools,
                ee_pos_err_m: None,
                ee_pos_m: None,
                entity_pos_m: None,
            };
        };
        let emb = compute_embodied_metrics(&self.scene, k, &goal_bools);
        let ee_pos_err_m = if emb.has_robot && emb.ee_pos_err_m.is_finite() {
            Some(emb.ee_pos_err_m)
        } else {
            None
        };
        let ee_pos_m = self
            .scene
            .entities
            .iter()
            .find(|e| e.robot.is_some())
            .and_then(|r| {
                let sname = format!(
                    "{}.{}",
                    r.name,
                    r.robot
                        .as_ref()
                        .and_then(|rs| rs.ee_site.as_deref())
                        .unwrap_or("ee")
                );
                k.site_state(&sname).map(|s| s.pos)
            });
        let entity_pos_m = entity.and_then(|name| k.body_state(name)).map(|b| b.pos);
        CausalMetricSnapshot {
            stage,
            goals: goal_bools,
            ee_pos_err_m,
            ee_pos_m,
            entity_pos_m,
        }
    }

    pub fn build_embodied_stream_frames(&mut self) -> Vec<ServerToClientMessage> {
        self.build_embodied_stream_frames_with_pip(true)
    }

    pub fn build_embodied_stream_frames_with_pip(
        &mut self,
        include_camera_pip: bool,
    ) -> Vec<ServerToClientMessage> {
        if !self.has_embodied_stream() {
            return Vec::new();
        }
        let mut msgs = Vec::new();
        if let Some(jtf) = self.build_joint_telemetry_frame() {
            msgs.push(jtf);
        }
        if include_camera_pip {
            msgs.extend(self.build_camera_pip_frames());
        }
        msgs.push(self.build_policy_status());
        msgs
    }

    pub fn build_pose_frame(&mut self) -> ServerToClientMessage {
        let step = self.current_step();
        let bodies = self.collect_rigid_body_poses();
        let (contacts, telemetry) = self.collect_contacts_and_telemetry();
        let goals = self.collect_goals();

        let (body_poses_f32_b64, joint_qpos_f32_b64, ee_sites) =
            if let Some(k) = self.kernels.get(&self.active_branch_id) {
                let bp = encode_f32_le_b64(&k.body_poses_f32());
                let jq = encode_f32_le_b64(&k.joint_qpos_f32());
                let ee_names: BTreeSet<&str> = self
                    .cached_scene_graph
                    .sites
                    .iter()
                    .filter(|s| s.is_ee)
                    .map(|s| s.name.as_str())
                    .collect();
                let sites: Vec<SitePoseCompact> = k
                    .site_states()
                    .into_iter()
                    .filter(|s| ee_names.contains(s.name.as_str()))
                    .map(|s| SitePoseCompact {
                        name: s.name,
                        pos: s.pos,
                        quat_wxyz: s.quat,
                    })
                    .collect();
                (Some(bp), Some(jq), Some(sites))
            } else {
                (None, None, None)
            };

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
            scene_graph_hash: Some(self.cached_scene_graph.scene_graph_hash.clone()),
            body_poses_f32_b64,
            joint_qpos_f32_b64,
            ee_sites,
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
        let branch = self.active_branch_id.clone();
        let step = self.branch_head_step(&branch);
        let actor = match next {
            ArbiterState::HumanTakeover
            | ArbiterState::HandoffBlending { .. }
            | ArbiterState::HumanPausedEdit => ActorKind::HumanTeleop,
            ArbiterState::PolicyUnderPerturbation => ActorKind::HumanViewport,
            _ => ActorKind::Policy,
        };
        self.pending_control_transitions
            .entry(branch)
            .or_default()
            .push(InterventionEvent {
                event_id: 0,
                step,
                actor,
                kind: InterventionKind::ControlTakeover,
                entity: None,
                payload: InterventionPayload::ControlTransition {
                    new_state: next,
                    reset_action_chunk,
                },
            });
        Ok((prev, next_wire))
    }

    fn drain_control_transitions(&mut self, branch: &str, step: u64) -> Vec<InterventionEvent> {
        let mut evs = self
            .pending_control_transitions
            .remove(branch)
            .unwrap_or_default();
        for ev in &mut evs {
            ev.step = step;
        }
        evs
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
        let mut k = self.rebuild_fresh_kernel()?;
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
        let mut blend_events = self.drain_control_transitions(&branch, head_step);
        let dt_ms = (self.dt_ns as f64) * 1e-6;
        if let ArbiterState::HandoffBlending {
            remaining_ms,
            total_ms,
            ..
        } = self.arbiter
        {
            if !self.handoff_start_targets.is_empty() && !self.handoff_goal_targets.is_empty() {
                let keys: Vec<String> = self.handoff_start_targets.keys().cloned().collect();
                let start_vec: Vec<f64> =
                    keys.iter().map(|k| self.handoff_start_targets[k]).collect();
                let goal_vec: Vec<f64> = keys
                    .iter()
                    .map(|k| {
                        self.handoff_goal_targets
                            .get(k)
                            .copied()
                            .unwrap_or(self.handoff_start_targets[k])
                    })
                    .collect();
                let elapsed_base = (total_ms - remaining_ms).max(0.0);
                for s in 0..extra_steps {
                    let t = ((elapsed_base + (s as f64 + 1.0) * dt_ms) / total_ms.max(1.0))
                        .clamp(0.0, 1.0);
                    let (blended, _) = blend_handoff_action(
                        &start_vec,
                        1.0,
                        &goal_vec,
                        1.0,
                        t,
                        HandoffBlendCurve::Smoothstep,
                    );
                    for (aname, val) in keys.iter().zip(blended.iter()) {
                        blend_events.push(InterventionEvent {
                            event_id: 0,
                            step: head_step + s,
                            actor: ActorKind::HumanTeleop,
                            kind: InterventionKind::ActionCmd,
                            entity: None,
                            payload: InterventionPayload::SetControl {
                                actuator: aname.clone(),
                                value: *val,
                            },
                        });
                    }
                }
            }
        }
        let mut kernel = self
            .kernels
            .remove(&branch)
            .ok_or_else(|| format!("missing kernel for branch '{branch}'"))?;
        let res = self
            .store
            .advance_branch(&branch, extra_steps, blend_events, &mut kernel);
        self.kernels.insert(branch.clone(), kernel);
        res.map_err(|e| e.to_string())?;
        self.branch_step_cursor.insert(branch.clone(), target_step);
        if matches!(self.arbiter, ArbiterState::HandoffBlending { .. }) {
            self.arbiter.step_countdown(extra_steps as f64 * dt_ms);
            self.control_state = arbiter_to_wire(self.arbiter);
            if self.arbiter == ArbiterState::PolicyAutonomous {
                self.last_handoff_tick = None;
            } else {
                // Keep wall-clock fallback aligned with active sim-time stepping.
                self.last_handoff_tick = Some(Instant::now());
            }
        }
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
            ClientToServerMessage::DragIkTarget {
                target_pos,
                target_quat,
                gripper_open,
                max_linear_vel_m_s,
                source,
                steps,
            } => (
                Vec::new(),
                self.handle_drag_ik_target(
                    target_pos,
                    target_quat,
                    gripper_open,
                    max_linear_vel_m_s,
                    source,
                    steps,
                ),
            ),
            ClientToServerMessage::ExportDataset {
                format,
                branch_id,
                include_cameras,
                out,
            } => (
                vec![self.handle_export_dataset(
                    format,
                    &branch_id,
                    include_cameras,
                    out.as_deref(),
                )],
                Vec::new(),
            ),
            ClientToServerMessage::SetJointTargets { targets } => {
                (Vec::new(), self.handle_set_joint_targets(&targets))
            }
            ClientToServerMessage::ResetHome => (Vec::new(), self.handle_reset_home()),
        }
    }

    fn handle_set_joint_targets(
        &mut self,
        targets: &BTreeMap<String, f64>,
    ) -> Vec<ServerToClientMessage> {
        if targets.is_empty() || targets.values().any(|v| !v.is_finite()) {
            return Vec::new();
        }
        let active = self.active_branch_id.clone();
        let head_step = match self.ensure_kernel_at_head(&active) {
            Ok(s) => s,
            Err(_) => return Vec::new(),
        };

        let applied = {
            let Some(k) = self.kernels.get_mut(&active) else {
                return Vec::new();
            };
            match k.set_joint_targets(targets) {
                Ok(a) => a,
                Err(_) => return Vec::new(),
            }
        };

        // Record applied actuator controls cleanly in TimelineStore & step 1 tick so physics responds immediately.
        let mut tl_events = self.drain_control_transitions(&active, head_step);
        for (name, val) in &applied {
            if self
                .kernels
                .get(&active)
                .and_then(|k| k.resolve_actuator(name))
                .is_some()
            {
                self.last_human_joint_targets.insert(name.clone(), *val);
                tl_events.push(InterventionEvent {
                    event_id: 0,
                    step: head_step,
                    actor: ActorKind::HumanTeleop,
                    kind: InterventionKind::ActionCmd,
                    entity: None,
                    payload: InterventionPayload::SetControl {
                        actuator: name.clone(),
                        value: *val,
                    },
                });
            }
        }
        if let Some(mut k) = self.kernels.remove(&active) {
            if self
                .store
                .advance_branch(&active, 1, tl_events, &mut k)
                .is_ok()
            {
                self.branch_step_cursor
                    .insert(active.clone(), head_step + 1);
            }
            self.kernels.insert(active.clone(), k);
            self.record_active_contacts(&active);
        }

        let mut out = vec![self.build_pose_frame()];
        if let Some(jtf) = self.build_joint_telemetry_frame() {
            out.push(jtf);
        }
        out
    }

    fn handle_reset_home(&mut self) -> Vec<ServerToClientMessage> {
        self.playing = false;
        let active = self.active_branch_id.clone();
        if let Some(k) = self.kernels.get_mut(&active) {
            let _ = k.reset_to_home();
        }
        let mut out = vec![self.build_pose_frame()];
        if let Some(jtf) = self.build_joint_telemetry_frame() {
            out.push(jtf);
        }
        out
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
                        .find(|e| !e.is_static && e.robot.is_none() && e.camera.is_none())
                        .or_else(|| self.scene.entities.iter().find(|e| !e.is_static))
                        .map(|e| e.name.clone())
                        .unwrap_or_default()
                });
                let released = payload
                    .as_ref()
                    .and_then(|v| v.get("released"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if action == ClientInterveneAction::DragPerturb && released {
                    if let Some(k) = self.kernels.get_mut(&active) {
                        if let Some(bh) = k.resolve_body(&ent) {
                            let _ = k.apply_perturbation(&Perturbation::ClearWrench { body: bh });
                        }
                    }
                    self.store.clear_active_spring_drag(&active, &ent);
                    self.perturbation_clear_step = None;
                    self.perturbation_settle_deadline = None;
                    if self.arbiter == ArbiterState::PolicyUnderPerturbation {
                        if let Ok((prev, new_state)) =
                            self.transition_arbiter(ArbiterState::PolicyAutonomous, false)
                        {
                            out.push(ServerToClientMessage::ControlStateChange {
                                prev_state: prev,
                                new_state,
                                sim_step: self.current_step(),
                                reset_action_chunk: false,
                                blend_duration_ms: 0,
                                reason: Some("drag_perturb_released".to_string()),
                            });
                        }
                    }
                    out.push(self.build_pose_frame());
                    return out;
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

                let before_snap = self.capture_causal_snapshot(&active, Some(&ent));
                let cur_body_state = self.kernels.get(&active).and_then(|k| k.body_state(&ent));

                // Deterministic virtual spring-damper drag whenever DragPerturb carries `target_pos`
                // or `delta_pos` (never teleports!). Rejects non-finite inputs cleanly.
                let explicit_target_pos = extract_vec3(payload.as_ref(), "target_pos");
                let explicit_delta_pos = extract_vec3(payload.as_ref(), "delta_pos");
                let explicit_force = extract_vec3(payload.as_ref(), "force");
                let explicit_impulse_ns = extract_vec3(payload.as_ref(), "impulse_ns");

                let use_spring_drag = action == ClientInterveneAction::DragPerturb
                    && (explicit_target_pos.is_some()
                        || (explicit_delta_pos.is_some()
                            && explicit_force.is_none()
                            && explicit_impulse_ns.is_none()));

                let (ev_payload, effective_force, description) = if use_spring_drag {
                    let target_pos = if let Some(tp) = explicit_target_pos {
                        tp
                    } else if let (Some(dp), Some(bs)) =
                        (explicit_delta_pos, cur_body_state.as_ref())
                    {
                        [bs.pos[0] + dp[0], bs.pos[1] + dp[1], bs.pos[2] + dp[2]]
                    } else {
                        return out;
                    };
                    let kp = payload
                        .as_ref()
                        .and_then(|v| v.get("kp"))
                        .and_then(Value::as_f64)
                        .unwrap_or(DEFAULT_SPRING_KP);
                    let kd = payload
                        .as_ref()
                        .and_then(|v| v.get("kd"))
                        .and_then(Value::as_f64)
                        .unwrap_or(DEFAULT_SPRING_KD);
                    let max_force_n = payload
                        .as_ref()
                        .and_then(|v| v.get("max_force_n").or_else(|| v.get("max_force")))
                        .and_then(Value::as_f64)
                        .unwrap_or(DEFAULT_SPRING_MAX_FORCE_N);
                    let Ok(params) = SpringDamperParams::new(target_pos, kp, kd, max_force_n)
                    else {
                        return out;
                    };
                    let est_force = cur_body_state
                        .as_ref()
                        .and_then(|bs| compute_spring_damper_force(bs.pos, bs.lin_vel, params).ok())
                        .unwrap_or([0.0; 3]);
                    let desc = format!(
                        "Virtual spring-damper target [{:.3}, {:.3}, {:.3}] (kp={:.1}, kd={:.1}, Fmax={:.1}N, {} steps) at step {head_step}.",
                        target_pos[0], target_pos[1], target_pos[2], kp, kd, max_force_n, duration_steps
                    );
                    (
                        InterventionPayload::DragForce {
                            target_pos,
                            kp,
                            kd,
                            max_force_n,
                            duration_steps,
                        },
                        est_force,
                        desc,
                    )
                } else {
                    let dt_s = (self.dt_ns as f64) * 1e-9;
                    let dur_s = (dt_s * (duration_steps as f64)).max(1e-6);
                    let force = if let Some(f) = explicit_force {
                        f
                    } else if let Some(imp) = explicit_impulse_ns {
                        // Convert requested physical impulse J (N*s) into equivalent force F = J / (duration_steps * dt_s) (N).
                        [imp[0] / dur_s, imp[1] / dur_s, imp[2] / dur_s]
                    } else {
                        [2.0, 0.0, 0.0]
                    };
                    if !force.iter().all(|c| c.is_finite()) {
                        return out;
                    }
                    let desc = format!(
                        "Wrench [{:.2}, {:.2}, {:.2}] N applied over {} steps at step {head_step}.",
                        force[0], force[1], force[2], duration_steps
                    );
                    (
                        InterventionPayload::ApplyWrench {
                            force,
                            torque: [0.0; 3],
                            duration_steps,
                        },
                        force,
                        desc,
                    )
                };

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

                let new_clear_step = head_step.saturating_add(duration_steps);
                self.perturbation_clear_step = Some(
                    self.perturbation_clear_step
                        .map_or(new_clear_step, |prev| prev.max(new_clear_step)),
                );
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
                let mut step_evs = self.drain_control_transitions(&active, head_step);
                step_evs.push(tl_ev);
                if let Some(mut k) = self.kernels.remove(&active) {
                    if self
                        .store
                        .advance_branch(&active, 1, step_evs, &mut k)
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
                let f_mag = (effective_force[0].powi(2)
                    + effective_force[1].powi(2)
                    + effective_force[2].powi(2))
                .sqrt();
                let after_snap = self.capture_causal_snapshot(&active, Some(&ent));
                if actor.starts_with("human") {
                    let dt_s = (self.dt_ns as f64) * 1e-9;
                    let dur_s = dt_s * (duration_steps as f64);
                    self.human_diff_tracker.record(HumanInterventionRecord {
                        event_id: 0,
                        branch: active.clone(),
                        kind: if action == ClientInterveneAction::DragPerturb {
                            "drag_perturb".to_string()
                        } else {
                            "apply_impulse".to_string()
                        },
                        actor: actor.clone(),
                        entity: ent.clone(),
                        start_step: head_step,
                        end_step: head_step + 1,
                        start_time_s: (head_step as f64) * dt_s,
                        end_time_s: ((head_step + 1) as f64) * dt_s,
                        peak_force_n: Some(f_mag),
                        impulse_ns: if action == ClientInterveneAction::ApplyImpulse {
                            Some([
                                effective_force[0] * dur_s,
                                effective_force[1] * dur_s,
                                effective_force[2] * dur_s,
                            ])
                        } else {
                            None
                        },
                        param_delta: None,
                        handoff_ms: None,
                        before: before_snap,
                        after: after_snap,
                    });
                }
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
                        delta_pos: explicit_delta_pos,
                        impulse_ns: Some(effective_force),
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
                    if use_spring_drag {
                        format!("Virtual spring-damper drag on '{ent}'")
                    } else {
                        format!("Applied force to '{ent}'")
                    },
                    description,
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
                    let mut step_evs = self.drain_control_transitions(&active, head_step);
                    step_evs.push(tl_ev);
                    if let Some(mut k) = self.kernels.remove(&active) {
                        if self
                            .store
                            .advance_branch(&active, 1, step_evs, &mut k)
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
                let before_snap = self.capture_causal_snapshot(&active, Some(&ent));
                let mut param_delta_label = None;
                let ev_payload = if let Some(mu) = payload
                    .as_ref()
                    .and_then(|v| v.get("mu"))
                    .and_then(Value::as_f64)
                    .filter(|v| v.is_finite() && *v > 0.0)
                {
                    param_delta_label = Some(format!("mu={mu:.2}"));
                    Some(InterventionPayload::SetFriction {
                        friction: [mu, 0.005, 0.0001],
                    })
                } else {
                    payload
                        .as_ref()
                        .and_then(|v| v.get("mass"))
                        .and_then(Value::as_f64)
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .map(|mass_kg| {
                            param_delta_label = Some(format!("mass={mass_kg:.2}kg"));
                            InterventionPayload::SetMass { mass_kg }
                        })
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
                    let mut step_evs = self.drain_control_transitions(&active, head_step);
                    step_evs.push(tl_ev);
                    if let Some(mut k) = self.kernels.remove(&active) {
                        if self
                            .store
                            .advance_branch(&active, 1, step_evs, &mut k)
                            .is_ok()
                        {
                            self.branch_step_cursor
                                .insert(active.clone(), head_step + 1);
                        }
                        self.kernels.insert(active.clone(), k);
                        self.record_active_contacts(&active);
                    }
                    if actor.starts_with("human") {
                        let dt_s = (self.dt_ns as f64) * 1e-9;
                        let after_snap = self.capture_causal_snapshot(&active, Some(&ent));
                        self.human_diff_tracker.record(HumanInterventionRecord {
                            event_id: 0,
                            branch: active.clone(),
                            kind: "set_param".to_string(),
                            actor: actor.clone(),
                            entity: ent.clone(),
                            start_step: head_step,
                            end_step: head_step + 1,
                            start_time_s: (head_step as f64) * dt_s,
                            end_time_s: ((head_step + 1) as f64) * dt_s,
                            peak_force_n: None,
                            impulse_ns: None,
                            param_delta: param_delta_label,
                            handoff_ms: None,
                            before: before_snap,
                            after: after_snap,
                        });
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
                    self.reset_action_chunk_count += 1;
                    self.takeover_started = Some((step, self.current_time_s()));
                    let ent_name = entity.clone().unwrap_or_else(|| "arm".to_string());
                    self.takeover_entity = Some(ent_name.clone());
                    self.takeover_before_snapshot =
                        Some(self.capture_causal_snapshot(&active, Some(&ent_name)));
                    self.snapshot_current_actuator_targets(&active);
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
                    self.reset_action_chunk_count += 1;
                    self.handoff_start_targets = self.last_human_joint_targets.clone();
                    if self.handoff_goal_targets.is_empty() {
                        self.handoff_goal_targets = self.last_human_joint_targets.clone();
                    }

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
                        let ent_name = self
                            .takeover_entity
                            .take()
                            .or_else(|| entity.clone())
                            .unwrap_or_else(|| "arm".to_string());
                        let before_snap = self.takeover_before_snapshot.take().unwrap_or_default();
                        let after_snap = self.capture_causal_snapshot(&active, Some(&ent_name));
                        self.human_diff_tracker.record(HumanInterventionRecord {
                            event_id: 0,
                            branch: active.clone(),
                            kind: "human_takeover".to_string(),
                            actor: actor.clone(),
                            entity: ent_name,
                            start_step,
                            end_step: step,
                            start_time_s: start_s,
                            end_time_s: t_s,
                            peak_force_n: None,
                            impulse_ns: None,
                            param_delta: None,
                            handoff_ms: Some(blend_ms),
                            before: before_snap,
                            after: after_snap,
                        });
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
                let since_id = payload
                    .as_ref()
                    .and_then(|v| v.get("since_event_id"))
                    .and_then(Value::as_str)
                    .and_then(|s| s.trim_start_matches("evt_").parse::<u64>().ok());
                let diff = self.human_diff_tracker.poll(&active, since_id);
                let ev = self.push_event(
                    step,
                    &active,
                    &actor,
                    "human",
                    "human_diff",
                    entity,
                    "Human intervention diff sent to agent".to_string(),
                    diff.summary.clone(),
                    payload,
                );
                out.push(ServerToClientMessage::EventAppended { event: ev });
                out.push(self.build_human_diff_ready_msg(&diff));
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

fn sanitize_export_token(s: &str) -> String {
    let mut out: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '_' | '-') {
                c
            } else {
                '_'
            }
        })
        .take(48)
        .collect();
    if out.is_empty() {
        out.push_str("scene");
    }
    out
}

fn resolve_sandboxed_export_path(root: &Path, raw_out: &str) -> Result<PathBuf, String> {
    if raw_out.is_empty() || raw_out.contains('\0') {
        return Err("export path must be a non-empty valid path".to_string());
    }
    let raw_bytes = raw_out.as_bytes();
    let has_win_drive =
        raw_bytes.len() >= 2 && raw_bytes[0].is_ascii_alphabetic() && raw_bytes[1] == b':';
    if has_win_drive && (raw_bytes.len() == 2 || (raw_bytes[2] != b'\\' && raw_bytes[2] != b'/')) {
        return Err(format!(
            "export path '{raw_out}' uses unsupported drive-relative Windows path"
        ));
    }
    if raw_out.starts_with(r"\\") || raw_out.starts_with("//") {
        return Err(format!(
            "export path '{raw_out}' escapes sandbox via UNC/network path"
        ));
    }
    if raw_out.contains('\\') && raw_out.split(['\\', '/']).any(|seg| seg == "..") {
        return Err(format!("export path '{raw_out}' escapes sandbox via '..'"));
    }

    let canon_root = fs::canonicalize(root)
        .map_err(|e| format!("export root '{}' invalid: {e}", root.display()))?;
    let p = Path::new(raw_out);
    for comp in p.components() {
        if matches!(comp, Component::ParentDir) {
            return Err(format!("export path '{raw_out}' escapes sandbox via '..'"));
        }
    }
    let is_non_rel = p.is_absolute()
        || p.has_root()
        || raw_out.starts_with('/')
        || raw_out.starts_with('\\')
        || has_win_drive;
    let candidate = if is_non_rel {
        p.to_path_buf()
    } else {
        canon_root.join(p)
    };

    // Walk up to the deepest existing node (including dangling symlinks via `symlink_metadata`)
    // and canonicalize so neither live symlinks nor dangling symlinks can escape `--root`.
    let mut existing = candidate.clone();
    let mut tail = Vec::new();
    loop {
        match fs::symlink_metadata(&existing) {
            Ok(meta) => {
                if meta.file_type().is_symlink() {
                    let target = fs::canonicalize(&existing).map_err(|_| {
                        format!(
                            "export path '{raw_out}' traverses a dangling symlink '{}'",
                            existing.display()
                        )
                    })?;
                    if !target.starts_with(&canon_root) {
                        return Err(format!(
                            "export path '{raw_out}' traverses a symlink escaping sandbox '{}'",
                            canon_root.display()
                        ));
                    }
                }
                break;
            }
            Err(_) => {
                let Some(name) = existing.file_name() else {
                    return Err(format!("export path '{raw_out}' has no valid ancestor"));
                };
                tail.push(name.to_os_string());
                let Some(parent) = existing.parent() else {
                    return Err(format!("export path '{raw_out}' has no valid parent"));
                };
                existing = parent.to_path_buf();
            }
        }
    }
    let mut resolved = fs::canonicalize(&existing)
        .map_err(|e| format!("cannot canonicalize export parent: {e}"))?;
    if !resolved.starts_with(&canon_root) {
        return Err(format!(
            "export path '{raw_out}' outside configured --root sandbox '{}'",
            canon_root.display()
        ));
    }
    for part in tail.into_iter().rev() {
        resolved.push(part);
        if let Ok(meta) = fs::symlink_metadata(&resolved) {
            if meta.file_type().is_symlink() {
                return Err(format!(
                    "export path '{raw_out}' traverses a symlink '{}'",
                    resolved.display()
                ));
            }
        }
    }
    if !resolved.starts_with(&canon_root) {
        return Err(format!(
            "export path '{raw_out}' outside configured --root sandbox '{}'",
            canon_root.display()
        ));
    }
    Ok(resolved)
}

fn validate_upload_relative_path(raw: &str) -> Result<(), String> {
    if raw.is_empty() || raw.len() > 256 {
        return Err("invalid upload filename length".to_string());
    }
    if raw != raw.trim() {
        return Err(format!(
            "upload path '{raw}' must not have leading or trailing whitespace"
        ));
    }
    if raw.contains('\0')
        || raw.contains('\\')
        || raw.contains(':')
        || raw.starts_with('/')
        || raw.ends_with('/')
    {
        return Err(format!("unsafe upload path '{raw}' rejected"));
    }
    for segment in raw.split('/') {
        if segment.is_empty() {
            return Err(format!("empty path segment in upload '{raw}' rejected"));
        }
        if segment != segment.trim() {
            return Err(format!(
                "path component with leading/trailing whitespace in upload '{raw}' rejected"
            ));
        }
        if segment.ends_with('.') {
            return Err(format!(
                "path component with trailing dot in upload '{raw}' rejected"
            ));
        }
    }
    let p = Path::new(raw);
    if p.is_absolute() || p.has_root() {
        return Err(format!("absolute upload path '{raw}' rejected"));
    }
    for comp in p.components() {
        match comp {
            Component::Normal(_) => {}
            _ => return Err(format!("path traversal in upload '{raw}' rejected")),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolve_sandboxed_export_path_rejects_cross_platform_escapes() {
        let base =
            std::env::temp_dir().join(format!("actua-export-xplat-sandbox-{}", std::process::id()));
        let root = base.join("root");
        let outside = base.join("outside");
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(&root).unwrap();
        fs::create_dir_all(&outside).unwrap();

        // Valid relative and absolute paths inside root
        assert!(resolve_sandboxed_export_path(&root, "nested/out.actuabundle").is_ok());
        assert!(resolve_sandboxed_export_path(
            &root,
            &root.join("abs_ok.actuabundle").display().to_string()
        )
        .is_ok());

        // Traversal, outside absolute, UNC, drive-relative, and backslash traversal rejected
        assert!(resolve_sandboxed_export_path(&root, "../outside/pwn.actuabundle").is_err());
        assert!(resolve_sandboxed_export_path(&root, r"..\outside\pwn.actuabundle").is_err());
        assert!(resolve_sandboxed_export_path(
            &root,
            &outside.join("pwn.actuabundle").display().to_string()
        )
        .is_err());
        assert!(resolve_sandboxed_export_path(&root, r"\\server\share\pwn.actuabundle").is_err());
        assert!(resolve_sandboxed_export_path(&root, "C:pwn.actuabundle").is_err());
        assert!(resolve_sandboxed_export_path(&root, "/etc/pwn.actuabundle").is_err());

        let _ = fs::remove_dir_all(&base);
    }

    #[cfg(unix)]
    #[test]
    fn resolve_sandboxed_export_path_rejects_dangling_symlink_escape() {
        use std::os::unix::fs::symlink;

        let root =
            std::env::temp_dir().join(format!("actua-export-dangling-root-{}", std::process::id()));
        let outside =
            std::env::temp_dir().join(format!("actua_outside_escape_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let _ = fs::remove_file(&outside);
        fs::create_dir_all(&root).unwrap();

        let dangling = root.join("dangling_escape.actuabundle");
        symlink(&outside, &dangling).unwrap();
        assert!(!outside.exists(), "outside target must start non-existent");

        let err = resolve_sandboxed_export_path(&root, "dangling_escape.actuabundle")
            .expect_err("dangling symlink pointing outside --root must be rejected");
        assert!(
            err.contains("dangling symlink") || err.contains("symlink"),
            "unexpected error: {err}"
        );
        assert!(
            !outside.exists(),
            "outside target must never be created when rejecting dangling symlink"
        );

        let _ = fs::remove_dir_all(&root);
        let _ = fs::remove_file(&outside);
    }

    #[test]
    fn upload_filename_validation_rejects_whitespace_trailing_dots_and_case_duplicates() {
        // Leading/trailing whitespace on whole path or component
        for bad in [
            " mesh.stl",
            "mesh.stl ",
            "dir /mesh.stl",
            "dir/ mesh.stl",
            "mesh.stl.",
            "dir./mesh.stl",
            "dir//mesh.stl",
            "dir/",
        ] {
            assert!(
                validate_upload_relative_path(bad).is_err(),
                "expected upload path '{bad}' to be rejected"
            );
        }
        assert!(validate_upload_relative_path("assets/Mesh_01.stl").is_ok());

        // Case-insensitive duplicate filename collision rejected (macOS/Windows safety)
        let mut sess = StudioSession::from_scene("s", "s", "", SceneSpec::default()).unwrap();
        let err = sess
            .load_uploaded_files(
                vec![
                    ("Mesh.stl".to_string(), vec![0u8; 4]),
                    ("mesh.stl".to_string(), vec![0u8; 4]),
                ],
                None,
            )
            .expect_err("case-insensitive duplicate upload filenames must be rejected");
        assert!(
            err.contains("duplicate upload filename"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn embodied_stream_pip_throttling_and_cached_render_snapshot_reuse() {
        let panda_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("examples/robots/franka_emika_panda/panda.xml");
        let loaded = load_any_model(&panda_path, &AutoStageOptions::default()).unwrap();
        let mut sess = StudioSession::from_loaded_model(loaded).unwrap();

        // Throttled tick (include_camera_pip=false) omits CameraPipFrame and keeps telemetry fast
        let throttled = sess.build_embodied_stream_frames_with_pip(false);
        assert!(
            !throttled
                .iter()
                .any(|m| matches!(m, ServerToClientMessage::CameraPipFrame { .. })),
            "throttled embodied tick must skip CameraPipFrame"
        );
        assert!(sess.cached_render_snapshot.is_none());

        // Full tick (include_camera_pip=true) populates cached_render_snapshot and reuses mesh buffers
        let full1 = sess.build_embodied_stream_frames_with_pip(true);
        assert!(full1
            .iter()
            .any(|m| matches!(m, ServerToClientMessage::CameraPipFrame { .. })));
        let mesh_ptr_1 = sess
            .cached_render_snapshot
            .as_ref()
            .unwrap()
            .meshes
            .as_ptr();
        let mesh_count_1 = sess.cached_render_snapshot.as_ref().unwrap().meshes.len();
        assert!(mesh_count_1 >= 50);

        sess.step_active(4).unwrap();
        let _full2 = sess.build_embodied_stream_frames_with_pip(true);
        let mesh_ptr_2 = sess
            .cached_render_snapshot
            .as_ref()
            .unwrap()
            .meshes
            .as_ptr();
        assert_eq!(
            mesh_ptr_1, mesh_ptr_2,
            "cached RenderSnapshot must reuse static mesh Vec without reallocation across frames"
        );
    }
}
