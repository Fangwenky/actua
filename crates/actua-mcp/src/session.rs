// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Stateful MCP simulation session implementing the 5 canonical primitives:
//! `define`, `simulate`, `observe`, `intervene`, `export`.

use crate::sandbox::{Sandbox, SandboxError};
use actua_dsl::{compile_dsl, load_any_model, patch_dsl, AutoStageOptions, CompileOptions};
use actua_kernel::{
    canonical_pair, compute_embodied_metrics, compute_spring_damper_force,
    evaluate_goal_expression, lint_scene_static, lint_zero_step_kernel,
    validate_and_normalize_quat, Diagnostic, GeometryPrimitive, GoalEvalContext, LintConfig,
    LintSeverity, SanitizedRobotXml, SceneSpec, SimKernel, SpringDamperParams, DEFAULT_SPRING_KD,
    DEFAULT_SPRING_KP, DEFAULT_SPRING_MAX_FORCE_N, MAX_SCENE_GRAPH_JSON_BYTES,
};
use actua_mj::MuJoCoKernel;
use actua_render::{
    render_four_view_sheet_from_snapshot, render_view_from_snapshot, DebugView, FourViewOptions,
    RgbdCamera, RgbdRenderer, DEFAULT_FOUR_VIEW_QUAD_HEIGHT, DEFAULT_FOUR_VIEW_QUAD_WIDTH,
};
use actua_timeline::{
    collect_dsl_vfs_assets, export_lerobot_v2, export_rlds, record_actuabundle,
    record_dataset_episode, replay_from_root, ActorKind, CausalMetricSnapshot,
    HumanCausalDiffTracker, HumanInterventionRecord, InterventionEvent, InterventionKind,
    InterventionPayload, NodeId, PhysicalEvent, TimelineStore,
};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fs;
use std::time::Instant;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ToolError {
    #[error("invalid arguments: {0}")]
    InvalidArgs(String),
    #[error("no active scene; call `define` first")]
    NoScene,
    #[error(transparent)]
    Sandbox(#[from] SandboxError),
    #[error("execution error: {0}")]
    Runtime(String),
}

/// Result returned by a tool call (JSON payload + optional inline PNG attachments).
#[derive(Debug, Clone)]
pub struct ToolOutput {
    pub json: Value,
    pub images_base64: Vec<String>,
    pub is_error: bool,
}

#[derive(Debug, Clone, Default)]
struct BranchGoalState {
    hold_started_s: BTreeMap<String, f64>,
    met_goals: BTreeMap<String, bool>,
    prev_vel: BTreeMap<String, [f64; 3]>,
    peak_accel_mps2: BTreeMap<String, f64>,
}

/// Stateful session backing `actua-mcp`.
pub struct McpSession {
    sandbox: Sandbox,
    store: TimelineStore,
    kernels: HashMap<String, MuJoCoKernel>,
    branch_dsl: HashMap<String, String>,
    branch_scene: HashMap<String, SceneSpec>,
    branch_standalone_mjcf: HashMap<String, SanitizedRobotXml>,
    branch_goals: HashMap<String, BranchGoalState>,
    human_diff: HumanCausalDiffTracker,
    lint_config: LintConfig,
}

impl McpSession {
    pub fn new(sandbox: Sandbox) -> Self {
        let lint_config = LintConfig {
            sandbox_roots: sandbox.roots().to_vec(),
            ..LintConfig::default()
        };
        Self {
            sandbox,
            store: TimelineStore::new(128, 250),
            kernels: HashMap::new(),
            branch_dsl: HashMap::new(),
            branch_scene: HashMap::new(),
            branch_standalone_mjcf: HashMap::new(),
            branch_goals: HashMap::new(),
            human_diff: HumanCausalDiffTracker::new(),
            lint_config,
        }
    }

    fn build_kernel_for(
        scene: &SceneSpec,
        standalone_mjcf: Option<&SanitizedRobotXml>,
    ) -> Result<MuJoCoKernel, actua_kernel::KernelError> {
        if let Some(mjcf) = standalone_mjcf {
            MuJoCoKernel::from_sanitized_mjcf(mjcf, scene.clone(), Some("home"))
        } else {
            MuJoCoKernel::from_scene(scene)
        }
    }

    /// Record an external human intervention (e.g., Studio takeover or Drag-IK span) into
    /// the session's structured causal diff tracker so `intervene(action="poll_human")` reports it.
    pub fn record_human_intervention(&mut self, rec: HumanInterventionRecord) -> u64 {
        self.human_diff.record(rec)
    }

    pub fn dispatch_tool(&mut self, name: &str, args: &Value) -> Result<ToolOutput, ToolError> {
        match name {
            "define" => self.tool_define(args),
            "simulate" => self.tool_simulate(args),
            "observe" => self.tool_observe(args),
            "intervene" => self.tool_intervene(args),
            "export" => self.tool_export(args),
            other => Err(ToolError::InvalidArgs(format!("unknown tool '{other}'"))),
        }
    }

    fn tool_define(&mut self, args: &Value) -> Result<ToolOutput, ToolError> {
        let code_opt = args.get("code").and_then(Value::as_str);
        let source_file_opt = args.get("source_file").and_then(Value::as_str);
        if code_opt.is_none() && source_file_opt.is_none() {
            return Err(ToolError::InvalidArgs(
                "define requires string field `code` or `source_file`".into(),
            ));
        }
        let mode = args
            .get("mode")
            .and_then(Value::as_str)
            .unwrap_or("replace");
        let strict = args.get("strict").and_then(Value::as_bool).unwrap_or(true);
        let seed_override = args.get("seed").and_then(Value::as_u64);
        let branch = args
            .get("branch")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| self.store.active_branch.clone());

        let (effective_dsl, mut scene, standalone_mjcf) = if let Some(sf) = source_file_opt {
            let safe_path = self.sandbox.resolve_read(sf)?;
            let stage_opts = AutoStageOptions {
                sandbox_roots: self.sandbox.roots().to_vec(),
                cache_dir: Some(self.sandbox.primary_root().join(".actua-cache")),
                seed_override,
                ..AutoStageOptions::default()
            };
            match load_any_model(&safe_path, &stage_opts) {
                Ok(loaded) => (loaded.dsl_source, loaded.scene, loaded.standalone_mjcf),
                Err(e) => {
                    let diag = Diagnostic {
                        code: "PHY-E006".to_string(),
                        severity: LintSeverity::Error,
                        category: "dangling_reference".to_string(),
                        entity: None,
                        related_entity: None,
                        span: None,
                        measured: json!({ "source_file": sf, "error": e }),
                        limit: json!({ "valid_model": true }),
                        message: format!("Failed to load source_file '{sf}': {e}"),
                        hint: "Provide a valid .actua, .xml, .urdf, .stl, .obj, or .glb file inside --root."
                            .to_string(),
                    };
                    return Ok(self.define_rollback_output(&branch, vec![diag]));
                }
            }
        } else {
            let code = code_opt.unwrap_or_default();
            let eff = if mode == "patch" {
                let base = self.branch_dsl.get(&branch).cloned().unwrap_or_default();
                format!("{base}\n# patch\n{code}\n")
            } else {
                code.to_string()
            };

            let opts = CompileOptions {
                seed_override,
                base_dir: None,
                cache_dir: Some(self.sandbox.primary_root().join(".actua-cache")),
                sandbox_roots: self.sandbox.roots().to_vec(),
                load_meshes: true,
                ..Default::default()
            };

            let compiled = match if mode == "patch" {
                let base = self.branch_dsl.get(&branch).cloned().unwrap_or_default();
                patch_dsl(&base, code, &opts)
            } else {
                compile_dsl(code, &opts)
            } {
                Ok(s) => s,
                Err(e) => {
                    let diag = Diagnostic {
                        code: "DSL-E001".to_string(),
                        severity: LintSeverity::Error,
                        category: "dsl_parse_compile".to_string(),
                        entity: None,
                        related_entity: None,
                        span: None,
                        measured: json!({ "error": e.to_string() }),
                        limit: json!({ "valid_dsl": true }),
                        message: e.to_string(),
                        hint: "Check Actua DSL v0.2 syntax via resource `actua://spec/dsl`."
                            .to_string(),
                    };
                    return Ok(self.define_rollback_output(&branch, vec![diag]));
                }
            };
            (eff, compiled, None)
        };

        // Resolve any unloaded mesh or robot assets across ALL configured --root directories via Sandbox::resolve_read!
        let mut sandbox_diags = Vec::new();
        let cache = actua_kernel::AssetCache::new(self.sandbox.primary_root().join(".actua-cache"));
        for entity in &mut scene.entities {
            match entity.primitive {
                GeometryPrimitive::Mesh {
                    ref mut path,
                    unit_scale,
                    repair,
                    ref mut mesh,
                } => {
                    if mesh.is_some() {
                        continue;
                    }
                    match self.sandbox.resolve_read(path) {
                        Ok(safe_path) => {
                            *path = safe_path.to_string_lossy().into_owned();
                            match actua_kernel::load_mesh_file(&safe_path, unit_scale) {
                                Ok(loaded) => {
                                    let analysis = cache.analyze_and_decompose(
                                        &loaded,
                                        entity.material.density_kg_m3,
                                        entity.mass_override,
                                        &entity.collider,
                                        repair,
                                    );
                                    *mesh = Some(loaded);
                                    entity.mesh_analysis = Some(analysis);
                                }
                                Err(err) => {
                                    sandbox_diags.push(Diagnostic {
                                        code: "PHY-E006".to_string(),
                                        severity: LintSeverity::Error,
                                        category: "dangling_reference".to_string(),
                                        entity: Some(entity.name.clone()),
                                        related_entity: None,
                                        span: entity.source_span,
                                        measured: json!({ "asset_path": path, "error": err.to_string() }),
                                        limit: json!({ "valid_mesh": true }),
                                        message: format!("Failed to load mesh '{path}': {err}"),
                                        hint: "Verify STL/OBJ/GLB format and file integrity."
                                            .to_string(),
                                    });
                                }
                            }
                        }
                        Err(err) => {
                            sandbox_diags.push(Diagnostic {
                                code: "PHY-E006".to_string(),
                                severity: LintSeverity::Error,
                                category: "dangling_reference".to_string(),
                                entity: Some(entity.name.clone()),
                                related_entity: None,
                                span: entity.source_span,
                                measured: json!({ "asset_path": path, "sandbox_error": err.to_string() }),
                                limit: json!({ "within_root_sandbox": true }),
                                message: format!("Asset '{path}' rejected by --root sandbox: {err}"),
                                hint: "Place mesh files inside a configured `--root` directory."
                                    .to_string(),
                            });
                        }
                    }
                }
                GeometryPrimitive::Robot { ref uri, .. } => {
                    if uri.is_empty() || uri.starts_with("builtin://") {
                        continue;
                    }
                    let already_loaded_or_errored = entity
                        .robot
                        .as_ref()
                        .is_some_and(|r| r.xml_content.is_some() || r.load_error.is_some());
                    if already_loaded_or_errored {
                        continue;
                    }
                    match self.sandbox.resolve_read(uri) {
                        Ok(safe_path) => {
                            match actua_kernel::load_and_sanitize_robot_xml(
                                &safe_path,
                                self.sandbox.roots(),
                            ) {
                                Ok(sanitized) => {
                                    if let Some(ref mut r) = entity.robot {
                                        r.resolved_path =
                                            Some(safe_path.to_string_lossy().into_owned());
                                        r.xml_content = Some(sanitized.xml_content);
                                        r.vfs_assets = sanitized.vfs_assets;
                                        r.load_error = None;
                                    }
                                }
                                Err(err) => {
                                    if let Some(ref mut r) = entity.robot {
                                        r.resolved_path =
                                            Some(safe_path.to_string_lossy().into_owned());
                                        r.xml_content = None;
                                        r.vfs_assets.clear();
                                        r.load_error = Some(err.to_string());
                                    }
                                }
                            }
                        }
                        Err(err) => {
                            sandbox_diags.push(Diagnostic {
                                code: "PHY-E006".to_string(),
                                severity: LintSeverity::Error,
                                category: "dangling_reference".to_string(),
                                entity: Some(entity.name.clone()),
                                related_entity: None,
                                span: entity.source_span,
                                measured: json!({ "robot_uri": uri, "sandbox_error": err.to_string() }),
                                limit: json!({ "within_root_sandbox": true }),
                                message: format!("Robot asset '{uri}' rejected by --root sandbox: {err}"),
                                hint: "Place URDF/MJCF files inside a configured `--root` directory."
                                    .to_string(),
                            });
                        }
                    }
                }
                _ => {}
            }
        }

        // Stage 1: static Physics Lint
        let mut report = lint_scene_static(&scene, &self.lint_config);
        report.diagnostics.extend(sandbox_diags);
        if strict && report.has_errors() {
            return Ok(self.define_rollback_output(&branch, report.diagnostics));
        }

        // Stage 2: compile isolated candidate MuJoCoKernel & zero-step forward lint (P1-3: standalone_mjcf)
        let mut kernel = match Self::build_kernel_for(&scene, standalone_mjcf.as_ref()) {
            Ok(k) => k,
            Err(err) => {
                report.diagnostics.push(Diagnostic {
                    code: "PHY-E004".to_string(),
                    severity: LintSeverity::Error,
                    category: "degenerate_geometry".to_string(),
                    entity: None,
                    related_entity: None,
                    span: None,
                    measured: json!({ "error": err.to_string() }),
                    limit: json!({ "valid_model": true }),
                    message: format!("MuJoCo compilation failed: {err}"),
                    hint: "Inspect entity geometry, mass, and joints.".to_string(),
                });
                return Ok(self.define_rollback_output(&branch, report.diagnostics));
            }
        };

        lint_zero_step_kernel(&scene, &mut kernel, &self.lint_config, &mut report);
        if strict && report.has_errors() {
            return Ok(self.define_rollback_output(&branch, report.diagnostics));
        }

        // Commit atomically to TimelineStore
        let prov = kernel.provenance();
        let root = self
            .store
            .register_root(&effective_dsl, scene.clone(), &prov);
        let node_id = self
            .store
            .init_branch(&branch, root, scene.world.seed, &mut kernel)
            .map_err(|e| ToolError::Runtime(e.to_string()))?;

        let cameras: Vec<String> = scene
            .entities
            .iter()
            .filter(|e| e.camera.is_some())
            .map(|e| e.name.clone())
            .collect();
        let summary = json!({
            "bodies": kernel.nbody(),
            "dof": kernel.nv(),
            "actuators": kernel.nu(),
            "cameras": cameras,
            "dt_ms": round4(kernel.dt() * 1000.0),
            "platform_tag": prov.platform_tag,
            "static_stability": kernel.static_stability(),
        });

        self.kernels.insert(branch.clone(), kernel);
        self.branch_dsl.insert(branch.clone(), effective_dsl);
        self.branch_scene.insert(branch.clone(), scene);
        if let Some(mjcf) = standalone_mjcf {
            self.branch_standalone_mjcf.insert(branch.clone(), mjcf);
        } else {
            self.branch_standalone_mjcf.remove(&branch);
        }
        self.branch_goals
            .insert(branch.clone(), BranchGoalState::default());

        Ok(ToolOutput {
            json: json!({
                "committed": true,
                "rolled_back": false,
                "branch": branch,
                "node_id": format!("n_{node_id:04}"),
                "scene_summary": summary,
                "lints": report.diagnostics,
            }),
            images_base64: Vec::new(),
            is_error: false,
        })
    }

    fn define_rollback_output(&self, branch: &str, lints: Vec<Diagnostic>) -> ToolOutput {
        let prev_node = self
            .store
            .branches
            .get(branch)
            .map(|id| format!("n_{id:04}"))
            .unwrap_or_else(|| "n_0000".to_string());
        let (bodies, dof, actuators, dt_ms) = self
            .kernels
            .get(branch)
            .map(|k| (k.nbody(), k.nv(), k.nu(), round4(k.dt() * 1000.0)))
            .unwrap_or((0, 0, 0, 0.0));
        ToolOutput {
            json: json!({
                "committed": false,
                "rolled_back": true,
                "branch": branch,
                "node_id": prev_node,
                "scene_summary": {
                    "bodies": bodies,
                    "dof": dof,
                    "actuators": actuators,
                    "dt_ms": dt_ms,
                },
                "lints": lints,
            }),
            images_base64: Vec::new(),
            is_error: false,
        }
    }

    fn tool_simulate(&mut self, args: &Value) -> Result<ToolOutput, ToolError> {
        let branch = args
            .get("branch")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| self.store.active_branch.clone());

        if !self.kernels.contains_key(&branch) {
            return Err(ToolError::NoScene);
        }

        // Optional parallel deterministic A/B sweep branches
        if let Some(sweep_arr) = args.get("sweep").and_then(Value::as_array) {
            let base_dsl = self
                .branch_dsl
                .get(&branch)
                .cloned()
                .ok_or(ToolError::NoScene)?;
            let mut runs = Vec::with_capacity(sweep_arr.len());
            for item in sweep_arr {
                let sw_branch = item
                    .get("branch")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ToolError::InvalidArgs("sweep item requires `branch`".into()))?;
                let mut overrides = BTreeMap::new();
                if let Some(obj) = item.get("params").and_then(Value::as_object) {
                    for (k, v) in obj {
                        if let Some(num) = v.as_f64() {
                            overrides.insert(k.clone(), num);
                        }
                    }
                }
                let seed_override = item.get("seed").and_then(Value::as_u64);
                let opts = CompileOptions {
                    param_overrides: overrides,
                    seed_override,
                    base_dir: None,
                    cache_dir: Some(self.sandbox.primary_root().join(".actua-cache")),
                    sandbox_roots: self.sandbox.roots().to_vec(),
                    load_meshes: true,
                };
                let sw_scene =
                    compile_dsl(&base_dsl, &opts).map_err(|e| ToolError::Runtime(e.to_string()))?;
                let mut sw_kernel = MuJoCoKernel::from_scene(&sw_scene)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let prov = sw_kernel.provenance();
                let root = self.store.register_root(&base_dsl, sw_scene.clone(), &prov);
                self.store
                    .init_branch(sw_branch, root, sw_scene.world.seed, &mut sw_kernel)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                self.kernels.insert(sw_branch.to_string(), sw_kernel);
                self.branch_dsl
                    .insert(sw_branch.to_string(), base_dsl.clone());
                self.branch_scene.insert(sw_branch.to_string(), sw_scene);
                self.branch_goals
                    .insert(sw_branch.to_string(), BranchGoalState::default());

                let run_val = self.run_single_branch(sw_branch, args)?;
                runs.push(run_val);
            }
            return Ok(ToolOutput {
                json: json!({
                    "status": "completed",
                    "runs": runs,
                }),
                images_base64: Vec::new(),
                is_error: false,
            });
        }

        let run_val = self.run_single_branch(&branch, args)?;
        let status = run_val
            .get("stop_reason")
            .and_then(Value::as_str)
            .map(|r| {
                if r.starts_with("until:") {
                    "stopped_until"
                } else if r == "diverged" {
                    "diverged"
                } else {
                    "completed"
                }
            })
            .unwrap_or("completed");

        Ok(ToolOutput {
            json: json!({
                "status": status,
                "runs": [run_val],
            }),
            images_base64: Vec::new(),
            is_error: false,
        })
    }

    fn run_single_branch(&mut self, branch: &str, args: &Value) -> Result<Value, ToolError> {
        let dt = self.kernels.get(branch).ok_or(ToolError::NoScene)?.dt();
        let total_steps = if let Some(s) = args.get("steps").and_then(Value::as_u64) {
            s.max(1)
        } else if let Some(dur) = args.get("duration_s").and_then(Value::as_f64) {
            if dur <= 0.0 || !dur.is_finite() {
                return Err(ToolError::InvalidArgs("duration_s must be > 0".into()));
            }
            (dur / dt).round().max(1.0) as u64
        } else {
            (1.0 / dt).round().max(1.0) as u64
        };

        let until_preds: Vec<String> = args
            .get("until")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .map(ToString::to_string)
                    .collect()
            })
            .unwrap_or_default();

        let t0 = Instant::now();
        let mut steps_executed = 0u64;
        let mut stop_reason = "duration_reached".to_string();
        let mut last_node_id = *self.store.branches.get(branch).ok_or(ToolError::NoScene)?;

        // When `until` predicates are specified, advance in small deterministic chunks so early-stop fires promptly.
        let chunk_size: u64 = if until_preds.is_empty() {
            total_steps
        } else {
            5
        };

        while steps_executed < total_steps {
            let chunk = (total_steps - steps_executed).min(chunk_size);
            let mut kernel = self.kernels.remove(branch).ok_or(ToolError::NoScene)?;
            let res = self
                .store
                .advance_branch(branch, chunk, Vec::new(), &mut kernel);
            let diverged = kernel.has_non_finite_state();
            self.kernels.insert(branch.to_string(), kernel);

            last_node_id = res.map_err(|e| ToolError::Runtime(e.to_string()))?;
            steps_executed += chunk;

            let goals_now = self.update_and_evaluate_branch_goals(branch, chunk as f64 * dt);

            if diverged {
                stop_reason = "diverged".to_string();
                break;
            }

            if !until_preds.is_empty() {
                if let Some(hit) = self.check_until_predicates(branch, &until_preds, &goals_now) {
                    stop_reason = format!("until:{hit}");
                    break;
                }
            }
        }

        let sim_time = self
            .kernels
            .get(branch)
            .map(|k| k.sim_time())
            .unwrap_or(0.0);
        let diverged = self
            .kernels
            .get(branch)
            .map(|k| k.has_non_finite_state())
            .unwrap_or(false);
        let wall_ms = round4(t0.elapsed().as_secs_f64() * 1000.0);
        let goals = self.update_and_evaluate_branch_goals(branch, 0.0);

        Ok(json!({
            "branch": branch,
            "node_id": format!("n_{last_node_id:04}"),
            "steps_executed": steps_executed,
            "sim_time_s": round4(sim_time),
            "wall_ms": wall_ms,
            "stop_reason": stop_reason,
            "goals": goals,
            "numeric_health": if diverged { "diverged" } else { "ok" },
        }))
    }

    fn check_until_predicates(
        &mut self,
        branch: &str,
        until_preds: &[String],
        goals_now: &BTreeMap<String, bool>,
    ) -> Option<String> {
        let hist_pairs = self.historical_contact_pairs(branch);
        let kernel = self.kernels.get(branch)?;
        let bodies = kernel.body_states();
        let contacts = kernel.contacts();
        let peak_acc = self
            .branch_goals
            .get(branch)
            .map(|g| g.peak_accel_mps2.clone())
            .unwrap_or_default();
        let ctx = GoalEvalContext {
            bodies: &bodies,
            contacts: &contacts,
            historical_contact_pairs: &hist_pairs,
            peak_accel_mps2: &peak_acc,
        };

        for pred in until_preds {
            if let Some(&met) = goals_now.get(pred) {
                if met {
                    return Some(pred.clone());
                }
                continue;
            }
            if evaluate_goal_expression(pred, &ctx) {
                return Some(pred.clone());
            }
        }
        None
    }

    fn historical_contact_pairs(&mut self, branch: &str) -> BTreeSet<(String, String)> {
        let mut pairs = BTreeSet::new();
        if let Ok(summary) = self.store.observe_summary(branch, 200) {
            for ev in &summary.event_timeline {
                match ev {
                    PhysicalEvent::ContactStart { pair, .. }
                    | PhysicalEvent::ContactLost { pair, .. }
                    | PhysicalEvent::Impact { pair, .. } => {
                        pairs.insert(canonical_pair(&pair[0], &pair[1]));
                    }
                }
            }
            if let Some(ref peak) = summary.max_contact_force_n {
                pairs.insert(canonical_pair(&peak.pair[0], &peak.pair[1]));
            }
        }
        pairs
    }

    fn update_and_evaluate_branch_goals(
        &mut self,
        branch: &str,
        chunk_dt_s: f64,
    ) -> BTreeMap<String, bool> {
        let mut out = BTreeMap::new();
        let Some(scene) = self.branch_scene.get(branch).cloned() else {
            return out;
        };
        let hist_pairs = self.historical_contact_pairs(branch);
        let Some(kernel) = self.kernels.get(branch) else {
            return out;
        };
        let bodies = kernel.body_states();
        let contacts = kernel.contacts();
        let t_s = kernel.sim_time();

        let state = self.branch_goals.entry(branch.to_string()).or_default();
        if chunk_dt_s > 0.0 {
            for b in &bodies {
                if let Some(&pv) = state.prev_vel.get(&b.name) {
                    let dv = [
                        b.lin_vel[0] - pv[0],
                        b.lin_vel[1] - pv[1],
                        b.lin_vel[2] - pv[2],
                    ];
                    let acc = (dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]).sqrt() / chunk_dt_s;
                    let entry = state.peak_accel_mps2.entry(b.name.clone()).or_insert(0.0);
                    if acc > *entry {
                        *entry = acc;
                    }
                }
                state.prev_vel.insert(b.name.clone(), b.lin_vel);
            }
        }

        let ctx = GoalEvalContext {
            bodies: &bodies,
            contacts: &contacts,
            historical_contact_pairs: &hist_pairs,
            peak_accel_mps2: &state.peak_accel_mps2,
        };

        for g in &scene.goals {
            let instant_met = evaluate_goal_expression(&g.expression, &ctx);
            let met = if let Some(hold_s) = g.hold_s {
                if instant_met {
                    let start = *state.hold_started_s.entry(g.name.clone()).or_insert(t_s);
                    (t_s - start) >= hold_s
                } else {
                    state.hold_started_s.remove(&g.name);
                    false
                }
            } else {
                instant_met
            };
            state.met_goals.insert(g.name.clone(), met);
            out.insert(g.name.clone(), met);
        }
        out
    }

    fn tool_observe(&mut self, args: &Value) -> Result<ToolOutput, ToolError> {
        let branch = args
            .get("branch")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| self.store.active_branch.clone());
        let detail = args
            .get("detail")
            .and_then(Value::as_str)
            .unwrap_or("summary");
        let max_events = args
            .get("max_events")
            .and_then(Value::as_u64)
            .map(|v| (v as usize).min(100))
            .unwrap_or(if detail == "summary" { 4 } else { 30 });
        let entity_filter: Option<Vec<String>> =
            args.get("entities").and_then(Value::as_array).map(|a| {
                a.iter()
                    .filter_map(Value::as_str)
                    .map(ToString::to_string)
                    .collect()
            });

        let summary = self
            .store
            .observe_summary(&branch, max_events)
            .map_err(|e| ToolError::Runtime(e.to_string()))?;
        let goals = self.update_and_evaluate_branch_goals(&branch, 0.0);

        let ab_diff = if let Some(cmp_branch) = args.get("compare_branch").and_then(Value::as_str) {
            let cmp = self
                .store
                .compare_branches(&branch, cmp_branch)
                .map_err(|e| ToolError::Runtime(e.to_string()))?;
            Some(json!({
                "compare_branch": cmp.branch_b,
                "peak_force_delta_N": round4(cmp.peak_contact_force_delta_n),
                "peak_force_delta_pct": cmp.peak_contact_force_delta_pct.map(round4),
                "energy_delta_J": round4(cmp.energy_final_delta_j),
                "summary": cmp.summary_lines,
            }))
        } else {
            None
        };

        let embodied = match (self.branch_scene.get(&branch), self.kernels.get(&branch)) {
            (Some(sc), Some(k)) => {
                let m = compute_embodied_metrics(sc, k, &goals);
                if m.has_robot {
                    Some(m)
                } else {
                    None
                }
            }
            _ => None,
        };
        let robot_prefix = embodied
            .as_ref()
            .and_then(|e| e.robot_name.as_deref())
            .map(|n| format!("{n}."));

        let mut final_states = serde_json::Map::new();
        for (name, st) in &summary.final_states {
            if let Some(ref flt) = entity_filter {
                if !flt.iter().any(|x| x == name) {
                    continue;
                }
            } else {
                if let Some(scene) = self.branch_scene.get(&branch) {
                    if scene
                        .find_entity(name)
                        .map(|e| e.is_static)
                        .unwrap_or(false)
                    {
                        continue;
                    }
                }
                if detail == "summary" {
                    if let Some(ref pref) = robot_prefix {
                        if name.starts_with(pref.as_str()) {
                            continue;
                        }
                    }
                }
            }
            final_states.insert(
                name.clone(),
                json!({
                    "pos": [round4(st.pos[0]), round4(st.pos[1]), round4(st.pos[2])],
                    "v": round4(st.speed_mps),
                    "disp_m": round4(st.max_displacement_m),
                    "tilt_deg": round4(st.upright_deg),
                }),
            );
        }

        let events_compact: Vec<Value> = summary
            .event_timeline
            .iter()
            .take(max_events)
            .map(|ev| match ev {
                PhysicalEvent::ContactStart {
                    t_s,
                    pair,
                    normal_n,
                } => json!({
                    "t": round4(*t_s),
                    "type": "contact_start",
                    "pair": pair,
                    "fn_N": round4(*normal_n),
                }),
                PhysicalEvent::ContactLost { t_s, pair } => json!({
                    "t": round4(*t_s),
                    "type": "contact_lost",
                    "pair": pair,
                }),
                PhysicalEvent::Impact {
                    t_s,
                    pair,
                    peak_force_n,
                    impulse_ns,
                    bounces,
                } => json!({
                    "t": round4(*t_s),
                    "type": "impact",
                    "pair": pair,
                    "peak_N": round4(*peak_force_n),
                    "imp_Ns": round4(*impulse_ns),
                    "bounces": bounces,
                }),
            })
            .collect();

        let peak_force = summary.max_contact_force_n.as_ref().map(|p| {
            json!({
                "N": round4(p.value),
                "t": round4(p.t_s),
                "pair": p.pair,
            })
        });

        let embodied_compact = embodied.as_ref().map(|m| {
            json!({
                "grasp_slip_detected": m.grasp_slip_detected,
                "slip_mm": round3(m.max_slip_mm),
                "ee_pos_err_m": round3(m.ee_pos_err_m),
                "ee_rot_err_rad": round3(m.ee_rot_err_rad),
                "torque_saturation_pct": round3(m.torque_saturation_pct),
                "saturated_joints": m.saturated_joints,
                "stage_progress": round3(m.stage_progress),
                "stages": m.stages,
            })
        });

        let mut payload = match detail {
            "state" => {
                let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
                json!({
                    "branch": branch,
                    "node_id": summary.node_id,
                    "sim_time_s": round4(kernel.sim_time()),
                    "bodies": kernel.body_states(),
                    "contacts": kernel.contacts(),
                })
            }
            "events" => json!({
                "branch": branch,
                "node_id": summary.node_id,
                "window_s": [round4(summary.window_s[0]), round4(summary.window_s[1])],
                "event_timeline": events_compact,
            }),
            "metrics" => {
                let mut m = json!({
                    "branch": branch,
                    "node_id": summary.node_id,
                    "goals": goals,
                    "max_contact_force": peak_force,
                    "settling_s": summary.settling_time_s.map(round4),
                    "energy": {
                        "e0_J": round4(summary.energy_and_health.e_initial_j),
                        "ef_J": round4(summary.energy_and_health.e_final_j),
                        "diss_J": round4(summary.energy_and_health.dissipated_j),
                        "max_pen_mm": round4(summary.energy_and_health.max_penetration_mm),
                    },
                    "ab_diff": ab_diff,
                });
                if let Some(ref emb) = embodied_compact {
                    if let Some(obj) = m.as_object_mut() {
                        obj.insert("embodied".into(), emb.clone());
                    }
                }
                if args.get("measure").and_then(Value::as_bool).unwrap_or(true) {
                    if let Some(kernel) = self.kernels.get(&branch) {
                        if let Some(obj) = m.as_object_mut() {
                            obj.insert("assembly".into(), kernel.measure_assembly_report());
                        }
                    }
                }
                m
            }
            _ => {
                let mut obj = serde_json::Map::new();
                obj.insert("branch".into(), json!(branch));
                obj.insert("node_id".into(), json!(summary.node_id));
                obj.insert(
                    "window_s".into(),
                    json!([round3(summary.window_s[0]), round3(summary.window_s[1])]),
                );
                obj.insert("goals".into(), json!(goals));
                let summary_events: Vec<Value> = if embodied_compact.is_some() {
                    events_compact.into_iter().take(2).collect()
                } else {
                    events_compact
                };
                obj.insert("events".into(), json!(summary_events));
                obj.insert("peak_contact".into(), json!(peak_force));
                obj.insert(
                    "energy".into(),
                    json!({
                        "e0_J": round3(summary.energy_and_health.e_initial_j),
                        "ef_J": round3(summary.energy_and_health.e_final_j),
                        "diss_J": round3(summary.energy_and_health.dissipated_j),
                        "pen_mm": round3(summary.energy_and_health.max_penetration_mm),
                        "iters": summary.energy_and_health.solver_iters_max,
                    }),
                );
                obj.insert(
                    "settling_s".into(),
                    json!(summary.settling_time_s.map(round3)),
                );
                obj.insert("final_states".into(), json!(final_states));
                if let Some(emb) = embodied_compact {
                    obj.insert("embodied".into(), emb);
                }
                if args
                    .get("measure")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
                {
                    if let Some(kernel) = self.kernels.get(&branch) {
                        obj.insert("assembly".into(), kernel.measure_assembly_report());
                    }
                }
                if let Some(diff) = ab_diff {
                    obj.insert("ab_diff".into(), diff);
                }
                Value::Object(obj)
            }
        };

        let mut images_base64 = Vec::new();
        if let Some(render_obj) = args.get("render").and_then(Value::as_object) {
            let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
            let snapshot = kernel.render_snapshot();
            let contacts = kernel.contacts();
            let inline = render_obj
                .get("inline")
                .and_then(Value::as_bool)
                .unwrap_or(true);
            let out_dir_opt = render_obj.get("out_dir").and_then(Value::as_str);

            // Parse optional `render.size` (`[w, h]` strict integers in 32..=2048, or `"compact"`/`"hd"`) (P1-5)
            let (req_w, req_h) = match render_obj.get("size") {
                None => {
                    if out_dir_opt.is_some() && !inline {
                        (
                            DEFAULT_FOUR_VIEW_QUAD_WIDTH * 2,
                            DEFAULT_FOUR_VIEW_QUAD_HEIGHT * 2,
                        )
                    } else {
                        (640, 480)
                    }
                }
                Some(Value::String(s)) if s.eq_ignore_ascii_case("hd") => (
                    DEFAULT_FOUR_VIEW_QUAD_WIDTH * 2,
                    DEFAULT_FOUR_VIEW_QUAD_HEIGHT * 2,
                ),
                Some(Value::String(s)) if s.eq_ignore_ascii_case("compact") => (640, 480),
                Some(Value::Array(arr)) if arr.len() == 2 => {
                    let parse_dim = |val: &Value, axis: &str| -> Result<u32, ToolError> {
                        if val.is_f64() {
                            return Err(ToolError::InvalidArgs(format!(
                                "render.size {axis} must be an integer in 32..=2048"
                            )));
                        }
                        let Some(n) = val.as_u64() else {
                            return Err(ToolError::InvalidArgs(format!(
                                "render.size {axis} must be an integer in 32..=2048"
                            )));
                        };
                        if !(32..=2048).contains(&n) {
                            return Err(ToolError::InvalidArgs(format!(
                                "render.size {axis} ({n}) out of range 32..=2048"
                            )));
                        }
                        Ok(n as u32)
                    };
                    (parse_dim(&arr[0], "width")?, parse_dim(&arr[1], "height")?)
                }
                Some(_) => {
                    return Err(ToolError::InvalidArgs(
                        "render.size must be [width, height] (integers in 32..=2048), \"compact\", or \"hd\""
                            .to_string(),
                    ));
                }
            };
            let opts = FourViewOptions::default();

            let requested_views: Vec<String> = render_obj
                .get("views")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_str)
                        .map(|s| s.to_ascii_lowercase())
                        .collect()
                })
                .unwrap_or_else(|| vec!["4view".to_string()]);

            let mut saved_files = Vec::new();
            for vname in &requested_views {
                let img = match vname.as_str() {
                    "iso" => render_view_from_snapshot(
                        &snapshot,
                        &contacts,
                        DebugView::Iso,
                        req_w,
                        req_h,
                        &opts,
                    ),
                    "top" => render_view_from_snapshot(
                        &snapshot,
                        &contacts,
                        DebugView::Top,
                        req_w,
                        req_h,
                        &opts,
                    ),
                    "front" => render_view_from_snapshot(
                        &snapshot,
                        &contacts,
                        DebugView::Front,
                        req_w,
                        req_h,
                        &opts,
                    ),
                    "side" => render_view_from_snapshot(
                        &snapshot,
                        &contacts,
                        DebugView::Side,
                        req_w,
                        req_h,
                        &opts,
                    ),
                    _ => render_four_view_sheet_from_snapshot(
                        &snapshot,
                        &contacts,
                        (req_w / 2).max(32),
                        (req_h / 2).max(32),
                        &opts,
                    ),
                };
                if inline {
                    images_base64.push(img.to_png_base64());
                }
                if let Some(out_dir) = out_dir_opt {
                    let rel = format!("{out_dir}/{branch}_{vname}.png");
                    let dest = self.sandbox.resolve_write(&rel)?;
                    if let Some(parent) = dest.parent() {
                        fs::create_dir_all(parent)
                            .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    }
                    fs::write(&dest, img.to_png())
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    saved_files.push(dest.display().to_string());
                }
            }
            if !saved_files.is_empty() {
                if let Some(map) = payload.as_object_mut() {
                    map.insert("rendered_files".to_string(), json!(saved_files));
                }
            }
        }

        Ok(ToolOutput {
            json: payload,
            images_base64,
            is_error: false,
        })
    }

    fn tool_intervene(&mut self, args: &Value) -> Result<ToolOutput, ToolError> {
        let action = args
            .get("action")
            .and_then(Value::as_str)
            .ok_or_else(|| ToolError::InvalidArgs("intervene requires `action`".into()))?;
        let branch = args
            .get("branch")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| self.store.active_branch.clone());

        match action {
            "fork" => {
                let target = args
                    .get("target_branch")
                    .and_then(Value::as_str)
                    .ok_or_else(|| {
                        ToolError::InvalidArgs("fork requires `target_branch`".into())
                    })?;
                let src_head_id = *self.store.branches.get(&branch).ok_or(ToolError::NoScene)?;
                let src_head_step = self.store.nodes[&src_head_id].step;
                let requested_step = args
                    .get("at_step")
                    .and_then(Value::as_u64)
                    .unwrap_or(src_head_step)
                    .min(src_head_step);

                let scene = self
                    .branch_scene
                    .get(&branch)
                    .cloned()
                    .ok_or(ToolError::NoScene)?;
                let dsl = self
                    .branch_dsl
                    .get(&branch)
                    .cloned()
                    .ok_or(ToolError::NoScene)?;

                let standalone_mjcf = self.branch_standalone_mjcf.get(&branch).cloned();

                // Find exact node at requested_step or reconstruct deterministically from root!
                let lineage = self
                    .store
                    .lineage(src_head_id)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let exact_node = lineage
                    .iter()
                    .find(|n| n.step == requested_step)
                    .map(|n| n.id);

                let (node_id, new_kernel) = if let Some(exact_id) = exact_node {
                    let nid = self
                        .store
                        .fork_branch(&branch, Some(exact_id), target, None)
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    let mut k = Self::build_kernel_for(&scene, standalone_mjcf.as_ref())
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    if let Some(snap) = self.store.keyframe_cache.get(&(nid, requested_step)) {
                        k.restore_state(&actua_kernel::SimStateBlob {
                            bytes: snap.kernel_state_blob.to_vec(),
                        })
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    } else {
                        // Cache miss: replay deterministically from CompiledRoot up to requested_step
                        let root_hash = self.store.nodes[&nid].root_hash;
                        let seed = self.store.nodes[&nid].seed;
                        let root = self.store.roots[&root_hash].clone();
                        let evs = self
                            .store
                            .branch_events(target)
                            .map_err(|e| ToolError::Runtime(e.to_string()))?;
                        let rep = replay_from_root(
                            target,
                            nid,
                            &root,
                            seed,
                            requested_step,
                            &evs,
                            &mut k,
                        )
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                        k.restore_state(&rep.final_state)
                            .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    }
                    (nid, k)
                } else {
                    // Fork at an intermediate step between stored nodes: replay deterministically from root
                    let root_hash = self.store.nodes[&src_head_id].root_hash;
                    let seed = self.store.nodes[&src_head_id].seed;
                    let root = self.store.roots[&root_hash].clone();
                    let evs: Vec<InterventionEvent> = self
                        .store
                        .branch_events(&branch)
                        .map_err(|e| ToolError::Runtime(e.to_string()))?
                        .into_iter()
                        .filter(|e| e.step < requested_step)
                        .collect();
                    let mut k = Self::build_kernel_for(&scene, standalone_mjcf.as_ref())
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    let prev_active = self.store.active_branch.clone();
                    self.store
                        .init_branch(target, root, seed, &mut k)
                        .map_err(|e| ToolError::Runtime(e.to_string()))?;
                    let nid = if requested_step > 0 {
                        self.store
                            .advance_branch(target, requested_step, evs, &mut k)
                            .map_err(|e| ToolError::Runtime(e.to_string()))?
                    } else {
                        self.store.branches[target]
                    };
                    let _ = self.store.checkout_branch(&prev_active);
                    (nid, k)
                };

                self.kernels.insert(target.to_string(), new_kernel);
                self.branch_scene.insert(target.to_string(), scene);
                self.branch_dsl.insert(target.to_string(), dsl);
                if let Some(mjcf) = standalone_mjcf {
                    self.branch_standalone_mjcf.insert(target.to_string(), mjcf);
                } else {
                    self.branch_standalone_mjcf.remove(target);
                }
                self.branch_goals
                    .insert(target.to_string(), BranchGoalState::default());

                Ok(ToolOutput {
                    json: json!({
                        "action": "fork",
                        "source_branch": branch,
                        "target_branch": target,
                        "at_step": requested_step,
                        "node_id": format!("n_{node_id:04}"),
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                })
            }
            "checkout" => {
                let node_id = self
                    .store
                    .checkout_branch(&branch)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                Ok(ToolOutput {
                    json: json!({
                        "action": "checkout",
                        "active_branch": branch,
                        "node_id": format!("n_{node_id:04}"),
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                })
            }
            "apply_impulse" | "drag_perturb" | "set_pose" | "set_param" => {
                let entity = args
                    .get("entity")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ToolError::InvalidArgs(format!("{action} requires `entity`")))?;
                let params = args.get("params").and_then(Value::as_object);
                let head_id = *self.store.branches.get(&branch).ok_or(ToolError::NoScene)?;
                let cur_step = self.store.nodes[&head_id].step;
                let step = args
                    .get("at_step")
                    .and_then(Value::as_u64)
                    .unwrap_or(cur_step);

                let actor_str = params
                    .and_then(|m| m.get("actor"))
                    .and_then(Value::as_str)
                    .unwrap_or(if action == "drag_perturb" {
                        "human:web_viewport"
                    } else {
                        "agent"
                    });
                let actor_kind = match actor_str {
                    "human:web_viewport" => ActorKind::HumanViewport,
                    "human:teleop_ik" | "human:teleop" => ActorKind::HumanTeleop,
                    "policy" => ActorKind::Policy,
                    _ if actor_str.starts_with("human") => ActorKind::HumanViewport,
                    _ => ActorKind::Agent,
                };
                let is_human = matches!(
                    actor_kind,
                    ActorKind::HumanViewport | ActorKind::HumanTeleop
                );

                let before_snap = self.capture_causal_snapshot(&branch, Some(entity));
                let dt_s = self.kernels.get(&branch).map(|k| k.dt()).unwrap_or(0.002);

                let mut steps_to_advance: u64 = 1;
                let mut peak_force_n: Option<f64> = None;
                let mut impulse_ns_opt: Option<[f64; 3]> = None;
                let mut param_delta_opt: Option<String> = None;

                let (kind, payload) = match action {
                    "apply_impulse" => {
                        let f = parse_vec3_opt(params.and_then(|m| m.get("force")))
                            .or_else(|| parse_vec3_opt(params.and_then(|m| m.get("impulse"))))
                            .unwrap_or([1.0, 0.0, 0.0]);
                        if !f.iter().all(|c| c.is_finite()) {
                            return Err(ToolError::InvalidArgs(
                                "apply_impulse `force` contains non-finite values".into(),
                            ));
                        }
                        let t = parse_vec3_opt(params.and_then(|m| m.get("torque")))
                            .unwrap_or([0.0; 3]);
                        let dur = params
                            .and_then(|m| m.get("duration_steps"))
                            .and_then(Value::as_u64)
                            .unwrap_or(1)
                            .max(1);
                        let dur_s = (dur as f64) * dt_s;
                        peak_force_n = Some((f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt());
                        impulse_ns_opt = Some([f[0] * dur_s, f[1] * dur_s, f[2] * dur_s]);
                        steps_to_advance = dur.min(50);
                        (
                            InterventionKind::ApplyImpulse,
                            InterventionPayload::ApplyWrench {
                                force: f,
                                torque: t,
                                duration_steps: dur,
                            },
                        )
                    }
                    "drag_perturb" => {
                        let cur_body = self.kernels.get(&branch).and_then(|k| k.body_state(entity));
                        let target_pos = if let Some(tp) =
                            parse_vec3_opt(params.and_then(|m| m.get("target_pos")))
                        {
                            tp
                        } else if let (Some(dp), Some(bs)) = (
                            parse_vec3_opt(params.and_then(|m| m.get("delta_pos"))),
                            cur_body.as_ref(),
                        ) {
                            [bs.pos[0] + dp[0], bs.pos[1] + dp[1], bs.pos[2] + dp[2]]
                        } else {
                            return Err(ToolError::InvalidArgs(
                                "drag_perturb requires finite `params.target_pos` or `params.delta_pos`"
                                    .into(),
                            ));
                        };
                        let kp = params
                            .and_then(|m| m.get("kp"))
                            .and_then(Value::as_f64)
                            .unwrap_or(DEFAULT_SPRING_KP);
                        let kd = params
                            .and_then(|m| m.get("kd"))
                            .and_then(Value::as_f64)
                            .unwrap_or(DEFAULT_SPRING_KD);
                        let max_force_n = params
                            .and_then(|m| m.get("max_force_n").or_else(|| m.get("max_force")))
                            .and_then(Value::as_f64)
                            .unwrap_or(DEFAULT_SPRING_MAX_FORCE_N);
                        let dur = params
                            .and_then(|m| m.get("duration_steps"))
                            .and_then(Value::as_u64)
                            .unwrap_or(10)
                            .max(1);
                        let sp = SpringDamperParams::new(target_pos, kp, kd, max_force_n)
                            .map_err(ToolError::InvalidArgs)?;
                        if let Some(ref bs) = cur_body {
                            if let Ok(f0) = compute_spring_damper_force(bs.pos, bs.lin_vel, sp) {
                                peak_force_n =
                                    Some((f0[0] * f0[0] + f0[1] * f0[1] + f0[2] * f0[2]).sqrt());
                            }
                        }
                        steps_to_advance = dur.min(200);
                        (
                            InterventionKind::DragForce,
                            InterventionPayload::DragForce {
                                target_pos: sp.target_pos,
                                kp: sp.kp,
                                kd: sp.kd,
                                max_force_n: sp.max_force_n,
                                duration_steps: dur,
                            },
                        )
                    }
                    "set_pose" => {
                        let pos = parse_vec3_opt(params.and_then(|m| m.get("pos")))
                            .unwrap_or([0.0, 0.0, 0.5]);
                        if !pos.iter().all(|c| c.is_finite()) {
                            return Err(ToolError::InvalidArgs(
                                "set_pose `pos` contains non-finite values".into(),
                            ));
                        }
                        let raw_quat = if let Some(qval) = params.and_then(|m| m.get("quat")) {
                            let arr = qval.as_array().ok_or_else(|| {
                                ToolError::InvalidArgs(
                                    "set_pose `quat` must be a 4-element numeric array".into(),
                                )
                            })?;
                            if arr.len() != 4 {
                                return Err(ToolError::InvalidArgs(
                                    "set_pose `quat` must have exactly 4 elements".into(),
                                ));
                            }
                            let mut q = [0.0f64; 4];
                            for (idx, item) in arr.iter().enumerate() {
                                q[idx] = item.as_f64().ok_or_else(|| {
                                    ToolError::InvalidArgs(
                                        "set_pose `quat` elements must be finite numbers".into(),
                                    )
                                })?;
                            }
                            q
                        } else {
                            [1.0, 0.0, 0.0, 0.0]
                        };
                        let quat = validate_and_normalize_quat(raw_quat)
                            .map_err(ToolError::InvalidArgs)?;
                        (
                            InterventionKind::SetPose,
                            InterventionPayload::SetPose { pos, quat },
                        )
                    }
                    _ => {
                        if let Some(mu) = params.and_then(|m| m.get("mu")).and_then(Value::as_f64) {
                            if !mu.is_finite() || mu <= 0.0 {
                                return Err(ToolError::InvalidArgs(
                                    "set_param `mu` must be finite > 0".into(),
                                ));
                            }
                            param_delta_opt = Some(format!("mu={mu:.2}"));
                            (
                                InterventionKind::SetParam,
                                InterventionPayload::SetFriction {
                                    friction: [mu, 0.005, 0.0001],
                                },
                            )
                        } else if let Some(mass) =
                            params.and_then(|m| m.get("mass")).and_then(Value::as_f64)
                        {
                            if !mass.is_finite() || mass <= 0.0 {
                                return Err(ToolError::InvalidArgs(
                                    "set_param `mass` must be finite > 0".into(),
                                ));
                            }
                            param_delta_opt = Some(format!("mass={mass:.2}kg"));
                            (
                                InterventionKind::SetParam,
                                InterventionPayload::SetMass { mass_kg: mass },
                            )
                        } else {
                            return Err(ToolError::InvalidArgs(
                                "set_param requires `params.mu` or `params.mass`".into(),
                            ));
                        }
                    }
                };

                let ev = InterventionEvent {
                    event_id: 0,
                    step,
                    actor: actor_kind,
                    kind,
                    entity: Some(entity.to_string()),
                    payload,
                };
                let mut kernel = self.kernels.remove(&branch).ok_or(ToolError::NoScene)?;
                let res =
                    self.store
                        .advance_branch(&branch, steps_to_advance, vec![ev], &mut kernel);
                self.kernels.insert(branch.clone(), kernel);
                let node_id: NodeId = res.map_err(|e| ToolError::Runtime(e.to_string()))?;

                if is_human {
                    let after_snap = self.capture_causal_snapshot(&branch, Some(entity));
                    let end_step = step + steps_to_advance;
                    self.human_diff.record(HumanInterventionRecord {
                        event_id: 0,
                        branch: branch.clone(),
                        kind: action.to_string(),
                        actor: actor_str.to_string(),
                        entity: entity.to_string(),
                        start_step: step,
                        end_step,
                        start_time_s: (step as f64) * dt_s,
                        end_time_s: (end_step as f64) * dt_s,
                        peak_force_n,
                        impulse_ns: impulse_ns_opt,
                        param_delta: param_delta_opt,
                        handoff_ms: None,
                        before: before_snap,
                        after: after_snap,
                    });
                }

                Ok(ToolOutput {
                    json: json!({
                        "action": action,
                        "branch": branch,
                        "entity": entity,
                        "step": step,
                        "steps_executed": steps_to_advance,
                        "node_id": format!("n_{node_id:04}"),
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                })
            }
            "poll_human" => {
                let since_id = args
                    .get("since_event_id")
                    .and_then(Value::as_str)
                    .and_then(|s| s.trim_start_matches("evt_").parse::<u64>().ok());
                let diff = self.human_diff.poll(&branch, since_id);
                let val =
                    serde_json::to_value(&diff).map_err(|e| ToolError::Runtime(e.to_string()))?;
                Ok(ToolOutput {
                    json: val,
                    images_base64: Vec::new(),
                    is_error: false,
                })
            }
            "cherry_pick" => {
                let target = args
                    .get("target_branch")
                    .and_then(Value::as_str)
                    .ok_or_else(|| {
                        ToolError::InvalidArgs("cherry_pick requires `target_branch`".into())
                    })?;
                let start = args
                    .get("params")
                    .and_then(|p| p.get("start_step"))
                    .and_then(Value::as_u64)
                    .unwrap_or(0);
                let end = args
                    .get("params")
                    .and_then(|p| p.get("end_step"))
                    .and_then(Value::as_u64)
                    .unwrap_or(u64::MAX);
                let new_branch = args
                    .get("params")
                    .and_then(|p| p.get("new_branch"))
                    .and_then(Value::as_str)
                    .map(ToString::to_string)
                    .unwrap_or_else(|| format!("{target}_cp"));

                let target_standalone = self.branch_standalone_mjcf.get(target).cloned();
                let node_id = self
                    .store
                    .cherry_pick(&branch, start..end, target, &new_branch, |sc| {
                        Self::build_kernel_for(sc, target_standalone.as_ref())
                    })
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;

                // Register live kernel, scene, and DSL for `new_branch` so subsequent simulate/observe/export work!
                let scene = self
                    .branch_scene
                    .get(target)
                    .cloned()
                    .ok_or(ToolError::NoScene)?;
                let dsl = self
                    .branch_dsl
                    .get(target)
                    .cloned()
                    .ok_or(ToolError::NoScene)?;
                let mut cp_kernel = Self::build_kernel_for(&scene, target_standalone.as_ref())
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let replay = self
                    .store
                    .replay_branch(&new_branch, |sc| {
                        Self::build_kernel_for(sc, target_standalone.as_ref())
                    })
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                cp_kernel
                    .restore_state(&replay.final_state)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;

                self.kernels.insert(new_branch.clone(), cp_kernel);
                self.branch_scene.insert(new_branch.clone(), scene);
                self.branch_dsl.insert(new_branch.clone(), dsl);
                if let Some(mjcf) = target_standalone {
                    self.branch_standalone_mjcf.insert(new_branch.clone(), mjcf);
                } else {
                    self.branch_standalone_mjcf.remove(&new_branch);
                }
                self.branch_goals
                    .insert(new_branch.clone(), BranchGoalState::default());

                Ok(ToolOutput {
                    json: json!({
                        "action": "cherry_pick",
                        "source_branch": branch,
                        "target_branch": target,
                        "new_branch": new_branch,
                        "node_id": format!("n_{node_id:04}"),
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                })
            }
            other => Err(ToolError::InvalidArgs(format!(
                "unknown intervene action '{other}'"
            ))),
        }
    }

    fn tool_export(&mut self, args: &Value) -> Result<ToolOutput, ToolError> {
        let format = args
            .get("format")
            .and_then(Value::as_str)
            .ok_or_else(|| ToolError::InvalidArgs("export requires `format`".into()))?;
        let out_raw = args
            .get("out")
            .or_else(|| args.get("path"))
            .and_then(Value::as_str)
            .ok_or_else(|| ToolError::InvalidArgs("export requires `out`".into()))?;
        let include_cameras = args
            .get("include_cameras")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let branch = args
            .get("branch")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| self.store.active_branch.clone());

        let dest = self.sandbox.resolve_write(out_raw)?;
        if let Some(parent) = dest.parent() {
            fs::create_dir_all(parent).map_err(|e| ToolError::Runtime(e.to_string()))?;
        }

        let bytes_written = match format {
            "actua" => {
                let dsl = self.branch_dsl.get(&branch).ok_or(ToolError::NoScene)?;
                fs::write(&dest, dsl).map_err(|e| ToolError::Runtime(e.to_string()))?;
                dsl.len()
            }
            "mjcf" => {
                let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
                let xml = kernel
                    .to_mjcf_xml()
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                fs::write(&dest, &xml).map_err(|e| ToolError::Runtime(e.to_string()))?;
                xml.len()
            }
            "csv" => {
                let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
                let mut csv = String::from("entity,x,y,z,vx,vy,vz,mass_kg\n");
                for b in kernel.body_states() {
                    csv.push_str(&format!(
                        "{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}\n",
                        b.name,
                        b.pos[0],
                        b.pos[1],
                        b.pos[2],
                        b.lin_vel[0],
                        b.lin_vel[1],
                        b.lin_vel[2],
                        b.mass_kg
                    ));
                }
                fs::write(&dest, &csv).map_err(|e| ToolError::Runtime(e.to_string()))?;
                csv.len()
            }
            "json" => {
                let summary = self
                    .store
                    .observe_summary(&branch, 100)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let bytes = serde_json::to_vec_pretty(&summary)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                fs::write(&dest, &bytes).map_err(|e| ToolError::Runtime(e.to_string()))?;
                bytes.len()
            }
            "png" => {
                let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
                let snapshot = kernel.render_snapshot();
                let sheet = render_four_view_sheet_from_snapshot(
                    &snapshot,
                    &kernel.contacts(),
                    DEFAULT_FOUR_VIEW_QUAD_WIDTH,
                    DEFAULT_FOUR_VIEW_QUAD_HEIGHT,
                    &FourViewOptions::default(),
                );
                let png = sheet.to_png();
                fs::write(&dest, &png).map_err(|e| ToolError::Runtime(e.to_string()))?;
                png.len()
            }
            "scene_graph" => {
                let kernel = self.kernels.get(&branch).ok_or(ToolError::NoScene)?;
                let sg = kernel.extract_scene_graph(&branch, &branch);
                let bytes = serde_json::to_vec_pretty(&sg)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                // P1-4: Enforce 32 MiB scene-graph cap and atomic temp-file + rename write
                write_scene_graph_json_atomic(&dest, &bytes, MAX_SCENE_GRAPH_JSON_BYTES)?;
                bytes.len()
            }
            "actuabundle" => {
                let dsl = self
                    .branch_dsl
                    .get(&branch)
                    .ok_or(ToolError::NoScene)?
                    .clone();
                let scene = self
                    .branch_scene
                    .get(&branch)
                    .ok_or(ToolError::NoScene)?
                    .clone();
                let events = self
                    .store
                    .branch_events(&branch)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let summary = self.store.observe_summary(&branch, 100).ok();
                let head_id = self.store.branches[&branch];
                let head = &self.store.nodes[&head_id];
                let vfs_assets = collect_dsl_vfs_assets(&dsl, self.sandbox.roots())
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let standalone_mjcf = self.branch_standalone_mjcf.get(&branch);
                let mut replay_kernel = Self::build_kernel_for(&scene, standalone_mjcf)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let bundle = record_actuabundle(
                    branch.clone(),
                    branch.clone(),
                    dsl,
                    &scene,
                    vfs_assets,
                    head.seed,
                    head.step,
                    &events,
                    &mut replay_kernel,
                    summary,
                )
                .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let bytes = bundle
                    .save_to_path(&dest)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                return Ok(ToolOutput {
                    json: json!({
                        "exported": true,
                        "format": format,
                        "branch": branch,
                        "path": dest.display().to_string(),
                        "bytes": bytes,
                        "state_sha256": bundle.state_sha256,
                        "trajectory_sha256": bundle.trajectory_sha256,
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                });
            }
            "lerobot" | "rlds" => {
                let scene = self
                    .branch_scene
                    .get(&branch)
                    .ok_or(ToolError::NoScene)?
                    .clone();
                let events = self
                    .store
                    .branch_events(&branch)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let head_id = self.store.branches[&branch];
                let head = &self.store.nodes[&head_id];
                let standalone_mjcf = self.branch_standalone_mjcf.get(&branch);
                let mut replay_kernel = Self::build_kernel_for(&scene, standalone_mjcf)
                    .map_err(|e| ToolError::Runtime(e.to_string()))?;
                let dt_s = replay_kernel.dt();
                let period = scene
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
                        for ext in &snap.cameras {
                            let mut cam = RgbdCamera::from_extrinsics(ext);
                            cam.render_seg = false;
                            let frame = r.render_rgbd(&snap, &cam);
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
                let episode = record_dataset_episode(
                    format!("actua_{branch}"),
                    format!("actua mcp episode on branch {branch}"),
                    &scene,
                    head.seed,
                    head.step.max(period),
                    period,
                    &events,
                    &mut replay_kernel,
                    cb_opt,
                )
                .map_err(ToolError::Runtime)?;
                let rep = if format == "lerobot" {
                    export_lerobot_v2(&dest, &episode, include_cameras)
                } else {
                    export_rlds(&dest, &episode, include_cameras)
                }
                .map_err(ToolError::Runtime)?;
                return Ok(ToolOutput {
                    json: json!({
                        "exported": true,
                        "format": rep.format,
                        "branch": branch,
                        "path": rep.output_dir,
                        "episode_steps": rep.episode_steps,
                        "human_intervention_steps": rep.human_intervention_steps,
                        "files_written": rep.files_written,
                        "bytes": rep.total_bytes,
                        "cameras_included": rep.cameras_included,
                        "sha256": rep.sha256,
                    }),
                    images_base64: Vec::new(),
                    is_error: false,
                });
            }
            other => {
                return Err(ToolError::InvalidArgs(format!(
                    "unsupported export format '{other}'"
                )))
            }
        };

        Ok(ToolOutput {
            json: json!({
                "exported": true,
                "format": format,
                "branch": branch,
                "path": dest.display().to_string(),
                "bytes": bytes_written,
            }),
            images_base64: Vec::new(),
            is_error: false,
        })
    }

    fn capture_causal_snapshot(
        &mut self,
        branch: &str,
        entity: Option<&str>,
    ) -> CausalMetricSnapshot {
        let goals = self.update_and_evaluate_branch_goals(branch, 0.0);
        let stage = if goals.get("placed").copied().unwrap_or(false) {
            "placed".to_string()
        } else if goals.get("lifted").copied().unwrap_or(false) {
            "lifted".to_string()
        } else if goals.get("grasped").copied().unwrap_or(false) {
            "grasped".to_string()
        } else if goals.values().any(|&v| v) {
            goals
                .iter()
                .find(|(_, &v)| v)
                .map(|(k, _)| k.clone())
                .unwrap_or_else(|| "active".to_string())
        } else if self
            .branch_scene
            .get(branch)
            .is_some_and(|sc| sc.entities.iter().any(|e| e.robot.is_some()))
        {
            "reach".to_string()
        } else {
            "idle".to_string()
        };

        let (Some(sc), Some(k)) = (self.branch_scene.get(branch), self.kernels.get(branch)) else {
            return CausalMetricSnapshot {
                stage,
                goals,
                ee_pos_err_m: None,
                ee_pos_m: None,
                entity_pos_m: None,
            };
        };
        let emb = compute_embodied_metrics(sc, k, &goals);
        let ee_pos_err_m = if emb.has_robot && emb.ee_pos_err_m.is_finite() {
            Some(emb.ee_pos_err_m)
        } else {
            None
        };
        let ee_pos_m = sc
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
            goals,
            ee_pos_err_m,
            ee_pos_m,
            entity_pos_m,
        }
    }
}

fn parse_vec3_opt(v: Option<&Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

#[inline]
fn round4(v: f64) -> f64 {
    (v * 10_000.0).round() / 10_000.0
}

#[inline]
fn round3(v: f64) -> f64 {
    (v * 1_000.0).round() / 1_000.0
}

/// P1-4: Enforce size ceiling (`max_bytes`) and atomically write scene-graph JSON via
/// same-directory temporary file + `fs::rename`, cleaning up the temp file on any error.
pub(crate) fn write_scene_graph_json_atomic(
    dest: &std::path::Path,
    bytes: &[u8],
    max_bytes: usize,
) -> Result<(), ToolError> {
    if bytes.len() > max_bytes {
        return Err(ToolError::Runtime(format!(
            "scene_graph JSON size ({} bytes) exceeds maximum allowed limit ({} bytes)",
            bytes.len(),
            max_bytes
        )));
    }
    let parent = dest
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| std::path::Path::new("."));
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let tmp = parent.join(format!(
        ".actua_sg_tmp_{}_{}.json",
        std::process::id(),
        nanos
    ));
    if let Err(e) = fs::write(&tmp, bytes) {
        let _ = fs::remove_file(&tmp);
        return Err(ToolError::Runtime(format!(
            "failed to write temporary scene_graph file: {e}"
        )));
    }
    if let Err(e) = fs::rename(&tmp, dest) {
        let _ = fs::remove_file(&tmp);
        return Err(ToolError::Runtime(format!(
            "failed to atomically move scene_graph into '{}': {e}",
            dest.display()
        )));
    }
    Ok(())
}
