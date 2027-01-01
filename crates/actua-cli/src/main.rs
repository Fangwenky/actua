// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua` CLI binary exposing `eval`, `lint`, `run`, `replay`, `serve`, `mcp`, `bridge`, `rollout`, and `depth-fixture`.

mod fetch_robot;
mod robot_manifests;

use actua_bridge::{
    load_rollout_log, record_rollout, replay_rollout_detached, save_rollout_log, spawn_tcp_bridge,
    spawn_uds_bridge, BridgeConfig, ClockMode, DepthWireFormat,
};
use actua_dsl::{compile_dsl, load_any_model, AutoStageOptions, CompileOptions, LoadedModel};
use actua_kernel::{
    blend_handoff_action, lint_scene_static, lint_zero_step_kernel, HandoffBlendCurve, LintConfig,
    LintSeverity, Perturbation, RenderGeomPrimitive, SceneSpec, SimKernel, DEFAULT_SPRING_KD,
    DEFAULT_SPRING_KP, DEFAULT_SPRING_MAX_FORCE_N,
};
use actua_mcp::{run_stdio_server, Sandbox};
use actua_mj::{DragIkConfig, DragIkTarget, MuJoCoKernel};
use actua_render::{
    render_four_view_sheet_from_snapshot, render_four_views_from_snapshot,
    render_view_from_snapshot, DebugView, FourViewOptions, RgbdCamera, RgbdRenderer, StudioTheme,
    DEFAULT_FOUR_VIEW_QUAD_HEIGHT, DEFAULT_FOUR_VIEW_QUAD_WIDTH,
};
use actua_server::{
    encode_base64, spawn_server_with_config, validate_bind_addr, ServerConfig, StudioSession,
};
use actua_timeline::{
    collect_dsl_vfs_assets, export_lerobot_v2, export_rlds, is_human_intervention_state,
    record_actuabundle, record_dataset_episode, replay_and_verify_bundle, ActorKind, ActuaBundle,
    DatasetCameraSpec, DatasetEpisode, DatasetStep, InterventionEvent, InterventionKind,
    InterventionPayload, TimelineStore,
};
use serde_json::{json, Value};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OutputFormat {
    Text,
    Json,
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }

    match args[0].as_str() {
        "eval" => cmd_eval(&args[1..]),
        "lint" => cmd_lint(&args[1..]),
        "run" => cmd_run_or_replay("run", &args[1..]),
        "replay" => cmd_run_or_replay("replay", &args[1..]),
        "export" => cmd_export(&args[1..]),
        "serve" => cmd_serve(&args[1..]),
        "render" => cmd_render(&args[1..]),
        "fetch-robot" => fetch_robot::cmd_fetch_robot(&args[1..]),
        "mcp" => cmd_mcp(&args[1..]),
        "bridge" => cmd_bridge(&args[1..]),
        "rollout" => cmd_rollout(&args[1..]),
        "depth-fixture" => cmd_depth_fixture(&args[1..]),
        "--version" | "-V" => {
            println!("actua {}", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        other => {
            eprintln!("error: unknown subcommand '{other}'");
            print_usage();
            ExitCode::from(2)
        }
    }
}

fn print_usage() {
    println!(
        "actua {} — Agent-native deterministic physics & embodied AI simulation CLI\n\n\
         USAGE:\n  \
           actua eval <file.actua|xml|urdf|stl|obj|glb> [--json] [--format <json|text>]\n  \
           actua lint [--strict|--no-strict] [--json] [--format <json|text>] <file.actua|xml|urdf|stl|obj|glb>\n  \
           actua run [<file> | --scene <file> | --bundle <file.actuabundle>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration <sec> | --duration-s <sec>] [--summary] [--json] [--format <json|text>] [--render <dir>] [--export <path>] [--determinism-runs <n>]\n  \
           actua replay [<file> | --scene <file> | --bundle <file.actuabundle>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration-s <sec>] [--format <json|text>]\n  \
           actua export [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--rollout <rollout.json>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration-s <sec>] [--adversarial-demo] [--simulate-handoff] [--include-cameras] --format <actuabundle|lerobot|rlds> (--out <path> | --output <path>) [--format-output <json|text>]\n  \
           actua serve <file.actua|xml|urdf|stl|obj|glb> [--host 127.0.0.1] [--port 7310] [--root <dir>]\n  \
           actua render <file.actua|xml|urdf|stl|obj|glb> --output <png|dir> [--width 1280] [--height 960] [--view 4view|iso|front|side|top] [--camera <name>] [--rgbd] [--theme dark|light] [--show-collision]\n  \
           actua fetch-robot (<name> [--dir <path>] | --list)\n  \
           actua mcp [--root <dir>]...\n  \
           actua bridge <file.actua> [--uds <sock>] [--tcp <host:port>] [--clock lockstep|paced] [--hz <rate>] [--depth-format Depth16|Depth32Float] [--record-log <path>] [--max-connections <n>]\n  \
           actua rollout <file.actua> [--vla-url <http://...>] [--steps <n>] [--seed <n>] [--chunk-size <n>] [--simulate-handoff] [--takeover-trace <path>] [--blend-ms <ms>] [--record-log <path>] [--replay-log <path>] [--render-cam <name>] [--render-out <path>] [--format <json|text>]\n  \
           actua depth-fixture <file.actua> --out <fixture.json> [--depth-format Depth16|Depth32Float] [--depth-scale-m <0.001>]",
        env!("CARGO_PKG_VERSION")
    );
}

fn parse_format(val: &str) -> Result<OutputFormat, String> {
    match val.to_ascii_lowercase().as_str() {
        "json" => Ok(OutputFormat::Json),
        "text" => Ok(OutputFormat::Text),
        other => Err(format!(
            "invalid --format '{other}' (expected 'json' or 'text')"
        )),
    }
}

fn load_model_from_file(path: &Path, seed_override: Option<u64>) -> Result<LoadedModel, String> {
    let base_dir = path.parent().map(Path::to_path_buf);
    let cache_dir = base_dir
        .as_ref()
        .map(|d| d.join(".actua-cache"))
        .unwrap_or_else(|| PathBuf::from(".actua-cache"));
    let opts = AutoStageOptions {
        sandbox_roots: Vec::new(),
        cache_dir: Some(cache_dir),
        seed_override,
        ..AutoStageOptions::default()
    };
    load_any_model(path, &opts)
}

fn compile_from_file(
    path: &Path,
    seed_override: Option<u64>,
) -> Result<(String, SceneSpec), String> {
    let loaded = load_model_from_file(path, seed_override)?;
    Ok((loaded.dsl_source, loaded.scene))
}

fn cmd_eval(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut format = OutputFormat::Text;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua eval <file.actua> [--json] [--format <json|text>]");
                return ExitCode::SUCCESS;
            }
            "--json" => {
                format = OutputFormat::Json;
                i += 1;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires a value ('json' or 'text')");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: actua eval <file.actua> [--json] [--format <json|text>]");
        return ExitCode::from(2);
    };

    let (_, scene) = match compile_from_file(Path::new(&file), None) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("eval error: {e}");
            return ExitCode::from(1);
        }
    };

    let summary = json!({
        "file": file,
        "world": {
            "dt_ms": scene.world.dt_s * 1000.0,
            "gravity": scene.world.gravity,
            "integrator": scene.world.integrator,
            "solver_iters": scene.world.solver_iters,
            "seed": scene.world.seed,
        },
        "params": scene.params,
        "entities": scene.entities.iter().map(|e| json!({
            "name": e.name,
            "static": e.is_static,
            "material": e.material.name,
            "mass_kg": e.estimated_mass_kg(),
            "pos": e.pose.pos,
            "quat": e.pose.quat,
        })).collect::<Vec<_>>(),
        "joints": scene.joints.len(),
        "goals": scene.goals,
        "anchors": scene.anchors.len(),
    });

    if format == OutputFormat::Json {
        match serde_json::to_string_pretty(&summary) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("serialization error: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        println!(
            "actua eval OK: {} entities, {} joints, {} goals, {} anchors (dt={:.2}ms, seed={})",
            scene.entities.len(),
            scene.joints.len(),
            scene.goals.len(),
            scene.anchors.len(),
            scene.world.dt_s * 1000.0,
            scene.world.seed,
        );
        for e in &scene.entities {
            println!(
                "  - {:<14} static={:<5} mat={:<10} pos=({:.3}, {:.3}, {:.3})",
                e.name, e.is_static, e.material.name, e.pose.pos[0], e.pose.pos[1], e.pose.pos[2]
            );
        }
    }
    ExitCode::SUCCESS
}

fn cmd_lint(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut strict = true;
    let mut format = OutputFormat::Text;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua lint [--strict|--no-strict] [--json] [--format <json|text>] <file.actua>");
                return ExitCode::SUCCESS;
            }
            "--strict" => {
                strict = true;
                i += 1;
            }
            "--no-strict" => {
                strict = false;
                i += 1;
            }
            "--json" => {
                format = OutputFormat::Json;
                i += 1;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires a value ('json' or 'text')");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: actua lint [--strict|--no-strict] [--json] [--format <json|text>] <file.actua>"
        );
        return ExitCode::from(2);
    };

    let (_, scene) = match compile_from_file(Path::new(&file), None) {
        Ok(x) => x,
        Err(e) => {
            if format == OutputFormat::Json {
                let payload = json!({
                    "ok": false,
                    "committed": false,
                    "rolled_back": true,
                    "strict": strict,
                    "errors": 1,
                    "warnings": 0,
                    "diagnostics": [{
                        "code": "DSL-E001",
                        "severity": "error",
                        "category": "dsl_parse_compile",
                        "entity": Value::Null,
                        "message": e,
                        "hint": "Fix Actua DSL v0.1 syntax or semantic declaration error."
                    }]
                });
                if let Ok(s) = serde_json::to_string_pretty(&payload) {
                    println!("{s}");
                }
            } else {
                eprintln!("[ERROR] DSL-E001: {e}");
            }
            return ExitCode::from(1);
        }
    };

    let sandbox_roots: Vec<PathBuf> = Path::new(&file)
        .parent()
        .and_then(|d| {
            let p = if d.as_os_str().is_empty() {
                Path::new(".")
            } else {
                d
            };
            fs::canonicalize(p).ok()
        })
        .into_iter()
        .collect();
    let cfg = LintConfig {
        sandbox_roots,
        ..LintConfig::default()
    };
    let mut report = lint_scene_static(&scene, &cfg);
    if !report.has_errors() || !strict {
        match MuJoCoKernel::from_scene(&scene) {
            Ok(mut k) => lint_zero_step_kernel(&scene, &mut k, &cfg, &mut report),
            Err(err) => {
                report.diagnostics.push(actua_kernel::Diagnostic {
                    code: "PHY-E004".to_string(),
                    severity: LintSeverity::Error,
                    category: "degenerate_geometry".to_string(),
                    entity: None,
                    related_entity: None,
                    span: None,
                    measured: json!({ "error": err.to_string() }),
                    limit: json!({ "valid_model": true }),
                    message: err.to_string(),
                    hint: "Inspect entity geometry, masses, and joints.".to_string(),
                });
            }
        }
    }

    let errors = report
        .diagnostics
        .iter()
        .filter(|d| d.severity == LintSeverity::Error)
        .count();
    let warnings = report
        .diagnostics
        .iter()
        .filter(|d| d.severity == LintSeverity::Warn)
        .count();
    let committed = if strict { errors == 0 } else { true };
    let rolled_back = !committed;

    if format == OutputFormat::Json {
        let payload = json!({
            "ok": errors == 0,
            "committed": committed,
            "rolled_back": rolled_back,
            "strict": strict,
            "errors": errors,
            "warnings": warnings,
            "diagnostics": report.diagnostics,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("serialization error: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        for d in &report.diagnostics {
            let sev = match d.severity {
                LintSeverity::Error => "ERROR",
                LintSeverity::Warn => "WARN ",
            };
            println!("[{sev}] {}: {} (hint: {})", d.code, d.message, d.hint);
        }
        println!("lint result: {errors} error(s), {warnings} warning(s)");
    }

    if strict && errors > 0 {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn cmd_run_or_replay(mode: &str, args: &[String]) -> ExitCode {
    let mut scene_file: Option<String> = None;
    let mut bundle_file: Option<String> = None;
    let mut log_file: Option<String> = None;
    let mut seed_override: Option<u64> = None;
    let mut steps_override: Option<u64> = None;
    let mut duration_s: Option<f64> = None;
    let mut show_summary = false;
    let mut format = OutputFormat::Text;
    let mut render_dir: Option<PathBuf> = None;
    let mut export_path: Option<PathBuf> = None;
    let mut det_runs: usize = 1;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!(
                    "usage: actua {mode} [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration <sec> | --duration-s <sec>] [--summary] [--json] [--format <json|text>] [--render <dir>] [--export <path>] [--determinism-runs <n>]"
                );
                return ExitCode::SUCCESS;
            }
            "--scene" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --scene requires a path");
                    return ExitCode::from(2);
                }
                scene_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--bundle" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --bundle requires a path");
                    return ExitCode::from(2);
                }
                bundle_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--log" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --log requires a path");
                    return ExitCode::from(2);
                }
                log_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--seed" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --seed requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(v) => seed_override = Some(v),
                    Err(_) => {
                        eprintln!("error: invalid --seed '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--steps" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --steps requires a positive integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(v) if v >= 1 => steps_override = Some(v),
                    _ => {
                        eprintln!("error: invalid --steps '{}' (must be >= 1)", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--duration" | "--duration-s" => {
                if i + 1 >= args.len() {
                    eprintln!("error: {} requires a positive number", args[i]);
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<f64>() {
                    Ok(v) if v.is_finite() && v > 0.0 => duration_s = Some(v),
                    _ => {
                        eprintln!(
                            "error: invalid {} '{}' (must be finite > 0)",
                            args[i],
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--summary" => {
                show_summary = true;
                i += 1;
            }
            "--json" => {
                format = OutputFormat::Json;
                i += 1;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires a value ('json' or 'text')");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--render" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --render requires a directory path");
                    return ExitCode::from(2);
                }
                render_dir = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--export" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --export requires an output path");
                    return ExitCode::from(2);
                }
                export_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--determinism-runs" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --determinism-runs requires a positive integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<usize>() {
                    Ok(v) if v >= 1 => det_runs = v,
                    _ => {
                        eprintln!(
                            "error: invalid --determinism-runs '{}' (must be >= 1)",
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && scene_file.is_none() && bundle_file.is_none() => {
                if a.ends_with(".actuabundle") {
                    bundle_file = Some(a.to_string());
                } else {
                    scene_file = Some(a.to_string());
                }
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    if scene_file.is_none() && bundle_file.is_none() {
        eprintln!(
            "usage: actua {mode} [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--seed <n>] [--steps <n>] [--duration-s <sec>] [--format json]"
        );
        return ExitCode::from(2);
    }

    if let Some(ref bpath) = bundle_file {
        return run_offline_bundle_replay(
            mode,
            Path::new(bpath),
            seed_override,
            det_runs,
            format,
            render_dir,
        );
    }

    let mut interventions: Vec<InterventionEvent> = Vec::new();
    let loaded = {
        let path = scene_file.as_deref().unwrap_or("");
        match load_model_from_file(Path::new(path), seed_override) {
            Ok(x) => x,
            Err(e) => {
                eprintln!("{mode} compile error: {e}");
                return ExitCode::from(1);
            }
        }
    };
    let src = loaded.dsl_source.clone();
    let scene = loaded.scene.clone();

    if let Some(ref lpath) = log_file {
        let raw = match fs::read_to_string(lpath) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{mode} log read error: {e}");
                return ExitCode::from(1);
            }
        };
        match serde_json::from_str::<Vec<InterventionEvent>>(&raw) {
            Ok(evs) => interventions.extend(evs),
            Err(e) => {
                eprintln!("{mode} log parse error: {e}");
                return ExitCode::from(1);
            }
        }
    }

    let mut kernel = match if let Some(ref mjcf) = loaded.standalone_mjcf {
        MuJoCoKernel::from_sanitized_mjcf(mjcf, scene.clone(), loaded.keyframe.as_deref())
    } else {
        MuJoCoKernel::from_scene(&scene)
    } {
        Ok(k) => k,
        Err(e) => {
            eprintln!("{mode} kernel error: {e}");
            return ExitCode::from(1);
        }
    };

    let prov = kernel.provenance();
    let steps = if let Some(s) = steps_override {
        s
    } else if let Some(dur) = duration_s {
        (dur / kernel.dt()).round().max(1.0) as u64
    } else {
        (1.0 / kernel.dt()).round().max(1.0) as u64
    };

    let mut store = TimelineStore::new(64, 250);
    let root = store.register_root(&src, scene.clone(), &prov);
    if let Err(e) = store.init_branch("main", root, scene.world.seed, &mut kernel) {
        eprintln!("timeline init error: {e}");
        return ExitCode::from(1);
    }
    let head = match store.advance_branch("main", steps, interventions, &mut kernel) {
        Ok(id) => id,
        Err(e) => {
            eprintln!("simulation error: {e}");
            return ExitCode::from(1);
        }
    };

    // For `replay` mode, always verify replay from CompiledRoot matches stored state bit-for-bit.
    if mode == "replay" || det_runs > 1 {
        let base_replay = match store.replay_branch("main", MuJoCoKernel::from_scene) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("replay error: {e}");
                return ExitCode::from(1);
            }
        };
        if base_replay.state_hash != store.nodes[&head].state_hash {
            eprintln!("determinism error: replay hash mismatch vs recorded execution");
            return ExitCode::from(1);
        }
        for run in 1..det_runs {
            let r = match store.replay_branch("main", MuJoCoKernel::from_scene) {
                Ok(r) => r,
                Err(e) => {
                    eprintln!("replay error at run {run}: {e}");
                    return ExitCode::from(1);
                }
            };
            if r.state_hash != base_replay.state_hash
                || r.final_state.bytes != base_replay.final_state.bytes
            {
                eprintln!("determinism failure at run {run}");
                return ExitCode::from(1);
            }
        }
        if det_runs > 1 {
            eprintln!(
                "determinism verified: {det_runs}/{det_runs} runs bit-exact (sha256={})",
                hex::encode(base_replay.state_hash)
            );
        }
    }

    let state_hash = hex::encode(store.nodes[&head].state_hash);
    let summary = match store.observe_summary("main", 25) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("summary aggregation error: {e}");
            return ExitCode::from(1);
        }
    };

    if let Some(dir) = render_dir {
        if let Err(e) = fs::create_dir_all(&dir) {
            eprintln!("failed to create render dir: {e}");
            return ExitCode::from(1);
        }
        let snapshot = kernel.render_snapshot();
        let contacts = kernel.contacts();
        let opts = FourViewOptions::default();
        for named in render_four_views_from_snapshot(
            &snapshot,
            &contacts,
            DEFAULT_FOUR_VIEW_QUAD_WIDTH,
            DEFAULT_FOUR_VIEW_QUAD_HEIGHT,
            &opts,
        ) {
            let out_p = dir.join(format!("{}.png", named.view.name()));
            if let Err(e) = fs::write(&out_p, named.image.to_png()) {
                eprintln!("failed to write {}: {e}", out_p.display());
                return ExitCode::from(1);
            }
        }
        let sheet = render_four_view_sheet_from_snapshot(
            &snapshot,
            &contacts,
            DEFAULT_FOUR_VIEW_QUAD_WIDTH,
            DEFAULT_FOUR_VIEW_QUAD_HEIGHT,
            &opts,
        );
        let sheet_p = dir.join("4view.png");
        if let Err(e) = fs::write(&sheet_p, sheet.to_png()) {
            eprintln!("failed to write {}: {e}", sheet_p.display());
            return ExitCode::from(1);
        }
    }

    if let Some(exp) = export_path {
        if let Some(p) = exp.parent() {
            if !p.as_os_str().is_empty() {
                let _ = fs::create_dir_all(p);
            }
        }
        let ext = exp
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("json")
            .to_ascii_lowercase();
        let write_res = match ext.as_str() {
            "xml" | "mjcf" => kernel
                .to_mjcf_xml()
                .map_err(|e| e.to_string())
                .and_then(|xml| fs::write(&exp, xml).map_err(|e| e.to_string())),
            "csv" => {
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
                fs::write(&exp, csv).map_err(|e| e.to_string())
            }
            "actuabundle" => {
                let events = store.branch_events("main").unwrap_or_default();
                let search_roots: Vec<PathBuf> = scene_file
                    .as_deref()
                    .and_then(|p| Path::new(p).parent())
                    .map(|p| {
                        if p.as_os_str().is_empty() {
                            PathBuf::from(".")
                        } else {
                            p.to_path_buf()
                        }
                    })
                    .into_iter()
                    .collect();
                let scene_name = scene_file
                    .as_deref()
                    .and_then(|p| Path::new(p).file_stem())
                    .and_then(|s| s.to_str())
                    .unwrap_or("actua_scene")
                    .to_string();
                collect_dsl_vfs_assets(&src, &search_roots)
                    .map_err(|e| e.to_string())
                    .and_then(|vfs_assets| {
                        let mut rec_kernel =
                            MuJoCoKernel::from_scene(&scene).map_err(|e| e.to_string())?;
                        let bundle = record_actuabundle(
                            scene_name,
                            "main".to_string(),
                            src.clone(),
                            &scene,
                            vfs_assets,
                            scene.world.seed,
                            steps,
                            &events,
                            &mut rec_kernel,
                            Some(summary.clone()),
                        )
                        .map_err(|e| e.to_string())?;
                        bundle
                            .save_to_path(&exp)
                            .map(|_| ())
                            .map_err(|e| e.to_string())
                    })
            }
            _ => {
                let bundle = json!({
                    "provenance": prov,
                    "seed": scene.world.seed,
                    "steps": steps,
                    "sim_time_s": kernel.sim_time(),
                    "state_sha256": state_hash,
                    "summary": summary,
                });
                serde_json::to_vec_pretty(&bundle)
                    .map_err(|e| e.to_string())
                    .and_then(|b| fs::write(&exp, b).map_err(|e| e.to_string()))
            }
        };
        if let Err(e) = write_res {
            eprintln!("export failed: {e}");
            return ExitCode::from(1);
        }
    }

    if format == OutputFormat::Json {
        let payload = json!({
            "mode": mode,
            "provenance": prov,
            "seed": scene.world.seed,
            "steps": steps,
            "sim_time_s": kernel.sim_time(),
            "state_sha256": state_hash,
            "qpos": kernel.qpos(),
            "qvel": kernel.qvel(),
            "summary": summary,
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("serialization error: {e}");
                return ExitCode::from(1);
            }
        }
    } else if show_summary {
        match serde_json::to_string_pretty(&summary) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("serialization error: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        println!(
            "actua {mode} OK: steps={steps}, sim_time={:.3}s, platform={}, sha256={}",
            kernel.sim_time(),
            prov.platform_tag,
            &state_hash[..16]
        );
    }
    ExitCode::SUCCESS
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ServeCliOptions {
    file: String,
    host: String,
    port: u16,
    export_root: Option<PathBuf>,
    allow_non_loopback: bool,
}

enum ParseServeResult {
    Help,
    Ok(ServeCliOptions),
    Err(String),
}

fn parse_serve_args(args: &[String]) -> ParseServeResult {
    let mut file: Option<String> = None;
    let mut host = "127.0.0.1".to_string();
    let mut port: u16 = 7310;
    let mut export_root: Option<PathBuf> = None;
    let mut allow_non_loopback = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => return ParseServeResult::Help,
            "--host" => {
                if i + 1 >= args.len() {
                    return ParseServeResult::Err("error: --host requires an address".to_string());
                }
                host = args[i + 1].clone();
                i += 2;
            }
            "--port" => {
                if i + 1 >= args.len() {
                    return ParseServeResult::Err(
                        "error: --port requires a port number".to_string(),
                    );
                }
                match args[i + 1].parse::<u16>() {
                    Ok(p) => port = p,
                    Err(_) => {
                        return ParseServeResult::Err(format!(
                            "error: invalid --port '{}'",
                            args[i + 1]
                        ));
                    }
                }
                i += 2;
            }
            "--root" => {
                if i + 1 >= args.len() {
                    return ParseServeResult::Err(
                        "error: --root requires a directory path".to_string(),
                    );
                }
                export_root = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--allow-non-loopback" => {
                allow_non_loopback = true;
                i += 1;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                return ParseServeResult::Err(format!(
                    "error: unknown or unexpected argument '{other}'"
                ));
            }
        }
    }

    let Some(file) = file else {
        return ParseServeResult::Err(
            "usage: actua serve <file.actua> [--host 127.0.0.1] [--port 7310] [--root <dir>] [--allow-non-loopback]"
                .to_string(),
        );
    };

    let bind_check = if host.contains(':') && !host.starts_with('[') {
        format!("[{host}]:{port}")
    } else {
        format!("{host}:{port}")
    };
    if let Err(e) = validate_bind_addr(&bind_check, allow_non_loopback) {
        return ParseServeResult::Err(format!("security error: {e}"));
    }

    ParseServeResult::Ok(ServeCliOptions {
        file,
        host,
        port,
        export_root,
        allow_non_loopback,
    })
}

fn cmd_serve(args: &[String]) -> ExitCode {
    let opts = match parse_serve_args(args) {
        ParseServeResult::Help => {
            println!(
                "usage: actua serve <file.actua> [--host 127.0.0.1] [--port 7310] [--root <dir>] [--allow-non-loopback]"
            );
            return ExitCode::SUCCESS;
        }
        ParseServeResult::Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
        ParseServeResult::Ok(opts) => opts,
    };

    let loaded = match load_model_from_file(Path::new(&opts.file), None) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("serve compile error: {e}");
            return ExitCode::from(1);
        }
    };

    let mut session = match StudioSession::from_loaded_model(loaded) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("serve init error: {e}");
            return ExitCode::from(1);
        }
    };
    let asset_roots: Vec<PathBuf> = Path::new(&opts.file)
        .parent()
        .map(|p| {
            if p.as_os_str().is_empty() {
                PathBuf::from(".")
            } else {
                p.to_path_buf()
            }
        })
        .into_iter()
        .collect();
    session = session.with_asset_search_roots(asset_roots);
    if let Some(root) = opts.export_root {
        session = session.with_export_root(root);
    }

    let bind = if opts.host.contains(':') && !opts.host.starts_with('[') {
        format!("[{}]:{}", opts.host, opts.port)
    } else {
        format!("{}:{}", opts.host, opts.port)
    };
    let srv_cfg = ServerConfig {
        allow_non_loopback: opts.allow_non_loopback,
    };
    let rt = match tokio::runtime::Runtime::new() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("failed to start tokio runtime: {e}");
            return ExitCode::from(1);
        }
    };
    rt.block_on(async move {
        match spawn_server_with_config(&bind, session, srv_cfg).await {
            Ok(srv) => {
                println!(
                    "actua-server listening on {} (health: http://{}/health, scene-graph: http://{}/api/scene-graph)",
                    srv.ws_url(),
                    srv.addr,
                    srv.addr
                );
                let _ = tokio::signal::ctrl_c().await;
                srv.shutdown();
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("failed to bind {bind}: {e}");
                ExitCode::from(1)
            }
        }
    })
}

fn cmd_mcp(args: &[String]) -> ExitCode {
    let mut roots: Vec<PathBuf> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua mcp [--root <dir>]...");
                return ExitCode::SUCCESS;
            }
            "--root" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --root requires a directory path");
                    return ExitCode::from(2);
                }
                roots.push(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            other => {
                eprintln!("error: unknown argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }
    if roots.is_empty() {
        if let Ok(env_roots) = env::var("ACTUA_MCP_ROOT") {
            for part in env_roots.split(':').filter(|s| !s.is_empty()) {
                roots.push(PathBuf::from(part));
            }
        }
    }
    if roots.is_empty() {
        if let Ok(cwd) = env::current_dir() {
            roots.push(cwd);
        }
    }

    let sandbox = match Sandbox::new(roots) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("mcp sandbox error: {e}");
            return ExitCode::from(1);
        }
    };
    if let Err(e) = run_stdio_server(sandbox) {
        eprintln!("mcp stdio error: {e}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}

fn cmd_bridge(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut uds_path: Option<PathBuf> = None;
    let mut tcp_addr: Option<String> = None;
    let mut clock_mode = ClockMode::Lockstep;
    let mut hz_override: Option<f64> = None;
    let mut depth_format = DepthWireFormat::Depth16;
    let mut record_log: Option<PathBuf> = None;
    let mut max_connections: Option<usize> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua bridge <file.actua> [--uds <sock>] [--tcp <host:port>] [--clock lockstep|paced] [--hz <rate>] [--depth-format Depth16|Depth32Float] [--cameras <list>] [--record-log <path>] [--max-connections <n>]");
                return ExitCode::SUCCESS;
            }
            "--uds" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --uds requires a socket path");
                    return ExitCode::from(2);
                }
                uds_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--tcp" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --tcp requires host:port");
                    return ExitCode::from(2);
                }
                tcp_addr = Some(args[i + 1].clone());
                i += 2;
            }
            "--clock" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --clock requires lockstep or paced");
                    return ExitCode::from(2);
                }
                match ClockMode::parse(&args[i + 1]) {
                    Some(m) => clock_mode = m,
                    None => {
                        eprintln!(
                            "error: invalid --clock '{}' (expected lockstep|paced)",
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--hz" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --hz requires a positive number");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<f64>() {
                    Ok(v) if v.is_finite() && v > 0.0 => hz_override = Some(v),
                    _ => {
                        eprintln!("error: invalid --hz '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--depth-format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --depth-format requires Depth16 or Depth32Float");
                    return ExitCode::from(2);
                }
                match DepthWireFormat::parse(&args[i + 1]) {
                    Some(f) => depth_format = f,
                    None => {
                        eprintln!("error: invalid --depth-format '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--cameras" => {
                // Accepted for CLI ergonomics; per-client camera selection is negotiated in ACTB HELLO.
                if i + 1 >= args.len() {
                    eprintln!("error: --cameras requires a comma-separated list");
                    return ExitCode::from(2);
                }
                i += 2;
            }
            "--record-log" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --record-log requires a file path");
                    return ExitCode::from(2);
                }
                record_log = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--max-connections" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --max-connections requires a positive integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<usize>() {
                    Ok(n) if n > 0 => max_connections = Some(n),
                    _ => {
                        eprintln!("error: invalid --max-connections '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: actua bridge <file.actua> [--uds <sock>] [--tcp <host:port>] [--clock lockstep|paced] [--hz <rate>]");
        return ExitCode::from(2);
    };

    let (src, scene) = match compile_from_file(Path::new(&file), None) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("bridge compile error: {e}");
            return ExitCode::from(1);
        }
    };

    let mut cfg = BridgeConfig::from_scene(src, scene);
    cfg.clock_mode = clock_mode;
    if let Some(hz) = hz_override {
        cfg.target_hz = hz;
    }
    cfg.depth_format = depth_format;
    cfg.record_log_path = record_log;
    cfg.max_connections = max_connections;
    let effective_hz = cfg.target_hz;

    let mut srv = if let Some(addr) = tcp_addr {
        match spawn_tcp_bridge(&addr, cfg) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("bridge TCP bind error: {e}");
                return ExitCode::from(1);
            }
        }
    } else if let Some(sock) = uds_path {
        match spawn_uds_bridge(sock, cfg) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("bridge UDS error: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        #[cfg(unix)]
        {
            let sock = env::temp_dir().join(format!("actua-bridge-{}.sock", std::process::id()));
            match spawn_uds_bridge(sock, cfg) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("bridge UDS bind error: {e}");
                    return ExitCode::from(1);
                }
            }
        }
        #[cfg(not(unix))]
        {
            match spawn_tcp_bridge("127.0.0.1:0", cfg) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("bridge TCP bind error: {e}");
                    return ExitCode::from(1);
                }
            }
        }
    };

    println!(
        "{}",
        json!({
            "status": "listening",
            "transport": srv.transport,
            "endpoint": srv.endpoint,
            "clock_mode": clock_mode.as_str(),
            "hz": effective_hz,
            "depth_format": depth_format.as_str(),
        })
    );

    let rt = match tokio::runtime::Runtime::new() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("failed to start runtime: {e}");
            srv.stop();
            return ExitCode::from(1);
        }
    };
    rt.block_on(async {
        let mut ticker = tokio::time::interval(std::time::Duration::from_millis(10));
        loop {
            tokio::select! {
                _ = tokio::signal::ctrl_c() => break,
                _ = ticker.tick() => {
                    if srv.is_finished() {
                        break;
                    }
                }
            }
        }
    });
    srv.stop();
    ExitCode::SUCCESS
}

fn cmd_rollout(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut vla_url: Option<String> = None;
    let mut steps: u64 = 120;
    let mut seed: Option<u64> = None;
    let mut chunk_size: usize = 16;
    let mut simulate_handoff = false;
    let mut takeover_trace_path: Option<PathBuf> = None;
    let mut blend_ms: f64 = 200.0;
    let mut record_log_path: Option<PathBuf> = None;
    let mut replay_log_path: Option<PathBuf> = None;
    let mut render_cam: Option<String> = None;
    let mut render_out: Option<PathBuf> = None;
    let mut format = OutputFormat::Json;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua rollout <file.actua> [--vla-url <http://...>] [--steps <n>] [--seed <n>] [--chunk-size <n>] [--simulate-handoff] [--takeover-trace <path>] [--blend-ms <ms>] [--record-log <path>] [--replay-log <path>] [--render-cam <name>] [--render-out <path>] [--format <json|text>]");
                return ExitCode::SUCCESS;
            }
            "--vla-url" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --vla-url requires an HTTP URL");
                    return ExitCode::from(2);
                }
                vla_url = Some(args[i + 1].clone());
                i += 2;
            }
            "--steps" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --steps requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(n) if n > 0 => steps = n,
                    _ => {
                        eprintln!("error: invalid --steps '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--seed" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --seed requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(s) => seed = Some(s),
                    _ => {
                        eprintln!("error: invalid --seed '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--chunk-size" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --chunk-size requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<usize>() {
                    Ok(c) if c > 0 => chunk_size = c,
                    _ => {
                        eprintln!("error: invalid --chunk-size '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--simulate-handoff" => {
                simulate_handoff = true;
                i += 1;
            }
            "--takeover-trace" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --takeover-trace requires a JSON output path");
                    return ExitCode::from(2);
                }
                takeover_trace_path = Some(PathBuf::from(&args[i + 1]));
                simulate_handoff = true;
                i += 2;
            }
            "--blend-ms" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --blend-ms requires a number in [100, 500]");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<f64>() {
                    Ok(v) if v.is_finite() && (100.0..=500.0).contains(&v) => blend_ms = v,
                    _ => {
                        eprintln!(
                            "error: invalid --blend-ms '{}' (must be in [100, 500])",
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--record-log" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --record-log requires a file path");
                    return ExitCode::from(2);
                }
                record_log_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--replay-log" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --replay-log requires a file path");
                    return ExitCode::from(2);
                }
                replay_log_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--render-cam" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --render-cam requires a camera name");
                    return ExitCode::from(2);
                }
                render_cam = Some(args[i + 1].clone());
                i += 2;
            }
            "--render-out" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --render-out requires a PNG path");
                    return ExitCode::from(2);
                }
                render_out = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires json or text");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: actua rollout <file.actua> [--vla-url <url>] [--steps <n>] [--record-log <path>] [--replay-log <path>]");
        return ExitCode::from(2);
    };

    let (src, scene) = match compile_from_file(Path::new(&file), seed) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("rollout compile error: {e}");
            return ExitCode::from(1);
        }
    };

    if let Some(ref replay_path) = replay_log_path {
        let log = match load_rollout_log(replay_path) {
            Ok(l) => l,
            Err(e) => {
                eprintln!(
                    "failed to load rollout log '{}': {e}",
                    replay_path.display()
                );
                return ExitCode::from(1);
            }
        };
        let out = match replay_rollout_detached(&src, &scene, &log, render_cam.as_deref()) {
            Ok(o) => o,
            Err(e) => {
                eprintln!("detached replay error: {e}");
                return ExitCode::from(1);
            }
        };
        if let (Some(ref frame), Some(ref out_path)) = (&out.rendered_frame, &render_out) {
            if let Some(parent) = out_path.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = fs::create_dir_all(parent);
                }
            }
            if let Err(e) = fs::write(out_path, frame.to_rgb_png()) {
                eprintln!("failed to write rendered PNG '{}': {e}", out_path.display());
                return ExitCode::from(1);
            }
        }
        if format == OutputFormat::Json {
            println!(
                "{}",
                serde_json::to_string_pretty(&json!({
                    "mode": "detached_replay",
                    "sim_step": out.final_sim_step,
                    "state_sha256": out.final_state_sha256,
                    "trajectory_sha256": out.trajectory_sha256,
                    "step_digests": out.step_digests,
                    "rendered_camera": out.rendered_frame.as_ref().map(|f| f.camera_name.as_str()),
                }))
                .unwrap()
            );
        } else {
            println!(
                "DETACHED REPLAY OK: steps={} trajectory_sha256={}",
                out.step_digests.len(),
                out.trajectory_sha256
            );
        }
        return ExitCode::SUCCESS;
    }

    if let Some(ref trace_out) = takeover_trace_path {
        return run_takeover_trace_rollout(&scene, trace_out, blend_ms, format);
    }

    let eff_seed = seed.unwrap_or(scene.world.seed);
    let log = match record_rollout(
        &src,
        &scene,
        vla_url.as_deref(),
        steps,
        eff_seed,
        chunk_size,
        simulate_handoff,
    ) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("rollout record error: {e}");
            return ExitCode::from(1);
        }
    };
    if let Some(ref rec_path) = record_log_path {
        if let Err(e) = save_rollout_log(&log, rec_path) {
            eprintln!("failed to save rollout log '{}': {e}", rec_path.display());
            return ExitCode::from(1);
        }
    }
    let final_sha = log
        .step_digests
        .last()
        .map(|d| d.state_sha256.clone())
        .unwrap_or_default();
    let final_step = log.step_digests.last().map(|d| d.sim_step).unwrap_or(0);
    if format == OutputFormat::Json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "mode": "record",
                "sim_step": final_step,
                "state_sha256": final_sha,
                "trajectory_sha256": log.trajectory_sha256,
                "vla_calls": log.vla_calls,
                "reset_action_chunk_events": log.reset_action_chunk_events,
                "step_digests": log.step_digests,
            }))
            .unwrap()
        );
    } else {
        println!(
            "RECORD OK: steps={} vla_calls={} trajectory_sha256={}",
            log.step_digests.len(),
            log.vla_calls,
            log.trajectory_sha256
        );
    }
    ExitCode::SUCCESS
}

fn cmd_depth_fixture(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut depth_format = DepthWireFormat::Depth32Float;
    let mut depth_scale_m: f64 = 0.001;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua depth-fixture <file.actua> --out <fixture.json> [--depth-format Depth16|Depth32Float] [--depth-scale-m <0.001>]");
                return ExitCode::SUCCESS;
            }
            "--out" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --out requires a JSON output path");
                    return ExitCode::from(2);
                }
                out_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--depth-format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --depth-format requires Depth16 or Depth32Float");
                    return ExitCode::from(2);
                }
                match DepthWireFormat::parse(&args[i + 1]) {
                    Some(f) => depth_format = f,
                    None => {
                        eprintln!("error: invalid --depth-format '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--depth-scale-m" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --depth-scale-m requires a positive float");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<f64>() {
                    Ok(v) if v.is_finite() && v > 0.0 => depth_scale_m = v,
                    _ => {
                        eprintln!("error: invalid --depth-scale-m '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let (Some(file), Some(out_path)) = (file, out_path) else {
        eprintln!("usage: actua depth-fixture <file.actua> --out <fixture.json> [--depth-format Depth16|Depth32Float] [--depth-scale-m 0.001]");
        return ExitCode::from(2);
    };

    let (_, scene) = match compile_from_file(Path::new(&file), None) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("depth-fixture compile error: {e}");
            return ExitCode::from(1);
        }
    };
    let kernel = match MuJoCoKernel::from_scene(&scene) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("depth-fixture kernel error: {e}");
            return ExitCode::from(1);
        }
    };

    let snap = kernel.render_snapshot();
    let mut colliders: Vec<Value> = Vec::new();
    let mut mesh_body_ids: std::collections::HashSet<u32> = std::collections::HashSet::new();

    for g in &snap.geoms {
        match g.primitive {
            RenderGeomPrimitive::Plane { half_size } => {
                let mut obj = json!({
                    "name": g.name,
                    "type": "plane",
                    "pos": g.pos,
                    "quat_wxyz": g.quat,
                    "normal": [0.0, 0.0, 1.0],
                });
                if half_size[0] > 0.0 && half_size[1] > 0.0 {
                    if let Some(m) = obj.as_object_mut() {
                        m.insert("half_extents".into(), json!([half_size[0], half_size[1]]));
                    }
                }
                colliders.push(obj);
            }
            RenderGeomPrimitive::Box { half_extents } => {
                colliders.push(json!({
                    "name": g.name,
                    "type": "box",
                    "pos": g.pos,
                    "quat_wxyz": g.quat,
                    "half_extents": half_extents,
                }));
            }
            RenderGeomPrimitive::Sphere { radius } => {
                colliders.push(json!({
                    "name": g.name,
                    "type": "sphere",
                    "pos": g.pos,
                    "quat_wxyz": g.quat,
                    "radius": radius,
                }));
            }
            RenderGeomPrimitive::Cylinder {
                radius,
                half_height,
            } => {
                colliders.push(json!({
                    "name": g.name,
                    "type": "cylinder",
                    "pos": g.pos,
                    "quat_wxyz": g.quat,
                    "radius": radius,
                    "half_height": half_height,
                }));
            }
            RenderGeomPrimitive::Capsule {
                radius,
                half_length,
            } => {
                colliders.push(json!({
                    "name": g.name,
                    "type": "capsule",
                    "pos": g.pos,
                    "quat_wxyz": g.quat,
                    "radius": radius,
                    "half_height": half_length,
                }));
            }
            RenderGeomPrimitive::Ellipsoid { .. } | RenderGeomPrimitive::Mesh { .. } => {
                mesh_body_ids.insert(g.body_id);
            }
        }
    }

    let mut renderer = RgbdRenderer::new();
    let mut cameras_json: Vec<Value> = Vec::new();
    for ext in &snap.cameras {
        let mut cam = RgbdCamera::from_extrinsics(ext);
        cam.render_seg = true;
        let frame = renderer.render_rgbd(&snap, &cam);
        let seg = frame.seg_id.as_deref().unwrap_or(&[]);

        let depth_b64 = match depth_format {
            DepthWireFormat::Depth32Float => {
                let mut raw = Vec::with_capacity(frame.depth_f32.len() * 4);
                for (idx, &d) in frame.depth_f32.iter().enumerate() {
                    let is_mesh = seg.get(idx).is_some_and(|sid| mesh_body_ids.contains(sid));
                    let val = if is_mesh { 0.0f32 } else { d };
                    raw.extend_from_slice(&val.to_le_bytes());
                }
                encode_base64(&raw)
            }
            DepthWireFormat::Depth16 => {
                let mut raw = Vec::with_capacity(frame.depth_f32.len() * 2);
                for (idx, &d) in frame.depth_f32.iter().enumerate() {
                    let is_mesh = seg.get(idx).is_some_and(|sid| mesh_body_ids.contains(sid));
                    let u16_v: u16 = if is_mesh || d <= 0.0 || !d.is_finite() {
                        0
                    } else {
                        let units = (d as f64 / depth_scale_m).round();
                        if units < 1.0 {
                            1
                        } else if units >= 65535.0 {
                            65534
                        } else {
                            units as u16
                        }
                    };
                    raw.extend_from_slice(&u16_v.to_le_bytes());
                }
                encode_base64(&raw)
            }
        };

        cameras_json.push(json!({
            "name": frame.camera_name,
            "intrinsics": {
                "width": frame.intrinsics.width,
                "height": frame.intrinsics.height,
                "fx": frame.intrinsics.fx,
                "fy": frame.intrinsics.fy,
                "cx": frame.intrinsics.cx,
                "cy": frame.intrinsics.cy,
                "pixel_center_offset": frame.intrinsics.pixel_center_offset,
            },
            "extrinsics": {
                "pos": ext.pos,
                "quat_wxyz": ext.quat,
                "convention": frame.convention.as_str(),
            },
            "near": ext.near,
            "far": ext.far,
            "depth_format": depth_format.as_str(),
            "depth_scale_m": depth_scale_m,
            "depth_b64": depth_b64,
        }));
    }

    let fixture = json!({
        "scene": file,
        "backend": renderer.backend().as_str(),
        "colliders": colliders,
        "cameras": cameras_json,
    });
    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = fs::create_dir_all(parent);
        }
    }
    if let Err(e) = fs::write(&out_path, serde_json::to_string_pretty(&fixture).unwrap()) {
        eprintln!("failed to write fixture '{}': {e}", out_path.display());
        return ExitCode::from(1);
    }
    println!(
        "{}",
        json!({
            "ok": true,
            "out": out_path.display().to_string(),
            "backend": renderer.backend().as_str(),
            "colliders": colliders.len(),
            "cameras": cameras_json.len(),
        })
    );
    ExitCode::SUCCESS
}

struct TempDirGuard(PathBuf);

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run_offline_bundle_replay(
    mode: &str,
    bundle_path: &Path,
    seed_override: Option<u64>,
    det_runs: usize,
    format: OutputFormat,
    render_dir: Option<PathBuf>,
) -> ExitCode {
    let mut bundle = match ActuaBundle::load_from_path(bundle_path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("{mode} bundle load error: {e}");
            return ExitCode::from(1);
        }
    };
    if let Some(s) = seed_override {
        bundle.seed = s;
    }

    // Materialize inlined vfs_assets into an isolated RAII temp directory so replay is 100% offline.
    let tmp_dir = env::temp_dir().join(format!(
        "actua_bundle_replay_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    ));
    if let Err(e) = fs::create_dir_all(&tmp_dir) {
        eprintln!("{mode} temp dir error: {e}");
        return ExitCode::from(1);
    }
    let _guard = TempDirGuard(tmp_dir.clone());
    if let Err(e) = bundle.materialize_vfs_assets(&tmp_dir) {
        eprintln!("{mode} bundle vfs materialize error: {e}");
        return ExitCode::from(1);
    }

    let canon_tmp = fs::canonicalize(&tmp_dir).unwrap_or_else(|_| tmp_dir.clone());
    let opts = CompileOptions {
        seed_override: Some(bundle.seed),
        base_dir: Some(tmp_dir.clone()),
        cache_dir: Some(tmp_dir.join(".actua-cache")),
        sandbox_roots: vec![canon_tmp],
        load_meshes: true,
        ..Default::default()
    };
    let scene = match compile_dsl(&bundle.dsl_source, &opts) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{mode} bundle compile error: {e}");
            return ExitCode::from(1);
        }
    };

    let mut kernel = match MuJoCoKernel::from_scene(&scene) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("{mode} bundle kernel error: {e}");
            return ExitCode::from(1);
        }
    };
    let report = match replay_and_verify_bundle(&bundle, &scene, &mut kernel) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{mode} bundle replay error: {e}");
            return ExitCode::from(1);
        }
    };
    if !report.bit_exact || !report.state_exact || !report.trajectory_exact {
        eprintln!(
            "{mode} bundle verification FAILED: bit_exact={} state_exact={} trajectory_exact={} max_linf_err={:.3e} max_body_pos_err={:.3e}",
            report.bit_exact,
            report.state_exact,
            report.trajectory_exact,
            report.max_linf_error,
            report.max_body_pos_error_m,
        );
        return ExitCode::from(1);
    }

    for run in 1..det_runs {
        let mut k_run = match MuJoCoKernel::from_scene(&scene) {
            Ok(k) => k,
            Err(e) => {
                eprintln!("{mode} bundle kernel run {run} error: {e}");
                return ExitCode::from(1);
            }
        };
        let r2 = match replay_and_verify_bundle(&bundle, &scene, &mut k_run) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("{mode} bundle replay run {run} error: {e}");
                return ExitCode::from(1);
            }
        };
        if r2.replayed_state_sha256 != report.replayed_state_sha256
            || r2.replayed_trajectory_sha256 != report.replayed_trajectory_sha256
        {
            eprintln!("{mode} bundle determinism failure at run {run}");
            return ExitCode::from(1);
        }
    }

    if let Some(dir) = render_dir {
        let _ = fs::create_dir_all(&dir);
        let snapshot = kernel.render_snapshot();
        let contacts = kernel.contacts();
        let sheet = render_four_view_sheet_from_snapshot(
            &snapshot,
            &contacts,
            DEFAULT_FOUR_VIEW_QUAD_WIDTH,
            DEFAULT_FOUR_VIEW_QUAD_HEIGHT,
            &FourViewOptions::default(),
        );
        let _ = fs::write(dir.join("4view.png"), sheet.to_png());
    }

    let sim_time_s = report.sim_time_s;
    if format == OutputFormat::Json {
        let payload = json!({
            "mode": mode,
            "bundle_format_version": bundle.format_version,
            "scene_name": bundle.scene_name,
            "branch": bundle.branch,
            "provenance": report.provenance,
            "seed": bundle.seed,
            "steps": report.steps,
            "sim_time_s": sim_time_s,
            "state_sha256": report.replayed_state_sha256,
            "expected_state_sha256": report.recorded_state_sha256,
            "trajectory_sha256": report.replayed_trajectory_sha256,
            "expected_trajectory_sha256": report.recorded_trajectory_sha256,
            "step_digests": report.step_digests,
            "bit_exact": report.bit_exact,
            "max_linf_error": report.max_linf_error,
            "max_body_pos_error_m": report.max_body_pos_error_m,
            "max_qpos_error": report.max_qpos_error,
            "max_ee_pos_error_m": report.max_ee_pos_error_m,
            "human_intervention_steps": report.human_intervention_steps,
            "interventions_replayed": bundle.intervention_log.len(),
        });
        println!("{}", serde_json::to_string_pretty(&payload).unwrap());
    } else {
        println!(
            "actua {mode} BUNDLE OK: scene={}, steps={}, bit_exact={}, max_linf_error={:.1e}, state_sha256={}, trajectory_sha256={}",
            bundle.scene_name,
            report.steps,
            report.bit_exact,
            report.max_linf_error,
            &report.replayed_state_sha256[..16.min(report.replayed_state_sha256.len())],
            &report.replayed_trajectory_sha256[..16.min(report.replayed_trajectory_sha256.len())],
        );
    }
    ExitCode::SUCCESS
}

fn cmd_export(args: &[String]) -> ExitCode {
    let mut scene_file: Option<String> = None;
    let mut bundle_file: Option<String> = None;
    let mut rollout_file: Option<String> = None;
    let mut log_file: Option<String> = None;
    let mut seed_override: Option<u64> = None;
    let mut steps_override: Option<u64> = None;
    let mut duration_s: Option<f64> = None;
    let mut format_str = "actuabundle".to_string();
    let mut out_path: Option<PathBuf> = None;
    let mut adversarial_demo = false;
    let mut simulate_handoff = false;
    let mut include_cameras = false;
    let mut out_fmt = OutputFormat::Json;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!(
                    "usage: actua export [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--rollout <rollout.json>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration-s <sec>] [--adversarial-demo] [--simulate-handoff] [--include-cameras] --format <actuabundle|lerobot|rlds> (--out <path> | --output <path>) [--format-output <json|text>]"
                );
                return ExitCode::SUCCESS;
            }
            "--scene" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --scene requires a path");
                    return ExitCode::from(2);
                }
                scene_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--bundle" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --bundle requires a path");
                    return ExitCode::from(2);
                }
                bundle_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--rollout" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --rollout requires a rollout log JSON path");
                    return ExitCode::from(2);
                }
                rollout_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--log" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --log requires a path");
                    return ExitCode::from(2);
                }
                log_file = Some(args[i + 1].clone());
                i += 2;
            }
            "--seed" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --seed requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(v) => seed_override = Some(v),
                    Err(_) => {
                        eprintln!("error: invalid --seed '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--steps" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --steps requires a positive integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(v) if v >= 1 => steps_override = Some(v),
                    _ => {
                        eprintln!("error: invalid --steps '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--duration" | "--duration-s" => {
                if i + 1 >= args.len() {
                    eprintln!("error: {} requires a positive number", args[i]);
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<f64>() {
                    Ok(v) if v.is_finite() && v > 0.0 => duration_s = Some(v),
                    _ => {
                        eprintln!("error: invalid {} '{}'", args[i], args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires 'actuabundle', 'lerobot', or 'rlds'");
                    return ExitCode::from(2);
                }
                format_str = args[i + 1].to_ascii_lowercase();
                i += 2;
            }
            "--out" | "--output" => {
                if i + 1 >= args.len() {
                    eprintln!("error: {} requires a file or directory path", args[i]);
                    return ExitCode::from(2);
                }
                out_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--adversarial-demo" => {
                adversarial_demo = true;
                i += 1;
            }
            "--simulate-handoff" => {
                simulate_handoff = true;
                i += 1;
            }
            "--include-cameras" => {
                include_cameras = true;
                i += 1;
            }
            "--format-output" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format-output requires 'json' or 'text'");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => out_fmt = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--text" => {
                out_fmt = OutputFormat::Text;
                i += 1;
            }
            a if !a.starts_with('-') && scene_file.is_none() && bundle_file.is_none() => {
                if a.ends_with(".actuabundle") {
                    bundle_file = Some(a.to_string());
                } else {
                    scene_file = Some(a.to_string());
                }
                i += 1;
            }
            other => {
                eprintln!("error: unknown or unexpected argument '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(out_path) = out_path else {
        eprintln!(
            "usage: actua export [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] --format <actuabundle|lerobot|rlds> --out <path>"
        );
        return ExitCode::from(2);
    };
    if scene_file.is_none() && bundle_file.is_none() {
        eprintln!(
            "error: export requires a scene (<file.actua> / --scene) or --bundle <file.actuabundle>"
        );
        return ExitCode::from(2);
    }
    if !matches!(format_str.as_str(), "actuabundle" | "lerobot" | "rlds") {
        eprintln!(
            "error: unsupported export format '{format_str}' (supported: 'actuabundle', 'lerobot', 'rlds')"
        );
        return ExitCode::from(2);
    }

    let mut interventions: Vec<InterventionEvent> = Vec::new();
    let mut bundle_steps_opt: Option<u64> = None;
    let mut bundle_control_period_opt: Option<u64> = None;
    let mut temp_guard: Option<TempDirGuard> = None;

    let (src, scene, scene_name, asset_roots) = if let Some(ref bpath) = bundle_file {
        let bundle = match ActuaBundle::load_from_path(Path::new(bpath)) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("export bundle load error: {e}");
                return ExitCode::from(1);
            }
        };
        let tmp_dir = env::temp_dir().join(format!(
            "actua_export_bundle_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));
        if let Err(e) = fs::create_dir_all(&tmp_dir) {
            eprintln!("export temp dir error: {e}");
            return ExitCode::from(1);
        }
        if let Err(e) = bundle.materialize_vfs_assets(&tmp_dir) {
            eprintln!("export bundle vfs error: {e}");
            return ExitCode::from(1);
        }
        let canon_tmp = fs::canonicalize(&tmp_dir).unwrap_or_else(|_| tmp_dir.clone());
        let opts = CompileOptions {
            seed_override: Some(seed_override.unwrap_or(bundle.seed)),
            base_dir: Some(tmp_dir.clone()),
            cache_dir: Some(tmp_dir.join(".actua-cache")),
            sandbox_roots: vec![canon_tmp],
            load_meshes: true,
            ..Default::default()
        };
        let compiled = match compile_dsl(&bundle.dsl_source, &opts) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("export bundle compile error: {e}");
                return ExitCode::from(1);
            }
        };
        interventions.extend(bundle.intervention_log);
        bundle_steps_opt = Some(bundle.steps);
        bundle_control_period_opt = Some(bundle.control_period_steps);
        let roots = vec![tmp_dir.clone()];
        temp_guard = Some(TempDirGuard(tmp_dir));
        (bundle.dsl_source, compiled, bundle.scene_name, roots)
    } else {
        let scene_path = scene_file.as_deref().unwrap_or("");
        let (src, scene) = match compile_from_file(Path::new(scene_path), seed_override) {
            Ok(x) => x,
            Err(e) => {
                eprintln!("export compile error: {e}");
                return ExitCode::from(1);
            }
        };
        let roots: Vec<PathBuf> = Path::new(scene_path)
            .parent()
            .map(|p| {
                if p.as_os_str().is_empty() {
                    PathBuf::from(".")
                } else {
                    p.to_path_buf()
                }
            })
            .into_iter()
            .collect();
        let sname = Path::new(scene_path)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("actua_scene")
            .to_string();
        (src, scene, sname, roots)
    };
    let _keep_tmp = temp_guard;

    let mut kernel = match MuJoCoKernel::from_scene(&scene) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("export kernel error: {e}");
            return ExitCode::from(1);
        }
    };
    let steps = if let Some(s) = steps_override {
        s
    } else if let Some(dur) = duration_s {
        (dur / kernel.dt()).round().max(1.0) as u64
    } else if let Some(bs) = bundle_steps_opt {
        bs.max(1)
    } else {
        200
    };

    if let Some(ref lpath) = log_file {
        let raw = match fs::read_to_string(lpath) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("export log read error: {e}");
                return ExitCode::from(1);
            }
        };
        match serde_json::from_str::<Vec<InterventionEvent>>(&raw) {
            Ok(evs) => interventions.extend(evs),
            Err(e) => {
                eprintln!("export log parse error: {e}");
                return ExitCode::from(1);
            }
        }
    }
    if adversarial_demo {
        let target_entity = scene
            .entities
            .iter()
            .find(|e| e.name == "cup")
            .or_else(|| {
                scene
                    .entities
                    .iter()
                    .find(|e| !e.is_static && e.robot.is_none())
            })
            .map(|e| e.name.clone());
        if let Some(ent) = target_entity {
            let base_pos = kernel
                .body_state(&ent)
                .map(|b| b.pos)
                .unwrap_or([0.14, -0.04, 0.80]);
            let drag_step = (steps / 4).max(1);
            interventions.push(InterventionEvent {
                event_id: 1,
                step: drag_step,
                actor: ActorKind::HumanViewport,
                kind: InterventionKind::DragForce,
                entity: Some(ent),
                payload: InterventionPayload::DragForce {
                    target_pos: [base_pos[0] + 0.06, base_pos[1] + 0.04, base_pos[2] + 0.02],
                    kp: DEFAULT_SPRING_KP,
                    kd: DEFAULT_SPRING_KD,
                    max_force_n: DEFAULT_SPRING_MAX_FORCE_N.min(18.0),
                    duration_steps: 40,
                },
            });
        }
    }

    if format_str == "actuabundle" {
        let vfs_assets = match collect_dsl_vfs_assets(&src, &asset_roots) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("export vfs asset error: {e}");
                return ExitCode::from(1);
            }
        };
        let bundle = match record_actuabundle(
            scene_name,
            "main".to_string(),
            src,
            &scene,
            vfs_assets,
            scene.world.seed,
            steps,
            &interventions,
            &mut kernel,
            None,
        ) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("export record error: {e}");
                return ExitCode::from(1);
            }
        };
        let bytes = match bundle.save_to_path(&out_path) {
            Ok(n) => n,
            Err(e) => {
                eprintln!("export write error: {e}");
                return ExitCode::from(1);
            }
        };

        if out_fmt == OutputFormat::Json {
            println!(
                "{}",
                serde_json::to_string_pretty(&json!({
                    "ok": true,
                    "format": "actuabundle",
                    "format_version": bundle.format_version,
                    "out": out_path.display().to_string(),
                    "bytes": bytes,
                    "steps": bundle.steps,
                    "seed": bundle.seed,
                    "interventions": bundle.intervention_log.len(),
                    "vfs_assets": bundle.vfs_assets.len(),
                    "state_sha256": bundle.state_sha256,
                    "trajectory_sha256": bundle.trajectory_sha256,
                    "step_digests": bundle.step_records,
                }))
                .unwrap()
            );
        } else {
            println!(
                "actua export OK: {} ({} bytes, steps={}, trajectory_sha256={})",
                out_path.display(),
                bytes,
                bundle.steps,
                &bundle.trajectory_sha256[..16.min(bundle.trajectory_sha256.len())]
            );
        }
        return ExitCode::SUCCESS;
    }

    let episode = if let Some(ref rpath) = rollout_file {
        let log = match load_rollout_log(Path::new(rpath)) {
            Ok(l) => l,
            Err(e) => {
                eprintln!("export rollout read error: {e}");
                return ExitCode::from(1);
            }
        };
        match build_episode_from_rollout(&scene_name, &scene, &log, include_cameras) {
            Ok(ep) => ep,
            Err(e) => {
                eprintln!("export rollout replay error: {e}");
                return ExitCode::from(1);
            }
        }
    } else if simulate_handoff {
        let control_steps = (steps / 10).max(80);
        let log = match record_rollout(
            &src,
            &scene,
            None,
            control_steps,
            seed_override.unwrap_or(scene.world.seed),
            16,
            true,
        ) {
            Ok(l) => l,
            Err(e) => {
                eprintln!("export simulate-handoff error: {e}");
                return ExitCode::from(1);
            }
        };
        match build_episode_from_rollout(&scene_name, &scene, &log, include_cameras) {
            Ok(ep) => ep,
            Err(e) => {
                eprintln!("export simulate-handoff replay error: {e}");
                return ExitCode::from(1);
            }
        }
    } else {
        let dt_s = kernel.dt();
        let period = bundle_control_period_opt.unwrap_or_else(|| {
            scene
                .world
                .control_rate_hz
                .map(|hz| ((1.0 / hz.max(1.0)) / dt_s).round().max(1.0) as u64)
                .unwrap_or(10)
                .max(1)
        });
        let mut renderer = include_cameras.then(RgbdRenderer::new);
        let mut render_cb = |k: &dyn SimKernel, _frame_idx: u64| {
            let mut out = std::collections::BTreeMap::new();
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
        match record_dataset_episode(
            &scene_name,
            format!("actua task: {scene_name}"),
            &scene,
            scene.world.seed,
            steps,
            period,
            &interventions,
            &mut kernel,
            cb_opt,
        ) {
            Ok(ep) => ep,
            Err(e) => {
                eprintln!("export dataset record error: {e}");
                return ExitCode::from(1);
            }
        }
    };

    let rep = match format_str.as_str() {
        "lerobot" => export_lerobot_v2(&out_path, &episode, include_cameras),
        "rlds" => export_rlds(&out_path, &episode, include_cameras),
        _ => unreachable!(),
    };
    let rep = match rep {
        Ok(r) => r,
        Err(e) => {
            eprintln!("export {format_str} error: {e}");
            return ExitCode::from(1);
        }
    };

    if out_fmt == OutputFormat::Json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "ok": true,
                "format": rep.format,
                "output_dir": rep.output_dir,
                "episode_steps": rep.episode_steps,
                "human_intervention_steps": rep.human_intervention_steps,
                "files_written": rep.files_written,
                "total_bytes": rep.total_bytes,
                "cameras_included": rep.cameras_included,
                "sha256": rep.sha256,
            }))
            .unwrap()
        );
    } else {
        println!(
            "actua export {} OK: {} (steps={}, human_steps={}, files={}, sha256={})",
            rep.format,
            rep.output_dir,
            rep.episode_steps,
            rep.human_intervention_steps,
            rep.files_written,
            &rep.sha256[..16.min(rep.sha256.len())]
        );
    }
    ExitCode::SUCCESS
}

fn build_episode_from_rollout(
    scene_name: &str,
    scene: &SceneSpec,
    log: &actua_bridge::RolloutLog,
    include_cameras: bool,
) -> Result<DatasetEpisode, String> {
    let mut kernel = MuJoCoKernel::from_scene(scene).map_err(|e| e.to_string())?;
    let act_map = actua_bridge::RobotActuatorMap::from_scene_and_kernel(scene, &kernel)
        .with_mujoco_fast_indices(&kernel);
    let dt_s = kernel.dt();
    let period = log.control_period_steps.max(1);
    let fps = (1.0 / (dt_s * period as f64)).max(1.0);

    let (robot_type, arm_joints, ee_site) =
        if let Some(r_ent) = scene.entities.iter().find(|e| e.robot.is_some()) {
            let rspec = r_ent.robot.as_ref().unwrap();
            let joints: Vec<String> = rspec
                .joint_groups
                .get("arm")
                .cloned()
                .unwrap_or_default()
                .into_iter()
                .map(|j| format!("{}.{j}", r_ent.name))
                .collect();
            let site = Some(format!(
                "{}.{}",
                r_ent.name,
                rspec.ee_site.as_deref().unwrap_or("ee")
            ));
            (r_ent.name.clone(), joints, site)
        } else {
            ("actua_arm6".to_string(), Vec::new(), None)
        };

    let mut cameras: Vec<DatasetCameraSpec> = scene
        .entities
        .iter()
        .filter_map(|e| {
            e.camera.as_ref().map(|c| DatasetCameraSpec {
                name: e.name.clone(),
                width: c.res[0].max(1),
                height: c.res[1].max(1),
            })
        })
        .collect();
    if cameras.is_empty() {
        cameras.push(DatasetCameraSpec {
            name: "cam_wrist".to_string(),
            width: 224,
            height: 224,
        });
    }

    let mut renderer = include_cameras.then(RgbdRenderer::new);
    let total = log.events.len();
    let mut steps_out = Vec::with_capacity(total);

    for (idx, ev) in log.events.iter().enumerate() {
        act_map.apply_controls_direct(&mut kernel, &ev.q_target, ev.gripper_target);
        if let (Some(ref ent), Some(force)) = (&ev.human_drag_entity, ev.human_drag_force) {
            if let Some(bh) = kernel.resolve_body(ent) {
                let _ = kernel.apply_perturbation(&Perturbation::ApplyWrench {
                    body: bh,
                    force,
                    torque: [0.0; 3],
                });
            }
        }
        kernel.step_n(period).map_err(|e| e.to_string())?;
        if let Some(ref ent) = ev.human_drag_entity {
            if let Some(bh) = kernel.resolve_body(ent) {
                let _ = kernel.apply_perturbation(&Perturbation::ClearWrench { body: bh });
            }
        }

        let jstates = kernel.joint_states();
        let mut obs_state = Vec::with_capacity(arm_joints.len() * 2);
        let mut qvel = Vec::with_capacity(arm_joints.len());
        for jn in &arm_joints {
            if let Some(js) = jstates.iter().find(|j| &j.name == jn) {
                obs_state.push(if js.qpos.is_finite() { js.qpos } else { 0.0 });
                qvel.push(if js.qvel.is_finite() { js.qvel } else { 0.0 });
            } else {
                obs_state.push(0.0);
                qvel.push(0.0);
            }
        }
        obs_state.extend(qvel);
        if obs_state.is_empty() {
            obs_state = kernel.qpos();
        }
        let (ee_pos, ee_quat) = ee_site
            .as_deref()
            .and_then(|s| kernel.site_state(s))
            .map(|st| (st.pos, st.quat))
            .unwrap_or(([0.0; 3], [1.0, 0.0, 0.0, 0.0]));

        let mut action = ev.q_target.clone();
        action.push(ev.gripper_target);

        let mut camera_pngs = std::collections::BTreeMap::new();
        if let Some(ref mut r) = renderer {
            let snap = kernel.render_snapshot();
            for ext in &snap.cameras {
                let mut cam = RgbdCamera::from_extrinsics(ext);
                cam.render_seg = false;
                let frame = r.render_rgbd(&snap, &cam);
                camera_pngs.insert(ext.name.clone(), frame.to_rgb_png());
            }
        }

        let is_human = ev.is_human_intervention || is_human_intervention_state(&ev.control_state);
        let is_last = idx + 1 == total;
        steps_out.push(DatasetStep {
            frame_index: idx as u64,
            sim_step: ev.sim_step_before + period,
            timestamp_s: ((idx as f64) / fps * 1_000_000.0).round() / 1_000_000.0,
            observation_state: obs_state,
            ee_pos,
            ee_quat_wxyz: ee_quat,
            action,
            reward: if is_last { 1.0 } else { 0.0 },
            discount: if is_last { 0.0 } else { 1.0 },
            is_first: idx == 0,
            is_last,
            is_terminal: is_last,
            is_human_intervention: is_human,
            control_state: ev.control_state.clone(),
            camera_pngs,
        });
    }

    Ok(DatasetEpisode {
        dataset_name: scene_name.to_string(),
        robot_type,
        task_description: format!("actua embodied demonstration: {scene_name}"),
        fps,
        seed: log.seed,
        provenance: kernel.provenance(),
        cameras,
        steps: steps_out,
    })
}

fn run_takeover_trace_rollout(
    scene: &SceneSpec,
    trace_out: &Path,
    blend_duration_ms: f64,
    format: OutputFormat,
) -> ExitCode {
    let mut kernel = match MuJoCoKernel::from_scene(scene) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("takeover trace kernel error: {e}");
            return ExitCode::from(1);
        }
    };

    let dt_s = kernel.dt();
    let control_period_steps: u64 = scene
        .world
        .control_rate_hz
        .map(|hz| ((1.0 / hz.max(1.0)) / dt_s).round().max(1.0) as u64)
        .unwrap_or(10)
        .max(1);
    let blend_steps = ((blend_duration_ms / 1000.0) / dt_s).round().max(1.0) as u64;

    // Identify robot arm joints & EE site from scene.
    let (robot_name, arm_joints, ee_site) =
        if let Some(r_ent) = scene.entities.iter().find(|e| e.robot.is_some()) {
            let rspec = r_ent.robot.as_ref().unwrap();
            let joints: Vec<String> = rspec
                .joint_groups
                .get("arm")
                .cloned()
                .unwrap_or_default()
                .into_iter()
                .map(|j| format!("{}.{j}", r_ent.name))
                .collect();
            let site = format!(
                "{}.{}",
                r_ent.name,
                rspec.ee_site.as_deref().unwrap_or("ee")
            );
            (r_ent.name.clone(), joints, site)
        } else {
            eprintln!("takeover trace requires a scene with a robot entity");
            return ExitCode::from(1);
        };
    let live_actuators = kernel.actuator_states();
    let arm_actuators: Vec<String> = arm_joints
        .iter()
        .map(|j| {
            live_actuators
                .iter()
                .find(|a| a.joint == *j || a.name == format!("{j}_act"))
                .map(|a| a.name.clone())
                .unwrap_or_else(|| format!("{j}_act"))
        })
        .collect();
    let dof = arm_joints.len();
    if dof == 0 {
        eprintln!("robot '{robot_name}' has no arm joints");
        return ExitCode::from(1);
    }

    let read_arm_qpos_qvel = |k: &MuJoCoKernel| -> (Vec<f64>, Vec<f64>) {
        let jstates = k.joint_states();
        let mut qpos = Vec::with_capacity(dof);
        let mut qvel = Vec::with_capacity(dof);
        for jname in &arm_joints {
            if let Some(js) = jstates.iter().find(|j| &j.name == jname) {
                qpos.push(js.qpos);
                qvel.push(js.qvel);
            } else {
                qpos.push(0.0);
                qvel.push(0.0);
            }
        }
        (qpos, qvel)
    };

    // Settle the arm cleanly at its home equilibrium before recording sim_step=0
    // so initial gravity droop does not inject an artificial startup transient.
    let (q_init, _) = read_arm_qpos_qvel(&kernel);
    for (act, &val) in arm_actuators.iter().zip(q_init.iter()) {
        if let Some(ah) = kernel.resolve_actuator(act) {
            let _ = kernel.apply_perturbation(&Perturbation::SetControl {
                actuator: ah,
                value: val,
            });
        }
    }
    let _ = kernel.step_n(150);

    let (q_home, mut prev_qvel) = read_arm_qpos_qvel(&kernel);
    let mut q_cmd_cur = q_home.clone();

    let takeover_start: u64 = 200;
    let handoff_start: u64 = 400;
    let resume_start: u64 = handoff_start + blend_steps;
    let total_steps: u64 = resume_start + 200;

    let pre_chunk_id = "chunk_pre_001";
    let post_chunk_id = "chunk_post_002";

    let mut ee_takeover_start_pos = [0.0; 3];
    let mut ee_takeover_start_quat = [1.0, 0.0, 0.0, 0.0];
    let mut q_handoff_anchor = q_home.clone();
    let mut ctrl_events: Vec<Value> = Vec::new();
    let mut step_records: Vec<Value> = Vec::with_capacity(total_steps as usize);

    for s in 0..total_steps {
        let t_s = (s as f64) * dt_s;
        let is_control_tick = (s % control_period_steps) == 0;

        let (
            state_str,
            actor_str,
            applied_chunk_id,
            policy_obs_delivered,
            policy_cmd_discarded,
            q_des,
        ) = if s < takeover_start {
            let target: Vec<f64> = (0..dof)
                .map(|j| {
                    let amp = 0.06;
                    q_home[j] + amp * (1.0 * t_s + 0.25 * (j as f64)).sin()
                        - amp * (0.25 * (j as f64)).sin()
                })
                .collect();
            (
                "POLICY_AUTONOMOUS",
                "policy:vla",
                Some(pre_chunk_id),
                is_control_tick,
                false,
                target,
            )
        } else if s < handoff_start {
            if s == takeover_start {
                let (cur_q, _) = read_arm_qpos_qvel(&kernel);
                if let Some(ee) = kernel.site_state(&ee_site) {
                    ee_takeover_start_pos = ee.pos;
                    ee_takeover_start_quat = ee.quat;
                }
                ctrl_events.push(json!({
                    "sim_step": s,
                    "event_kind": "CONTROL_STATE_CHANGE",
                    "prev_state": "POLICY_AUTONOMOUS",
                    "new_state": "HUMAN_TAKEOVER",
                    "reset_action_chunk": true,
                    "current_qpos": cur_q,
                }));
            }
            let u = ((s - takeover_start) as f64)
                / ((handoff_start - takeover_start - 1).max(1) as f64);
            let ease = 3.0 * u * u - 2.0 * u * u * u;
            let ee_target = [
                ee_takeover_start_pos[0] + 0.045 * ease,
                ee_takeover_start_pos[1] + 0.030 * ease,
                ee_takeover_start_pos[2] - 0.020 * ease,
            ];
            let ik_target = DragIkTarget {
                site_name: ee_site.clone(),
                target_pos: ee_target,
                target_quat_wxyz: Some(ee_takeover_start_quat),
                arm_joints: arm_joints.clone(),
            };
            let ik_cfg = DragIkConfig {
                max_joint_vel_rad_s: 0.75,
                step_dt_s: Some(dt_s),
                max_iterations: 4,
                ..DragIkConfig::default()
            };
            let target = match kernel.solve_drag_ik(&ik_target, &ik_cfg) {
                Ok(sol) if sol.q_target.len() == dof => sol.q_target,
                _ => q_cmd_cur.clone(),
            };
            (
                "HUMAN_TAKEOVER",
                "human:teleop_ik",
                None,
                is_control_tick, // Shadow Observe active!
                is_control_tick, // Stale policy commands discarded!
                target,
            )
        } else if s < resume_start {
            if s == handoff_start {
                let (cur_q, _) = read_arm_qpos_qvel(&kernel);
                q_handoff_anchor = q_cmd_cur.clone();
                ctrl_events.push(json!({
                    "sim_step": s,
                    "event_kind": "HANDOFF_READY",
                    "prev_state": "HUMAN_TAKEOVER",
                    "new_state": "HANDOFF_BLENDING",
                    "reset_action_chunk": true,
                    "blend_duration_ms": blend_duration_ms,
                    "current_qpos": cur_q,
                    "fresh_chunk_id": post_chunk_id,
                }));
            }
            let u = ((s - handoff_start + 1) as f64) / (blend_steps as f64);
            let dt_rel = ((s - handoff_start) as f64) * dt_s;
            let q_policy_fresh: Vec<f64> = (0..dof)
                .map(|j| {
                    q_handoff_anchor[j] + 0.06 * (1.1 * dt_rel + 0.25 * (j as f64)).sin()
                        - 0.06 * (0.25 * (j as f64)).sin()
                })
                .collect();
            let (blended, _) = blend_handoff_action(
                &q_handoff_anchor,
                1.0,
                &q_policy_fresh,
                1.0,
                u,
                HandoffBlendCurve::Cosine,
            );
            (
                "HANDOFF_BLENDING",
                "arbiter:handoff_blend",
                Some(post_chunk_id),
                is_control_tick,
                false,
                blended,
            )
        } else {
            if s == resume_start {
                let (cur_q, _) = read_arm_qpos_qvel(&kernel);
                ctrl_events.push(json!({
                    "sim_step": s,
                    "event_kind": "HANDOFF_COMPLETE",
                    "prev_state": "HANDOFF_BLENDING",
                    "new_state": "POLICY_AUTONOMOUS",
                    "reset_action_chunk": false,
                    "current_qpos": cur_q,
                }));
            }
            let dt_rel = ((s - handoff_start) as f64) * dt_s;
            let target: Vec<f64> = (0..dof)
                .map(|j| {
                    q_handoff_anchor[j] + 0.06 * (1.1 * dt_rel + 0.25 * (j as f64)).sin()
                        - 0.06 * (0.25 * (j as f64)).sin()
                })
                .collect();
            (
                "POLICY_AUTONOMOUS",
                "policy:vla",
                Some(post_chunk_id),
                is_control_tick,
                false,
                target,
            )
        };

        // Smooth rate-limited actuation command (eliminates high-frequency step impulses).
        let max_dq = 0.0025;
        for j in 0..dof {
            let delta = (q_des[j] - q_cmd_cur[j]).clamp(-max_dq, max_dq);
            q_cmd_cur[j] += delta;
            if let Some(ah) = kernel.resolve_actuator(&arm_actuators[j]) {
                let _ = kernel.apply_perturbation(&Perturbation::SetControl {
                    actuator: ah,
                    value: q_cmd_cur[j],
                });
            }
        }

        if let Err(e) = kernel.step() {
            eprintln!("takeover trace step error at {s}: {e}");
            return ExitCode::from(1);
        }

        let (qpos, qvel) = read_arm_qpos_qvel(&kernel);
        let qacc: Vec<f64> = (0..dof).map(|j| (qvel[j] - prev_qvel[j]) / dt_s).collect();
        prev_qvel = qvel.clone();

        step_records.push(json!({
            "sim_step": s,
            "time_s": (t_s * 1_000_000.0).round() / 1_000_000.0,
            "control_state": state_str,
            "active_actor": actor_str,
            "qpos": qpos,
            "qvel": qvel,
            "qacc": qacc,
            "q_cmd": q_cmd_cur,
            "applied_chunk_id": applied_chunk_id,
            "policy_obs_delivered": policy_obs_delivered,
            "policy_cmd_discarded": policy_cmd_discarded,
        }));
    }

    let trace = json!({
        "schema_version": 1,
        "dt_s": dt_s,
        "control_period_steps": control_period_steps,
        "dof": dof,
        "handoff_config": {
            "blend_duration_ms": blend_duration_ms,
            "default_blend_duration_ms": 200.0,
            "valid_range_ms": [100.0, 500.0],
        },
        "ctrl_events": ctrl_events,
        "steps": step_records,
    });

    if let Some(parent) = trace_out.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = fs::create_dir_all(parent);
        }
    }
    if let Err(e) = fs::write(trace_out, serde_json::to_string_pretty(&trace).unwrap()) {
        eprintln!(
            "failed to write takeover trace '{}': {e}",
            trace_out.display()
        );
        return ExitCode::from(1);
    }

    if format == OutputFormat::Json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "mode": "takeover_trace",
                "trace_path": trace_out.display().to_string(),
                "steps": total_steps,
                "dof": dof,
                "blend_duration_ms": blend_duration_ms,
                "ctrl_events": ctrl_events.len(),
            }))
            .unwrap()
        );
    } else {
        println!(
            "TAKEOVER TRACE OK: {} (steps={}, dof={}, blend_ms={:.0})",
            trace_out.display(),
            total_steps,
            dof,
            blend_duration_ms
        );
    }
    ExitCode::SUCCESS
}

fn cmd_render(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut output: Option<PathBuf> = None;
    let mut width: Option<u32> = None;
    let mut height: Option<u32> = None;
    let mut view_str = "4view".to_string();
    let mut camera_name: Option<String> = None;
    let mut rgbd_mode = false;
    let mut show_collision = false;
    let mut theme = StudioTheme::Dark;
    let mut steps: u64 = 0;
    let mut format = OutputFormat::Text;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!(
                    "usage: actua render <model.actua|xml|urdf|stl|obj|glb> --output <png|dir> \
                     [--width 1280] [--height 960] [--size WxH] [--view 4view|iso|front|side|top|cameras] \
                     [--camera <name>] [--rgbd] [--theme dark|light] [--show-collision] [--steps <n>] [--format json|text]"
                );
                return ExitCode::SUCCESS;
            }
            "--output" | "--out" | "-o" => {
                if i + 1 >= args.len() {
                    eprintln!("error: {} requires a path", args[i]);
                    return ExitCode::from(2);
                }
                output = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--width" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --width requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u32>() {
                    Ok(v) if (32..=4096).contains(&v) => width = Some(v),
                    _ => {
                        eprintln!(
                            "error: invalid --width '{}' (expected 32..=4096)",
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--height" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --height requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u32>() {
                    Ok(v) if (32..=4096).contains(&v) => height = Some(v),
                    _ => {
                        eprintln!(
                            "error: invalid --height '{}' (expected 32..=4096)",
                            args[i + 1]
                        );
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--size" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --size requires WxH (e.g. 1280x960)");
                    return ExitCode::from(2);
                }
                let s = args[i + 1].to_ascii_lowercase();
                if let Some((ws, hs)) = s.split_once('x') {
                    match (ws.parse::<u32>(), hs.parse::<u32>()) {
                        (Ok(w), Ok(h)) if (32..=4096).contains(&w) && (32..=4096).contains(&h) => {
                            width = Some(w);
                            height = Some(h);
                        }
                        _ => {
                            eprintln!("error: invalid --size '{}'", args[i + 1]);
                            return ExitCode::from(2);
                        }
                    }
                } else {
                    eprintln!("error: invalid --size '{}' (expected WxH)", args[i + 1]);
                    return ExitCode::from(2);
                }
                i += 2;
            }
            "--view" | "--views" => {
                if i + 1 >= args.len() {
                    eprintln!("error: {} requires a view name", args[i]);
                    return ExitCode::from(2);
                }
                view_str = args[i + 1].to_ascii_lowercase();
                i += 2;
            }
            "--camera" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --camera requires a camera name");
                    return ExitCode::from(2);
                }
                camera_name = Some(args[i + 1].clone());
                i += 2;
            }
            "--rgbd" => {
                rgbd_mode = true;
                i += 1;
            }
            "--show-collision" => {
                show_collision = true;
                i += 1;
            }
            "--theme" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --theme requires 'dark' or 'light'");
                    return ExitCode::from(2);
                }
                match args[i + 1].to_ascii_lowercase().as_str() {
                    "dark" => theme = StudioTheme::Dark,
                    "light" => theme = StudioTheme::Light,
                    other => {
                        eprintln!("error: invalid --theme '{other}' (expected 'dark' or 'light')");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--steps" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --steps requires an integer");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u64>() {
                    Ok(v) => steps = v,
                    Err(_) => {
                        eprintln!("error: invalid --steps '{}'", args[i + 1]);
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            "--json" => {
                format = OutputFormat::Json;
                i += 1;
            }
            "--format" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --format requires 'json' or 'text'");
                    return ExitCode::from(2);
                }
                match parse_format(&args[i + 1]) {
                    Ok(f) => format = f,
                    Err(e) => {
                        eprintln!("error: {e}");
                        return ExitCode::from(2);
                    }
                }
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unexpected argument '{other}' for actua render");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file_path) = file else {
        eprintln!("error: missing model file argument for actua render");
        return ExitCode::from(2);
    };
    let out_path = output.unwrap_or_else(|| PathBuf::from("render.png"));

    let loaded = match load_model_from_file(Path::new(&file_path), None) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("render load error: {e}");
            return ExitCode::from(1);
        }
    };
    let mut kernel = match if let Some(ref mjcf) = loaded.standalone_mjcf {
        MuJoCoKernel::from_sanitized_mjcf(mjcf, loaded.scene.clone(), Some("home"))
    } else {
        MuJoCoKernel::from_scene(&loaded.scene)
    } {
        Ok(k) => k,
        Err(e) => {
            eprintln!("render compile error: {e}");
            return ExitCode::from(1);
        }
    };
    for _ in 0..steps {
        if let Err(e) = kernel.step() {
            eprintln!("render simulation step error: {e}");
            return ExitCode::from(1);
        }
    }

    let t0 = std::time::Instant::now();
    let snapshot = kernel.render_snapshot();
    let contacts = kernel.contacts();

    let mut written_files: Vec<String> = Vec::new();
    let out_w: u32;
    let out_h: u32;

    if rgbd_mode || camera_name.is_some() || view_str == "cameras" {
        let mut renderer = RgbdRenderer::new();
        let cams = snapshot.cameras.clone();
        if cams.is_empty() {
            eprintln!(
                "error: model '{}' defines no cameras for --rgbd/--camera rendering",
                file_path
            );
            return ExitCode::from(1);
        }
        let selected: Vec<_> = if let Some(ref cname) = camera_name {
            cams.into_iter().filter(|c| &c.name == cname).collect()
        } else {
            cams
        };
        if selected.is_empty() {
            eprintln!(
                "error: camera '{}' not found in model '{}'",
                camera_name.as_deref().unwrap_or(""),
                file_path
            );
            return ExitCode::from(1);
        }

        let is_png_file = out_path
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("png"));

        if is_png_file {
            if let Some(p) = out_path.parent() {
                if !p.as_os_str().is_empty() {
                    let _ = fs::create_dir_all(p);
                }
            }
        } else if let Err(e) = fs::create_dir_all(&out_path) {
            eprintln!("failed to create output dir '{}': {e}", out_path.display());
            return ExitCode::from(1);
        }

        let mut last_w = 0u32;
        let mut last_h = 0u32;
        for (idx, ext) in selected.iter().enumerate() {
            let mut cam = RgbdCamera::from_extrinsics(ext);
            if let Some(w) = width {
                cam.width = w;
            } else if rgbd_mode {
                cam.width = 512;
            }
            if let Some(h) = height {
                cam.height = h;
            } else if rgbd_mode {
                cam.height = 512;
            }
            let frame = renderer.render_rgbd(&snapshot, &cam);
            last_w = frame.width;
            last_h = frame.height;
            let rgb_path = if is_png_file && idx == 0 {
                out_path.clone()
            } else if is_png_file {
                out_path.with_file_name(format!("{}.png", ext.name))
            } else {
                out_path.join(format!("{}_rgb.png", ext.name))
            };
            if let Err(e) = fs::write(&rgb_path, frame.to_rgb_png()) {
                eprintln!("failed to write '{}': {e}", rgb_path.display());
                return ExitCode::from(1);
            }
            written_files.push(rgb_path.display().to_string());

            if rgbd_mode {
                let depth_path = if is_png_file {
                    let stem = rgb_path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or("render");
                    rgb_path.with_file_name(format!("{stem}_depth.png"))
                } else {
                    out_path.join(format!("{}_depth.png", ext.name))
                };
                if let Err(e) = fs::write(
                    &depth_path,
                    frame.to_depth_png(cam.near as f32, cam.far as f32),
                ) {
                    eprintln!("failed to write '{}': {e}", depth_path.display());
                    return ExitCode::from(1);
                }
                written_files.push(depth_path.display().to_string());
            }
        }
        out_w = last_w;
        out_h = last_h;
    } else {
        let req_w = width.unwrap_or(DEFAULT_FOUR_VIEW_QUAD_WIDTH * 2);
        let req_h = height.unwrap_or(DEFAULT_FOUR_VIEW_QUAD_HEIGHT * 2);
        let opts = FourViewOptions {
            theme,
            show_collision,
            show_contacts: true,
            show_grid: true,
            show_hud: true,
        };
        let is_png_file = out_path
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("png"));

        if is_png_file {
            if let Some(p) = out_path.parent() {
                if !p.as_os_str().is_empty() {
                    let _ = fs::create_dir_all(p);
                }
            }
            let img = match view_str.as_str() {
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
            out_w = img.width;
            out_h = img.height;
            if let Err(e) = fs::write(&out_path, img.to_png()) {
                eprintln!("failed to write '{}': {e}", out_path.display());
                return ExitCode::from(1);
            }
            written_files.push(out_path.display().to_string());
        } else {
            if let Err(e) = fs::create_dir_all(&out_path) {
                eprintln!("failed to create output dir '{}': {e}", out_path.display());
                return ExitCode::from(1);
            }
            let qw = (req_w / 2).max(32);
            let qh = (req_h / 2).max(32);
            let views = render_four_views_from_snapshot(&snapshot, &contacts, qw, qh, &opts);
            for v in &views {
                let p = out_path.join(format!("{}.png", v.view.name()));
                if let Err(e) = fs::write(&p, v.image.to_png()) {
                    eprintln!("failed to write '{}': {e}", p.display());
                    return ExitCode::from(1);
                }
                written_files.push(p.display().to_string());
            }
            let sheet = render_four_view_sheet_from_snapshot(&snapshot, &contacts, qw, qh, &opts);
            out_w = sheet.width;
            out_h = sheet.height;
            let sp = out_path.join("4view.png");
            if let Err(e) = fs::write(&sp, sheet.to_png()) {
                eprintln!("failed to write '{}': {e}", sp.display());
                return ExitCode::from(1);
            }
            written_files.push(sp.display().to_string());
        }
    }

    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    if format == OutputFormat::Json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "ok": true,
                "model": file_path,
                "view": view_str,
                "width": out_w,
                "height": out_h,
                "rgbd": rgbd_mode,
                "visual_geoms": snapshot.geoms.iter().filter(|g| g.is_visual).count(),
                "meshes": snapshot.meshes.len(),
                "render_ms": (elapsed_ms * 100.0).round() / 100.0,
                "files": written_files,
            }))
            .unwrap()
        );
    } else {
        println!(
            "RENDER OK: {} ({}x{}, {} visual geoms, {} meshes, {:.1} ms) -> {}",
            file_path,
            out_w,
            out_h,
            snapshot.geoms.iter().filter(|g| g.is_visual).count(),
            snapshot.meshes.len(),
            elapsed_ms,
            written_files.join(", ")
        );
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serve_cli_rejects_non_loopback_host_without_opt_in_flag() {
        let args: Vec<String> = ["scene.actua", "--host", "0.0.0.0", "--port", "7310"]
            .into_iter()
            .map(String::from)
            .collect();
        match parse_serve_args(&args) {
            ParseServeResult::Err(msg) => {
                assert!(
                    msg.contains("--allow-non-loopback"),
                    "expected --allow-non-loopback guidance, got: {msg}"
                );
            }
            _ => panic!("expected 0.0.0.0 without --allow-non-loopback to fail"),
        }

        let allowed_args: Vec<String> = [
            "scene.actua",
            "--host",
            "0.0.0.0",
            "--port",
            "7310",
            "--allow-non-loopback",
        ]
        .into_iter()
        .map(String::from)
        .collect();
        match parse_serve_args(&allowed_args) {
            ParseServeResult::Ok(opts) => {
                assert_eq!(opts.host, "0.0.0.0");
                assert_eq!(opts.port, 7310);
                assert!(opts.allow_non_loopback);
            }
            ParseServeResult::Err(e) => panic!("expected opt-in 0.0.0.0 to succeed, got {e}"),
            ParseServeResult::Help => panic!("unexpected Help"),
        }

        let loopback_args: Vec<String> = ["scene.actua", "--host", "127.0.0.1"]
            .into_iter()
            .map(String::from)
            .collect();
        match parse_serve_args(&loopback_args) {
            ParseServeResult::Ok(opts) => {
                assert_eq!(opts.host, "127.0.0.1");
                assert!(!opts.allow_non_loopback);
            }
            ParseServeResult::Err(e) => panic!("expected loopback to succeed, got {e}"),
            ParseServeResult::Help => panic!("unexpected Help"),
        }
    }
}
