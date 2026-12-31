// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua` CLI binary exposing `eval`, `lint`, `run`, `replay`, `serve`, `mcp`, `bridge`, `rollout`, and `depth-fixture`.

#[cfg(unix)]
use actua_bridge::spawn_uds_bridge;
use actua_bridge::{
    load_rollout_log, record_rollout, replay_rollout_detached, save_rollout_log, spawn_tcp_bridge,
    BridgeConfig, ClockMode, DepthWireFormat,
};
use actua_dsl::{compile_dsl, CompileOptions};
use actua_kernel::{
    lint_scene_static, lint_zero_step_kernel, LintConfig, LintSeverity, RenderGeomPrimitive,
    SceneSpec, SimKernel,
};
use actua_mcp::{run_stdio_server, Sandbox};
use actua_mj::MuJoCoKernel;
use actua_render::{render_four_view_sheet, render_four_views, RgbdCamera, RgbdRenderer};
use actua_server::{encode_base64, spawn_server, StudioSession};
use actua_timeline::{InterventionEvent, TimelineStore};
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
        "serve" => cmd_serve(&args[1..]),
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
           actua eval <file.actua> [--json] [--format <json|text>]\n  \
           actua lint [--strict|--no-strict] [--json] [--format <json|text>] <file.actua>\n  \
           actua run [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration <sec> | --duration-s <sec>] [--summary] [--json] [--format <json|text>] [--render <dir>] [--export <path>] [--determinism-runs <n>]\n  \
           actua replay [<file.actua> | --scene <file.actua> | --bundle <file.actuabundle>] [--log <events.json>] [--seed <n>] [--steps <n>] [--duration-s <sec>] [--format <json|text>]\n  \
           actua serve <file.actua> [--host 127.0.0.1] [--port 7310]\n  \
           actua mcp [--root <dir>]...\n  \
           actua bridge <file.actua> [--uds <sock>] [--tcp <host:port>] [--clock lockstep|paced] [--hz <rate>] [--depth-format Depth16|Depth32Float] [--record-log <path>] [--max-connections <n>]\n  \
           actua rollout <file.actua> [--vla-url <http://...>] [--steps <n>] [--seed <n>] [--chunk-size <n>] [--simulate-handoff] [--record-log <path>] [--replay-log <path>] [--render-cam <name>] [--render-out <path>] [--format <json|text>]\n  \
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

fn compile_from_file(
    path: &Path,
    seed_override: Option<u64>,
) -> Result<(String, SceneSpec), String> {
    let src = fs::read_to_string(path)
        .map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    let base_dir = path.parent().map(Path::to_path_buf);
    let cache_dir = base_dir
        .as_ref()
        .map(|d| d.join(".actua-cache"))
        .unwrap_or_else(|| PathBuf::from(".actua-cache"));
    let sandbox_roots: Vec<PathBuf> = base_dir
        .as_ref()
        .and_then(|d| {
            let p = if d.as_os_str().is_empty() {
                Path::new(".")
            } else {
                d.as_path()
            };
            fs::canonicalize(p).ok()
        })
        .into_iter()
        .collect();
    let opts = CompileOptions {
        seed_override,
        base_dir,
        cache_dir: Some(cache_dir),
        sandbox_roots,
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &opts).map_err(|e| e.to_string())?;
    Ok((src, scene))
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

    let mut interventions: Vec<InterventionEvent> = Vec::new();
    let mut bundle_steps: Option<u64> = None;

    let (src, scene) = if let Some(ref bpath) = bundle_file {
        let raw = match fs::read_to_string(bpath) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{mode} bundle read error: {e}");
                return ExitCode::from(1);
            }
        };
        let bjson: Value = match serde_json::from_str(&raw) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("{mode} bundle parse error: {e}");
                return ExitCode::from(1);
            }
        };
        let dsl = match bjson.get("dsl_source").and_then(Value::as_str) {
            Some(s) => s.to_string(),
            None => {
                eprintln!("{mode} bundle missing 'dsl_source'");
                return ExitCode::from(1);
            }
        };
        let bseed = seed_override.or_else(|| bjson.get("seed").and_then(Value::as_u64));
        bundle_steps = bjson.get("step").and_then(Value::as_u64);
        if let Some(ev_val) = bjson.get("interventions") {
            if let Ok(parsed_ev) = serde_json::from_value::<Vec<InterventionEvent>>(ev_val.clone())
            {
                interventions = parsed_ev;
            }
        }
        let bdir = Path::new(bpath).parent().map(Path::to_path_buf);
        let opts = CompileOptions {
            seed_override: bseed,
            base_dir: bdir.clone(),
            cache_dir: bdir.map(|d| d.join(".actua-cache")),
            load_meshes: true,
            ..Default::default()
        };
        let compiled = match compile_dsl(&dsl, &opts) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{mode} bundle compile error: {e}");
                return ExitCode::from(1);
            }
        };
        (dsl, compiled)
    } else {
        let path = scene_file.as_deref().unwrap_or("");
        match compile_from_file(Path::new(path), seed_override) {
            Ok(x) => x,
            Err(e) => {
                eprintln!("{mode} compile error: {e}");
                return ExitCode::from(1);
            }
        }
    };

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

    let mut kernel = match MuJoCoKernel::from_scene(&scene) {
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
    } else if let Some(bs) = bundle_steps {
        bs.max(1)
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
        let bodies = kernel.body_states();
        let contacts = kernel.contacts();
        for named in render_four_views(&scene, &bodies, &contacts, 240, 180) {
            let out_p = dir.join(format!("{}.png", named.view.name()));
            if let Err(e) = fs::write(&out_p, named.image.to_png()) {
                eprintln!("failed to write {}: {e}", out_p.display());
                return ExitCode::from(1);
            }
        }
        let sheet = render_four_view_sheet(&scene, &bodies, &contacts, 240, 180);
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
                let bundle = json!({
                    "format": "actuabundle/v1",
                    "branch": "main",
                    "provenance": prov,
                    "seed": scene.world.seed,
                    "step": steps,
                    "state_sha256": state_hash,
                    "dsl_source": src,
                    "interventions": events,
                    "observe_summary": summary,
                });
                serde_json::to_vec_pretty(&bundle)
                    .map_err(|e| e.to_string())
                    .and_then(|b| fs::write(&exp, b).map_err(|e| e.to_string()))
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

fn cmd_serve(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut host = "127.0.0.1".to_string();
    let mut port: u16 = 7310;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua serve <file.actua> [--host 127.0.0.1] [--port 7310]");
                return ExitCode::SUCCESS;
            }
            "--host" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --host requires an address");
                    return ExitCode::from(2);
                }
                host = args[i + 1].clone();
                i += 2;
            }
            "--port" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --port requires a port number");
                    return ExitCode::from(2);
                }
                match args[i + 1].parse::<u16>() {
                    Ok(p) => port = p,
                    Err(_) => {
                        eprintln!("error: invalid --port '{}'", args[i + 1]);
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
        eprintln!("usage: actua serve <file.actua> [--host 127.0.0.1] [--port 7310]");
        return ExitCode::from(2);
    };

    let (src, scene) = match compile_from_file(Path::new(&file), None) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("serve compile error: {e}");
            return ExitCode::from(1);
        }
    };

    let scene_name = Path::new(&file)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("actua_scene")
        .to_string();
    let session = match StudioSession::from_scene(scene_name.clone(), scene_name, src, scene) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("serve init error: {e}");
            return ExitCode::from(1);
        }
    };

    let bind = format!("{host}:{port}");
    let rt = match tokio::runtime::Runtime::new() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("failed to start tokio runtime: {e}");
            return ExitCode::from(1);
        }
    };
    rt.block_on(async move {
        match spawn_server(&bind, session).await {
            Ok(srv) => {
                println!(
                    "actua-server listening on {} (health: http://{}/health)",
                    srv.ws_url(),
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
    } else {
        #[cfg(unix)]
        {
            let sock = uds_path.unwrap_or_else(|| {
                env::temp_dir().join(format!("actua-bridge-{}.sock", std::process::id()))
            });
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
            let _ = uds_path;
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
    let mut record_log_path: Option<PathBuf> = None;
    let mut replay_log_path: Option<PathBuf> = None;
    let mut render_cam: Option<String> = None;
    let mut render_out: Option<PathBuf> = None;
    let mut format = OutputFormat::Json;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                println!("usage: actua rollout <file.actua> [--vla-url <http://...>] [--steps <n>] [--seed <n>] [--chunk-size <n>] [--simulate-handoff] [--record-log <path>] [--replay-log <path>] [--render-cam <name>] [--render-out <path>] [--format <json|text>]");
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
