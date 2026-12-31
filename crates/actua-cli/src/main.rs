// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua` CLI binary exposing `eval`, `lint`, `run`, `serve`, and `mcp`.

use actua_dsl::{compile_dsl, CompileOptions};
use actua_kernel::{
    lint_scene_static, lint_zero_step_kernel, LintConfig, LintSeverity, SceneSpec, SimKernel,
};
use actua_mcp::{run_stdio_server, Sandbox};
use actua_mj::MuJoCoKernel;
use actua_render::{render_four_view_sheet, render_four_views};
use actua_server::{spawn_server, StudioSession};
use actua_timeline::TimelineStore;
use serde_json::json;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }

    match args[0].as_str() {
        "eval" => cmd_eval(&args[1..]),
        "lint" => cmd_lint(&args[1..]),
        "run" => cmd_run(&args[1..]),
        "serve" => cmd_serve(&args[1..]),
        "mcp" => cmd_mcp(&args[1..]),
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
           actua eval <file.actua> [--json]\n  \
           actua lint <file.actua> [--json]\n  \
           actua run <file.actua> [--duration <sec>] [--summary] [--render <dir>] [--export <path>] [--determinism-runs <n>]\n  \
           actua serve <file.actua> [--host 127.0.0.1] [--port 7310]\n  \
           actua mcp [--root <dir>]...",
        env!("CARGO_PKG_VERSION")
    );
}

fn compile_from_file(path: &Path) -> Result<(String, SceneSpec), String> {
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
    let Some(file) = args.iter().find(|a| !a.starts_with('-')) else {
        eprintln!("usage: actua eval <file.actua> [--json]");
        return ExitCode::from(2);
    };
    let as_json = args.iter().any(|a| a == "--json");
    let (_, scene) = match compile_from_file(Path::new(file)) {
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

    if as_json {
        println!("{}", serde_json::to_string_pretty(&summary).unwrap());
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
    let Some(file) = args.iter().find(|a| !a.starts_with('-')) else {
        eprintln!("usage: actua lint <file.actua> [--json]");
        return ExitCode::from(2);
    };
    let as_json = args.iter().any(|a| a == "--json");
    let (_, scene) = match compile_from_file(Path::new(file)) {
        Ok(x) => x,
        Err(e) => {
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&json!({
                        "ok": false,
                        "errors": 1,
                        "warnings": 0,
                        "diagnostics": [{ "code": "DSL-E001", "severity": "error", "message": e }]
                    }))
                    .unwrap()
                );
            } else {
                eprintln!("[ERROR] DSL-E001: {e}");
            }
            return ExitCode::from(1);
        }
    };

    let cfg = LintConfig::default();
    let mut report = lint_scene_static(&scene, &cfg);
    if !report.has_errors() {
        match MuJoCoKernel::from_scene(&scene) {
            Ok(mut k) => lint_zero_step_kernel(&scene, &mut k, &cfg, &mut report),
            Err(err) => {
                report.diagnostics.push(actua_kernel::Diagnostic {
                    code: "PHY-E004".to_string(),
                    severity: LintSeverity::Error,
                    category: "kernel_compile_failed".to_string(),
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

    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "ok": errors == 0,
                "errors": errors,
                "warnings": warnings,
                "diagnostics": report.diagnostics,
            }))
            .unwrap()
        );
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

    if errors > 0 {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn cmd_run(args: &[String]) -> ExitCode {
    let mut file: Option<String> = None;
    let mut duration_s: f64 = 1.0;
    let mut show_summary = false;
    let mut render_dir: Option<PathBuf> = None;
    let mut export_path: Option<PathBuf> = None;
    let mut det_runs: usize = 1;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--duration" if i + 1 < args.len() => {
                duration_s = args[i + 1].parse().unwrap_or(1.0);
                i += 2;
            }
            "--summary" => {
                show_summary = true;
                i += 1;
            }
            "--render" if i + 1 < args.len() => {
                render_dir = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--export" if i + 1 < args.len() => {
                export_path = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--determinism-runs" if i + 1 < args.len() => {
                det_runs = args[i + 1].parse().unwrap_or(1).max(1);
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("unknown option '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!(
            "usage: actua run <file.actua> [--duration <sec>] [--summary] [--render <dir>] [--export <path>] [--determinism-runs <n>]"
        );
        return ExitCode::from(2);
    };

    let (src, scene) = match compile_from_file(Path::new(&file)) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("run compile error: {e}");
            return ExitCode::from(1);
        }
    };

    let mut kernel = match MuJoCoKernel::from_scene(&scene) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("run kernel error: {e}");
            return ExitCode::from(1);
        }
    };

    let prov = kernel.provenance();
    let steps = (duration_s / kernel.dt()).round().max(1.0) as u64;

    let mut store = TimelineStore::new(64, 250);
    let root = store.register_root(&src, scene.clone(), &prov);
    if let Err(e) = store.init_branch("main", root, scene.world.seed, &mut kernel) {
        eprintln!("timeline init error: {e}");
        return ExitCode::from(1);
    }
    let head = match store.advance_branch("main", steps, Vec::new(), &mut kernel) {
        Ok(id) => id,
        Err(e) => {
            eprintln!("simulation error: {e}");
            return ExitCode::from(1);
        }
    };

    let state_hash = hex::encode(store.nodes[&head].state_hash);
    if det_runs > 1 {
        let base_replay = store
            .replay_branch("main", MuJoCoKernel::from_scene)
            .unwrap();
        for run in 1..det_runs {
            let r = store
                .replay_branch("main", MuJoCoKernel::from_scene)
                .unwrap();
            if r.state_hash != base_replay.state_hash
                || r.final_state.bytes != base_replay.final_state.bytes
            {
                eprintln!("determinism failure at run {run}");
                return ExitCode::from(1);
            }
        }
        eprintln!(
            "determinism verified: {det_runs}/{det_runs} runs bit-exact (sha256={state_hash})"
        );
    }

    let summary = store.observe_summary("main", 25).unwrap();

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
            _ => {
                let bundle = json!({
                    "provenance": prov,
                    "steps": steps,
                    "sim_time_s": kernel.sim_time(),
                    "state_sha256": state_hash,
                    "summary": summary,
                });
                fs::write(&exp, serde_json::to_vec_pretty(&bundle).unwrap())
                    .map_err(|e| e.to_string())
            }
        };
        if let Err(e) = write_res {
            eprintln!("export failed: {e}");
            return ExitCode::from(1);
        }
    }

    if show_summary {
        println!("{}", serde_json::to_string_pretty(&summary).unwrap());
    } else {
        println!(
            "actua run OK: steps={steps}, sim_time={:.3}s, platform={}, sha256={}",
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
            "--host" if i + 1 < args.len() => {
                host = args[i + 1].clone();
                i += 2;
            }
            "--port" if i + 1 < args.len() => {
                port = args[i + 1].parse().unwrap_or(7310);
                i += 2;
            }
            a if !a.starts_with('-') && file.is_none() => {
                file = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("unknown option '{other}'");
                return ExitCode::from(2);
            }
        }
    }

    let Some(file) = file else {
        eprintln!("usage: actua serve <file.actua> [--host 127.0.0.1] [--port 7310]");
        return ExitCode::from(2);
    };

    let (src, scene) = match compile_from_file(Path::new(&file)) {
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
    let rt = tokio::runtime::Runtime::new().expect("failed to start tokio runtime");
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
            "--root" if i + 1 < args.len() => {
                roots.push(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            other => {
                eprintln!("unknown option '{other}'");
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
