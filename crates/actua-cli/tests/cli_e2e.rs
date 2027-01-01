// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! End-to-end integration tests for the `actua` CLI binary on Scenario A, Scenario B,
//! negative lint fixtures, and full stdio MCP sessions.

use serde_json::{json, Value};
use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn actua_bin() -> &'static str {
    env!("CARGO_BIN_EXE_actua")
}

#[test]
fn cli_eval_lint_and_run_on_scenarios_a_and_b() {
    let root = workspace_root();
    let scen_a = root.join("examples/scenario_a_ramp.actua");
    let scen_b = root.join("examples/scenario_b_drop.actua");

    let tmp = std::env::temp_dir().join(format!("actua-cli-e2e-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();

    // 1. eval & lint on Scenario A
    let eval_a = Command::new(actua_bin())
        .args(["eval", scen_a.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(eval_a.status.success(), "eval A failed: {:?}", eval_a);
    let eval_a_json: Value = serde_json::from_slice(&eval_a.stdout).unwrap();
    assert_eq!(eval_a_json["entities"].as_array().unwrap().len(), 4);

    let lint_a = Command::new(actua_bin())
        .args(["lint", scen_a.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(lint_a.status.success(), "lint A failed: {:?}", lint_a);
    let lint_a_json: Value = serde_json::from_slice(&lint_a.stdout).unwrap();
    assert_eq!(lint_a_json["errors"], 0);

    // 2. lint on Scenario B (with STL + CoACD)
    let lint_b = Command::new(actua_bin())
        .args(["lint", scen_b.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        lint_b.status.success(),
        "lint B failed: stdout={} stderr={}",
        String::from_utf8_lossy(&lint_b.stdout),
        String::from_utf8_lossy(&lint_b.stderr)
    );
    let lint_b_json: Value = serde_json::from_slice(&lint_b.stdout).unwrap();
    assert_eq!(lint_b_json["errors"], 0);

    // 3. run Scenario A with --summary --render --export --determinism-runs 3
    let render_a = tmp.join("render_a");
    let export_a = tmp.join("export_a.json");
    let run_a = Command::new(actua_bin())
        .args([
            "run",
            scen_a.to_str().unwrap(),
            "--duration",
            "0.8",
            "--summary",
            "--render",
            render_a.to_str().unwrap(),
            "--export",
            export_a.to_str().unwrap(),
            "--determinism-runs",
            "3",
        ])
        .output()
        .unwrap();
    assert!(
        run_a.status.success(),
        "run A failed: stderr={}",
        String::from_utf8_lossy(&run_a.stderr)
    );
    let summary_a: Value = serde_json::from_slice(&run_a.stdout).unwrap();
    assert!(summary_a["max_contact_force_n"].is_object());
    assert!(render_a.join("4view.png").exists());
    assert!(render_a.join("iso.png").exists());
    assert!(render_a.join("top.png").exists());
    assert!(render_a.join("front.png").exists());
    assert!(render_a.join("side.png").exists());
    assert!(export_a.exists());

    // 4. run Scenario B with --summary --render
    let render_b = tmp.join("render_b");
    let run_b = Command::new(actua_bin())
        .args([
            "run",
            scen_b.to_str().unwrap(),
            "--duration",
            "0.5",
            "--summary",
            "--render",
            render_b.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        run_b.status.success(),
        "run B failed: stderr={}",
        String::from_utf8_lossy(&run_b.stderr)
    );
    let summary_b: Value = serde_json::from_slice(&run_b.stdout).unwrap();
    assert!(summary_b["max_contact_force_n"].is_object());
    assert!(render_b.join("4view.png").exists());

    // 5. Negative lint fixture must exit non-zero
    let bad_file = tmp.join("bad_penetration.actua");
    std::fs::write(
        &bad_file,
        r#"
world { gravity: -9.81 m/s^2, dt: 2ms }
floor = plane() | mat("concrete")
box_bad = box(0.2m, 0.2m, 0.2m) | mass(-1.0kg) | at(0, 0, 0.02m)
"#,
    )
    .unwrap();
    let lint_bad = Command::new(actua_bin())
        .args(["lint", bad_file.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(!lint_bad.status.success(), "bad fixture must fail lint");
    let bad_json: Value = serde_json::from_slice(&lint_bad.stdout).unwrap();
    assert!(bad_json["errors"].as_u64().unwrap() >= 1);

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn cli_mcp_stdio_subcommand_full_workflow() {
    let root = workspace_root();
    let examples_dir = root.join("examples");
    let scen_a_src = std::fs::read_to_string(examples_dir.join("scenario_a_ramp.actua")).unwrap();
    let tmp_out = std::env::temp_dir().join(format!("actua-cli-mcp-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_out);
    std::fs::create_dir_all(&tmp_out).unwrap();

    let mut child = Command::new(actua_bin())
        .args([
            "mcp",
            "--root",
            tmp_out.to_str().unwrap(),
            "--root",
            examples_dir.to_str().unwrap(),
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();

    let reqs = vec![
        json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }),
        json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }),
        json!({ "jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": { "name": "define", "arguments": { "code": scen_a_src } } }),
        json!({ "jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": { "name": "simulate", "arguments": { "duration_s": 0.6 } } }),
        json!({ "jsonrpc": "2.0", "id": 5, "method": "tools/call", "params": { "name": "observe", "arguments": { "detail": "summary" } } }),
        json!({ "jsonrpc": "2.0", "id": 6, "method": "tools/call", "params": { "name": "export", "arguments": { "format": "png", "out": "mcp_4view.png" } } }),
    ];

    {
        let stdin = child.stdin.as_mut().unwrap();
        for r in &reqs {
            writeln!(stdin, "{}", serde_json::to_string(r).unwrap()).unwrap();
        }
    }

    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "actua mcp failed: stderr={}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).unwrap();
    let resps: Vec<Value> = stdout
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(resps.len(), 6);
    assert_eq!(resps[1]["result"]["tools"].as_array().unwrap().len(), 5);
    assert!(tmp_out.join("mcp_4view.png").exists());

    let _ = std::fs::remove_dir_all(&tmp_out);
}

#[test]
fn cli_gate_contracts_lint_strict_eval_format_run_replay_and_invalid_args() {
    let root = workspace_root();
    let scen_a = root.join("examples/scenario_a_ramp.actua");

    let tmp = std::env::temp_dir().join(format!("actua-cli-gates-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();

    // P0-1: actua lint --strict --format json on valid scene
    let lint_ok = Command::new(actua_bin())
        .args([
            "lint",
            "--strict",
            "--format",
            "json",
            scen_a.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        lint_ok.status.success(),
        "lint --strict --format json failed"
    );
    let lint_ok_v: Value = serde_json::from_slice(&lint_ok.stdout).unwrap();
    assert_eq!(lint_ok_v["committed"], true);
    assert_eq!(lint_ok_v["rolled_back"], false);
    assert_eq!(lint_ok_v["errors"], 0);

    // P0-1: actua lint --strict --format json on bad scene -> committed=false, rolled_back=true
    let bad_file = tmp.join("bad_mass.actua");
    std::fs::write(
        &bad_file,
        "world { gravity: -9.81 m/s^2, dt: 2ms }\nfloor = plane() | mat(\"concrete\")\nb = box(0.2m, 0.2m, 0.2m) | mass(-2.0kg) | at(0, 0, 0.5m)\n",
    )
    .unwrap();
    let lint_bad = Command::new(actua_bin())
        .args([
            "lint",
            "--strict",
            "--format",
            "json",
            bad_file.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(!lint_bad.status.success());
    let lint_bad_v: Value = serde_json::from_slice(&lint_bad.stdout).unwrap();
    assert_eq!(lint_bad_v["committed"], false);
    assert_eq!(lint_bad_v["rolled_back"], true);
    assert!(lint_bad_v["diagnostics"]
        .as_array()
        .unwrap()
        .iter()
        .any(|d| d["code"] == "PHY-E002"));

    // P0-1: actua eval --format json
    let eval_ok = Command::new(actua_bin())
        .args(["eval", "--format", "json", scen_a.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(eval_ok.status.success());
    let eval_v: Value = serde_json::from_slice(&eval_ok.stdout).unwrap();
    assert_eq!(eval_v["entities"].as_array().unwrap().len(), 4);

    // P2-2: invalid flags and invalid numbers must return exit code 2
    for bad_args in [
        vec!["lint", "--unknown-flag", scen_a.to_str().unwrap()],
        vec!["lint", "--format", "yaml", scen_a.to_str().unwrap()],
        vec!["eval", "--bogus", scen_a.to_str().unwrap()],
        vec![
            "run",
            "--scene",
            scen_a.to_str().unwrap(),
            "--steps",
            "notanumber",
        ],
        vec![
            "run",
            "--scene",
            scen_a.to_str().unwrap(),
            "--duration-s",
            "-1.0",
        ],
        vec!["run", "--scene", scen_a.to_str().unwrap(), "--seed", "xyz"],
    ] {
        let out = Command::new(actua_bin()).args(&bad_args).output().unwrap();
        assert_eq!(
            out.status.code(),
            Some(2),
            "expected exit code 2 for args {:?}, got {:?}",
            bad_args,
            out.status.code()
        );
    }

    // P1-1: actua run & actua replay deterministic JSON contract match bit-for-bit
    let run_out = Command::new(actua_bin())
        .args([
            "run",
            "--scene",
            scen_a.to_str().unwrap(),
            "--seed",
            "42",
            "--steps",
            "50",
            "--format",
            "json",
        ])
        .output()
        .unwrap();
    assert!(
        run_out.status.success(),
        "run --format json failed: {}",
        String::from_utf8_lossy(&run_out.stderr)
    );
    let run_v: Value = serde_json::from_slice(&run_out.stdout).unwrap();

    let replay_out = Command::new(actua_bin())
        .args([
            "replay",
            "--scene",
            scen_a.to_str().unwrap(),
            "--seed",
            "42",
            "--steps",
            "50",
            "--format",
            "json",
        ])
        .output()
        .unwrap();
    assert!(
        replay_out.status.success(),
        "replay --format json failed: {}",
        String::from_utf8_lossy(&replay_out.stderr)
    );
    let replay_v: Value = serde_json::from_slice(&replay_out.stdout).unwrap();

    assert_eq!(run_v["steps"], 50);
    assert_eq!(replay_v["steps"], 50);
    assert!(run_v["provenance"].is_object());
    assert!(run_v["state_sha256"].as_str().unwrap().len() == 64);
    assert_eq!(run_v["state_sha256"], replay_v["state_sha256"]);
    assert_eq!(run_v["qpos"], replay_v["qpos"]);
    assert_eq!(run_v["qvel"], replay_v["qvel"]);

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn cli_scenario_c_urdf_mjcf_lint_eval_run_replay_and_robot_sandbox() {
    let root = workspace_root();
    let scen_c = root.join("examples/scenario_c_grasp.actua");

    // 1. Strict lint on Scenario C (URDF 6-DOF arm + wrist/front cameras + ceramic mug): 0 errors, 0 warnings!
    let lint_c = Command::new(actua_bin())
        .args([
            "lint",
            "--strict",
            "--format",
            "json",
            scen_c.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        lint_c.status.success(),
        "lint Scenario C failed: stdout={} stderr={}",
        String::from_utf8_lossy(&lint_c.stdout),
        String::from_utf8_lossy(&lint_c.stderr)
    );
    let lint_v: Value = serde_json::from_slice(&lint_c.stdout).unwrap();
    assert_eq!(lint_v["ok"], true);
    assert_eq!(lint_v["committed"], true);
    assert_eq!(lint_v["rolled_back"], false);
    assert_eq!(lint_v["errors"], 0);
    assert_eq!(
        lint_v["warnings"], 0,
        "unexpected lint warnings on Scenario C: {}",
        lint_v
    );

    // 2. Eval Scenario C
    let eval_c = Command::new(actua_bin())
        .args(["eval", "--format", "json", scen_c.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(eval_c.status.success());
    let eval_v: Value = serde_json::from_slice(&eval_c.stdout).unwrap();
    assert_eq!(eval_v["entities"].as_array().unwrap().len(), 7);
    assert_eq!(eval_v["goals"].as_array().unwrap().len(), 3);

    // 3. Run & Replay Scenario C (bit-exact deterministic across run and replay!)
    let run_c = Command::new(actua_bin())
        .args([
            "run",
            "--scene",
            scen_c.to_str().unwrap(),
            "--seed",
            "2026",
            "--steps",
            "100",
            "--format",
            "json",
        ])
        .output()
        .unwrap();
    assert!(
        run_c.status.success(),
        "run Scenario C failed: {}",
        String::from_utf8_lossy(&run_c.stderr)
    );
    let run_v: Value = serde_json::from_slice(&run_c.stdout).unwrap();

    let replay_c = Command::new(actua_bin())
        .args([
            "replay",
            "--scene",
            scen_c.to_str().unwrap(),
            "--seed",
            "2026",
            "--steps",
            "100",
            "--format",
            "json",
        ])
        .output()
        .unwrap();
    assert!(
        replay_c.status.success(),
        "replay Scenario C failed: {}",
        String::from_utf8_lossy(&replay_c.stderr)
    );
    let replay_v: Value = serde_json::from_slice(&replay_c.stdout).unwrap();
    assert_eq!(run_v["state_sha256"], replay_v["state_sha256"]);
    assert_eq!(run_v["qpos"], replay_v["qpos"]);
    assert_eq!(run_v["qvel"], replay_v["qvel"]);
    // 7 arm revolute + 2 gripper slide + 7 freejoint (cup) = 16 qpos (Franka Emika Panda)
    assert_eq!(run_v["qpos"].as_array().unwrap().len(), 16);

    // 4. Also verify MJCF robot import (examples/assets/actua_arm6.xml) + torque actuator mode
    let tmp = std::env::temp_dir().join(format!("actua-cli-mjcf-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();
    let mjcf_copy = tmp.join("arm6.xml");
    std::fs::copy(root.join("examples/assets/actua_arm6.xml"), &mjcf_copy).unwrap();
    let mjcf_scene = tmp.join("mjcf_robot.actua");
    std::fs::write(
        &mjcf_scene,
        r#"
world { gravity: -9.81 m/s^2, dt: 2ms, control_rate: 50Hz, seed: 99 }
floor = plane() | mat("concrete")
table = box(1.0m, 0.8m, 0.75m) | static | mat("wood") | on(floor.top, at=(0, 0))
arm = robot("arm6.xml", format="mjcf")
  | on(table.top, at=(-0.2m, 0))
  | groups(arm=["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"], gripper=["finger_left_joint", "finger_right_joint"])
  | pose("home")
  | actuator(group="arm", mode="torque", max_torque=18 N*m)
  | actuator(group="gripper", mode="position", kp=60, kv=6, max_torque=25 N)
cam_wrist = camera(res=(224, 224), fov=65deg, channels=["rgb", "depth"]) | mount(arm.wrist_cam_mount)
"#,
    )
    .unwrap();
    let lint_m = Command::new(actua_bin())
        .args([
            "lint",
            "--strict",
            "--format",
            "json",
            mjcf_scene.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        lint_m.status.success(),
        "MJCF robot lint failed: stdout={} stderr={}",
        String::from_utf8_lossy(&lint_m.stdout),
        String::from_utf8_lossy(&lint_m.stderr)
    );

    // 5. Robot path escaping sandbox must be rejected with PHY-E006 via MCP --root!
    let escape_urdf = root
        .join("examples/assets/actua_arm6.urdf")
        .to_string_lossy()
        .replace('\\', "/");
    let escape_dsl = format!(
        "world {{ gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }}\nfloor = plane() | mat(\"concrete\")\narm = robot(\"{escape_urdf}\", format=\"urdf\")\n"
    );
    let mut mcp = Command::new(actua_bin())
        .args(["mcp", "--root", tmp.to_str().unwrap()])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = mcp.stdin.as_mut().unwrap();
        let req = json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": { "name": "define", "arguments": { "code": escape_dsl, "strict": true } }
        });
        writeln!(stdin, "{}", serde_json::to_string(&req).unwrap()).unwrap();
    }
    let out = mcp.wait_with_output().unwrap();
    let resp: Value = serde_json::from_slice(&out.stdout).unwrap();
    let def_payload: Value =
        serde_json::from_str(resp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(def_payload["committed"], false);
    assert_eq!(def_payload["rolled_back"], true);
    assert!(
        def_payload["lints"]
            .as_array()
            .unwrap()
            .iter()
            .any(|d| d["code"] == "PHY-E006"),
        "expected PHY-E006 for robot path outside --root sandbox, got {}",
        def_payload
    );

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn p2_1_subcommand_help_exits_zero_and_bridge_max_connections_exits_cleanly() {
    for sub in [
        "eval",
        "lint",
        "run",
        "replay",
        "export",
        "serve",
        "mcp",
        "bridge",
        "rollout",
        "depth-fixture",
    ] {
        let out = Command::new(actua_bin())
            .args([sub, "--help"])
            .output()
            .expect("run subcommand --help");
        assert!(
            out.status.success(),
            "actua {sub} --help must exit 0, got {:?} stderr={}",
            out.status.code(),
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains("usage:"),
            "actua {sub} --help should print usage text, got: {stdout}"
        );
    }

    // Verify `actua bridge --max-connections 1` exits cleanly after serving 1 connection
    let root = workspace_root();
    let sc = root.join("examples/scenario_c_grasp.actua");
    let mut child = Command::new(actua_bin())
        .args([
            "bridge",
            sc.to_str().unwrap(),
            "--tcp",
            "127.0.0.1:0",
            "--max-connections",
            "1",
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn actua bridge");

    let stdout = child.stdout.take().unwrap();
    let mut reader = std::io::BufReader::new(stdout);
    let mut ready_line = String::new();
    std::io::BufRead::read_line(&mut reader, &mut ready_line).unwrap();
    let ready: Value = serde_json::from_str(&ready_line)
        .unwrap_or_else(|e| panic!("invalid bridge ready JSON '{ready_line}': {e}"));
    let endpoint = ready["endpoint"].as_str().expect("endpoint");

    // Open and immediately close 1 TCP connection
    let stream = std::net::TcpStream::connect(endpoint).expect("connect to actua bridge");
    drop(stream);

    // Process MUST exit cleanly on its own (status 0) within 5 seconds
    let start = std::time::Instant::now();
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            assert!(
                status.success(),
                "actua bridge --max-connections 1 must exit 0, got {:?}",
                status.code()
            );
            break;
        }
        assert!(
            start.elapsed().as_secs() < 5,
            "actua bridge --max-connections 1 hung instead of exiting cleanly"
        );
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
}

#[test]
fn cli_m3_export_actuabundle_isolated_offline_replay_and_takeover_trace() {
    let root = workspace_root();
    let sc = root.join("examples/scenario_c_grasp.actua");
    let tmp = std::env::temp_dir().join(format!("actua-cli-m3-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    let iso_dir = tmp.join("isolated_offline");
    std::fs::create_dir_all(&iso_dir).unwrap();

    // 1. Export deterministic ZIP `.actuabundle` with adversarial virtual spring drag
    let bundle_orig = tmp.join("sc_drag.actuabundle");
    let exp_out = Command::new(actua_bin())
        .args([
            "export",
            sc.to_str().unwrap(),
            "--steps",
            "120",
            "--adversarial-demo",
            "--format",
            "actuabundle",
            "--out",
            bundle_orig.to_str().unwrap(),
        ])
        .output()
        .expect("run actua export");
    assert!(
        exp_out.status.success(),
        "actua export failed: stderr={}",
        String::from_utf8_lossy(&exp_out.stderr)
    );
    let exp_json: Value = serde_json::from_slice(&exp_out.stdout).unwrap();
    assert_eq!(exp_json["ok"], true);
    assert_eq!(exp_json["interventions"], 1);
    let exp_digests = exp_json["step_digests"]
        .as_array()
        .expect("actua export JSON must include non-empty step_digests");
    assert!(
        !exp_digests.is_empty(),
        "actua export step_digests must not be empty"
    );
    let expected_state_sha = exp_json["state_sha256"].as_str().unwrap().to_string();
    let expected_traj_sha = exp_json["trajectory_sha256"].as_str().unwrap().to_string();

    // 2. Copy `.actuabundle` into an isolated empty directory (zero external URDF/OBJ files!)
    //    and run offline `actua replay --bundle <isolated> --format json`
    let bundle_iso = iso_dir.join("offline_copy.actuabundle");
    std::fs::copy(&bundle_orig, &bundle_iso).unwrap();
    let rep_out = Command::new(actua_bin())
        .current_dir(&iso_dir)
        .args([
            "replay",
            "--bundle",
            bundle_iso.to_str().unwrap(),
            "--format",
            "json",
        ])
        .output()
        .expect("run actua replay --bundle");
    assert!(
        rep_out.status.success(),
        "offline actua replay --bundle failed: stderr={}",
        String::from_utf8_lossy(&rep_out.stderr)
    );
    let rep_json: Value = serde_json::from_slice(&rep_out.stdout).unwrap();
    assert_eq!(rep_json["bit_exact"], true);
    assert_eq!(rep_json["max_linf_error"], 0.0);
    assert_eq!(rep_json["max_body_pos_error_m"], 0.0);
    assert_eq!(rep_json["max_qpos_error"], 0.0);
    assert_eq!(rep_json["state_sha256"], expected_state_sha);
    assert_eq!(rep_json["trajectory_sha256"], expected_traj_sha);

    // 3. Run `actua rollout --simulate-handoff --takeover-trace <path>` on Scenario C
    let trace_path = tmp.join("takeover_trace.json");
    let tr_out = Command::new(actua_bin())
        .args([
            "rollout",
            sc.to_str().unwrap(),
            "--simulate-handoff",
            "--takeover-trace",
            trace_path.to_str().unwrap(),
        ])
        .output()
        .expect("run actua rollout --takeover-trace");
    assert!(
        tr_out.status.success(),
        "actua rollout --takeover-trace failed: stderr={}",
        String::from_utf8_lossy(&tr_out.stderr)
    );
    let trace: Value =
        serde_json::from_str(&std::fs::read_to_string(&trace_path).unwrap()).unwrap();
    assert_eq!(trace["dof"], 7);
    assert_eq!(trace["handoff_config"]["blend_duration_ms"], 200.0);
    assert!(trace["ctrl_events"]
        .as_array()
        .unwrap()
        .iter()
        .any(|e| e["new_state"] == "HANDOFF_BLENDING" && e["reset_action_chunk"] == true));
    assert!(trace["steps"].as_array().unwrap().len() >= 600);

    // 4. Export LeRobot v2 (with --simulate-handoff --include-cameras) and RLDS datasets
    let lr_out_dir = tmp.join("lerobot_sc");
    let lr_cmd = Command::new(actua_bin())
        .args([
            "export",
            sc.to_str().unwrap(),
            "--steps",
            "300",
            "--simulate-handoff",
            "--include-cameras",
            "--format",
            "lerobot",
            "--output",
            lr_out_dir.to_str().unwrap(),
        ])
        .output()
        .expect("run actua export lerobot");
    assert!(
        lr_cmd.status.success(),
        "actua export lerobot failed: stderr={}",
        String::from_utf8_lossy(&lr_cmd.stderr)
    );
    let lr_json: Value = serde_json::from_slice(&lr_cmd.stdout).unwrap();
    assert_eq!(lr_json["ok"], true);
    assert_eq!(lr_json["format"], "lerobot");
    assert!(lr_json["episode_steps"].as_u64().unwrap() >= 30);
    assert!(lr_json["human_intervention_steps"].as_u64().unwrap() > 0);
    assert_eq!(lr_json["cameras_included"], true);
    assert_eq!(lr_json["sha256"].as_str().unwrap().len(), 64);
    assert!(lr_out_dir
        .join("data/chunk-000/episode_000000.parquet")
        .exists());
    assert!(lr_out_dir
        .join("images/observation.images.cam_wrist/episode_000000/frame_000000.png")
        .exists());

    let rlds_out_dir = tmp.join("rlds_sc");
    let rlds_cmd = Command::new(actua_bin())
        .args([
            "export",
            sc.to_str().unwrap(),
            "--steps",
            "300",
            "--simulate-handoff",
            "--format",
            "rlds",
            "--output",
            rlds_out_dir.to_str().unwrap(),
        ])
        .output()
        .expect("run actua export rlds");
    assert!(
        rlds_cmd.status.success(),
        "actua export rlds failed: stderr={}",
        String::from_utf8_lossy(&rlds_cmd.stderr)
    );
    let rlds_json: Value = serde_json::from_slice(&rlds_cmd.stdout).unwrap();
    assert_eq!(rlds_json["ok"], true);
    assert_eq!(rlds_json["format"], "rlds");
    assert!(rlds_json["human_intervention_steps"].as_u64().unwrap() > 0);
    assert!(rlds_out_dir.join("dataset_info.json").exists());
    assert!(rlds_out_dir.join("episodes/episode_000000.jsonl").exists());

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn v02_universal_loader_and_fetch_robot_cli() {
    let root = workspace_root();

    // 1. `actua fetch-robot --list` lists all 4 pinned Apache-2.0 robots
    let list_out = Command::new(actua_bin())
        .args(["fetch-robot", "--list"])
        .output()
        .expect("run actua fetch-robot --list");
    assert!(
        list_out.status.success(),
        "fetch-robot --list failed: {}",
        String::from_utf8_lossy(&list_out.stderr)
    );
    let list_stdout = String::from_utf8_lossy(&list_out.stdout);
    for name in [
        "franka_emika_panda",
        "universal_robots_ur5e",
        "robotstudio_so101",
        "trs_so_arm100",
    ] {
        assert!(
            list_stdout.contains(name),
            "expected '{name}' in fetch-robot --list output:\n{list_stdout}"
        );
    }

    // 2. Direct zero-boilerplate `actua eval` on Franka Panda MJCF
    let panda = root.join("examples/robots/franka_emika_panda/panda.xml");
    let eval_panda = Command::new(actua_bin())
        .args(["eval", panda.to_str().unwrap(), "--json"])
        .output()
        .expect("run actua eval panda.xml");
    assert!(
        eval_panda.status.success(),
        "actua eval panda.xml failed: stderr={}",
        String::from_utf8_lossy(&eval_panda.stderr)
    );
    let panda_json: Value = serde_json::from_slice(&eval_panda.stdout).unwrap();
    assert!(
        panda_json["entities"].as_array().unwrap().len() >= 2,
        "expected floor + robot entities from auto-staged panda.xml"
    );

    // 3. Direct zero-boilerplate `actua eval` on official SO-ARM100 ROS URDF
    let urdf = root.join("examples/robots/trs_so_arm100/so100.urdf");
    let eval_urdf = Command::new(actua_bin())
        .args(["eval", urdf.to_str().unwrap(), "--json"])
        .output()
        .expect("run actua eval so100.urdf");
    assert!(
        eval_urdf.status.success(),
        "actua eval so100.urdf failed: stderr={}",
        String::from_utf8_lossy(&eval_urdf.stderr)
    );

    // 4. Direct zero-boilerplate `actua run` on watertight ISO flange STL (copied to tmp to keep examples/ clean)
    let tmp = std::env::temp_dir().join(format!("actua_v02_cli_stl_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();
    let stl_copy = tmp.join("iso_flange_bracket.stl");
    std::fs::copy(
        root.join("examples/assets/iso_flange_bracket.stl"),
        &stl_copy,
    )
    .unwrap();
    let run_stl = Command::new(actua_bin())
        .args([
            "run",
            stl_copy.to_str().unwrap(),
            "--steps",
            "100",
            "--format",
            "json",
        ])
        .output()
        .expect("run actua run iso_flange_bracket.stl");
    assert!(
        run_stl.status.success(),
        "actua run iso_flange_bracket.stl failed: stderr={}",
        String::from_utf8_lossy(&run_stl.stderr)
    );
    let stl_json: Value = serde_json::from_slice(&run_stl.stdout).unwrap();
    assert_eq!(stl_json["steps"], 100);

    // 5. `actua render` on real Franka Panda, SO-ARM100 URDF, and Scenario C (valid non-blank PNGs)
    for (label, rel) in [
        ("panda", "examples/robots/franka_emika_panda/panda.xml"),
        ("so100_urdf", "examples/robots/trs_so_arm100/so100.urdf"),
        ("scenario_c", "examples/scenario_c_grasp.actua"),
    ] {
        let out_png = tmp.join(format!("{label}_4view.png"));
        let r = Command::new(actua_bin())
            .args([
                "render",
                root.join(rel).to_str().unwrap(),
                "--output",
                out_png.to_str().unwrap(),
                "--width",
                "640",
                "--height",
                "480",
                "--format",
                "json",
            ])
            .output()
            .expect("run actua render");
        assert!(
            r.status.success(),
            "actua render {rel} failed: stderr={}",
            String::from_utf8_lossy(&r.stderr)
        );
        let rv: Value = serde_json::from_slice(&r.stdout).unwrap();
        assert_eq!(rv["ok"], true);
        assert_eq!(rv["width"], 640);
        assert_eq!(rv["height"], 480);
        assert!(rv["meshes"].as_u64().unwrap() >= 10);
        let png_bytes = std::fs::read(&out_png).unwrap();
        assert_eq!(&png_bytes[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(png_bytes.len() > 2000);
    }

    // 6. P1-3: `actua render` on standalone MJCF containing `<geom type="plane"/>` renders non-empty scene
    {
        let standalone_xml = tmp.join("standalone_plane_scene.xml");
        std::fs::write(
            &standalone_xml,
            r#"<mujoco model="standalone_cli_render">
  <worldbody>
    <geom name="ground" type="plane" size="2 2 0.1" rgba="0.45 0.45 0.45 1"/>
    <body name="crate" pos="0 0 0.25">
      <freejoint/>
      <geom name="crate_box" type="box" size="0.15 0.15 0.15" mass="1.0" rgba="0.8 0.4 0.1 1"/>
    </body>
  </worldbody>
</mujoco>"#,
        )
        .unwrap();
        let out_png = tmp.join("standalone_render.png");
        let r = Command::new(actua_bin())
            .args([
                "render",
                standalone_xml.to_str().unwrap(),
                "--output",
                out_png.to_str().unwrap(),
                "--width",
                "320",
                "--height",
                "240",
                "--view",
                "iso",
                "--format",
                "json",
            ])
            .output()
            .expect("run actua render on standalone MJCF");
        assert!(
            r.status.success(),
            "actua render standalone MJCF failed: {}",
            String::from_utf8_lossy(&r.stderr)
        );
        let rv: Value = serde_json::from_slice(&r.stdout).unwrap();
        assert_eq!(rv["ok"], true);
        assert!(
            rv["visual_geoms"].as_u64().unwrap() >= 2,
            "standalone MJCF must render ground + crate (visual_geoms >= 2), got {rv}"
        );
        let png_bytes = std::fs::read(&out_png).unwrap();
        assert_eq!(&png_bytes[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(png_bytes.len() > 1000);
    }

    // 7. Strict lint (0 errors) on all 5 official v0.2 examples
    for rel in [
        "examples/scenario_a_ramp.actua",
        "examples/scenario_b_bracket.actua",
        "examples/scenario_c_grasp.actua",
        "examples/scenario_c_so_arm100.actua",
        "examples/scenario_c_so100_urdf.actua",
    ] {
        let l = Command::new(actua_bin())
            .args([
                "lint",
                "--strict",
                "--format",
                "json",
                root.join(rel).to_str().unwrap(),
            ])
            .output()
            .expect("run actua lint --strict");
        assert!(
            l.status.success(),
            "actua lint --strict {rel} failed: stdout={} stderr={}",
            String::from_utf8_lossy(&l.stdout),
            String::from_utf8_lossy(&l.stderr)
        );
    }

    let _ = std::fs::remove_dir_all(&tmp);
}
