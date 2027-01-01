// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-mcp`: Minimal 5-primitive stdio MCP Server (`define`, `simulate`, `observe`,
//! `intervene`, `export`) with `< 1,000 o200k` token schema budget and strict `--root` sandbox.

pub mod sandbox;
pub mod schema;
pub mod server;
pub mod session;

pub use sandbox::{Sandbox, SandboxError};
pub use schema::{dsl_spec_resource_text, resources_list_payload, tools_list_payload};
pub use server::{handle_jsonrpc_line, run_stdio_server, serve_io, MAX_FRAME_BYTES};
pub use session::{McpSession, ToolError, ToolOutput};

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};
    use std::io::Cursor;

    const SCENARIO_A: &str = r#"
world {
  gravity: -9.81 m/s^2
  dt: 2ms
  integrator: "rk4"
  seed: 42
}
floor = plane() | mat("concrete")
ramp = ramp(length=1.6m, width=0.4m, angle=25deg) | static | mat("wood", mu=0.15) | on(floor.top, at=(0, 0))
bumper = box(0.04m, 0.40m, 0.12m) | static | mat("rubber", restitution=0.65) | mount(ramp.bottom_edge, offset=(0.02m, 0, 0.06m))
slider = box(0.12m, 0.10m, 0.08m) | mat("aluminum", mu=0.15) | mass(0.5kg) | on(ramp.slope, along=0.20m)
goal hit_bumper: contact(slider, bumper)
goal settled: speed(slider) < 0.01 m/s hold(0.5s)
"#;

    #[test]
    fn tools_list_has_exact_five_primitives_under_token_budget() {
        let payload = tools_list_payload();
        let tools = payload["tools"].as_array().unwrap();
        let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(
            names,
            vec!["define", "simulate", "observe", "intervene", "export"]
        );

        let serialized = serde_json::to_string(&payload).unwrap();
        // Conservative upper bound: 3,200 bytes (~800 o200k tokens; exact tiktoken verified in gate)
        assert!(
            serialized.len() < 3200,
            "tools/list schema too large ({} bytes), risks exceeding 1,000 o200k tokens",
            serialized.len()
        );
    }

    #[test]
    fn full_stdio_mcp_session_end_to_end() {
        let tmp = std::env::temp_dir().join(format!("actua-mcp-e2e-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        let sb = Sandbox::new(vec![tmp.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        let requests = vec![
            json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }),
            json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
            json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }),
            json!({
                "jsonrpc": "2.0", "id": 3, "method": "tools/call",
                "params": { "name": "define", "arguments": { "code": SCENARIO_A } }
            }),
            json!({
                "jsonrpc": "2.0", "id": 4, "method": "tools/call",
                "params": { "name": "simulate", "arguments": { "duration_s": 0.6 } }
            }),
            json!({
                "jsonrpc": "2.0", "id": 5, "method": "tools/call",
                "params": { "name": "observe", "arguments": { "detail": "summary", "render": { "views": ["4view"], "inline": true } } }
            }),
            json!({
                "jsonrpc": "2.0", "id": 6, "method": "tools/call",
                "params": { "name": "intervene", "arguments": { "action": "fork", "target_branch": "alt" } }
            }),
            json!({
                "jsonrpc": "2.0", "id": 7, "method": "tools/call",
                "params": { "name": "export", "arguments": { "format": "actuabundle", "out": "out/run.actuabundle" } }
            }),
            json!({
                "jsonrpc": "2.0", "id": 8, "method": "tools/call",
                "params": { "name": "export", "arguments": { "format": "json", "out": "../escape.json" } }
            }),
        ];

        let mut input = String::new();
        for r in &requests {
            input.push_str(&serde_json::to_string(r).unwrap());
            input.push('\n');
        }
        let mut out_buf = Vec::new();
        serve_io(&mut session, Cursor::new(input.as_bytes()), &mut out_buf).unwrap();

        let lines: Vec<Value> = std::str::from_utf8(&out_buf)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        // 8 responses (notification emits none)
        assert_eq!(lines.len(), 8);

        // id=3 define committed
        let def_txt: Value =
            serde_json::from_str(lines[2]["result"]["content"][0]["text"].as_str().unwrap())
                .unwrap();
        assert_eq!(def_txt["committed"], true);

        // id=5 observe summary + inline 4-view PNG
        let obs_content = lines[4]["result"]["content"].as_array().unwrap();
        assert_eq!(obs_content.len(), 2);
        assert_eq!(obs_content[1]["type"], "image");
        assert_eq!(obs_content[1]["mimeType"], "image/png");

        // id=7 export succeeded inside sandbox
        assert!(tmp.join("out/run.actuabundle").exists());

        // id=8 sandbox escape returned isError=true
        assert_eq!(lines[7]["result"]["isError"], true);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn simulate_until_stops_early_and_unknown_goal_is_false() {
        let tmp = std::env::temp_dir().join(format!("actua-mcp-until-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        let sb = Sandbox::new(vec![tmp.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        let dsl = format!(
            "{SCENARIO_A}\ngoal bogus_unknown: mysterious_metric(slider) < 1.0\ngoal wrong_pair: contact(slider, floor)\n"
        );
        let def = session
            .dispatch_tool("define", &json!({ "code": dsl }))
            .unwrap();
        assert_eq!(def.json["committed"], true);

        // Simulate up to 3.0s (1500 steps) but stop as soon as hit_bumper triggers
        let sim = session
            .dispatch_tool(
                "simulate",
                &json!({ "duration_s": 3.0, "until": ["hit_bumper"] }),
            )
            .unwrap();
        let sim_v = &sim.json;
        assert_eq!(sim_v["status"], "stopped_until");
        let run0 = &sim_v["runs"][0];
        assert!(
            run0["stop_reason"]
                .as_str()
                .unwrap_or("")
                .starts_with("until:"),
            "expected until stop_reason, got {sim_v}"
        );
        let steps_exec = run0["steps_executed"].as_u64().unwrap();
        assert!(
            steps_exec < 1500,
            "expected early stop before 1500 steps, executed {steps_exec}"
        );
        assert_eq!(run0["goals"]["hit_bumper"], true);
        assert_eq!(
            run0["goals"]["bogus_unknown"], false,
            "unknown goal predicate must evaluate to false"
        );
        assert_eq!(
            run0["goals"]["wrong_pair"], false,
            "wrong contact pair must evaluate to false"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn cherry_pick_fork_at_step_multi_root_and_invalid_quat() {
        let base = std::env::temp_dir().join(format!("actua-mcp-reg-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let root1 = base.join("root1");
        let root2 = base.join("root2");
        std::fs::create_dir_all(&root1).unwrap();
        std::fs::create_dir_all(&root2).unwrap();

        // Write a tiny valid ASCII STL cube into root2 (second configured --root)
        let stl_cube = r#"solid cube
facet normal 0 0 -1
 outer loop
  vertex 0 0 0
  vertex 0.1 0.1 0
  vertex 0.1 0 0
 endloop
endfacet
facet normal 0 0 -1
 outer loop
  vertex 0 0 0
  vertex 0 0.1 0
  vertex 0.1 0.1 0
 endloop
endfacet
facet normal 0 0 1
 outer loop
  vertex 0 0 0.1
  vertex 0.1 0 0.1
  vertex 0.1 0.1 0.1
 endloop
endfacet
facet normal 0 0 1
 outer loop
  vertex 0 0 0.1
  vertex 0.1 0.1 0.1
  vertex 0 0.1 0.1
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex 0 0 0
  vertex 0.1 0 0
  vertex 0.1 0 0.1
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex 0 0 0
  vertex 0.1 0 0.1
  vertex 0 0 0.1
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex 0 0.1 0
  vertex 0.1 0.1 0.1
  vertex 0.1 0.1 0
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex 0 0.1 0
  vertex 0 0.1 0.1
  vertex 0.1 0.1 0.1
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex 0 0 0
  vertex 0 0 0.1
  vertex 0 0.1 0.1
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex 0 0 0
  vertex 0 0.1 0.1
  vertex 0 0.1 0
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.1 0 0
  vertex 0.1 0.1 0.1
  vertex 0.1 0 0.1
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.1 0 0
  vertex 0.1 0.1 0
  vertex 0.1 0.1 0.1
 endloop
endfacet
endsolid cube
"#;
        std::fs::write(root2.join("cube.stl"), stl_cube).unwrap();

        let sb = Sandbox::new(vec![root1.clone(), root2.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        // Multi-root: mesh("cube.stl") lives in root2, not root1
        let mesh_dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, seed: 7 }
floor = plane() | mat("concrete")
part = mesh("cube.stl") | mat("aluminum") | at(0, 0, 0.2m)
"#;
        let def_mesh = session
            .dispatch_tool("define", &json!({ "code": mesh_dsl }))
            .unwrap();
        assert_eq!(
            def_mesh.json["committed"], true,
            "multi-root mesh define failed: {}",
            def_mesh.json
        );

        // Now define Scenario A, run 50 steps, fork at intermediate step 20
        session
            .dispatch_tool("define", &json!({ "code": SCENARIO_A }))
            .unwrap();
        session
            .dispatch_tool("simulate", &json!({ "duration_s": 0.1 }))
            .unwrap();

        let fork_out = session
            .dispatch_tool(
                "intervene",
                &json!({ "action": "fork", "branch": "main", "target_branch": "mid_fork", "at_step": 20 }),
            )
            .unwrap();
        assert_eq!(fork_out.json["at_step"], 20);

        // Apply impulse on mid_fork so it has an event to cherry-pick
        session
            .dispatch_tool(
                "intervene",
                &json!({
                    "action": "apply_impulse",
                    "branch": "mid_fork",
                    "entity": "slider",
                    "params": { "force": [2.0, 0.0, 0.0] }
                }),
            )
            .unwrap();

        // Cherry-pick mid_fork onto main into new branch "picked", then simulate & observe on "picked"
        let cp_out = session
            .dispatch_tool(
                "intervene",
                &json!({
                    "action": "cherry_pick",
                    "branch": "mid_fork",
                    "target_branch": "main",
                    "params": { "new_branch": "picked" }
                }),
            )
            .unwrap();
        assert_eq!(cp_out.json["new_branch"], "picked");

        let sim_picked = session
            .dispatch_tool(
                "simulate",
                &json!({ "branch": "picked", "duration_s": 0.05 }),
            )
            .unwrap();
        assert_eq!(sim_picked.json["runs"][0]["branch"], "picked");

        let obs_picked = session
            .dispatch_tool(
                "observe",
                &json!({ "branch": "picked", "detail": "summary" }),
            )
            .unwrap();
        assert_eq!(obs_picked.json["branch"], "picked");

        // Invalid zero-norm quaternion on set_pose must be rejected cleanly
        let bad_quat = session.dispatch_tool(
            "intervene",
            &json!({
                "action": "set_pose",
                "branch": "picked",
                "entity": "slider",
                "params": {
                    "pos": [0.0, 0.0, 0.5],
                    "quat": [0.0, 0.0, 0.0, 0.0]
                }
            }),
        );
        assert!(bad_quat.is_err(), "zero-norm quaternion must be rejected");

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn secondary_root_mesh_on_table_top_grounds_exact_resting_z_and_sweep() {
        let base =
            std::env::temp_dir().join(format!("actua-mcp-multiroot-z-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let root1 = base.join("primary_root");
        let root2 = base.join("secondary_root");
        std::fs::create_dir_all(&root1).unwrap();
        std::fs::create_dir_all(&root2).unwrap();

        // Asymmetric centered OBJ box with z in [-0.04, +0.06] in the SECONDARY --root!
        // If Pass 3 did not load the mesh before solving `on(table.top)`, bottom_extent would be 0.0
        // and the box would penetrate `table` by 40mm (failing PHY-E001)!
        let obj_box = "\
v -0.05 -0.05 -0.04
v  0.05 -0.05 -0.04
v  0.05  0.05 -0.04
v -0.05  0.05 -0.04
v -0.05 -0.05  0.06
v  0.05 -0.05  0.06
v  0.05  0.05  0.06
v -0.05  0.05  0.06
f 1 3 2
f 1 4 3
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 3 4 8
f 3 8 7
f 1 5 8
f 1 8 4
f 2 3 7
f 2 7 6
";
        std::fs::write(root2.join("offset_part.obj"), obj_box).unwrap();

        let sb = Sandbox::new(vec![root1.clone(), root2.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        let dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, seed: 42 }
param part_mu = 0.4 range(0.1 .. 0.9)
floor = plane() | mat("concrete")
table = box(1.0m, 1.0m, 0.75m) | static | mat("wood") | on(floor.top, at=(0, 0))
part = mesh("offset_part.obj", unit="m") | mat("aluminum", mu=part_mu) | on(table.top)
"#;
        let def = session
            .dispatch_tool("define", &json!({ "code": dsl, "strict": true }))
            .unwrap();
        assert_eq!(
            def.json["committed"], true,
            "secondary-root mesh with zero-offset on(table.top) must ground cleanly without PHY-E001: {}",
            def.json
        );
        assert_eq!(def.json["rolled_back"], false);

        // Verify exact resting Z height: table.top = 0.7501m, mesh bottom = -0.04m, clearance = 0.0001m -> ~0.7902m
        let obs = session
            .dispatch_tool("observe", &json!({ "detail": "state" }))
            .unwrap();
        let bodies = obs.json["bodies"].as_array().unwrap();
        let part_body = bodies.iter().find(|b| b["name"] == "part").unwrap();
        let z = part_body["pos"][2].as_f64().unwrap();
        let expected_z = 0.75 + 0.0001 + 0.04 + 0.0001;
        assert!(
            (z - expected_z).abs() < 1e-3,
            "expected exact grounded Z ~{expected_z:.4}m, got {z:.4}m"
        );

        // Also verify `simulate` sweep resolves the secondary-root mesh cleanly!
        let sweep = session
            .dispatch_tool(
                "simulate",
                &json!({
                    "steps": 10,
                    "sweep": [
                        { "branch": "sw_lo", "params": { "part_mu": 0.2 } },
                        { "branch": "sw_hi", "params": { "part_mu": 0.8 } }
                    ]
                }),
            )
            .unwrap();
        assert_eq!(sweep.json["status"], "completed");
        assert_eq!(sweep.json["runs"].as_array().unwrap().len(), 2);

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn p0_1_p1_1_p2_1_mcp_blocks_nested_robot_xml_escapes_nul_bytes_and_invalid_files() {
        let base = std::env::temp_dir().join(format!("actua-mcp-robot-sec-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let root = base.join("root");
        let outside = base.join("outside");
        std::fs::create_dir_all(root.join("meshes")).unwrap();
        std::fs::create_dir_all(&outside).unwrap();

        let tiny_obj = "\
v 0 0 0
v 0.1 0 0
v 0 0.1 0
v 0 0 0.1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
";
        std::fs::write(outside.join("secret.xml"), "<mujoco><worldbody/></mujoco>").unwrap();
        std::fs::write(outside.join("mug.obj"), tiny_obj).unwrap();
        std::fs::write(root.join("meshes/ok.obj"), tiny_obj).unwrap();

        // Prepare malicious robot XML files strictly INSIDE --root
        std::fs::write(
            root.join("inc_passwd.xml"),
            "<mujoco><include file=\"/etc/passwd\"/><worldbody/></mujoco>",
        )
        .unwrap();
        std::fs::write(
            root.join("inc_outside.xml"),
            format!(
                "<mujoco><include file=\"{}\"/><worldbody/></mujoco>",
                outside.join("secret.xml").display()
            ),
        )
        .unwrap();
        std::fs::write(
            root.join("mesh_outside.urdf"),
            format!(
                "<robot name=\"r\"><link name=\"l\"><visual><geometry><mesh filename=\"{}\"/></geometry></visual></link></robot>",
                outside.join("mug.obj").display()
            ),
        )
        .unwrap();
        std::fs::write(
            root.join("xxe.xml"),
            "<!DOCTYPE foo [ <!ENTITY x SYSTEM \"file:///etc/passwd\"> ]><mujoco><worldbody/></mujoco>",
        )
        .unwrap();
        std::fs::create_dir_all(root.join("is_a_dir")).unwrap();
        std::fs::write(root.join("bad_utf8.xml"), [0xFFu8, 0xFE, 0x80]).unwrap();

        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(outside.join("mug.obj"), root.join("sym_mug.obj")).unwrap();
            std::fs::write(
                root.join("sym_mesh.xml"),
                "<mujoco><asset><mesh name=\"m\" file=\"sym_mug.obj\"/></asset><worldbody/></mujoco>",
            )
            .unwrap();
        }

        // Valid robot XML with nested <include> + <mesh> strictly INSIDE --root
        std::fs::write(
            root.join("sub_link.xml"),
            r#"<mujocoinclude>
  <asset><mesh name="ok_mesh" file="meshes/ok.obj"/></asset>
  <worldbody>
    <body name="base_link" pos="0 0 0.2">
      <joint name="j0" type="hinge" axis="0 0 1" range="-1.5 1.5"/>
      <geom name="ok_geom" type="mesh" mesh="ok_mesh" mass="0.5"/>
    </body>
  </worldbody>
</mujocoinclude>"#,
        )
        .unwrap();
        std::fs::write(
            root.join("valid_nested.xml"),
            "<mujoco><include file=\"sub_link.xml\"/></mujoco>",
        )
        .unwrap();

        let sb = Sandbox::new(vec![root.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        let evil_cases: &[(&str, &str)] = &[
            ("inc_passwd.xml", "mjcf"),
            ("inc_outside.xml", "mjcf"),
            ("mesh_outside.urdf", "urdf"),
            ("xxe.xml", "mjcf"),
            ("is_a_dir", "mjcf"),
            ("bad_utf8.xml", "mjcf"),
            #[cfg(unix)]
            ("sym_mesh.xml", "mjcf"),
        ];

        for (fname, fmt) in evil_cases {
            let dsl = format!(
                "world {{ gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }}\nfloor = plane() | mat(\"concrete\")\narm = robot(\"{fname}\", format=\"{fmt}\")\n"
            );
            let res = session
                .dispatch_tool("define", &json!({ "code": dsl, "strict": true }))
                .unwrap();
            assert_eq!(
                res.json["committed"], false,
                "malicious/invalid robot '{fname}' must NOT commit: {}",
                res.json
            );
            assert_eq!(res.json["rolled_back"], true);
            assert!(
                res.json["lints"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|d| d["code"] == "PHY-E006"),
                "expected PHY-E006 for '{fname}', got {}",
                res.json
            );
        }

        // P1-1: DSL containing NUL byte in ee(site=...) must return clean rollback, never panic!
        let nul_dsl = "world { gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }\nfloor = plane() | mat(\"concrete\")\narm = robot(\"builtin://actua_arm6\", format=\"mjcf\") | ee(site=\"ee\0evil\")\n";
        let nul_res = session
            .dispatch_tool("define", &json!({ "code": nul_dsl, "strict": true }))
            .unwrap();
        assert_eq!(nul_res.json["committed"], false);
        assert_eq!(nul_res.json["rolled_back"], true);

        // Valid nested <include> + <mesh> inside --root commits cleanly via VFS!
        let ok_dsl = "world { gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }\nfloor = plane() | mat(\"concrete\")\narm = robot(\"valid_nested.xml\", format=\"mjcf\") | at(0, 0, 0.2m)\n";
        let ok_res = session
            .dispatch_tool("define", &json!({ "code": ok_dsl, "strict": true }))
            .unwrap();
        assert_eq!(
            ok_res.json["committed"], true,
            "valid nested robot inside --root must commit cleanly via VFS: {}",
            ok_res.json
        );

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn scenario_c_embodied_observe_summary_reports_metrics_compactly() {
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let examples_dir = repo_root.join("examples");
        let sc_src = std::fs::read_to_string(examples_dir.join("scenario_c_grasp.actua")).unwrap();
        let sb = Sandbox::new(vec![examples_dir]).unwrap();
        let mut session = McpSession::new(sb);

        let def = session
            .dispatch_tool("define", &json!({ "code": sc_src, "strict": true }))
            .unwrap();
        assert_eq!(
            def.json["committed"], true,
            "Scenario C define: {}",
            def.json
        );

        let sim = session
            .dispatch_tool("simulate", &json!({ "steps": 50 }))
            .unwrap();
        assert_eq!(sim.json["status"], "completed");

        let obs = session
            .dispatch_tool("observe", &json!({ "detail": "summary" }))
            .unwrap();
        let emb = &obs.json["embodied"];
        assert!(
            emb.is_object(),
            "expected embodied metrics block: {}",
            obs.json
        );
        assert!(emb["grasp_slip_detected"].is_boolean());
        assert!(emb["ee_pos_err_m"].as_f64().unwrap() >= 0.0);
        assert!(emb["ee_rot_err_rad"].as_f64().unwrap() >= 0.0);
        assert!(emb["torque_saturation_pct"].as_f64().unwrap() >= 0.0);
        assert!(emb["saturated_joints"].is_array());
        let progress = emb["stage_progress"].as_f64().unwrap();
        assert!((0.0..=1.0).contains(&progress));
        assert!(emb["stages"]["grasped"].is_boolean());
        assert!(emb["stages"]["lifted"].is_boolean());
        assert!(emb["stages"]["placed"].is_boolean());
        // Raw intermediate robot link bodies must be omitted from summary final_states to stay lean
        let fs_map = obs.json["final_states"].as_object().unwrap();
        assert!(fs_map.contains_key("cup"));
        assert!(!fs_map.contains_key("arm.upper_arm_link"));
    }

    #[test]
    fn m3_mcp_drag_perturb_poll_human_cursor_and_actuabundle_export() {
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let examples_dir = repo_root.join("examples");
        let sc_src = std::fs::read_to_string(examples_dir.join("scenario_c_grasp.actua")).unwrap();
        let out_dir =
            std::env::temp_dir().join(format!("actua-mcp-m3-export-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&out_dir);
        std::fs::create_dir_all(&out_dir).unwrap();

        let sb = Sandbox::new(vec![examples_dir, out_dir.clone()]).unwrap();
        let mut session = McpSession::new(sb);

        let def = session
            .dispatch_tool("define", &json!({ "code": sc_src, "strict": true }))
            .unwrap();
        assert_eq!(def.json["committed"], true);

        session
            .dispatch_tool("simulate", &json!({ "steps": 60 }))
            .unwrap();

        // 1. Apply deterministic virtual spring-damper drag on `cup`
        let drag = session
            .dispatch_tool(
                "intervene",
                &json!({
                    "action": "drag_perturb",
                    "entity": "cup",
                    "params": {
                        "target_pos": [0.20, 0.01, 0.82],
                        "kp": 180.0,
                        "kd": 18.0,
                        "max_force": 15.0,
                        "duration_steps": 25,
                        "actor": "human:web_viewport"
                    }
                }),
            )
            .unwrap();
        assert_eq!(drag.json["action"], "drag_perturb");

        // 2. First poll_human returns compact structured semantic causal diff (< 300 tokens)
        let poll1 = session
            .dispatch_tool("intervene", &json!({ "action": "poll_human" }))
            .unwrap();
        assert_eq!(poll1.json["count"], 1);
        let entries = poll1.json["human_interventions"].as_array().unwrap();
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0]["kind"], "drag_perturb");
        assert_eq!(entries[0]["entity"], "cup");
        assert!(
            entries[0]["delta"]["peak_applied_force_N"]
                .as_f64()
                .unwrap()
                > 0.0
        );
        assert!(entries[0]["causal_impact"]["status"].is_string());
        assert!(
            serde_json::to_string(&poll1.json).unwrap().len() < 700,
            "poll_human payload must stay compact: {}",
            poll1.json
        );

        // 3. Second poll_human advances cursor cleanly -> count == 0
        let poll2 = session
            .dispatch_tool("intervene", &json!({ "action": "poll_human" }))
            .unwrap();
        assert_eq!(poll2.json["count"], 0);
        assert!(poll2.json["human_interventions"]
            .as_array()
            .unwrap()
            .is_empty());

        // 4. Export deterministic ZIP `.actuabundle` strictly inside --root sandbox
        let bundle_file = out_dir.join("mcp_m3_drag.actuabundle");
        let exp = session
            .dispatch_tool(
                "export",
                &json!({
                    "format": "actuabundle",
                    "out": bundle_file.to_str().unwrap()
                }),
            )
            .unwrap();
        assert_eq!(exp.json["format"], "actuabundle");
        assert!(bundle_file.exists());
        let loaded = actua_timeline::ActuaBundle::load_from_path(&bundle_file).unwrap();
        assert!(!loaded.intervention_log.is_empty());
        assert_eq!(
            loaded.trajectory_sha256,
            exp.json["trajectory_sha256"].as_str().unwrap()
        );

        // 5. Export LeRobot v2 and RLDS datasets strictly inside --root sandbox
        let lr_dir = out_dir.join("mcp_lerobot");
        let exp_lr = session
            .dispatch_tool(
                "export",
                &json!({
                    "format": "lerobot",
                    "out": lr_dir.to_str().unwrap(),
                    "include_cameras": false
                }),
            )
            .unwrap();
        assert_eq!(exp_lr.json["exported"], true);
        assert_eq!(exp_lr.json["format"], "lerobot");
        assert!(exp_lr.json["episode_steps"].as_u64().unwrap() > 0);
        // Pure object drag_perturb (POLICY_UNDER_PERTURBATION) is not a robot HUMAN_TAKEOVER/HANDOFF_BLENDING step.
        assert_eq!(exp_lr.json["human_intervention_steps"].as_u64().unwrap(), 0);
        assert_eq!(exp_lr.json["sha256"].as_str().unwrap().len(), 64);
        assert!(lr_dir.join("meta/info.json").exists());
        assert!(lr_dir
            .join("data/chunk-000/episode_000000.parquet")
            .exists());

        let rlds_dir = out_dir.join("mcp_rlds");
        let exp_rlds = session
            .dispatch_tool(
                "export",
                &json!({
                    "format": "rlds",
                    "out": rlds_dir.to_str().unwrap(),
                    "include_cameras": false
                }),
            )
            .unwrap();
        assert_eq!(exp_rlds.json["exported"], true);
        assert_eq!(exp_rlds.json["format"], "rlds");
        assert!(exp_rlds.json["episode_steps"].as_u64().unwrap() > 0);
        assert!(rlds_dir.join("dataset_info.json").exists());
        assert!(rlds_dir.join("episodes/episode_000000.jsonl").exists());

        // 6. Path traversal & absolute escapes outside --root must be rejected by sandbox
        let outside_bundle = std::env::temp_dir().join("actua_escape_evil.actuabundle");
        let bad_exp = session.dispatch_tool(
            "export",
            &json!({ "format": "actuabundle", "out": outside_bundle.to_string_lossy() }),
        );
        assert!(bad_exp.is_err(), "export outside --root must be rejected");
        let bad_exp_unix = session.dispatch_tool(
            "export",
            &json!({ "format": "actuabundle", "out": "/tmp/actua_escape_evil.actuabundle" }),
        );
        assert!(
            bad_exp_unix.is_err(),
            "rooted export outside --root must be rejected on all OSes"
        );
        let bad_lr = session.dispatch_tool(
            "export",
            &json!({ "format": "lerobot", "out": "../../escape_lerobot" }),
        );
        assert!(bad_lr.is_err(), "lerobot export traversal must be rejected");

        let _ = std::fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn v02_mcp_source_file_measure_render_size_and_scene_graph_export_with_sandbox() {
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let out_dir = std::env::temp_dir().join(format!("actua_mcp_v02_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&out_dir);
        std::fs::create_dir_all(&out_dir).unwrap();

        let sandbox = Sandbox::new(vec![repo_root.clone(), out_dir.clone()]).unwrap();
        let mut session = McpSession::new(sandbox);

        // 1. Verify strictly 5 canonical MCP primitives in tools/list
        let tools_payload = crate::schema::tools_list_payload();
        let tool_names: Vec<&str> = tools_payload["tools"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|t| t["name"].as_str())
            .collect();
        assert_eq!(
            tool_names,
            vec!["define", "simulate", "observe", "intervene", "export"]
        );

        // 2. `define.source_file` directly loads Franka Panda inside --root
        let def = session
            .dispatch_tool(
                "define",
                &json!({
                    "source_file": repo_root.join("examples/robots/franka_emika_panda/panda.xml").to_string_lossy(),
                    "strict": false
                }),
            )
            .unwrap();
        assert_eq!(def.json["committed"], true);

        // Reject `define.source_file` outside --root sandbox
        let bad_src = session.dispatch_tool("define", &json!({ "source_file": "/etc/passwd" }));
        assert!(
            bad_src.is_err(),
            "source_file outside --root must be rejected"
        );

        // 3. `define` DSL v0.2 precision assembly (`on_top_of` + `assembly` + `weld`) -> simulate -> `observe(measure=true, render={size:[640,480]})`
        let dsl = r#"
world { gravity: -9.81 m/s^2; dt: 2ms; seed: 7; }
floor = plane() | mat("concrete")
table = box(1.0m, 0.8m, 0.70m) | static | mat("wood") | on_top_of(floor)
assembly "stand" {
  place: on_top_of("table", offset=(-0.20m, 0.0, 0.0))
  static: true
  part base = box(0.20m, 0.20m, 0.02m) | mat("aluminum") | at(0, 0, 0.01m)
  part post = cyl(0.02m, 0.15m) | mat("steel") | on_top_of(base)
}
cup = box(0.07m, 0.07m, 0.09m) | mat("ceramic") | mass(0.3kg) | on_top_of(table, offset=(0.15m, 0.0, 0.0))
"#;
        let def_asm = session
            .dispatch_tool("define", &json!({ "code": dsl, "strict": true }))
            .unwrap();
        assert_eq!(def_asm.json["committed"], true, "got: {}", def_asm.json);

        let sim = session
            .dispatch_tool("simulate", &json!({ "duration_s": 0.5 }))
            .unwrap();
        assert!(!sim.is_error);

        let obs = session
            .dispatch_tool(
                "observe",
                &json!({
                    "detail": "summary",
                    "measure": true,
                    "render": { "views": ["iso"], "size": [320, 240], "inline": true }
                }),
            )
            .unwrap();
        assert!(obs.json["assembly"].is_object(), "expected assembly report");
        let contacts = obs.json["assembly"]["contacts_mm"].as_array().unwrap();
        let clearances = obs.json["assembly"]["min_clearances_mm"]
            .as_array()
            .unwrap();
        let cup_seated_ok = contacts.iter().any(|c| {
            let p = c["pair"].as_array().unwrap();
            p.iter().any(|x| x == "cup") && c["pen_mm"].as_f64().unwrap() < 0.5
        }) || clearances.iter().any(|c| {
            let p = c["pair"].as_array().unwrap();
            p.iter().any(|x| x == "cup")
                && p.iter().any(|x| x == "table")
                && c["gap_mm"].as_f64().unwrap() < 0.5
        });
        assert!(
            cup_seated_ok,
            "expected cup seated on table within < 0.5mm, got {:?}",
            obs.json["assembly"]
        );
        let stability = obs.json["assembly"]["stability"].as_array().unwrap();
        assert!(
            stability
                .iter()
                .any(|s| s["entity"] == "cup" && s["stable"] == true),
            "expected cup stable=true, got {:?}",
            stability
        );
        assert_eq!(obs.images_base64.len(), 1);

        // 4. `export(format="scene_graph")` strictly inside --root sandbox
        let sg_out = out_dir.join("scene_graph.json");
        let exp_sg = session
            .dispatch_tool(
                "export",
                &json!({ "format": "scene_graph", "out": sg_out.to_string_lossy() }),
            )
            .unwrap();
        assert_eq!(exp_sg.json["exported"], true);
        assert_eq!(exp_sg.json["format"], "scene_graph");
        let sg_val: Value =
            serde_json::from_str(&std::fs::read_to_string(&sg_out).unwrap()).unwrap();
        assert_eq!(sg_val["schema_ver"], "0.4.0");
        assert!(sg_val["geoms"].as_array().unwrap().len() >= 4);

        // Reject scene_graph export outside --root
        let bad_sg = session.dispatch_tool(
            "export",
            &json!({ "format": "scene_graph", "out": "/tmp/evil_sg.json" }),
        );
        assert!(bad_sg.is_err());

        let _ = std::fs::remove_dir_all(&out_dir);
    }

    #[test]
    fn p1_3_p1_4_p1_5_standalone_mjcf_atomic_scene_graph_and_strict_render_size() {
        let tmp = std::env::temp_dir().join(format!(
            "actua-mcp-pr20-review-fixes-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();

        // P1-3: Standalone MJCF containing `<geom type="plane"/>` + dynamic `<body name="ball">`
        let standalone_xml = r#"<mujoco model="standalone_scene">
  <option timestep="0.002"/>
  <worldbody>
    <geom name="ground" type="plane" size="2 2 0.1" rgba="0.5 0.5 0.5 1"/>
    <body name="ball" pos="0 0 0.5">
      <freejoint/>
      <geom name="ball_geom" type="sphere" size="0.08" mass="0.5" rgba="0.8 0.2 0.2 1"/>
    </body>
  </worldbody>
</mujoco>"#;
        let xml_path = tmp.join("standalone_scene.xml");
        std::fs::write(&xml_path, standalone_xml).unwrap();

        let sandbox = Sandbox::new(vec![tmp.clone()]).unwrap();
        let mut session = McpSession::new(sandbox);

        let def = session
            .dispatch_tool(
                "define",
                &json!({ "source_file": xml_path.to_string_lossy() }),
            )
            .unwrap();
        assert_eq!(def.json["committed"], true);
        assert!(
            def.json["scene_summary"]["bodies"].as_u64().unwrap() >= 2,
            "standalone MJCF must load real bodies, got {}",
            def.json
        );

        let sim = session
            .dispatch_tool("simulate", &json!({ "steps": 25 }))
            .unwrap();
        assert_eq!(sim.json["status"], "completed");

        // P1-5: Strictly reject invalid `observe.render.size` inputs with InvalidArgs
        for bad_size in [
            json!([0, 512]),
            json!([-64, 64]),
            json!([4096, 512]),
            json!([512]),
            json!([512, 512, 512]),
            json!(["512", 512]),
            json!([256.5, 256]),
            json!([true, 256]),
            json!("gigantic"),
        ] {
            let err = session
                .dispatch_tool(
                    "observe",
                    &json!({
                        "detail": "summary",
                        "render": { "views": ["iso"], "size": bad_size, "inline": true }
                    }),
                )
                .expect_err(&format!("expected InvalidArgs for render.size={bad_size}"));
            assert!(
                matches!(err, ToolError::InvalidArgs(_)),
                "expected ToolError::InvalidArgs for render.size={bad_size}, got {err:?}"
            );
        }

        // Valid `[256, 256]` succeeds cleanly
        let ok_obs = session
            .dispatch_tool(
                "observe",
                &json!({
                    "detail": "summary",
                    "render": { "views": ["iso"], "size": [256, 256], "inline": true }
                }),
            )
            .unwrap();
        assert_eq!(ok_obs.images_base64.len(), 1);

        // P1-4: Atomic scene_graph export + 32 MiB cap guard
        let sg_path = tmp.join("standalone_sg.json");
        let exp = session
            .dispatch_tool(
                "export",
                &json!({ "format": "scene_graph", "out": sg_path.to_string_lossy() }),
            )
            .unwrap();
        assert_eq!(exp.json["exported"], true);
        let sg_val: Value =
            serde_json::from_str(&std::fs::read_to_string(&sg_path).unwrap()).unwrap();
        assert!(sg_val["geoms"].as_array().unwrap().len() >= 2);
        // No leftover temp files in directory
        for entry in std::fs::read_dir(&tmp).unwrap() {
            let name = entry.unwrap().file_name().to_string_lossy().to_string();
            assert!(
                !name.starts_with(".actua_sg_tmp_"),
                "temp file leaked: {name}"
            );
        }

        // Oversized payload rejected cleanly by `write_scene_graph_json_atomic`
        let cap_dest = tmp.join("too_big.json");
        let cap_err = crate::session::write_scene_graph_json_atomic(&cap_dest, &[b'a'; 128], 64)
            .expect_err("payload over max_bytes must fail");
        assert!(matches!(cap_err, ToolError::Runtime(_)));
        assert!(!cap_dest.exists());

        let _ = std::fs::remove_dir_all(&tmp);
    }
}
