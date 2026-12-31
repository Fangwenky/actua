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
}
