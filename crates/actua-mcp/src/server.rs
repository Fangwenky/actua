// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Newline-delimited JSON-RPC 2.0 stdio transport for `actua-mcp` (MCP 2024-11-05).

use crate::sandbox::Sandbox;
use crate::schema::{dsl_spec_resource_text, resources_list_payload, tools_list_payload};
use crate::session::McpSession;
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};

/// Hard single-frame size limit (16 MiB) per PRD Section 3.1.
pub const MAX_FRAME_BYTES: usize = 16 * 1024 * 1024;

/// Run the MCP stdio server against process `stdin` and `stdout`.
pub fn run_stdio_server(sandbox: Sandbox) -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut session = McpSession::new(sandbox);
    serve_io(&mut session, stdin.lock(), stdout.lock())
}

/// Serve newline-delimited JSON-RPC 2.0 frames over arbitrary `BufRead` / `Write` streams.
pub fn serve_io<R: BufRead, W: Write>(
    session: &mut McpSession,
    mut reader: R,
    mut writer: W,
) -> io::Result<()> {
    let mut line_buf = Vec::with_capacity(4096);
    loop {
        line_buf.clear();
        let n = read_bounded_line(&mut reader, &mut line_buf, MAX_FRAME_BYTES)?;
        if n == 0 {
            break;
        }
        if line_buf.len() > MAX_FRAME_BYTES {
            let err_resp = json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": { "code": -32600, "message": "request exceeds 16 MiB frame limit" }
            });
            write_frame(&mut writer, &err_resp)?;
            continue;
        }
        let trimmed = match std::str::from_utf8(&line_buf) {
            Ok(s) => s.trim(),
            Err(_) => {
                let err_resp = json!({
                    "jsonrpc": "2.0",
                    "id": Value::Null,
                    "error": { "code": -32700, "message": "invalid UTF-8" }
                });
                write_frame(&mut writer, &err_resp)?;
                continue;
            }
        };
        if trimmed.is_empty() {
            continue;
        }

        if let Some(resp) = handle_jsonrpc_line(session, trimmed) {
            write_frame(&mut writer, &resp)?;
        }
    }
    Ok(())
}

/// Process a single JSON-RPC 2.0 request string and return an optional JSON response.
pub fn handle_jsonrpc_line(session: &mut McpSession, line: &str) -> Option<Value> {
    let req: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(e) => {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": { "code": -32700, "message": format!("parse error: {e}") }
            }));
        }
    };

    let id = req.get("id").cloned();
    let method = match req.get("method").and_then(Value::as_str) {
        Some(m) => m,
        None => {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": id.unwrap_or(Value::Null),
                "error": { "code": -32600, "message": "missing method" }
            }));
        }
    };
    let params = req.get("params").cloned().unwrap_or(Value::Null);

    // Notifications (no `id`) must not elicit a response.
    if method == "notifications/initialized" || id.is_none() {
        return None;
    }
    let id = id.unwrap();

    let result = match method {
        "initialize" => Ok(json!({
            "protocolVersion": "2024-11-05",
            "capabilities": {
                "tools": {},
                "resources": {}
            },
            "serverInfo": {
                "name": "actua-mcp",
                "version": env!("CARGO_PKG_VERSION")
            }
        })),
        "ping" => Ok(json!({})),
        "tools/list" => Ok(tools_list_payload()),
        "resources/list" => Ok(resources_list_payload()),
        "resources/read" => {
            let uri = params.get("uri").and_then(Value::as_str).unwrap_or("");
            if uri == "actua://spec/dsl" {
                Ok(json!({
                    "contents": [{
                        "uri": uri,
                        "mimeType": "text/plain",
                        "text": dsl_spec_resource_text()
                    }]
                }))
            } else {
                Err((-32602, format!("unknown resource uri '{uri}'")))
            }
        }
        "tools/call" => {
            let tool_name = params.get("name").and_then(Value::as_str).unwrap_or("");
            let arguments = params
                .get("arguments")
                .cloned()
                .unwrap_or_else(|| json!({}));
            match session.dispatch_tool(tool_name, &arguments) {
                Ok(out) => {
                    let mut content = vec![json!({
                        "type": "text",
                        "text": serde_json::to_string(&out.json).unwrap_or_default()
                    })];
                    for b64 in out.images_base64 {
                        content.push(json!({
                            "type": "image",
                            "data": b64,
                            "mimeType": "image/png"
                        }));
                    }
                    Ok(json!({
                        "content": content,
                        "isError": out.is_error
                    }))
                }
                Err(e) => Ok(json!({
                    "content": [{
                        "type": "text",
                        "text": json!({ "error": e.to_string() }).to_string()
                    }],
                    "isError": true
                })),
            }
        }
        other => Err((-32601, format!("method not found: {other}"))),
    };

    Some(match result {
        Ok(res) => json!({
            "jsonrpc": "2.0",
            "id": id,
            "result": res
        }),
        Err((code, message)) => json!({
            "jsonrpc": "2.0",
            "id": id,
            "error": { "code": code, "message": message }
        }),
    })
}

fn read_bounded_line<R: BufRead>(
    reader: &mut R,
    out: &mut Vec<u8>,
    limit: usize,
) -> io::Result<usize> {
    let mut total = 0usize;
    loop {
        let buf = reader.fill_buf()?;
        if buf.is_empty() {
            return Ok(total);
        }
        if let Some(nl) = buf.iter().position(|&b| b == b'\n') {
            let take = nl + 1;
            if out.len() <= limit {
                out.extend_from_slice(&buf[..take]);
            }
            reader.consume(take);
            total += take;
            return Ok(total);
        } else {
            let len = buf.len();
            if out.len() <= limit {
                out.extend_from_slice(buf);
            }
            reader.consume(len);
            total += len;
        }
    }
}

fn write_frame<W: Write>(writer: &mut W, value: &Value) -> io::Result<()> {
    let s = serde_json::to_string(value).unwrap_or_default();
    writer.write_all(s.as_bytes())?;
    writer.write_all(b"\n")?;
    writer.flush()
}
