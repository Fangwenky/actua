// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Minimal 5-primitive MCP tool schemas (`< 1,000 o200k_base tokens` total).

use serde_json::{json, Value};

/// Returns the `tools/list` result object for the 5 canonical Actua MCP primitives:
/// `define`, `simulate`, `observe`, `intervene`, `export`.
///
/// Kept strictly under 1,000 `o200k_base` tokens per `docs/alignment.md` & PRD Section 3.1.
pub fn tools_list_payload() -> Value {
    json!({
        "tools": [
            {
                "name": "define",
                "description": "Define/patch Actua DSL scene or load model file with Physics Lint and CoW rollback.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "code": { "type": "string" },
                        "source_file": { "type": "string" },
                        "mode": { "type": "string", "enum": ["replace", "patch"] },
                        "branch": { "type": "string" },
                        "from_node": { "type": "string" },
                        "strict": { "type": "boolean" },
                        "seed": { "type": "integer" }
                    },
                    "additionalProperties": false
                }
            },
            {
                "name": "simulate",
                "description": "Advance deterministic simulation with optional stop goals or A/B param sweep.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "branch": { "type": "string" },
                        "duration_s": { "type": "number", "exclusiveMinimum": 0 },
                        "steps": { "type": "integer", "minimum": 1 },
                        "until": { "type": "array", "items": { "type": "string" } },
                        "sweep": {
                            "type": "array",
                            "items": {
                                "type": "object",
                                "required": ["branch", "params"],
                                "properties": {
                                    "branch": { "type": "string" },
                                    "params": { "type": "object" },
                                    "seed": { "type": "integer" }
                                }
                            }
                        }
                    },
                    "additionalProperties": false
                }
            },
            {
                "name": "observe",
                "description": "Return low-token physical summary, assembly clearances, A/B diff, or PNG renders.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "branch": { "type": "string" },
                        "compare_branch": { "type": "string" },
                        "detail": { "type": "string", "enum": ["summary", "events", "metrics", "state"] },
                        "measure": { "type": "boolean" },
                        "window_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                        "entities": { "type": "array", "items": { "type": "string" } },
                        "max_events": { "type": "integer", "maximum": 100 },
                        "render": {
                            "type": "object",
                            "properties": {
                                "views": { "type": "array", "items": { "type": "string" } },
                                "size": { "type": "array", "items": { "type": "integer" }, "minItems": 2, "maxItems": 2 },
                                "at_s": { "type": "number" },
                                "inline": { "type": "boolean" },
                                "out_dir": { "type": "string" }
                            }
                        }
                    },
                    "additionalProperties": false
                }
            },
            {
                "name": "intervene",
                "description": "Fork/checkout timeline branch, apply physics perturbation, cherry-pick, or poll human diff.",
                "inputSchema": {
                    "type": "object",
                    "required": ["action"],
                    "properties": {
                        "action": {
                            "type": "string",
                            "enum": ["fork", "checkout", "apply_impulse", "drag_perturb", "set_pose", "set_param", "poll_human", "cherry_pick"]
                        },
                        "branch": { "type": "string" },
                        "target_branch": { "type": "string" },
                        "at_step": { "type": "integer" },
                        "entity": { "type": "string" },
                        "params": { "type": "object" },
                        "since_event_id": { "type": "string" }
                    },
                    "additionalProperties": false
                }
            },
            {
                "name": "export",
                "description": "Export scene, MJCF, CSV/JSON, PNG, actuabundle, or LeRobot/RLDS datasets within --root.",
                "inputSchema": {
                    "type": "object",
                    "required": ["format", "out"],
                    "properties": {
                        "branch": { "type": "string" },
                        "format": {
                            "type": "string",
                            "enum": ["actua", "mjcf", "csv", "json", "png", "scene_graph", "actuabundle", "lerobot", "rlds"]
                        },
                        "out": { "type": "string" },
                        "include_cameras": { "type": "boolean" },
                        "window_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                        "views": { "type": "array", "items": { "type": "string" } }
                    },
                    "additionalProperties": false
                }
            }
        ]
    })
}

/// Read-only MCP resources (`actua://spec/dsl`) per PRD Section 3.1.
pub fn resources_list_payload() -> Value {
    json!({
        "resources": [
            {
                "uri": "actua://spec/dsl",
                "name": "Actua DSL v0.2 Grammar & Reference",
                "mimeType": "text/plain"
            }
        ]
    })
}

/// Content for `actua://spec/dsl`.
pub fn dsl_spec_resource_text() -> String {
    format!(
        "# Actua DSL v0.2 Quick Reference\n\
         # Primitives: plane, box, sphere, cyl, ramp, mesh, robot, camera, region_circle, region_box\n\
         # First-class blocks: robot \"name\" {{ source, keyframe, mount_on, base_pos, base_rot }}, assembly \"name\" {{ place, static, part p = ... }}\n\
         # Modifiers: static, fixed, mat(...), mass(val), collider(mode), on(anchor), on_top_of(target), resting_on(target), mount_on(target), mount(anchor), at(x,y,z), offset(dx,dy,dz), rot(rx,ry,rz), facing(target), vel(vx,vy,vz), keyframe(\"home\"), pose(...), probe(...)\n\
         # Joints: hinge, slide, ball, free, fixed, weld\n\
         # Angles default to degrees (deg); explicit rad supported.\n\n{}",
        actua_dsl::ACTUA_GBNF
    )
}
