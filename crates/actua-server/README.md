# `actua-server`

Local HTTP + WebSocket simulation server backing **Actua Web Studio** (`apps/studio`), maintaining 100% backward compatibility with `0.1.0`–`0.3.0` while introducing **Actua v0.2 Universal Compiled Scene Graph HTTP APIs (`/api/scene-graph`, `/api/presets`, `/api/load`) and Studio WebSocket Protocol `0.4.0`**.

## Endpoints

| Endpoint | Protocol | Purpose |
| :--- | :--- | :--- |
| `ws://<host>:<port>/ws/studio` | WebSocket (JSON text frames) | Primary Studio control, pose streaming (`body_poses_f32_b64`, `joint_qpos_f32_b64`, `ee_sites`), dynamic N-DoF `set_joint_targets`, `reset_home`, hot-reload `scene_graph_invalidated`, timeline DAG sync, spring-damper perturbation, 6-DoF DLS Drag-IK takeover, 200ms smoothstep handoff blending, `< 300`-token causal diff, sandboxed `.actuabundle`/LeRobot/RLDS export, and embodied PiP/joint/policy streams (default `127.0.0.1:7310`). |
| `ws://<host>:<port>/ws` | WebSocket (alias) | Convenience alias to `/ws/studio`. |
| `GET http://<host>:<port>/health` | HTTP JSON | Readiness probe returning `protocol_ver: "0.4.0"`, `authority: "native"`, `platform_tag`, `scene_id`, `scene_graph_hash`, and `ws_endpoint`. |
| `GET http://<host>:<port>/api/scene-graph` | HTTP JSON (`ETag` + `304`) | Compiled MuJoCo scene graph (`schema_ver: "0.4.0"`, `coordinate_frame: "mujoco_z_up"`, `quat_order: "wxyz"`) containing deduplicated base64 little-endian triangle mesh buffers (`positions_f32_b64`, `normals_f32_b64`, `indices_u32_b64`), body hierarchy, geoms with `is_visual`/`is_collision` & PBR material properties (`rgba`, `metallic`, `roughness`), joints/axes/limits/`home_qpos`, actuators (joint & tendon), cameras, and sites. Supports `?include_collision=true|false`, `ETag` / `If-None-Match` (`304 Not Modified`), strict `32 MiB` response cap, and localhost CORS. |
| `GET http://<host>:<port>/api/presets` | HTTP JSON | Built-in Apache-2.0 model preset catalog (`franka_panda`, `so_arm100`, `so100_urdf`, `iso_flange_cad`, `physics_ramp`). |
| `POST http://<host>:<port>/api/load` | HTTP JSON | Hot-reloads the live simulation session from either `{ "preset": "<id>" }` or sandboxed single/multi-file base64 uploads (`{ "filename", "content_b64" }` or `{ "files": [{ "filename", "content_b64" }], "entry" }`). Enforces localhost Origin/CORS, `<= 16 MiB` per file, `<= 32 MiB` total decoded payload, anti-traversal, anti-symlink, and anti-XXE (`<!DOCTYPE`/`<!ENTITY`) checks, and broadcasts `scene_graph_invalidated` to all connected WebSocket clients. |

## Protocol Alignment (`0.4.0`, backward-compatible with `0.1.0`–`0.3.0`)

- **Protocol version**: `0.4.0` (100% backward-compatible with all `0.1.0`, `0.2.0`, and `0.3.0` clients).
- **Security**: strict localhost `Origin` validation (`http(s)://localhost`, `127.0.0.1`, `[::1]`) on HTTP and WebSocket connections, bounded HTTP body & `WebSocketConfig` frame/message sizes, finite vector & unit-quaternion validation, isolated temp sandbox + canonicalized path validation on `POST /api/load` and `export_dataset`, and strict `<!DOCTYPE`/`<!ENTITY` XXE blocking.
- **Coordinate convention**:
  - `GET /api/scene-graph`, `body_poses_f32_b64`, `joint_qpos_f32_b64`, and `ee_sites` transmit **MuJoCo native right-handed Z-up** coordinates and `[w, x, y, z]` quaternions (`coordinate_frame: "mujoco_z_up"`, `quat_order: "wxyz"`).
  - Legacy `RigidBodyPose` (`bodies[]`), `set_pose`, and `drag_ik_target` preserve `[x, y, z, w]` Studio quaternion translation for full backward compatibility.

### Client -> Server Message Catalog (`0.1.0`–`0.4.0`)
1. `client_hello` (`capabilities` adds optional `supports_scene_graph?: boolean`)
2. `playback_cmd` (`play`, `pause`, `step_forward`, `step_back`, `seek`, `set_speed`)
3. `intervene_cmd` (`fork`, `checkout`, `apply_impulse`, `drag_perturb`, `set_pose`, `set_param`, `takeover_start`, `takeover_handoff`, `send_diff`)
4. `ping`
5. `drag_ik_target` (`0.3.0`): `{ type: "drag_ik_target", target_pos: [x,y,z], target_quat: [x,y,z,w], gripper_open: 0..=1, max_linear_vel_m_s: (0, 5.0], source: "mouse_gizmo" | "keyboard" | "gamepad" }`
6. `export_dataset` (`0.3.0`): `{ type: "export_dataset", format: "actuabundle" | "lerobot" | "rlds", branch_id: "<safe branch id>", include_cameras: bool }`
7. **`set_joint_targets`** (`0.4.0`): `{ type: "set_joint_targets", targets: { "<joint_or_actuator_name>": <f64> } }` — finite-checked, joint-limit & actuator `ctrl_range` clamped dynamic N-DoF actuator control.
8. **`reset_home`** (`0.4.0`): `{ type: "reset_home" }` — resets cleanly to keyframe `"home"` (or initial `qpos`/`ctrl`).

### Server -> Client Message Catalog (`0.1.0`–`0.4.0`)
1. `session_hello` (`protocol_ver: "0.4.0"`, adds `scene_graph_url`, `scene_graph_hash`, `coordinate_frame`, `dof_count`)
2. `pose_frame` (adds `scene_graph_hash`, `body_poses_f32_b64`, `joint_qpos_f32_b64`, `ee_sites[]`)
3. `timeline_sync`
4. `control_state_change`
5. `authority_handoff`
6. `event_appended`
7. `lint_diagnostics`
8. `pong`
9. `camera_pip_frame` (`0.2.0`)
10. `joint_telemetry_frame` (`0.2.0`)
11. `policy_status` (`0.2.0`)
12. `human_diff_ready` (`0.3.0`)
13. `export_result` (`0.3.0`)
14. **`scene_graph_invalidated`** (`0.4.0`): `{ type: "scene_graph_invalidated", scene_graph_hash, scene_graph_url, reason: "define" | "structural_edit" | "scene_switch", sim_step }`
