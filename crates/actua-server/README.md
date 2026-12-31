# `actua-server`

Local HTTP + WebSocket simulation server backing **Actua Web Studio** (`apps/studio`), maintaining 100% backward compatibility with M1 (`0.1.0`) and M2 (`0.2.0`) while introducing **Phase 3 (M3) Studio WebSocket Protocol `0.3.0`**.

## Endpoints

| Endpoint | Protocol | Purpose |
| :--- | :--- | :--- |
| `ws://<host>:<port>/ws/studio` | WebSocket (JSON text frames) | Primary Studio control, pose streaming, timeline DAG sync, virtual spring-damper perturbation, 6-DoF DLS Drag-IK takeover, 200ms smoothstep handoff blending, `< 300`-token causal diff, sandboxed `.actuabundle` export, and embodied PiP / joint / policy streams (default `127.0.0.1:7310`). |
| `ws://<host>:<port>/ws` | WebSocket (alias) | Convenience alias to `/ws/studio`. |
| `GET http://<host>:<port>/health` | HTTP JSON | Readiness probe returning `protocol_ver: "0.3.0"`, `authority: "native"`, `platform_tag`, and `ws_endpoint`. |

## Protocol Alignment (`0.3.0`, backward-compatible with `0.1.0` & `0.2.0`)

- **Protocol version**: `0.3.0` (100% backward-compatible with all M1 `0.1.0` and M2 `0.2.0` frames).
- **Security**: strict localhost `Origin` validation on WebSocket upgrades (`http(s)://localhost`, `127.0.0.1`, `[::1]`), bounded `WebSocketConfig` frame/message sizes (`1 MiB` / `4 MiB`), finite vector & unit-quaternion validation, and strict `--root` canonicalized path sandboxing on `export_dataset`.
- **Quaternion convention**: `actua-server` translates MuJoCo `[w, x, y, z]` to Web Studio / Three.js `[x, y, z, w]` on every outbound `RigidBodyPose` and reverses `[x, y, z, w]` -> `[w, x, y, z]` on inbound `set_pose` and `drag_ik_target`.
- **Deterministic virtual spring-damper drag**: `intervene_cmd(action="drag_perturb")` with `target_pos` or `delta_pos` applies `F = k_p (x_target - x) - k_d v` clamped to `|F| <= max_force_n` quantized strictly to integer `sim_step` boundaries in `TimelineStore` (never teleports bodies). Legacy `force`-only payloads remain supported for backward compatibility.
- **7-state arbitration, 6-DoF DLS Drag-IK & 200ms smoothstep `HANDOFF_BLENDING`**:
  - States: `IDLE`, `POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_PAUSED_EDIT`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING`, `FAULT_ESTOP`.
  - `drag_ik_target` auto-engages `HUMAN_TAKEOVER` (`reset_action_chunk: true`) and solves 6-DoF Damped Least Squares IK via MuJoCo `mj_jacSite` with adaptive singularity damping and joint/velocity limit clamping.
  - `takeover_handoff` -> `HANDOFF_BLENDING` (clamped `100..=500ms`, default `200ms`, smoothstep `3t^2 - 2t^3` interpolation, mandatory `reset_action_chunk: true`) -> automatic transition to `POLICY_AUTONOMOUS`.

### Client -> Server Message Catalog (4 M1/M2 frames + 2 M3 v0.3.0 frames)
1. `client_hello` (`capabilities` adds optional `supports_drag_ik` and `supports_dataset_export`)
2. `playback_cmd` (`play`, `pause`, `step_forward`, `step_back`, `seek`, `set_speed`)
3. `intervene_cmd` (`fork`, `checkout`, `apply_impulse`, `drag_perturb`, `set_pose`, `set_param`, `takeover_start`, `takeover_handoff`, `send_diff`)
4. `ping`
5. **`drag_ik_target`** (v0.3.0): `{ type: "drag_ik_target", target_pos: [x,y,z], target_quat: [x,y,z,w], gripper_open: 0..=1, max_linear_vel_m_s: (0, 5.0], source: "mouse_gizmo" | "keyboard" | "gamepad" }`
6. **`export_dataset`** (v0.3.0): `{ type: "export_dataset", format: "actuabundle" | "lerobot" | "rlds", branch_id: "<safe branch id>", include_cameras: bool }`

### Server -> Client Message Catalog (8 M1 + 3 M2 + 2 M3 v0.3.0 frames)
1. `session_hello` (`protocol_ver: "0.3.0"`)
2. `pose_frame`
3. `timeline_sync`
4. `control_state_change`
5. `authority_handoff`
6. `event_appended`
7. `lint_diagnostics`
8. `pong`
9. `camera_pip_frame` (v0.2.0)
10. `joint_telemetry_frame` (v0.2.0)
11. `policy_status` (v0.2.0)
12. **`human_diff_ready`** (v0.3.0): `{ type: "human_diff_ready", diff_id, intervention_kind, entity, step_range: [start, end], delta_summary, metric_deltas, token_estimate, cause_summary }` — structured `< 300`-token semantic causal diff emitted on `send_diff`
13. **`export_result`** (v0.3.0): `{ type: "export_result", format: "actuabundle" | "lerobot" | "rlds", ok, output_path, episode_steps, human_intervention_steps, sha256, error? }` — result of sandboxed `export_dataset` request (`.actuabundle` live in M3 PR 1; LeRobot/RLDS return clean `ok: false` until M3 PR 2)
