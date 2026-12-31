# `actua-server`

Local HTTP + WebSocket simulation server backing **Actua Web Studio** (`apps/studio`), strictly aligned 1:1 with SimWeb PR #2 and PR #6 (`apps/studio/src/protocol/{types.ts,wsClient.ts,handoff.ts}`).

## Endpoints

| Endpoint | Protocol | Purpose |
| :--- | :--- | :--- |
| `ws://<host>:<port>/ws/studio` | WebSocket (JSON text frames) | Primary Studio control, pose streaming, timeline DAG sync, human perturbation, handoff arbitration, and Phase 2 embodied PiP / joint / policy streams (default `127.0.0.1:7310`). |
| `ws://<host>:<port>/ws` | WebSocket (alias) | Convenience alias to `/ws/studio`. |
| `GET http://<host>:<port>/health` | HTTP JSON | Readiness probe returning `protocol_ver: "0.2.0"`, `authority: "native"`, `platform_tag`, and `ws_endpoint`. |

## Protocol Alignment with `apps/studio/src/protocol/types.ts` (v0.2.0)

**Alignment status: 100% compatible (zero schema discrepancies against SimWeb PR #6).**

- **Protocol version**: `0.2.0` (100% backward-compatible with v0.1.0 8 server + 4 client frames).
- **Quaternion convention**: `actua-server` translates MuJoCo `[w, x, y, z]` to Web Studio / Three.js `[x, y, z, w]` on every outbound `RigidBodyPose` and reverses `[x, y, z, w]` -> `[w, x, y, z]` on inbound `set_pose`.
- **Authority provenance**: reports `authority: "native"` with native platform tag (e.g. `linux-x86_64-mj4.2.0`) and emits `authority_handoff` (`preview` -> `native`, `blend_duration_ms: 200`, `reset_action_chunk: true`) on `client_hello`.
- **7-state arbitration & 200ms `HANDOFF_BLENDING` + automatic perturbation recovery**:
  - States: `IDLE`, `POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_PAUSED_EDIT`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING`, `FAULT_ESTOP`.
  - `POLICY_UNDER_PERTURBATION` automatically recovers to `POLICY_AUTONOMOUS` once perturbation steps complete or settle window elapses.
  - `takeover_start` -> `HUMAN_TAKEOVER` (`reset_action_chunk: true`).
  - `takeover_handoff` -> `HANDOFF_BLENDING` (clamped `100..=500ms`, default `200ms`, `reset_action_chunk: true`) -> automatic transition to `POLICY_AUTONOMOUS`.

### Client -> Server Message Catalog (4 frames)
1. `client_hello`
2. `playback_cmd` (`play`, `pause`, `step_forward`, `step_back`, `seek`, `set_speed`)
3. `intervene_cmd` (`fork`, `checkout`, `apply_impulse`, `drag_perturb`, `set_pose`, `set_param`, `takeover_start`, `takeover_handoff`, `send_diff`)
4. `ping`

### Server -> Client Message Catalog (8 M1 frames + 3 M2 v0.2.0 frames)
1. `session_hello` (`protocol_ver: "0.2.0"`)
2. `pose_frame`
3. `timeline_sync`
4. `control_state_change`
5. `authority_handoff`
6. `event_appended`
7. `lint_diagnostics`
8. `pong`
9. **`camera_pip_frame`** (v0.2.0): `camera_id` (`/^[a-zA-Z0-9][a-zA-Z0-9_.-]{0,63}$/`, e.g. `"wrist"`, `"third_person"`), `encoding` (`"rgb8_png_b64"` | `"depth16_png_b64"` | `"jpeg_b64"`), `width`/`height` (`1..=4096`), `sim_step`, `sim_time_ns`, `data_b64` (`<= 4 MiB`), optional `depth_min_m` / `depth_max_m`
10. **`joint_telemetry_frame`** (v0.2.0): `sim_step`, `sim_time_ns`, `joints` (`<= 128`, `name`, `pos_rad`, `vel_rad_s`, `torque_nm`, `torque_limit_nm > 0`, `limit_min_rad < limit_max_rad`), `ee_pos_err_m >= 0`, `grasp_slip_detected`, `stage_progress` (`0.0..=1.0`)
11. **`policy_status`** (v0.2.0): `policy_name` (non-empty `<= 128`), `connected`, `control_hz >= 0`, `p99_latency_ms >= 0`, `clock_mode` (`"lockstep"` | `"paced"`), `action_chunk_len >= 1`, `action_chunk_idx >= 0`, `reset_action_chunk_count >= 0`
