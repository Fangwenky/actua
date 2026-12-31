# `actua-server`

Local HTTP + WebSocket simulation server backing **Actua Web Studio** (`apps/studio`), strictly aligned with SimWeb PR #2 (`apps/studio/src/protocol/{types.ts,wsClient.ts,handoff.ts}`).

## Endpoints

| Endpoint | Protocol | Purpose |
| :--- | :--- | :--- |
| `ws://<host>:<port>/ws/studio` | WebSocket (JSON text frames) | Primary Studio control, pose streaming, timeline DAG sync, human perturbation, and handoff arbitration (default `127.0.0.1:7310`). |
| `ws://<host>:<port>/ws` | WebSocket (alias) | Convenience alias to `/ws/studio`. |
| `GET http://<host>:<port>/health` | HTTP JSON | Readiness probe returning `protocol_ver`, `authority: "native"`, `platform_tag`, and `ws_endpoint`. |

## Protocol Alignment with `apps/studio/src/protocol/types.ts` (v0.1.0)

**Alignment status: 100% compatible (zero schema discrepancies).**

- **Protocol version**: `0.1.0`
- **Quaternion convention**: `actua-server` translates MuJoCo `[w, x, y, z]` to Web Studio / Three.js `[x, y, z, w]` on every outbound `RigidBodyPose` and reverses `[x, y, z, w]` -> `[w, x, y, z]` on inbound `set_pose`.
- **Authority provenance**: reports `authority: "native"` with native platform tag (e.g. `linux-x86_64-mj4.2.0`) and emits `authority_handoff` (`preview` -> `native`, `blend_duration_ms: 200`, `reset_action_chunk: true`) on `client_hello`.
- **7-state arbitration & 200ms `HANDOFF_BLENDING`**:
  - States: `IDLE`, `POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_PAUSED_EDIT`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING`, `FAULT_ESTOP`.
  - `takeover_start` -> `HUMAN_TAKEOVER` (`reset_action_chunk: true`).
  - `takeover_handoff` -> `HANDOFF_BLENDING` (clamped `100..=500ms`, default `200ms`, `reset_action_chunk: true`) -> automatic transition to `POLICY_AUTONOMOUS` once the blend window elapses.

### Client -> Server Message Catalog
1. `client_hello`
2. `playback_cmd` (`play`, `pause`, `step_forward`, `step_back`, `seek`, `set_speed`)
3. `intervene_cmd` (`fork`, `checkout`, `apply_impulse`, `drag_perturb`, `set_pose`, `set_param`, `takeover_start`, `takeover_handoff`, `send_diff`)
4. `ping`

### Server -> Client Message Catalog
1. `session_hello`
2. `pose_frame`
3. `timeline_sync`
4. `control_state_change`
5. `authority_handoff`
6. `event_appended`
7. `lint_diagnostics`
8. `pong`
