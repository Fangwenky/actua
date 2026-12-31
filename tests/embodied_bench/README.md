# Actua Phase 2 (M2) Embodied Benchmark & Verification Suite

Zero-heavy-dependency (Python 3 stdlib only) benchmark, mock policy, and QA gate suite enforcing **PRD Section 1.3 (Phase 2 Exit Gates)** and **PRD Section 4 (Policy Bridge, RGB-D Multi-View Consistency & Rollout Replay)**.

## Tool Inventory

| Script | PRD Gate Enforced | Hard Threshold / Contract | Self-Test Command |
| :--- | :--- | :--- | :--- |
| `mock_vla_server.py` | §1.3 Gate #1, §4.1–4.3 | Deterministic HTTP VLA Action-Chunk server (`/health`, `/act`, `/predict`, `/v1/action-chunk`, `/reset`), `reset_action_chunk=true`, seeded latency simulation, HTTP `400` on malformed JSON | `python3 tests/embodied_bench/mock_vla_server.py --self-test` |
| `verify_policy_bridge.py` | §1.3 Gate #2, §4.1–4.2 | Proprioception-only `>= 200 Hz` & `P99 < 3.0 ms`; Dual `224x224` RGB-D `>= 30 Hz` over `ACTB` v1 binary UDS/TCP framing | `python3 tests/embodied_bench/verify_policy_bridge.py --self-test` |
| `verify_depth_reprojection.py` | §1.3 Gate #3, §4 | Multi-view back-projected 3D point cloud surface error `< 2.0 mm` vs analytical physical colliders (`Depth32Float` & `Depth16`) | `python3 tests/embodied_bench/verify_depth_reprojection.py --self-test` |
| `verify_rollout_replay.py` | §1.3 Gate #4, §4.3 & §5.1 | `100%` bit-exact `state_sha256` & `trajectory_sha256` during detached offline replay (policy server shut down), including human perturbation + `HUMAN_TAKEOVER` + `200 ms` `HANDOFF_BLENDING` | `python3 tests/embodied_bench/verify_rollout_replay.py --self-test` |

All four scripts support `--help`, `--self-test`, `--json-out <path>`, and `--markdown-out <path>` and require **zero third-party Python packages** (`numpy`, `torch`, `opencv` are not needed).

---

## Protocol & Coordinate Conventions

### 1. Mock VLA HTTP Action-Chunk Contract (`mock_vla_server.py`)
- **Primary endpoint**: `POST /act` (aligned with PRD §4.1 `http://localhost:8000/act`), with aliases `POST /predict` and `POST /v1/action-chunk`.
- **Health check**: `GET /health` returns server status, protocol version, chunk size, DOF, and latency configuration.
- **Request JSON**:
  - `step` (or `sim_step`): integer step index.
  - `proprio`: `{ "qpos": [...], "qvel": [...], "ee_pose": [x,y,z,qw,qx,qy,qz], "gripper": 0..1, "target_pos": [x,y,z], "place_pos": [x,y,z] }`.
  - `cameras`: optional dict of camera observations (`rgb_b64`/`depth_b64` or SHA-256 digests + resolution metadata).
  - `reset_action_chunk`: boolean (`true` on `HUMAN_TAKEOVER` -> `HANDOFF_BLENDING` transition per `docs/alignment.md`).
  - `control_state`: arbitration state (`POLICY_AUTONOMOUS`, `POLICY_UNDER_PERTURBATION`, `HUMAN_TAKEOVER`, `HANDOFF_BLENDING`).
- **Response JSON**:
  - Deterministic `chunk_id`, `actions[H][D]`, `ee_targets[H][7]`, `gripper[H]`, `phases[H]` (`reach -> pre_grasp -> descend -> close_gripper -> lift -> transport -> place_descend -> release`), `reset_acknowledged`, `obs_digest`, `simulated_latency_ms`, and `inference_ms`.

Running a standalone Mock VLA server for live Scenario C integration:

```bash
python3 tests/embodied_bench/mock_vla_server.py \
  --host 127.0.0.1 --port 8000 --chunk-size 16 --dof 7 --latency-ms 15.0 --jitter-ms 2.0
```

### 2. Native Binary Policy Bridge Framing (`verify_policy_bridge.py`)
Matches PRD §4.1 little-endian 12-byte header (`struct.Struct("<4sBBHI")`):

```text
[4B Magic "ACTB"][1B Version=1][1B MsgType][2B Flags][4B PayloadLen][Payload]
```

- `0x01 HELLO` / `0x02 HELLO_ACK`: handshake and camera/DOF negotiation.
- `0x10 OBS_FRAME`: packed proprioception (`sim_step`, `sim_time_ns`, `control_state`, `qpos`, `qvel`, `qfrc`, `ee_pose`, `gripper`) followed by raw per-camera `RGB8` + `Depth16` / `Depth32Float` byte blobs (zero Base64 inflation).
- `0x11 ACTION_CMD`: target step, control mode, joint/EE action targets, and gripper command.
- `0x20 CTRL_EVENT`: control-state transitions, `reset_action_chunk=true`, and clean disconnect.

Upgrading to live SimCore M2 verification:

```bash
# Direct UDS Policy Bridge benchmark:
python3 tests/embodied_bench/verify_policy_bridge.py --uds-path /tmp/actua-demo.sock

# Or via external actua / actua-py benchmark runner emitting JSON metrics:
python3 tests/embodied_bench/verify_policy_bridge.py --bench-cmd "python3 packages/actua-py/examples/bench_bridge.py --json"
```

### 3. Pinhole Camera & Depth Conventions (`verify_depth_reprojection.py`)
- **Planar optical-axis depth** (not Euclidean ray range): matches `wgpu::TextureFormat::Depth32Float` linearized depth and pinhole back-projection.
- **Pixel center offset**: `0.5` by default (`u + 0.5`, `v + 0.5` with `cx = width / 2`, `cy = height / 2`), matching OpenGL / wgpu / MuJoCo rasterization centers.
- **Camera coordinate frames**:
  - `opengl_mujoco` (default): `+X` right, `+Y` up, `-Z` forward (`z_cam = -d`, `y_cam = (cy - (v + 0.5)) / fy * d`).
  - `opencv`: `+X` right, `+Y` down, `+Z` forward (`z_cam = +d`, `y_cam = ((v + 0.5) - cy) / fy * d`).
- **Extrinsics (`T_wc`)**: `p_world = R_wc @ p_cam + pos`, with MuJoCo quaternion ordering `quat_wxyz = [w, x, y, z]`.
- **Encodings**: `Depth32Float` (little-endian `f32` meters) and `Depth16` (little-endian `u16` scaled by `depth_scale_m`, e.g., `0.001` = 1.0 mm or `0.0001` = 0.1 mm; `0` and `65535` = invalid).

Upgrading to live `actua-render` (`wgpu`) depth verification:

```bash
python3 tests/embodied_bench/verify_depth_reprojection.py \
  --scene-fixture path/to/exported_rgbd_scene.json \
  --max-error-mm 2.0 \
  --markdown-out /tmp/depth_report.md
```

### 4. Detached Rollout Replay (`verify_rollout_replay.py`)
- Verifies that recording policy actions + quantized human interventions (`POLICY_UNDER_PERTURBATION`, `HUMAN_TAKEOVER`, `200 ms` `HANDOFF_BLENDING` with `reset_action_chunk=true`) and replaying with the external policy completely shut down yields **100% bit-exact `state_sha256`** at every step.

Upgrading to live `actua` CLI / `actua-py` rollout replay:

```bash
python3 tests/embodied_bench/verify_rollout_replay.py \
  --record-cmd "actua rollout --scene examples/scenario_c_grasp.actua --policy http://127.0.0.1:8000/act --log-out {log} --seed {seed} --steps {steps} --format json" \
  --replay-cmd "actua replay --scene examples/scenario_c_grasp.actua --log {log} --seed {seed} --steps {steps} --format json"
```
