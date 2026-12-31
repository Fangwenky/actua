# `actua-bridge`

High-frequency Policy Bridge (`ACTB` v1 binary protocol over Unix Domain Sockets, TCP `TCP_NODELAY`, and Binary WebSocket), HTTP/1.1 VLA Action-Chunk Adapter, and Deterministic Detached Rollout Replay for Actua Phase 2 (M2).

## `ACTB` v1 Binary Wire Protocol (PRD §4.1–4.2)

12-byte little-endian header:

```text
[0..4]   Magic: "ACTB"
[4]      Version: 1 (u8)
[5]      MsgType (u8):
           0x01 HELLO       (JSON, Policy -> Core)
           0x02 HELLO_ACK   (JSON, Core -> Policy)
           0x10 OBS_FRAME   (Binary, Core -> Policy)
           0x11 ACTION_CMD  (Binary, Policy -> Core)
           0x20 CTRL_EVENT  (JSON, Bidirectional)
           0x21 RESET_REQ   (JSON, Policy -> Core)
           0x22 RESET_ACK   (JSON, Core -> Policy)
[6..8]   Flags (u16 LE)
[8..12]  PayloadLen (u32 LE)
[12..]   Payload
```

### `0x10 OBS_FRAME` Layout (Zero-Copy Aligned with `tests/embodied_bench/verify_policy_bridge.py`)

- `PROPRIO_META` (`<QQB3sHH`, 24 bytes): `sim_step: u64`, `sim_time_ns: u64`, `control_state: u8`, `pad[3]`, `dof: u16`, `cam_count: u16`
- `PROPRIO_VEC` (`<(3*dof + 8)d`): `qpos[dof]`, `qvel[dof]`, `qfrc[dof]`, `ee_pose[7]` (`[x,y,z,qw,qx,qy,qz]`), `gripper: f64` (`[0.0..1.0]`)
- `cam_count` camera blobs, each:
  - Header (`<HHB3sII`, 16 bytes): `width: u16`, `height: u16`, `fmt_code: u8` (`1=Depth16`, `2=Depth32Float`), `pad[3]`, `rgb_len: u32`, `depth_len: u32`
  - Raw `rgb8` (`w*h*3` bytes) + raw little-endian depth (`w*h*2` `u16` mm for `Depth16` or `w*h*4` `f32` m for `Depth32Float`)

### `0x11 ACTION_CMD` Layout

- Prefix (`<QQBBH`, 20 bytes): `seq_id: u64`, `target_step: u64`, `mode: u8`, `chunk_len: u8`, `dof: u16`
- `chunk_len` action entries, each `(dof + 1)` little-endian `f64`s: `q_target[dof]`, `gripper: f64`

## VLA HTTP Action-Chunk Adapter

Speaks verbatim to `tests/embodied_bench/mock_vla_server.py` (and OpenVLA / Octo / Pi0 HTTP adapters):
- `GET /health`
- `POST /act` (configurable aliases `/predict`, `/v1/action-chunk`)
- `POST /reset`
- Supports receding-horizon action chunking (`chunk_size`, `action_chunk_idx`) and explicit chunk invalidation (`reset_action_chunk: true` + `POST /reset`) on `HUMAN_TAKEOVER` / `HANDOFF_BLENDING`.

## Deterministic Detached Rollout Replay

Every policy action and quantized human intervention is logged at integer `sim_step` boundaries into `TimelineStore` (`InterventionLog`) and serializable `RolloutLog` JSON (`step_digests` + `trajectory_sha256`). Offline replay executes with zero network / policy dependency, reproducing 100% bit-exact physics states and supporting arbitrary camera re-rendering via `actua-render`.
