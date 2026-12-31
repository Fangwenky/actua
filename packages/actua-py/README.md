# `actua-py`

Zero-heavy-dependency Python SDK (Apache-2.0, Python 3.10+ stdlib only, optional `numpy` support) for **Actua** Phase 2 (M2) embodied closed-loop control.

## Components
- **`ActuaBridgeClient`** (`actua.client`): Native `ACTB` v1 binary protocol client over Unix Domain Sockets (`unix:///path/to.sock`) and TCP (`tcp://127.0.0.1:7320`).
- **`ActuaEnv`** (`actua.env`): Gymnasium-style environment (`reset(seed=...)`, `step(action)`, `render(camera=...)`, `close()`, `observation_space`, `action_space`, context manager).
- **`VlaClient`** (`actua.vla`): Receding-horizon HTTP VLA client speaking to `/health`, `/act` (`/predict`, `/v1/action-chunk`), and `/reset` with explicit `reset_action_chunk=True` flush on takeover/handoff.
- **`eval_scenario_c`** (`python -m actua_py.eval_scenario_c`): Scenario C evaluation entrypoint supporting scripted PD and external VLA HTTP controllers with deterministic rollout log export.

## Quickstart
```python
import actua

with actua.connect("unix:///tmp/actua-bridge.sock", cameras=["cam_wrist", "cam_front"]) as env:
    obs, info = env.reset(seed=2026)
    for _ in range(100):
        obs, reward, terminated, truncated, info = env.step(obs["proprio"]["qpos"])
```
