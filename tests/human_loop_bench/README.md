# Actua Phase 3 (M3) Human-in-the-Loop Verification Suite

Python 3 stdlib-primary QA gate suite enforcing **PRD Section 1.3 (Phase 3 Exit Gates)**, **PRD Section 3.2 (`intervene(action="poll_human")` & `export`)**, **PRD Section 4.3 (7-State Arbitration & `HANDOFF_BLENDING`)**, and **`docs/alignment.md`** (`HANDOFF_BLENDING` default `200 ms`, valid `100–500 ms`, mandatory `reset_action_chunk=true`).

## Tool Inventory

| Script | M3 Gate Enforced | Hard Contract / Threshold | Self-Test Command |
| :--- | :--- | :--- | :--- |
| `verify_adversarial_replay.py` | **Gate 1** — Adversarial Perturbation Determinism | Virtual spring-damper drag + impulse perturbations quantized to integer `sim_step` -> `.actuabundle` ZIP export -> `100%` bit-exact (`0.0` L-inf error) offline replay `state_sha256` & `trajectory_sha256`; catches 1-step shift & 1-ULP spring tamper | `python3 tests/human_loop_bench/verify_adversarial_replay.py --self-test` |
| `verify_takeover_blending.py` | **Gate 2** — Zero-Jump Takeover & Smooth Handoff | `POLICY_AUTONOMOUS -> HUMAN_TAKEOVER -> HANDOFF_BLENDING ([100, 500]ms, default 200ms) -> POLICY_AUTONOMOUS`; finite continuous `|Δqvel|` & `|qacc|`; Shadow Observe during takeover (`0` stale policy actions applied); mandatory `reset_action_chunk=true` & zero stale chunk reuse | `python3 tests/human_loop_bench/verify_takeover_blending.py --self-test` |
| `verify_human_diff_budget.py` | **Gate 3** — Agent Closed-Loop `poll_human` Budget | Compact wire JSON strictly **`< 300` `o200k_base` tokens** (exact `tiktoken` enforced in CI via `--strict-tokenizer`) + all 4 semantic dimensions (intervention type, target entity/body/joint, displacement/impulse/param delta, pre/post task metric delta) | `uv run --with tiktoken python3 tests/human_loop_bench/verify_human_diff_budget.py --self-test --strict-tokenizer` |
| `verify_dataset_export.py` | **Gate 4** — LeRobot v2 & RLDS Export Validator | LeRobot v2 metadata (`meta/info.json`, `episodes.jsonl`, `tasks.jsonl`), `PAR1` header/footer + Thrift `FileMetaData` + optional `pyarrow` deep checks, camera media alignment, and RLDS step-level schema (`is_first`/`is_last`/`is_terminal`/`is_human_intervention` + monotonic timestamps) | `python3 tests/human_loop_bench/verify_dataset_export.py --self-test` |

All four scripts support `--help`, `--self-test`, `--json-out <path>`, and `--markdown-out <path>`.

---

## Expected Schemas & Live SimCore M3 Upgrade Commands

### 1. `.actuabundle` Archive Contract (`verify_adversarial_replay.py`)
A deterministic ZIP archive (no absolute paths or `..` traversal entries) containing:
- `manifest.json`: `format_version`, `seed`, `dt_s`, `control_period_steps`, `platform_provenance`, `kernel_abi_hash`, and `files` (member -> SHA-256 hex digest).
- `scene.actua`: frozen Actua DSL scene source.
- `intervention_log.json`: monotonically ordered `events[]`, each strictly quantized to an integer `sim_step` (`drag_perturb` spring-damper `{target_pos, kp, kd, max_force_n}`, `apply_impulse` `{impulse_ns}`, `set_param`, etc.).
- `actions.json`: per-control-step policy/human action commands.
- `trajectory_hashes.json`: per-step `state_sha256` (and optional `state_vec`) + overall `trajectory_sha256`.

Live SimCore M3 verification:

```bash
# Inspect and verify an exported .actuabundle directly:
python3 tests/human_loop_bench/verify_adversarial_replay.py \
  --bundle path/to/episode.actuabundle

# Full online record -> offline .actuabundle replay comparison:
python3 tests/human_loop_bench/verify_adversarial_replay.py \
  --record-cmd "actua rollout --scene examples/scenario_c_grasp.actua --bundle-out {bundle} --seed {seed} --steps {steps} --format json" \
  --replay-cmd "actua replay --bundle {bundle} --format json"
```

### 2. Takeover & Handoff Trace Contract (`verify_takeover_blending.py`)
Trace JSON containing `dt_s`, `control_period_steps`, `handoff_config.blend_duration_ms` (`[100, 500]` ms, default `200` ms), `ctrl_events[]` (`reset_action_chunk=true` on `HANDOFF_BLENDING`), and `steps[]` (`sim_step`, `control_state`, `active_actor`, `qpos`, `qvel`, `qacc`, `applied_chunk_id`, `policy_obs_delivered`, `policy_cmd_discarded`).

Live SimCore M3 verification:

```bash
python3 tests/human_loop_bench/verify_takeover_blending.py \
  --trace path/to/takeover_trace.json \
  --max-delta-qvel 0.15 \
  --max-qacc 60.0

# Or via live command hook:
python3 tests/human_loop_bench/verify_takeover_blending.py \
  --run-cmd "actua bench takeover --scene examples/scenario_c_grasp.actua --blend-ms 200 --out {trace}"
```

### 3. `intervene(action="poll_human")` Contract (`verify_human_diff_budget.py`)
Validates compact wire JSON (`< 300` `o200k_base` tokens) containing `human_interventions[]` with:
1. Intervention type (`kind` / `type`),
2. Target entity / body / joint (`entity` / `target` / `body` / `joint`),
3. Displacement / impulse / parameter delta (`delta.pos_m`, `ee_displacement_m`, `impulse_ns`, `peak_applied_force_N`, `param_delta`, `takeover_span`),
4. Pre- vs. post-intervention task metric delta (`causal_impact.goals_changed`, `ee_pos_err_delta_m`, `success_delta`, `contact_force_delta_n`).

Live `actua mcp` stdio JSON-RPC 2.0 probing:

```bash
uv run --with tiktoken python3 tests/human_loop_bench/verify_human_diff_budget.py \
  --cmd "./target/release/actua mcp --root ." \
  --strict-tokenizer \
  --limit 300
```

### 4. LeRobot v2 & RLDS Export Contract (`verify_dataset_export.py`)
- **LeRobot v2**: `meta/info.json` (`codebase_version` `v2.x`, `fps`, `total_episodes`, `total_frames`, required features including bool `is_human_intervention` and `observation.images.*`), `meta/episodes.jsonl`, `meta/tasks.jsonl`, `data/chunk-*/episode_*.parquet` (`PAR1` header/footer + Thrift `FileMetaData` + `pyarrow` deep checks when installed), and aligned `images/` or `videos/` media.
- **RLDS**: `dataset_info.json`, `features.json`, and `episodes/*.jsonl` with per-step `is_first`, `is_last`, `is_terminal`, `observation` (proprio + camera refs + strictly monotonic `timestamp`), `action`, `reward`, `discount`, and boolean `is_human_intervention`.

Live SimCore M3 dataset export validation (auto-upgrades with `pyarrow` when installed):

```bash
uv run --with pyarrow python3 tests/human_loop_bench/verify_dataset_export.py \
  --lerobot-dir exports/scenario_c_lerobot \
  --rlds-dir exports/scenario_c_rlds
```
