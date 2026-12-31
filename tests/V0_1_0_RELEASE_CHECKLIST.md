# Actua `v0.1.0` Release Go/No-Go Checklist

> **Release Scope**: First public open-source release (`v0.1.0`) covering Phase 1 (M1), Phase 2 (M2), and Phase 3 (M3) on `Fangwenky/actua`.
> **Authoritative Baselines**:
> - [`docs/alignment.md`](../docs/alignment.md)
> - [`docs/prd/actua-v1-prd-and-protocols.md`](../docs/prd/actua-v1-prd-and-protocols.md)
> - [`tests/M1_EXIT_CHECKLIST.md`](./M1_EXIT_CHECKLIST.md)
> - [`tests/M2_EXIT_CHECKLIST.md`](./M2_EXIT_CHECKLIST.md)
> - [`tests/M3_EXIT_CHECKLIST.md`](./M3_EXIT_CHECKLIST.md)
> - [`.github/workflows/ci.yml`](../.github/workflows/ci.yml) & [`.github/workflows/release.yml`](../.github/workflows/release.yml)

Every item below MUST be verified and checked off before creating or pushing the `v0.1.0` Git tag. Each item is tagged as **`[CI Auto]`** (enforced by `.github/workflows/ci.yml` or `.github/workflows/release.yml`) or **`[Release Sign-Off]`** (verified by QA / maintainer before tagging).

---

## 1. Version & Metadata Parity

- [ ] `[CI Auto]` **`Cargo.toml` workspace version**: `[workspace.package] version = "0.1.0"` and all 9 workspace internal crate dependencies specify `version = "0.1.0"` — verified by `.github/workflows/release.yml` (`verify-release-gates`).
- [ ] `[CI Auto]` **`packages/actua-py/pyproject.toml` & runtime version**: `[project] version = "0.1.0"` AND `packages/actua-py/actua/__init__.py` (`__version__ = "0.1.0"`) match `0.1.0` (note: pre-release `origin/main` had `0.2.0` — verify SimCore's version-alignment PR has landed before tagging) — verified by `.github/workflows/release.yml` (`verify-release-gates`).
- [ ] `[CI Auto]` **`apps/studio/package.json` version**: `"version": "0.1.0"` (and `apps/studio/package-lock.json` top-level version matches `0.1.0`) — verified by `.github/workflows/release.yml` (`verify-release-gates`).
- [ ] `[Release Sign-Off]` **`CHANGELOG.md` `[0.1.0]` entry**: Contains a `## [0.1.0] - YYYY-MM-DD` section with accurate release date, highlights across M1/M2/M3, security hardening summary, and known limitations; verified clean extraction by `.github/workflows/release.yml` (`publish-release`).
- [ ] `[Release Sign-Off]` **`README.md` accuracy**: Reflects shipped `v0.1.0` capabilities (no stale "Phase 0 Baseline" status badge or unimplemented promises), accurate install/quickstart instructions, and valid links to `LICENSE`, `CHANGELOG.md`, `docs/`, and `examples/`.

---

## 2. License & Dependency Purity

- [ ] `[Release Sign-Off]` **Apache-2.0 across all packages**: All 10 Rust workspace crates (`actua-mujoco-sys`, `actua-kernel`, `actua-mj`, `actua-dsl`, `actua-timeline`, `actua-render`, `actua-bridge`, `actua-mcp`, `actua-server`, `actua-cli`), `packages/actua-py`, and `apps/studio` carry Apache-2.0 license headers/metadata and root `LICENSE` is intact.
- [ ] `[Release Sign-Off]` **Zero `mujoco-rs` & zero copyleft/TDM-restricted dependencies**: Confirm `Cargo.toml` and `Cargo.lock` contain zero `mujoco-rs` references and zero GPL/AGPL/LGPL-only or AI/ML TDM-restricted dependencies (MuJoCo 4.2.x bound via pure Apache-2.0 `actua-mujoco-sys`).
- [ ] `[CI Auto]` **Zero forbidden graphics/display linkage on Linux CLI release binary**: `ldd target/release/actua` reports zero `libosmesa`, `libGL`, `libEGL`, `libvulkan`, `libX11`, or `libwayland` dependencies — enforced by `.github/workflows/release.yml` (`build-cli`).
- [ ] `[Release Sign-Off]` **Clean Git working tree & repository hygiene**: Zero committed build outputs or vendored caches (`target/`, `apps/studio/dist/`, `apps/studio/node_modules/`, `.actua-cache/`, `__pycache__/`, `*.egg-info/`).

---

## 3. CI & Release Dry-Run Green

- [ ] `[CI Auto]` **All 6/6 `ci.yml` jobs green on `main` HEAD**:
  - `Rust Check` (`cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`)
  - `Web Studio Check` (`npm ci`, `npx tsc --noEmit`, `npm run build`, `npm test`)
  - `M1 QA Gates` (YAML validation, 4 lint negative fixtures, MCP `< 1,000` `o200k_base` tokens, 100-run determinism self-test)
  - `Python SDK Check` (`pip install -e packages/actua-py[dev]`, `import actua`, `pytest -v`)
  - `M2 QA Gates` (Mock VLA, Policy Bridge, depth reprojection, detached rollout replay self-tests)
  - `M3 QA Gates` (adversarial `.actuabundle` replay, takeover/handoff blending, `poll_human` `< 300` tokens, LeRobot v2 & RLDS dataset export self-tests)
- [ ] `[Release Sign-Off]` **`release.yml` `workflow_dispatch` dry-run green on `main` HEAD**:
  - Trigger `Release` workflow manually via GitHub Actions `workflow_dispatch` with `dry_run_tag=v0.1.0`.
  - Confirm `verify-release-gates`, `build-cli (linux-x86_64)`, `build-packages`, and `dry-run-summary` all pass green and `publish-release` is skipped.
  - Download the `release-dry-run-v0.1.0` artifact, run `sha256sum -c SHA256SUMS.txt`, and verify all 4 expected deliverables are present:
    - `actua-v0.1.0-linux-x86_64.tar.gz` (+ `.sha256`)
    - `actua_py-0.1.0-py3-none-any.whl`
    - `actua_py-0.1.0.tar.gz`
    - `actua-studio-v0.1.0-web.tar.gz`

---

## 4. Security & Adversarial Regression Sign-Off

- [ ] `[Release Sign-Off]` **URDF / MJCF VFS & XML sandbox (`actua-mj` / `actua-dsl`)**: Nested `<include>`, `<mesh>`, `<texture>`, XXE entity expansion, `..` traversal, and symlink escape attempts are blocked by canonical `--root` sandbox & `mjVFS` loading (covered by `cargo test --workspace`).
- [ ] `[Release Sign-Off]` **`.actuabundle` ZIP hardening (`actua-timeline` & `actua.datasets`)**: Rejects zip-slip (`..` / absolute paths), Windows `C:/` drive paths, UNIX symlinks/FIFOs/special modes, duplicate member entries, unsigned/tampered members, and decompressed payloads exceeding the `32 MiB` cap.
- [ ] `[Release Sign-Off]` **WebSocket `0.3.0` & Web Studio security (`actua-server` / `apps/studio`)**:
  - Cross-Site WebSocket Hijacking (CSWSH): invalid/foreign `Origin` headers rejected with HTTP `403`.
  - Dangling symlink export paths blocked before file creation under canonical `--root`.
  - Inbound frame size caps enforced without panicking or OOMing the server.
  - Web Studio (`apps/studio`) renders untrusted DSL/scene/diagnostic strings safely with zero DOM XSS (`textContent` / sanitized rendering, no unescaped `innerHTML`).
- [ ] `[Release Sign-Off]` **Policy Bridge, VLA HTTP & Dataset SDK caps (`actua-bridge` / `packages/actua-py`)**:
  - `ACTB` v1 Unix Domain Socket created with `0o600` permissions and `64 MiB` frame cap enforced on both Rust and Python sides.
  - `VlaHttpClient` / `VlaClient` enforces `16 MiB` response body cap and bounded timeouts.
  - `actua.datasets` enforces Thrift `FileMetaData` DoS bounds and Zip-Bomb decompression caps (verified in `packages/actua-py/tests/test_datasets.py`).
- [ ] `[Release Sign-Off]` **Safe Rust FFI hygiene (`actua-mujoco-sys` / `actua-mj`)**: All FFI buffer accesses bounds-checked; zero `CString::new(...).unwrap()` panics on NUL-containing input strings; `unsafe_op_in_unsafe_fn` enabled workspace-wide.

---

## 5. M1–M3 Functional & Performance Sign-Off

### Phase 1 (M1) — Deterministic Core, Lint & 5-Primitive MCP
- [ ] `[CI Auto]` **Physics Lint negative fixtures (4/4)**: `01_initial_penetration` (`PHY-E001`), `02_negative_mass` (`PHY-E002`), `03_joint_limit_conflict` (`PHY-E003`), and `04_oversized_timestep` (`PHY-E005`) rejected under `strict: true` with CoW rollback — `tests/dsl_lint/validate_lint_fixtures.py --auto-detect`.
- [ ] `[CI Auto]` **MCP 5-primitive token budget**: Exact 5 tools (`define`, `simulate`, `observe`, `intervene`, `export`) strictly `< 1,000` `o200k_base` tokens — `tests/mcp_budget/check_mcp_budget.py --strict-tokenizer`.
- [ ] `[CI Auto]` **100-run bit-exact determinism**: 100/100 SHA-256 identity + fork prefix zero-error equivalence + 1-ULP divergence guard — `tests/determinism/verify_determinism.py --self-test --runs 100`.
- [ ] `[Release Sign-Off]` **Live CLI verification on Scenario A & B**: `examples/scenario_a_ramp.actua` and `examples/scenario_b_drop.actua` compile, lint clean, and achieve 100/100 bit-exact native `actua run --determinism-runs 100` replay.

### Phase 2 (M2) — Embodied Closed-Loop & Headless RGB-D
- [ ] `[CI Auto]` **Policy Bridge throughput & latency**: Proprioception-only `>= 200 Hz` / `P99 < 3.0 ms`; dual `224×224` RGB-D `>= 30 Hz` — `tests/embodied_bench/verify_policy_bridge.py --self-test`.
- [ ] `[CI Auto]` **Multi-view depth reprojection**: `< 2.0 mm` (`0.002 m`) across `Depth32Float` & `Depth16` (`cam_wrist` + `cam_front`) — `tests/embodied_bench/verify_depth_reprojection.py --self-test`.
- [ ] `[CI Auto]` **Detached rollout replay**: `100%` bit-exact offline replay after external Mock VLA server shutdown — `tests/embodied_bench/verify_rollout_replay.py --self-test` & `tests/embodied_bench/mock_vla_server.py --self-test`.
- [ ] `[Release Sign-Off]` **Scenario C (`examples/scenario_c_grasp.actua`)**: Live `actua rollout` / `actua bridge` + `actua-py` closed loop verified end-to-end.

### Phase 3 (M3) — Human-in-the-Loop, Takeover & DAgger Datasets
- [ ] `[CI Auto]` **Adversarial `.actuabundle` offline replay**: `0.0` L-infinity error (`100%` bit-exact `state_sha256` & `trajectory_sha256`) under virtual spring-damper drag and impulse perturbations — `tests/human_loop_bench/verify_adversarial_replay.py --self-test`.
- [ ] `[CI Auto]` **Zero-jump `200 ms` takeover & `HANDOFF_BLENDING`**: `|Δqvel| < 0.15`, `|qacc| < 60.0`, Shadow Observe discards stale policy commands during `HUMAN_TAKEOVER`, and mandatory `reset_action_chunk=true` emitted on handoff — `tests/human_loop_bench/verify_takeover_blending.py --self-test`.
- [ ] `[CI Auto]` **`poll_human` Human Diff token budget**: Strictly `< 300` `o200k_base` tokens with all 4 semantic dimensions present — `tests/human_loop_bench/verify_human_diff_budget.py --self-test --strict-tokenizer`.
- [ ] `[CI Auto]` **LeRobot v2 (`pyarrow` + stdlib) & RLDS dataset export**: Metadata, pure-Rust Parquet `PAR1`/Thrift `FileMetaData` + `pyarrow` deep schema, camera alignment, and boolean `is_human_intervention` masks verified — `tests/human_loop_bench/verify_dataset_export.py --self-test`.

---

## 6. `README.md` Command Smoke Verification (Fresh Checkout)

Run from a clean checkout (`git clone` or clean worktree) with the freshly built `actua` release binary and verify every user-facing quickstart command exits cleanly without undocumented prerequisites:

- [ ] `[Release Sign-Off]` `actua --version` prints `actua 0.1.0` and `actua --help` lists all subcommands cleanly.
- [ ] `[Release Sign-Off]` `actua eval examples/scenario_a_ramp.actua --json` succeeds.
- [ ] `[Release Sign-Off]` `actua lint --strict examples/scenario_a_ramp.actua` succeeds (and rejects `tests/dsl_lint/fixtures/01_initial_penetration.actua` with non-zero exit & `PHY-E001`).
- [ ] `[Release Sign-Off]` `actua run examples/scenario_a_ramp.actua --summary --json` and `actua replay` reproduce identical trajectory SHA-256.
- [ ] `[Release Sign-Off]` `actua export examples/scenario_c_grasp.actua --adversarial-demo --format actuabundle --out /tmp/smoke.actuabundle`, `--format lerobot --out /tmp/smoke_lerobot`, and `--format rlds --out /tmp/smoke_rlds` succeed and pass `actua replay --bundle /tmp/smoke.actuabundle`.
- [ ] `[Release Sign-Off]` `actua serve examples/scenario_a_ramp.actua --host 127.0.0.1 --port 7310` starts cleanly and accepts local Studio WebSocket connections.
- [ ] `[Release Sign-Off]` `actua mcp --root .` responds to JSON-RPC 2.0 `initialize` + `tools/list` (`< 1,000` `o200k_base` tokens, 5 tools) cleanly.
- [ ] `[Release Sign-Off]` `actua bridge examples/scenario_c_grasp.actua --uds /tmp/actua-smoke.sock` accepts `actua-py` `ActuaBridgeClient` / `actua.connect(...)` handshake and steps cleanly.
- [ ] `[Release Sign-Off]` `python3 -m pip install dist/actua_py-0.1.0-py3-none-any.whl && python3 -c "import actua; print(actua.__version__)"` succeeds in a fresh virtual environment.
- [ ] `[Release Sign-Off]` `cd apps/studio && npm ci && npm run build && npm test` succeeds cleanly.

---

## 7. Tagging Procedure, Post-Release Verification & Rollback Plan

### A. Tagging Procedure (**ONLY after explicit owner approval & all items in §§1–6 checked**)
1. Confirm local `main` matches `origin/main` with all release PRs merged and 6/6 `ci.yml` checks green:
   ```bash
   git checkout main
   git pull --ff-only origin main
   git status --short  # must be empty
   git log -n 3 --oneline
   ```
2. Create an annotated tag (never a lightweight tag):
   ```bash
   git tag -a v0.1.0 -m "Actua v0.1.0"
   git show --stat v0.1.0
   ```
3. Push the tag to `origin` to trigger `.github/workflows/release.yml`:
   ```bash
   git push origin v0.1.0
   ```
4. Monitor the `Release` workflow run on GitHub Actions until `verify-release-gates`, `build-cli (linux-x86_64)`, `build-packages`, and `publish-release` all complete green.

### B. Post-Release Verification
- [ ] `[Release Sign-Off]` Confirm GitHub Release `v0.1.0` is published (not marked prerelease) with accurate release notes extracted from `CHANGELOG.md`.
- [ ] `[Release Sign-Off]` Download all release assets into a clean temp directory and verify checksums:
  ```bash
  mkdir -p /tmp/actua-v010-verify && cd /tmp/actua-v010-verify
  gh release download v0.1.0 --repo Fangwenky/actua
  sha256sum -c SHA256SUMS.txt
  ```
- [ ] `[Release Sign-Off]` Extract and smoke-test the published Linux binary archive:
  ```bash
  tar -xzf actua-v0.1.0-linux-x86_64.tar.gz
  ./actua-v0.1.0-linux-x86_64/actua --version
  ./actua-v0.1.0-linux-x86_64/actua --help
  ```
- [ ] `[Release Sign-Off]` Verify the published Python wheel installs in a fresh venv (`pip install --no-deps actua_py-0.1.0-py3-none-any.whl && python -c "import actua; assert actua.__version__ == '0.1.0'"`) and `actua-studio-v0.1.0-web.tar.gz` extracts `dist/index.html` + `LICENSE`.

### C. Rollback & Contingency Plan
- **Never force-move or re-point a published SemVer tag** (`v0.1.0`) once pushed to `origin` — immutable tags protect downstream checksums, package caches, and auditability.
- **If `release.yml` fails before `publish-release`** (no GitHub Release created yet, broken pre-release state):
  - Fix the issue on `main` via PR; if `v0.1.0` was never published externally and owner approves retiring the broken tag, delete the unpublished tag (`git push origin :refs/tags/v0.1.0` and `git tag -d v0.1.0`) or immediately advance to `v0.1.1`.
- **If a critical bug or security vulnerability is discovered after `v0.1.0` is published**:
  1. Immediately contain exposure: mark the GitHub Release `v0.1.0` as **pre-release / deprecated** with a prominent top-of-notes warning (or revert to draft if unannounced and owner approves).
  2. Land a targeted hotfix PR on `main` with a regression test reproducing the issue.
  3. Bump all 3 manifests (`Cargo.toml`, `packages/actua-py/pyproject.toml` + `actua/__init__.py`, `apps/studio/package.json`) and `CHANGELOG.md` to `0.1.1`.
  4. Verify 6/6 `ci.yml` + `release.yml` dry-run green, then cut and push immutable tag `v0.1.1`.
