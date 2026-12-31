# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Tests for `actua.datasets`: LeRobot v2, RLDS, `.actuabundle` validation & DAgger extraction."""

from __future__ import annotations

import hashlib
import json
import struct
import zipfile
from pathlib import Path
from typing import Any

import pytest

import actua
import actua_py
from actua.datasets import (
    REQUIRED_LEROBOT_FEATURES,
    extract_dagger_interventions,
    load_actuabundle,
    load_lerobot,
    load_rlds,
    parse_parquet_footer,
    validate_actuabundle,
    validate_lerobot,
    validate_rlds,
)


def _encode_varint(n: int) -> bytes:
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            break
    return bytes(out)


def _encode_zigzag(n: int) -> int:
    return (n << 1) ^ (n >> 63)


def _write_minimal_parquet(path: Path, columns: list[str], num_rows: int) -> None:
    def field_hdr(fid: int, prev: int, ftype: int) -> bytes:
        d = fid - prev
        if 0 < d <= 15:
            return bytes([(d << 4) | ftype])
        return bytes([ftype]) + _encode_varint(_encode_zigzag(fid))

    def schema_elem(name: str, num_children: int | None = None, phys_type: int | None = None) -> bytes:
        b = bytearray()
        prev = 0
        if phys_type is not None:
            b.extend(field_hdr(1, prev, 5))
            b.extend(_encode_varint(_encode_zigzag(phys_type)))
            prev = 1
        raw = name.encode("utf-8")
        b.extend(field_hdr(4, prev, 8))
        b.extend(_encode_varint(len(raw)))
        b.extend(raw)
        prev = 4
        if num_children is not None:
            b.extend(field_hdr(5, prev, 5))
            b.extend(_encode_varint(_encode_zigzag(num_children)))
            prev = 5
        b.append(0)
        return bytes(b)

    footer = bytearray()
    footer.extend(field_hdr(1, 0, 5))
    footer.extend(_encode_varint(_encode_zigzag(1)))
    elems = [schema_elem("schema", num_children=len(columns))]
    for col in columns:
        elems.append(schema_elem(col, phys_type=0 if col == "is_human_intervention" else 5))
    footer.extend(field_hdr(2, 1, 9))
    if len(elems) < 15:
        footer.append((len(elems) << 4) | 12)
    else:
        footer.append((15 << 4) | 12)
        footer.extend(_encode_varint(len(elems)))
    for e in elems:
        footer.extend(e)
    footer.extend(field_hdr(3, 2, 6))
    footer.extend(_encode_varint(_encode_zigzag(num_rows)))
    footer.extend(field_hdr(4, 3, 9))
    footer.append(12)
    footer.append(0)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        f.write(b"PAR1")
        f.write(footer)
        f.write(struct.pack("<I", len(footer)))
        f.write(b"PAR1")


def _make_sample_lerobot(root: Path, n_frames: int = 12) -> None:
    (root / "meta").mkdir(parents=True, exist_ok=True)
    (root / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
    info = {
        "codebase_version": "v2.1",
        "robot_type": "actua_arm6",
        "fps": 50.0,
        "total_episodes": 1,
        "total_frames": n_frames,
        "total_tasks": 1,
        "chunks_size": 1000,
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
        "features": {
            "observation.state": {"dtype": "float64", "shape": [6]},
            "action": {"dtype": "float64", "shape": [6]},
            "timestamp": {"dtype": "float64", "shape": [1]},
            "frame_index": {"dtype": "int64", "shape": [1]},
            "episode_index": {"dtype": "int64", "shape": [1]},
            "index": {"dtype": "int64", "shape": [1]},
            "is_human_intervention": {"dtype": "bool", "shape": [1]},
            "observation.images.cam_wrist": {"dtype": "image", "shape": [64, 64, 3]},
        },
    }
    (root / "meta" / "info.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    (root / "meta" / "tasks.jsonl").write_text(
        json.dumps({"task_index": 0, "task": "grasp ceramic mug"}) + "\n", encoding="utf-8"
    )
    (root / "meta" / "episodes.jsonl").write_text(
        json.dumps({"episode_index": 0, "tasks": ["grasp ceramic mug"], "length": n_frames}) + "\n",
        encoding="utf-8",
    )
    pq_out = root / "data" / "chunk-000" / "episode_000000.parquet"
    try:
        import pyarrow as pa  # type: ignore
        import pyarrow.parquet as pq  # type: ignore

        table = pa.table(
            {
                "observation.state": [[0.01 * i] * 6 for i in range(n_frames)],
                "action": [[0.02 * i] * 6 for i in range(n_frames)],
                "timestamp": [round(i / 50.0, 6) for i in range(n_frames)],
                "frame_index": list(range(n_frames)),
                "episode_index": [0] * n_frames,
                "index": list(range(n_frames)),
                "is_human_intervention": [4 <= i < 8 for i in range(n_frames)],
                "control_state": [
                    "HUMAN_TAKEOVER" if 4 <= i < 6 else ("HANDOFF_BLENDING" if 6 <= i < 8 else "POLICY_AUTONOMOUS")
                    for i in range(n_frames)
                ],
            }
        )
        pq.write_table(table, pq_out)
    except ImportError:
        _write_minimal_parquet(pq_out, list(REQUIRED_LEROBOT_FEATURES), n_frames)


def _make_sample_rlds(root: Path, n_steps: int = 16) -> None:
    (root / "episodes").mkdir(parents=True, exist_ok=True)
    info = {
        "name": "actua_test_rlds",
        "version": "1.0.0",
        "fps": 50.0,
        "total_episodes": 1,
        "total_steps": n_steps,
    }
    features = {
        "steps": {
            "observation": {"state": "float64[6]", "images": {"cam_wrist": "string"}, "timestamp": "float64"},
            "action": "float64[6]",
            "reward": "float64",
            "discount": "float64",
            "is_first": "bool",
            "is_last": "bool",
            "is_terminal": "bool",
            "is_human_intervention": "bool",
            "control_state": "string",
        }
    }
    (root / "dataset_info.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    (root / "features.json").write_text(json.dumps(features, indent=2), encoding="utf-8")

    lines = []
    for i in range(n_steps):
        if 4 <= i <= 6:
            cs, human = "HUMAN_TAKEOVER", True
        elif 7 <= i <= 8:
            cs, human = "HANDOFF_BLENDING", True
        elif 12 <= i <= 13:
            cs, human = "HUMAN_TAKEOVER", True
        else:
            cs, human = "POLICY_AUTONOMOUS", False
        step = {
            "is_first": i == 0,
            "is_last": i == n_steps - 1,
            "is_terminal": i == n_steps - 1,
            "is_human_intervention": human,
            "control_state": cs,
            "timestamp": round(i * 0.02, 6),
            "observation": {
                "state": [round(0.01 * (i + j), 4) for j in range(6)],
                "images": {"cam_wrist": f"images/cam_wrist/episode_000000/frame_{i:06d}.png"},
                "timestamp": round(i * 0.02, 6),
            },
            "action": [round(0.02 * (i + j), 4) for j in range(6)],
            "reward": 1.0 if i == n_steps - 1 else 0.0,
            "discount": 0.0 if i == n_steps - 1 else 1.0,
        }
        lines.append(json.dumps(step))
    (root / "episodes" / "episode_000000.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _make_sample_actuabundle(path: Path) -> None:
    members: dict[str, bytes] = {
        "scene.actua": b"world { gravity: -9.81 m/s^2, dt: 2ms, seed: 42 }\nfloor = plane()\n",
        "intervention_log.json": json.dumps(
            {"events": [{"sim_step": 10, "kind": "drag_perturb", "entity": "cup"}]}
        ).encode("utf-8"),
        "actions.json": json.dumps({"actions": []}).encode("utf-8"),
        "trajectory_hashes.json": json.dumps(
            {"state_sha256": "a" * 64, "trajectory_sha256": "b" * 64, "step_digests": []}
        ).encode("utf-8"),
    }
    files_sha = {k: hashlib.sha256(v).hexdigest() for k, v in sorted(members.items())}
    members["manifest.json"] = json.dumps(
        {"format_version": "1.0", "scene_name": "test_scene", "seed": 42, "steps": 20, "files": files_sha}
    ).encode("utf-8")
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_STORED) as zf:
        for name in sorted(members):
            zf.writestr(name, members[name])


def test_top_level_datasets_exports_in_actua_and_actua_py() -> None:
    for sym in (
        "datasets",
        "load_lerobot",
        "validate_lerobot",
        "load_rlds",
        "validate_rlds",
        "load_actuabundle",
        "validate_actuabundle",
        "extract_dagger_interventions",
    ):
        assert hasattr(actua, sym), f"actua missing {sym}"
        assert hasattr(actua_py, sym), f"actua_py missing {sym}"


def test_lerobot_v2_load_validate_and_corruption_rejection(tmp_path: Path) -> None:
    lr_dir = tmp_path / "lerobot_ok"
    _make_sample_lerobot(lr_dir, n_frames=12)

    res = validate_lerobot(lr_dir)
    assert res.passed, res.errors
    assert res.summary["total_frames"] == 12
    assert res.summary["parquet_rows"] == 12

    loaded = load_lerobot(lr_dir)
    assert loaded["format"] == "lerobot_v2"
    assert len(loaded["episodes"]) == 1
    footer = parse_parquet_footer(lr_dir / "data" / "chunk-000" / "episode_000000.parquet")
    assert footer["num_rows"] == 12
    assert "is_human_intervention" in footer["columns"]

    # Corrupt Parquet footer magic -> rejected
    pq_path = lr_dir / "data" / "chunk-000" / "episode_000000.parquet"
    raw = bytearray(pq_path.read_bytes())
    raw[-4:] = b"BAD!"
    pq_path.write_bytes(bytes(raw))
    bad_magic = validate_lerobot(lr_dir)
    assert not bad_magic.passed
    assert any("footer magic" in e for e in bad_magic.errors)
    with pytest.raises(ValueError, match="Invalid LeRobot v2"):
        load_lerobot(lr_dir, strict=True)

    # Row-count mismatch -> rejected
    lr_mismatch = tmp_path / "lerobot_row_mismatch"
    _make_sample_lerobot(lr_mismatch, n_frames=12)
    (lr_mismatch / "meta" / "episodes.jsonl").write_text(
        json.dumps({"episode_index": 0, "tasks": ["grasp"], "length": 15}) + "\n", encoding="utf-8"
    )
    bad_rows = validate_lerobot(lr_mismatch)
    assert not bad_rows.passed


def test_rlds_load_validate_dagger_extraction_and_corrupt_timestamp(tmp_path: Path) -> None:
    rlds_dir = tmp_path / "rlds_ok"
    _make_sample_rlds(rlds_dir, n_steps=16)

    res = validate_rlds(rlds_dir)
    assert res.passed, res.errors
    assert res.summary["total_steps"] == 16
    assert res.summary["human_intervention_steps"] == 7  # [4..8] (5) + [12..13] (2)

    ds = load_rlds(rlds_dir)
    segs = extract_dagger_interventions(ds, context_before=2, context_after=1)
    assert len(segs) == 2

    # First segment covers both HUMAN_TAKEOVER (4..6) and HANDOFF_BLENDING (7..8) contiguously!
    assert segs[0].episode_index == 0
    assert segs[0].start_frame == 4
    assert segs[0].end_frame == 8
    assert segs[0].length == 5
    assert segs[0].control_states == [
        "HUMAN_TAKEOVER",
        "HUMAN_TAKEOVER",
        "HUMAN_TAKEOVER",
        "HANDOFF_BLENDING",
        "HANDOFF_BLENDING",
    ]
    assert len(segs[0].actions) == 5
    assert len(segs[0].states) == 5
    assert len(segs[0].context_before) == 2
    assert len(segs[0].context_after) == 1

    # Second segment covers frames 12..13
    assert segs[1].start_frame == 12
    assert segs[1].end_frame == 13
    assert segs[1].length == 2

    # Corrupt timestamp monotonicity -> rejected
    ep_path = rlds_dir / "episodes" / "episode_000000.jsonl"
    rows: list[dict[str, Any]] = [json.loads(ln) for ln in ep_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
    rows[6]["observation"]["timestamp"] = rows[5]["observation"]["timestamp"] - 0.1
    ep_path.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
    bad_ts = validate_rlds(rlds_dir)
    assert not bad_ts.passed
    assert any("non-monotonic timestamp" in e for e in bad_ts.errors)


def test_actuabundle_validate_load_and_zip_slip_rejection(tmp_path: Path) -> None:
    bundle = tmp_path / "demo.actuabundle"
    _make_sample_actuabundle(bundle)

    res = validate_actuabundle(bundle)
    assert res.passed, res.errors
    assert res.summary["scene_name"] == "test_scene"
    loaded = load_actuabundle(bundle)
    assert loaded["manifest"]["seed"] == 42
    assert len(loaded["intervention_log"]["events"]) == 1

    # Zip-slip path rejected
    evil_bundle = tmp_path / "evil.actuabundle"
    with zipfile.ZipFile(evil_bundle, "w") as zf:
        zf.writestr("../escape.txt", b"bad")
    bad_zip = validate_actuabundle(evil_bundle)
    assert not bad_zip.passed
    assert any("zip-slip" in e for e in bad_zip.errors)


def test_p1_2_thrift_varint_dos_truncated_parquet_bad_manifest_zip_bomb_and_smuggled_member(
    tmp_path: Path,
) -> None:
    import time

    # 1. 19-byte malicious Thrift varint (list of BOOL_TRUE with size=5_000_000) -> rejected in < 0.5s!
    #    Field 99 (delta=0, zigzag 198 = 0xc6 0x01), type=9 (LIST), size=15 (0xf1 = size 15 + BOOL_TRUE=1),
    #    varint(5_000_000) = 0x80 0x96 0xb1 0x02, stop=0x00
    malicious_footer = bytes([0x09, 0xC6, 0x01, 0xF1, 0x80, 0x96, 0xB1, 0x02, 0x00])
    malicious_pq = b"PAR1" + malicious_footer + struct.pack("<I", len(malicious_footer)) + b"PAR1"
    assert len(malicious_pq) <= 24
    dos_lr = tmp_path / "lr_dos"
    _make_sample_lerobot(dos_lr, n_frames=4)
    (dos_lr / "data" / "chunk-000" / "episode_000000.parquet").write_bytes(malicious_pq)
    t0 = time.monotonic()
    res_dos = validate_lerobot(dos_lr)
    elapsed = time.monotonic() - t0
    assert not res_dos.passed
    assert elapsed < 0.5, f"malicious Thrift varint took too long: {elapsed:.3f}s"

    # 2. 13-byte truncated Parquet -> returns passed=False (no uncaught IndexError!)
    trunc_lr = tmp_path / "lr_trunc"
    _make_sample_lerobot(trunc_lr, n_frames=4)
    # 4 bytes PAR1 + 1 byte footer (0x29 = delta 2, LIST without size byte) + 4 bytes len=1 + 4 bytes PAR1 = 13 bytes
    trunc_pq = b"PAR1" + b"\x29" + struct.pack("<I", 1) + b"PAR1"
    assert len(trunc_pq) == 13
    (trunc_lr / "data" / "chunk-000" / "episode_000000.parquet").write_bytes(trunc_pq)
    res_trunc = validate_lerobot(trunc_lr)
    assert not res_trunc.passed

    # 3. Corrupted manifest.json (invalid JSON AND invalid UTF-8) -> returns passed=False (no uncaught exceptions!)
    for label, bad_bytes in [("bad_json", b"{not valid json"), ("bad_utf8", b"\xff\xfe\xfd")]:
        bad_bundle = tmp_path / f"{label}.actuabundle"
        with zipfile.ZipFile(bad_bundle, "w", compression=zipfile.ZIP_STORED) as zf:
            zf.writestr("manifest.json", bad_bytes)
            zf.writestr("scene.actua", b"world {}")
            zf.writestr("intervention_log.json", b'{"events":[]}')
            zf.writestr("actions.json", b'{"actions":[]}')
            zf.writestr("trajectory_hashes.json", b"{}")
        res_bad = validate_actuabundle(bad_bundle)
        assert not res_bad.passed, f"{label} must fail cleanly without raising"

    # 4. 1000:1 DEFLATE Zip-Bomb (small compressed file expanding > 64 MiB member cap) -> rejected without OOM!
    bomb_path = tmp_path / "zip_bomb.actuabundle"
    zero_payload = b"\x00" * (65 * 1024 * 1024)  # 65 MiB of zeros compresses to ~65 KiB (~1000:1)
    with zipfile.ZipFile(bomb_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        zf.writestr("scene.actua", b"world {}")
        zf.writestr("intervention_log.json", b'{"events":[]}')
        zf.writestr("actions.json", b'{"actions":[]}')
        zf.writestr("trajectory_hashes.json", b"{}")
        zf.writestr("vfs/bomb.bin", zero_payload)
        manifest = {
            "format": "actuabundle",
            "format_version": "1.0",
            "scene_name": "bomb",
            "seed": 1,
            "steps": 1,
            "files": {
                "scene.actua": hashlib.sha256(b"world {}").hexdigest(),
                "intervention_log.json": hashlib.sha256(b'{"events":[]}').hexdigest(),
                "actions.json": hashlib.sha256(b'{"actions":[]}').hexdigest(),
                "trajectory_hashes.json": hashlib.sha256(b"{}").hexdigest(),
                "vfs/bomb.bin": "0" * 64,
            },
        }
        zf.writestr("manifest.json", json.dumps(manifest))
    assert bomb_path.stat().st_size < 256 * 1024, "DEFLATE bomb should be tiny on disk"
    res_bomb = validate_actuabundle(bomb_path)
    assert not res_bomb.passed
    assert any("limit" in e.lower() for e in res_bomb.errors)

    # 5. Extra unsigned ZIP member (`vfs/smuggled.obj` omitted from manifest["files"]) -> rejected!
    smuggle_path = tmp_path / "smuggled.actuabundle"
    _make_sample_actuabundle(smuggle_path)
    with zipfile.ZipFile(smuggle_path, "a", compression=zipfile.ZIP_STORED) as zf:
        zf.writestr("vfs/smuggled.obj", b"v 0 0 0\n")
    res_smuggle = validate_actuabundle(smuggle_path)
    assert not res_smuggle.passed
    assert any("unsigned extra archive member" in e.lower() for e in res_smuggle.errors)


def test_p2_2_rejects_boolean_for_integer_json_fields(tmp_path: Path) -> None:
    lr_dir = tmp_path / "lr_bool_int"
    _make_sample_lerobot(lr_dir, n_frames=6)
    info_path = lr_dir / "meta" / "info.json"
    info = json.loads(info_path.read_text(encoding="utf-8"))
    info["total_episodes"] = True
    info_path.write_text(json.dumps(info), encoding="utf-8")
    res = validate_lerobot(lr_dir)
    assert not res.passed
    assert any("total_episodes" in e for e in res.errors)

    rlds_dir = tmp_path / "rlds_bool_int"
    _make_sample_rlds(rlds_dir, n_steps=6)
    rinfo_path = rlds_dir / "dataset_info.json"
    rinfo = json.loads(rinfo_path.read_text(encoding="utf-8"))
    rinfo["total_episodes"] = True
    rinfo_path.write_text(json.dumps(rinfo), encoding="utf-8")
    rres = validate_rlds(rlds_dir)
    assert not rres.passed
    assert any("total_episodes" in e for e in rres.errors)
