# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Zero-heavy-dependency demonstration dataset loaders, validators, and DAgger extractor.

Supports:
- LeRobot v2 (`meta/info.json`, `meta/episodes.jsonl`, `meta/tasks.jsonl`, Parquet v1 shards,
  and aligned camera images) via pure-stdlib PAR1 + Thrift Compact Protocol inspection,
  automatically upgrading to full columnar reading when `pyarrow` is installed.
- RLDS (`dataset_info.json`, `features.json`, `episodes/*.jsonl`, camera refs).
- `.actuabundle` deterministic ZIP replay archives (zip-slip protection + SHA-256 manifest).
- DAgger human intervention segment extraction (`extract_dagger_interventions`).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import struct
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

MAX_PARQUET_FOOTER_BYTES: int = 64 * 1024 * 1024
MAX_THRIFT_DEPTH: int = 32
MAX_THRIFT_ELEMENTS: int = 100_000
MAX_BUNDLE_MEMBERS: int = 4096
MAX_BUNDLE_MEMBER_BYTES: int = 64 * 1024 * 1024
MAX_BUNDLE_TOTAL_BYTES: int = 128 * 1024 * 1024
_ZIP_STREAM_CHUNK_BYTES: int = 65536

REQUIRED_LEROBOT_FEATURES: tuple[str, ...] = (
    "observation.state",
    "action",
    "timestamp",
    "frame_index",
    "episode_index",
    "index",
    "is_human_intervention",
)

REQUIRED_RLDS_FEATURES: tuple[str, ...] = (
    "observation",
    "action",
    "reward",
    "discount",
    "is_first",
    "is_last",
    "is_terminal",
    "is_human_intervention",
)

REQUIRED_ACTUABUNDLE_MEMBERS: tuple[str, ...] = (
    "manifest.json",
    "scene.actua",
    "intervention_log.json",
    "actions.json",
    "trajectory_hashes.json",
)

HUMAN_INTERVENTION_STATES: frozenset[str] = frozenset({"HUMAN_TAKEOVER", "HANDOFF_BLENDING"})


@dataclass(slots=True)
class ValidationResult:
    """Structured result returned by `validate_lerobot`, `validate_rlds`, and `validate_actuabundle`."""

    passed: bool
    format: str
    path: str
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    summary: dict[str, Any] = field(default_factory=dict)


@dataclass(slots=True)
class DaggerSegment:
    """Contiguous human takeover / handoff-blending correction span extracted for DAgger training."""

    episode_index: int
    start_frame: int
    end_frame: int
    length: int
    control_states: list[str]
    actions: list[list[float]]
    states: list[list[float]]
    timestamps: list[float]
    context_before: list[dict[str, Any]] = field(default_factory=list)
    context_after: list[dict[str, Any]] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Pure-Stdlib Parquet Thrift Compact Protocol Parser
# ---------------------------------------------------------------------------


def _decode_varint(buf: bytes, pos: int) -> tuple[int, int]:
    shift = 0
    result = 0
    while True:
        if pos >= len(buf):
            raise ValueError("Truncated Thrift varint")
        b = buf[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, pos
        shift += 7
        if shift > 70:
            raise ValueError("Thrift varint overflow")


def _decode_zigzag(u: int) -> int:
    return (u >> 1) ^ -(u & 1)


def _consume_thrift_budget(budget: list[int], amount: int = 1) -> None:
    budget[0] -= amount
    if budget[0] < 0:
        raise ValueError(f"Thrift metadata exceeds max element budget ({MAX_THRIFT_ELEMENTS})")


def _skip_thrift_value(
    buf: bytes, pos: int, ftype: int, depth: int = 0, budget: list[int] | None = None
) -> int:
    if depth > MAX_THRIFT_DEPTH:
        raise ValueError(f"Thrift nesting depth exceeded ({MAX_THRIFT_DEPTH})")
    if budget is None:
        budget = [MAX_THRIFT_ELEMENTS]
    _consume_thrift_budget(budget, 1)

    if ftype in (1, 2):
        return pos
    if ftype == 3:
        if pos + 1 > len(buf):
            raise ValueError("Truncated Thrift byte")
        return pos + 1
    if ftype in (4, 5, 6):
        _, pos = _decode_varint(buf, pos)
        return pos
    if ftype == 7:
        if pos + 8 > len(buf):
            raise ValueError("Truncated Thrift double")
        return pos + 8
    if ftype == 8:
        length, pos = _decode_varint(buf, pos)
        if length < 0 or pos + length > len(buf):
            raise ValueError("Truncated Thrift binary/string")
        return pos + length
    if ftype in (9, 10):
        if pos >= len(buf):
            raise ValueError("Truncated Thrift list/set header")
        size_and_type = buf[pos]
        pos += 1
        size = (size_and_type >> 4) & 0x0F
        elem_type = size_and_type & 0x0F
        if size == 15:
            size, pos = _decode_varint(buf, pos)
        if size < 0 or size > MAX_THRIFT_ELEMENTS or size > len(buf) - pos:
            raise ValueError(f"Invalid or oversized Thrift list/set size: {size}")
        _consume_thrift_budget(budget, size)
        for _ in range(size):
            # In Thrift Compact list/set, boolean elements are encoded as 1 byte each.
            if elem_type in (1, 2):
                if pos + 1 > len(buf):
                    raise ValueError("Truncated Thrift boolean list element")
                pos += 1
            else:
                pos = _skip_thrift_value(buf, pos, elem_type, depth + 1, budget)
        return pos
    if ftype == 11:
        size, pos = _decode_varint(buf, pos)
        if size == 0:
            return pos
        if pos >= len(buf):
            raise ValueError("Truncated Thrift map header")
        kv = buf[pos]
        pos += 1
        if size < 0 or size > MAX_THRIFT_ELEMENTS or size > len(buf) - pos:
            raise ValueError(f"Invalid or oversized Thrift map size: {size}")
        _consume_thrift_budget(budget, size)
        k_type = (kv >> 4) & 0x0F
        v_type = kv & 0x0F
        for _ in range(size):
            if k_type in (1, 2):
                if pos + 1 > len(buf):
                    raise ValueError("Truncated Thrift boolean map key")
                pos += 1
            else:
                pos = _skip_thrift_value(buf, pos, k_type, depth + 1, budget)
            if v_type in (1, 2):
                if pos + 1 > len(buf):
                    raise ValueError("Truncated Thrift boolean map value")
                pos += 1
            else:
                pos = _skip_thrift_value(buf, pos, v_type, depth + 1, budget)
        return pos
    if ftype == 12:
        last_fid = 0
        while True:
            if pos >= len(buf):
                raise ValueError("Truncated Thrift struct")
            header = buf[pos]
            pos += 1
            if header == 0:
                return pos
            delta = (header >> 4) & 0x0F
            child_type = header & 0x0F
            if delta == 0:
                zz, pos = _decode_varint(buf, pos)
                last_fid = _decode_zigzag(zz)
            else:
                last_fid += delta
            pos = _skip_thrift_value(buf, pos, child_type, depth + 1, budget)
    raise ValueError(f"Unsupported Thrift Compact wire type: {ftype}")


def _parse_schema_element(
    buf: bytes, pos: int, depth: int = 0, budget: list[int] | None = None
) -> tuple[dict[str, Any], int]:
    if depth > MAX_THRIFT_DEPTH:
        raise ValueError(f"Thrift schema nesting depth exceeded ({MAX_THRIFT_DEPTH})")
    if budget is None:
        budget = [MAX_THRIFT_ELEMENTS]
    elem: dict[str, Any] = {}
    last_fid = 0
    while True:
        if pos >= len(buf):
            raise ValueError("Truncated Parquet SchemaElement")
        _consume_thrift_budget(budget, 1)
        header = buf[pos]
        pos += 1
        if header == 0:
            return elem, pos
        delta = (header >> 4) & 0x0F
        ftype = header & 0x0F
        if delta == 0:
            zz, pos = _decode_varint(buf, pos)
            fid = _decode_zigzag(zz)
        else:
            fid = last_fid + delta
        last_fid = fid

        if fid == 4 and ftype == 8:
            length, pos = _decode_varint(buf, pos)
            if length < 0 or pos + length > len(buf):
                raise ValueError("Truncated Parquet SchemaElement name")
            elem["name"] = buf[pos : pos + length].decode("utf-8", errors="replace")
            pos += length
        elif fid == 5 and ftype == 5:
            zz, pos = _decode_varint(buf, pos)
            elem["num_children"] = _decode_zigzag(zz)
        elif fid == 1 and ftype == 5:
            zz, pos = _decode_varint(buf, pos)
            elem["type"] = _decode_zigzag(zz)
        else:
            pos = _skip_thrift_value(buf, pos, ftype, depth + 1, budget)


def parse_parquet_footer(path: str | Path) -> dict[str, Any]:
    """Parse Parquet `PAR1` header/footer magic and Thrift Compact `FileMetaData` using stdlib only.

    Reads only the 4-byte header, 8-byte trailer, and bounded Thrift footer slice without loading
    the full Parquet payload into memory.
    """
    p = Path(path)
    with p.open("rb") as fh:
        fh.seek(0, os.SEEK_END)
        file_size = fh.tell()
        if file_size < 12:
            raise ValueError(f"Parquet file truncated (<12 bytes): {p.name}")
        fh.seek(0)
        head_magic = fh.read(4)
        if head_magic != b"PAR1":
            raise ValueError(f"Invalid Parquet header magic in {p.name}: {head_magic!r}")
        fh.seek(-8, os.SEEK_END)
        tail = fh.read(8)
        if len(tail) != 8 or tail[4:8] != b"PAR1":
            raise ValueError(f"Invalid Parquet footer magic in {p.name}: {tail[4:8]!r}")
        footer_len = struct.unpack("<I", tail[:4])[0]
        if footer_len == 0 or footer_len > MAX_PARQUET_FOOTER_BYTES or footer_len + 12 > file_size:
            raise ValueError(f"Invalid Parquet footer length {footer_len} in {p.name}")
        fh.seek(file_size - 8 - footer_len)
        footer_bytes = fh.read(footer_len)
        if len(footer_bytes) != footer_len:
            raise ValueError(f"Truncated Parquet footer read in {p.name}")

    budget = [MAX_THRIFT_ELEMENTS]
    pos = 0
    last_fid = 0
    version: int | None = None
    num_rows: int | None = None
    schema_elements: list[dict[str, Any]] = []

    while pos < len(footer_bytes):
        _consume_thrift_budget(budget, 1)
        header = footer_bytes[pos]
        pos += 1
        if header == 0:
            break
        delta = (header >> 4) & 0x0F
        ftype = header & 0x0F
        if delta == 0:
            zz, pos = _decode_varint(footer_bytes, pos)
            fid = _decode_zigzag(zz)
        else:
            fid = last_fid + delta
        last_fid = fid

        if fid == 1 and ftype == 5:
            zz, pos = _decode_varint(footer_bytes, pos)
            version = _decode_zigzag(zz)
        elif fid == 2 and ftype == 9:
            if pos >= len(footer_bytes):
                raise ValueError("Truncated Parquet schema list header")
            size_and_type = footer_bytes[pos]
            pos += 1
            size = (size_and_type >> 4) & 0x0F
            elem_type = size_and_type & 0x0F
            if size == 15:
                size, pos = _decode_varint(footer_bytes, pos)
            if elem_type != 12:
                raise ValueError(f"Expected struct list for Parquet schema, got wire type {elem_type}")
            if size < 0 or size > MAX_THRIFT_ELEMENTS or size > len(footer_bytes) - pos:
                raise ValueError(f"Invalid or oversized Parquet schema element count: {size}")
            _consume_thrift_budget(budget, size)
            for _ in range(size):
                elem, pos = _parse_schema_element(footer_bytes, pos, 1, budget)
                schema_elements.append(elem)
        elif fid == 3 and ftype == 6:
            zz, pos = _decode_varint(footer_bytes, pos)
            num_rows = _decode_zigzag(zz)
        else:
            pos = _skip_thrift_value(footer_bytes, pos, ftype, 1, budget)

    top_columns: list[str] = []
    if schema_elements:
        root_children_raw = schema_elements[0].get("num_children", len(schema_elements) - 1)
        root_children = max(0, min(int(root_children_raw), len(schema_elements)))
        idx = 1

        def _consume(cur_idx: int, depth: int) -> int:
            if depth > MAX_THRIFT_DEPTH:
                raise ValueError(f"Parquet schema tree depth exceeded ({MAX_THRIFT_DEPTH})")
            n_ch = max(0, min(int(schema_elements[cur_idx].get("num_children", 0)), len(schema_elements)))
            nxt = cur_idx + 1
            for _ in range(n_ch):
                if nxt < len(schema_elements):
                    nxt = _consume(nxt, depth + 1)
            return nxt

        for _ in range(root_children):
            if idx >= len(schema_elements):
                break
            if "name" in schema_elements[idx]:
                top_columns.append(schema_elements[idx]["name"])
            idx = _consume(idx, 0)

    return {
        "version": version,
        "num_rows": num_rows,
        "columns": top_columns,
        "size_bytes": file_size,
    }


def _try_read_parquet_rows(path: Path) -> list[dict[str, Any]] | None:
    """Read full Parquet rows when optional `pyarrow` is installed; return `None` otherwise."""
    try:
        import pyarrow.parquet as pq  # type: ignore
    except ImportError:
        return None
    table = pq.read_table(path)
    return table.to_pylist()


def _is_strict_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_finite_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _is_safe_zip_member(name: str) -> bool:
    if not name or name.startswith("/") or name.startswith("\\") or "\x00" in name or ":" in name:
        return False
    norm = name.replace("\\", "/")
    parts = [p for p in norm.split("/") if p]
    return bool(parts) and not any(p in ("..", ".") for p in parts)


def _is_regular_zip_entry(info: zipfile.ZipInfo) -> bool:
    unix_ftype = (info.external_attr >> 16) & 0o170000
    return unix_ftype in (0, 0o100000)


def _read_zip_member_bounded(
    zf: zipfile.ZipFile,
    info: zipfile.ZipInfo,
    remaining_total: list[int],
    *,
    max_member_bytes: int = MAX_BUNDLE_MEMBER_BYTES,
) -> bytes:
    """Stream-read a ZIP member with hard per-member and cumulative decompressed byte limits."""
    chunks: list[bytes] = []
    member_read = 0
    with zf.open(info, "r") as stream:
        while True:
            chunk = stream.read(_ZIP_STREAM_CHUNK_BYTES)
            if not chunk:
                break
            member_read += len(chunk)
            if member_read > max_member_bytes:
                raise ValueError(
                    f"ZIP member {info.filename!r} exceeds per-member limit ({max_member_bytes} bytes)"
                )
            remaining_total[0] -= len(chunk)
            if remaining_total[0] < 0:
                raise ValueError(
                    f"ZIP archive decompressed payload exceeds total limit ({MAX_BUNDLE_TOTAL_BYTES} bytes)"
                )
            chunks.append(chunk)
    return b"".join(chunks)


# ---------------------------------------------------------------------------
# LeRobot v2 Validator & Loader
# ---------------------------------------------------------------------------


def validate_lerobot(dataset_dir: str | Path) -> ValidationResult:
    """Validate a LeRobot v2 dataset directory (stdlib primary; deep pyarrow if installed)."""
    root = Path(dataset_dir)
    try:
        return _validate_lerobot_inner(root)
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        OSError,
        UnicodeDecodeError,
        json.JSONDecodeError,
        struct.error,
        OverflowError,
    ) as exc:
        return ValidationResult(
            passed=False,
            format="lerobot_v2",
            path=str(root),
            errors=[f"LeRobot v2 validation error: {exc}"],
        )


def _validate_lerobot_inner(root: Path) -> ValidationResult:
    errors: list[str] = []
    warnings: list[str] = []

    info_path = root / "meta" / "info.json"
    episodes_path = root / "meta" / "episodes.jsonl"
    tasks_path = root / "meta" / "tasks.jsonl"

    for req in (info_path, episodes_path, tasks_path):
        if not req.exists():
            errors.append(f"Missing required LeRobot v2 file: {req.relative_to(root)}")
    if errors:
        return ValidationResult(passed=False, format="lerobot_v2", path=str(root), errors=errors)

    try:
        info = json.loads(info_path.read_text(encoding="utf-8"))
    except Exception as exc:
        return ValidationResult(
            passed=False, format="lerobot_v2", path=str(root), errors=[f"Invalid meta/info.json: {exc}"]
        )
    if not isinstance(info, dict):
        return ValidationResult(
            passed=False, format="lerobot_v2", path=str(root), errors=["meta/info.json must be a JSON object"]
        )

    ver = str(info.get("codebase_version", ""))
    if not ver.startswith("v2."):
        errors.append(f"codebase_version must be v2.x, got {ver!r}")

    fps = info.get("fps")
    if not _is_finite_number(fps) or float(fps) <= 0.0:
        errors.append(f"fps must be finite > 0, got {fps!r}")
    fps_f = float(fps) if _is_finite_number(fps) else 0.0

    total_episodes = info.get("total_episodes")
    total_frames = info.get("total_frames")
    if not _is_strict_int(total_episodes) or total_episodes <= 0:
        errors.append(f"total_episodes must be positive int, got {total_episodes!r}")
    if not _is_strict_int(total_frames) or total_frames <= 0:
        errors.append(f"total_frames must be positive int, got {total_frames!r}")

    features = info.get("features", {})
    if not isinstance(features, dict):
        errors.append("meta/info.json 'features' must be a dict")
        features = {}
    else:
        for feat in REQUIRED_LEROBOT_FEATURES:
            if feat not in features:
                errors.append(f"meta/info.json missing required feature {feat!r}")
        mask_feat = features.get("is_human_intervention")
        if isinstance(mask_feat, dict) and str(mask_feat.get("dtype", "")).lower() not in {"bool", "boolean"}:
            errors.append("Feature 'is_human_intervention' must have bool dtype")
        cam_feats = [k for k in features if k.startswith("observation.images.")]
        if not cam_feats:
            errors.append("meta/info.json must declare at least one 'observation.images.*' feature")

    episodes: list[dict[str, Any]] = []
    for idx, line in enumerate(episodes_path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        try:
            ep = json.loads(line)
        except json.JSONDecodeError as exc:
            errors.append(f"Invalid JSON in meta/episodes.jsonl:{idx}: {exc}")
            continue
        if (
            not isinstance(ep, dict)
            or not _is_strict_int(ep.get("episode_index"))
            or ep["episode_index"] < 0
            or not _is_strict_int(ep.get("length"))
            or ep["length"] <= 0
        ):
            errors.append(f"meta/episodes.jsonl:{idx} requires integer episode_index >= 0 and length > 0")
            continue
        episodes.append(ep)

    if _is_strict_int(total_episodes) and len(episodes) != total_episodes:
        errors.append(f"Episode count mismatch: info.json={total_episodes} vs episodes.jsonl={len(episodes)}")
    if _is_strict_int(total_frames) and sum(int(e["length"]) for e in episodes) != total_frames:
        errors.append("Frame count mismatch between meta/info.json and meta/episodes.jsonl")

    tasks: list[Any] = []
    for idx, ln in enumerate(tasks_path.read_text(encoding="utf-8").splitlines(), start=1):
        if not ln.strip():
            continue
        try:
            tasks.append(json.loads(ln))
        except json.JSONDecodeError as exc:
            errors.append(f"Invalid JSON in meta/tasks.jsonl:{idx}: {exc}")
    if not tasks:
        errors.append("meta/tasks.jsonl must contain at least one task")

    parquet_rows_total = 0
    pyarrow_verified = False
    for ep in episodes:
        ep_num = int(ep.get("episode_index", 0))
        expected_len = int(ep.get("length", 0))
        matches = sorted(root.glob(f"data/chunk-*/episode_{ep_num:06d}.parquet"))
        if not matches:
            errors.append(f"Missing Parquet shard for episode_{ep_num:06d}.parquet")
            continue
        pq_path = matches[0]
        try:
            meta = parse_parquet_footer(pq_path)
            if meta["num_rows"] != expected_len:
                errors.append(
                    f"Parquet row count mismatch in {pq_path.name}: got {meta['num_rows']}, expected {expected_len}"
                )
            else:
                parquet_rows_total += int(meta["num_rows"])
            col_set = set(meta["columns"])
            for req_col in REQUIRED_LEROBOT_FEATURES:
                if req_col not in col_set:
                    errors.append(f"Parquet schema in {pq_path.name} missing column {req_col!r}")
        except Exception as exc:
            errors.append(f"Parquet validation failed for {pq_path.name}: {exc}")
            continue

        try:
            rows = _try_read_parquet_rows(pq_path)
        except Exception as exc:
            errors.append(f"pyarrow failed to read {pq_path.name}: {exc}")
            rows = None

        if rows is not None:
            pyarrow_verified = True
            if len(rows) != expected_len:
                errors.append(f"pyarrow row count mismatch in {pq_path.name}: {len(rows)} != {expected_len}")
            prev_ts: float | None = None
            for r_i, row in enumerate(rows):
                if not isinstance(row.get("is_human_intervention"), bool):
                    errors.append(f"{pq_path.name} row {r_i}: is_human_intervention must be bool")
                    break
                ts = row.get("timestamp")
                if not _is_finite_number(ts):
                    errors.append(f"{pq_path.name} row {r_i}: non-finite timestamp")
                    break
                if prev_ts is not None and float(ts) <= prev_ts:
                    errors.append(f"{pq_path.name} row {r_i}: non-monotonic timestamp ({ts} <= {prev_ts})")
                    break
                prev_ts = float(ts)
                if fps_f > 0 and r_i > 0:
                    dt_s = float(ts) - float(rows[r_i - 1]["timestamp"])
                    exp_dt = 1.0 / fps_f
                    if abs(dt_s - exp_dt) > max(1e-3, 0.25 * exp_dt):
                        errors.append(f"{pq_path.name} row {r_i}: timestamp delta {dt_s:.6f}s != 1/fps={exp_dt:.6f}s")
                        break

    images_dir = root / "images"
    cam_feats = [k for k in features if k.startswith("observation.images.")]
    if images_dir.exists():
        for cf in cam_feats:
            for ep in episodes:
                ep_num = int(ep.get("episode_index", 0))
                ep_img_dir = images_dir / cf / f"episode_{ep_num:06d}"
                if not ep_img_dir.exists():
                    errors.append(f"Missing camera images directory: {ep_img_dir.relative_to(root)}")
                    continue
                frames = [p for p in ep_img_dir.iterdir() if p.is_file() and p.suffix.lower() in {".png", ".jpg", ".jpeg"}]
                if len(frames) != int(ep.get("length", 0)):
                    errors.append(
                        f"Camera image count mismatch in {ep_img_dir.relative_to(root)}: {len(frames)} != {ep['length']}"
                    )

    if not pyarrow_verified:
        warnings.append("pyarrow not installed; validated via pure-stdlib PAR1 + Thrift parser")

    return ValidationResult(
        passed=len(errors) == 0,
        format="lerobot_v2",
        path=str(root),
        errors=errors,
        warnings=warnings,
        summary={
            "codebase_version": ver,
            "fps": fps_f,
            "total_episodes": total_episodes,
            "total_frames": total_frames,
            "parquet_rows": parquet_rows_total,
            "pyarrow_verified": pyarrow_verified,
        },
    )


def load_lerobot(dataset_dir: str | Path, *, strict: bool = True) -> dict[str, Any]:
    """Load a LeRobot v2 dataset directory (metadata, Parquet footers, and full rows if pyarrow is present)."""
    root = Path(dataset_dir)
    res = validate_lerobot(root)
    if strict and not res.passed:
        raise ValueError(f"Invalid LeRobot v2 dataset at {root}: {'; '.join(res.errors)}")

    info = json.loads((root / "meta" / "info.json").read_text(encoding="utf-8"))
    episodes_meta = [
        json.loads(ln)
        for ln in (root / "meta" / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
        if ln.strip()
    ]
    tasks = [
        json.loads(ln)
        for ln in (root / "meta" / "tasks.jsonl").read_text(encoding="utf-8").splitlines()
        if ln.strip()
    ]
    episodes: list[dict[str, Any]] = []
    for ep in episodes_meta:
        ep_num = int(ep["episode_index"])
        pq_path = sorted(root.glob(f"data/chunk-*/episode_{ep_num:06d}.parquet"))[0]
        footer = parse_parquet_footer(pq_path)
        rows = _try_read_parquet_rows(pq_path)
        episodes.append(
            {
                "episode_index": ep_num,
                "length": int(ep["length"]),
                "tasks": ep.get("tasks", []),
                "parquet_path": str(pq_path),
                "parquet_meta": footer,
                "steps": rows if rows is not None else [],
            }
        )
    return {
        "format": "lerobot_v2",
        "root": str(root),
        "info": info,
        "tasks": tasks,
        "episodes": episodes,
        "validation": res,
    }


# ---------------------------------------------------------------------------
# RLDS Validator & Loader
# ---------------------------------------------------------------------------


def validate_rlds(dataset_dir: str | Path) -> ValidationResult:
    """Validate an RLDS dataset directory (`dataset_info.json`, `features.json`, `episodes/*.jsonl`)."""
    root = Path(dataset_dir)
    try:
        return _validate_rlds_inner(root)
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        OSError,
        UnicodeDecodeError,
        json.JSONDecodeError,
        struct.error,
        OverflowError,
    ) as exc:
        return ValidationResult(
            passed=False,
            format="rlds",
            path=str(root),
            errors=[f"RLDS validation error: {exc}"],
        )


def _validate_rlds_inner(root: Path) -> ValidationResult:
    errors: list[str] = []

    info_path = root / "dataset_info.json"
    feat_path = root / "features.json"
    for req in (info_path, feat_path):
        if not req.exists():
            errors.append(f"Missing required RLDS file: {req.relative_to(root)}")
    if errors:
        return ValidationResult(passed=False, format="rlds", path=str(root), errors=errors)

    info = json.loads(info_path.read_text(encoding="utf-8"))
    features = json.loads(feat_path.read_text(encoding="utf-8"))
    if not isinstance(info, dict) or not isinstance(features, dict):
        return ValidationResult(
            passed=False,
            format="rlds",
            path=str(root),
            errors=["RLDS dataset_info.json and features.json must be JSON objects"],
        )
    feat_map = features.get("steps", features)
    if not isinstance(feat_map, dict):
        errors.append("RLDS features.json 'steps' must be an object")
        feat_map = {}
    for req_k in REQUIRED_RLDS_FEATURES:
        if req_k not in feat_map:
            errors.append(f"RLDS features.json missing required step feature {req_k!r}")

    shards = sorted((root / "episodes").glob("*.jsonl")) if (root / "episodes").exists() else []
    if not shards:
        errors.append("No RLDS episode shards found under episodes/*.jsonl")
        return ValidationResult(passed=False, format="rlds", path=str(root), errors=errors)

    total_steps = 0
    human_steps = 0
    action_dim: int | None = None
    for shard in shards:
        rows: list[Any] = []
        shard_bad = False
        for ln_no, ln in enumerate(shard.read_text(encoding="utf-8").splitlines(), start=1):
            if not ln.strip():
                continue
            try:
                obj = json.loads(ln)
            except json.JSONDecodeError as exc:
                errors.append(f"Invalid JSON in {shard.name}:{ln_no}: {exc}")
                shard_bad = True
                break
            if not isinstance(obj, dict):
                errors.append(f"{shard.name}:{ln_no}: step must be a JSON object")
                shard_bad = True
                break
            rows.append(obj)
        if shard_bad:
            continue
        if not rows:
            errors.append(f"Empty RLDS episode shard: {shard.name}")
            continue
        prev_ts: float | None = None
        for idx, st in enumerate(rows):
            total_steps += 1
            if st.get("is_first") is not (idx == 0):
                errors.append(f"{shard.name} step {idx}: invalid is_first={st.get('is_first')!r}")
                break
            if st.get("is_last") is not (idx == len(rows) - 1):
                errors.append(f"{shard.name} step {idx}: invalid is_last={st.get('is_last')!r}")
                break
            if not isinstance(st.get("is_terminal"), bool):
                errors.append(f"{shard.name} step {idx}: is_terminal must be bool")
                break
            if not isinstance(st.get("is_human_intervention"), bool):
                errors.append(f"{shard.name} step {idx}: is_human_intervention must be bool")
                break
            if st["is_human_intervention"]:
                human_steps += 1

            obs = st.get("observation")
            if not isinstance(obs, dict):
                errors.append(f"{shard.name} step {idx}: observation must be dict")
                break
            state = obs.get("state", obs.get("qpos"))
            if not isinstance(state, list) or not state or not all(_is_finite_number(x) for x in state):
                errors.append(f"{shard.name} step {idx}: observation missing finite state vector")
                break
            if not any(k in obs for k in ("images", "cameras", "image")):
                errors.append(f"{shard.name} step {idx}: observation missing camera refs")
                break

            ts = obs.get("timestamp", st.get("timestamp"))
            if not _is_finite_number(ts):
                errors.append(f"{shard.name} step {idx}: missing finite timestamp")
                break
            if prev_ts is not None and float(ts) <= prev_ts:
                errors.append(f"{shard.name} step {idx}: non-monotonic timestamp ({ts} <= {prev_ts})")
                break
            prev_ts = float(ts)

            act = st.get("action")
            if not isinstance(act, list) or not act or not all(_is_finite_number(x) for x in act):
                errors.append(f"{shard.name} step {idx}: action must be non-empty finite numeric list")
                break
            if action_dim is None:
                action_dim = len(act)
            elif len(act) != action_dim:
                errors.append(f"{shard.name} step {idx}: action dim mismatch ({len(act)} != {action_dim})")
                break

            rew = st.get("reward")
            disc = st.get("discount")
            if not _is_finite_number(rew):
                errors.append(f"{shard.name} step {idx}: invalid reward {rew!r}")
                break
            if not _is_finite_number(disc) or not (0.0 <= float(disc) <= 1.0):
                errors.append(f"{shard.name} step {idx}: invalid discount {disc!r}")
                break

    if "total_steps" in info:
        if not _is_strict_int(info["total_steps"]) or info["total_steps"] != total_steps:
            errors.append(
                f"RLDS total_steps mismatch or invalid int: counted {total_steps} vs dataset_info.json={info['total_steps']!r}"
            )
    if "total_episodes" in info and (
        not _is_strict_int(info["total_episodes"]) or info["total_episodes"] != len(shards)
    ):
        errors.append(
            f"RLDS total_episodes mismatch or invalid int: counted {len(shards)} vs dataset_info.json={info['total_episodes']!r}"
        )

    return ValidationResult(
        passed=len(errors) == 0,
        format="rlds",
        path=str(root),
        errors=errors,
        summary={
            "total_episodes": len(shards),
            "total_steps": total_steps,
            "human_intervention_steps": human_steps,
            "action_dim": action_dim,
        },
    )


def load_rlds(dataset_dir: str | Path, *, strict: bool = True) -> dict[str, Any]:
    """Load an RLDS dataset directory into structured Python dicts."""
    root = Path(dataset_dir)
    res = validate_rlds(root)
    if strict and not res.passed:
        raise ValueError(f"Invalid RLDS dataset at {root}: {'; '.join(res.errors)}")

    info = json.loads((root / "dataset_info.json").read_text(encoding="utf-8"))
    features = json.loads((root / "features.json").read_text(encoding="utf-8"))
    episodes: list[dict[str, Any]] = []
    for ep_idx, shard in enumerate(sorted((root / "episodes").glob("*.jsonl"))):
        steps = [json.loads(ln) for ln in shard.read_text(encoding="utf-8").splitlines() if ln.strip()]
        episodes.append({"episode_index": ep_idx, "path": str(shard), "steps": steps})
    return {
        "format": "rlds",
        "root": str(root),
        "dataset_info": info,
        "features": features,
        "episodes": episodes,
        "validation": res,
    }


# ---------------------------------------------------------------------------
# `.actuabundle` Deterministic ZIP Validator & Loader
# ---------------------------------------------------------------------------


def validate_actuabundle(bundle_path: str | Path) -> ValidationResult:
    """Validate a deterministic ZIP `.actuabundle` archive (zip-slip, zip-bomb, required members, SHA-256)."""
    p = Path(bundle_path)
    try:
        return _validate_actuabundle_inner(p)
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        OSError,
        UnicodeDecodeError,
        json.JSONDecodeError,
        zipfile.BadZipFile,
        struct.error,
        OverflowError,
    ) as exc:
        return ValidationResult(
            passed=False,
            format="actuabundle",
            path=str(p),
            errors=[f".actuabundle validation error: {exc}"],
        )


def _validate_actuabundle_inner(p: Path) -> ValidationResult:
    errors: list[str] = []
    if not p.exists():
        return ValidationResult(passed=False, format="actuabundle", path=str(p), errors=[f"Bundle not found: {p}"])
    if not zipfile.is_zipfile(p):
        return ValidationResult(
            passed=False, format="actuabundle", path=str(p), errors=[f"Not a valid ZIP archive: {p.name}"]
        )

    summary: dict[str, Any] = {}
    with zipfile.ZipFile(p, "r") as zf:
        infos = zf.infolist()
        if len(infos) > MAX_BUNDLE_MEMBERS:
            return ValidationResult(
                passed=False,
                format="actuabundle",
                path=str(p),
                errors=[f"ZIP archive member count {len(infos)} exceeds limit ({MAX_BUNDLE_MEMBERS})"],
            )

        info_by_name: dict[str, zipfile.ZipInfo] = {}
        for info in infos:
            name = info.filename
            if name in info_by_name:
                errors.append(f"Duplicate ZIP member name rejected: {name!r}")
                continue
            if not _is_safe_zip_member(name):
                errors.append(f"Unsafe ZIP member path (zip-slip/colon rejected): {name!r}")
            if not _is_regular_zip_entry(info):
                errors.append(f"Unsupported non-regular UNIX ZIP entry mode for {name!r}")
            info_by_name[name] = info

        for req in REQUIRED_ACTUABUNDLE_MEMBERS:
            if req not in info_by_name:
                errors.append(f"Missing required .actuabundle member: {req!r}")
        if errors:
            return ValidationResult(passed=False, format="actuabundle", path=str(p), errors=errors)

        remaining_total = [MAX_BUNDLE_TOTAL_BYTES]
        manifest_raw = _read_zip_member_bounded(zf, info_by_name["manifest.json"], remaining_total)
        manifest = json.loads(manifest_raw.decode("utf-8"))
        if not isinstance(manifest, dict):
            return ValidationResult(
                passed=False,
                format="actuabundle",
                path=str(p),
                errors=["manifest.json must be a JSON object"],
            )

        files_map = manifest.get("files", {})
        cached_members: dict[str, bytes] = {}
        if not isinstance(files_map, dict) or not files_map:
            errors.append("manifest.json missing non-empty 'files' SHA-256 table")
        else:
            for member_name in info_by_name:
                if member_name != "manifest.json" and member_name not in files_map:
                    errors.append(
                        f"Unsigned extra archive member {member_name!r} missing from manifest.json 'files'"
                    )
            for member, expected_sha in files_map.items():
                if not isinstance(expected_sha, str):
                    errors.append(f"Invalid SHA-256 entry for {member!r}")
                    continue
                if member not in info_by_name:
                    errors.append(f"manifest.json references missing member {member!r}")
                    continue
                raw = _read_zip_member_bounded(zf, info_by_name[member], remaining_total)
                cached_members[member] = raw
                actual_sha = hashlib.sha256(raw).hexdigest()
                if actual_sha != expected_sha:
                    errors.append(
                        f"SHA-256 mismatch for {member!r}: expected {expected_sha}, got {actual_sha}"
                    )

        ilog_raw = cached_members.get("intervention_log.json")
        if ilog_raw is None:
            ilog_raw = _read_zip_member_bounded(zf, info_by_name["intervention_log.json"], remaining_total)
        ilog = json.loads(ilog_raw.decode("utf-8"))
        events = ilog.get("events", []) if isinstance(ilog, dict) else None
        if not isinstance(events, list):
            errors.append("intervention_log.json 'events' must be a list")
        else:
            prev_step = -1
            for idx, ev in enumerate(events):
                if not isinstance(ev, dict):
                    errors.append(f"intervention_log event[{idx}] must be an object")
                    break
                step = ev.get("sim_step", ev.get("step"))
                if not _is_strict_int(step) or step < 0:
                    errors.append(f"intervention_log event[{idx}] invalid integer sim_step: {step!r}")
                    break
                if step < prev_step:
                    errors.append(f"intervention_log event[{idx}] non-monotonic step {step} < {prev_step}")
                    break
                prev_step = step

        th_raw = cached_members.get("trajectory_hashes.json")
        if th_raw is None:
            th_raw = _read_zip_member_bounded(zf, info_by_name["trajectory_hashes.json"], remaining_total)
        th = json.loads(th_raw.decode("utf-8"))
        if not isinstance(th, dict):
            errors.append("trajectory_hashes.json must be a JSON object")
            th = {}
        summary = {
            "scene_name": manifest.get("scene_name"),
            "seed": manifest.get("seed"),
            "steps": manifest.get("steps"),
            "interventions": len(events) if isinstance(events, list) else 0,
            "state_sha256": th.get("state_sha256"),
            "trajectory_sha256": th.get("trajectory_sha256"),
        }

    return ValidationResult(
        passed=len(errors) == 0,
        format="actuabundle",
        path=str(p),
        errors=errors,
        summary=summary,
    )


def load_actuabundle(bundle_path: str | Path, *, strict: bool = True) -> dict[str, Any]:
    """Load a validated `.actuabundle` ZIP archive into memory with bounded streaming reads."""
    p = Path(bundle_path)
    res = validate_actuabundle(p)
    if strict and not res.passed:
        raise ValueError(f"Invalid .actuabundle at {p}: {'; '.join(res.errors)}")

    with zipfile.ZipFile(p, "r") as zf:
        infos = zf.infolist()
        if len(infos) > MAX_BUNDLE_MEMBERS:
            raise ValueError(f"ZIP archive member count {len(infos)} exceeds limit ({MAX_BUNDLE_MEMBERS})")
        info_by_name = {info.filename: info for info in infos}
        remaining_total = [MAX_BUNDLE_TOTAL_BYTES]

        def _load_member(name: str) -> bytes:
            if name not in info_by_name:
                raise ValueError(f"Missing .actuabundle member: {name!r}")
            return _read_zip_member_bounded(zf, info_by_name[name], remaining_total)

        manifest = json.loads(_load_member("manifest.json").decode("utf-8"))
        scene_dsl = _load_member("scene.actua").decode("utf-8")
        intervention_log = json.loads(_load_member("intervention_log.json").decode("utf-8"))
        actions = json.loads(_load_member("actions.json").decode("utf-8"))
        trajectory_hashes = json.loads(_load_member("trajectory_hashes.json").decode("utf-8"))
        vfs_assets = {
            name[4:]: _load_member(name)
            for name in sorted(info_by_name)
            if name.startswith("vfs/") and not name.endswith("/")
        }
    return {
        "format": "actuabundle",
        "path": str(p),
        "manifest": manifest,
        "scene_dsl": scene_dsl,
        "intervention_log": intervention_log,
        "actions": actions,
        "trajectory_hashes": trajectory_hashes,
        "vfs_assets": vfs_assets,
        "validation": res,
    }


# ---------------------------------------------------------------------------
# DAgger Human Intervention Segment Extractor
# ---------------------------------------------------------------------------


def _step_is_human(step: dict[str, Any]) -> bool:
    if isinstance(step.get("is_human_intervention"), bool):
        return bool(step["is_human_intervention"])
    return str(step.get("control_state", "")) in HUMAN_INTERVENTION_STATES


def _step_state(step: dict[str, Any]) -> list[float]:
    if "observation.state" in step and isinstance(step["observation.state"], list):
        return [float(x) for x in step["observation.state"]]
    obs = step.get("observation")
    if isinstance(obs, dict):
        s = obs.get("state", obs.get("qpos", []))
        if isinstance(s, list):
            return [float(x) for x in s]
    return []


def _step_timestamp(step: dict[str, Any], fallback_idx: int) -> float:
    if _is_finite_number(step.get("timestamp")):
        return float(step["timestamp"])
    obs = step.get("observation")
    if isinstance(obs, dict) and _is_finite_number(obs.get("timestamp")):
        return float(obs["timestamp"])
    return float(fallback_idx)


def extract_dagger_interventions(
    dataset_or_episode: dict[str, Any] | list[dict[str, Any]],
    *,
    context_before: int = 0,
    context_after: int = 0,
) -> list[DaggerSegment]:
    """Extract contiguous human takeover / handoff-blending correction segments for DAgger.

    Accepts:
    - A loaded RLDS or LeRobot v2 dataset dict (`{"episodes": [...]}`)
    - A single episode dict (`{"episode_index": 0, "steps": [...]}`)
    - A raw list of step dicts (`[{"is_human_intervention": True, ...}, ...]`)
    """
    ctx_pre = max(0, int(context_before))
    ctx_post = max(0, int(context_after))

    episodes_to_scan: list[tuple[int, list[dict[str, Any]]]] = []
    if isinstance(dataset_or_episode, list):
        episodes_to_scan.append((0, dataset_or_episode))
    elif isinstance(dataset_or_episode, dict):
        if "episodes" in dataset_or_episode and isinstance(dataset_or_episode["episodes"], list):
            for idx, ep in enumerate(dataset_or_episode["episodes"]):
                if isinstance(ep, dict):
                    ep_num = int(ep.get("episode_index", idx))
                    steps = ep.get("steps", [])
                    if isinstance(steps, list):
                        episodes_to_scan.append((ep_num, steps))
        elif "steps" in dataset_or_episode and isinstance(dataset_or_episode["steps"], list):
            ep_num = int(dataset_or_episode.get("episode_index", 0))
            episodes_to_scan.append((ep_num, dataset_or_episode["steps"]))
        else:
            raise ValueError("Expected dataset dict with 'episodes', episode dict with 'steps', or list of steps")
    else:
        raise ValueError("dataset_or_episode must be a dict or list of step dicts")

    segments: list[DaggerSegment] = []
    for ep_idx, steps in episodes_to_scan:
        n = len(steps)
        i = 0
        while i < n:
            if not _step_is_human(steps[i]):
                i += 1
                continue
            start = i
            while i < n and _step_is_human(steps[i]):
                i += 1
            end = i - 1
            span = steps[start : end + 1]
            c_before = steps[max(0, start - ctx_pre) : start] if ctx_pre > 0 else []
            c_after = steps[end + 1 : min(n, end + 1 + ctx_post)] if ctx_post > 0 else []
            segments.append(
                DaggerSegment(
                    episode_index=ep_idx,
                    start_frame=start,
                    end_frame=end,
                    length=len(span),
                    control_states=[str(s.get("control_state", "HUMAN_TAKEOVER")) for s in span],
                    actions=[[float(x) for x in s.get("action", [])] for s in span],
                    states=[_step_state(s) for s in span],
                    timestamps=[_step_timestamp(s, start + k) for k, s in enumerate(span)],
                    context_before=list(c_before),
                    context_after=list(c_after),
                )
            )
    return segments


__all__ = [
    "REQUIRED_LEROBOT_FEATURES",
    "REQUIRED_RLDS_FEATURES",
    "REQUIRED_ACTUABUNDLE_MEMBERS",
    "HUMAN_INTERVENTION_STATES",
    "ValidationResult",
    "DaggerSegment",
    "parse_parquet_footer",
    "validate_lerobot",
    "load_lerobot",
    "validate_rlds",
    "load_rlds",
    "validate_actuabundle",
    "load_actuabundle",
    "extract_dagger_interventions",
]
