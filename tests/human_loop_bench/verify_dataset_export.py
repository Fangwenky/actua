#!/usr/bin/env python3
"""LeRobot v2 & RLDS Demonstration Dataset validator for Actua Phase 3 (M3 Gate 4).

Aligned with PRD Section 1.3 (Phase 3 Gate #4) and Section 3.2 (`export` formats
`lerobot` and `rlds` with `include_human_mask=true`):
  - **LeRobot v2 checks (`--lerobot-dir <path>`)**:
      1. Required metadata files (`meta/info.json`, `meta/episodes.jsonl`, `meta/tasks.jsonl`,
         optional `meta/episodes_stats.jsonl`), `codebase_version` `v2.x`, `fps > 0`,
         `total_episodes`, `total_frames`, and required features (`observation.state`,
         `action`, `timestamp`, `frame_index`, `episode_index`, `index`, boolean
         `is_human_intervention`, and camera image/video features).
      2. Episode & frame count consistency across `meta/info.json`, `meta/episodes.jsonl`,
         and Parquet shards under `data/chunk-*/episode_*.parquet`.
      3. Pure-Python stdlib Parquet binary & Thrift Compact Protocol `FileMetaData`
         validation (`PAR1` header + `PAR1` footer + valid footer length + schema columns +
         exact `num_rows`), PLUS deep `pyarrow.parquet` column/null/monotonic-timestamp/
         shape verification whenever `pyarrow` is installed!
      4. Camera media alignment when `images/` or `videos/` directories are present.
  - **RLDS checks (`--rlds-dir <path>`)**:
      1. Required manifest (`dataset_info.json`, `features.json`) and episode shards
         under `episodes/*.jsonl`.
      2. Step-level schema: `is_first` (True only on step 0), `is_last` (True only on
         final step), `is_terminal`, `observation` (proprio + camera refs + timestamp),
         `action`, `reward`, `discount`, and boolean `is_human_intervention` mask on every step.
      3. Timestamp monotonicity & zero dropped/misaligned steps.
  - `--self-test` synthesizes valid LeRobot v2 + RLDS datasets and executes 3 negative tests:
      1. Deleted `is_human_intervention` mask -> rejected.
      2. Row-count / timestamp misalignment -> rejected.
      3. Corrupted Parquet footer magic -> rejected.

Zero required external dependencies (Python 3 stdlib primary; auto-upgrades with `pyarrow`
when available).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import shutil
import struct
import sys
import tempfile
from pathlib import Path
from typing import Any

REQUIRED_LEROBOT_FEATURES = (
    "observation.state",
    "action",
    "timestamp",
    "frame_index",
    "episode_index",
    "index",
    "is_human_intervention",
)


# ---------------------------------------------------------------------------
# Pure-Python Parquet Thrift Compact Protocol Reader & Minimal Writer
# ---------------------------------------------------------------------------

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


def _skip_thrift_value(buf: bytes, pos: int, ftype: int) -> int:
    if ftype in (1, 2):  # BOOL true/false encoded in field header
        return pos
    if ftype == 3:  # BYTE
        return pos + 1
    if ftype in (4, 5, 6):  # I16, I32, I64 (zigzag varint)
        _, pos = _decode_varint(buf, pos)
        return pos
    if ftype == 7:  # DOUBLE (8 bytes)
        return pos + 8
    if ftype == 8:  # BINARY / STRING
        length, pos = _decode_varint(buf, pos)
        return pos + length
    if ftype in (9, 10):  # LIST / SET
        size_and_type = buf[pos]
        pos += 1
        size = (size_and_type >> 4) & 0x0F
        elem_type = size_and_type & 0x0F
        if size == 15:
            size, pos = _decode_varint(buf, pos)
        for _ in range(size):
            pos = _skip_thrift_value(buf, pos, elem_type)
        return pos
    if ftype == 11:  # MAP
        size, pos = _decode_varint(buf, pos)
        if size == 0:
            return pos
        kv = buf[pos]
        pos += 1
        k_type = (kv >> 4) & 0x0F
        v_type = kv & 0x0F
        for _ in range(size):
            pos = _skip_thrift_value(buf, pos, k_type)
            pos = _skip_thrift_value(buf, pos, v_type)
        return pos
    if ftype == 12:  # STRUCT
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
            pos = _skip_thrift_value(buf, pos, child_type)
    raise ValueError(f"Unsupported Thrift Compact wire type: {ftype}")


def _parse_schema_element(buf: bytes, pos: int) -> tuple[dict[str, Any], int]:
    elem: dict[str, Any] = {}
    last_fid = 0
    while True:
        if pos >= len(buf):
            raise ValueError("Truncated Parquet SchemaElement")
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

        if fid == 4 and ftype == 8:  # name: string
            length, pos = _decode_varint(buf, pos)
            elem["name"] = buf[pos : pos + length].decode("utf-8", errors="replace")
            pos += length
        elif fid == 5 and ftype == 5:  # num_children: i32
            zz, pos = _decode_varint(buf, pos)
            elem["num_children"] = _decode_zigzag(zz)
        elif fid == 1 and ftype == 5:  # physical type enum: i32
            zz, pos = _decode_varint(buf, pos)
            elem["type"] = _decode_zigzag(zz)
        else:
            pos = _skip_thrift_value(buf, pos, ftype)


def parse_parquet_thrift_footer(footer_bytes: bytes) -> dict[str, Any]:
    """Parse Parquet FileMetaData (version, schema names, num_rows) using pure-Python Thrift Compact."""
    pos = 0
    last_fid = 0
    version: int | None = None
    num_rows: int | None = None
    schema_elements: list[dict[str, Any]] = []

    while pos < len(footer_bytes):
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

        if fid == 1 and ftype == 5:  # version (i32)
            zz, pos = _decode_varint(footer_bytes, pos)
            version = _decode_zigzag(zz)
        elif fid == 2 and ftype == 9:  # schema (list<SchemaElement>)
            size_and_type = footer_bytes[pos]
            pos += 1
            size = (size_and_type >> 4) & 0x0F
            elem_type = size_and_type & 0x0F
            if size == 15:
                size, pos = _decode_varint(footer_bytes, pos)
            if elem_type != 12:
                raise ValueError(f"Expected struct list for Parquet schema, got type {elem_type}")
            for _ in range(size):
                elem, pos = _parse_schema_element(footer_bytes, pos)
                schema_elements.append(elem)
        elif fid == 3 and ftype == 6:  # num_rows (i64)
            zz, pos = _decode_varint(footer_bytes, pos)
            num_rows = _decode_zigzag(zz)
        else:
            pos = _skip_thrift_value(footer_bytes, pos, ftype)

    # Top-level column names: skip root element (index 0); capture direct child names of root
    top_columns: list[str] = []
    all_names = [e["name"] for e in schema_elements if "name" in e]
    if schema_elements:
        root_children = int(schema_elements[0].get("num_children", len(schema_elements) - 1))
        idx = 1
        def consume_node(cur_idx: int) -> int:
            n_ch = int(schema_elements[cur_idx].get("num_children", 0))
            nxt = cur_idx + 1
            for _ in range(n_ch):
                if nxt < len(schema_elements):
                    nxt = consume_node(nxt)
            return nxt

        for _ in range(root_children):
            if idx >= len(schema_elements):
                break
            if "name" in schema_elements[idx]:
                top_columns.append(schema_elements[idx]["name"])
            idx = consume_node(idx)

    return {
        "version": version,
        "num_rows": num_rows,
        "top_columns": top_columns,
        "all_schema_names": all_names,
    }


def write_minimal_parquet_stdlib(path: Path, columns: list[str], num_rows: int) -> None:
    """Write a minimal valid Parquet binary (PAR1 + Thrift Compact FileMetaData + PAR1) using stdlib."""
    def encode_field_header(fid: int, prev_fid: int, ftype: int) -> bytes:
        delta = fid - prev_fid
        if 0 < delta <= 15:
            return bytes([(delta << 4) | ftype])
        return bytes([ftype]) + _encode_varint(_encode_zigzag(fid))

    def encode_schema_elem(name: str, num_children: int | None = None, phys_type: int | None = None) -> bytes:
        b = bytearray()
        prev = 0
        if phys_type is not None:
            b.extend(encode_field_header(1, prev, 5))
            b.extend(_encode_varint(_encode_zigzag(phys_type)))
            prev = 1
        raw_name = name.encode("utf-8")
        b.extend(encode_field_header(4, prev, 8))
        b.extend(_encode_varint(len(raw_name)))
        b.extend(raw_name)
        prev = 4
        if num_children is not None:
            b.extend(encode_field_header(5, prev, 5))
            b.extend(_encode_varint(_encode_zigzag(num_children)))
            prev = 5
        b.append(0)
        return bytes(b)

    footer = bytearray()
    # field 1: version = 1 (i32)
    footer.extend(encode_field_header(1, 0, 5))
    footer.extend(_encode_varint(_encode_zigzag(1)))
    # field 2: schema list<SchemaElement>
    elems = [encode_schema_elem("schema", num_children=len(columns))]
    for col in columns:
        elems.append(encode_schema_elem(col, phys_type=0 if col == "is_human_intervention" else 5))
    footer.extend(encode_field_header(2, 1, 9))
    if len(elems) < 15:
        footer.append((len(elems) << 4) | 12)
    else:
        footer.append((15 << 4) | 12)
        footer.extend(_encode_varint(len(elems)))
    for e in elems:
        footer.extend(e)
    # field 3: num_rows (i64)
    footer.extend(encode_field_header(3, 2, 6))
    footer.extend(_encode_varint(_encode_zigzag(num_rows)))
    # field 4: row_groups empty list<RowGroup>
    footer.extend(encode_field_header(4, 3, 9))
    footer.append((0 << 4) | 12)
    # end of FileMetaData struct
    footer.append(0)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        f.write(b"PAR1")
        f.write(footer)
        f.write(struct.pack("<I", len(footer)))
        f.write(b"PAR1")


def inspect_parquet_file(path: Path) -> tuple[dict[str, Any], list[str]]:
    """Inspect a Parquet file using stdlib magic/Thrift parser + optional pyarrow deep checks."""
    errors: list[str] = []
    info: dict[str, Any] = {
        "path": str(path),
        "size_bytes": 0,
        "header_magic_ok": False,
        "footer_magic_ok": False,
        "thrift_num_rows": None,
        "thrift_columns": [],
        "pyarrow_verified": False,
    }

    if not path.exists():
        return info, [f"Parquet file missing: {path}"]

    data = path.read_bytes()
    info["size_bytes"] = len(data)
    if len(data) < 12:
        return info, [f"Parquet file truncated (<12 bytes): {path.name}"]

    info["header_magic_ok"] = data[:4] == b"PAR1"
    info["footer_magic_ok"] = data[-4:] == b"PAR1"
    if not info["header_magic_ok"]:
        errors.append(f"Invalid Parquet header magic in {path.name}: {data[:4]!r} != b'PAR1'")
    if not info["footer_magic_ok"]:
        errors.append(f"Invalid Parquet footer magic in {path.name}: {data[-4:]!r} != b'PAR1'")

    footer_len = struct.unpack("<I", data[-8:-4])[0]
    if footer_len == 0 or footer_len > len(data) - 12:
        errors.append(f"Invalid Parquet Thrift footer length in {path.name}: {footer_len} (file={len(data)}B)")
    elif not errors:
        footer_bytes = data[len(data) - 8 - footer_len : len(data) - 8]
        try:
            meta = parse_parquet_thrift_footer(footer_bytes)
            info["thrift_num_rows"] = meta["num_rows"]
            info["thrift_columns"] = meta["top_columns"]
            if meta["num_rows"] is None or meta["num_rows"] < 0:
                errors.append(f"Parquet Thrift metadata missing valid num_rows in {path.name}")
        except Exception as exc:
            errors.append(f"Failed to parse Parquet Thrift footer in {path.name}: {exc}")

    return info, errors


def deep_check_parquet_with_pyarrow(
    path: Path,
    *,
    expected_rows: int,
    expected_fps: float,
    expected_episode_index: int,
) -> tuple[bool, list[str]]:
    """If pyarrow is installed, verify exact rows, columns, boolean mask, timestamps, and shapes."""
    try:
        import pyarrow.parquet as pq  # type: ignore
    except ImportError:
        return False, []

    errors: list[str] = []
    try:
        table = pq.read_table(path)
    except Exception as exc:
        return True, [f"pyarrow failed to read {path.name}: {exc}"]

    if table.num_rows != expected_rows:
        errors.append(f"pyarrow row count mismatch in {path.name}: got {table.num_rows}, expected {expected_rows}")

    cols = set(table.column_names)
    for req in REQUIRED_LEROBOT_FEATURES:
        if req not in cols:
            errors.append(f"pyarrow missing required column {req!r} in {path.name}")

    if errors:
        return True, errors

    mask_col = table["is_human_intervention"]
    if mask_col.null_count > 0:
        errors.append(f"{path.name}: is_human_intervention has {mask_col.null_count} nulls")
    mask_vals = mask_col.to_pylist()
    if not all(isinstance(v, bool) for v in mask_vals):
        errors.append(f"{path.name}: is_human_intervention must contain strictly bool values")

    ts_vals = table["timestamp"].to_pylist()
    fi_vals = table["frame_index"].to_pylist()
    ep_vals = table["episode_index"].to_pylist()

    expected_dt = 1.0 / expected_fps
    for i in range(len(ts_vals)):
        if fi_vals[i] != i:
            errors.append(f"{path.name}: frame_index[{i}]={fi_vals[i]} != {i}")
            break
        if ep_vals[i] != expected_episode_index:
            errors.append(f"{path.name}: episode_index[{i}]={ep_vals[i]} != {expected_episode_index}")
            break
        if i > 0:
            dt_step = float(ts_vals[i]) - float(ts_vals[i - 1])
            if dt_step <= 0.0 or abs(dt_step - expected_dt) > max(1e-3, 0.25 * expected_dt):
                errors.append(
                    f"{path.name}: misaligned timestamp at frame {i} (dt={dt_step:.6f}s vs 1/fps={expected_dt:.6f}s)"
                )
                break

    for vec_col in ("observation.state", "action"):
        rows = table[vec_col].to_pylist()
        if not rows or not isinstance(rows[0], list) or len(rows[0]) == 0:
            errors.append(f"{path.name}: {vec_col} must be non-empty numeric vectors")
        else:
            dim = len(rows[0])
            for r_idx, vec in enumerate(rows):
                if not isinstance(vec, list) or len(vec) != dim or not all(math.isfinite(float(x)) for x in vec):
                    errors.append(f"{path.name}: inconsistent or non-finite {vec_col} at row {r_idx}")
                    break

    return True, errors


# ---------------------------------------------------------------------------
# LeRobot v2 Dataset Validator
# ---------------------------------------------------------------------------

def validate_lerobot_v2(root: Path) -> dict[str, Any]:
    errors: list[str] = []
    warnings: list[str] = []

    info_path = root / "meta" / "info.json"
    episodes_path = root / "meta" / "episodes.jsonl"
    tasks_path = root / "meta" / "tasks.jsonl"
    stats_path = root / "meta" / "episodes_stats.jsonl"

    for p in (info_path, episodes_path, tasks_path):
        if not p.exists():
            errors.append(f"Missing required LeRobot v2 metadata file: {p.relative_to(root)}")

    if errors:
        return {"passed": False, "format": "lerobot_v2", "root": str(root), "errors": errors, "warnings": warnings}

    info = json.loads(info_path.read_text(encoding="utf-8"))
    codebase_ver = str(info.get("codebase_version", ""))
    if not codebase_ver.startswith("v2."):
        errors.append(f"meta/info.json codebase_version must be v2.x, got {codebase_ver!r}")

    fps = float(info.get("fps", 0))
    if fps <= 0 or not math.isfinite(fps):
        errors.append(f"meta/info.json fps must be > 0, got {fps!r}")

    total_episodes = info.get("total_episodes")
    total_frames = info.get("total_frames")
    if not isinstance(total_episodes, int) or total_episodes <= 0:
        errors.append(f"meta/info.json total_episodes must be positive int, got {total_episodes!r}")
    if not isinstance(total_frames, int) or total_frames <= 0:
        errors.append(f"meta/info.json total_frames must be positive int, got {total_frames!r}")

    features = info.get("features", {})
    if not isinstance(features, dict):
        errors.append("meta/info.json 'features' must be a dict")
        features = {}
    else:
        for req_feat in REQUIRED_LEROBOT_FEATURES:
            if req_feat not in features:
                errors.append(f"meta/info.json missing required feature: {req_feat!r}")
        mask_feat = features.get("is_human_intervention")
        if isinstance(mask_feat, dict):
            dtype = str(mask_feat.get("dtype", "")).lower()
            if dtype not in {"bool", "boolean"}:
                errors.append(f"Feature 'is_human_intervention' must have bool dtype, got {dtype!r}")

        cam_features = [k for k in features if k.startswith("observation.images.")]
        if not cam_features:
            errors.append("meta/info.json must declare at least one camera feature ('observation.images.*')")
        else:
            for cf in cam_features:
                cdef = features[cf]
                cdtype = str(cdef.get("dtype", "")).lower() if isinstance(cdef, dict) else ""
                if cdtype not in {"image", "video"}:
                    errors.append(f"Camera feature {cf!r} dtype must be 'image' or 'video', got {cdtype!r}")

    # Parse meta/episodes.jsonl
    episodes: list[dict[str, Any]] = []
    for lineno, line in enumerate(episodes_path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        try:
            ep = json.loads(line)
        except json.JSONDecodeError as exc:
            errors.append(f"Invalid JSON in meta/episodes.jsonl:{lineno}: {exc}")
            continue
        if not isinstance(ep.get("episode_index"), int) or not isinstance(ep.get("length"), int) or ep["length"] <= 0:
            errors.append(f"meta/episodes.jsonl:{lineno} requires integer episode_index and length > 0")
        episodes.append(ep)

    if isinstance(total_episodes, int) and len(episodes) != total_episodes:
        errors.append(f"Episode count mismatch: info.json={total_episodes} vs episodes.jsonl={len(episodes)}")

    ep_sum_frames = sum(int(ep.get("length", 0)) for ep in episodes)
    if isinstance(total_frames, int) and ep_sum_frames != total_frames:
        errors.append(f"Frame count mismatch: info.json={total_frames} vs sum(episodes.jsonl)={ep_sum_frames}")

    # Parse meta/tasks.jsonl
    tasks = [json.loads(ln) for ln in tasks_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
    if not tasks:
        errors.append("meta/tasks.jsonl must contain at least one task entry")

    if stats_path.exists():
        stats_lines = [json.loads(ln) for ln in stats_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
        if isinstance(total_episodes, int) and len(stats_lines) != total_episodes:
            errors.append(
                f"meta/episodes_stats.jsonl count mismatch: {len(stats_lines)} vs total_episodes={total_episodes}"
            )

    # Parquet files under data/chunk-*/episode_*.parquet
    parquet_files = sorted(root.glob("data/chunk-*/episode_*.parquet"))
    if isinstance(total_episodes, int) and len(parquet_files) != total_episodes:
        errors.append(
            f"Parquet file count mismatch: found {len(parquet_files)} under data/chunk-*, expected {total_episodes}"
        )

    pyarrow_used = False
    parquet_total_rows = 0
    for ep_idx, ep in enumerate(episodes):
        expected_rows = int(ep.get("length", 0))
        ep_num = int(ep.get("episode_index", ep_idx))
        matches = list(root.glob(f"data/chunk-*/episode_{ep_num:06d}.parquet"))
        if not matches:
            errors.append(f"Missing Parquet shard for episode_index={ep_num:06d}")
            continue
        pq_path = matches[0]
        pinfo, perrs = inspect_parquet_file(pq_path)
        errors.extend(perrs)
        if pinfo["thrift_num_rows"] is not None:
            parquet_total_rows += int(pinfo["thrift_num_rows"])
            if int(pinfo["thrift_num_rows"]) != expected_rows:
                errors.append(
                    f"Parquet row count mismatch in {pq_path.name}: "
                    f"parquet={pinfo['thrift_num_rows']} vs episodes.jsonl={expected_rows}"
                )
        if pinfo["thrift_columns"]:
            col_set = set(pinfo["thrift_columns"])
            for req_col in REQUIRED_LEROBOT_FEATURES:
                if req_col not in col_set:
                    errors.append(f"Parquet schema in {pq_path.name} missing required column: {req_col!r}")

        if not perrs and fps > 0:
            used_pa, pa_errs = deep_check_parquet_with_pyarrow(
                pq_path,
                expected_rows=expected_rows,
                expected_fps=fps,
                expected_episode_index=ep_num,
            )
            pyarrow_used = pyarrow_used or used_pa
            errors.extend(pa_errs)

    # Camera media alignment (when images/ or videos/ present)
    cam_features = [k for k in features if k.startswith("observation.images.")]
    media_checked = False
    images_dir = root / "images"
    videos_dir = root / "videos"
    if images_dir.exists():
        media_checked = True
        for cam in cam_features:
            for ep in episodes:
                ep_num = int(ep["episode_index"])
                ep_img_dir = images_dir / cam / f"episode_{ep_num:06d}"
                if not ep_img_dir.exists():
                    errors.append(f"Missing camera images directory: {ep_img_dir.relative_to(root)}")
                    continue
                frames = sorted(
                    p for p in ep_img_dir.iterdir() if p.is_file() and p.suffix.lower() in {".png", ".jpg", ".jpeg"}
                )
                if len(frames) != int(ep["length"]):
                    errors.append(
                        f"Camera image count mismatch in {ep_img_dir.relative_to(root)}: "
                        f"{len(frames)} vs episode length {ep['length']}"
                    )
    if videos_dir.exists():
        media_checked = True
        for cam in cam_features:
            for ep in episodes:
                ep_num = int(ep["episode_index"])
                vid_matches = list(videos_dir.glob(f"chunk-*/{cam}/episode_{ep_num:06d}.mp4"))
                if not vid_matches:
                    errors.append(f"Missing video file for {cam} episode_{ep_num:06d}.mp4")
                elif vid_matches[0].stat().st_size == 0:
                    errors.append(f"Empty video file: {vid_matches[0].relative_to(root)}")

    if not pyarrow_used:
        warnings.append("pyarrow not installed; Parquet verified via pure-Python PAR1 magic + Thrift FileMetaData parser.")

    return {
        "passed": len(errors) == 0,
        "format": "lerobot_v2",
        "root": str(root),
        "codebase_version": codebase_ver,
        "fps": fps,
        "total_episodes": total_episodes,
        "total_frames": total_frames,
        "parquet_files_verified": len(parquet_files),
        "parquet_total_rows": parquet_total_rows,
        "pyarrow_deep_verified": pyarrow_used,
        "camera_media_aligned": media_checked,
        "errors": errors,
        "warnings": warnings,
    }


# ---------------------------------------------------------------------------
# RLDS Dataset Validator
# ---------------------------------------------------------------------------

def validate_rlds(root: Path) -> dict[str, Any]:
    errors: list[str] = []
    info_path = root / "dataset_info.json"
    feat_path = root / "features.json"

    for p in (info_path, feat_path):
        if not p.exists():
            errors.append(f"Missing required RLDS manifest file: {p.relative_to(root)}")

    if errors:
        return {"passed": False, "format": "rlds", "root": str(root), "errors": errors}

    info = json.loads(info_path.read_text(encoding="utf-8"))
    features = json.loads(feat_path.read_text(encoding="utf-8"))

    required_rlds_keys = (
        "observation",
        "action",
        "reward",
        "discount",
        "is_first",
        "is_last",
        "is_terminal",
        "is_human_intervention",
    )
    feat_map = features.get("steps", features)
    for k in required_rlds_keys:
        if k not in feat_map:
            errors.append(f"RLDS features.json missing required step feature: {k!r}")

    episode_files = sorted((root / "episodes").glob("*.jsonl")) if (root / "episodes").exists() else []
    if not episode_files:
        errors.append("No RLDS episode JSONL shards found under episodes/*.jsonl")
        return {"passed": False, "format": "rlds", "root": str(root), "errors": errors}

    expected_eps = info.get("total_episodes")
    if isinstance(expected_eps, int) and len(episode_files) != expected_eps:
        errors.append(f"RLDS episode shard count mismatch: {len(episode_files)} vs dataset_info.json={expected_eps}")

    total_steps = 0
    human_steps = 0
    action_dim: int | None = None

    for shard in episode_files:
        steps = [json.loads(ln) for ln in shard.read_text(encoding="utf-8").splitlines() if ln.strip()]
        if not steps:
            errors.append(f"Empty RLDS episode shard: {shard.name}")
            continue

        prev_ts: float | None = None
        for idx, st in enumerate(steps):
            total_steps += 1
            is_first = st.get("is_first")
            is_last = st.get("is_last")
            is_terminal = st.get("is_terminal")
            is_human = st.get("is_human_intervention")

            if is_first is not (idx == 0):
                errors.append(f"{shard.name} step {idx}: is_first={is_first!r}, expected {idx == 0}")
                break
            if is_last is not (idx == len(steps) - 1):
                errors.append(f"{shard.name} step {idx}: is_last={is_last!r}, expected {idx == len(steps) - 1}")
                break
            if not isinstance(is_terminal, bool):
                errors.append(f"{shard.name} step {idx}: is_terminal must be bool, got {is_terminal!r}")
                break
            if not isinstance(is_human, bool):
                errors.append(f"{shard.name} step {idx}: is_human_intervention must be bool, got {is_human!r}")
                break
            if is_human:
                human_steps += 1

            obs = st.get("observation")
            if not isinstance(obs, dict):
                errors.append(f"{shard.name} step {idx}: observation must be a dict")
                break
            proprio = obs.get("state", obs.get("qpos"))
            if not isinstance(proprio, list) or not proprio or not all(
                isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x)) for x in proprio
            ):
                errors.append(f"{shard.name} step {idx}: observation missing finite proprio state")
                break
            if not any(k in obs for k in ("images", "cameras", "image")):
                errors.append(f"{shard.name} step {idx}: observation missing camera reference(s)")
                break

            ts = obs.get("timestamp", st.get("timestamp"))
            if not isinstance(ts, (int, float)) or isinstance(ts, bool) or not math.isfinite(float(ts)):
                errors.append(f"{shard.name} step {idx}: missing finite timestamp")
                break
            if prev_ts is not None and float(ts) <= prev_ts:
                errors.append(
                    f"{shard.name} step {idx}: non-monotonic timestamp ({ts} <= {prev_ts})"
                )
                break
            prev_ts = float(ts)

            act = st.get("action")
            if not isinstance(act, list) or not act or not all(
                isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x)) for x in act
            ):
                errors.append(f"{shard.name} step {idx}: action must be non-empty finite numeric list")
                break
            if action_dim is None:
                action_dim = len(act)
            elif len(act) != action_dim:
                errors.append(f"{shard.name} step {idx}: action dim changed ({len(act)} != {action_dim})")
                break

            rew = st.get("reward")
            disc = st.get("discount")
            if not isinstance(rew, (int, float)) or isinstance(rew, bool) or not math.isfinite(float(rew)):
                errors.append(f"{shard.name} step {idx}: invalid reward {rew!r}")
                break
            if not isinstance(disc, (int, float)) or isinstance(disc, bool) or not (0.0 <= float(disc) <= 1.0):
                errors.append(f"{shard.name} step {idx}: invalid discount {disc!r}")
                break

    expected_steps = info.get("total_steps")
    if isinstance(expected_steps, int) and total_steps != expected_steps:
        errors.append(f"RLDS total_steps mismatch: counted {total_steps} vs dataset_info.json={expected_steps}")

    return {
        "passed": len(errors) == 0,
        "format": "rlds",
        "root": str(root),
        "total_episodes": len(episode_files),
        "total_steps": total_steps,
        "human_intervention_steps": human_steps,
        "action_dim": action_dim,
        "errors": errors,
    }


# ---------------------------------------------------------------------------
# Synthetic Dataset Generators for Self-Test
# ---------------------------------------------------------------------------

def synthesize_lerobot_v2(root: Path, episode_lengths: list[int] | None = None, fps: int = 50) -> bool:
    """Create a complete valid LeRobot v2 dataset (using pyarrow if installed, else stdlib Thrift Parquet)."""
    lengths = episode_lengths or [20, 25]
    total_frames = sum(lengths)
    (root / "meta").mkdir(parents=True, exist_ok=True)
    (root / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)

    info = {
        "codebase_version": "v2.1",
        "robot_type": "so_arm100",
        "fps": fps,
        "total_episodes": len(lengths),
        "total_frames": total_frames,
        "total_tasks": 1,
        "chunks_size": 1000,
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
        "features": {
            "observation.state": {"dtype": "float32", "shape": [6]},
            "action": {"dtype": "float32", "shape": [6]},
            "timestamp": {"dtype": "float32", "shape": [1]},
            "frame_index": {"dtype": "int64", "shape": [1]},
            "episode_index": {"dtype": "int64", "shape": [1]},
            "index": {"dtype": "int64", "shape": [1]},
            "is_human_intervention": {"dtype": "bool", "shape": [1]},
            "observation.images.cam_wrist": {"dtype": "image", "shape": [224, 224, 3]},
        },
    }
    (root / "meta" / "info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")

    tasks_lines = [json.dumps({"task_index": 0, "task": "grasp ceramic mug under perturbation"})]
    (root / "meta" / "tasks.jsonl").write_text("\n".join(tasks_lines) + "\n", encoding="utf-8")

    ep_lines = []
    stats_lines = []
    for ep_i, n_frames in enumerate(lengths):
        ep_lines.append(
            json.dumps({"episode_index": ep_i, "tasks": ["grasp ceramic mug under perturbation"], "length": n_frames})
        )
        stats_lines.append(
            json.dumps({"episode_index": ep_i, "stats": {"is_human_intervention": {"mean": [0.35]}}})
        )
    (root / "meta" / "episodes.jsonl").write_text("\n".join(ep_lines) + "\n", encoding="utf-8")
    (root / "meta" / "episodes_stats.jsonl").write_text("\n".join(stats_lines) + "\n", encoding="utf-8")

    # Minimal 1x1 PNG bytes for aligned camera frame placeholders
    tiny_png = (
        b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01"
        b"\x08\x02\x00\x00\x00\x90wS\xde\x00\x00\x00\x0cIDATx\x9cc\xf8\x0f\x00"
        b"\x00\x01\x01\x00\x05\x18\xd8N\x00\x00\x00\x00IEND\xaeB`\x82"
    )

    used_pyarrow = False
    global_idx = 0
    for ep_i, n_frames in enumerate(lengths):
        pq_path = root / "data" / "chunk-000" / f"episode_{ep_i:06d}.parquet"
        img_dir = root / "images" / "observation.images.cam_wrist" / f"episode_{ep_i:06d}"
        img_dir.mkdir(parents=True, exist_ok=True)
        for f_i in range(n_frames):
            (img_dir / f"frame_{f_i:06d}.png").write_bytes(tiny_png)

        try:
            import pyarrow as pa  # type: ignore
            import pyarrow.parquet as pq  # type: ignore

            table = pa.table(
                {
                    "observation.state": [[round(0.01 * (f_i + j), 4) for j in range(6)] for f_i in range(n_frames)],
                    "action": [[round(0.02 * (f_i + j), 4) for j in range(6)] for f_i in range(n_frames)],
                    "timestamp": [round(f_i / float(fps), 6) for f_i in range(n_frames)],
                    "frame_index": list(range(n_frames)),
                    "episode_index": [ep_i] * n_frames,
                    "index": list(range(global_idx, global_idx + n_frames)),
                    "is_human_intervention": [8 <= f_i < 15 for f_i in range(n_frames)],
                }
            )
            pq.write_table(table, pq_path)
            used_pyarrow = True
        except ImportError:
            write_minimal_parquet_stdlib(pq_path, list(REQUIRED_LEROBOT_FEATURES), n_frames)

        global_idx += n_frames

    return used_pyarrow


def synthesize_rlds(root: Path, episode_lengths: list[int] | None = None, fps: int = 50) -> None:
    """Create a complete valid RLDS demonstration dataset with is_human_intervention mask."""
    lengths = episode_lengths or [20, 25]
    (root / "episodes").mkdir(parents=True, exist_ok=True)

    info = {
        "name": "actua_scenario_c_human_loop",
        "version": "1.0.0",
        "fps": fps,
        "total_episodes": len(lengths),
        "total_steps": sum(lengths),
    }
    features = {
        "steps": {
            "observation": {"state": "float32[6]", "images": {"cam_wrist": "string"}, "timestamp": "float64"},
            "action": "float32[6]",
            "reward": "float32",
            "discount": "float32",
            "is_first": "bool",
            "is_last": "bool",
            "is_terminal": "bool",
            "is_human_intervention": "bool",
        }
    }
    (root / "dataset_info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    (root / "features.json").write_text(json.dumps(features, indent=2) + "\n", encoding="utf-8")

    for ep_i, n_steps in enumerate(lengths):
        lines = []
        for s_i in range(n_steps):
            step = {
                "is_first": s_i == 0,
                "is_last": s_i == (n_steps - 1),
                "is_terminal": s_i == (n_steps - 1),
                "is_human_intervention": 8 <= s_i < 15,
                "observation": {
                    "state": [round(0.01 * (s_i + j), 4) for j in range(6)],
                    "images": {"cam_wrist": f"frames/ep{ep_i:03d}_f{s_i:06d}.png"},
                    "timestamp": round(s_i / float(fps), 6),
                },
                "action": [round(0.02 * (s_i + j), 4) for j in range(6)],
                "reward": 1.0 if s_i == n_steps - 1 else 0.0,
                "discount": 0.0 if s_i == n_steps - 1 else 1.0,
            }
            lines.append(json.dumps(step, separators=(",", ":")))
        (root / "episodes" / f"episode_{ep_i:06d}.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_self_test() -> tuple[dict[str, Any], int]:
    with tempfile.TemporaryDirectory(prefix="actua_m3_dataset_") as tmpdir:
        tmp = Path(tmpdir)
        lr_dir = tmp / "lerobot_valid"
        rlds_dir = tmp / "rlds_valid"

        synthesize_lerobot_v2(lr_dir)
        synthesize_rlds(rlds_dir)

        pos_lr = validate_lerobot_v2(lr_dir)
        pos_rlds = validate_rlds(rlds_dir)

        # Negative test 1: delete is_human_intervention mask in both LeRobot v2 and RLDS
        lr_no_mask = tmp / "lerobot_no_mask"
        shutil.copytree(lr_dir, lr_no_mask)
        info_nm = json.loads((lr_no_mask / "meta" / "info.json").read_text(encoding="utf-8"))
        info_nm["features"].pop("is_human_intervention", None)
        (lr_no_mask / "meta" / "info.json").write_text(json.dumps(info_nm), encoding="utf-8")
        neg1_lr = validate_lerobot_v2(lr_no_mask)

        rlds_no_mask = tmp / "rlds_no_mask"
        shutil.copytree(rlds_dir, rlds_no_mask)
        ep0_path = rlds_no_mask / "episodes" / "episode_000000.jsonl"
        ep0_rows = [json.loads(ln) for ln in ep0_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
        for row in ep0_rows:
            row.pop("is_human_intervention", None)
        ep0_path.write_text("\n".join(json.dumps(r) for r in ep0_rows) + "\n", encoding="utf-8")
        neg1_rlds = validate_rlds(rlds_no_mask)
        neg1_caught = (not neg1_lr["passed"]) and (not neg1_rlds["passed"])

        # Negative test 2: row-count misalignment in LeRobot + backward timestamp in RLDS
        lr_misalign = tmp / "lerobot_misalign"
        shutil.copytree(lr_dir, lr_misalign)
        ep_lines = [
            json.loads(ln)
            for ln in (lr_misalign / "meta" / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
            if ln.strip()
        ]
        ep_lines[0]["length"] += 3
        (lr_misalign / "meta" / "episodes.jsonl").write_text(
            "\n".join(json.dumps(x) for x in ep_lines) + "\n", encoding="utf-8"
        )
        neg2_lr = validate_lerobot_v2(lr_misalign)

        rlds_misalign = tmp / "rlds_misalign"
        shutil.copytree(rlds_dir, rlds_misalign)
        ep0_m = rlds_misalign / "episodes" / "episode_000000.jsonl"
        ep0_m_rows = [json.loads(ln) for ln in ep0_m.read_text(encoding="utf-8").splitlines() if ln.strip()]
        ep0_m_rows[5]["observation"]["timestamp"] = ep0_m_rows[4]["observation"]["timestamp"] - 0.05
        ep0_m.write_text("\n".join(json.dumps(r) for r in ep0_m_rows) + "\n", encoding="utf-8")
        neg2_rlds = validate_rlds(rlds_misalign)
        neg2_caught = (not neg2_lr["passed"]) and (not neg2_rlds["passed"])

        # Negative test 3: corrupt Parquet footer magic (PAR1 -> BAD!)
        lr_corrupt = tmp / "lerobot_corrupt_pq"
        shutil.copytree(lr_dir, lr_corrupt)
        pq0 = lr_corrupt / "data" / "chunk-000" / "episode_000000.parquet"
        raw_pq = bytearray(pq0.read_bytes())
        raw_pq[-4:] = b"BAD!"
        pq0.write_bytes(bytes(raw_pq))
        neg3_lr = validate_lerobot_v2(lr_corrupt)
        neg3_caught = not neg3_lr["passed"]

    overall_passed = pos_lr["passed"] and pos_rlds["passed"] and neg1_caught and neg2_caught and neg3_caught
    report = {
        "tool": "verify_dataset_export",
        "gate": "M3 Gate 4 (LeRobot v2 & RLDS Demonstration Dataset Validator)",
        "mode": "self_test",
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "lerobot_v2": pos_lr,
        "rlds": pos_rlds,
        "negative_missing_human_mask": {
            "passed": neg1_caught,
            "lerobot_errors": neg1_lr["errors"],
            "rlds_errors": neg1_rlds["errors"],
        },
        "negative_row_and_timestamp_misalignment": {
            "passed": neg2_caught,
            "lerobot_errors": neg2_lr["errors"],
            "rlds_errors": neg2_rlds["errors"],
        },
        "negative_corrupt_parquet_footer": {
            "passed": neg3_caught,
            "lerobot_errors": neg3_lr["errors"],
        },
        "passed": overall_passed,
    }

    print(
        f"  [{'PASS' if pos_lr['passed'] else 'FAIL'}] LeRobot v2 dataset: "
        f"{pos_lr['total_episodes']} episodes, {pos_lr['total_frames']} frames, "
        f"parquet_rows={pos_lr['parquet_total_rows']}, pyarrow={pos_lr['pyarrow_deep_verified']}"
    )
    print(
        f"  [{'PASS' if pos_rlds['passed'] else 'FAIL'}] RLDS dataset: "
        f"{pos_rlds['total_episodes']} episodes, {pos_rlds['total_steps']} steps, "
        f"human_intervention_steps={pos_rlds['human_intervention_steps']}"
    )
    print(f"  [{'PASS' if neg1_caught else 'FAIL'}] Negative missing is_human_intervention mask: rejected (LeRobot + RLDS)")
    print(f"  [{'PASS' if neg2_caught else 'FAIL'}] Negative row-count / timestamp misalignment: rejected (LeRobot + RLDS)")
    print(f"  [{'PASS' if neg3_caught else 'FAIL'}] Negative corrupt Parquet footer magic: rejected")
    print(f"{'PASS' if overall_passed else 'FAIL'}: Demonstration dataset export validator self-test completed.")
    return report, (0 if overall_passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [
        f"### M3 Gate 4 — LeRobot v2 & RLDS Demonstration Dataset Validator — **{verdict}**",
        "",
        f"- **Mode**: `{report['mode']}`",
    ]
    lr = report.get("lerobot_v2")
    if lr:
        lines.append(
            f"- **LeRobot v2**: `{'PASS' if lr['passed'] else 'FAIL'}` "
            f"(`{lr.get('codebase_version')}`, `{lr.get('total_episodes')}` episodes, "
            f"`{lr.get('total_frames')}` frames, `parquet_rows={lr.get('parquet_total_rows')}`, "
            f"`pyarrow_deep={lr.get('pyarrow_deep_verified')}`, `media_aligned={lr.get('camera_media_aligned')}`)"
        )
    rlds = report.get("rlds")
    if rlds:
        lines.append(
            f"- **RLDS**: `{'PASS' if rlds['passed'] else 'FAIL'}` "
            f"(`{rlds.get('total_episodes')}` episodes, `{rlds.get('total_steps')}` steps, "
            f"`human_steps={rlds.get('human_intervention_steps')}`)"
        )
    if report["mode"] == "self_test":
        lines.extend(
            [
                f"- **Negative Missing `is_human_intervention` Mask**: `{'PASS' if report['negative_missing_human_mask']['passed'] else 'FAIL'}`",
                f"- **Negative Row-Count / Timestamp Misalignment**: `{'PASS' if report['negative_row_and_timestamp_misalignment']['passed'] else 'FAIL'}`",
                f"- **Negative Corrupt Parquet Footer Magic**: `{'PASS' if report['negative_corrupt_parquet_footer']['passed'] else 'FAIL'}`",
            ]
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify M3 Gate 4: LeRobot v2 and RLDS exported demonstration datasets."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Synthesize valid LeRobot v2 & RLDS datasets and run 3 negative corruption tests.",
    )
    parser.add_argument("--lerobot-dir", type=Path, default=None, help="Path to exported LeRobot v2 dataset directory.")
    parser.add_argument("--rlds-dir", type=Path, default=None, help="Path to exported RLDS dataset directory.")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test()
    elif args.lerobot_dir or args.rlds_dir:
        lr_res = validate_lerobot_v2(args.lerobot_dir) if args.lerobot_dir else None
        rlds_res = validate_rlds(args.rlds_dir) if args.rlds_dir else None
        passed = (lr_res["passed"] if lr_res else True) and (rlds_res["passed"] if rlds_res else True)
        report = {
            "tool": "verify_dataset_export",
            "gate": "M3 Gate 4 (LeRobot v2 & RLDS Demonstration Dataset Validator)",
            "mode": "live",
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "lerobot_v2": lr_res,
            "rlds": rlds_res,
            "passed": passed,
        }
        print(f"{'PASS' if passed else 'FAIL'}: Live demonstration dataset validation completed.")
        rc = 0 if passed else 1
    else:
        print("ERROR: Specify --self-test, --lerobot-dir <path>, and/or --rlds-dir <path>.", file=sys.stderr)
        return 2

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(report), encoding="utf-8")

    return rc


if __name__ == "__main__":
    raise SystemExit(main())
