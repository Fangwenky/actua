# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Exact ACTB v1 binary wire codec (12-byte little-endian header).

Aligned 100% verbatim with `crates/actua-bridge/src/protocol.rs` and
`tests/embodied_bench/verify_policy_bridge.py`.
"""

from __future__ import annotations

import socket
import struct
from dataclasses import dataclass
from typing import Sequence

ACTB_MAGIC = b"ACTB"
ACTB_VERSION = 1
HEADER_STRUCT = struct.Struct("<4sBBHI")
ACTB_HEADER_SIZE = HEADER_STRUCT.size  # 12 bytes
MAX_ACTB_PAYLOAD_BYTES = 64 * 1024 * 1024  # 64 MiB ceiling (matches Rust actua-bridge)

MSG_HELLO = 0x01
MSG_HELLO_ACK = 0x02
MSG_OBS_FRAME = 0x10
MSG_ACTION_CMD = 0x11
MSG_CTRL_EVENT = 0x20
MSG_RESET_REQ = 0x21
MSG_RESET_ACK = 0x22

PROPRIO_META_STRUCT = struct.Struct("<QQB3sHH")  # 24 bytes
CAMERA_HEADER_STRUCT = struct.Struct("<HHB3sII")  # 16 bytes
ACTION_PREFIX_STRUCT = struct.Struct("<QQBBH")  # 20 bytes

CONTROL_STATE_NAMES: dict[int, str] = {
    0: "IDLE",
    1: "POLICY_AUTONOMOUS",
    2: "POLICY_UNDER_PERTURBATION",
    3: "HUMAN_PAUSED_EDIT",
    4: "HUMAN_TAKEOVER",
    5: "HANDOFF_BLENDING",
    6: "FAULT_ESTOP",
}


@dataclass(slots=True)
class CameraObservation:
    name: str
    width: int
    height: int
    depth_format: str  # "Depth16" | "Depth32Float"
    rgb_bytes: bytes
    depth_bytes: bytes


@dataclass(slots=True)
class ObsFrame:
    sim_step: int
    sim_time_ns: int
    control_state: str
    dof: int
    qpos: list[float]
    qvel: list[float]
    qfrc: list[float]
    ee_pose: list[float]
    gripper: float
    cameras: list[CameraObservation]


def pack_header(msg_type: int, payload_len: int, flags: int = 0) -> bytes:
    if payload_len < 0 or payload_len > MAX_ACTB_PAYLOAD_BYTES:
        raise ValueError(
            f"ACTB payload length {payload_len} out of bounds (max {MAX_ACTB_PAYLOAD_BYTES})"
        )
    return HEADER_STRUCT.pack(ACTB_MAGIC, ACTB_VERSION, msg_type, flags, payload_len)


def unpack_header(raw: bytes | memoryview) -> tuple[int, int, int]:
    if len(raw) != ACTB_HEADER_SIZE:
        raise ValueError(f"Expected {ACTB_HEADER_SIZE}-byte ACTB header, got {len(raw)}")
    magic, version, msg_type, flags, payload_len = HEADER_STRUCT.unpack(raw)
    if magic != ACTB_MAGIC:
        raise ValueError(f"Invalid ACTB magic: {magic!r}")
    if version != ACTB_VERSION:
        raise ValueError(f"Unsupported ACTB protocol version: {version}")
    if payload_len > MAX_ACTB_PAYLOAD_BYTES:
        raise ValueError(
            f"ACTB payload length {payload_len} exceeds max {MAX_ACTB_PAYLOAD_BYTES}"
        )
    return msg_type, flags, payload_len


def pack_frame(msg_type: int, payload: bytes = b"", flags: int = 0) -> bytes:
    return pack_header(msg_type, len(payload), flags) + payload


def recv_exact(sock: socket.socket, nbytes: int) -> bytes:
    if nbytes == 0:
        return b""
    chunk = sock.recv(nbytes)
    if len(chunk) == nbytes:
        return chunk
    if not chunk:
        raise EOFError(f"Socket closed after 0/{nbytes} bytes")
    buf = bytearray(nbytes)
    received = len(chunk)
    buf[:received] = chunk
    view = memoryview(buf)
    while received < nbytes:
        n = sock.recv_into(view[received:], nbytes - received)
        if n == 0:
            raise EOFError(f"Socket closed after {received}/{nbytes} bytes")
        received += n
    return bytes(buf)


def send_frame(sock: socket.socket, msg_type: int, payload: bytes = b"", flags: int = 0) -> None:
    hdr = pack_header(msg_type, len(payload), flags)
    if not payload:
        sock.sendall(hdr)
    elif len(payload) <= 65536:
        sock.sendall(hdr + payload)
    else:
        sock.sendall(hdr)
        sock.sendall(payload)


def recv_frame(sock: socket.socket) -> tuple[int, int, bytes]:
    hdr = recv_exact(sock, ACTB_HEADER_SIZE)
    msg_type, flags, payload_len = unpack_header(hdr)
    payload = recv_exact(sock, payload_len) if payload_len > 0 else b""
    return msg_type, flags, payload


def decode_obs_frame(
    payload: bytes | memoryview,
    camera_names: Sequence[str] = (),
) -> ObsFrame:
    if len(payload) < PROPRIO_META_STRUCT.size:
        raise ValueError(f"OBS_FRAME payload too short ({len(payload)} bytes)")
    sim_step, sim_time_ns, state_code, _, dof, cam_count = PROPRIO_META_STRUCT.unpack_from(payload, 0)
    vec_count = dof * 3 + 7 + 1
    vec_bytes = vec_count * 8
    off = PROPRIO_META_STRUCT.size
    if len(payload) < off + vec_bytes:
        raise ValueError("OBS_FRAME truncated in proprioception vector")
    vals = struct.unpack_from(f"<{vec_count}d", payload, off)
    off += vec_bytes

    qpos = list(vals[0:dof])
    qvel = list(vals[dof : 2 * dof])
    qfrc = list(vals[2 * dof : 3 * dof])
    ee_pose = list(vals[3 * dof : 3 * dof + 7])
    gripper = float(vals[3 * dof + 7])

    cameras: list[CameraObservation] = []
    total_len = len(payload)
    for idx in range(cam_count):
        if CAMERA_HEADER_STRUCT.size > total_len - off:
            raise ValueError("OBS_FRAME truncated in camera header")
        w, h, fmt_code, _, rgb_len, depth_len = CAMERA_HEADER_STRUCT.unpack_from(payload, off)
        off += CAMERA_HEADER_STRUCT.size
        remaining = total_len - off
        if rgb_len > remaining:
            raise ValueError(
                f"OBS_FRAME camera {idx} rgb_len ({rgb_len}) exceeds remaining bytes ({remaining})"
            )
        if depth_len > remaining - rgb_len:
            raise ValueError(
                f"OBS_FRAME camera {idx} depth_len ({depth_len}) exceeds remaining bytes ({remaining - rgb_len})"
            )
        rgb_bytes = bytes(payload[off : off + rgb_len])
        off += rgb_len
        depth_bytes = bytes(payload[off : off + depth_len])
        off += depth_len
        cname = camera_names[idx] if idx < len(camera_names) else f"cam_{idx}"
        cameras.append(
            CameraObservation(
                name=cname,
                width=w,
                height=h,
                depth_format="Depth16" if fmt_code == 1 else "Depth32Float",
                rgb_bytes=rgb_bytes,
                depth_bytes=depth_bytes,
            )
        )

    return ObsFrame(
        sim_step=sim_step,
        sim_time_ns=sim_time_ns,
        control_state=CONTROL_STATE_NAMES.get(state_code, "FAULT_ESTOP"),
        dof=dof,
        qpos=qpos,
        qvel=qvel,
        qfrc=qfrc,
        ee_pose=ee_pose,
        gripper=gripper,
        cameras=cameras,
    )


def encode_action_cmd(
    seq_id: int,
    target_step: int,
    actions: Sequence[float] | Sequence[Sequence[float]],
    gripper: float | Sequence[float] = 1.0,
    *,
    mode: int = 1,
) -> bytes:
    """Encode an `ACTION_CMD` binary payload (single-step, multi-step chunk, or 0-len tick)."""
    if not actions:
        return ACTION_PREFIX_STRUCT.pack(seq_id, target_step, mode, 0, 0)
    if isinstance(actions[0], (list, tuple)):
        rows = [list(map(float, r)) for r in actions]  # type: ignore[arg-type]
    else:
        rows = [list(map(float, actions))]  # type: ignore[arg-type]
    chunk_len = len(rows)
    if chunk_len > 255:
        raise ValueError(f"ACTION_CMD chunk_len {chunk_len} exceeds uint8 maximum (255)")
    dof = len(rows[0])
    if any(len(r) != dof for r in rows):
        raise ValueError("All rows in ACTION_CMD chunk must have the same DOF")
    if isinstance(gripper, (list, tuple)):
        if len(gripper) == 0:
            grips = [1.0] * chunk_len
        else:
            last_g = float(gripper[-1])
            grips = [float(gripper[i]) if i < len(gripper) else last_g for i in range(chunk_len)]
    else:
        grips = [float(gripper)] * chunk_len

    parts = [ACTION_PREFIX_STRUCT.pack(seq_id, target_step, mode, chunk_len, dof)]
    row_struct = struct.Struct(f"<{dof + 1}d")
    for h in range(chunk_len):
        parts.append(row_struct.pack(*rows[h], grips[h]))
    return b"".join(parts)
