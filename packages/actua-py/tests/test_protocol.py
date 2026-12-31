# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import struct

import pytest

import actua
import actua_py
from actua.protocol import (
    ACTB_HEADER_SIZE,
    ACTB_MAGIC,
    ACTB_VERSION,
    CAMERA_HEADER_STRUCT,
    HEADER_STRUCT,
    MAX_ACTB_PAYLOAD_BYTES,
    MSG_ACTION_CMD,
    MSG_OBS_FRAME,
    PROPRIO_META_STRUCT,
    decode_obs_frame,
    encode_action_cmd,
    pack_frame,
    unpack_header,
)


def test_top_level_imports_match() -> None:
    assert actua.__version__ == actua_py.__version__
    assert actua.ActuaEnv is actua_py.ActuaEnv
    assert actua.VlaClient is actua_py.VlaClient
    assert actua.ActuaBridgeClient is actua_py.ActuaBridgeClient


def test_actb_header_pack_unpack_and_validation() -> None:
    raw = pack_frame(MSG_OBS_FRAME, b"hello", flags=7)
    assert len(raw) == ACTB_HEADER_SIZE + 5
    assert raw[:4] == ACTB_MAGIC
    assert raw[4] == ACTB_VERSION
    msg_type, flags, payload_len = unpack_header(raw[:ACTB_HEADER_SIZE])
    assert msg_type == MSG_OBS_FRAME
    assert flags == 7
    assert payload_len == 5

    with pytest.raises(ValueError, match="magic"):
        unpack_header(b"BAD!" + raw[4:ACTB_HEADER_SIZE])
    with pytest.raises(ValueError, match="version"):
        unpack_header(ACTB_MAGIC + bytes([99]) + raw[5:ACTB_HEADER_SIZE])


def test_obs_frame_decode_with_dual_cameras() -> None:
    dof = 7
    meta = PROPRIO_META_STRUCT.pack(100, 200_000_000, 1, b"\x00\x00\x00", dof, 2)
    qpos = [0.1 * i for i in range(dof)]
    qvel = [-0.01 * i for i in range(dof)]
    qfrc = [0.5 * i for i in range(dof)]
    ee_pose = [0.12, -0.04, 0.95, 0.0, 1.0, 0.0, 0.0]
    gripper = 0.75
    vec = struct.pack(f"<{dof * 3 + 8}d", *qpos, *qvel, *qfrc, *ee_pose, gripper)

    w, h = 4, 3
    rgb1 = bytes([10, 20, 30] * (w * h))
    depth16 = struct.pack(f"<{w * h}H", *([850] * (w * h)))
    cam1 = CAMERA_HEADER_STRUCT.pack(w, h, 1, b"\x00\x00\x00", len(rgb1), len(depth16)) + rgb1 + depth16

    rgb2 = bytes([40, 50, 60] * (w * h))
    depth32 = struct.pack(f"<{w * h}f", *([0.92] * (w * h)))
    cam2 = CAMERA_HEADER_STRUCT.pack(w, h, 2, b"\x00\x00\x00", len(rgb2), len(depth32)) + rgb2 + depth32

    obs = decode_obs_frame(meta + vec + cam1 + cam2, camera_names=["cam_wrist", "cam_front"])
    assert obs.sim_step == 100
    assert obs.sim_time_ns == 200_000_000
    assert obs.control_state == "POLICY_AUTONOMOUS"
    assert obs.dof == 7
    assert obs.qpos == pytest.approx(qpos)
    assert obs.ee_pose == pytest.approx(ee_pose)
    assert obs.gripper == pytest.approx(0.75)
    assert len(obs.cameras) == 2
    assert obs.cameras[0].name == "cam_wrist"
    assert obs.cameras[0].depth_format == "Depth16"
    assert obs.cameras[1].name == "cam_front"
    assert obs.cameras[1].depth_format == "Depth32Float"


def test_encode_action_cmd_single_and_chunk() -> None:
    single = encode_action_cmd(5, 50, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.0], 0.9)
    assert len(single) == 20 + 8 * 8
    seq, step, mode, chunk_len, dof = struct.unpack_from("<QQBBH", single, 0)
    assert (seq, step, mode, chunk_len, dof) == (5, 50, 1, 1, 7)

    chunk = encode_action_cmd(
        6,
        60,
        [[0.0] * 7, [0.2] * 7, [0.4] * 7],
        [1.0, 0.5, 0.0],
    )
    assert len(chunk) == 20 + 3 * 8 * 8
    _, _, _, chunk_len2, dof2 = struct.unpack_from("<QQBBH", chunk, 0)
    assert (chunk_len2, dof2) == (3, 7)
    _ = MSG_ACTION_CMD


def test_p1_3_unpack_header_rejects_oversized_payload_len() -> None:
    forged_max_u32 = HEADER_STRUCT.pack(ACTB_MAGIC, ACTB_VERSION, MSG_OBS_FRAME, 0, 0xFFFFFFFF)
    with pytest.raises(ValueError, match="exceeds max"):
        unpack_header(forged_max_u32)

    over_by_one = HEADER_STRUCT.pack(
        ACTB_MAGIC, ACTB_VERSION, MSG_OBS_FRAME, 0, MAX_ACTB_PAYLOAD_BYTES + 1
    )
    with pytest.raises(ValueError, match="exceeds max"):
        unpack_header(over_by_one)

    at_limit = HEADER_STRUCT.pack(
        ACTB_MAGIC, ACTB_VERSION, MSG_OBS_FRAME, 0, MAX_ACTB_PAYLOAD_BYTES
    )
    msg_type, _, plen = unpack_header(at_limit)
    assert msg_type == MSG_OBS_FRAME
    assert plen == MAX_ACTB_PAYLOAD_BYTES


def test_p2_3_empty_gripper_empty_actions_and_camera_bounds_checks() -> None:
    # Empty gripper sequence defaults safely instead of raising IndexError
    cmd_empty_grip = encode_action_cmd(1, 10, [0.1, 0.2, 0.3], [])
    _, _, _, clen, dof = struct.unpack_from("<QQBBH", cmd_empty_grip, 0)
    assert (clen, dof) == (1, 3)
    vals = struct.unpack_from("<4d", cmd_empty_grip, 20)
    assert vals[3] == pytest.approx(1.0)

    # Empty actions encodes a 0-length continue-chunk tick
    tick = encode_action_cmd(2, 20, [])
    assert len(tick) == 20
    _, _, _, clen0, dof0 = struct.unpack_from("<QQBBH", tick, 0)
    assert (clen0, dof0) == (0, 0)

    # Truncated rgb_len and depth_len raise explicit ValueError
    dof_obs = 2
    meta = PROPRIO_META_STRUCT.pack(1, 2_000_000, 1, b"\x00\x00\x00", dof_obs, 1)
    vec = struct.pack(f"<{dof_obs * 3 + 8}d", *([0.0] * (dof_obs * 3 + 8)))
    bad_rgb_cam = CAMERA_HEADER_STRUCT.pack(4, 4, 1, b"\x00\x00\x00", 9999, 0) + b"\x00" * 10
    with pytest.raises(ValueError, match="rgb_len"):
        decode_obs_frame(meta + vec + bad_rgb_cam)

    bad_depth_cam = CAMERA_HEADER_STRUCT.pack(4, 4, 1, b"\x00\x00\x00", 4, 9999) + b"\x00" * 8
    with pytest.raises(ValueError, match="depth_len"):
        decode_obs_frame(meta + vec + bad_depth_cam)
