# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Actua Python SDK — zero-heavy-dependency Policy Bridge & VLA client."""

from actua.client import ActuaBridgeClient
from actua.env import ActuaEnv, BoxSpace, DictSpace, connect
from actua.protocol import (
    ACTB_HEADER_SIZE,
    ACTB_MAGIC,
    ACTB_VERSION,
    CONTROL_STATE_NAMES,
    MSG_ACTION_CMD,
    MSG_CTRL_EVENT,
    MSG_HELLO,
    MSG_HELLO_ACK,
    MSG_OBS_FRAME,
    MSG_RESET_ACK,
    MSG_RESET_REQ,
    CameraObservation,
    ObsFrame,
    decode_obs_frame,
    encode_action_cmd,
    pack_frame,
    recv_frame,
    send_frame,
    unpack_header,
)
from actua.vla import VlaActionChunk, VlaClient

__version__ = "0.2.0"

__all__ = [
    "__version__",
    "ACTB_MAGIC",
    "ACTB_VERSION",
    "ACTB_HEADER_SIZE",
    "MSG_HELLO",
    "MSG_HELLO_ACK",
    "MSG_OBS_FRAME",
    "MSG_ACTION_CMD",
    "MSG_CTRL_EVENT",
    "MSG_RESET_REQ",
    "MSG_RESET_ACK",
    "CONTROL_STATE_NAMES",
    "CameraObservation",
    "ObsFrame",
    "pack_frame",
    "unpack_header",
    "send_frame",
    "recv_frame",
    "decode_obs_frame",
    "encode_action_cmd",
    "ActuaBridgeClient",
    "BoxSpace",
    "DictSpace",
    "ActuaEnv",
    "connect",
    "VlaActionChunk",
    "VlaClient",
]
