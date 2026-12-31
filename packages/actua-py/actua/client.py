# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Native ACTB v1 Unix Domain Socket & TCP Policy Bridge client."""

from __future__ import annotations

import json
import socket
from typing import Any, Sequence

from actua.protocol import (
    ACTB_VERSION,
    MSG_ACTION_CMD,
    MSG_CTRL_EVENT,
    MSG_HELLO,
    MSG_HELLO_ACK,
    MSG_OBS_FRAME,
    MSG_RESET_ACK,
    MSG_RESET_REQ,
    ObsFrame,
    decode_obs_frame,
    encode_action_cmd,
    recv_frame,
    send_frame,
)


def parse_endpoint(endpoint: str) -> tuple[str, str]:
    """Parse `unix:///path.sock`, `tcp://host:port`, `/path.sock`, or `host:port`."""
    if endpoint.startswith("unix://"):
        return "uds", endpoint[len("unix://") :]
    if endpoint.startswith("tcp://"):
        return "tcp", endpoint[len("tcp://") :]
    if endpoint.startswith("/") or endpoint.endswith(".sock"):
        return "uds", endpoint
    return "tcp", endpoint


class ActuaBridgeClient:
    """High-frequency `ACTB` v1 binary client for `actua-bridge` (UDS and TCP)."""

    def __init__(
        self,
        endpoint: str,
        *,
        client_id: str = "actua-py-client",
        control_mode: str = "joint_pos",
        cameras: Sequence[str] = (),
        clock_mode: str = "lockstep",
        depth_format: str = "Depth16",
        timeout_s: float = 10.0,
    ) -> None:
        self.transport, self.address = parse_endpoint(endpoint)
        self.client_id = client_id
        self.control_mode = control_mode
        self.requested_cameras = list(cameras)
        self.clock_mode = clock_mode
        self.depth_format = depth_format
        self.timeout_s = timeout_s
        self._sock: socket.socket | None = None
        self.hello_ack: dict[str, Any] = {}
        self._seq_id: int = 0

    def connect(self) -> dict[str, Any]:
        if self._sock is not None:
            return self.hello_ack
        if self.transport == "uds":
            if not hasattr(socket, "AF_UNIX"):
                raise RuntimeError("AF_UNIX sockets are not supported on this platform")
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sock.settimeout(self.timeout_s)
            sock.connect(self.address)
        else:
            host, port_s = self.address.rsplit(":", 1)
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(self.timeout_s)
            sock.connect((host, int(port_s)))

        self._sock = sock
        hello_bytes = json.dumps(
            {
                "client_id": self.client_id,
                "protocol_ver": ACTB_VERSION,
                "control_mode": self.control_mode,
                "requested_cameras": self.requested_cameras,
                "clock_mode": self.clock_mode,
                "supports_chunking": True,
                "depth_format": self.depth_format,
            },
            separators=(",", ":"),
        ).encode("utf-8")
        send_frame(sock, MSG_HELLO, hello_bytes)
        msg_type, _, payload = recv_frame(sock)
        if msg_type != MSG_HELLO_ACK:
            self.close()
            raise RuntimeError(f"Expected HELLO_ACK (0x02), received 0x{msg_type:02x}")
        self.hello_ack = json.loads(payload.decode("utf-8"))
        return self.hello_ack

    def recv_obs(self) -> ObsFrame:
        if self._sock is None:
            raise RuntimeError("Client is not connected")
        msg_type, _, payload = recv_frame(self._sock)
        if msg_type != MSG_OBS_FRAME:
            raise RuntimeError(f"Expected OBS_FRAME (0x10), received 0x{msg_type:02x}")
        cam_names = self.hello_ack.get("cameras", self.requested_cameras)
        return decode_obs_frame(payload, camera_names=cam_names)

    def send_action(
        self,
        actions: Sequence[float] | Sequence[Sequence[float]],
        gripper: float | Sequence[float] = 1.0,
        *,
        target_step: int = 0,
        mode: int = 1,
    ) -> None:
        if self._sock is None:
            raise RuntimeError("Client is not connected")
        payload = encode_action_cmd(self._seq_id, target_step, actions, gripper, mode=mode)
        self._seq_id += 1
        send_frame(self._sock, MSG_ACTION_CMD, payload)

    def reset(self, *, seed: int | None = None, branch: str | None = None) -> dict[str, Any]:
        if self._sock is None:
            raise RuntimeError("Client is not connected")
        req: dict[str, Any] = {}
        if seed is not None:
            req["seed"] = int(seed)
        if branch is not None:
            req["branch"] = str(branch)
        send_frame(self._sock, MSG_RESET_REQ, json.dumps(req, separators=(",", ":")).encode("utf-8"))
        msg_type, _, payload = recv_frame(self._sock)
        if msg_type != MSG_RESET_ACK:
            raise RuntimeError(f"Expected RESET_ACK (0x22), received 0x{msg_type:02x}")
        return json.loads(payload.decode("utf-8"))

    def send_ctrl_event(
        self,
        event_kind: str,
        *,
        reset_action_chunk: bool = False,
        sim_step: int = 0,
    ) -> None:
        if self._sock is None:
            return
        payload = json.dumps(
            {
                "event_kind": event_kind,
                "reset_action_chunk": reset_action_chunk,
                "sim_step": sim_step,
            },
            separators=(",", ":"),
        ).encode("utf-8")
        send_frame(self._sock, MSG_CTRL_EVENT, payload)

    def close(self) -> None:
        if self._sock is not None:
            try:
                self.send_ctrl_event("disconnect")
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def __enter__(self) -> ActuaBridgeClient:
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()
