# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import json
import os
import socket
import struct
import tempfile
import threading
from pathlib import Path
from typing import Any

import pytest

import actua
from actua.client import ActuaBridgeClient, parse_endpoint
from actua.eval_scenario_c import evaluate_scenario_c
from actua.protocol import (
    CAMERA_HEADER_STRUCT,
    MSG_ACTION_CMD,
    MSG_CTRL_EVENT,
    MSG_HELLO,
    MSG_HELLO_ACK,
    MSG_OBS_FRAME,
    MSG_RESET_ACK,
    MSG_RESET_REQ,
    PROPRIO_META_STRUCT,
    recv_frame,
    send_frame,
)


class _LoopbackActbServer:
    """Minimal ACTB v1 server for pure-Python unit testing of ActuaBridgeClient & ActuaEnv."""

    def __init__(self, *, use_uds: bool = False) -> None:
        self._stop = threading.Event()
        self._tmpdir: tempfile.TemporaryDirectory[str] | None = None
        if use_uds and hasattr(socket, "AF_UNIX"):
            self._tmpdir = tempfile.TemporaryDirectory(prefix="actua_py_test_")
            sock_path = os.path.join(self._tmpdir.name, "bridge.sock")
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            srv.bind(sock_path)
            self.endpoint = f"unix://{sock_path}"
        else:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(("127.0.0.1", 0))
            host, port = srv.getsockname()
            self.endpoint = f"tcp://{host}:{port}"
        srv.listen(4)
        srv.settimeout(0.1)
        self._srv = srv
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        with conn:
            try:
                mtype, _, payload = recv_frame(conn)
                if mtype != MSG_HELLO:
                    return
                hello = json.loads(payload.decode("utf-8"))
                cams = list(hello.get("requested_cameras", []))
                ack = {
                    "session_id": "py-unit-01",
                    "branch": "main",
                    "dt_ns": 2_000_000,
                    "control_period_steps": 10,
                    "dof_names": [f"j{i}" for i in range(7)],
                    "action_limits": [[-3.14, 3.14]] * 7,
                    "cameras": cams,
                }
                send_frame(conn, MSG_HELLO_ACK, json.dumps(ack).encode("utf-8"))

                qpos = [0.0, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0]
                qvel = [0.0] * 7
                qfrc = [0.0] * 7
                ee = [0.1, 0.0, 0.95, 0.0, 1.0, 0.0, 0.0]
                gripper = 1.0
                sim_step = 0

                w, h = 8, 8
                rgb_blob = bytes([120, 140, 160] * (w * h))
                depth_blob = struct.pack(f"<{w * h}H", *([900] * (w * h)))
                cam_hdr = CAMERA_HEADER_STRUCT.pack(w, h, 1, b"\x00\x00\x00", len(rgb_blob), len(depth_blob))
                cam_blobs = (cam_hdr + rgb_blob + depth_blob) * len(cams)

                while not self._stop.is_set():
                    meta = PROPRIO_META_STRUCT.pack(sim_step, sim_step * 2_000_000, 1, b"\x00\x00\x00", 7, len(cams))
                    vec = struct.pack("<29d", *qpos, *qvel, *qfrc, *ee, gripper)
                    send_frame(conn, MSG_OBS_FRAME, meta + vec + cam_blobs)

                    rt, _, rpayload = recv_frame(conn)
                    if rt == MSG_ACTION_CMD:
                        _, _, _, _, dof = struct.unpack_from("<QQBBH", rpayload, 0)
                        vals = struct.unpack_from(f"<{dof + 1}d", rpayload, 20)
                        for i in range(min(7, dof)):
                            err = vals[i] - qpos[i]
                            qvel[i] = 0.8 * qvel[i] + 0.2 * err
                            qpos[i] += 0.02 * qvel[i]
                            qfrc[i] = 40.0 * err
                        gripper = vals[dof]
                        sim_step += 10
                    elif rt == MSG_RESET_REQ:
                        qpos = [0.0, 0.45, 1.25, 1.44, 0.0, 0.0, 0.0]
                        qvel = [0.0] * 7
                        qfrc = [0.0] * 7
                        gripper = 1.0
                        sim_step = 0
                        rack = {"ok": True, "branch": "main", "sim_step": 0, "seed": 2026, "state_sha256": "0" * 64}
                        send_frame(conn, MSG_RESET_ACK, json.dumps(rack).encode("utf-8"))
                    elif rt == MSG_CTRL_EVENT:
                        break
                    else:
                        break
            except (EOFError, OSError, ValueError):
                return

    def stop(self) -> None:
        self._stop.set()
        try:
            self._srv.close()
        except OSError:
            pass
        self._thread.join(timeout=2.0)
        if self._tmpdir is not None:
            self._tmpdir.cleanup()


def _exercise_actua_env_roundtrip(srv: _LoopbackActbServer) -> None:
    try:
        with actua.connect(srv.endpoint, cameras=["cam_wrist", "cam_front"], max_steps=10) as env:
            assert env.action_space.shape == (8,)
            obs, info = env.reset(seed=2026)
            assert info["sim_step"] == 0
            assert info["control_owner"] == "POLICY_AUTONOMOUS"
            assert "cam_wrist" in obs["cameras"]
            assert "cam_front" in obs["cameras"]

            wrist = env.render("cam_wrist")
            assert wrist is not None
            assert wrist["width"] == 8 and wrist["height"] == 8

            for i in range(5):
                obs, reward, terminated, truncated, info = env.step([0.1, 0.5, 1.2, 1.4, 0.0, 0.0, 0.0, 0.5])
                assert reward == 0.0
                assert not terminated
                assert not truncated
                assert info["sim_step"] == (i + 1) * 10

            obs2, info2 = env.reset(seed=2026)
            assert info2["sim_step"] == 0
            assert float(obs2["proprio"]["qpos"][1]) == 0.45
    finally:
        srv.stop()


def test_actua_env_tcp_reset_step_render() -> None:
    srv = _LoopbackActbServer(use_uds=False)
    assert srv.endpoint.startswith("tcp://")
    _exercise_actua_env_roundtrip(srv)


@pytest.mark.skipif(not hasattr(socket, "AF_UNIX"), reason="AF_UNIX sockets are not supported on Windows")
def test_actua_env_uds_reset_step_render() -> None:
    srv = _LoopbackActbServer(use_uds=True)
    assert srv.endpoint.startswith("unix://")
    _exercise_actua_env_roundtrip(srv)


def test_parse_endpoint_and_windows_uds_guard() -> None:
    assert parse_endpoint("tcp://127.0.0.1:7320") == ("tcp", "127.0.0.1:7320")
    assert parse_endpoint("127.0.0.1:7320") == ("tcp", "127.0.0.1:7320")
    assert parse_endpoint("unix:///tmp/actua.sock") == ("uds", "/tmp/actua.sock")
    assert parse_endpoint("bridge.sock") == ("uds", "bridge.sock")
    if not hasattr(socket, "AF_UNIX"):
        client = ActuaBridgeClient("unix:///tmp/actua.sock")
        with pytest.raises(RuntimeError, match="AF_UNIX"):
            client.connect()


def test_eval_scenario_c_deterministic_rollout_export(tmp_path: Path) -> None:
    srv = _LoopbackActbServer(use_uds=False)
    try:
        out1 = tmp_path / "run1.json"
        out2 = tmp_path / "run2.json"
        rep1: dict[str, Any] = evaluate_scenario_c(srv.endpoint, steps=20, seed=2026, rollout_out=out1)
        rep2: dict[str, Any] = evaluate_scenario_c(srv.endpoint, steps=20, seed=2026, rollout_out=out2)
        assert rep1["control_steps"] == 20
        assert rep1["dt_s"] == 0.002
        assert rep1["control_period_steps"] == 10
        assert rep1["trajectory_sha256"] == rep2["trajectory_sha256"]
        assert out1.exists() and out2.exists()
        saved = json.loads(out1.read_text(encoding="utf-8"))
        assert saved["dt_s"] == 0.002
        assert saved["control_period_steps"] == 10
    finally:
        srv.stop()
