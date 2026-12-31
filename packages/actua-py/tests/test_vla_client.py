# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import json
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import pytest

from actua.vla import VlaClient


class _MockVlaServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self) -> None:
        self.requests_served = 0
        self.reset_count = 0
        self.last_path = ""
        self.last_reset_flag = False
        self.override_response: dict[str, Any] | None = None
        super().__init__(("127.0.0.1", 0), _MockVlaHandler)

    @property
    def url(self) -> str:
        host, port = self.server_address[:2]
        return f"http://{host}:{port}"


class _MockVlaHandler(BaseHTTPRequestHandler):
    server: _MockVlaServer  # type: ignore[assignment]

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send(self, code: int, obj: dict[str, Any]) -> None:
        raw = json.dumps(obj, separators=(",", ":")).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:  # noqa: N802
        if self.path == "/health":
            self._send(
                HTTPStatus.OK,
                {
                    "status": "ok",
                    "service": "unit-mock-vla",
                    "protocol_version": 1,
                    "requests_served": self.server.requests_served,
                    "reset_count": self.server.reset_count,
                },
            )
            return
        self._send(HTTPStatus.NOT_FOUND, {"error": "not_found"})

    def do_POST(self) -> None:  # noqa: N802
        n = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(n).decode("utf-8")) if n > 0 else {}
        if self.path == "/reset":
            self.server.reset_count += 1
            self._send(
                HTTPStatus.OK,
                {"status": "reset", "reset_acknowledged": True, "reset_count": self.server.reset_count},
            )
            return
        if self.path in ("/act", "/predict", "/v1/action-chunk"):
            self.server.requests_served += 1
            self.server.last_path = self.path
            reset_req = bool(body.get("reset_action_chunk", False))
            self.server.last_reset_flag = reset_req
            step = int(body.get("step", 0))
            cs = int(body.get("chunk_size", 4))
            if self.server.override_response is not None:
                self._send(HTTPStatus.OK, self.server.override_response)
                return
            actions = [[round(0.01 * (step + h), 4)] * 7 for h in range(cs)]
            grippers = [1.0 if (step + h) < 20 else 0.0 for h in range(cs)]
            self._send(
                HTTPStatus.OK,
                {
                    "chunk_id": f"chk_{step:04d}_{int(reset_req)}",
                    "step": step,
                    "chunk_size": cs,
                    "dof": 7,
                    "control_mode": "joint_pos",
                    "control_state": body.get("control_state", "POLICY_AUTONOMOUS"),
                    "reset_acknowledged": reset_req,
                    "phase": "reach",
                    "phases": ["reach"] * cs,
                    "actions": actions,
                    "gripper": grippers,
                    "simulated_latency_ms": 0.0,
                },
            )
            return
        self._send(HTTPStatus.NOT_FOUND, {"error": "not_found"})


def test_vla_client_endpoints_chunking_and_reset_action_chunk() -> None:
    srv = _MockVlaServer()
    t = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    t.start()
    try:
        client = VlaClient(srv.url, chunk_size=4)
        h = client.health()
        assert h["status"] == "ok"

        # Verify all 3 action endpoint aliases work
        for alias in ("/act", "/predict", "/v1/action-chunk"):
            chk = client.act(step=0, qpos=[0.0] * 7, endpoint_override=alias)
            assert chk.chunk_size == 4
            assert srv.last_path == alias

        # Receding-horizon chunking: 4 steps consume 1 server call
        calls_before = client.calls
        obs = {"proprio": {"qpos": [0.0] * 7, "qvel": [0.0] * 7, "ee_pose": [0.0] * 7, "gripper": 1.0}}
        for s in range(4):
            q, g = client.predict_next(obs, step=s)
            assert len(q) == 7
            assert g == 1.0
        assert client.calls == calls_before + 1

        # Trigger explicit reset_action_chunk=True (simulating human takeover -> handoff)
        reset_resp = client.reset(notify_server=True)
        assert reset_resp["reset_acknowledged"] is True
        assert srv.reset_count == 1

        # Next predict_next must immediately re-query with reset_action_chunk=True
        q_after, _ = client.predict_next(obs, step=10, control_state="HANDOFF_BLENDING")
        assert len(q_after) == 7
        assert client.calls == calls_before + 2
        assert srv.last_reset_flag is True
        assert client.last_chunk is not None and client.last_chunk.reset_acknowledged is True
    finally:
        srv.shutdown()
        srv.server_close()
        t.join(timeout=2.0)


def test_p2_3_vla_client_rejects_non_http_schemes() -> None:
    for bad_url in (
        "file:///etc/passwd",
        "ftp://127.0.0.1:21/act",
        "javascript:alert(1)",
        "http://",
        "not-a-url",
    ):
        with pytest.raises(ValueError, match="http:// and https://"):
            VlaClient(bad_url)

    # Valid http and https URLs are accepted
    assert VlaClient("http://127.0.0.1:8000/").base_url == "http://127.0.0.1:8000"
    assert VlaClient("https://vla.local:8443").base_url == "https://vla.local:8443"


@pytest.mark.parametrize(
    ("bad_actions", "bad_gripper", "err_match"),
    [
        ([], [1.0], "empty or non-list 'actions'"),
        ([[0.0] * 7], [], "empty or non-list 'gripper'"),
        ([[]], [1.0], "empty or non-list action row"),
        ([[0.0] * 7, [0.0] * 7], [1.0], "mismatched lengths"),
        ([[0.0] * 7, [0.0] * 6], [1.0, 1.0], "inconsistent action DOF"),
        ([[0.0] * 6 + [True]], [1.0], "non-finite action value"),
        ([[0.0] * 7], [False], "non-finite gripper value"),
    ],
)
def test_m3_vla_client_guards_empty_or_malformed_actions_and_gripper(
    bad_actions: Any,
    bad_gripper: Any,
    err_match: str,
) -> None:
    srv = _MockVlaServer()
    srv.override_response = {
        "chunk_id": "chk_bad",
        "step": 0,
        "chunk_size": len(bad_actions) if isinstance(bad_actions, list) else 0,
        "dof": 7,
        "control_mode": "joint_pos",
        "control_state": "POLICY_AUTONOMOUS",
        "reset_acknowledged": False,
        "actions": bad_actions,
        "gripper": bad_gripper,
    }
    t = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    t.start()
    try:
        client = VlaClient(srv.url, chunk_size=2)
        with pytest.raises(ValueError, match=err_match):
            client.act(step=0, qpos=[0.0] * 7)
    finally:
        srv.shutdown()
        srv.server_close()
        t.join(timeout=2.0)
