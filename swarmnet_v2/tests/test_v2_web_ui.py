"""Unit and HTTP integration tests for SwarmNet v2 web dashboard and bridge."""

from __future__ import annotations

import io
import json
from pathlib import Path
import py_compile
import sys

import pytest


SCRIPTS_DIR = Path(__file__).resolve().parent.parent / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import v2_web_ui as ui  # noqa: E402


class _FakeController:
    """In-memory controller double for HTTP handler tests."""

    def __init__(self) -> None:
        self.actions: list[dict] = []

    def get_state(self) -> dict:
        return {
            "phase": "airborne",
            "status_message": "N=5 airborne",
            "last_error": None,
            "config": {"n_drones": 5, "formation_preset": "grid"},
            "bridge_connected": True,
            "telemetry_age_s": 0.05,
            "summary": {"n_drones": 5, "alive_count": 5},
            "telemetry": {"formation_preset": "grid", "drones": {}},
            "events": [],
        }

    def handle_action(self, payload: dict) -> dict:
        action = payload.get("action")
        if action == "bad_value":
            raise ValueError("invalid field")
        if action == "conflict":
            raise RuntimeError("busy")
        self.actions.append(payload)
        return {"ok": True, "echo": payload}


def test_scripts_compile_cleanly() -> None:
    """Verify both host and container scripts have valid Python syntax."""
    py_compile.compile(str(SCRIPTS_DIR / "v2_web_ui.py"), doraise=True)
    py_compile.compile(str(SCRIPTS_DIR / "v2_telemetry_bridge.py"), doraise=True)


def test_load_env_lock_parses_and_preserves_overrides(tmp_path: Path) -> None:
    """Ensure .env.lock image pins load cleanly without overriding explicit env vars."""
    lock = tmp_path / ".env.lock"
    lock.write_text("# pin\nPX4_IMAGE=sha256:aaa\nROS_IMAGE=sha256:bbb\n", encoding="utf-8")
    loaded = ui.load_env_lock(lock, base_env={"PX4_IMAGE": "override", "OTHER": "1"})
    assert loaded["PX4_IMAGE"] == "override"
    assert loaded["ROS_IMAGE"] == "sha256:bbb"
    assert loaded["OTHER"] == "1"


def test_validation_helpers_accept_valid_and_reject_invalid() -> None:
    """Ensure parameter, fault, and kill validation enforces documented bounds."""
    cfg = ui.validate_config(
        {
            "n_drones": 5,
            "grid_width": 3,
            "spacing_m": 2.0,
            "altitude_m": 2.5,
            "formation_preset": "Circle",
            "behavior_mode": "degraded_safe_loiter",
            "use_hungarian": "true",
            "rebalance_on_loss": False,
        }
    )
    assert cfg["formation_preset"] == "circle"
    assert cfg["use_hungarian"] is True
    assert cfg["rebalance_on_loss"] is False

    live = ui.validate_live_params({"formation_preset": "v", "spacing_m": 3.0})
    assert live == {"formation_preset": "v", "spacing_m": 3.0}

    fault = ui.validate_inject_fault(
        {"link": "offboard", "n_faulted": 2, "drop_rate": 0.5, "outage_s": 8.0},
        n_drones=5,
    )
    assert fault["link"] == "offboard"
    assert ui.validate_kill_drone({"drone_id": 3}, n_drones=5) == 3

    for bad_fn in (
        lambda: ui.validate_config({"n_drones": 0}),
        lambda: ui.validate_config({"formation_preset": "hexagon"}),
        lambda: ui.validate_config({"use_hungarian": "maybe"}),
        lambda: ui.validate_live_params({"behavior_mode": "hold_last_command"}),
        lambda: ui.validate_inject_fault({"link": "gps"}, n_drones=5),
        lambda: ui.validate_inject_fault({"n_faulted": 6}, n_drones=5),
        lambda: ui.validate_kill_drone({"drone_id": 6}, n_drones=5),
    ):
        with pytest.raises(ValueError):
            bad_fn()


def test_compute_summary_metrics() -> None:
    """Summarize live telemetry, mode counts, errors, and safety tick fields."""
    telemetry = {
        "drones": {
            "1": {
                "state": {"alive": True},
                "mavros": {"mode": "OFFBOARD", "armed": True},
                "behavior_state": "NORMAL",
                "error_m": 0.3,
            },
            "2": {
                "state": {"alive": True},
                "mavros": {"mode": "OFFBOARD", "armed": True},
                "behavior_state": "DEGRADED_LOITER",
                "error_m": 0.4,
            },
            "3": {
                "state": {"alive": False},
                "mavros": {"mode": "AUTO.LAND", "armed": False},
                "behavior_state": "NORMAL",
                "error_m": 9.9,
            },
        },
        "safety": {
            "tick": {"min_separation_m": 1.85, "closest_pair": [1, 2], "max_speed_mps": 0.42},
            "cumulative": {"total_violations": 1},
        },
    }
    summary = ui.compute_summary(telemetry, {"n_drones": 3}, [3])
    assert summary["alive_count"] == 2
    assert summary["offboard_count"] == 2
    assert summary["armed_count"] == 2
    assert summary["degraded_count"] == 1
    assert summary["rms_error_m"] == pytest.approx(((0.09 + 0.16) / 2.0) ** 0.5, abs=1e-4)
    assert summary["max_error_m"] == 0.4
    assert summary["min_separation_m"] == 1.85
    assert summary["safety_violations"] == 1
    assert summary["killed_drones"] == [3]


def test_controller_ndjson_bridge_roundtrip() -> None:
    """Verify SwarmController parses bridge snapshots and correlates stdin/stdout acks."""
    fake_bridge_code = (
        "import json, sys, time\n"
        "sys.stdout.write(json.dumps({"
        "'type': 'telemetry', 'formation_preset': 'grid', 'n_drones': 2, "
        "'drones': {'1': {'state': {'alive': True, 'x': 0.0, 'y': 0.0, 'z': 2.5}, "
        "'mavros': {'mode': 'OFFBOARD', 'armed': True}, 'error_m': 0.1, 'behavior_state': 'NORMAL'}}}) + '\\n')\n"
        "sys.stdout.flush()\n"
        "for line in sys.stdin:\n"
        "    cmd = json.loads(line)\n"
        "    detail = {'faulted_drones': [1]} if cmd.get('action') == 'inject_fault' else {}\n"
        "    sys.stdout.write(json.dumps({'type': 'ack', 'id': cmd['id'], 'ok': True, 'detail': detail}) + '\\n')\n"
        "    sys.stdout.flush()\n"
    )
    ctrl = ui.SwarmController({"n_drones": 2})
    orig_docker_cmd = ctrl._docker_cmd
    ctrl._docker_cmd = lambda _service, _inner: [sys.executable, "-u", "-c", fake_bridge_code]  # type: ignore[method-assign]
    try:
        ctrl._start_bridge(2)
        ctrl._wait_for_telemetry(timeout_s=5.0)
        res_p = ctrl.handle_action({"action": "set_params", "params": {"formation_preset": "circle", "spacing_m": 2.5}})
        assert res_p["ok"] is True
        assert ctrl.get_state()["config"]["formation_preset"] == "circle"

        res_f = ctrl.handle_action({"action": "inject_fault", "link": "coordination", "n_faulted": 1})
        assert res_f == {"ok": True, "faulted_drones": [1]}

        res_c = ctrl.handle_action({"action": "clear_fault"})
        assert res_c == {"ok": True}
    finally:
        ctrl._stop_bridge()
        ctrl._docker_cmd = orig_docker_cmd  # type: ignore[method-assign]


class _NonClosingBytesIO(io.BytesIO):
    """BytesIO buffer preserved across BaseHTTPRequestHandler stream teardown."""

    def close(self) -> None:
        self.flush()


class _FakeSocket:
    """In-memory socket shim for exercising BaseHTTPRequestHandler without TCP sockets."""

    def __init__(self, raw_request: bytes) -> None:
        self._in = io.BytesIO(raw_request)
        self.out = _NonClosingBytesIO()

    def makefile(self, mode: str, *_args: object, **_kwargs: object) -> io.BytesIO:
        return self._in if "r" in mode else self.out

    def sendall(self, data: bytes) -> None:
        self.out.write(data)

    def close(self) -> None:
        return


def _dispatch_http(handler_cls: type[ui.SwarmHTTPHandler], raw_request: bytes) -> tuple[int, bytes]:
    sock = _FakeSocket(raw_request)
    handler_cls(sock, ("127.0.0.1", 12345), None)  # type: ignore[arg-type]
    raw_resp = sock.out.getvalue()
    head, _, body = raw_resp.partition(b"\r\n\r\n")
    status_line = head.split(b"\r\n", 1)[0].decode("ascii")
    status_code = int(status_line.split(" ", 2)[1])
    return status_code, body


def _post_action_bytes(payload: dict) -> bytes:
    raw = json.dumps(payload).encode("utf-8")
    return (
        f"POST /api/action HTTP/1.1\r\nHost: localhost\r\n"
        f"Content-Type: application/json\r\nContent-Length: {len(raw)}\r\n"
        f"Connection: close\r\n\r\n"
    ).encode("ascii") + raw


def test_http_server_routes_and_errors() -> None:
    """Verify /, /api/state, /api/action, and HTTP error status codes."""
    fake = _FakeController()
    server = ui.make_http_server("127.0.0.1", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        code, body_html = _dispatch_http(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code == 200
        assert "SwarmNet v2.0 Mission Control" in body_html.decode("utf-8")

        code, body_state = _dispatch_http(
            handler_cls, b"GET /api/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n"
        )
        state = json.loads(body_state.decode("utf-8"))
        assert code == 200
        assert state["phase"] == "airborne"

        code, body_ok = _dispatch_http(
            handler_cls, _post_action_bytes({"action": "set_params", "params": {"formation_preset": "v"}})
        )
        assert code == 200
        assert json.loads(body_ok.decode("utf-8"))["ok"] is True

        code, _ = _dispatch_http(handler_cls, _post_action_bytes({"action": "bad_value"}))
        assert code == 400

        code, _ = _dispatch_http(handler_cls, _post_action_bytes({"action": "conflict"}))
        assert code == 409

        code, _ = _dispatch_http(
            handler_cls, b"GET /unknown HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n"
        )
        assert code == 404
    finally:
        server.server_close()
