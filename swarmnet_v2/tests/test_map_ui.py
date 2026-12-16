"""Unit and HTTP route tests for the ROS2 container Leaflet Map UI node."""

from __future__ import annotations

import io
import json
from pathlib import Path
import py_compile
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from math import isnan

from swarmnet_master.geo import WorldGeoReference  # noqa: E402
from swarmnet_master.map_ui_node import (  # noqa: E402
    CameraStreamHub,
    MapUIState,
    make_map_http_server,
    validate_goal_payload,
    validate_lead_payload,
    validate_params_payload,
    validate_teleop_payload,
)


class _KeepOpenBytesIO(io.BytesIO):
    def close(self) -> None:
        self.flush()


class _FakeSocket:
    def __init__(self, raw_request: bytes) -> None:
        self._in = io.BytesIO(raw_request)
        self.out = _KeepOpenBytesIO()

    def makefile(self, mode: str, *_args: object, **_kwargs: object) -> io.BytesIO:
        return self._in if "r" in mode else self.out

    def sendall(self, data: bytes) -> None:
        self.out.write(data)

    def close(self) -> None:
        return


def _dispatch(handler_cls: type, raw: bytes) -> tuple[int, bytes]:
    sock = _FakeSocket(raw)
    handler_cls(sock, ("127.0.0.1", 12345), None)
    head, _, body = sock.out.getvalue().partition(b"\r\n\r\n")
    code = int(head.split(b"\r\n", 1)[0].decode("ascii").split(" ", 2)[1])
    return code, body


def _post_bytes(path: str, payload: dict) -> bytes:
    body = json.dumps(payload).encode("utf-8")
    return (
        f"POST {path} HTTP/1.1\r\nHost: localhost\r\n"
        f"Content-Type: application/json\r\nContent-Length: {len(body)}\r\n"
        f"Connection: close\r\n\r\n"
    ).encode("ascii") + body


import threading

def _make_sof0_jpeg(width: int, height: int) -> bytes:
    """Create a tiny valid SOF0-framed JPEG byte sequence with given dimensions."""
    sof0 = (
        b"\xff\xc0\x00\x0b\x08"
        + height.to_bytes(2, "big")
        + width.to_bytes(2, "big")
        + b"\x01\x01\x11\x00"
    )
    return b"\xff\xd8" + sof0 + b"\xff\xd9"


class _FakeBackend:
    def __init__(self) -> None:
        self.n_drones = 5
        self.leads: list[int] = []
        self.teleops: list[tuple[float, float]] = []
        self.goals: list[tuple[float, float]] = []
        self.cancelled = False
        self.params: list[dict] = []
        self.demands: list[list[tuple[int, str]]] = []
        self.camera_hub = CameraStreamHub(self.n_drones, on_demand_changed=self.demands.append)

    def get_state(self) -> dict:
        return {
            "n_drones": self.n_drones,
            "mission": {"state": "IDLE"},
            "drones": {},
            "camera": self.camera_hub.status_snapshot(),
        }

    def select_lead(self, drone_id: int) -> dict:
        self.leads.append(drone_id)
        return {"ok": True, "lead_drone_id": drone_id}

    def send_teleop(self, vx_mps: float, vy_mps: float) -> dict:
        self.teleops.append((vx_mps, vy_mps))
        return {"ok": True, "vx": vx_mps, "vy": vy_mps}

    def send_goal(self, lat_deg: float, lon_deg: float) -> dict:
        self.goals.append((lat_deg, lon_deg))
        return {"ok": True, "lat": lat_deg, "lon": lon_deg}

    def cancel_mission(self) -> dict:
        self.cancelled = True
        return {"ok": True, "message": "lead_drone state=CANCELLED"}

    def set_params(self, params: dict) -> dict:
        if params.get("formation_preset") == "bad":
            raise ValueError("Unsupported formation_preset")
        if params.get("geofence_radius_m") == 1.5:
            raise RuntimeError("cannot change geofence during an active mission")
        self.params.append(params)
        return {"ok": True}

    def acquire_camera_viewer(
        self, drone_id: int, source: str = "gz", slot: str | int | None = None
    ) -> int:
        return self.camera_hub.acquire_viewer(drone_id, source=source, slot=slot)

    def wait_camera_frame(self, token: int, last_seq: int, timeout_s: float = 0.25) -> tuple[bool, int, bytes | None]:
        return self.camera_hub.wait_next_frame(token, last_seq, timeout_s=timeout_s)

    def release_camera_viewer(self, token: int) -> None:
        self.camera_hub.release_viewer(token)

    def stop_camera_streams(self, slot: str | int | None = None) -> dict:
        if slot is not None and str(slot).strip() != "":
            self.camera_hub.stop_slot(slot)
        else:
            self.camera_hub.stop_all()
        return {"ok": True}


def test_map_ui_node_compiles_cleanly() -> None:
    """Verify map_ui_node.py compiles cleanly with Python syntax check."""
    py_compile.compile(str(MASTER_ROOT / "swarmnet_master" / "map_ui_node.py"), doraise=True)


def test_map_ui_state_projects_drones_to_latlon_and_error() -> None:
    """MapUIState computes accurate drone GPS coordinates and error from ENU telemetry."""
    ref = WorldGeoReference(47.397971, 8.546164, 47.45)
    store = MapUIState(2)
    store.update_mission_status({
        "state": "MOVING",
        "world_geo_origin": {"lat0_deg": ref.lat0_deg, "lon0_deg": ref.lon0_deg, "alt0_m": ref.alt0_m},
    })
    store.update_formation("circle", {1: [20.0, 0.0, 2.5, 0.0]})
    store.update_drone_state(1, {"x": 20.0, "y": 0.0, "z": 2.5, "alive": True, "comms_healthy": True})
    store.update_mavros_state(1, {"connected": True, "armed": True, "mode": "OFFBOARD"})

    snap = store.snapshot()
    d1 = snap["drones"]["1"]
    assert snap["formation_preset"] == "circle"
    assert d1["error_m"] == 0.0
    assert d1["latlon"][0] == pytest.approx(ref.world_enu_to_latlon(20.0, 0.0, 2.5)[0], abs=1e-7)
    assert d1["latlon"][1] == pytest.approx(ref.world_enu_to_latlon(20.0, 0.0, 2.5)[1], abs=1e-7)


def test_validate_goal_payload_bounds() -> None:
    """Reject missing or out-of-range lat/lon values cleanly."""
    assert validate_goal_payload({"lat": 47.39, "lon": 8.54}) == (47.39, 8.54)
    for bad in ({}, {"lat": 91.0, "lon": 8.0}, {"lat": 47.0, "lon": -181.0}, {"lat": float("nan"), "lon": 8.0}):
        with pytest.raises(ValueError):
            validate_goal_payload(bad)


def test_validate_lead_and_teleop_payloads() -> None:
    """Validate /api/lead id bounds (0..N, non-bool) and /api/teleop finite velocity limits."""
    assert validate_lead_payload({"id": 0}, 5) == 0
    assert validate_lead_payload({"id": 3}, 5) == 3
    for bad_lead in ({}, {"id": True}, {"id": -1}, {"id": 6}, {"id": "3"}):
        with pytest.raises(ValueError):
            validate_lead_payload(bad_lead, 5)

    assert validate_teleop_payload({"vx": 1.0, "vy": -0.5}) == (1.0, -0.5)
    assert validate_teleop_payload({}) == (0.0, 0.0)
    for bad_teleop in ({"vx": float("nan"), "vy": 0.0}, {"vx": 4.0, "vy": 4.0}):
        with pytest.raises(ValueError):
            validate_teleop_payload(bad_teleop)


def test_map_http_handler_routes_and_zero_bind() -> None:
    """Verify /, /api/state, /api/lead, /api/teleop, /api/goal, /api/cancel, /api/params and 0.0.0.0 bind."""
    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        assert server.server_address[0] == "0.0.0.0"

        code, body_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        html = body_html.decode("utf-8")
        assert code == 200
        assert "Leaflet" in html
        assert "L.map" in html
        assert "/api/teleop" in html
        assert "/api/camera/stream" in html
        assert "/api/camera/stop" in html
        assert "cameraDock" in html
        assert "camSrcSel0" in html
        assert "camSrcSel1" in html
        assert "keydown" in html
        assert "blur" in html
        assert "fenceLatInput" in html
        assert "applyGeofenceInputs" in html
        assert "toggleDragFence" in html
        assert "resetGeofenceOrigin" in html
        assert "150" in html

        code, body_state = _dispatch(handler_cls, b"GET /api/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code == 200
        assert json.loads(body_state)["n_drones"] == 5

        code, body_lead = _dispatch(handler_cls, _post_bytes("/api/lead", {"id": 3}))
        assert code == 200
        assert json.loads(body_lead)["lead_drone_id"] == 3
        assert fake.leads == [3]

        code, _ = _dispatch(handler_cls, _post_bytes("/api/lead", {"id": 9}))
        assert code == 400

        code, _ = _dispatch(handler_cls, _post_bytes("/api/teleop", {"vx": 0.8, "vy": -0.4}))
        assert code == 200
        assert fake.teleops == [(0.8, -0.4)]

        code, _ = _dispatch(handler_cls, _post_bytes("/api/teleop", {"vx": 9.0, "vy": 0.0}))
        assert code == 400

        code, _ = _dispatch(handler_cls, _post_bytes("/api/goal", {"lat": 47.398, "lon": 8.546}))
        assert code == 200
        assert fake.goals == [(47.398, 8.546)]

        code, _ = _dispatch(handler_cls, _post_bytes("/api/goal", {"lat": 200.0, "lon": 8.546}))
        assert code == 400

        code, _ = _dispatch(handler_cls, _post_bytes("/api/cancel", {}))
        assert code == 200
        assert fake.cancelled is True

        code, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"formation_preset": "v"}))
        assert code == 200
        assert fake.params == [{"formation_preset": "v"}]

        code, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"formation_preset": "bad"}))
        assert code == 400

        code, body_fence = _dispatch(
            handler_cls,
            _post_bytes("/api/params", {"geofence_center_lat": 47.3981, "geofence_center_lon": 8.5462, "geofence_radius_m": 80}),
        )
        assert code == 200
        assert json.loads(body_fence)["ok"] is True

        # Reset center with null lat/lon translates cleanly to NaN for ROS2
        cleaned_reset = validate_params_payload({"geofence_center_lat": None, "geofence_center_lon": None, "geofence_radius_m": 150})
        assert isnan(cleaned_reset["geofence_center_lat"]) and isnan(cleaned_reset["geofence_center_lon"])
        assert cleaned_reset["geofence_radius_m"] == 150.0

        # Invalid numeric geofence radius -> 400; ROS2 runtime rejection -> 409 Conflict
        code, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"geofence_radius_m": -10}))
        assert code == 400
        code, err_conflict = _dispatch(handler_cls, _post_bytes("/api/params", {"geofence_radius_m": 1.5}))
        assert code == 409
        assert "active mission" in json.loads(err_conflict)["error"]

        code, _ = _dispatch(handler_cls, b"GET /api/camera/stream?id=9 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code == 400
        code, _ = _dispatch(handler_cls, b"GET /api/camera/stream?id=1&src=bad HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code == 400

        # While no viewer is active, push_frame drops frames cleanly without storing/encoding
        jpg_gz = _make_sof0_jpeg(320, 240)
        jpg_ph = _make_sof0_jpeg(640, 480)
        assert fake.camera_hub.push_frame(1, jpg_gz, source="gz") is False
        assert fake.camera_hub.push_frame(1, jpg_ph, source="phone") is False

        stop_ev = threading.Event()
        def _feed() -> None:
            while not stop_ev.is_set():
                fake.camera_hub.push_frame(1, jpg_gz, source="gz")
                fake.camera_hub.push_frame(1, jpg_ph, source="phone")
                stop_ev.wait(0.03)
        t = threading.Thread(target=_feed, daemon=True)
        t.start()
        try:
            code_gz, body_gz = _dispatch(
                handler_cls,
                b"GET /api/camera/stream?id=1&src=gz&slot=0&max_frames=2 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
            )
            code_ph, body_ph = _dispatch(
                handler_cls,
                b"GET /api/camera/stream?id=1&src=phone&slot=1&max_frames=2 HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n",
            )
        finally:
            stop_ev.set()
            t.join(timeout=1.0)
        assert code_gz == 200
        assert code_ph == 200
        assert body_gz.count(b"--frame\r\nContent-Type: image/jpeg\r\n") == 2
        assert body_ph.count(b"--frame\r\nContent-Type: image/jpeg\r\n") == 2
        assert fake.demands == [[(1, "gz")], [], [(1, "phone")], []]

        code, _ = _dispatch(handler_cls, _post_bytes("/api/camera/stop", {"slot": 0}))
        assert code == 200
        code, _ = _dispatch(handler_cls, _post_bytes("/api/camera/stop", {}))
        assert code == 200
    finally:
        server.server_close()
