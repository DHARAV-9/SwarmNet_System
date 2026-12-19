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
    build_far_fence_relocate_offer,
    compute_geodesic_from_state,
    compute_route_preview_from_state,
    make_map_http_server,
    submit_relocate_request,
    validate_arrival_action_payload,
    validate_corridor_action_payload,
    validate_demo_hit_payload,
    validate_goal_payload,
    validate_lead_payload,
    validate_load_buildings_payload,
    validate_params_payload,
    validate_relocate_payload,
    validate_route_payload,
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
        self.nofly_zones: list[dict] = []
        self.geofence_radius_m: float = 150.0
        self.demands: list[list[tuple[int, str]]] = []
        self.camera_hub = CameraStreamHub(self.n_drones, on_demand_changed=self.demands.append)

    def get_state(self) -> dict:
        ref = WorldGeoReference(47.397971, 8.546164, 47.45)
        return {
            "n_drones": self.n_drones,
            "formation_preset": "grid",
            "mission": {
                "state": "IDLE",
                "world_geo_origin": {"lat0_deg": ref.lat0_deg, "lon0_deg": ref.lon0_deg, "alt0_m": ref.alt0_m},
                "geofence_radius_m": self.geofence_radius_m,
                "geofence_center_enu": [0.0, 0.0],
                "center_world_enu": [0.0, 0.0],
                "nofly_zones": self.nofly_zones,
                "nofly_safety_margin_m": 1.0,
                "buildings": getattr(self, "buildings_payload", {"enabled": False, "source": "off", "items": []}),
            },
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

    def preview_route(self, waypoints: list[tuple[float, float]]) -> dict:
        return compute_route_preview_from_state(self.get_state(), waypoints)

    def send_route(self, waypoints: list[tuple[float, float]]) -> dict:
        prev = self.preview_route(waypoints)
        if not prev["geofence_ok"]:
            raise RuntimeError(prev["geofence_reason"])
        self.routes = getattr(self, "routes", []) + [waypoints]
        return {"ok": True, "count": len(waypoints), "eta_s": prev["eta_s"]}

    def cancel_mission(self) -> dict:
        self.cancelled = True
        return {"ok": True, "message": "lead_drone state=CANCELLED"}

    def set_params(self, params: dict) -> dict:
        if params.get("formation_preset") == "bad":
            raise ValueError("Unsupported formation_preset")
        if params.get("geofence_radius_m") == 1.5:
            raise RuntimeError("cannot change geofence during an active mission")
        if params.get("geofence_center_lat") and float(params["geofence_center_lat"]) < 30.0:
            raise RuntimeError("6344.31 km @ 091.9 deg True from active home is outside the active +-250m Gazebo flat ground plane")
        self.params.append(params)
        return {"ok": True}

    def compute_geodesic(self, lat_deg: float, lon_deg: float) -> dict:
        return compute_geodesic_from_state(self.get_state(), lat_deg, lon_deg)

    def request_relocate(self, lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> tuple[int, dict]:
        if getattr(self, "_evidence_dir", None) is not None:
            return submit_relocate_request(self._evidence_dir, self.get_state(), lat_deg, lon_deg, alt_m)
        return 202, {"ok": True, "state": "pending", "lat": lat_deg, "lon": lon_deg, "alt": alt_m}

    def set_nofly_zones(self, zones: list[dict]) -> dict:
        ref = WorldGeoReference(47.397971, 8.546164, 47.45)
        converted = []
        for idx, z in enumerate(zones):
            verts = z.get("vertices_enu") or [
                [ref.latlon_to_world_enu(w["lat"], w["lon"], None)[0], ref.latlon_to_world_enu(w["lat"], w["lon"], None)[1]]
                for w in (z.get("waypoints") or [])
            ]
            converted.append({
                "id": z.get("id") or f"nfz-{idx + 1}",
                "label": z.get("label") or z.get("id") or f"nfz-{idx + 1}",
                "vertices_enu": verts,
            })
        self.nofly_zones = converted
        return {"ok": True, "count": len(converted)}

    def trigger_arrival_action(self, action: str) -> dict:
        act = validate_arrival_action_payload({"action": action})
        self.arrival_actions = getattr(self, "arrival_actions", []) + [act]
        if act == "return_home" and getattr(self, "fail_return_home", False):
            raise RuntimeError("Return home blocked by virtual no-fly zone")
        return {"ok": True, "action": act}

    def trigger_demo_hit(
        self,
        drone_id: int | None = None,
        target_type: str = "building",
        target_label: str = "Demo Building",
    ) -> dict:
        self.demo_hits = getattr(self, "demo_hits", []) + [(drone_id, target_type, target_label)]
        return {"ok": True, "action": "demo_hit", "drone_id": drone_id or 2, "target_type": target_type, "target_label": target_label}

    def clear_virtual_hits(self) -> dict:
        self.hits_cleared = getattr(self, "hits_cleared", 0) + 1
        return {"ok": True, "action": "clear_hits"}

    def load_buildings(self, radius_m: float = 180.0, force_refresh: bool = False) -> dict:
        from swarmnet_master.osm_buildings import OSM_ODBL_ATTRIBUTION, evaluate_building_policy, load_buildings_for_location
        res = load_buildings_for_location(
            47.397971,
            8.546164,
            47.45,
            radius_m=radius_m,
            force_refresh=force_refresh,
            fetcher=lambda *_args: (_ for _ in ()).throw(TimeoutError("offline")),
        )
        pol = evaluate_building_policy(
            res.buildings,
            drone_altitude_m=2.5,
            allow_fly_over=False,
            inflation_m=2.7,
            geo_ref=WorldGeoReference(47.397971, 8.546164, 47.45),
        )
        self.buildings_payload = {
            "enabled": True,
            "source": res.source,
            "fallback_reason": res.fallback_reason,
            "attribution": res.attribution,
            "allow_fly_over": False,
            "total_buildings": pol["total_buildings"],
            "unknown_height_count": pol["unknown_height_count"],
            "active_blocking_count": pol["active_blocking_count"],
            "items": pol["ui_items"],
        }
        return {"ok": True, "source": res.source, "count": pol["total_buildings"], "unknown_height_count": pol["unknown_height_count"]}

    def clear_buildings(self) -> dict:
        self.buildings_payload = {"enabled": False, "source": "off", "items": []}
        return {"ok": True, "cleared": True}

    def trigger_corridor_action(self, action: str) -> dict:
        self.corridor_actions = getattr(self, "corridor_actions", []) + [action]
        return {"ok": True, "action": action}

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
        assert "modeRouteBtn" in html
        assert "/api/route/preview" in html
        assert "/api/route" in html
        assert "startPlannedRoute" in html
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

        # Step 2: vendored Leaflet assets (no CDN) + satellite/OSM switcher + offline grid tiles
        assert "unpkg.com" not in html
        assert "/static/leaflet/leaflet.css" in html
        assert "/static/leaflet/leaflet.js" in html
        assert "server.arcgisonline.com/ArcGIS/rest/services/World_Imagery" in html
        assert "wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage" in html
        assert "tile.openstreetmap.org" in html
        assert "/tiles/offline/{z}/{x}/{y}.png" in html
        assert "verify provider terms before public use" in html

        code_css, body_css = _dispatch(handler_cls, b"GET /static/leaflet/leaflet.css HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_css == 200 and b".leaflet-container" in body_css
        code_js, body_js = _dispatch(handler_cls, b"GET /static/leaflet/leaflet.js HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_js == 200 and len(body_js) > 50_000
        code_img, body_img = _dispatch(handler_cls, b"GET /static/leaflet/images/layers.png HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_img == 200 and body_img.startswith(b"\x89PNG")
        code_trav, _ = _dispatch(handler_cls, b"GET /static/leaflet/../map_ui_node.py HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_trav == 404

        code_tile, body_tile = _dispatch(handler_cls, b"GET /tiles/offline/18/137297/91573.png HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_tile == 200
        assert body_tile.startswith(b"\x89PNG\r\n\x1a\n")
        assert body_tile[12:16] == b"IHDR"
        assert int.from_bytes(body_tile[16:20], "big") == 256
        assert int.from_bytes(body_tile[20:24], "big") == 256

        code_bad_tile, _ = _dispatch(handler_cls, b"GET /tiles/offline/99/0/0.png HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_bad_tile == 400

        # Step 3: Route validation, preview endpoint (valid + out-of-fence), and dispatch
        with pytest.raises(ValueError):
            validate_route_payload({"waypoints": []})
        ref = WorldGeoReference(47.397971, 8.546164, 47.45)
        wps_ok = [
            {"lat": ref.world_enu_to_latlon(20.0, 0.0, 0.0)[0], "lon": ref.world_enu_to_latlon(20.0, 0.0, 0.0)[1]},
            {"lat": ref.world_enu_to_latlon(20.0, 20.0, 0.0)[0], "lon": ref.world_enu_to_latlon(20.0, 20.0, 0.0)[1]},
            {"lat": ref.world_enu_to_latlon(0.0, 20.0, 0.0)[0], "lon": ref.world_enu_to_latlon(0.0, 20.0, 0.0)[1]},
            {"lat": ref.world_enu_to_latlon(0.0, 0.0, 0.0)[0], "lon": ref.world_enu_to_latlon(0.0, 0.0, 0.0)[1]},
        ]
        code_rp, body_rp = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": wps_ok}))
        assert code_rp == 200
        rp = json.loads(body_rp)
        assert rp["geofence_ok"] is True
        assert rp["total_distance_m"] > 60.0
        assert rp["eta_s"] > 40.0
        assert len(rp["path_latlon"]) > len(wps_ok)
        assert rp["min_corner_speed_mps"] < 1.5

        wps_bad = [wps_ok[0], {"lat": ref.world_enu_to_latlon(260.0, 0.0, 0.0)[0], "lon": ref.world_enu_to_latlon(260.0, 0.0, 0.0)[1]}]
        code_rpb, body_rpb = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": wps_bad}))
        assert code_rpb == 200
        rpb = json.loads(body_rpb)
        assert rpb["geofence_ok"] is False and "waypoint 2" in rpb["geofence_reason"]

        code_r, body_r = _dispatch(handler_cls, _post_bytes("/api/route", {"waypoints": wps_ok}))
        assert code_r == 200 and json.loads(body_r)["count"] == 4
        code_rb, _ = _dispatch(handler_cls, _post_bytes("/api/route", {"waypoints": wps_bad}))
        assert code_rb == 409

        # Part B: WGS-84 geodesic readout, far-fence relocate prompt, relocate UI assets
        assert "wgs84Geodesic" in html
        assert "/api/relocate" in html
        assert "relocatePromptBanner" in html
        assert "relocateHomeBtn" in html
        assert "Gazebo's ground is flat" in html
        assert "lastHomeOriginKey" in html
        assert "droneTrails" in html
        assert "relocateOverlay" in html
        assert "setRelocationControlsLocked" in html
        assert "relocateProgressFill" in html
        assert "eta_is_approximate" in html
        assert "110" in html
        assert "/api/nofly" in html
        assert "modeNoflyBtn" in html
        assert "finishDraftNoflyZone" in html
        assert "Virtual no-fly zones only" in html

        code_geo, body_geo = _dispatch(handler_cls, _post_bytes("/api/geodesic", {"lat": 22.3973186, "lon": 73.5478080}))
        assert code_geo == 200
        g = json.loads(body_geo)
        assert g["distance_km"] > 5000.0
        assert g["within_ground_plane"] is False
        assert g["local_enu"] is None
        assert "km" in g["readout"]

        code_far_p, body_far_p = _dispatch(
            handler_cls,
            _post_bytes("/api/params", {"geofence_center_lat": 22.3973186, "geofence_center_lon": 73.5478080, "geofence_radius_m": 150.0}),
        )
        assert code_far_p == 409
        fp = json.loads(body_far_p)
        assert fp["can_relocate"] is True
        assert fp["relocate_offer"]["distance_km"] > 5000.0
        assert fp["relocate_offer"]["relocate_allowed"] is True
    finally:
        server.server_close()


def test_relocate_http_idle_vs_mid_mission(tmp_path: Path) -> None:
    """Verify /api/relocate writes request when idle with heartbeat, and returns 409 mid-mission or offline."""
    with pytest.raises(ValueError):
        validate_relocate_payload({"lat": 28.6, "lon": 77.2, "alt": 99999.0})

    fake = _FakeBackend()
    fake._evidence_dir = tmp_path
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        # Offline sim_manager -> 409
        code_off, body_off = _dispatch(handler_cls, _post_bytes("/api/relocate", {"lat": 28.613939, "lon": 77.209021}))
        assert code_off == 409
        assert "sim_manager" in json.loads(body_off)["error"]

        # Heartbeat online, idle -> 202 Accepted and writes request/status files
        import time as _time
        (tmp_path / ".sim_manager_heartbeat.json").write_text(
            json.dumps({"wall_time_s": _time.time(), "estimated_restart_s": 42.0}),
            encoding="utf-8",
        )
        code_ok, body_ok = _dispatch(
            handler_cls,
            _post_bytes("/api/relocate", {"lat": 28.613939, "lon": 77.209021, "alt": 216.0}),
        )
        assert code_ok == 202
        ok_data = json.loads(body_ok)
        assert ok_data["state"] == "pending"
        assert ok_data["distance_km"] > 5000.0
        assert (tmp_path / ".relocate_request.json").is_file()

        # Duplicate request while pending -> 409
        code_dup, _ = _dispatch(handler_cls, _post_bytes("/api/relocate", {"lat": 28.613939, "lon": 77.209021}))
        assert code_dup == 409

        # Mid-mission gate via mission state -> 409
        fake_state = fake.get_state()
        fake_state["mission"]["state"] = "MOVING"
        fake_state["mission"]["mission_active"] = True
        fake_state["mission"]["relocate_allowed"] = False
        fake_state["mission"]["relocate_blocked_reason"] = (
            "cannot relocate simulation while fleet mission is active (virtual leader MOVING)"
        )
        (tmp_path / ".relocate_status.json").write_text(json.dumps({"state": "completed"}), encoding="utf-8")
        code_mid, body_mid = submit_relocate_request(tmp_path, fake_state, 28.613939, 77.209021)
        assert code_mid == 409
        assert body_mid["error"].count("cannot relocate simulation while fleet mission is active") == 1

        offer = build_far_fence_relocate_offer(fake_state, {"geofence_center_lat": 28.6, "geofence_center_lon": 77.2})
        assert offer is not None and offer["relocate_allowed"] is False
    finally:
        server.server_close()


def test_6000km_route_preview_returns_under_50ms() -> None:
    """A >6,000 km route preview must short-circuit before build_route_plan in under 50 ms."""
    import time as _time

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        far_wps = [{"lat": 22.3973186, "lon": 73.5478080}]
        # Warm import/GeoRef once, then measure timed call cleanly
        snap = fake.get_state()
        t0 = _time.perf_counter()
        res_direct = compute_route_preview_from_state(snap, [(22.3973186, 73.5478080)])
        dt_direct_ms = (_time.perf_counter() - t0) * 1000.0
        assert dt_direct_ms < 50.0, f"compute_route_preview_from_state took {dt_direct_ms:.2f} ms"
        assert res_direct["geofence_ok"] is False
        assert res_direct["path_latlon"] == []
        assert res_direct["path_enu"] == []
        assert res_direct["eta_s"] is None
        assert res_direct["can_relocate"] is True
        assert res_direct["relocate_offer"]["distance_km"] > 5000.0

        t1 = _time.perf_counter()
        code, body = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": far_wps}))
        dt_http_ms = (_time.perf_counter() - t1) * 1000.0
        assert code == 200
        assert dt_http_ms < 50.0, f"HTTP /api/route/preview took {dt_http_ms:.2f} ms"
        data = json.loads(body)
        assert data["geofence_ok"] is False
        assert data["path_latlon"] == []
        assert data["can_relocate"] is True
    finally:
        server.server_close()


def test_http_nofly_detour_and_rejections() -> None:
    """Verify /api/nofly validation, route detour preview around inflated zone, goal-inside, and no-path."""
    ref = WorldGeoReference(47.397971, 8.546164, 47.45)

    def _ll(ex: float, ey: float) -> dict[str, float]:
        la, lo, _ = ref.world_enu_to_latlon(ex, ey, 0.0)
        return {"lat": la, "lon": lo}

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        # < 3 vertices -> 400
        code_bad, _ = _dispatch(handler_cls, _post_bytes("/api/nofly", {"zones": [{"waypoints": [_ll(10, 0), _ll(15, 0)]}]}))
        assert code_bad == 400

        # Asymmetric obstacle blocking (0,0)->(30,0)
        box = [_ll(12.0, -12.0), _ll(20.0, -12.0), _ll(20.0, 4.0), _ll(12.0, 4.0)]
        code_nf, body_nf = _dispatch(handler_cls, _post_bytes("/api/nofly", {"zones": [{"id": "nfz-1", "label": "Box", "waypoints": box}]}))
        assert code_nf == 200 and json.loads(body_nf)["count"] == 1

        # Preview detouring around Box
        code_p, body_p = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": [_ll(30.0, 0.0)]}))
        assert code_p == 200
        prev = json.loads(body_p)
        assert prev["geofence_ok"] is True and prev["detoured"] is True
        assert len(prev["waypoints_enu"]) >= 2
        assert prev["nofly_min_clearance_m"] >= 3.1

        # Goal inside zone -> clean rejection + 409 on /api/route
        code_in_p, body_in_p = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": [_ll(16.0, -2.0)]}))
        assert code_in_p == 200
        in_d = json.loads(body_in_p)
        assert in_d["geofence_ok"] is False and "inside virtual no-fly zone" in in_d["geofence_reason"]
        code_in_r, _ = _dispatch(handler_cls, _post_bytes("/api/route", {"waypoints": [_ll(16.0, -2.0)]}))
        assert code_in_r == 409

        # Wall spanning beyond geofence radius -> "no path exists" + 409
        fake.geofence_radius_m = 40.0
        wall = [_ll(12.0, -45.0), _ll(18.0, -45.0), _ll(18.0, 45.0), _ll(12.0, 45.0)]
        _dispatch(handler_cls, _post_bytes("/api/nofly", {"zones": [{"id": "wall", "waypoints": wall}]}))
        code_blk_p, body_blk_p = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": [_ll(30.0, 0.0)]}))
        assert code_blk_p == 200
        blk = json.loads(body_blk_p)
        assert blk["geofence_ok"] is False and "no path exists" in blk["geofence_reason"]
        code_blk_r, _ = _dispatch(handler_cls, _post_bytes("/api/route", {"waypoints": [_ll(30.0, 0.0)]}))
        assert code_blk_r == 409
    finally:
        server.server_close()


def test_map_ui_state_retains_last_known_latlon_on_stale_and_clears_on_relocate() -> None:
    """Killed/stale drones remain marked stale with last-known coordinates until world origin relocates."""
    ref_zrh = WorldGeoReference(47.397971, 8.546164, 47.45)
    store = MapUIState(2)
    store.update_mission_status({
        "state": "IDLE",
        "world_geo_origin": {"lat0_deg": ref_zrh.lat0_deg, "lon0_deg": ref_zrh.lon0_deg, "alt0_m": ref_zrh.alt0_m},
    })
    store.update_drone_state(1, {"x": 2.0, "y": -1.0, "z": 2.5, "alive": True, "comms_healthy": True, "timestamp": 100.0})
    store.update_drone_state(2, {"x": -2.0, "y": 1.0, "z": 2.5, "alive": True, "comms_healthy": True, "timestamp": 100.0})
    snap_ok = store.snapshot()
    assert snap_ok["drones"]["1"]["stale"] is False
    assert snap_ok["drones"]["1"]["state"]["timestamp"] == 100.0
    assert snap_ok["drones"]["2"]["stale"] is False

    # Drone 2 dies: telemetry becomes NaN -> None, alive=False, LOST
    store.update_drone_state(2, {"x": None, "y": None, "z": None, "alive": False, "comms_healthy": False, "timestamp": 103.0})
    store.update_health({"states": {"1": "HEALTHY", "2": "LOST"}})
    snap_kill = store.snapshot()
    assert snap_kill["drones"]["1"]["stale"] is False
    d2 = snap_kill["drones"]["2"]
    assert d2["stale"] is True
    assert d2["position_is_last_known"] is True
    assert d2["latlon"][0] == pytest.approx(ref_zrh.world_enu_to_latlon(-2.0, 1.0, 2.5)[0], abs=1e-7)
    assert d2["last_valid_age_s"] is not None

    # Origin change resets cached local positions
    ref_ind = WorldGeoReference(22.307971, 73.206164, -11.3)
    store.update_mission_status({
        "state": "IDLE",
        "world_geo_origin": {"lat0_deg": ref_ind.lat0_deg, "lon0_deg": ref_ind.lon0_deg, "alt0_m": ref_ind.alt0_m},
    })
    assert store.last_valid_xyz == {}


def test_map_ui_html_marker_deoverlap_stale_and_fit_controls() -> None:
    """Served HTML declares isLead before droneList use and includes distinct colors, de-overlap, stale, and Fit All."""
    server = make_map_http_server("0.0.0.0", 0, _FakeBackend())
    handler_cls = server.RequestHandlerClass
    try:
        code, body_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code == 200
        html = body_html.decode("utf-8")
        for token in (
            "fitAllDronesBtn",
            "Fit All Drones",
            "fitAllDrones()",
            "DRONE_COLORS",
            "computeDeoverlappedPoints",
            "droneLeaderLines",
            "droneTrueDots",
            "relayoutDroneMarkers",
            "STALE / NOT REPORTING",
            "drone-pin",
            "drone-stale-tag",
        ):
            assert token in html
        # Regression check: const isLead must precede if (map && d.latlon) in updateUI loop
        idx_loop = html.index("for (const did of Object.keys(drones)")
        idx_islead = html.index("const isLead =", idx_loop)
        idx_mapblock = html.index("if (map && d.latlon)", idx_loop)
        assert idx_islead < idx_mapblock
    finally:
        server.server_close()


def test_http_arrival_action_and_html_controls() -> None:
    """Verify POST /api/arrival_action validates choices and UI renders add waypoint / return home / finish."""
    assert validate_arrival_action_payload({"action": "add_waypoint"}) == "add_waypoint"
    assert validate_arrival_action_payload({"action": "RETURN_HOME"}) == "return_home"
    assert validate_arrival_action_payload({"action": "finish"}) == "finish"
    for bad in ({}, {"action": ""}, {"action": "land_now"}):
        with pytest.raises(ValueError):
            validate_arrival_action_payload(bad)

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        code_get, body_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_get == 200
        html = body_html.decode("utf-8")
        for tok in (
            "/api/arrival_action",
            "sendArrivalAction",
            "Add Waypoint",
            "Return Home",
            "Finish",
            "arrivalPromptFloat",
            "arrivalMissionBanner",
        ):
            assert tok in html

        code_bad, _ = _dispatch(handler_cls, _post_bytes("/api/arrival_action", {"action": "invalid"}))
        assert code_bad == 400

        for act in ("add_waypoint", "return_home", "finish"):
            c_ok, b_ok = _dispatch(handler_cls, _post_bytes("/api/arrival_action", {"action": act}))
            assert c_ok == 200
            assert json.loads(b_ok)["action"] == act
        assert fake.arrival_actions == ["add_waypoint", "return_home", "finish"]

        fake.fail_return_home = True
        c_conf, _ = _dispatch(handler_cls, _post_bytes("/api/arrival_action", {"action": "return_home"}))
        assert c_conf == 409
    finally:
        server.server_close()


def test_http_virtual_hits_params_routes_and_html() -> None:
    """Verify hit threshold validation, /api/demo_hit, /api/clear_hits, MapUIState crashed propagation, and HTML elements."""
    assert validate_demo_hit_payload({}, n_drones=5) == (2, "building", "Building #1")
    assert validate_demo_hit_payload({"drone_id": 4, "target_type": "nofly", "target_label": "Z1"}, n_drones=5) == (4, "nofly", "Z1")
    for bad in ({"drone_id": True}, {"drone_id": 9}, {"target_type": "tree"}):
        with pytest.raises(ValueError):
            validate_demo_hit_payload(bad, n_drones=5)

    p_ok = validate_params_payload({"hit_drone_radius_m": 0.45, "hit_collision_distance_m": 0.85})
    assert p_ok["hit_drone_radius_m"] == 0.45
    assert p_ok["hit_collision_distance_m"] == 0.85
    for bad_p in (
        {"hit_drone_radius_m": 0.0},
        {"hit_collision_distance_m": -1.0},
        {"hit_drone_radius_m": True},
        {"hit_collision_distance_m": float("nan")},
    ):
        with pytest.raises(ValueError):
            validate_params_payload(bad_p)

    # Check MapUIState propagates virtual_hits.crashed_drones into drone entry
    st = MapUIState(n_drones=3)
    st.update_drone_state(1, {"x": 0.0, "y": 0.0, "z": 2.5, "alive": True, "comms_healthy": True})
    st.update_drone_state(2, {"x": 2.0, "y": 0.0, "z": 2.5, "alive": True, "comms_healthy": True})
    st.update_mission_status({
        "virtual_hits": {
            "total_hits": 1,
            "crashed_drones": {
                "2": {"drone_id": 2, "crashed": True, "message": "D2 HIT building (Demo Building)"}
            },
        }
    })
    snap = st.snapshot()
    assert snap["drones"]["1"]["crashed"] is False
    assert snap["drones"]["2"]["crashed"] is True
    assert snap["drones"]["2"]["crashed_info"]["message"] == "D2 HIT building (Demo Building)"

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        code_get, body_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert code_get == 200
        html = body_html.decode("utf-8")
        for tok in (
            "hitDroneRadiusInput",
            "hitCollisionDistInput",
            'value="0.35"',
            'value="0.70"',
            "Demo Hit",
            "Reset Hits",
            "hitFlashOverlay",
            "hitBurstAnim",
            "hitLogList",
            "drone-pin.crashed",
            "CRASHED",
            "nothing physical happens in Gazebo",
            "/api/demo_hit",
            "/api/clear_hits",
        ):
            assert tok in html

        code_bad, _ = _dispatch(handler_cls, _post_bytes("/api/demo_hit", {"drone_id": 99}))
        assert code_bad == 400
        code_bad_p, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"hit_drone_radius_m": 0.0}))
        assert code_bad_p == 400

        c_demo, b_demo = _dispatch(handler_cls, _post_bytes("/api/demo_hit", {"drone_id": 2, "target_type": "building"}))
        assert c_demo == 200
        assert json.loads(b_demo)["drone_id"] == 2
        c_clr, _ = _dispatch(handler_cls, _post_bytes("/api/clear_hits", {}))
        assert c_clr == 200
        assert fake.demo_hits == [(2, "building", "Building #1")]
        assert fake.hits_cleared == 1
    finally:
        server.server_close()


def test_http_osm_buildings_routes_preview_and_html() -> None:
    """Verify POST /api/buildings/load & clear, params allow_building_fly_over, route replanning, and HTML attribution."""
    assert validate_load_buildings_payload({}) == (180.0, False)
    assert validate_load_buildings_payload({"radius_m": 120, "force_refresh": True}) == (120.0, True)
    for bad in ({"radius_m": 5.0}, {"radius_m": True}, {"force_refresh": "yes"}):
        with pytest.raises(ValueError):
            validate_load_buildings_payload(bad)

    p_fly = validate_params_payload({"allow_building_fly_over": True, "altitude_m": 6.0})
    assert p_fly["allow_building_fly_over"] is True
    assert p_fly["altitude_m"] == 6.0
    with pytest.raises(ValueError):
        validate_params_payload({"allow_building_fly_over": "true"})

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        c_html, b_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert c_html == 200
        html = b_html.decode("utf-8")
        for tok in (
            "Building Obstacles",
            "OpenStreetMap contributors (ODbL)",
            "Unknown Heights (Block)",
            "buildingFlyOverChk",
            "loadBuildingsBtn",
            "activeBuildingLayers",
            "/api/buildings/load",
            "/api/buildings/clear",
        ):
            assert tok in html

        c_load, b_load = _dispatch(handler_cls, _post_bytes("/api/buildings/load", {}))
        assert c_load == 200
        loaded = json.loads(b_load)
        assert loaded["count"] == 8
        assert loaded["unknown_height_count"] == 3

        ref = WorldGeoReference(47.397971, 8.546164, 47.45)
        la_det, lo_det, _ = ref.world_enu_to_latlon(34.0, 0.0, 0.0)
        c_prev, b_prev = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": [{"lat": la_det, "lon": lo_det}]}))
        assert c_prev == 200
        prev = json.loads(b_prev)
        assert prev["nofly_ok"] is True
        assert prev["detoured"] is True
        assert len(prev["path_enu"]) >= 3

        la_in, lo_in, _ = ref.world_enu_to_latlon(19.0, 0.0, 0.0)
        c_rej, b_rej = _dispatch(handler_cls, _post_bytes("/api/route/preview", {"waypoints": [{"lat": la_in, "lon": lo_in}]}))
        assert c_rej == 200
        rej = json.loads(b_rej)
        assert rej["nofly_ok"] is False
        assert "Irchel Lab Annex" in rej["geofence_reason"]

        c_clr, _ = _dispatch(handler_cls, _post_bytes("/api/buildings/clear", {}))
        assert c_clr == 200
    finally:
        server.server_close()


def test_http_corridor_action_params_and_html() -> None:
    """Verify POST /api/corridor_action, corridor param validation, and corridor UI elements."""
    assert validate_corridor_action_payload({"action": "cancel"}) == "cancel"
    assert validate_corridor_action_payload({"action": "OVERRIDE_CONTINUE"}) == "override_continue"
    with pytest.raises(ValueError):
        validate_corridor_action_payload({"action": "fly_blind"})

    cp = validate_params_payload({
        "corridor_aware": True,
        "corridor_min_single_file_m": 2.5,
        "corridor_squeeze_speed_scale": 0.45,
        "formation_preset": "column",
    })
    assert cp["corridor_min_single_file_m"] == 2.5
    with pytest.raises(ValueError):
        validate_params_payload({"corridor_min_single_file_m": 0.2})
    with pytest.raises(ValueError):
        validate_params_payload({"corridor_squeeze_speed_scale": 1.5})

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        c_html, b_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert c_html == 200
        html = b_html.decode("utf-8")
        for tok in (
            "corridorPromptFloat",
            "corridorModeLabel",
            "corridorWidthLabel",
            "corridorMetricsLabel",
            "/api/corridor_action",
            "sendCorridorAction",
        ):
            assert tok in html

        c_bad, _ = _dispatch(handler_cls, _post_bytes("/api/corridor_action", {"action": "bad"}))
        assert c_bad == 400
        c_ok, b_ok = _dispatch(handler_cls, _post_bytes("/api/corridor_action", {"action": "cancel"}))
        assert c_ok == 200
        assert json.loads(b_ok)["action"] == "cancel"
        assert fake.corridor_actions == ["cancel"]
    finally:
        server.server_close()


def test_http_spacing_control_validation_corridor_note_and_js_init() -> None:
    """Verify spacing_m >= 1.5 validation, spacing HTML controls, squeeze badge, and updateUI leadId ordering."""
    assert validate_params_payload({"spacing_m": 1.5})["spacing_m"] == pytest.approx(1.5)
    assert validate_params_payload({"spacing_m": 3.2})["spacing_m"] == pytest.approx(3.2)
    with pytest.raises(ValueError, match="1.5"):
        validate_params_payload({"spacing_m": 1.49})
    with pytest.raises(ValueError, match="numeric"):
        validate_params_payload({"spacing_m": True})

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        c_html, b_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert c_html == 200
        html = b_html.decode("utf-8")
        for tok in (
            'id="spacingSlider"',
            'id="spacingInput"',
            'id="applySpacingBtn"',
            'id="spacingStatusNote"',
            'id="spacingWarnBanner"',
            "squeezed to ",
            "onSpacingSliderInput",
            "applySpacingInput",
        ):
            assert tok in html
        # Regression check: const leadId in updateUI must appear before corrFloat uses !leadId
        idx_decl = html.find("const leadId = m.lead_drone_id")
        idx_use = html.find("!leadId && !relocateControlsLocked")
        assert 0 < idx_decl < idx_use

        c_bad, b_bad = _dispatch(handler_cls, _post_bytes("/api/params", {"spacing_m": 1.2}))
        assert c_bad == 400
        assert "1.5" in json.loads(b_bad)["error"]

        c_good, b_good = _dispatch(handler_cls, _post_bytes("/api/params", {"spacing_m": 2.7}))
        assert c_good == 200
        assert json.loads(b_good)["ok"] is True
        assert fake.params[-1]["spacing_m"] == pytest.approx(2.7)
    finally:
        server.server_close()


def test_http_speed_slider_validation_preview_and_html_labels() -> None:
    """Verify speed slider HTML controls, 0.0 m/s pause allowance, hard-cap fields, and measured safe max labels."""
    assert validate_params_payload({"target_speed_mps": 0.0})["target_speed_mps"] == 0.0
    assert validate_params_payload({"target_speed_mps": 2.5})["target_speed_mps"] == pytest.approx(2.5)
    for bad in ({"target_speed_mps": -0.1}, {"target_speed_mps": True}, {"leader_max_speed_mps": -1.0}):
        with pytest.raises(ValueError):
            validate_params_payload(bad)

    fake = _FakeBackend()
    server = make_map_http_server("0.0.0.0", 0, fake)
    handler_cls = server.RequestHandlerClass
    try:
        c_html, b_html = _dispatch(handler_cls, b"GET / HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        assert c_html == 200
        html = b_html.decode("utf-8")
        for tok in (
            'id="speedSlider"',
            'id="speedInput"',
            'id="applySpeedBtn"',
            'id="targetSpeedLabel"',
            'id="centerSpd"',
            'id="safeMaxSpeedLabel"',
            'id="safeMaxConditionsLabel"',
            'id="speedWarnBanner"',
            "startBtnTeleopDir",
            "commitSpeedValue",
        ):
            assert tok in html

        c_ok0, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"target_speed_mps": 0.0}))
        assert c_ok0 == 200
        assert fake.params[-1]["target_speed_mps"] == 0.0

        c_bad, _ = _dispatch(handler_cls, _post_bytes("/api/params", {"target_speed_mps": -0.5}))
        assert c_bad == 400

        snap0 = MapUIState(5).snapshot()
        assert snap0["mission"]["recommended_safe_max_speed_mps"] == 1.5
        assert "2026-12-19" in snap0["mission"]["recommended_safe_max_speed_label"]
        assert "N=5" in snap0["mission"]["recommended_safe_max_speed_label"]

        snap = fake.get_state()
        snap["mission"]["target_speed_mps"] = 0.0
        ref = WorldGeoReference(47.397971, 8.546164, 47.45)
        la, lo, _ = ref.world_enu_to_latlon(20.0, 0.0, 0.0)
        prev0 = compute_route_preview_from_state(snap, [(la, lo)])
        assert prev0["ok"] is True and prev0["eta_s"] == 0.0
    finally:
        server.server_close()
