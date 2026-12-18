#!/usr/bin/env python3
"""In-container driver verifying Step 3 OSM building obstacles, ODbL attribution, height blocking, and route detour/rejection."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DroneState

from swarmnet_master.geo import WorldGeoReference


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 12.0) -> tuple[int, dict]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/json"} if data is not None else {},
        method="POST" if data is not None else "GET",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return int(resp.status), json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return int(err.code), json.loads(err.read().decode("utf-8"))


class F3BuildingsDriver(Node):
    """Drive OSM building loading, route rejection, replanned detour flight, and fly-over toggle on N=5."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("f3_osm_buildings_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.healthy: dict[int, bool] = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

    def _on_drone(self, did: int, msg: DroneState) -> None:
        ok = bool(msg.alive and msg.comms_healthy)
        self.healthy[did] = ok
        if ok:
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if all(map(math.isfinite, pos)):
                self.positions[did] = pos

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(15):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and predicate(self.mission_status):
                return self.mission_status
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")

    def centroid_error(self, target_xy: tuple[float, float]) -> float:
        xs = [self.positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.positions[d][1] for d in range(1, self.n_drones + 1)]
        return math.hypot(sum(xs) / len(xs) - target_xy[0], sum(ys) / len(ys) - target_xy[1])


def _wait_ui_state(ui_url: str, predicate, timeout_s: float, desc: str, node: F3BuildingsDriver) -> dict:
    deadline = time.monotonic() + timeout_s
    last: dict = {}
    while time.monotonic() < deadline:
        node.spin_for(0.2)
        code, st = _http_json(f"{ui_url}/api/state")
        if code == 200:
            last = st
            if predicate(st):
                return st
    raise TimeoutError(f"Timed out waiting for UI state ({desc}); last={last.get('mission', {}).get('buildings')}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    parser.add_argument("--min-window-s", type=float, default=65.0)
    args = parser.parse_args()

    rclpy.init()
    node = F3BuildingsDriver(args.n_drones)
    t_start = time.monotonic()
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict)
            and len(node.positions) == args.n_drones
            and all(node.healthy.get(d, False) for d in range(1, args.n_drones + 1)),
            timeout_s=30.0,
            desc="ready fleet & world_geo_origin",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        # 1. Load OSM buildings (checks Overpass with timeout -> fixture fallback, ODbL attribution, default fly-over OFF)
        c_load, r_load = _http_json(f"{args.ui_url}/api/buildings/load", {"radius_m": 180.0, "force_refresh": False}, timeout_s=15.0)
        assert c_load == 200 and r_load.get("ok"), f"load_buildings failed: {c_load} {r_load}"
        assert "OpenStreetMap contributors (ODbL)" in str(r_load.get("attribution", ""))
        assert int(r_load.get("count") or 0) == 8
        assert int(r_load.get("unknown_height_count") or 0) == 3

        st_loaded = _wait_ui_state(
            args.ui_url,
            lambda st: bool(((st.get("mission") or {}).get("buildings") or {}).get("enabled")),
            timeout_s=10.0,
            desc="buildings enabled in /api/state",
            node=node,
        )
        b_off = st_loaded["mission"]["buildings"]
        assert b_off["allow_fly_over"] is False
        assert b_off["unknown_height_count"] == 3
        assert b_off["fly_under_count"] == 1
        assert b_off["fly_over_count"] == 0
        assert b_off["active_blocking_count"] == 7

        # 2. Verify route ending inside a building ('Irchel Lab Annex' [14,24]x[-4,4]) is rejected
        la_in, lo_in, _ = ref.world_enu_to_latlon(19.0, 0.0, 0.0)
        c_in_prev, r_in_prev = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": [{"lat": la_in, "lon": lo_in}]})
        assert c_in_prev == 200 and r_in_prev["nofly_ok"] is False
        assert "Irchel Lab Annex" in str(r_in_prev["geofence_reason"])
        c_in_go, r_in_go = _http_json(f"{args.ui_url}/api/route", {"waypoints": [{"lat": la_in, "lon": lo_in}]})
        assert c_in_go >= 400 and "Irchel Lab Annex" in str(r_in_go.get("error", ""))

        # 3. Verify straight-through goal (34, 0) replans around Irchel Lab Annex & flies cleanly on N=5
        la_det, lo_det, _ = ref.world_enu_to_latlon(34.0, 0.0, 0.0)
        c_det_prev, r_det_prev = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": [{"lat": la_det, "lon": lo_det}]})
        assert c_det_prev == 200 and r_det_prev["ok"] is True and r_det_prev["detoured"] is True
        assert len(r_det_prev["path_enu"]) >= 3

        c_go, r_go = _http_json(f"{args.ui_url}/api/route", {"waypoints": [{"lat": la_det, "lon": lo_det}]})
        assert c_go == 200 and r_go.get("ok"), f"Replanned route failed: {c_go} {r_go}"

        arrived = node.wait_until(
            lambda s: s.get("state") == "ARRIVED" and bool(s.get("arrival_prompt_pending")),
            timeout_s=75.0,
            desc="ARRIVED at (34, 0) after building detour",
        )
        node.spin_for(1.5)
        arrival_err = node.centroid_error((34.0, 0.0))
        assert arrival_err <= 0.5, f"Detour arrival centroid err too large: {arrival_err}"
        assert len(arrived.get("route_path_latlon") or []) >= 3

        c_fin, r_fin = _http_json(f"{args.ui_url}/api/arrival_action", {"action": "finish"})
        assert c_fin == 200 and r_fin.get("ok")
        node.wait_until(lambda s: s.get("state") == "IDLE", timeout_s=10.0, desc="IDLE after finish")

        # 4. Toggle fly-over ON at altitude 5.5m -> verify known low canopy (4.0m) flips OVER while 3 unknown heights STILL block
        c_fly, r_fly = _http_json(f"{args.ui_url}/api/params", {"allow_building_fly_over": True, "altitude_m": 5.5})
        assert c_fly == 200 and r_fly.get("ok"), f"Toggle fly-over ON failed: {c_fly} {r_fly}"
        st_fly = _wait_ui_state(
            args.ui_url,
            lambda st: bool(((st.get("mission") or {}).get("buildings") or {}).get("allow_fly_over"))
            and int(((st.get("mission") or {}).get("buildings") or {}).get("fly_over_count") or 0) == 1,
            timeout_s=10.0,
            desc="fly-over ON reflected in buildings summary",
            node=node,
        )
        b_on = st_fly["mission"]["buildings"]
        assert b_on["unknown_height_count"] == 3
        assert b_on["active_blocking_count"] == 6
        node.spin_for(2.0)

        # Restore fly-over OFF and altitude 2.5m cleanly
        c_res, r_res = _http_json(f"{args.ui_url}/api/params", {"allow_building_fly_over": False, "altitude_m": 2.5})
        assert c_res == 200 and r_res.get("ok")
        node.spin_for(3.0)

        # Wait to guarantee >= min_window_s elapsed for reliable RTF measurement
        rem = float(args.min_window_s) - (time.monotonic() - t_start)
        if rem > 0.0:
            node.spin_for(rem)

        cum = (node.safety_status or {}).get("cumulative") or {}
        by_kind = cum.get("by_kind") or {}
        vh_tot = int(((node.mission_status or {}).get("virtual_hits") or {}).get("total_hits") or 0)
        summary = {
            "load_response": r_load,
            "policy_default_off": {
                "source": b_off["source"],
                "fallback_reason": b_off["fallback_reason"],
                "attribution": b_off["attribution"],
                "total_buildings": b_off["total_buildings"],
                "known_height_count": b_off["known_height_count"],
                "unknown_height_count": b_off["unknown_height_count"],
                "active_blocking_count": b_off["active_blocking_count"],
                "fly_over_count": b_off["fly_over_count"],
                "fly_under_count": b_off["fly_under_count"],
                "flight_mode_summary": b_off["flight_mode_summary"],
            },
            "rejected_inside_building": r_in_prev["geofence_reason"],
            "detour_preview": {
                "path_enu": r_det_prev["path_enu"],
                "total_distance_m": r_det_prev["total_distance_m"],
                "min_clearance_m": r_det_prev["nofly_min_clearance_m"],
            },
            "detour_arrival_err_m": round(arrival_err, 4),
            "policy_fly_over_on_5_5m": {
                "total_buildings": b_on["total_buildings"],
                "unknown_height_count": b_on["unknown_height_count"],
                "active_blocking_count": b_on["active_blocking_count"],
                "fly_over_count": b_on["fly_over_count"],
                "fly_under_count": b_on["fly_under_count"],
                "flight_mode_summary": b_on["flight_mode_summary"],
            },
            "virtual_hits_during_detour": vh_tot,
            "min_sep_violations": int(by_kind.get("MIN_SEPARATION") or 0),
            "total_safety_violations": int(cum.get("total_violations") or 0),
        }
        Path(args.output).write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("[f3] Driver passed:", json.dumps(summary, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
