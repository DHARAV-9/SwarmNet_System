#!/usr/bin/env python3
"""In-container verification driver for Step 4 (virtual-only no-fly polygons, detours, and rejections)."""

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
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_master.geo import WorldGeoReference
from swarmnet_master.nofly_planner import VIRTUAL_NOFLY_NOTE, point_to_polygon_signed_distance_m


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 6.0) -> tuple[int, dict]:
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


class Ext4NoflyDriver(Node):
    """Monitor mission status, safety violations, pairwise separation, and polygon clearance."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("ext4_nofly_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.min_sep_violations = 0
        self.total_safety_violations = 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        d = json.loads(msg.data)
        cum = d.get("cumulative") or {}
        by_kind = cum.get("by_kind") or {}
        self.min_sep_violations = int(by_kind.get("MIN_SEPARATION") or 0)
        self.total_safety_violations = int(cum.get("total_violations") or 0)

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.targets = {int(t.drone_id): (float(t.x), float(t.y), float(t.z)) for t in msg.targets}

    def _on_drone(self, did: int, msg: DroneState) -> None:
        if msg.alive and msg.comms_healthy:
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

    def min_pairwise_separation_m(self) -> float | None:
        pts = [self.positions[d] for d in sorted(self.positions)]
        if len(pts) < 2:
            return None
        best = float("inf")
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                best = min(best, math.dist(pts[i], pts[j]))
        return best

    def clearance_metrics_m(self, poly_xy: list[tuple[float, float]]) -> tuple[float | None, float | None]:
        if len(self.positions) < self.n_drones:
            return None, None
        xs = [self.positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.positions[d][1] for d in range(1, self.n_drones + 1)]
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        cen_d = point_to_polygon_signed_distance_m((cx, cy), poly_xy)
        min_drone_d = min(
            point_to_polygon_signed_distance_m((self.positions[d][0], self.positions[d][1]), poly_xy)
            for d in range(1, self.n_drones + 1)
        )
        return cen_d, min_drone_d

    def arrival_errors(self, goal_xy: tuple[float, float]) -> dict[str, float]:
        xs = [self.positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.positions[d][1] for d in range(1, self.n_drones + 1)]
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        centroid_err = math.hypot(cx - goal_xy[0], cy - goal_xy[1])
        per_drone = [
            math.dist(self.positions[d], self.targets[d])
            for d in range(1, self.n_drones + 1)
            if d in self.positions and d in self.targets
        ]
        return {
            "centroid_error_m": round(centroid_err, 4),
            "per_drone_max_error_m": round(max(per_drone), 4) if per_drone else float("nan"),
        }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Ext4NoflyDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict) and len(node.positions) == args.n_drones,
            timeout_s=25.0,
            desc="world_geo_origin and healthy fleet",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        def _wp(ex: float, ey: float) -> dict[str, float]:
            lat, lon, _ = ref.world_enu_to_latlon(ex, ey, 0.0)
            return {"lat": lat, "lon": lon}

        # 1) Ground-plane > +-250 m polygon rejection & drone-overlap polygon rejection
        oob_poly = [_wp(255.0, -5.0), _wp(265.0, -5.0), _wp(260.0, 5.0)]
        c_oob, d_oob = _http_json(f"{args.ui_url}/api/nofly", {"zones": [{"id": "oob", "waypoints": oob_poly}]})
        assert c_oob == 409 and "ground plane" in d_oob.get("error", ""), d_oob

        drone_poly = [_wp(-4.0, -4.0), _wp(4.0, -4.0), _wp(4.0, 4.0), _wp(-4.0, 4.0)]
        c_ov, d_ov = _http_json(f"{args.ui_url}/api/nofly", {"zones": [{"id": "ov", "waypoints": drone_poly}]})
        assert c_ov == 409 and ("inside virtual no-fly" in d_ov.get("error", "") or "safety margin" in d_ov.get("error", "")), d_ov

        # 2) "no path exists" inside geofence rejection
        c_sh, d_sh = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 35.0})
        assert c_sh == 200, d_sh
        wall_poly = [_wp(10.0, -40.0), _wp(16.0, -40.0), _wp(16.0, 40.0), _wp(10.0, 40.0)]
        c_w, d_w = _http_json(f"{args.ui_url}/api/nofly", {"zones": [{"id": "wall", "label": "FenceWall", "waypoints": wall_poly}]})
        assert c_w == 200, d_w
        c_np_p, d_np_p = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": [_wp(25.0, 0.0)]})
        assert c_np_p == 200 and d_np_p["geofence_ok"] is False and "no path exists" in d_np_p["geofence_reason"], d_np_p
        c_np_s, d_np_s = _http_json(f"{args.ui_url}/api/route", {"waypoints": [_wp(25.0, 0.0)]})
        assert c_np_s == 409 and "no path exists" in d_np_s.get("error", ""), d_np_s
        _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 150.0})

        # 3) Active virtual box polygon between (0, 0) and (32, 0) + "goal inside a zone" rejections
        box_enu = [(10.0, -8.0), (20.0, -8.0), (20.0, 5.0), (10.0, 5.0)]
        box_wps = [_wp(x, y) for x, y in box_enu]
        c_nf, d_nf = _http_json(
            f"{args.ui_url}/api/nofly",
            {"zones": [{"id": "nfz-central", "label": "CentralZone", "waypoints": box_wps}]},
        )
        assert c_nf == 200, d_nf
        st_nf = node.wait_until(lambda s: int(s.get("nofly_count") or 0) == 1, timeout_s=10.0, desc="nofly_count == 1")
        assert st_nf["nofly_note"] == VIRTUAL_NOFLY_NOTE
        assert float(st_nf["nofly_inflation_radius_m"]) >= 3.2

        # Goal inside zone via /api/goal -> REJECTED_GEOFENCE
        _http_json(f"{args.ui_url}/api/goal", _wp(15.0, -1.0))
        st_in = node.wait_until(
            lambda s: str(s.get("state") or "") == "REJECTED_GEOFENCE" and "inside virtual no-fly" in str(s.get("reason") or ""),
            timeout_s=10.0,
            desc="REJECTED_GEOFENCE goal inside zone",
        )
        # Goal inside zone via /api/route/preview & /api/route
        c_gi_p, d_gi_p = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": [_wp(15.0, -1.0)]})
        assert c_gi_p == 200 and d_gi_p["geofence_ok"] is False and "inside virtual no-fly" in d_gi_p["geofence_reason"], d_gi_p
        c_gi_s, _ = _http_json(f"{args.ui_url}/api/route", {"waypoints": [_wp(15.0, -1.0)]})
        assert c_gi_s == 409

        # 4) Route preview around CentralZone (detour (0,0) -> (32,0) -> (0,0)) & N=5 live flight!
        route_wps = [_wp(32.0, 0.0), _wp(0.0, 0.0)]
        c_prev, prev = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": route_wps})
        assert c_prev == 200 and prev["geofence_ok"] is True and prev["detoured"] is True, prev
        assert float(prev["nofly_min_clearance_m"]) >= 3.1, prev

        t_flight0 = time.monotonic()
        c_go, d_go = _http_json(f"{args.ui_url}/api/route", {"waypoints": route_wps})
        assert c_go == 200 and d_go.get("ok") is True, d_go
        node.wait_until(lambda s: s.get("state") == "MOVING", timeout_s=15.0, desc="nofly detour MOVING")

        # Verify mid-mission no-fly modification is rejected with 409
        c_mid_nf, d_mid_nf = _http_json(f"{args.ui_url}/api/nofly", {"zones": []})
        assert c_mid_nf == 409 and "active mission" in d_mid_nf.get("error", ""), d_mid_nf

        min_sep = float("inf")
        min_drone_clear = float("inf")
        min_centroid_clear = float("inf")
        dl = time.monotonic() + 180.0
        while time.monotonic() < dl:
            node.spin_for(0.1)
            sep = node.min_pairwise_separation_m()
            if sep is not None:
                min_sep = min(min_sep, sep)
            cen_d, drone_d = node.clearance_metrics_m(box_enu)
            if cen_d is not None and drone_d is not None:
                min_centroid_clear = min(min_centroid_clear, cen_d)
                min_drone_clear = min(min_drone_clear, drone_d)
            if (node.mission_status or {}).get("state") == "ARRIVED":
                break
        else:
            raise TimeoutError(f"Timed out waiting for detour route ARRIVED; status={node.mission_status}")

        flight_s = round(time.monotonic() - t_flight0, 2)
        arr_err = node.arrival_errors((0.0, 0.0))

        # 5) Clear no-fly zones cleanly once idle again
        c_clr, d_clr = _http_json(f"{args.ui_url}/api/nofly", {"zones": []})
        assert c_clr == 200 and d_clr.get("ok") is True, d_clr

        assert min_sep >= 1.2, f"Min sep < 1.2 m: {min_sep}"
        assert node.min_sep_violations == 0, f"MIN_SEPARATION violations={node.min_sep_violations}"
        assert min_drone_clear > 0.5, f"Drone entered or skimmed too close to virtual no-fly zone: {min_drone_clear}"

        out = {
            "virtual_note": VIRTUAL_NOFLY_NOTE,
            "rejections": {
                "oob_250m": {"http_status": c_oob, "error": d_oob.get("error")},
                "overlap_drone": {"http_status": c_ov, "error": d_ov.get("error")},
                "no_path_in_geofence": {"http_status": c_np_s, "reason": d_np_p["geofence_reason"]},
                "goal_inside_zone": {"goal_reason": st_in.get("reason"), "route_preview_reason": d_gi_p["geofence_reason"]},
                "mid_mission_edit": {"http_status": c_mid_nf, "error": d_mid_nf.get("error")},
            },
            "active_nofly_inflation_radius_m": st_nf["nofly_inflation_radius_m"],
            "detour_preview": {
                "detoured": prev["detoured"],
                "planned_waypoints_enu": prev["waypoints_enu"],
                "total_distance_m": prev["total_distance_m"],
                "eta_s": prev["eta_s"],
                "planned_min_clearance_m": prev["nofly_min_clearance_m"],
            },
            "detour_flight": {
                "actual_flight_s": flight_s,
                "min_separation_m": round(min_sep, 4),
                "min_drone_to_zone_clearance_m": round(min_drone_clear, 4),
                "min_centroid_to_zone_clearance_m": round(min_centroid_clear, 4),
                "arrival_error": arr_err,
                "min_sep_violations": node.min_sep_violations,
                "total_safety_violations": node.total_safety_violations,
            },
        }
        out_p = Path(args.output)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(out, indent=2), encoding="utf-8")
        print("EXT4_NOFLY_DRIVER_OK", json.dumps(out), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
