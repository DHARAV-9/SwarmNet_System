#!/usr/bin/env python3
"""In-container driver verifying Step 3 multi-waypoint route preview, corner speed limits, and corner separation."""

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


class Ext3RouteDriver(Node):
    """Monitor mission status, safety violations, and pairwise drone separation along a cornered route."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("ext3_route_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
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
        self.safety_status = d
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
    node = Ext3RouteDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict) and len(node.positions) == args.n_drones,
            timeout_s=25.0,
            desc="world_geo_origin and healthy fleet",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        http_deadline = time.monotonic() + 15.0
        code_ui = 0
        while time.monotonic() < http_deadline:
            try:
                code_ui, ui_state = _http_json(f"{args.ui_url}/api/state")
                if code_ui == 200 and isinstance(ui_state.get("mission", {}).get("world_geo_origin"), dict):
                    break
            except Exception:
                pass
            node.spin_for(0.25)
        assert code_ui == 200

        def _wp(ex: float, ey: float) -> dict[str, float]:
            lat, lon, _ = ref.world_enu_to_latlon(ex, ey, 0.0)
            return {"lat": lat, "lon": lon}

        # 1) Reject out-of-fence & > +-250 m route via preview and start
        bad_wps = [_wp(20.0, 0.0), _wp(165.0, 0.0)]
        c_bp, d_bp = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": bad_wps})
        assert c_bp == 200 and d_bp.get("geofence_ok") is False and "waypoint 2" in d_bp.get("geofence_reason", ""), d_bp
        c_bs, d_bs = _http_json(f"{args.ui_url}/api/route", {"waypoints": bad_wps})
        assert c_bs == 409, f"Expected 409 for invalid route, got {c_bs} {d_bs}"
        print(f"[ext3] Out-of-fence route preview/start rejected: {d_bp['geofence_reason']}", flush=True)

        # 2) Valid 4-point N=5 route with 90 deg and 135 deg turns testing corner speed & separation
        route_enu = [(22.0, 0.0), (22.0, 22.0), (5.0, 5.0), (0.0, 0.0)]
        wps = [_wp(x, y) for x, y in route_enu]
        c_p, prev = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": wps})
        assert c_p == 200 and prev.get("geofence_ok") is True, prev
        assert len(prev.get("path_latlon") or []) > len(wps), prev
        print(
            f"[ext3] Preview OK: pts={len(prev['path_latlon'])} dist={prev['total_distance_m']}m "
            f"ETA={prev['eta_s']}s min_corner_v={prev['min_corner_speed_mps']}m/s",
            flush=True,
        )

        # 3) Fly the 4-point route and track speed + pairwise separation in straight & corner windows
        t0_mono = time.monotonic()
        c_s, d_s = _http_json(f"{args.ui_url}/api/route", {"waypoints": wps})
        assert c_s == 200 and d_s.get("ok") is True, d_s

        node.wait_until(
            lambda s: s.get("state") == "MOVING" and int(s.get("route_total_waypoints") or 0) == 4,
            timeout_s=15.0,
            desc="route MOVING",
        )

        min_sep_overall = float("inf")
        min_sep_corners = float("inf")
        corner_samples = 0
        corner_speeds: list[float] = []
        max_corner_speed_exceedance = 0.0

        deadline = time.monotonic() + 180.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.0)
            ms = node.mission_status or {}
            sep = node.min_pairwise_separation_m()
            if sep is not None:
                min_sep_overall = min(min_sep_overall, sep)
            c_lim = ms.get("route_corner_speed_limit_mps")
            spd = ms.get("speed_mps")
            if c_lim is not None and float(c_lim) < 1.49:
                corner_samples += 1
                if spd is not None:
                    corner_speeds.append(float(spd))
                    max_corner_speed_exceedance = max(max_corner_speed_exceedance, float(spd) - float(c_lim))
                if sep is not None:
                    min_sep_corners = min(min_sep_corners, sep)
            if ms.get("state") == "ARRIVED":
                break
        else:
            raise TimeoutError(f"Timed out waiting for route ARRIVED; last status={node.mission_status}")

        actual_flight_s = time.monotonic() - t0_mono
        node.spin_for(2.0)
        final_err = node.arrival_errors(route_enu[-1])
        report = {
            "invalid_route_rejection": {"http_code": c_bs, "reason": d_bp["geofence_reason"]},
            "preview": {
                "path_points": len(prev["path_latlon"]),
                "total_distance_m": prev["total_distance_m"],
                "eta_s": prev["eta_s"],
                "min_corner_radius_m": prev["min_corner_radius_m"],
                "min_corner_speed_mps": prev["min_corner_speed_mps"],
                "corners": prev["corners"],
            },
            "actual_flight_s": round(actual_flight_s, 2),
            "eta_diff_s": round(actual_flight_s - float(prev["eta_s"]), 2),
            "corner_samples": corner_samples,
            "corner_speed_range_mps": [round(min(corner_speeds), 3), round(max(corner_speeds), 3)] if corner_speeds else None,
            "max_corner_speed_exceedance_mps": round(max_corner_speed_exceedance, 4),
            "min_sep_overall_m": round(min_sep_overall, 4),
            "min_sep_in_corners_m": round(min_sep_corners, 4) if min_sep_corners < float("inf") else None,
            "arrival_error": final_err,
            "min_sep_violations": node.min_sep_violations,
            "total_safety_violations": node.total_safety_violations,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("EXT3_ROUTE_DRIVER_REPORT", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
