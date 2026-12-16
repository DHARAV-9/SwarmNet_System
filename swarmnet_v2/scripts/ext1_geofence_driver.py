#!/usr/bin/env python3
"""In-container driver verifying Step 1 movable geofence via Map UI HTTP & ROS2 telemetry."""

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


class Ext1Driver(Node):
    """Subscribe to /swarm/mission_status, safety, formation, and drone states during geofence test."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("ext1_geofence_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.status_history: list[dict] = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        d = json.loads(msg.data)
        self.mission_status = d
        self.status_history.append({"t": time.monotonic(), "state": d.get("state"), "reason": d.get("reason")})

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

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
    node = Ext1Driver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict) and len(node.positions) == args.n_drones,
            timeout_s=25.0,
            desc="world_geo_origin and healthy fleet",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        http_deadline = time.monotonic() + 15.0
        code_ui, ui_state = 0, {}
        while time.monotonic() < http_deadline:
            try:
                code_ui, ui_state = _http_json(f"{args.ui_url}/api/state")
                if code_ui == 200 and isinstance(ui_state.get("mission", {}).get("geofence_center_latlon"), list):
                    break
            except Exception:
                pass
            node.spin_for(0.25)
        assert code_ui == 200 and isinstance(ui_state["mission"].get("geofence_center_latlon"), list), (
            f"Map UI not ready: code={code_ui} state={ui_state}"
        )

        # 1) Valid geofence move & resize -> (15, 0) radius 25 m
        lat_15, lon_15, _ = ref.world_enu_to_latlon(15.0, 0.0, 0.0)
        code1, res1 = _http_json(
            f"{args.ui_url}/api/params",
            {"geofence_center_lat": lat_15, "geofence_center_lon": lon_15, "geofence_radius_m": 25.0},
        )
        assert code1 == 200 and res1.get("ok"), f"Valid geofence edit failed: {code1} {res1}"
        st_v = node.wait_until(
            lambda s: abs((s.get("geofence_radius_m") or 0.0) - 25.0) < 0.01
            and math.hypot((s.get("geofence_center_enu") or [99, 99])[0] - 15.0, (s.get("geofence_center_enu") or [99, 99])[1]) < 0.2,
            timeout_s=5.0,
            desc="shifted geofence (15, 0) r=25",
        )
        print(f"[ext1] Valid geofence applied: center={st_v['geofence_center_enu']} r={st_v['geofence_radius_m']}", flush=True)

        # 2) Start mission inside moved fence to (30, 0), and test MID-MISSION geofence rejection
        glat1, glon1, _ = ref.world_enu_to_latlon(30.0, 0.0, 0.0)
        code_g1, res_g1 = _http_json(f"{args.ui_url}/api/goal", {"lat": glat1, "lon": glon1})
        assert code_g1 == 200 and res_g1.get("ok")

        node.wait_until(
            lambda s: s.get("state") == "MOVING" and float(s.get("speed_mps") or 0.0) > 0.4,
            timeout_s=15.0,
            desc="fleet MOVING toward (30, 0)",
        )
        code_mid, res_mid = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 40.0})
        assert code_mid == 409 and "active mission" in res_mid.get("error", "").lower(), (
            f"Expected 409 active mission rejection, got {code_mid} {res_mid}"
        )
        print(f"[ext1] Mid-mission edit rejected cleanly ({code_mid}): {res_mid['error']}", flush=True)

        st_arr1 = node.wait_until(lambda s: s.get("state") == "ARRIVED", timeout_s=60.0, desc="ARRIVED at (30, 0)")
        node.spin_for(2.0)
        leg1_err = node.arrival_errors((30.0, 0.0))
        assert abs((st_arr1.get("geofence_radius_m") or 0.0) - 25.0) < 0.01

        # 3) Invalid edits at idle hover near (30, 0): drone outside, center/slots outside, beyond +-250m
        code_inv_d, res_inv_d = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 12.0})
        assert code_inv_d == 409 and "outside" in res_inv_d.get("error", "").lower(), res_inv_d
        print(f"[ext1] Drone-outside shrink rejected ({code_inv_d}): {res_inv_d['error']}", flush=True)

        lat_60, lon_60, _ = ref.world_enu_to_latlon(60.0, 0.0, 0.0)
        code_inv_c, res_inv_c = _http_json(
            f"{args.ui_url}/api/params",
            {"geofence_center_lat": lat_60, "geofence_center_lon": lon_60, "geofence_radius_m": 20.0},
        )
        assert code_inv_c == 409 and "outside" in res_inv_c.get("error", "").lower(), res_inv_c
        print(f"[ext1] Out-of-bounds shift rejected ({code_inv_c}): {res_inv_c['error']}", flush=True)

        lat_260, lon_260, _ = ref.world_enu_to_latlon(260.0, 0.0, 0.0)
        code_inv_g, res_inv_g = _http_json(
            f"{args.ui_url}/api/params",
            {"geofence_center_lat": lat_260, "geofence_center_lon": lon_260, "geofence_radius_m": 80.0},
        )
        assert code_inv_g == 409 and "250m" in res_inv_g.get("error", ""), res_inv_g
        print(f"[ext1] Ground-plane >250m shift rejected ({code_inv_g}): {res_inv_g['error']}", flush=True)

        # World perimeter warning check (center 15 + radius 240 = 255 > 250 m), then restore r=25
        code_warn, res_warn = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 240.0})
        assert code_warn == 200 and res_warn.get("ok")
        st_w = node.wait_until(lambda s: abs((s.get("geofence_radius_m") or 0.0) - 240.0) < 0.01, timeout_s=5.0, desc="warn radius 240")
        assert st_w.get("geofence_world_warning") is not None and "250m" in st_w["geofence_world_warning"]
        code_rest, _ = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 25.0})
        assert code_rest == 200
        node.wait_until(lambda s: abs((s.get("geofence_radius_m") or 0.0) - 25.0) < 0.01, timeout_s=5.0, desc="restore radius 25")

        # 4) Reject goal outside moved fence: (-15, 0) is 30 m from (15, 0) > 25 m
        glat_bad, glon_bad, _ = ref.world_enu_to_latlon(-15.0, 0.0, 0.0)
        _http_json(f"{args.ui_url}/api/goal", {"lat": glat_bad, "lon": glon_bad})
        st_rej_g = node.wait_until(
            lambda s: s.get("state") == "REJECTED_GEOFENCE",
            timeout_s=10.0,
            desc="REJECTED_GEOFENCE outside shifted fence",
        )
        print(f"[ext1] Goal outside moved fence rejected: {st_rej_g['reason']}", flush=True)

        # 5) Expand fence around (15, 0) -> r=45 m, return cleanly to origin (0, 0), and reset center to Origin
        code_exp, _ = _http_json(f"{args.ui_url}/api/params", {"geofence_radius_m": 45.0})
        assert code_exp == 200
        node.wait_until(lambda s: abs((s.get("geofence_radius_m") or 0.0) - 45.0) < 0.01, timeout_s=5.0, desc="radius 45")

        _http_json(f"{args.ui_url}/api/goal", {"lat": ref.lat0_deg, "lon": ref.lon0_deg})
        node.wait_until(lambda s: s.get("state") == "MOVING", timeout_s=10.0, desc="MOVING back to origin")
        node.wait_until(lambda s: s.get("state") == "ARRIVED", timeout_s=60.0, desc="ARRIVED at origin")
        node.spin_for(2.0)
        leg2_err = node.arrival_errors((0.0, 0.0))

        code_rst, _ = _http_json(
            f"{args.ui_url}/api/params",
            {"geofence_center_lat": None, "geofence_center_lon": None, "geofence_radius_m": 150.0},
        )
        assert code_rst == 200
        st_rst = node.wait_until(
            lambda s: abs((s.get("geofence_radius_m") or 0.0) - 150.0) < 0.01
            and math.hypot(*(s.get("geofence_center_enu") or [99, 99])) < 0.05,
            timeout_s=5.0,
            desc="origin reset",
        )

        cum_viol = int(((node.safety_status or {}).get("cumulative") or {}).get("total_violations") or 0)
        report = {
            "valid_shift_resize": {"center_enu": st_v["geofence_center_enu"], "radius_m": st_v["geofence_radius_m"]},
            "mid_mission_rejection": {"http_code": code_mid, "error": res_mid["error"]},
            "invalid_drone_outside": {"http_code": code_inv_d, "error": res_inv_d["error"]},
            "invalid_center_shift": {"http_code": code_inv_c, "error": res_inv_c["error"]},
            "invalid_ground_oob": {"http_code": code_inv_g, "error": res_inv_g["error"]},
            "world_perimeter_warning": st_w["geofence_world_warning"],
            "goal_outside_moved_fence": {"state": st_rej_g["state"], "reason": st_rej_g["reason"]},
            "origin_reset": {"center_enu": st_rst["geofence_center_enu"], "radius_m": st_rst["geofence_radius_m"]},
            "leg1_30m_arrival_error": leg1_err,
            "leg2_origin_arrival_error": leg2_err,
            "safety_total_violations": cum_viol,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("EXT1_GEOFENCE_DRIVER_REPORT", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
