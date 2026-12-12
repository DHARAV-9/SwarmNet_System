#!/usr/bin/env python3
"""In-container ROS2 probe verifying live PX4 HomePosition, NavSatFix, local ENU, and Gazebo truth conversions."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import socket
import sys
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import HomePosition, State
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
import yaml

from swarmnet_master.geo import (
    WorldGeoReference,
    local_enu_to_px4_ned,
    px4_ned_to_local_enu,
)


class FrameProbeNode(Node):
    """Collect HomePosition, NavSatFix, local ENU pose, and MAVROS State for vehicles 1..N."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step1_frame_probe")
        self.homes: dict[int, HomePosition] = {}
        self.globals: dict[int, NavSatFix] = {}
        self.locals: dict[int, tuple[float, float, float]] = {}
        self.connected: dict[int, bool] = {}

        for did in range(1, n_drones + 1):
            prefix = f"/drone_{did}/mavros/bridge"
            self.create_subscription(HomePosition, f"{prefix}/home_position/home", partial(self._on_home, did), qos_profile_sensor_data)
            self.create_subscription(NavSatFix, f"{prefix}/global_position/global", partial(self._on_global, did), qos_profile_sensor_data)
            self.create_subscription(PoseStamped, f"{prefix}/local_position/pose", partial(self._on_local, did), qos_profile_sensor_data)
            self.create_subscription(State, f"{prefix}/state", partial(self._on_state, did), qos_profile_sensor_data)

    def _on_home(self, did: int, msg: HomePosition) -> None:
        if all(map(math.isfinite, (msg.geo.latitude, msg.geo.longitude, msg.geo.altitude))):
            self.homes[did] = msg

    def _on_global(self, did: int, msg: NavSatFix) -> None:
        if all(map(math.isfinite, (msg.latitude, msg.longitude, msg.altitude))):
            self.globals[did] = msg

    def _on_local(self, did: int, msg: PoseStamped) -> None:
        if msg.header.frame_id != "map":
            return
        pt = (float(msg.pose.position.x), float(msg.pose.position.y), float(msg.pose.position.z))
        if all(map(math.isfinite, pt)):
            self.locals[did] = pt

    def _on_state(self, did: int, msg: State) -> None:
        self.connected[did] = bool(msg.connected)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=2)
    parser.add_argument("--params-yaml", required=True)
    parser.add_argument("--truth-port", type=int, default=17000)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    params_data = yaml.safe_load(Path(args.params_yaml).read_text(encoding="utf-8"))
    origins: dict[int, tuple[float, float, float]] = {}
    for did in range(1, args.n_drones + 1):
        vec = params_data[f"follower_{did}"]["ros__parameters"]["local_origin_world_enu"]
        origins[did] = (float(vec[0]), float(vec[1]), float(vec[2]))

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.truth_port))
    sock.settimeout(0.05)

    rclpy.init()
    node = FrameProbeNode(args.n_drones)
    gt_poses: dict[int, tuple[float, float, float]] = {}
    deadline = time.monotonic() + args.timeout

    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(50):
                rclpy.spin_once(node, timeout_sec=0.0)
            while True:
                try:
                    raw, _ = sock.recvfrom(65535)
                except socket.timeout:
                    break
                payload = json.loads(raw.decode("utf-8"))
                for key, coords in payload.get("poses", {}).items():
                    if len(coords) == 3 and all(map(math.isfinite, coords)):
                        gt_poses[int(key)] = (float(coords[0]), float(coords[1]), float(coords[2]))

            ready = all(
                node.connected.get(d)
                and d in node.homes
                and d in node.globals
                and d in node.locals
                and d in gt_poses
                for d in range(1, args.n_drones + 1)
            )
            if ready:
                break
        else:
            status = {
                d: {
                    "connected": node.connected.get(d, False),
                    "home": d in node.homes,
                    "global": d in node.globals,
                    "local": d in node.locals,
                    "gt": d in gt_poses,
                }
                for d in range(1, args.n_drones + 1)
            }
            raise TimeoutError(f"Timed out waiting for MAVROS home/global/local/truth: {status}")

        home1 = node.homes[1]
        home1_local = (float(home1.position.x), float(home1.position.y), float(home1.position.z))
        ref = WorldGeoReference.from_px4_home(
            home_lat_deg=float(home1.geo.latitude),
            home_lon_deg=float(home1.geo.longitude),
            home_alt_m=float(home1.geo.altitude),
            home_local_enu=home1_local,
            origin_world_enu=origins[1],
        )

        # Known point round-trip test through World ENU -> Local ENU -> PX4 NED -> back -> Lat/Lon -> World ENU
        test_world = (50.0, -35.0, 12.5)
        t_lat, t_lon, t_alt = ref.world_enu_to_latlon(*test_world)
        t_local_1 = ref.latlon_to_local_enu(t_lat, t_lon, t_alt, origins[1])
        t_ned_1 = local_enu_to_px4_ned(t_local_1)
        t_back_local_1 = px4_ned_to_local_enu(t_ned_1)
        t_back_geo = ref.local_enu_to_latlon(t_back_local_1, origins[1])
        t_back_world = ref.latlon_to_world_enu(*t_back_geo)
        known_roundtrip_err_m = math.dist(test_world, t_back_world)

        vehicles_report = {}
        for d in range(1, args.n_drones + 1):
            h = node.homes[d]
            g = node.globals[d]
            loc = node.locals[d]
            gt = gt_poses[d]

            pred_world_from_navsat = ref.latlon_to_world_enu(g.latitude, g.longitude, ref.alt0_m + gt[2])
            horiz_navsat_vs_gt_m = math.hypot(
                pred_world_from_navsat[0] - gt[0],
                pred_world_from_navsat[1] - gt[1],
            )
            navsat_alt_minus_home_alt_m = float(g.altitude) - float(h.geo.altitude)
            local_vs_gt_world = ref.latlon_to_world_enu(*ref.local_enu_to_latlon(loc, origins[d]))
            local_roundtrip_vs_gt_m = math.dist(local_vs_gt_world, gt)

            vehicles_report[str(d)] = {
                "origin_world_enu": list(origins[d]),
                "px4_home_geo": [float(h.geo.latitude), float(h.geo.longitude), float(h.geo.altitude)],
                "px4_home_local_enu": [float(h.position.x), float(h.position.y), float(h.position.z)],
                "navsat_global": [float(g.latitude), float(g.longitude), float(g.altitude)],
                "mavros_local_enu": list(loc),
                "gt_world_enu": list(gt),
                "horiz_navsat_vs_gt_m": round(horiz_navsat_vs_gt_m, 4),
                "navsat_alt_minus_home_alt_m": round(navsat_alt_minus_home_alt_m, 4),
                "local_roundtrip_vs_gt_m": round(local_roundtrip_vs_gt_m, 4),
            }

        report = {
            "world_geo_origin": {
                "lat0_deg": ref.lat0_deg,
                "lon0_deg": ref.lon0_deg,
                "alt0_m": ref.alt0_m,
            },
            "known_point_world_enu": list(test_world),
            "known_point_latlonalt": [t_lat, t_lon, t_alt],
            "known_point_roundtrip_error_m": known_roundtrip_err_m,
            "vehicles": vehicles_report,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
