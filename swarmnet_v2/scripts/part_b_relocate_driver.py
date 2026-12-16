#!/usr/bin/env python3
"""In-container verification driver for Part B (relocation) and Part C (route preview + Gz camera)."""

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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_master.camera_bridge_node import capture_mjpeg_stream
from swarmnet_master.geo import WorldGeoReference, geodesic_distance_and_bearing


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


class RelocateVerifyDriver(Node):
    """Monitor mission status, safety violations, NavSatFix vs ENU truth, and pairwise separation."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("part_b_relocate_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.drone1_gps: tuple[float, float, float] | None = None
        self.min_sep_violations = 0
        self.total_safety_violations = 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        self.create_subscription(
            NavSatFix,
            "/drone_1/mavros/bridge/global_position/global",
            self._on_gps1,
            qos_profile_sensor_data,
        )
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

    def _on_gps1(self, msg: NavSatFix) -> None:
        if all(map(math.isfinite, (msg.latitude, msg.longitude, msg.altitude))):
            self.drone1_gps = (float(msg.latitude), float(msg.longitude), float(msg.altitude))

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


def run_pre_relocate_checks(node: RelocateVerifyDriver, ui_url: str, target_lat: float, target_lon: float) -> dict:
    st0 = node.wait_until(
        lambda s: isinstance(s.get("world_geo_origin"), dict) and len(node.positions) == node.n_drones,
        timeout_s=25.0,
        desc="initial Zurich world_geo_origin and fleet",
    )
    o = st0["world_geo_origin"]
    ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

    # 1) Far geodesic check & far fence relocation offer
    c_geo, d_geo = _http_json(f"{ui_url}/api/geodesic", {"lat": target_lat, "lon": target_lon})
    assert c_geo == 200 and d_geo["distance_km"] > 5000.0 and d_geo["within_ground_plane"] is False, d_geo

    c_pf, d_pf = _http_json(
        f"{ui_url}/api/params",
        {"geofence_center_lat": target_lat, "geofence_center_lon": target_lon, "geofence_radius_m": 150.0},
    )
    assert c_pf == 409 and d_pf.get("can_relocate") is True, d_pf
    assert d_pf["relocate_offer"]["distance_km"] > 5000.0, d_pf
    assert "exceeds Gazebo ground plane" not in d_pf["error"]
    assert "km" in d_pf["error"] and "deg True" in d_pf["error"]

    # 2) Mid-mission relocation rejection -> send 15m goal, verify 409 during MOVING, then wait settled
    g_lat, g_lon, _ = ref.world_enu_to_latlon(15.0, 0.0, 0.0)
    c_g, d_g = _http_json(f"{ui_url}/api/goal", {"lat": g_lat, "lon": g_lon})
    assert c_g == 200 and d_g.get("ok") is True, d_g
    node.wait_until(lambda s: s.get("state") == "MOVING", timeout_s=15.0, desc="pre-relocate MOVING")

    c_mid, d_mid = _http_json(f"{ui_url}/api/relocate", {"lat": target_lat, "lon": target_lon})
    assert c_mid == 409 and "active" in d_mid.get("error", "").lower(), d_mid
    assert d_mid["error"].count("cannot relocate simulation while fleet mission is active") == 1, d_mid
    print(f"[pre] Mid-mission relocate rejected as required: {d_mid['error']}", flush=True)

    node.wait_until(lambda s: s.get("state") == "ARRIVED", timeout_s=35.0, desc="pre-relocate ARRIVED")
    node.spin_for(2.0)

    return {
        "initial_origin": o,
        "geodesic_to_target": d_geo,
        "far_fence_offer": d_pf["relocate_offer"],
        "far_fence_error": d_pf["error"],
        "mid_mission_relocate_rejection": {"http_status": c_mid, **d_mid},
    }


def run_post_relocate_checks(
    node: RelocateVerifyDriver,
    ui_url: str,
    expected_lat: float,
    expected_lon: float,
    expected_alt: float,
    prev_lat: float,
    prev_lon: float,
) -> dict:
    st0 = node.wait_until(
        lambda s: (
            isinstance(s.get("world_geo_origin"), dict)
            and len(node.positions) == node.n_drones
            and node.drone1_gps is not None
        ),
        timeout_s=35.0,
        desc="relocated world_geo_origin, healthy fleet, and NavSatFix",
    )
    o = st0["world_geo_origin"]
    ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])
    assert abs(float(o["lat0_deg"]) - expected_lat) < 0.002, o
    assert abs(float(o["lon0_deg"]) - expected_lon) < 0.002, o

    # Confirm geofence auto-centered on new home
    fence_enu = st0.get("geofence_center_enu") or [999.0, 999.0]
    assert math.hypot(float(fence_enu[0]), float(fence_enu[1])) < 0.1, st0

    # 1) Frame round-trip checks (< 0.5 m)
    # 1a: World ENU <-> LatLon exact round-trip around new home
    w_pt = (32.5, -24.0, 12.0)
    ll_pt = ref.world_enu_to_latlon(*w_pt)
    w_back = ref.latlon_to_world_enu(*ll_pt)
    analytical_rt_err = math.dist(w_pt, w_back)

    # 1b: Live PX4 NavSatFix vs DroneState ENU at relocated home
    node.spin_for(1.0)
    gps1 = node.drone1_gps
    pos1 = node.positions[1]
    assert gps1 is not None
    gps1_enu = ref.latlon_to_world_enu(gps1[0], gps1[1], None)
    live_navsat_horiz_err = math.hypot(gps1_enu[0] - pos1[0], gps1_enu[1] - pos1[1])
    assert analytical_rt_err < 0.01, f"Analytical round-trip too large: {analytical_rt_err}"
    assert live_navsat_horiz_err < 0.5, f"Live NavSat vs ENU round-trip >= 0.5m: {live_navsat_horiz_err}"

    def _wp(ex: float, ey: float) -> dict[str, float]:
        lat, lon, _ = ref.world_enu_to_latlon(ex, ey, 0.0)
        return {"lat": lat, "lon": lon}

    # 2) Clear rejection reasons around NEW home
    # 2a: Out-of-fence (165 m > 150 m) inside +-250m plane
    bad_fence_wps = [_wp(15.0, 0.0), _wp(165.0, 0.0)]
    c_bfp, d_bfp = _http_json(f"{ui_url}/api/route/preview", {"waypoints": bad_fence_wps})
    assert c_bfp == 200 and d_bfp["geofence_ok"] is False and "waypoint 2" in d_bfp["geofence_reason"], d_bfp
    c_bfs, d_bfs = _http_json(f"{ui_url}/api/route", {"waypoints": bad_fence_wps})
    assert c_bfs == 409, d_bfs

    # 2b: Far point back toward previous Zurich home -> clean geodesic rejection (no huge raw ENU)
    zurich_wp = {"lat": prev_lat, "lon": prev_lon}
    t_z0 = time.perf_counter()
    c_zfp, d_zfp = _http_json(f"{ui_url}/api/route/preview", {"waypoints": [zurich_wp]})
    zfp_ms = (time.perf_counter() - t_z0) * 1000.0
    assert c_zfp == 200 and d_zfp["geofence_ok"] is False, d_zfp
    assert d_zfp["path_latlon"] == [] and d_zfp.get("can_relocate") is True, d_zfp
    assert "km" in d_zfp["geofence_reason"] and "deg True" in d_zfp["geofence_reason"], d_zfp
    assert "5347" not in d_zfp["geofence_reason"] and "535" not in d_zfp["geofence_reason"], d_zfp
    expected_dist_m, _ = geodesic_distance_and_bearing(o["lat0_deg"], o["lon0_deg"], prev_lat, prev_lon)

    # 2c: Out-of-plane /api/goal around new home sets clear REJECTED_GEOFENCE status
    c_zg, d_zg = _http_json(f"{ui_url}/api/goal", zurich_wp)
    assert c_zg == 200
    st_rej = node.wait_until(
        lambda s: str(s.get("state") or "") == "REJECTED_GEOFENCE",
        timeout_s=10.0,
        desc="REJECTED_GEOFENCE on far goal",
    )
    assert "km" in str(st_rej.get("reason")) and "250m" in str(st_rej.get("reason")), st_rej

    # 3) Fly a valid single goal inside the NEW fence (18, 0) m
    goal_lat, goal_lon, _ = ref.world_enu_to_latlon(18.0, 0.0, 0.0)
    c_g, d_g = _http_json(f"{ui_url}/api/goal", {"lat": goal_lat, "lon": goal_lon})
    assert c_g == 200 and d_g.get("ok") is True, d_g
    node.wait_until(lambda s: s.get("state") == "MOVING", timeout_s=15.0, desc="relocated goal MOVING")
    min_sep_goal = float("inf")
    g_dl = time.monotonic() + 90.0
    while time.monotonic() < g_dl:
        node.spin_for(0.1)
        sep = node.min_pairwise_separation_m()
        if sep is not None:
            min_sep_goal = min(min_sep_goal, sep)
        if (node.mission_status or {}).get("state") == "ARRIVED":
            break
    else:
        raise TimeoutError("Timed out waiting for relocated single goal ARRIVED")
    goal_arrival_err = node.arrival_errors((18.0, 0.0))

    # 4) Part C Re-test 1: route preview & 4-point route flight inside NEW fence
    route_enu = [(20.0, 20.0), (0.0, 20.0), (0.0, 5.0), (0.0, 0.0)]
    wps = [_wp(x, y) for x, y in route_enu]
    c_rp, prev = _http_json(f"{ui_url}/api/route/preview", {"waypoints": wps})
    assert c_rp == 200 and prev.get("geofence_ok") is True and len(prev.get("path_latlon") or []) > 4, prev

    t_r0 = time.monotonic()
    c_rs, d_rs = _http_json(f"{ui_url}/api/route", {"waypoints": wps})
    assert c_rs == 200 and d_rs.get("ok") is True, d_rs
    node.wait_until(
        lambda s: s.get("state") == "MOVING" and int(s.get("route_total_waypoints") or 0) == 4,
        timeout_s=15.0,
        desc="relocated 4-point route MOVING",
    )

    min_sep_route = float("inf")
    min_sep_corners = float("inf")
    corner_samples = 0
    r_dl = time.monotonic() + 240.0
    while time.monotonic() < r_dl:
        node.spin_for(0.1)
        sep = node.min_pairwise_separation_m()
        if sep is not None:
            min_sep_route = min(min_sep_route, sep)
            if (node.mission_status or {}).get("route_corner_speed_limit_mps") is not None:
                min_sep_corners = min(min_sep_corners, sep)
                corner_samples += 1
        if (node.mission_status or {}).get("state") == "ARRIVED":
            break
    else:
        raise TimeoutError("Timed out waiting for relocated 4-point route ARRIVED")

    route_flight_s = round(time.monotonic() - t_r0, 2)
    route_arrival_err = node.arrival_errors(route_enu[-1])

    # 5) Part C Re-test 2: Gz camera stream at NEW location
    c_st, st_ui = _http_json(f"{ui_url}/api/state", None)
    assert c_st == 200
    cam_cfg = (st_ui.get("camera") or {}).get("configured_sources") or []
    assert any(c.get("drone_id") == 1 and c.get("source") == "gz" for c in cam_cfg), st_ui.get("camera")

    cam_cap = capture_mjpeg_stream(
        f"{ui_url}/api/camera/stream?id=1&src=gz&slot=0",
        duration_s=8.0,
        first_frame_timeout_s=15.0,
        per_read_timeout_s=3.0,
        tick_fn=lambda: rclpy.spin_once(node, timeout_sec=0.05),
    )
    _http_json(f"{ui_url}/api/camera/stop", {"slot": 0})
    frame_times = cam_cap["http_frame_times"]
    frame_count = len(frame_times)
    measured_fps = (
        (frame_count - 1) / max(1e-3, frame_times[-1] - frame_times[0])
        if frame_count >= 2
        else 0.0
    )
    ttff_s = cam_cap["time_to_first_frame_s"]
    assert frame_count >= 5, f"Too few Gz camera frames: {cam_cap}"
    mean_std = sum(cam_cap["frame_stds"]) / len(cam_cap["frame_stds"]) if cam_cap["frame_stds"] else 0.0
    assert mean_std > 10.0, f"Gz camera frames appear blank/black (pixel_std={mean_std:.2f})"

    assert min_sep_goal >= 1.2 and min_sep_route >= 1.2, f"Separation < 1.2m: goal={min_sep_goal}, route={min_sep_route}"
    assert node.min_sep_violations == 0, f"MIN_SEPARATION violations={node.min_sep_violations}"

    return {
        "relocated_origin": o,
        "expected_target": {"lat": expected_lat, "lon": expected_lon, "alt": expected_alt},
        "frame_roundtrip": {
            "analytical_world_latlon_err_m": round(analytical_rt_err, 6),
            "live_navsat_vs_drone1_horiz_err_m": round(live_navsat_horiz_err, 4),
            "drone1_gps": list(gps1),
            "drone1_enu": list(pos1),
        },
        "geofence_reset_center_enu": fence_enu,
        "out_of_fence_rejection": {
            "preview": {"http_status": c_bfp, "reason": d_bfp["geofence_reason"]},
            "start": {"http_status": c_bfs, "error": d_bfs.get("error")},
        },
        "far_previous_home_rejection": {
            "geodesic_dist_m": round(expected_dist_m, 2),
            "preview_elapsed_ms": round(zfp_ms, 2),
            "preview_reason": d_zfp["geofence_reason"],
            "can_relocate": d_zfp.get("can_relocate"),
            "goal_status_reason": st_rej.get("reason"),
        },
        "relocated_goal_flight": {
            "target_enu": [18.0, 0.0],
            "min_sep_m": round(min_sep_goal, 4),
            "arrival_error": goal_arrival_err,
        },
        "relocated_route_preview": {
            "points": len(prev["path_latlon"]),
            "total_distance_m": prev["total_distance_m"],
            "eta_s": prev["eta_s"],
            "min_corner_speed_mps": prev["min_corner_speed_mps"],
        },
        "relocated_route_flight": {
            "actual_flight_s": route_flight_s,
            "corner_samples": corner_samples,
            "min_sep_overall_m": round(min_sep_route, 4),
            "min_sep_in_corners_m": round(min_sep_corners, 4) if corner_samples else None,
            "arrival_error": route_arrival_err,
        },
        "gz_camera_retest": {
            "configured_sources": cam_cfg,
            "frame_count": frame_count,
            "measured_fps": round(measured_fps, 2),
            "first_frame_latency_s": round(ttff_s, 3) if ttff_s is not None else None,
            "resolutions": [list(r) for r in cam_cap["received_dims"][:3]],
            "mean_pixel_std": round(mean_std, 2),
            "stream_timeouts": cam_cap["stream_timeouts"],
            "reconnects": cam_cap["stream_reconnects"],
        },
        "safety_violations": {
            "min_sep_violations": node.min_sep_violations,
            "total_safety_violations": node.total_safety_violations,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("pre", "post"), required=True)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--target-lat", type=float, required=True)
    parser.add_argument("--target-lon", type=float, required=True)
    parser.add_argument("--target-alt", type=float, default=40.0)
    parser.add_argument("--prev-lat", type=float, default=47.39797110)
    parser.add_argument("--prev-lon", type=float, default=8.54616353)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = RelocateVerifyDriver(args.n_drones)
    try:
        if args.phase == "pre":
            res = run_pre_relocate_checks(node, args.ui_url, args.target_lat, args.target_lon)
        else:
            res = run_post_relocate_checks(
                node,
                args.ui_url,
                args.target_lat,
                args.target_lon,
                args.target_alt,
                args.prev_lat,
                args.prev_lon,
            )
        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(res, indent=2), encoding="utf-8")
        print(f"RELOCATE_DRIVER_{args.phase.upper()}_OK", json.dumps(res), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
