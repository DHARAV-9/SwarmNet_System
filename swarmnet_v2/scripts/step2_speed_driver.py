#!/usr/bin/env python3
"""In-container ROS2 driver verifying Step 2 shared speed control across 0.5-3.0 m/s at N=5."""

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

DEFAULT_SPEEDS_MPS = (0.5, 1.0, 1.5, 2.0, 3.0)
ROUTE_ENU = ((18.0, 0.0), (18.0, 18.0), (0.0, 0.0))
DYNAMIC_ROUTE_ENU = ((12.0, 0.0), (12.0, 12.0), (0.0, 0.0))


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


def _percentile(values: list[float], pct: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(math.ceil((pct / 100.0) * len(s))) - 1))
    return float(s[idx])


class Step2SpeedDriver(Node):
    """Drive speed sweeps and dynamic pause/mid-corner/lead speed checks on N=5."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step2_speed_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.velocities: dict[int, tuple[float, float, float]] = {}
        self.timestamps: dict[int, float] = {}
        self.stale_seen: int = 0

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.targets = {int(t.drone_id): (float(t.x), float(t.y), float(t.z)) for t in msg.targets}

    def _on_drone(self, did: int, msg: DroneState) -> None:
        if not msg.alive or not msg.comms_healthy:
            self.stale_seen += 1
            return
        pos = (float(msg.x), float(msg.y), float(msg.z))
        vel = (float(msg.vx), float(msg.vy), float(msg.vz))
        if all(map(math.isfinite, pos)) and all(map(math.isfinite, vel)):
            self.positions[did] = pos
            self.velocities[did] = vel
            self.timestamps[did] = float(msg.timestamp)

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

    def safety_counts(self) -> tuple[int, int, int]:
        cum = (self.safety_status or {}).get("cumulative") or {}
        by_kind = cum.get("by_kind") or {}
        return (
            int(cum.get("total_violations") or 0),
            int(by_kind.get("MIN_SEPARATION") or 0),
            int(by_kind.get("VELOCITY_LIMIT") or 0),
        )

    def min_pairwise_separation(self) -> tuple[float | None, float | None]:
        """Return (raw_min_sep_m, sync_min_sep_m where timestamp spread <= 0.04s)."""
        if len(self.positions) < self.n_drones or len(self.timestamps) < self.n_drones:
            return None, None
        pts = [self.positions[d] for d in range(1, self.n_drones + 1)]
        tss = [self.timestamps[d] for d in range(1, self.n_drones + 1)]
        best = float("inf")
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                best = min(best, math.dist(pts[i], pts[j]))
        spread = max(tss) - min(tss)
        return best, (best if spread <= 0.04 else None)

    def arrival_centroid_error(self, goal_xy: tuple[float, float]) -> float:
        xs = [self.positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.positions[d][1] for d in range(1, self.n_drones + 1)]
        return math.hypot(sum(xs) / len(xs) - goal_xy[0], sum(ys) / len(ys) - goal_xy[1])

    def run_speed_trial(self, ui_url: str, target_speed_mps: float, wps: list[dict[str, float]]) -> dict:
        c_p, d_p = _http_json(f"{ui_url}/api/params", {"target_speed_mps": float(target_speed_mps)})
        assert c_p == 200 and d_p.get("ok"), f"Failed setting target_speed_mps={target_speed_mps}: {c_p} {d_p}"
        self.spin_for(1.0)
        stale_before = self.stale_seen
        s_total0, s_sep0, s_vel0 = self.safety_counts()

        t0 = time.monotonic()
        c_r, d_r = _http_json(f"{ui_url}/api/route", {"waypoints": wps})
        assert c_r == 200 and d_r.get("ok"), f"Route start failed at {target_speed_mps}: {c_r} {d_r}"
        self.wait_until(
            lambda s: s.get("state") == "MOVING" and int(s.get("route_total_waypoints") or 0) == len(wps),
            timeout_s=15.0,
            desc=f"route MOVING @ {target_speed_mps}",
        )

        err_sq_sum = 0.0
        err_count = 0
        all_errs: list[float] = []
        fleet_speeds: list[float] = []
        max_drone_speeds: list[float] = []
        cmd_speeds: list[float] = []
        corner_speeds: list[float] = []
        max_corner_exceed = 0.0
        min_sep_raw = float("inf")
        min_sep_sync = float("inf")
        observed_target_spd = None

        timeout_s = max(120.0, 90.0 / max(target_speed_mps, 0.35) + 60.0)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.0)
            ms = self.mission_status or {}
            observed_target_spd = ms.get("target_speed_mps")
            cmd_spd = ms.get("speed_mps")
            if cmd_spd is not None:
                cmd_speeds.append(float(cmd_spd))
            af_spd = ms.get("actual_fleet_speed_mps")
            if af_spd is not None:
                fleet_speeds.append(float(af_spd))
            am_spd = ms.get("actual_max_drone_speed_mps")
            if am_spd is not None:
                max_drone_speeds.append(float(am_spd))

            c_lim = ms.get("route_corner_speed_limit_mps")
            if c_lim is not None and cmd_spd is not None and float(c_lim) < float(target_speed_mps) - 0.05:
                corner_speeds.append(float(cmd_spd))
                max_corner_exceed = max(max_corner_exceed, float(cmd_spd) - float(c_lim))

            raw_s, sync_s = self.min_pairwise_separation()
            if raw_s is not None:
                min_sep_raw = min(min_sep_raw, raw_s)
            if sync_s is not None:
                min_sep_sync = min(min_sep_sync, sync_s)

            if len(self.positions) == self.n_drones and len(self.targets) == self.n_drones:
                for did in range(1, self.n_drones + 1):
                    e = math.dist(self.positions[did], self.targets[did])
                    err_sq_sum += e * e
                    err_count += 1
                    all_errs.append(e)

            if ms.get("state") == "ARRIVED":
                break
        else:
            raise TimeoutError(f"Timed out waiting for ARRIVED at target_speed={target_speed_mps}")

        flight_s = time.monotonic() - t0
        self.spin_for(2.0)
        s_total1, s_sep1, s_vel1 = self.safety_counts()
        arr_err = self.arrival_centroid_error(ROUTE_ENU[-1])
        rms_m = math.sqrt(err_sq_sum / max(err_count, 1))
        return {
            "target_speed_mps": float(target_speed_mps),
            "reported_target_speed_mps": observed_target_spd,
            "flight_duration_s": round(flight_s, 2),
            "samples": err_count,
            "formation_rms_m": round(rms_m, 4),
            "formation_p95_m": round(_percentile(all_errs, 95.0) or 0.0, 4),
            "formation_max_m": round(max(all_errs) if all_errs else 0.0, 4),
            "min_sep_raw_m": round(min_sep_raw, 4) if math.isfinite(min_sep_raw) else None,
            "min_sep_sync_m": round(min_sep_sync, 4) if math.isfinite(min_sep_sync) else None,
            "cmd_speed_max_mps": round(max(cmd_speeds), 3) if cmd_speeds else None,
            "actual_fleet_speed_mean_mps": round(sum(fleet_speeds) / len(fleet_speeds), 3) if fleet_speeds else None,
            "actual_fleet_speed_max_mps": round(max(fleet_speeds), 3) if fleet_speeds else None,
            "actual_max_drone_speed_mps": round(max(max_drone_speeds), 3) if max_drone_speeds else None,
            "corner_samples": len(corner_speeds),
            "max_corner_exceedance_mps": round(max_corner_exceed, 4),
            "arrival_centroid_error_m": round(arr_err, 4),
            "min_sep_violations": max(0, s_sep1 - s_sep0),
            "velocity_limit_violations": max(0, s_vel1 - s_vel0),
            "total_safety_violations": max(0, s_total1 - s_total0),
            "stale_samples_delta": max(0, self.stale_seen - stale_before),
        }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step2SpeedDriver(args.n_drones)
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

        # Verify API bounds enforcement (<0 -> 400, >3.0 hard cap -> 409)
        c_neg, d_neg = _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": -0.5})
        assert c_neg == 400, f"Expected 400 for negative speed, got {c_neg} {d_neg}"
        c_hi, d_hi = _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 3.5})
        assert c_hi == 409, f"Expected 409 for over-cap speed, got {c_hi} {d_hi}"

        wps = [_wp(x, y) for x, y in ROUTE_ENU]
        c_prev, prev = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": wps})
        assert c_prev == 200 and prev.get("geofence_ok") is True, prev

        trials: list[dict] = []
        for spd in DEFAULT_SPEEDS_MPS:
            res = node.run_speed_trial(args.ui_url, spd, wps)
            trials.append(res)
            print(f"[step2] trial spd={spd:.1f} -> {json.dumps(res)}", flush=True)

        # Phase B1: dynamic 0.0 m/s pause -> resume -> mid-corner speed change on compact route
        dyn_wps = [_wp(x, y) for x, y in DYNAMIC_ROUTE_ENU]
        s_total_b0, s_sep_b0, s_vel_b0 = node.safety_counts()
        assert _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 2.0})[0] == 200
        node.spin_for(0.5)
        assert _http_json(f"{args.ui_url}/api/route", {"waypoints": dyn_wps})[0] == 200
        node.wait_until(lambda s: s.get("state") == "MOVING" and float(s.get("speed_mps") or 0.0) >= 1.1, 20.0, "cruise >=1.1 m/s")

        assert _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 0.0})[0] == 200
        node.wait_until(lambda s: float(s.get("speed_mps") or 0.0) <= 0.02, 8.0, "decelerate to 0 m/s")
        assert (node.mission_status or {}).get("state") == "MOVING", f"Expected MOVING while paused at 0 m/s: {node.mission_status}"
        node.spin_for(2.0)
        paused_spd = float((node.mission_status or {}).get("speed_mps") or 0.0)
        assert paused_spd <= 0.02 and (node.mission_status or {}).get("state") == "MOVING"

        assert _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 2.5})[0] == 200
        node.wait_until(lambda s: float(s.get("speed_mps") or 0.0) >= 1.0, 10.0, "resume >=1.0 m/s")

        # Wait until corner speed limit is active then reduce target speed mid-corner
        st_corner = node.wait_until(
            lambda s: (
                s.get("route_corner_speed_limit_mps") is not None
                and float(s.get("route_corner_speed_limit_mps")) < 2.0
            ),
            40.0,
            "entering corner",
        )
        mid_corner_limit = float(st_corner["route_corner_speed_limit_mps"])
        mid_corner_pre_spd = float(st_corner.get("speed_mps") or 0.0)
        assert _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 0.9})[0] == 200
        mid_corner_changed = True
        node.wait_until(lambda s: s.get("state") == "ARRIVED", 90.0, "dynamic route ARRIVED")
        s_total_b1, s_sep_b1, s_vel_b1 = node.safety_counts()

        # Phase B2: Lead-drone mode shared slider check
        c_l1, d_l1 = _http_json(f"{args.ui_url}/api/lead", {"id": 1})
        assert c_l1 == 200 and d_l1.get("ok"), (c_l1, d_l1)
        node.wait_until(lambda s: int(s.get("lead_drone_id") or 0) == 1 and s.get("state") == "LEAD_HOLD", 10.0, "LEAD_HOLD")
        assert _http_json(f"{args.ui_url}/api/params", {"target_speed_mps": 1.4})[0] == 200
        node.spin_for(0.5)
        lead_goal = _wp(8.0, 0.0)
        assert _http_json(f"{args.ui_url}/api/goal", lead_goal)[0] == 200
        node.wait_until(lambda s: s.get("state") == "LEAD_MOVING_TO_GOAL", 10.0, "LEAD_MOVING_TO_GOAL")
        lead_peak_cmd = 0.0
        lead_peak_act = 0.0
        dl = time.monotonic() + 30.0
        while time.monotonic() < dl:
            rclpy.spin_once(node, timeout_sec=0.05)
            ms = node.mission_status or {}
            lead_peak_cmd = max(lead_peak_cmd, float(ms.get("speed_mps") or 0.0))
            lead_peak_act = max(lead_peak_act, float(ms.get("actual_fleet_speed_mps") or 0.0))
            if ms.get("state") == "LEAD_HOLD":
                break
        else:
            raise TimeoutError("Lead move did not arrive")
        assert _http_json(f"{args.ui_url}/api/lead", {"id": 0})[0] == 200

        c_state, ui_state = _http_json(f"{args.ui_url}/api/state")
        assert c_state == 200

        report = {
            "route_enu": [list(p) for p in ROUTE_ENU],
            "route_preview": {
                "total_distance_m": prev.get("total_distance_m"),
                "min_corner_radius_m": prev.get("min_corner_radius_m"),
                "min_corner_speed_mps": prev.get("min_corner_speed_mps"),
            },
            "bounds_rejection": {"negative_http": c_neg, "over_cap_http": c_hi},
            "trials": trials,
            "dynamic_checks": {
                "zero_pause_observed_mps": round(paused_spd, 4),
                "mid_corner_speed_changed": mid_corner_changed,
                "mid_corner_limit_mps": round(mid_corner_limit, 4),
                "speed_at_mid_corner_change_mps": round(mid_corner_pre_spd, 4),
                "min_sep_violations": max(0, s_sep_b1 - s_sep_b0),
                "velocity_limit_violations": max(0, s_vel_b1 - s_vel_b0),
                "total_safety_violations": max(0, s_total_b1 - s_total_b0),
            },
            "lead_shared_slider": {
                "target_speed_mps": 1.4,
                "peak_cmd_speed_mps": round(lead_peak_cmd, 3),
                "peak_actual_fleet_speed_mps": round(lead_peak_act, 3),
            },
            "ui_speed_fields_sample": {
                "target_speed_mps": (ui_state.get("mission") or {}).get("target_speed_mps"),
                "speed_hard_cap_mps": (ui_state.get("mission") or {}).get("speed_hard_cap_mps"),
                "recommended_safe_max_speed_mps": (ui_state.get("mission") or {}).get("recommended_safe_max_speed_mps"),
                "recommended_safe_max_speed_label": (ui_state.get("mission") or {}).get("recommended_safe_max_speed_label"),
                "actual_fleet_speed_mps": (ui_state.get("mission") or {}).get("actual_fleet_speed_mps"),
            },
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP2_SPEED_DRIVER_REPORT", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
