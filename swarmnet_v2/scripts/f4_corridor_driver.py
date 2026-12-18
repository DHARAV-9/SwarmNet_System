#!/usr/bin/env python3
"""In-container driver verifying Step 4 Corridor-Aware Formation across 3.0m, 2.6m, and 1.5m gaps on N=5."""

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


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 8.0) -> tuple[int, dict]:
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


class F4CorridorDriver(Node):
    """Run N=5 through 3.0m and 2.6m squeezes and 1.5m stop-and-ask bottleneck."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("f4_corridor_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.drone_msgs: dict[int, DroneState] = {}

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
        if msg.alive and msg.comms_healthy:
            if math.isfinite(msg.x) and math.isfinite(msg.y) and math.isfinite(msg.z):
                self.drone_msgs[did] = msg

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.04)

    def wait_until(self, predicate, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.04)
            for _ in range(15):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and predicate(self.mission_status):
                return self.mission_status
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")

    def sync_min_sep_3d(self, max_skew_s: float = 0.04) -> float | None:
        if len(self.drone_msgs) < self.n_drones:
            return None
        stamps = [float(self.drone_msgs[d].timestamp) for d in range(1, self.n_drones + 1)]
        if min(stamps) <= 0.0 or (max(stamps) - min(stamps)) > max_skew_s:
            return None
        pts = [(float(self.drone_msgs[d].x), float(self.drone_msgs[d].y), float(self.drone_msgs[d].z)) for d in range(1, self.n_drones + 1)]
        best = float("inf")
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                best = min(best, math.dist(pts[i], pts[j]))
        return best

    def centroid_error(self, target_xy: tuple[float, float]) -> float:
        xs = [float(self.drone_msgs[d].x) for d in range(1, self.n_drones + 1)]
        ys = [float(self.drone_msgs[d].y) for d in range(1, self.n_drones + 1)]
        return math.hypot(sum(xs) / len(xs) - target_xy[0], sum(ys) / len(ys) - target_xy[1])


def _set_gap_walls(ui_url: str, ref: WorldGeoReference, gap_w: float, x0: float = 10.0, x1: float = 18.0, outer_y: float = 160.0) -> None:
    half = 0.5 * gap_w
    def _poly(pts_enu):
        out = []
        for x, y in pts_enu:
            la, lo, _ = ref.world_enu_to_latlon(x, y, 0.0)
            out.append({"lat": la, "lon": lo})
        return out

    zones = [
        {"id": f"gap-n-{gap_w:.1f}", "label": f"North Wall ({gap_w:.1f}m)", "waypoints": _poly([(x0, half), (x1, half), (x1, outer_y), (x0, outer_y)])},
        {"id": f"gap-s-{gap_w:.1f}", "label": f"South Wall ({gap_w:.1f}m)", "waypoints": _poly([(x0, -outer_y), (x1, -outer_y), (x1, -half), (x0, -half)])},
    ]
    c, r = _http_json(f"{ui_url}/api/nofly", {"zones": zones})
    assert c == 200 and r.get("ok"), f"Setting {gap_w}m gap walls failed: {c} {r}"


def _fly_squeeze_leg(
    node: F4CorridorDriver,
    ui_url: str,
    ref: WorldGeoReference,
    *,
    gap_w: float,
    goal_xy: tuple[float, float],
) -> dict:
    _set_gap_walls(ui_url, ref, gap_w)
    node.wait_until(lambda s: len(s.get("nofly_zones") or []) == 2, timeout_s=10.0, desc=f"{gap_w}m walls active")

    glat, glon, _ = ref.world_enu_to_latlon(goal_xy[0], goal_xy[1], 0.0)
    c_prev, r_prev = _http_json(f"{ui_url}/api/route/preview", {"waypoints": [{"lat": glat, "lon": glon}]})
    assert c_prev == 200 and r_prev.get("ok"), f"Preview for {gap_w}m gap failed: {r_prev}"

    c_go, r_go = _http_json(f"{ui_url}/api/route", {"waypoints": [{"lat": glat, "lon": glon}]})
    assert c_go == 200 and r_go.get("ok"), f"Route for {gap_w}m gap failed: {c_go} {r_go}"

    saw_column = False
    saw_squeeze_slowdown = False
    saw_restore_grid = False
    min_sep_leg = float("inf")
    max_speed_in_squeeze = 0.0
    gap_lat_sq_sum = 0.0
    gap_lat_count = 0
    gap_lat_max = 0.0
    gap_track_sq_sum = 0.0
    max_track_in_squeeze = 0.0

    deadline = time.monotonic() + 95.0
    while time.monotonic() < deadline:
        node.spin_for(0.05)
        ms = node.mission_status or {}
        corr = ms.get("corridor") or {}
        if corr.get("active_mode") == "column" and ms.get("effective_preset") == "column":
            saw_column = True
            spd = float(ms.get("speed_mps") or 0.0)
            max_speed_in_squeeze = max(max_speed_in_squeeze, spd)
            if float(corr.get("speed_scale", 1.0)) <= 0.50:
                saw_squeeze_slowdown = True
            if ms.get("max_drone_error_m") is not None:
                max_track_in_squeeze = max(max_track_in_squeeze, float(ms["max_drone_error_m"]))
        elif saw_column and corr.get("active_mode") == "normal" and ms.get("effective_preset") == "grid":
            saw_restore_grid = True

        # Measure actual drone lateral error |y| while inside physical gap walls x in [10.0, 18.0]
        for did in range(1, node.n_drones + 1):
            dm = node.drone_msgs.get(did)
            if dm is not None and 10.0 <= float(dm.x) <= 18.0:
                lat_err = abs(float(dm.y))
                gap_lat_sq_sum += lat_err * lat_err
                gap_lat_count += 1
                gap_lat_max = max(gap_lat_max, lat_err)
                gap_track_sq_sum += lat_err * lat_err

        sep = node.sync_min_sep_3d(max_skew_s=0.04)
        if sep is not None:
            min_sep_leg = min(min_sep_leg, sep)

        if ms.get("state") == "ARRIVED" and bool(ms.get("arrival_prompt_pending")):
            if saw_column and corr.get("active_mode") == "normal" and ms.get("effective_preset") == "grid":
                saw_restore_grid = True
            break
    else:
        raise TimeoutError(f"Leg through {gap_w}m gap to {goal_xy} did not arrive: {node.mission_status}")

    node.spin_for(1.0)
    arr_err = node.centroid_error(goal_xy)
    corr_final = (node.mission_status or {}).get("corridor") or {}
    c_fin, r_fin = _http_json(f"{ui_url}/api/arrival_action", {"action": "finish"})
    assert c_fin == 200 and r_fin.get("ok")
    node.wait_until(lambda s: s.get("state") == "IDLE", timeout_s=10.0, desc="IDLE after finish")

    assert saw_column, f"Did not squeeze into column for {gap_w}m gap"
    assert saw_squeeze_slowdown, f"Did not lower speed during squeeze for {gap_w}m gap"
    assert saw_restore_grid, f"Did not restore grid after clearing {gap_w}m gap"
    assert arr_err <= 0.50, f"Arrival err {arr_err} > 0.50m for {gap_w}m gap"
    assert min_sep_leg >= 1.20, f"Min sep {min_sep_leg} < 1.20m for {gap_w}m gap"
    assert gap_lat_count >= 5, f"Insufficient in-gap samples for {gap_w}m gap"

    gap_lat_rms = math.sqrt(gap_lat_sq_sum / gap_lat_count)
    return {
        "gap_width_m": gap_w,
        "goal_xy": list(goal_xy),
        "saw_column": saw_column,
        "saw_squeeze_slowdown": saw_squeeze_slowdown,
        "saw_restore_grid": saw_restore_grid,
        "arrival_err_m": round(arr_err, 4),
        "sync_min_sep_m": round(min_sep_leg, 4),
        "max_speed_in_squeeze_mps": round(max_speed_in_squeeze, 4),
        "in_gap_samples": gap_lat_count,
        "in_gap_lateral_rms_m": round(gap_lat_rms, 4),
        "in_gap_lateral_max_m": round(gap_lat_max, 4),
        "max_formation_err_during_squeeze_m": round(max_track_in_squeeze, 4),
        "controller_squeeze_metrics": corr_final.get("squeeze_metrics"),
        "transitions": corr_final.get("recent_transitions"),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = F4CorridorDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict)
            and isinstance(s.get("corridor"), dict)
            and len(node.drone_msgs) == args.n_drones,
            timeout_s=30.0,
            desc="ready fleet & corridor payload",
        )
        assert abs(float(st0["corridor"]["min_single_file_m"]) - 2.50) < 1e-6, st0["corridor"]
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        # Gap 1: 3.0 m (0 -> 28, 0)
        res_30 = _fly_squeeze_leg(node, args.ui_url, ref, gap_w=3.0, goal_xy=(28.0, 0.0))
        print("[f4] 3.0m gap passed:", res_30, flush=True)

        # Gap 2: 2.6 m (28 -> 0, 0)
        res_26 = _fly_squeeze_leg(node, args.ui_url, ref, gap_w=2.6, goal_xy=(0.0, 0.0))
        print("[f4] 2.6m gap passed:", res_26, flush=True)

        # Gap 3: 1.5 m (< min_single_file 2.50 m) -> MUST STOP AND ASK cleanly before gap
        _set_gap_walls(args.ui_url, ref, 1.5)
        node.wait_until(
            lambda s: len(s.get("nofly_zones") or []) == 2
            and "1.5" in str((s["nofly_zones"][0] or {}).get("id", "")),
            timeout_s=10.0,
            desc="1.5m narrow walls active",
        )
        la28, lo28, _ = ref.world_enu_to_latlon(28.0, 0.0, 0.0)
        c_g3, r_g3 = _http_json(f"{args.ui_url}/api/route", {"waypoints": [{"lat": la28, "lon": lo28}]})
        assert c_g3 == 200 and r_g3.get("ok"), f"1.5m approach route rejected early: {c_g3} {r_g3}"

        paused_st = node.wait_until(
            lambda s: s.get("state") == "PAUSED_CORRIDOR"
            and bool((s.get("corridor") or {}).get("prompt_pending"))
            and abs(float(s.get("speed_mps", 1.0))) < 1e-4,
            timeout_s=25.0,
            desc="PAUSED_CORRIDOR stop-and-ask full stop before 1.5m gap",
        )
        min_sep_15 = node.sync_min_sep_3d(max_skew_s=0.04)
        front_x = max(float(node.drone_msgs[d].x) for d in range(1, args.n_drones + 1))
        assert front_x < 9.5, f"Fleet entered 1.5m gap before stopping! front_x={front_x}"
        assert abs(float(paused_st.get("speed_mps", 1.0))) < 1e-4

        c_ca, r_ca = _http_json(f"{args.ui_url}/api/corridor_action", {"action": "cancel"})
        assert c_ca == 200 and r_ca.get("ok")
        node.wait_until(lambda s: s.get("state") == "CANCELLED", timeout_s=10.0, desc="CANCELLED after corridor prompt")

        _http_json(f"{args.ui_url}/api/nofly", {"zones": []})
        node.spin_for(1.0)

        cum = (node.safety_status or {}).get("cumulative") or {}
        by_kind = cum.get("by_kind") or {}
        vh_tot = int(((node.mission_status or {}).get("virtual_hits") or {}).get("total_hits") or 0)
        report = {
            "min_single_file_m": 2.50,
            "gap_3_0m": res_30,
            "gap_2_6m": res_26,
            "gap_1_5m_stop_and_ask": {
                "state": paused_st["state"],
                "prompt_pending": paused_st["corridor"]["prompt_pending"],
                "prompt_reason": paused_st["corridor"]["prompt_reason"],
                "stopped_center_enu": paused_st["center_world_enu"],
                "stopped_front_drone_x_m": round(front_x, 3),
                "wall_entry_x_m": 10.0,
                "sync_min_sep_m": round(min_sep_15, 4) if min_sep_15 is not None else None,
                "operator_action": "cancel",
            },
            "virtual_hits_total": vh_tot,
            "min_sep_violations": int(by_kind.get("MIN_SEPARATION") or 0),
            "total_safety_violations": int(cum.get("total_violations") or 0),
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("[f4] Driver passed:", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
