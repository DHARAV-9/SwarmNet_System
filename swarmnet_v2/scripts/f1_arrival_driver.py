#!/usr/bin/env python3
"""In-container driver verifying Step 1 arrival prompt choices and unanswered hold."""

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


class F1ArrivalDriver(Node):
    """Test arrival prompt (no-answer hold, add_waypoint chain, return_home, finish) on N=5."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("f1_arrival_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.positions: dict[int, tuple[float, float, float]] = {}
        self.targets: dict[int, tuple[float, float, float]] = {}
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

    def centroid_error(self, target_xy: tuple[float, float]) -> float:
        xs = [self.positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.positions[d][1] for d in range(1, self.n_drones + 1)]
        return math.hypot(sum(xs) / len(xs) - target_xy[0], sum(ys) / len(ys) - target_xy[1])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--ui-url", default="http://127.0.0.1:8080")
    parser.add_argument("--hold-wait-s", type=float, default=11.0)
    parser.add_argument("--output", default="/evidence/f1_arrival_events.json")
    args = parser.parse_args()

    rclpy.init()
    node = F1ArrivalDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda m: isinstance(m.get("world_geo_origin"), dict) and len(node.positions) == args.n_drones,
            timeout_s=30.0,
            desc="world_geo_origin and all N positions",
        )
        origin = st0["world_geo_origin"]
        ref = WorldGeoReference(origin["lat0_deg"], origin["lon0_deg"], origin["alt0_m"])

        def _ll(x: float, y: float) -> dict[str, float]:
            la, lo, _ = ref.world_enu_to_latlon(x, y, 0.0)
            return {"lat": la, "lon": lo}

        # Leg 1: fly to (16.0, 0.0)
        c1, r1 = _http_json(f"{args.ui_url}/api/goal", _ll(16.0, 0.0))
        if c1 != 200 or not r1.get("ok"):
            raise RuntimeError(f"Leg 1 goal failed: {c1} {r1}")
        arr1 = node.wait_until(
            lambda m: m.get("state") == "ARRIVED" and m.get("arrival_prompt_pending") is True,
            timeout_s=50.0,
            desc="Leg 1 arrival at (16, 0)",
        )
        _, ui_arr1 = _http_json(f"{args.ui_url}/api/state")
        assert ui_arr1["mission"].get("arrival_prompt_pending") is True
        err1 = node.centroid_error((16.0, 0.0))

        # No-answer hold check (>= 12 s)
        node.spin_for(args.hold_wait_s)
        _, ui_hold = _http_json(f"{args.ui_url}/api/state")
        mh = ui_hold["mission"]
        hold_err = node.centroid_error((16.0, 0.0))
        if mh.get("state") != "ARRIVED" or mh.get("arrival_prompt_pending") is not True or mh.get("speed_mps", 1.0) > 1e-4:
            raise AssertionError(f"No-answer hold failed: {mh}")
        if hold_err > 0.35:
            raise AssertionError(f"Fleet drifted during unanswered hold: {hold_err:.3f}m")

        # Choice 1: add_waypoint -> chain route to (16.0, 16.0) starting from held (16.0, 0.0)
        ca, ra = _http_json(f"{args.ui_url}/api/arrival_action", {"action": "add_waypoint"})
        if ca != 200 or not ra.get("ok"):
            raise RuntimeError(f"add_waypoint action failed: {ca} {ra}")
        node.wait_until(lambda m: m.get("arrival_prompt_pending") is False, timeout_s=5.0, desc="prompt cleared after add_waypoint")

        # Preview should start near (16, 0)
        cp, rp = _http_json(f"{args.ui_url}/api/route/preview", {"waypoints": [_ll(16.0, 16.0)]})
        if cp != 200 or not rp.get("geofence_ok"):
            raise RuntimeError(f"Chained preview failed: {cp} {rp}")
        start_px = rp["path_enu"][0]
        chain_start_offset = math.hypot(start_px[0] - 16.0, start_px[1] - 0.0)
        if chain_start_offset > 0.5:
            raise AssertionError(f"Chained route did not start from hold (16,0): start={start_px}")

        cr, rr = _http_json(f"{args.ui_url}/api/route", {"waypoints": [_ll(16.0, 16.0)]})
        if cr != 200 or not rr.get("ok"):
            raise RuntimeError(f"Chained route failed: {cr} {rr}")
        arr2 = node.wait_until(
            lambda m: m.get("state") == "ARRIVED" and m.get("arrival_prompt_pending") is True and m.get("arrival_chained_count", 0) >= 1,
            timeout_s=50.0,
            desc="Chained leg arrival at (16, 16)",
        )
        err2 = node.centroid_error((16.0, 16.0))

        # Choice 2: return_home -> flies back to mission_home_enu ~ (0, 0)
        crh, rrh = _http_json(f"{args.ui_url}/api/arrival_action", {"action": "return_home"})
        if crh != 200 or not rrh.get("ok"):
            raise RuntimeError(f"return_home failed: {crh} {rrh}")
        arr3 = node.wait_until(
            lambda m: m.get("state") == "ARRIVED" and m.get("arrival_prompt_pending") is True and m.get("arrival_at_home") is True,
            timeout_s=65.0,
            desc="Return home arrival at (0, 0)",
        )
        err_home = node.centroid_error((0.0, 0.0))

        # Choice 3: finish -> transitions cleanly to IDLE while holding at (0, 0)
        cf, rf = _http_json(f"{args.ui_url}/api/arrival_action", {"action": "finish"})
        if cf != 200 or not rf.get("ok"):
            raise RuntimeError(f"finish failed: {cf} {rf}")
        fin = node.wait_until(
            lambda m: m.get("state") == "IDLE" and m.get("arrival_prompt_pending") is False,
            timeout_s=5.0,
            desc="Finish -> IDLE",
        )
        node.spin_for(5.0)
        _, ui_fin = _http_json(f"{args.ui_url}/api/state")
        if ui_fin["mission"].get("route_waypoints_latlon"):
            raise AssertionError(f"Route markers not cleared on finish: {ui_fin['mission']['route_waypoints_latlon']}")

        result = {
            "leg1_arrival": {"center_enu": arr1["center_world_enu"], "centroid_err_m": round(err1, 4), "prompt_pending": arr1["arrival_prompt_pending"]},
            "no_answer_hold": {
                "wait_s": args.hold_wait_s,
                "state": mh.get("state"),
                "prompt_pending": mh.get("arrival_prompt_pending"),
                "speed_mps": mh.get("speed_mps"),
                "centroid_err_m": round(hold_err, 4),
            },
            "add_waypoint_chain": {
                "chain_start_offset_from_hold_m": round(chain_start_offset, 4),
                "preview_dist_m": rp.get("total_distance_m"),
                "chained_count": arr2.get("arrival_chained_count"),
                "center_enu": arr2["center_world_enu"],
                "centroid_err_m": round(err2, 4),
            },
            "return_home": {
                "mission_home_enu": arr3.get("mission_home_enu"),
                "center_enu": arr3["center_world_enu"],
                "arrival_at_home": arr3.get("arrival_at_home"),
                "centroid_err_m": round(err_home, 4),
            },
            "finish": {
                "state": fin.get("state"),
                "prompt_pending": fin.get("arrival_prompt_pending"),
                "route_waypoints_cleared": not bool(ui_fin["mission"].get("route_waypoints_latlon")),
            },
            "min_sep_violations": node.min_sep_violations,
            "total_safety_violations": node.total_safety_violations,
        }
        Path(args.output).write_text(json.dumps(result, indent=2), encoding="utf-8")
        print("F1_ARRIVAL_DRIVER_OK", json.dumps(result, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
