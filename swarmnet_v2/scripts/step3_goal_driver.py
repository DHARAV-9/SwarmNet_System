#!/usr/bin/env python3
"""In-container ROS2 driver testing /swarm/goal geofence rejection, cancel, and stale-drone halt."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from swarmnet_master.geo import WorldGeoReference

KILL_REQ = Path("/evidence/.step3_kill_request")
KILL_DONE = Path("/evidence/.step3_kill_done")


class Step3GoalDriver(Node):
    """Drive /swarm/goal, /swarm/cancel and monitor /swarm/mission_status."""

    def __init__(self) -> None:
        super().__init__("step3_goal_driver")
        self.mission_status: dict | None = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.goal_pub = self.create_publisher(NavSatFix, "/swarm/goal", 10)
        self.cancel_client = self.create_client(Trigger, "/swarm/cancel")

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def spin_for(self, duration_s: float) -> None:
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(20):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and predicate(self.mission_status):
                return self.mission_status
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")

    def publish_goal_latlon(self, lat_deg: float, lon_deg: float) -> None:
        msg = NavSatFix()
        msg.latitude = float(lat_deg)
        msg.longitude = float(lon_deg)
        msg.altitude = float("nan")
        self.goal_pub.publish(msg)

    def call_cancel(self) -> str:
        if not self.cancel_client.wait_for_service(timeout_sec=5.0):
            raise TimeoutError("/swarm/cancel service unavailable")
        fut = self.cancel_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if not fut.done() or fut.exception() is not None:
            raise RuntimeError(f"/swarm/cancel failed: {fut.exception() if fut.done() else 'timeout'}")
        return fut.result().message


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kill-drone-id", type=int, default=3)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step3GoalDriver()
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict),
            timeout_s=20.0,
            desc="world_geo_origin in /swarm/mission_status",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])

        # 1) Geofence rejection (200 m > 150 m)
        far_lat, far_lon, _ = ref.world_enu_to_latlon(200.0, 0.0, 0.0)
        node.publish_goal_latlon(far_lat, far_lon)
        rej = node.wait_until(
            lambda s: s.get("state") == "REJECTED_GEOFENCE",
            timeout_s=10.0,
            desc="REJECTED_GEOFENCE",
        )
        print(f"[step3] Case 1 GEOFENCE_REJECT verified: {rej['reason']}", flush=True)

        # 2) Valid lat/lon goal (25 m, 10 m) -> move >= 4 m -> Cancel via /swarm/cancel
        lat1, lon1, _ = ref.world_enu_to_latlon(25.0, 10.0, 0.0)
        node.publish_goal_latlon(lat1, lon1)
        node.wait_until(
            lambda s: s.get("state") == "MOVING" and math.hypot(*(s.get("center_world_enu") or [0.0, 0.0])) >= 4.0,
            timeout_s=20.0,
            desc="MOVING >= 4 m toward goal 1",
        )
        center_at_cancel = list(node.mission_status["center_world_enu"])
        cancel_wall = time.time()
        cancel_resp = node.call_cancel()
        cancelled = node.wait_until(
            lambda s: s.get("state") == "CANCELLED" and float(s.get("speed_mps", 1.0)) == 0.0,
            timeout_s=10.0,
            desc="CANCELLED stop",
        )
        center_after_cancel = list(cancelled["center_world_enu"])
        node.spin_for(2.0)
        center_after_hold = list(node.mission_status["center_world_enu"])
        assert math.dist(center_after_cancel, center_after_hold) < 1e-3, "Leader drifted after CANCELLED"
        assert math.dist(center_after_cancel, (25.0, 10.0)) > 5.0, "Leader should not reach cancelled goal"
        print(
            f"[step3] Case 2 CANCEL verified: at_cancel={center_at_cancel} stopped={center_after_cancel} resp={cancel_resp}",
            flush=True,
        )

        # 3) Resume mission (45 m, 0 m) -> kill PX4 instance mid-flight -> PAUSED_STALE halt
        lat2, lon2, _ = ref.world_enu_to_latlon(45.0, 0.0, 0.0)
        node.publish_goal_latlon(lat2, lon2)
        node.wait_until(
            lambda s: s.get("state") == "MOVING" and float(s.get("speed_mps", 0.0)) >= 0.8,
            timeout_s=15.0,
            desc="MOVING >= 0.8 m/s toward goal 2",
        )
        KILL_REQ.write_text(json.dumps({"drone_id": args.kill_drone_id}), encoding="utf-8")
        halted = node.wait_until(
            lambda s: s.get("state") == "PAUSED_STALE" and float(s.get("speed_mps", 1.0)) == 0.0,
            timeout_s=15.0,
            desc="PAUSED_STALE halt after PX4 kill",
        )
        halt_wall = float(halted["wall_time_s"])
        for _ in range(20):
            if KILL_DONE.is_file():
                break
            time.sleep(0.05)
        kill_meta = json.loads(KILL_DONE.read_text(encoding="utf-8")) if KILL_DONE.is_file() else {}
        kill_wall = kill_meta.get("kill_wall_s")
        center_at_stale = list(halted["center_world_enu"])
        node.spin_for(2.5)
        center_after_stale_hold = list(node.mission_status["center_world_enu"])
        assert math.dist(center_at_stale, center_after_stale_hold) < 1e-3, "Leader crept after PAUSED_STALE"

        report = {
            "world_geo_origin": o,
            "geofence_rejection": {
                "goal_latlon": [far_lat, far_lon],
                "state": rej["state"],
                "reason": rej["reason"],
            },
            "cancel_demo": {
                "goal_latlon": [lat1, lon1],
                "cancel_wall_s": cancel_wall,
                "center_at_cancel": center_at_cancel,
                "center_stopped": center_after_cancel,
                "center_after_2s_hold": center_after_hold,
                "service_message": cancel_resp,
                "state": cancelled["state"],
            },
            "stale_halt_demo": {
                "goal_latlon": [lat2, lon2],
                "killed_drone_id": args.kill_drone_id,
                "kill_wall_s": kill_wall,
                "halt_wall_s": halt_wall,
                "detection_latency_s": round(halt_wall - kill_wall, 3) if kill_wall else None,
                "center_at_halt": center_at_stale,
                "center_after_hold": center_after_stale_hold,
                "state": halted["state"],
                "reason": halted["reason"],
            },
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP3_DRIVER_REPORT", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
