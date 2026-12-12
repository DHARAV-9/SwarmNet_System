#!/usr/bin/env python3
"""In-container ROS2 driver flying Lead Drone 1 on a 20 m straight line for follower-tracking evaluation."""

from __future__ import annotations

import argparse
import json
from math import dist, hypot
from pathlib import Path
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_master.geo import WorldGeoReference


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 5.0) -> tuple[int, dict]:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        method="POST" if data is not None else "GET",
        headers={"Content-Type": "application/json"} if data is not None else {},
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


class Step3LeadTrackDriver(Node):
    """Select Lead Drone 1, fly 20 m East via /api/goal, and record synced tracking stats."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step3_lead_track_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.status_history: list[tuple[float, dict]] = []
        self.safety_events: list[dict] = []
        self.formation_targets: dict[int, tuple[float, float, float]] = {}
        self.drone_states: dict[int, tuple[float, DroneState]] = {}

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{did}/state",
                lambda msg, d=did: self._on_drone_state(d, msg),
                10,
            )

    def _on_status(self, msg: String) -> None:
        data = json.loads(msg.data)
        self.mission_status = data
        self.status_history.append((time.time(), data))

    def _on_safety(self, msg: String) -> None:
        self.safety_events.append(json.loads(msg.data))

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.formation_targets = {
            int(t.drone_id): (float(t.x), float(t.y), float(t.z)) for t in msg.targets
        }

    def _on_drone_state(self, drone_id: int, msg: DroneState) -> None:
        self.drone_states[drone_id] = (time.monotonic(), msg)

    def wait_until(self, predicate, timeout_s: float, desc: str) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for _ in range(15):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.mission_status is not None and predicate(self.mission_status):
                return dict(self.mission_status)
        raise TimeoutError(f"Timed out waiting for {desc}; last status={self.mission_status}")

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def min_sep_3d(self, active_ids: tuple[int, ...], max_skew_s: float = 0.04) -> tuple[float, float] | None:
        pts: dict[int, tuple[float, float, float]] = {}
        stamps: list[float] = []
        for did in active_ids:
            e = self.drone_states.get(did)
            if e is None:
                return None
            st = e[1]
            ts = float(st.timestamp)
            if ts <= 0.0:
                return None
            pts[did] = (float(st.x), float(st.y), float(st.z))
            stamps.append(ts)
        skew = max(stamps) - min(stamps)
        if skew > max_skew_s:
            return None
        best = float("inf")
        for i in range(len(active_ids)):
            for j in range(i + 1, len(active_ids)):
                best = min(best, dist(pts[active_ids[i]], pts[active_ids[j]]))
        return best, skew


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--distance-m", type=float, default=20.0)
    parser.add_argument("--map-url", default="http://127.0.0.1:18080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step3LeadTrackDriver(args.n_drones)
    try:
        st0 = node.wait_until(
            lambda s: isinstance(s.get("world_geo_origin"), dict)
            and len(node.drone_states) == args.n_drones
            and len(node.formation_targets) == args.n_drones,
            timeout_s=30.0,
            desc="ready world_geo_origin & full-fleet states",
        )
        o = st0["world_geo_origin"]
        ref = WorldGeoReference(o["lat0_deg"], o["lon0_deg"], o["alt0_m"])
        all_ids = tuple(range(1, args.n_drones + 1))

        code, resp = _http_json(f"{args.map_url}/api/lead", {"id": 1})
        assert code == 200 and resp.get("ok"), f"POST /api/lead 1 failed: {resp}"
        lead1 = node.wait_until(
            lambda s: s.get("lead_drone_id") == 1 and s.get("state") == "LEAD_HOLD",
            timeout_s=10.0,
            desc="lead_drone_id=1 LEAD_HOLD",
        )
        node.spin_for(7.0)
        lead1_settled = dict(node.mission_status or lead1)
        x0, y0 = lead1_settled["lead_commanded_enu"]
        gx, gy = x0 + args.distance_m, y0
        goal_lat, goal_lon, _ = ref.world_enu_to_latlon(gx, gy, 0.0)

        move_start_wall = time.time()
        move_start_mono = time.monotonic()
        hist_idx = len(node.status_history)
        c_g, r_g = _http_json(f"{args.map_url}/api/goal", {"lat": goal_lat, "lon": goal_lon})
        assert c_g == 200 and r_g.get("ok"), f"POST /api/goal 20m failed: {r_g}"

        min_sep = float("inf")
        sync_samples = 0
        max_skew = 0.0
        saw_moving = False
        deadline = time.monotonic() + 50.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            sep_res = node.min_sep_3d(all_ids, max_skew_s=0.04)
            if sep_res is not None:
                sync_samples += 1
                min_sep = min(min_sep, sep_res[0])
                max_skew = max(max_skew, sep_res[1])
            ms = node.mission_status or {}
            if ms.get("state") == "LEAD_MOVING_TO_GOAL":
                saw_moving = True
            cmd = ms.get("lead_commanded_enu") or [x0, y0]
            assert ms.get("lead_drone_id") == 1, f"Unexpected lead change: {ms}"
            if (
                saw_moving
                and ms.get("state") == "LEAD_HOLD"
                and ms.get("speed_mps", 1.0) == 0.0
                and hypot(cmd[0] - gx, cmd[1] - gy) < 0.3
            ):
                break
        else:
            raise TimeoutError(f"20m move did not complete within 50s: {node.mission_status}")
        arrival_wall = time.time()
        move_elapsed = time.monotonic() - move_start_mono

        node.spin_for(3.0)
        settle_end_wall = time.time()

        msgs = [(ts, m) for ts, m in node.status_history[hist_idx:] if m.get("lead_drone_id") == 1]
        max_speed = max(float(m.get("speed_mps", 0.0)) for _, m in msgs)
        max_accel = 0.0
        for idx in range(1, len(msgs)):
            t_prev, m_prev = msgs[idx - 1]
            t_cur, m_cur = msgs[idx]
            dt = max(t_cur - t_prev, 0.10)
            acc = abs(float(m_cur.get("speed_mps", 0.0)) - float(m_prev.get("speed_mps", 0.0))) / dt
            max_accel = max(max_accel, acc)

        d1 = node.drone_states[1][1]
        final_lead_err = hypot(float(d1.x) - gx, float(d1.y) - gy)
        min_sep_violations = [
            v
            for ev in node.safety_events
            for v in (ev.get("violations") or [])
            if v.get("kind") == "MIN_SEPARATION"
        ]
        assert not min_sep_violations, f"SafetyMonitor MIN_SEPARATION violations: {min_sep_violations[:5]}"
        assert sync_samples >= 50 and min_sep >= 1.2, f"Sync min sep failed: {min_sep} (samples={sync_samples})"
        assert max_speed <= 1.55 and max_accel <= 0.55, f"Limits exceeded: v={max_speed} a={max_accel}"
        assert final_lead_err <= 0.65, f"Lead 1 final arrival error too high: {final_lead_err}"

        report = {
            "distance_m": args.distance_m,
            "start_enu": [x0, y0],
            "goal_enu": [gx, gy],
            "move_start_wall_s": move_start_wall,
            "arrival_wall_s": arrival_wall,
            "settle_end_wall_s": settle_end_wall,
            "move_elapsed_s": move_elapsed,
            "max_cmd_speed_mps": max_speed,
            "max_cmd_accel_mps2": max_accel,
            "final_lead_error_m": final_lead_err,
            "sync_min_sep_3d_m": min_sep,
            "sync_samples": sync_samples,
            "max_sync_skew_s": max_skew,
            "safety_min_sep_violations": len(min_sep_violations),
            "mission_status": node.mission_status,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(
            f"[step3] 20m move completed in {move_elapsed:.2f}s max_v={max_speed:.3f}m/s "
            f"max_a={max_accel:.3f}m/s^2 sync_min_sep={min_sep:.3f}m final_err={final_lead_err:.3f}m",
            flush=True,
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
