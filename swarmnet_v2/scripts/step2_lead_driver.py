#!/usr/bin/env python3
"""In-container ROS2 driver testing lead click-to-go, geofence, 0.5s deadman teleop, and stale-lead freeze."""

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

KILL_REQ = Path("/evidence/.step2_kill_request")
KILL_DONE = Path("/evidence/.step2_kill_done")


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


class Step2LeadDriver(Node):
    """Drive lead click-to-go, geofence rejection, teleop deadman, and stale-lead observation."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step2_lead_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.status_history: list[tuple[float, dict]] = []
        self.health_payload: dict | None = None
        self.safety_events: list[dict] = []
        self.formation_targets: dict[int, tuple[float, float, float]] = {}
        self.drone_states: dict[int, tuple[float, DroneState]] = {}

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/fleet_health", self._on_health, latched)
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

    def _on_health(self, msg: String) -> None:
        self.health_payload = json.loads(msg.data)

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
            rclpy.spin_once(self, timeout_sec=0.05)

    def min_sep_3d(self, active_ids: tuple[int, ...], max_skew_s: float = 0.04) -> tuple[float, float] | None:
        """Compute 3D pairwise min separation only when all DroneState timestamps lie within <= max_skew_s."""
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
    parser.add_argument("--map-url", default="http://127.0.0.1:18080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step2LeadDriver(args.n_drones)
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

        # Select Lead Drone 1
        code, resp = _http_json(f"{args.map_url}/api/lead", {"id": 1})
        assert code == 200 and resp.get("ok"), f"Failed to select lead 1: {resp}"
        lead1_init = node.wait_until(
            lambda s: s.get("lead_drone_id") == 1 and s.get("state") == "LEAD_HOLD",
            timeout_s=10.0,
            desc="lead_drone_id=1 LEAD_HOLD",
        )
        # Allow rearrange transition to settle (6s), then record a 5s stationary LEAD_HOLD hover window
        node.spin_for(6.0)
        hover_start_wall = time.time()
        node.spin_for(5.0)
        hover_end_wall = time.time()
        lead1_hover_st = dict(node.mission_status or lead1_init)

        # Case A: Click-to-go (+8.0 m East) for Lead Drone 1 with 1.5 m/s, 0.4 m/s^2 limits & >=1.2 m sep
        x0, y0 = lead1_hover_st["lead_commanded_enu"]
        gx, gy = x0 + 8.0, y0
        goal_lat, goal_lon, _ = ref.world_enu_to_latlon(gx, gy, 0.0)
        code_g, resp_g = _http_json(f"{args.map_url}/api/goal", {"lat": goal_lat, "lon": goal_lon})
        assert code_g == 200 and resp_g.get("ok"), f"Goal failed: {resp_g}"

        hist_start = len(node.status_history)
        goal_start_mono = time.monotonic()
        min_sep_goal = float("inf")
        sync_sep_samples = 0
        max_sync_skew = 0.0
        saw_moving = False
        deadline = time.monotonic() + 35.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            ms = node.mission_status or {}
            sep_res = node.min_sep_3d(all_ids, max_skew_s=0.04)
            if sep_res is not None:
                sep_m, skew_s = sep_res
                sync_sep_samples += 1
                max_sync_skew = max(max_sync_skew, skew_s)
                min_sep_goal = min(min_sep_goal, sep_m)
            if ms.get("state") == "LEAD_MOVING_TO_GOAL":
                saw_moving = True
            cmd = ms.get("lead_commanded_enu") or [x0, y0]
            assert ms.get("lead_drone_id") == 1, f"Lead changed unexpectedly during goal: {ms}"
            if (
                saw_moving
                and ms.get("state") == "LEAD_HOLD"
                and ms.get("speed_mps", 1.0) == 0.0
                and hypot(cmd[0] - gx, cmd[1] - gy) < 0.3
            ):
                break
        else:
            raise TimeoutError(f"Lead 1 click-to-go +8m did not finish cleanly: {node.mission_status}")
        goal_elapsed = time.monotonic() - goal_start_mono

        # Measure commanded speed ceiling and acceleration bound across recorded status samples
        goal_msgs = [
            (ts, m) for ts, m in node.status_history[hist_start:]
            if m.get("lead_drone_id") == 1
        ]
        max_cmd_speed = max(float(m.get("speed_mps", 0.0)) for _, m in goal_msgs)
        max_cmd_accel = 0.0
        for idx in range(1, len(goal_msgs)):
            t_prev, m_prev = goal_msgs[idx - 1]
            t_cur, m_cur = goal_msgs[idx]
            dt = max(t_cur - t_prev, 0.10)
            accel = abs(float(m_cur.get("speed_mps", 0.0)) - float(m_prev.get("speed_mps", 0.0))) / dt
            max_cmd_accel = max(max_cmd_accel, accel)
        lead1_pos = node.drone_states[1][1]
        lead1_goal_err = hypot(float(lead1_pos.x) - gx, float(lead1_pos.y) - gy)
        node.spin_for(1.5)
        assert sync_sep_samples >= 20, f"Too few synchronized separation samples (<=0.04s): {sync_sep_samples}"
        assert max_cmd_speed <= 1.55, f"Commanded speed exceeded 1.5 m/s limit: {max_cmd_speed}"
        assert max_cmd_accel <= 0.55, f"Commanded accel exceeded 0.4 m/s^2 limit: {max_cmd_accel}"
        assert lead1_goal_err <= 0.65, f"Lead 1 did not converge to click-to-go target: err={lead1_goal_err}"
        assert min_sep_goal >= 1.2, f"Synchronized min separation < 1.2 m during click-to-go: {min_sep_goal}"
        print(
            f"[step2] Case A CLICK_TO_GO verified: moved=8.0m in {goal_elapsed:.2f}s "
            f"max_spd={max_cmd_speed:.3f}m/s max_acc={max_cmd_accel:.3f}m/s^2 "
            f"err={lead1_goal_err:.3f}m sync_min_sep={min_sep_goal:.3f}m (samples={sync_sep_samples} max_skew={max_sync_skew:.4f}s)",
            flush=True,
        )

        # Case B: 150 m Geofence rejection (both far 200m goal and edge 149m goal whose followers exceed 150m)
        far_lat, far_lon, _ = ref.world_enu_to_latlon(200.0, 0.0, 0.0)
        _http_json(f"{args.map_url}/api/goal", {"lat": far_lat, "lon": far_lon})
        rej200 = node.wait_until(
            lambda s: s.get("state") == "REJECTED_GEOFENCE",
            timeout_s=10.0,
            desc="REJECTED_GEOFENCE for 200m goal",
        )
        # Reset reject banner with cancel, then verify 149m + 2m follower slot (>150m) also rejects cleanly
        _http_json(f"{args.map_url}/api/cancel", {})
        node.wait_until(lambda s: s.get("state") == "LEAD_HOLD", timeout_s=5.0, desc="reset to LEAD_HOLD")
        edge_lat, edge_lon, _ = ref.world_enu_to_latlon(149.0, 0.0, 0.0)
        _http_json(f"{args.map_url}/api/goal", {"lat": edge_lat, "lon": edge_lon})
        rej149 = node.wait_until(
            lambda s: s.get("state") == "REJECTED_GEOFENCE",
            timeout_s=10.0,
            desc="REJECTED_GEOFENCE for 149m goal",
        )
        _http_json(f"{args.map_url}/api/cancel", {})
        node.wait_until(lambda s: s.get("state") == "LEAD_HOLD", timeout_s=5.0, desc="reset before teleop")
        print(f"[step2] Case B GEOFENCE verified: 200m={rej200['reason']} | 149m={rej149['reason']}", flush=True)

        # Case C: Teleop (0, +1.2 m/s North at 150ms interval for 3.6s) then abrupt silence -> 0.5s deadman stop
        tele_start_pos = (float(node.drone_states[1][1].x), float(node.drone_states[1][1].y))
        tele_until = time.monotonic() + 3.6
        last_post_wall = 0.0
        min_sep_teleop = float("inf")
        tele_sync_samples = 0
        tele_hist_start = len(node.status_history)
        while time.monotonic() < tele_until:
            c_t, r_t = _http_json(f"{args.map_url}/api/teleop", {"vx": 0.0, "vy": 1.2})
            assert c_t == 200 and r_t.get("ok"), f"Teleop HTTP failed: {r_t}"
            last_post_wall = time.time()
            tick_end = time.monotonic() + 0.15
            while time.monotonic() < tick_end:
                rclpy.spin_once(node, timeout_sec=0.005)
                sep_t = node.min_sep_3d(all_ids, max_skew_s=0.04)
                if sep_t is not None:
                    tele_sync_samples += 1
                    min_sep_teleop = min(min_sep_teleop, sep_t[0])

        deadman_check_start = time.time()
        saw_teleop = any(
            m.get("state") == "LEAD_TELEOP" for ts, m in node.status_history if ts >= deadman_check_start - 4.0
        )
        assert saw_teleop, "Never observed LEAD_TELEOP state during active teleop"

        decel_latency_s = None
        prev_spd = None
        stop_wall = None
        deadline = time.monotonic() + 6.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            sep_t = node.min_sep_3d(all_ids, max_skew_s=0.04)
            if sep_t is not None:
                tele_sync_samples += 1
                min_sep_teleop = min(min_sep_teleop, sep_t[0])
            ms = node.mission_status or {}
            spd = float(ms.get("speed_mps", 0.0))
            now_w = time.time()
            if prev_spd is not None and decel_latency_s is None and (now_w - last_post_wall) > 0.25 and spd < prev_spd - 0.025:
                decel_latency_s = now_w - last_post_wall
            prev_spd = spd
            if ms.get("state") == "LEAD_DEADMAN_STOPPED" and spd == 0.0:
                stop_wall = now_w
                break
        if stop_wall is None:
            raise TimeoutError(f"Deadman stop did not engage cleanly: {node.mission_status}")
        deadman_full_stop_s = stop_wall - last_post_wall

        tele_msgs = [
            (ts, m) for ts, m in node.status_history[tele_hist_start:]
            if m.get("lead_drone_id") == 1
        ]
        max_tele_accel = 0.0
        for idx in range(1, len(tele_msgs)):
            t_prev, m_prev = tele_msgs[idx - 1]
            t_cur, m_cur = tele_msgs[idx]
            dt = max(t_cur - t_prev, 0.10)
            acc = abs(float(m_cur.get("speed_mps", 0.0)) - float(m_prev.get("speed_mps", 0.0))) / dt
            max_tele_accel = max(max_tele_accel, acc)

        node.spin_for(1.5)
        tele_end_pos = (float(node.drone_states[1][1].x), float(node.drone_states[1][1].y))
        north_moved_m = tele_end_pos[1] - tele_start_pos[1]
        node.spin_for(1.0)
        tele_settled_pos = (float(node.drone_states[1][1].x), float(node.drone_states[1][1].y))
        post_stop_drift_m = hypot(tele_settled_pos[0] - tele_end_pos[0], tele_settled_pos[1] - tele_end_pos[1])
        assert north_moved_m >= 1.5, f"Lead drone moved too little during teleop: {north_moved_m:.3f}m"
        assert max_tele_accel <= 0.55, f"Teleop accel exceeded 0.4 m/s^2 limit: {max_tele_accel}"
        assert decel_latency_s is not None and decel_latency_s <= 0.85, f"Deadman decel trigger too slow: {decel_latency_s}"
        assert deadman_full_stop_s <= 4.5, f"Deadman full stop took too long: {deadman_full_stop_s:.3f}s"
        assert post_stop_drift_m <= 0.25, f"Lead drifted after deadman stop: {post_stop_drift_m:.3f}m"
        assert tele_sync_samples >= 20 and min_sep_teleop >= 1.2, (
            f"Teleop sync min_sep violated: {min_sep_teleop} (samples={tele_sync_samples})"
        )
        print(
            f"[step2] Case C TELEOP_DEADMAN verified: north_moved={north_moved_m:.3f}m "
            f"max_acc={max_tele_accel:.3f}m/s^2 decel_latency={decel_latency_s:.3f}s "
            f"full_stop={deadman_full_stop_s:.3f}s sync_min_sep={min_sep_teleop:.3f}m",
            flush=True,
        )

        # Case D: Kill Lead Drone 1 PX4 instance -> stale-lead freeze + report, ZERO auto-promotion
        pre_kill_cmd = list((node.mission_status or {}).get("lead_commanded_enu") or [])
        KILL_REQ.write_text(json.dumps({"drone_id": 1, "requested_wall_s": time.time()}), encoding="utf-8")
        t_wait_kill = time.monotonic() + 20.0
        while not KILL_DONE.exists():
            if time.monotonic() > t_wait_kill:
                raise TimeoutError("Timed out waiting for host SIGKILL on PX4 instance 0")
            rclpy.spin_once(node, timeout_sec=0.05)
        kill_wall_s = float(json.loads(KILL_DONE.read_text(encoding="utf-8"))["kill_wall_s"])

        hist_kill_idx = len(node.status_history)
        stale_st = node.wait_until(
            lambda s: s.get("state") == "LEAD_STALE_FROZEN" and s.get("lead_drone_state") == "LEAD_STALE_FROZEN",
            timeout_s=8.0,
            desc="LEAD_STALE_FROZEN after killing lead PX4",
        )
        detect_latency_s = time.time() - kill_wall_s
        assert stale_st.get("lead_drone_id") == 1, f"Auto-promotion occurred! lead_drone_id={stale_st.get('lead_drone_id')}"
        assert stale_st.get("speed_mps") == 0.0

        # Observe 4.0 s after stale detection: verify targets & lead_drone_id stay completely frozen
        frozen_targets = dict(node.formation_targets)
        frozen_cmd = list(stale_st["lead_commanded_enu"])
        obs_end = time.monotonic() + 4.0
        max_target_drift_m = 0.0
        while time.monotonic() < obs_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            ms = node.mission_status or {}
            assert ms.get("lead_drone_id") == 1, f"Auto-promoted later to {ms.get('lead_drone_id')}"
            assert ms.get("state") == "LEAD_STALE_FROZEN", f"State left LEAD_STALE_FROZEN: {ms}"
            for did, tgt in node.formation_targets.items():
                if did in frozen_targets:
                    max_target_drift_m = max(max_target_drift_m, dist(tgt, frozen_targets[did]))

        health_states = (node.health_payload or {}).get("states") or {}
        assert health_states.get("1") == "LOST", f"Expected drone 1 LOST in health: {health_states}"
        for did in ("2", "3", "4", "5"):
            assert health_states.get(did) == "HEALTHY", f"Expected follower {did} HEALTHY: {health_states}"
        assert max_target_drift_m < 0.01, f"Targets drifted after stale-lead freeze: {max_target_drift_m}"
        assert all(m.get("lead_drone_id") == 1 for _, m in node.status_history[hist_kill_idx:])

        print(
            f"[step2] Case D STALE_LEAD_FROZEN verified: detect={detect_latency_s:.3f}s "
            f"lead_id=1 (no auto-promotion) max_target_drift={max_target_drift_m:.5f}m reason={stale_st['reason']}",
            flush=True,
        )

        safety_min_sep_violations = [
            v
            for ev in node.safety_events
            for v in (ev.get("violations") or [])
            if v.get("kind") == "MIN_SEPARATION"
        ]
        assert not safety_min_sep_violations, (
            f"SafetyMonitor recorded MIN_SEPARATION violations: {safety_min_sep_violations[:5]}"
        )

        report = {
            "hover_window": {
                "start_wall_s": hover_start_wall,
                "end_wall_s": hover_end_wall,
                "lead_drone_id": 1,
            },
            "safety_min_sep_violations": len(safety_min_sep_violations),
            "click_to_go": {
                "start_enu": [x0, y0],
                "goal_enu": [gx, gy],
                "elapsed_s": goal_elapsed,
                "max_cmd_speed_mps": max_cmd_speed,
                "max_cmd_accel_mps2": max_cmd_accel,
                "final_lead_error_m": lead1_goal_err,
                "sync_min_sep_3d_m": min_sep_goal,
                "sync_samples": sync_sep_samples,
                "max_sync_skew_s": max_sync_skew,
            },
            "geofence": {
                "goal_200m": {"state": rej200["state"], "reason": rej200["reason"]},
                "goal_149m": {"state": rej149["state"], "reason": rej149["reason"]},
            },
            "teleop_deadman": {
                "north_moved_m": north_moved_m,
                "max_cmd_accel_mps2": max_tele_accel,
                "decel_start_latency_s": decel_latency_s,
                "deadman_full_stop_s": deadman_full_stop_s,
                "post_stop_drift_m": post_stop_drift_m,
                "sync_min_sep_3d_m": min_sep_teleop,
                "sync_samples": tele_sync_samples,
            },
            "stale_lead_freeze": {
                "kill_wall_s": kill_wall_s,
                "detect_latency_s": detect_latency_s,
                "pre_kill_cmd_enu": pre_kill_cmd,
                "frozen_cmd_enu": frozen_cmd,
                "lead_drone_id_after_kill": stale_st["lead_drone_id"],
                "auto_promoted": False,
                "state": stale_st["state"],
                "reason": stale_st["reason"],
                "max_target_drift_m": max_target_drift_m,
                "health_states": health_states,
            },
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"[step2] Wrote driver report to {args.output}", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
