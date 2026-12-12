#!/usr/bin/env python3
"""In-container ROS2 driver testing lead-drone selection (1 -> 3) and single-publisher invariant."""

from __future__ import annotations

import argparse
import json
from math import dist, hypot, isfinite
from pathlib import Path
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarmnet_msgs.msg import DesiredFormation, DroneState
from std_msgs.msg import String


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


class Step1LeadDriver(Node):
    """Verify single command publisher per drone and 1 -> 3 mid-hover lead-drone switch."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step1_lead_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.formation_targets: dict[int, tuple[float, float, float]] = {}
        self.drone_states: dict[int, tuple[float, DroneState]] = {}

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{did}/state",
                lambda msg, d=did: self._on_drone_state(d, msg),
                10,
            )

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.formation_targets = {
            int(t.drone_id): (float(t.x), float(t.y), float(t.z)) for t in msg.targets
        }

    def _on_drone_state(self, drone_id: int, msg: DroneState) -> None:
        self.drone_states[drone_id] = (time.monotonic(), msg)

    def wait_ready(self, base_url: str, timeout_s: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            all_healthy = (
                len(self.drone_states) == self.n_drones
                and all(
                    (now - ts) < 1.5 and st.alive and st.comms_healthy
                    for ts, st in self.drone_states.values()
                )
            )
            if self.mission_status is not None and len(self.formation_targets) == self.n_drones and all_healthy:
                try:
                    code, _ = _http_json(f"{base_url}/api/state", None, timeout_s=2.0)
                    if code == 200:
                        return
                except Exception:
                    pass
        raise TimeoutError(f"Timed out waiting for ready fleet telemetry + HTTP UI at {base_url}")

    def wait_lead(self, expected_lead: int, timeout_s: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.mission_status and self.mission_status.get("lead_drone_id") == expected_lead:
                return dict(self.mission_status)
        raise TimeoutError(f"Timed out waiting for lead_drone_id={expected_lead}, got {self.mission_status}")

    def check_publisher_counts(self) -> dict:
        """Verify exactly 1 publisher on /swarm/desired_formation and 1 setpoint stream per drone."""
        # Allow DDS graph discovery a brief moment to settle
        rclpy.spin_once(self, timeout_sec=0.05)
        desired_pubs = [
            f"{info.node_namespace.rstrip('/')}/{info.node_name}"
            for info in self.get_publishers_info_by_topic("/swarm/desired_formation")
        ]
        per_drone: dict[str, dict] = {}
        for did in range(1, self.n_drones + 1):
            raw_topic = f"/drone_{did}/mavros/bridge/setpoint_raw/local"
            pos_topic = f"/drone_{did}/mavros/bridge/setpoint_position/local"
            raw_pubs = [
                f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                for info in self.get_publishers_info_by_topic(raw_topic)
            ]
            pos_pubs = [
                f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                for info in self.get_publishers_info_by_topic(pos_topic)
            ]
            total = len(raw_pubs) + len(pos_pubs)
            if total != 1:
                raise AssertionError(
                    f"Drone {did} has {total} setpoint publishers (raw={raw_pubs}, pos={pos_pubs}); expected 1"
                )
            per_drone[str(did)] = {
                "setpoint_raw_publishers": raw_pubs,
                "setpoint_position_publishers": pos_pubs,
                "total": total,
            }
        if len(desired_pubs) != 1:
            raise AssertionError(f"/swarm/desired_formation publishers={desired_pubs}; expected 1")
        return {"desired_formation_publishers": desired_pubs, "per_drone": per_drone}

    def sample_window(self, duration_s: float, lead_id: int) -> dict:
        end = time.monotonic() + duration_s
        min_sep_3d = float("inf")
        min_sep_xy = float("inf")
        min_pair_3d: list[int] | None = None
        last_lead_err = None
        last_rms_err = None
        last_positions: dict[int, list[float]] = {}
        last_targets: dict[int, list[float]] = {}
        sample_count = 0

        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            pos: dict[int, tuple[float, float, float]] = {}
            for did in range(1, self.n_drones + 1):
                entry = self.drone_states.get(did)
                if entry is None:
                    continue
                st = entry[1]
                xyz = (float(st.x), float(st.y), float(st.z))
                if all(map(isfinite, xyz)):
                    pos[did] = xyz
            if len(pos) < self.n_drones:
                continue

            sample_count += 1
            for i in range(1, self.n_drones + 1):
                for j in range(i + 1, self.n_drones + 1):
                    d3 = dist(pos[i], pos[j])
                    d2 = hypot(pos[i][0] - pos[j][0], pos[i][1] - pos[j][1])
                    if d3 < min_sep_3d:
                        min_sep_3d = d3
                        min_pair_3d = [i, j]
                    if d2 < min_sep_xy:
                        min_sep_xy = d2

            tgts = dict(self.formation_targets)
            if len(tgts) == self.n_drones and lead_id in pos and lead_id in tgts:
                errs = [dist(pos[d], tgts[d]) for d in range(1, self.n_drones + 1)]
                last_rms_err = (sum(e * e for e in errs) / len(errs)) ** 0.5
                last_lead_err = dist(pos[lead_id], tgts[lead_id])
                last_positions = {d: list(pos[d]) for d in pos}
                last_targets = {d: list(tgts[d]) for d in tgts}

        if sample_count == 0:
            raise RuntimeError(f"Zero full-fleet telemetry samples collected during lead={lead_id} hold")
        return {
            "lead_id": lead_id,
            "duration_s": duration_s,
            "samples": sample_count,
            "min_sep_3d_m": min_sep_3d,
            "min_sep_xy_m": min_sep_xy,
            "min_pair_3d": min_pair_3d,
            "final_lead_error_m": last_lead_err,
            "final_fleet_rms_m": last_rms_err,
            "final_positions": last_positions,
            "final_targets": last_targets,
            "mission_status": self.mission_status,
        }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--map-url", default="http://127.0.0.1:8080")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step1LeadDriver(args.n_drones)
    try:
        node.wait_ready(args.map_url)
        pub_before = node.check_publisher_counts()
        print("[step1] Verified single publisher per drone before lead selection", flush=True)

        code1, resp1 = _http_json(f"{args.map_url}/api/lead", {"id": 1})
        assert code1 == 200 and resp1.get("ok"), f"POST /api/lead 1 failed: {code1} {resp1}"
        node.wait_lead(1)
        phase1 = node.sample_window(6.0, lead_id=1)
        pub_lead1 = node.check_publisher_counts()
        print(
            f"[step1] Lead 1 phase: min_sep_3d={phase1['min_sep_3d_m']:.3f}m "
            f"rms={phase1['final_fleet_rms_m']:.3f}m",
            flush=True,
        )

        code3, resp3 = _http_json(f"{args.map_url}/api/lead", {"id": 3})
        assert code3 == 200 and resp3.get("ok"), f"POST /api/lead 3 failed: {code3} {resp3}"
        node.wait_lead(3)
        phase3 = node.sample_window(12.0, lead_id=3)
        pub_lead3 = node.check_publisher_counts()
        print(
            f"[step1] Lead 3 phase: min_sep_3d={phase3['min_sep_3d_m']:.3f}m "
            f"lead_err={phase3['final_lead_error_m']:.3f}m rms={phase3['final_fleet_rms_m']:.3f}m",
            flush=True,
        )

        lead3_tgt = phase3["final_targets"]["3"]
        follower_dists_to_lead3 = [
            hypot(t[0] - lead3_tgt[0], t[1] - lead3_tgt[1])
            for did, t in phase3["final_targets"].items()
            if did != "3"
        ]
        assert phase1["min_sep_3d_m"] > 1.0, f"Lead 1 min_sep_3d={phase1['min_sep_3d_m']:.3f}m <= 1.0 m"
        assert phase3["min_sep_3d_m"] > 1.0, f"Lead 3 min_sep_3d={phase3['min_sep_3d_m']:.3f}m <= 1.0 m"
        assert phase3["final_lead_error_m"] < 0.6, f"Lead 3 error too large: {phase3['final_lead_error_m']}"
        assert min(follower_dists_to_lead3) >= 1.9, f"Followers not spaced around Lead 3: {follower_dists_to_lead3}"

        report = {
            "publisher_checks": {
                "before": pub_before,
                "lead_1": pub_lead1,
                "lead_3": pub_lead3,
            },
            "lead_1_response": resp1,
            "lead_3_response": resp3,
            "phase_lead_1": phase1,
            "phase_lead_3": phase3,
            "follower_slot_radii_around_lead_3_m": follower_dists_to_lead3,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"[step1] Wrote driver report to {args.output}", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
