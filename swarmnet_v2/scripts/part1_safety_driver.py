#!/usr/bin/env python3
"""Drive calm hover -> deliberate close approach (spacing 0.85 m) -> recovery hover."""

from __future__ import annotations

import argparse
import json
from math import dist, isfinite
from pathlib import Path
import sys
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState


class SafetyDriver(Node):
    """Exercise SafetyMonitor separation and velocity checks against live PX4 flight."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("part1_safety_driver")
        self.n_drones = n_drones
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.states: dict[int, tuple[float, DroneState]] = {}
        self.safety_payloads: list[dict] = []

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, qos)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, qos)
        for drone_id in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self._on_state(did, msg),
                10,
            )
        self.param_client = self.create_client(SetParameters, "/master/set_parameters")

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.targets = {
            int(t.drone_id): (float(t.x), float(t.y), float(t.z))
            for t in msg.targets
        }

    def _on_safety(self, msg: String) -> None:
        self.safety_payloads.append(json.loads(msg.data))

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        self.states[drone_id] = (time.monotonic(), msg)

    def _spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def max_target_error(self) -> float | None:
        now = time.monotonic()
        if len(self.targets) < self.n_drones:
            return None
        errors: list[float] = []
        for did in range(1, self.n_drones + 1):
            entry = self.states.get(did)
            target = self.targets.get(did)
            if entry is None or target is None or (now - entry[0]) > 2.0:
                return None
            msg = entry[1]
            if not (msg.alive and msg.comms_healthy):
                return None
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if not all(map(isfinite, pos)):
                return None
            errors.append(dist(pos, target))
        return max(errors)

    def wait_converged(self, tolerance_m: float, stable_s: float, timeout_s: float, label: str) -> None:
        deadline = time.monotonic() + timeout_s
        stable_since: float | None = None
        last_log = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            err = self.max_target_error()
            if err is not None and err <= tolerance_m:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= stable_s:
                    print(f"[{label}] converged max_err={err:.3f}m", flush=True)
                    return
            else:
                stable_since = None
            if now - last_log >= 2.0:
                print(
                    f"[{label}] max_err={f'{err:.3f}m' if err is not None else 'NaN'}",
                    flush=True,
                )
                last_log = now
        raise TimeoutError(f"Timed out waiting for {label} (max_err={self.max_target_error()})")

    def set_float_params(self, updates: dict[str, float], timeout_s: float = 15.0) -> None:
        if not self.param_client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("/master/set_parameters service unavailable")
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name=name,
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(value),
                ),
            )
            for name, value in updates.items()
        ]
        fut = self.param_client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            raise TimeoutError(f"Timed out setting {updates}")
        res = fut.result()
        if not res.results or not all(r.successful for r in res.results):
            raise RuntimeError(f"Master rejected {updates}: {[r.reason for r in res.results]}")
        print(f"[params] updated /master -> {updates}", flush=True)

    def _latest_cumulative(self) -> dict:
        if not self.safety_payloads:
            return {"total_violations": 0, "separation_violation_count": 0, "velocity_violation_count": 0}
        return dict(self.safety_payloads[-1]["cumulative"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--calm-hold-s", type=float, default=8.0)
    parser.add_argument("--close-spacing-m", type=float, default=0.85)
    parser.add_argument("--close-hold-s", type=float, default=6.0)
    parser.add_argument("--recovery-hold-s", type=float, default=8.0)
    parser.add_argument("--tight-max-speed-mps", type=float, default=0.75)
    parser.add_argument("--output", default="/evidence/part1_step3_events.json")
    args = parser.parse_args()

    rclpy.init()
    node = SafetyDriver(args.n_drones)
    try:
        # 1. Calm baseline hold at spacing=2.0 m
        node.wait_converged(0.40, 2.0, 30.0, "calm_init")
        node._spin_for(0.25)
        calm_start = time.time()
        calm_counts_start = node._latest_cumulative()
        node._spin_for(args.calm_hold_s)
        node._spin_for(0.25)
        calm_end = time.time()
        calm_counts_end = node._latest_cumulative()

        # 2. Deliberate close approach: shrink spacing to 0.85 m (< 1.2 m limit) and set tight speed limit
        node.set_float_params({"max_speed_mps": args.tight_max_speed_mps})
        node._spin_for(0.2)
        close_start = time.time()
        close_counts_start = node._latest_cumulative()
        node.set_float_params({"spacing_m": args.close_spacing_m})
        node.wait_converged(0.45, 1.5, 30.0, "close_approach")
        node._spin_for(args.close_hold_s)
        node._spin_for(0.25)
        close_end = time.time()
        close_counts_end = node._latest_cumulative()

        # 3. Restore spacing to 2.0 m and speed limit to 3.0 m/s, verify clean recovery hold
        node.set_float_params({"spacing_m": 2.0, "max_speed_mps": 3.0})
        node.wait_converged(0.40, 2.0, 30.0, "recovery_init")
        node._spin_for(0.25)
        rec_start = time.time()
        rec_counts_start = node._latest_cumulative()
        node._spin_for(args.recovery_hold_s)
        node._spin_for(0.25)
        rec_end = time.time()
        rec_counts_end = node._latest_cumulative()

        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        report = {
            "n_drones": args.n_drones,
            "close_spacing_m": args.close_spacing_m,
            "latest_safety_status": node.safety_payloads[-1] if node.safety_payloads else None,
            "phases": [
                {
                    "name": "calm_hover",
                    "start_wall_s": calm_start,
                    "end_wall_s": calm_end,
                    "violations_delta": calm_counts_end["total_violations"] - calm_counts_start["total_violations"],
                    "separation_violations_delta": (
                        calm_counts_end["separation_violation_count"] - calm_counts_start["separation_violation_count"]
                    ),
                    "velocity_violations_delta": (
                        calm_counts_end["velocity_violation_count"] - calm_counts_start["velocity_violation_count"]
                    ),
                },
                {
                    "name": "close_approach",
                    "start_wall_s": close_start,
                    "end_wall_s": close_end,
                    "violations_delta": close_counts_end["total_violations"] - close_counts_start["total_violations"],
                    "separation_violations_delta": (
                        close_counts_end["separation_violation_count"] - close_counts_start["separation_violation_count"]
                    ),
                    "velocity_violations_delta": (
                        close_counts_end["velocity_violation_count"] - close_counts_start["velocity_violation_count"]
                    ),
                },
                {
                    "name": "recovery_hold",
                    "start_wall_s": rec_start,
                    "end_wall_s": rec_end,
                    "violations_delta": rec_counts_end["total_violations"] - rec_counts_start["total_violations"],
                    "separation_violations_delta": (
                        rec_counts_end["separation_violation_count"] - rec_counts_start["separation_violation_count"]
                    ),
                    "velocity_violations_delta": (
                        rec_counts_end["velocity_violation_count"] - rec_counts_start["velocity_violation_count"]
                    ),
                },
            ],
        }
        out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(
            f"SAFETY_TEST_COMPLETE close_sep_violations={report['phases'][1]['separation_violations_delta']} "
            f"close_vel_violations={report['phases'][1]['velocity_violations_delta']}",
            flush=True,
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
