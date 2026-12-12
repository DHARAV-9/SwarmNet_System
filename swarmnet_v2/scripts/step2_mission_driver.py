#!/usr/bin/env python3
"""In-container ROS2 driver for Step 2: command 20 m virtual-leader goal and log flight stats."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState


class Step2DriverNode(Node):
    """Set world ENU goal via /master/set_parameters and track mission progression."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step2_mission_driver")
        self.n_drones = n_drones
        self.mission_status: dict | None = None
        self.safety_status: dict | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.drone_positions: dict[int, tuple[float, float, float]] = {}
        self.travel_samples: list[dict] = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_state, did), 10)
        self.param_client = self.create_client(SetParameters, "/master/set_parameters")

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_safety(self, msg: String) -> None:
        self.safety_status = json.loads(msg.data)

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.targets = {
            int(t.drone_id): (float(t.x), float(t.y), float(t.z))
            for t in msg.targets
        }

    def _on_state(self, did: int, msg: DroneState) -> None:
        if msg.alive and msg.comms_healthy:
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if all(map(math.isfinite, pos)):
                self.drone_positions[did] = pos

    def set_world_goal(self, gx: float, gy: float, seq: int, timeout_s: float = 10.0) -> None:
        if not self.param_client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("/master/set_parameters unavailable")
        params = [
            Parameter(
                name="mission_goal_x",
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(gx)),
            ),
            Parameter(
                name="mission_goal_y",
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(gy)),
            ),
            Parameter(
                name="mission_goal_seq",
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(seq)),
            ),
        ]
        fut = self.param_client.call_async(SetParameters.Request(parameters=params))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_s)
        if not fut.done() or fut.exception() is not None:
            raise RuntimeError(f"SetParameters failed: {fut.exception() if fut.done() else 'timeout'}")
        failed = [r.reason for r in fut.result().results if not r.successful]
        if failed:
            raise RuntimeError(f"SetParameters rejected: {failed}")

    def fleet_centroid_xy(self) -> tuple[float, float] | None:
        if len(self.drone_positions) < self.n_drones:
            return None
        xs = [self.drone_positions[d][0] for d in range(1, self.n_drones + 1)]
        ys = [self.drone_positions[d][1] for d in range(1, self.n_drones + 1)]
        return sum(xs) / len(xs), sum(ys) / len(ys)

    def current_errors_m(self) -> list[float]:
        return [
            math.dist(self.drone_positions[did], tgt)
            for did, tgt in self.targets.items()
            if did in self.drone_positions
        ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--goal-x", type=float, default=20.0)
    parser.add_argument("--goal-y", type=float, default=0.0)
    parser.add_argument("--settle-s", type=float, default=3.0)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step2DriverNode(args.n_drones)
    try:
        t_start_mono = time.monotonic()
        t_start_wall = time.time()
        node.set_world_goal(args.goal_x, args.goal_y, seq=1)

        arrived_mono: float | None = None
        arrived_wall: float | None = None
        last_sample_mono = 0.0
        last_log_mono = 0.0
        deadline = t_start_mono + args.timeout

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            for _ in range(30):
                rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            st = node.mission_status or {}
            mstate = st.get("state")

            if now - last_sample_mono >= 0.1:
                last_sample_mono = now
                errs = node.current_errors_m()
                cen = node.fleet_centroid_xy()
                if errs and cen:
                    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
                    node.travel_samples.append({
                        "elapsed_s": round(now - t_start_mono, 3),
                        "state": mstate,
                        "leader_xy": st.get("center_world_enu"),
                        "speed_mps": st.get("speed_mps"),
                        "fleet_centroid_xy": [round(cen[0], 4), round(cen[1], 4)],
                        "formation_rms_m": round(rms, 4),
                        "max_drone_error_m": round(max(errs), 4),
                    })

            if mstate in ("HALTED_ERROR_TIMEOUT", "PAUSED_STALE", "CANCELLED", "REJECTED_GEOFENCE"):
                raise RuntimeError(f"Mission halted unexpectedly: {st}")

            if mstate == "ARRIVED" and arrived_mono is None:
                arrived_mono = now
                arrived_wall = time.time()
            elif mstate != "ARRIVED":
                arrived_mono = None

            if now - last_log_mono >= 2.0:
                last_log_mono = now
                cen = node.fleet_centroid_xy()
                print(
                    f"[step2] t={now - t_start_mono:.1f}s state={mstate} leader={st.get('center_world_enu')} "
                    f"speed={st.get('speed_mps')} centroid={[round(c, 2) for c in cen] if cen else None} "
                    f"max_err={st.get('max_drone_error_m')}",
                    flush=True,
                )

            if arrived_mono is not None and (now - arrived_mono) >= args.settle_s:
                break
        else:
            raise TimeoutError(f"Timed out waiting for ARRIVED at ({args.goal_x}, {args.goal_y}): {node.mission_status}")

        final_centroid = node.fleet_centroid_xy()
        final_errs = node.current_errors_m()
        centroid_err_m = math.dist(final_centroid, (args.goal_x, args.goal_y)) if final_centroid else float("nan")
        max_cross_track_m = max(abs(s["fleet_centroid_xy"][1]) for s in node.travel_samples) if node.travel_samples else float("nan")
        travel_rms_values = [s["formation_rms_m"] for s in node.travel_samples if s["state"] == "MOVING"]
        mean_travel_rms = sum(travel_rms_values) / len(travel_rms_values) if travel_rms_values else float("nan")
        peak_travel_rms = max(travel_rms_values) if travel_rms_values else float("nan")

        safety_cum = (node.safety_status or {}).get("cumulative", {})
        report = {
            "goal_world_enu": [args.goal_x, args.goal_y],
            "n_drones": args.n_drones,
            "start_wall_s": t_start_wall,
            "arrived_wall_s": arrived_wall,
            "arrival_duration_s": round(arrived_mono - t_start_mono, 3) if arrived_mono is not None else None,
            "final_fleet_centroid_xy": list(final_centroid) if final_centroid else None,
            "final_centroid_error_m": round(centroid_err_m, 4),
            "final_per_drone_max_error_m": round(max(final_errs), 4) if final_errs else None,
            "mean_travel_formation_rms_m": round(mean_travel_rms, 4),
            "peak_travel_formation_rms_m": round(peak_travel_rms, 4),
            "max_cross_track_y_m": round(max_cross_track_m, 4),
            "min_ever_separation_m": safety_cum.get("min_ever_separation_m"),
            "safety_violations": safety_cum.get("total_violations", 0),
            "final_mission_status": node.mission_status,
            "sample_count": len(node.travel_samples),
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP2_DRIVER_REPORT", json.dumps(report, indent=2), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
