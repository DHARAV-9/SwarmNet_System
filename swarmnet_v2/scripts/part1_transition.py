#!/usr/bin/env python3
"""Drive a live N-drone grid -> V -> circle preset transition via /master parameters."""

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
from swarmnet_msgs.msg import DesiredFormation, DroneState

PRESET_CODES = {"grid": 0, "v": 1, "circle": 2, "line": 3}


class TransitionDriver(Node):
    """Switch /master formation presets and wait for convergence using real telemetry."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("part1_transition_driver")
        self.n_drones = n_drones
        self.formation_type: int | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.states: dict[int, tuple[float, DroneState]] = {}

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, qos)
        for drone_id in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self._on_state(did, msg),
                10,
            )
        self.param_client = self.create_client(SetParameters, "/master/set_parameters")

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.formation_type = int(msg.formation_type)
        updated: dict[int, tuple[float, float, float]] = {}
        for target in msg.targets:
            updated[int(target.drone_id)] = (float(target.x), float(target.y), float(target.z))
        self.targets = updated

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
        for drone_id in range(1, self.n_drones + 1):
            entry = self.states.get(drone_id)
            target = self.targets.get(drone_id)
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

    def wait_converged(
        self,
        expected_code: int,
        tolerance_m: float,
        stable_s: float,
        timeout_s: float,
        label: str,
    ) -> None:
        deadline = time.monotonic() + timeout_s
        stable_since: float | None = None
        last_log = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            err = self.max_target_error()
            ready = self.formation_type == expected_code and err is not None and err <= tolerance_m
            if ready:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= stable_s:
                    print(f"[{label}] converged ftype={self.formation_type} max_err={err:.3f}m", flush=True)
                    return
            else:
                stable_since = None
            if now - last_log >= 2.0:
                print(
                    f"[{label}] ftype={self.formation_type} max_err={f'{err:.3f}m' if err is not None else 'NaN'}",
                    flush=True,
                )
                last_log = now
        raise TimeoutError(
            f"Timed out waiting for {label} (ftype={self.formation_type}, max_err={self.max_target_error()})"
        )

    def set_preset(self, preset: str, timeout_s: float = 15.0) -> None:
        if not self.param_client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("/master/set_parameters service unavailable")
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name="formation_preset",
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING,
                    string_value=preset,
                ),
            )
        ]
        fut = self.param_client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            raise TimeoutError(f"Timed out setting formation_preset={preset!r}")
        res = fut.result()
        if not res.results or not res.results[0].successful:
            reason = res.results[0].reason if res.results else "empty response"
            raise RuntimeError(f"Master rejected formation_preset={preset!r}: {reason}")
        print(f"[preset] switched /master formation_preset -> {preset}", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--hold-s", type=float, default=10.0)
    parser.add_argument("--tolerance", type=float, default=0.40)
    parser.add_argument("--stable-s", type=float, default=2.0)
    parser.add_argument("--transition-timeout", type=float, default=45.0)
    parser.add_argument("--phases-output", default="/evidence/part1_step1_phases.json")
    args = parser.parse_args()

    rclpy.init()
    node = TransitionDriver(args.n_drones)
    phases: list[dict] = []
    try:
        # 1. Confirm initial grid hold
        node.wait_converged(PRESET_CODES["grid"], args.tolerance, args.stable_s, 30.0, "grid_init")
        t_start = time.time()
        node._spin_for(args.hold_s)
        phases.append({
            "name": "grid_hold",
            "preset": "grid",
            "start_wall_s": t_start,
            "end_wall_s": time.time(),
            "targets": {str(k): list(v) for k, v in sorted(node.targets.items())},
        })

        # 2. Transition grid -> V -> circle
        for preset in ("v", "circle"):
            t_cmd = time.time()
            node.set_preset(preset)
            node.wait_converged(
                PRESET_CODES[preset],
                args.tolerance,
                args.stable_s,
                args.transition_timeout,
                f"to_{preset}",
            )
            t_settled = time.time()
            phases.append({
                "name": f"transition_to_{preset}",
                "preset": preset,
                "start_wall_s": t_cmd,
                "end_wall_s": t_settled,
                "targets": {str(k): list(v) for k, v in sorted(node.targets.items())},
            })
            node._spin_for(args.hold_s)
            phases.append({
                "name": f"{preset}_hold",
                "preset": preset,
                "start_wall_s": t_settled,
                "end_wall_s": time.time(),
                "targets": {str(k): list(v) for k, v in sorted(node.targets.items())},
            })

        out = Path(args.phases_output)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps({"n_drones": args.n_drones, "phases": phases}, indent=2) + "\n", encoding="utf-8")
        print(f"TRANSITIONS_COMPLETE phases={len(phases)}", flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
