#!/usr/bin/env python3
"""Drive one Step C communication-fault repeat inside ros2_nodes and save event telemetry."""

from __future__ import annotations

import argparse
import json
from math import dist, isfinite
from pathlib import Path
import sys
import time

from mavros_msgs.msg import State
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from swarmnet_follower.fault_injector import FaultSpec
from swarmnet_msgs.msg import DesiredFormation, DroneState

PRESET_CODES = {"grid": 0, "v": 1, "circle": 2, "line": 3}


class StepCDriver(Node):
    """Coordinate baseline convergence, fault injection, formation transitions, and state capture."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("step_c_fault_driver")
        self.n_drones = n_drones
        self.formation_type: int | None = None
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.states: dict[int, tuple[float, DroneState]] = {}
        self.mavros_states: dict[int, State] = {}
        self.follower_fault_status: dict[int, dict] = {}
        self.master_fault_stats: dict | None = None
        self.safety_total_violations: int = 0
        self.safety_min_sep: float | None = None
        self.health_events: list[dict] = []
        self._seen_health_keys: set[tuple] = set()

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.fault_pub = self.create_publisher(String, "/swarm/fault_config", latched_qos)
        self.param_client = self.create_client(SetParameters, "/master/set_parameters")

        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched_qos)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched_qos)
        self.create_subscription(String, "/swarm/fleet_health", self._on_health, latched_qos)
        self.create_subscription(String, "/swarm/master_fault_stats", self._on_master_fault, 10)
        for did in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{did}/state",
                lambda msg, d=did: self._on_state(d, msg),
                10,
            )
            self.create_subscription(
                State,
                f"/drone_{did}/mavros/bridge/state",
                lambda msg, d=did: self._on_mavros_state(d, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                String,
                f"/swarm/drone_{did}/fault_status",
                lambda msg, d=did: self._on_follower_fault(d, msg),
                10,
            )

    def _on_formation(self, msg: DesiredFormation) -> None:
        self.formation_type = int(msg.formation_type)
        updated: dict[int, tuple[float, float, float]] = {}
        for t in msg.targets:
            updated[int(t.drone_id)] = (float(t.x), float(t.y), float(t.z))
        self.targets = updated

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        self.states[drone_id] = (time.monotonic(), msg)

    def _on_mavros_state(self, drone_id: int, msg: State) -> None:
        self.mavros_states[drone_id] = msg

    def _on_follower_fault(self, drone_id: int, msg: String) -> None:
        try:
            self.follower_fault_status[drone_id] = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_master_fault(self, msg: String) -> None:
        try:
            self.master_fault_stats = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_safety(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cum = data.get("cumulative", {})
        self.safety_total_violations = int(cum.get("total_violations", self.safety_total_violations))
        self.safety_min_sep = cum.get("min_ever_separation_m", self.safety_min_sep)

    def _on_health(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        for ev in data.get("recent_events", []):
            key = (ev.get("drone_id"), ev.get("event"), ev.get("wall_time_s"))
            if key not in self._seen_health_keys:
                self._seen_health_keys.add(key)
                self.health_events.append(ev)

    def _all_armed_offboard(self) -> bool:
        if len(self.mavros_states) < self.n_drones:
            return False
        return all(
            did in self.mavros_states
            and bool(self.mavros_states[did].armed)
            and str(self.mavros_states[did].mode) == "OFFBOARD"
            for did in range(1, self.n_drones + 1)
        )

    def _max_grid_error(self) -> float | None:
        now = time.monotonic()
        if len(self.targets) < self.n_drones:
            return None
        errs = []
        for did in range(1, self.n_drones + 1):
            entry = self.states.get(did)
            tgt = self.targets.get(did)
            if entry is None or tgt is None or (now - entry[0]) > 2.0:
                return None
            msg = entry[1]
            if not (msg.alive and msg.comms_healthy):
                return None
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if not all(map(isfinite, pos)):
                return None
            errs.append(dist(pos, tgt))
        return max(errs)

    def wait_grid_converged(self, *, tolerance_m: float = 0.40, stable_s: float = 2.0, timeout_s: float = 45.0) -> None:
        deadline = time.monotonic() + timeout_s
        stable_since: float | None = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            err = self._max_grid_error()
            ready = (
                self.formation_type == PRESET_CODES["grid"]
                and err is not None
                and err <= tolerance_m
                and self._all_armed_offboard()
            )
            now = time.monotonic()
            if ready:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= stable_s:
                    print(f"[step_c_driver] grid converged max_err={err:.3f}m", flush=True)
                    return
            else:
                stable_since = None
        raise TimeoutError(f"Grid convergence timed out (err={self._max_grid_error()}, offboard={self._all_armed_offboard()})")

    def set_preset(self, preset: str, timeout_s: float = 10.0) -> None:
        if not self.param_client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("/master/set_parameters unavailable")
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name="formation_preset",
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=preset),
            )
        ]
        fut = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_s)
        if not fut.done() or fut.result() is None:
            raise TimeoutError(f"Failed to set formation_preset={preset}")
        for r in fut.result().results:
            if not r.successful:
                raise RuntimeError(f"Rejected preset={preset}: {r.reason}")

    def spin_and_sample(self, duration_s: float, offboard_samples: list[dict], *, sample_hz: float = 10.0) -> None:
        end_t = time.monotonic() + duration_s
        next_sample = time.monotonic()
        period = 1.0 / sample_hz
        while True:
            now = time.monotonic()
            if now >= end_t:
                break
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if now >= next_sample:
                per_drone = {
                    str(did): {
                        "armed": bool(self.mavros_states[did].armed) if did in self.mavros_states else False,
                        "mode": str(self.mavros_states[did].mode) if did in self.mavros_states else "",
                    }
                    for did in range(1, self.n_drones + 1)
                }
                offboard_samples.append(
                    {
                        "wall_time_s": time.time(),
                        "all_armed_offboard": self._all_armed_offboard(),
                        "drones": per_drone,
                    }
                )
                next_sample += period
                if next_sample < now:
                    next_sample = now + period


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--behavior-mode", required=True)
    parser.add_argument("--link", choices=["coordination", "offboard", "both"], required=True)
    parser.add_argument("--outage-s", type=float, required=True)
    parser.add_argument("--drop-rate", type=float, default=1.0)
    parser.add_argument("--n-faulted", type=int, default=2)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--pre-hold-s", type=float, default=5.0)
    parser.add_argument("--recovery-horizon-s", type=float, default=25.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = StepCDriver(args.n_drones)
    offboard_samples: list[dict] = []

    try:
        # Ensure clean no-fault config while stabilizing on grid.
        idle_spec = FaultSpec.create(active=False, seed=args.seed, link="none", n_drones=args.n_drones, n_faulted=0, trigger_seq=0)
        node.fault_pub.publish(String(data=idle_spec.to_json()))
        node.wait_grid_converged()
        node.spin_and_sample(args.pre_hold_s, offboard_samples)
        safety_before_fault = node.safety_total_violations

        # Arm fault injector shortly before preset transition so followers/master latch it synchronously.
        t_arm_mono = time.monotonic()
        lead_s = 0.30
        t_planned_mono = t_arm_mono + lead_s
        spec = FaultSpec.create(
            active=(args.outage_s > 0.0 and args.drop_rate > 0.0),
            seed=args.seed,
            link=args.link,
            n_drones=args.n_drones,
            n_faulted=args.n_faulted,
            drop_rate=args.drop_rate,
            start_mono_s=t_arm_mono,
            end_mono_s=t_planned_mono + args.outage_s,
            trigger_seq=1,
        )
        node.fault_pub.publish(String(data=spec.to_json()))
        node.spin_and_sample(lead_s, offboard_samples)

        t_fault_start_wall = time.time()
        t_fault_start_mono = time.monotonic()
        if args.link in ("coordination", "both"):
            node.set_preset("circle")
        actual_fault_dur = max(0.0, (spec.end_mono_s or t_fault_start_mono) - t_fault_start_mono)
        t_fault_end_wall = t_fault_start_wall + actual_fault_dur
        print(
            f"[step_c_driver] fault_start link={args.link} mode={args.behavior_mode} seed={args.seed} "
            f"outage={args.outage_s:.1f}s drop_rate={args.drop_rate:.2f} faulted={list(spec.faulted_drones)}",
            flush=True,
        )

        # Sample continuously through fault window + recovery horizon + 1.0 s settle margin for status flush.
        node.spin_and_sample(actual_fault_dur + args.recovery_horizon_s + 1.0, offboard_samples)

        safety_after = node.safety_total_violations
        total_degraded = sum(
            int(node.follower_fault_status.get(did, {}).get("degraded_entries", 0))
            for did in range(1, args.n_drones + 1)
        )
        total_offboard_drops = sum(
            int(node.follower_fault_status.get(did, {}).get("fault_stats", {}).get("offboard_dropped", 0))
            for did in range(1, args.n_drones + 1)
        )
        total_coord_dn_drops = sum(
            int(node.follower_fault_status.get(did, {}).get("fault_stats", {}).get("coord_dn_dropped", 0))
            for did in range(1, args.n_drones + 1)
        )

        payload = {
            "n_drones": args.n_drones,
            "behavior_mode": args.behavior_mode,
            "link": args.link,
            "seed": args.seed,
            "outage_s": args.outage_s,
            "drop_rate": args.drop_rate,
            "faulted_drones": list(spec.faulted_drones),
            "t_fault_start_wall_s": t_fault_start_wall,
            "t_fault_end_wall_s": t_fault_end_wall,
            "recovery_horizon_s": args.recovery_horizon_s,
            "safety_violations_pre_fault": safety_before_fault,
            "safety_violations_total": safety_after,
            "safety_violations_fault_recovery": max(0, safety_after - safety_before_fault),
            "degraded_entries": total_degraded,
            "offboard_drops_observed": total_offboard_drops,
            "coord_dn_drops_observed": total_coord_dn_drops,
            "follower_fault_status": {str(k): v for k, v in sorted(node.follower_fault_status.items())},
            "master_fault_stats": node.master_fault_stats,
            "health_events": node.health_events,
            "offboard_samples": offboard_samples,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(
            f"[step_c_driver] DONE faulted={list(spec.faulted_drones)} degraded_entries={total_degraded} "
            f"offboard_drops={total_offboard_drops} coord_dn_drops={total_coord_dn_drops} "
            f"safety_delta={payload['safety_violations_fault_recovery']}",
            flush=True,
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
