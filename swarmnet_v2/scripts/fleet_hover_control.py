#!/usr/bin/env python3
"""Calibrate world ENU origins, command OFFBOARD takeoff, and land an N-drone fleet."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from functools import partial
import json
from math import dist, isfinite
from pathlib import Path
import socket
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from swarmnet_msgs.msg import DesiredFormation, DroneState


def spin_drain(node: Node, wait_s: float = 0.05) -> None:
    """Process one executor wait cycle then drain immediately ready callbacks."""
    rclpy.spin_once(node, timeout_sec=wait_s)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.0)


@dataclass
class CalibVehicle:
    drone_id: int
    mavros_pos: tuple[float, float, float] | None = None
    connected: bool = False


class CalibratorNode(Node):
    """Collect resting MAVROS local poses and connection status for drones 1..N."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("swarmnet_origin_calibrator")
        self.vehicles = {drone_id: CalibVehicle(drone_id) for drone_id in range(1, n_drones + 1)}
        for drone_id, vehicle in self.vehicles.items():
            prefix = f"/drone_{drone_id}/mavros/bridge"
            self.create_subscription(
                PoseStamped,
                f"{prefix}/local_position/pose",
                partial(self._on_pose, vehicle),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                State,
                f"{prefix}/state",
                partial(self._on_state, vehicle),
                qos_profile_sensor_data,
            )

    def _on_pose(self, vehicle: CalibVehicle, msg: PoseStamped) -> None:
        if msg.header.frame_id != "map":
            return
        pt = (float(msg.pose.position.x), float(msg.pose.position.y), float(msg.pose.position.z))
        if all(map(isfinite, pt)):
            vehicle.mavros_pos = pt

    def _on_state(self, vehicle: CalibVehicle, msg: State) -> None:
        vehicle.connected = bool(msg.connected)


def run_calibrate(args: argparse.Namespace) -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(0.05)

    rclpy.init()
    node = CalibratorNode(args.n_drones)
    gt_poses: dict[int, tuple[float, float, float]] = {}
    ready_since: float | None = None
    deadline = time.monotonic() + args.timeout

    try:
        while time.monotonic() < deadline:
            spin_drain(node, wait_s=0.05)
            while True:
                try:
                    data, _ = sock.recvfrom(65535)
                except socket.timeout:
                    break
                payload = json.loads(data.decode("utf-8"))
                for key, coords in payload.get("poses", {}).items():
                    if len(coords) == 3 and all(map(isfinite, coords)):
                        gt_poses[int(key)] = (float(coords[0]), float(coords[1]), float(coords[2]))

            all_ready = (
                len(gt_poses) >= args.n_drones
                and all(i in gt_poses for i in range(1, args.n_drones + 1))
                and all(v.connected and v.mavros_pos is not None for v in node.vehicles.values())
            )
            if all_ready:
                if ready_since is None:
                    ready_since = time.monotonic()
                elif time.monotonic() - ready_since >= args.settle:
                    break
            else:
                ready_since = None
        else:
            missing_gt = [i for i in range(1, args.n_drones + 1) if i not in gt_poses]
            missing_mav = [
                i for i, v in sorted(node.vehicles.items())
                if not v.connected or v.mavros_pos is None
            ]
            raise TimeoutError(
                f"Calibration timed out after {args.timeout}s "
                f"(missing_gt={missing_gt}, missing_mavros={missing_mav})"
            )

        lines: list[str] = []
        summary: dict[str, dict[str, list[float]]] = {}
        for drone_id in range(1, args.n_drones + 1):
            gt = gt_poses[drone_id]
            mav = node.vehicles[drone_id].mavros_pos
            assert mav is not None
            origin = [gt[k] - mav[k] for k in range(3)]
            lines.append(f"follower_{drone_id}:")
            lines.append("  ros__parameters:")
            lines.append(f"    local_origin_world_enu: [{origin[0]:.6f}, {origin[1]:.6f}, {origin[2]:.6f}]")
            summary[str(drone_id)] = {
                "gt_world_enu": list(gt),
                "mavros_local": list(mav),
                "local_origin_world_enu": origin,
            }

        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(json.dumps({"calibrated_file": str(out_path), "vehicles": summary}, indent=2), flush=True)
        return 0
    finally:
        sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


@dataclass
class FleetVehicle:
    drone_id: int
    mavros_state: State | None = None
    drone_state: DroneState | None = None
    local_pos: tuple[float, float, float] | None = None
    target: tuple[float, float, float] | None = None
    observed_setpoint: tuple[float, float, float] | None = None
    battery_count: int = 0
    battery_last_at: float | None = None
    battery_max_gap_s: float = 0.0
    battery_last_pct: float | None = None

    def connected(self) -> bool:
        return self.mavros_state is not None and bool(self.mavros_state.connected)

    def armed(self) -> bool:
        return self.mavros_state is not None and bool(self.mavros_state.armed)

    def mode(self) -> str:
        return self.mavros_state.mode if self.mavros_state is not None else ""

    def est_pos(self) -> tuple[float, float, float] | None:
        if self.drone_state is None or not self.drone_state.alive or not self.drone_state.comms_healthy:
            return None
        pt = (float(self.drone_state.x), float(self.drone_state.y), float(self.drone_state.z))
        return pt if all(map(isfinite, pt)) else None

    def alt_m(self) -> float | None:
        pos = self.est_pos()
        if pos is not None:
            return pos[2]
        if self.local_pos is not None:
            return self.local_pos[2]
        return None

    def error_m(self) -> float | None:
        pos = self.est_pos()
        if pos is None or self.target is None:
            return None
        return dist(pos, self.target)

    def battery_summary(self, now: float) -> dict:
        age = (now - self.battery_last_at) if self.battery_last_at is not None else None
        peak_gap = max(self.battery_max_gap_s, age or 0.0)
        return {
            "count": self.battery_count,
            "last_age_s": round(age, 3) if age is not None else None,
            "max_gap_s": round(peak_gap, 3),
            "frozen_gt_5s": peak_gap > 5.0 or (age is not None and age > 5.0),
            "last_pct": round(self.battery_last_pct, 4) if self.battery_last_pct is not None else None,
        }


class FleetCommanderNode(Node):
    """Monitor fleet DroneState + MAVROS state and issue mode/arm commands."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("swarmnet_fleet_commander")
        self.vehicles = {drone_id: FleetVehicle(drone_id) for drone_id in range(1, n_drones + 1)}
        self.mode_clients = {}
        self.arm_clients = {}

        formation_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, formation_qos)

        for drone_id, vehicle in self.vehicles.items():
            prefix = f"/drone_{drone_id}/mavros/bridge"
            self.create_subscription(
                State,
                f"{prefix}/state",
                partial(self._on_mavros_state, vehicle),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                PoseStamped,
                f"{prefix}/local_position/pose",
                partial(self._on_local_pose, vehicle),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                BatteryState,
                f"{prefix}/battery",
                partial(self._on_battery, vehicle),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                partial(self._on_drone_state, vehicle),
                10,
            )
            self.create_subscription(
                PoseStamped,
                f"{prefix}/setpoint_position/local",
                partial(self._on_setpoint, vehicle),
                10,
            )
            self.create_subscription(
                PositionTarget,
                f"{prefix}/setpoint_raw/local",
                partial(self._on_setpoint_raw, vehicle),
                10,
            )
            self.mode_clients[drone_id] = self.create_client(SetMode, f"{prefix}/set_mode")
            self.arm_clients[drone_id] = self.create_client(CommandBool, f"{prefix}/cmd/arming")

    def _on_formation(self, msg: DesiredFormation) -> None:
        for target in msg.targets:
            did = int(target.drone_id)
            if did in self.vehicles:
                pt = (float(target.x), float(target.y), float(target.z))
                if all(map(isfinite, pt)):
                    self.vehicles[did].target = pt

    def _on_mavros_state(self, vehicle: FleetVehicle, msg: State) -> None:
        vehicle.mavros_state = msg

    def _on_local_pose(self, vehicle: FleetVehicle, msg: PoseStamped) -> None:
        if msg.header.frame_id != "map":
            return
        pt = (float(msg.pose.position.x), float(msg.pose.position.y), float(msg.pose.position.z))
        if all(map(isfinite, pt)):
            vehicle.local_pos = pt

    def _on_battery(self, vehicle: FleetVehicle, msg: BatteryState) -> None:
        now = time.monotonic()
        if vehicle.battery_last_at is not None:
            vehicle.battery_max_gap_s = max(vehicle.battery_max_gap_s, now - vehicle.battery_last_at)
        vehicle.battery_last_at = now
        vehicle.battery_count += 1
        vehicle.battery_last_pct = float(msg.percentage)

    def _on_drone_state(self, vehicle: FleetVehicle, msg: DroneState) -> None:
        vehicle.drone_state = msg

    def _on_setpoint(self, vehicle: FleetVehicle, msg: PoseStamped) -> None:
        pt = (float(msg.pose.position.x), float(msg.pose.position.y), float(msg.pose.position.z))
        if all(map(isfinite, pt)):
            vehicle.observed_setpoint = pt

    def _on_setpoint_raw(self, vehicle: FleetVehicle, msg: PositionTarget) -> None:
        pt = (float(msg.position.x), float(msg.position.y), float(msg.position.z))
        if all(map(isfinite, pt)):
            vehicle.observed_setpoint = pt


def _wait_futures(node: FleetCommanderNode, pending: list[tuple[int, str, object]], timeout_s: float = 4.0) -> None:
    deadline = time.monotonic() + timeout_s
    while pending and time.monotonic() < deadline:
        spin_drain(node, wait_s=0.05)
        still_pending = []
        for drone_id, label, fut in pending:
            if fut.done():
                exc = fut.exception()
                if exc is not None:
                    print(f"[warn] drone {drone_id} {label} exception: {exc}", flush=True)
                else:
                    res = fut.result()
                    ok = getattr(res, "mode_sent", getattr(res, "success", None))
                    print(f"[cmd] drone {drone_id} {label} -> {ok}", flush=True)
            else:
                still_pending.append((drone_id, label, fut))
        pending = still_pending


def run_takeoff(args: argparse.Namespace) -> int:
    rclpy.init()
    node = FleetCommanderNode(args.n_drones)
    deadline = time.monotonic() + args.timeout

    try:
        # Step 1: Wait until all followers stream setpoints and telemetry is healthy.
        last_wait_log = 0.0
        while time.monotonic() < deadline:
            spin_drain(node, wait_s=0.05)
            services_ok = all(
                c.service_is_ready()
                for c in (*node.mode_clients.values(), *node.arm_clients.values())
            )
            vehicles_ok = all(
                v.connected() and v.target is not None and v.observed_setpoint is not None and v.est_pos() is not None
                for v in node.vehicles.values()
            )
            if services_ok and vehicles_ok:
                break
            now = time.monotonic()
            if now - last_wait_log >= 5.0:
                ready_cnt = sum(
                    1
                    for v in node.vehicles.values()
                    if v.connected() and v.target is not None and v.observed_setpoint is not None and v.est_pos() is not None
                )
                svc_cnt = sum(
                    1
                    for i, v in node.vehicles.items()
                    if node.mode_clients[i].service_is_ready() and node.arm_clients[i].service_is_ready()
                )
                print(
                    f"[takeoff-wait] ready_vehicles={ready_cnt}/{args.n_drones} ready_services={svc_cnt}/{args.n_drones}",
                    flush=True,
                )
                last_wait_log = now
        else:
            not_ready = {
                i: {
                    "connected": v.connected(),
                    "target": v.target is not None,
                    "setpoint": v.observed_setpoint is not None,
                    "est_pos": v.est_pos() is not None,
                }
                for i, v in sorted(node.vehicles.items())
                if not (v.connected() and v.target is not None and v.observed_setpoint is not None and v.est_pos() is not None)
            }
            raise TimeoutError(f"Fleet did not become ready before takeoff: {not_ready}")

        # Let follower setpoints warm up PX4 OFFBOARD buffer for 1.5 s.
        warmup_until = time.monotonic() + 1.5
        while time.monotonic() < warmup_until:
            spin_drain(node, wait_s=0.05)

        # Step 2: Command OFFBOARD and ARM (sequentially staggered if stagger_altitude > 0).
        last_cmd_at = 0.0
        last_log_at = 0.0
        stable_since: float | None = None
        stagger_mode = args.stagger_altitude > 0.0
        active_up_to = 1 if stagger_mode else args.n_drones
        unlocked_at = time.monotonic()
        stagger_completed_at: float | None = None if stagger_mode else unlocked_at

        while time.monotonic() < deadline:
            spin_drain(node, wait_s=0.05)
            now = time.monotonic()

            if stagger_mode:
                while active_up_to < args.n_drones:
                    cur = node.vehicles[active_up_to]
                    cur_alt = cur.alt_m()
                    climbed = (
                        cur.mode() == "OFFBOARD"
                        and cur.armed()
                        and cur_alt is not None
                        and cur_alt >= args.stagger_altitude
                    )
                    stalled_unlock = args.allow_partial and (now - unlocked_at >= 45.0)
                    if not (climbed or stalled_unlock):
                        break
                    reason = (
                        f"alt={cur_alt:.2f}m" if climbed and cur_alt is not None else "stagger-step-timeout"
                    )
                    print(
                        f"[stagger] drone {active_up_to} ({cur.mode()}, {reason}) -> unlocking drone {active_up_to + 1}",
                        flush=True,
                    )
                    active_up_to += 1
                    unlocked_at = now
                if active_up_to == args.n_drones and stagger_completed_at is None:
                    stagger_completed_at = now
                    print(f"[stagger] all {args.n_drones} drones unlocked for arming", flush=True)

            if now - last_cmd_at >= 1.0:
                pending = []
                for drone_id, v in sorted(node.vehicles.items()):
                    if drone_id > active_up_to:
                        break
                    if v.mode() != "OFFBOARD":
                        req = SetMode.Request()
                        req.custom_mode = "OFFBOARD"
                        pending.append((drone_id, "OFFBOARD", node.mode_clients[drone_id].call_async(req)))
                    if not v.armed():
                        req = CommandBool.Request()
                        req.value = True
                        pending.append((drone_id, "ARM", node.arm_clients[drone_id].call_async(req)))
                if pending:
                    _wait_futures(node, pending, timeout_s=3.0)
                last_cmd_at = time.monotonic()

            errors = {i: v.error_m() for i, v in sorted(node.vehicles.items())}
            in_hover = all(
                v.armed() and v.mode() == "OFFBOARD" and errors[i] is not None and errors[i] <= args.tolerance
                for i, v in node.vehicles.items()
            )
            if now - last_log_at >= 2.0:
                status = ", ".join(
                    f"d{i}:mode={v.mode() or '?'} armed={v.armed()} alt={f'{v.alt_m():.2f}m' if v.alt_m() is not None else '?'} err={f'{errors[i]:.3f}m' if errors[i] is not None else 'NaN'}"
                    for i, v in sorted(node.vehicles.items())
                )
                print(f"[takeoff] {status}", flush=True)
                last_log_at = now

            if in_hover:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= args.hold_stable_s:
                    bat_report = {str(i): v.battery_summary(now) for i, v in sorted(node.vehicles.items())}
                    print(f"BATTERY_MONITOR {json.dumps(bat_report)}", flush=True)
                    print(f"HOVER_READY n_drones={args.n_drones} stable_s={args.hold_stable_s:.1f}", flush=True)
                    return 0
            else:
                stable_since = None

            if (
                args.allow_partial
                and stagger_completed_at is not None
                and (now - stagger_completed_at) >= args.post_stagger_timeout
            ):
                bat_report = {str(i): v.battery_summary(now) for i, v in sorted(node.vehicles.items())}
                healthy_ids = [
                    i for i, v in sorted(node.vehicles.items())
                    if v.armed() and v.mode() == "OFFBOARD" and errors[i] is not None and errors[i] <= args.tolerance
                ]
                print(f"BATTERY_MONITOR {json.dumps(bat_report)}", flush=True)
                print(
                    f"HOVER_PARTIAL healthy={len(healthy_ids)}/{args.n_drones} healthy_ids={healthy_ids}",
                    flush=True,
                )
                return 0

        raise TimeoutError(
            "Takeoff/hover stabilization timed out: "
            + json.dumps(
                {
                    str(i): {
                        "mode": v.mode(),
                        "armed": v.armed(),
                        "est_pos": v.est_pos(),
                        "target": v.target,
                        "error_m": v.error_m(),
                    }
                    for i, v in sorted(node.vehicles.items())
                }
            )
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_land(args: argparse.Namespace) -> int:
    rclpy.init()
    node = FleetCommanderNode(args.n_drones)
    deadline = time.monotonic() + args.timeout

    try:
        state_deadline = min(deadline, time.monotonic() + 5.0) if args.ignore_disconnected else deadline
        while time.monotonic() < state_deadline:
            spin_drain(node, wait_s=0.05)
            if all(v.mavros_state is not None for v in node.vehicles.values()):
                break
        if not any(v.mavros_state is not None for v in node.vehicles.values()):
            raise TimeoutError("Timed out waiting for any MAVROS state message before land")

        last_cmd_at = 0.0
        while time.monotonic() < deadline:
            spin_drain(node, wait_s=0.05)
            relevant = [
                v for v in node.vehicles.values()
                if not args.ignore_disconnected or v.connected()
            ]
            if relevant and all(v.mavros_state is not None and not v.armed() for v in relevant):
                print(
                    f"LANDED_DISARMED active={len(relevant)}/{args.n_drones}",
                    flush=True,
                )
                return 0

            now = time.monotonic()
            if now - last_cmd_at >= 1.5:
                pending = []
                for drone_id, v in sorted(node.vehicles.items()):
                    if args.ignore_disconnected and not v.connected():
                        continue
                    if v.armed() and v.mode() != "AUTO.LAND":
                        req = SetMode.Request()
                        req.custom_mode = "AUTO.LAND"
                        pending.append((drone_id, "AUTO.LAND", node.mode_clients[drone_id].call_async(req)))
                if pending:
                    _wait_futures(node, pending, timeout_s=3.0)
                last_cmd_at = time.monotonic()

        remaining = {
            i: {"mode": v.mode(), "armed": v.armed(), "connected": v.connected()}
            for i, v in sorted(node.vehicles.items())
            if (not args.ignore_disconnected or v.connected()) and v.armed()
        }
        raise TimeoutError(f"Timed out waiting for fleet disarm after AUTO.LAND: {remaining}")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    cal = sub.add_parser("calibrate", help="Compute per-drone world ENU local origins from Gazebo + MAVROS")
    cal.add_argument("--n-drones", type=int, required=True)
    cal.add_argument("--output", required=True)
    cal.add_argument("--port", type=int, default=17000)
    cal.add_argument("--settle", type=float, default=0.5)
    cal.add_argument("--timeout", type=float, default=90.0)

    tk = sub.add_parser("takeoff", help="Switch N followers to OFFBOARD, arm, and verify hover stability")
    tk.add_argument("--n-drones", type=int, required=True)
    tk.add_argument("--tolerance", type=float, default=0.5)
    tk.add_argument("--hold-stable-s", type=float, default=2.0)
    tk.add_argument("--timeout", type=float, default=120.0)
    tk.add_argument(
        "--stagger-altitude",
        type=float,
        default=0.0,
        help="Arm drone k+1 only after drone k is in OFFBOARD above this altitude (m); 0 arms all at once",
    )
    tk.add_argument(
        "--allow-partial",
        action="store_true",
        help="Return 0 after post-stagger-timeout even if some vehicles have stale telemetry so hover metrics still run",
    )
    tk.add_argument("--post-stagger-timeout", type=float, default=45.0)

    ld = sub.add_parser("land", help="Command AUTO.LAND on all N vehicles and wait until disarmed")
    ld.add_argument("--n-drones", type=int, required=True)
    ld.add_argument("--timeout", type=float, default=90.0)
    ld.add_argument(
        "--ignore-disconnected",
        action="store_true",
        help="Land only currently connected vehicles when a PX4 instance was intentionally killed",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if args.command == "calibrate":
        return run_calibrate(args)
    if args.command == "takeoff":
        return run_takeoff(args)
    return run_land(args)


if __name__ == "__main__":
    sys.exit(main())
