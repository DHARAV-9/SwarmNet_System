"""Master formation node with Hungarian presets and telemetry-staleness rebalance."""

from __future__ import annotations

import json
from math import isfinite
import time

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredDronePose, DesiredFormation, DroneState

from swarmnet_follower.fault_injector import FaultInjector, FaultSpec
from swarmnet_master.assignment import assign_hungarian, reassign_formation
from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationTarget,
    formation_targets,
    formation_type_code,
    normalize_preset,
    preset_slots,
)
from swarmnet_master.health_monitor import HealthMonitor, HealthSnapshot
from swarmnet_master.routing import validate_fleet_size
from swarmnet_master.safety import SafetyMonitor, SafetyTickReport


class MasterNode(Node):
    """Latched formation master supporting presets, Hungarian assignment, health rebalance, and safety checks."""

    def __init__(self) -> None:
        super().__init__("swarmnet_master")
        self.declare_parameter("n_drones", 2)
        self.declare_parameter("formation_preset", "grid")
        self.declare_parameter("grid_width", DEFAULT_GRID_WIDTH)
        self.declare_parameter("spacing_m", DEFAULT_SPACING_M)
        self.declare_parameter("altitude_m", DEFAULT_ALTITUDE_M)
        self.declare_parameter("use_hungarian", True)
        self.declare_parameter("rebalance_on_loss", True)
        self.declare_parameter("stale_timeout_s", 2.5)
        self.declare_parameter("recovery_hold_s", 0.5)
        self.declare_parameter("min_separation_m", 1.2)
        self.declare_parameter("max_speed_mps", 3.0)

        self.n_drones = int(self.get_parameter("n_drones").value)
        validate_fleet_size(self.n_drones)
        self.health_monitor = HealthMonitor(
            n_drones=self.n_drones,
            stale_timeout_s=float(self.get_parameter("stale_timeout_s").value),
            recovery_hold_s=float(self.get_parameter("recovery_hold_s").value),
        )
        self.safety_monitor = SafetyMonitor(
            min_separation_m=float(self.get_parameter("min_separation_m").value),
            max_speed_mps=float(self.get_parameter("max_speed_mps").value),
        )

        self._targets: tuple[FormationTarget, ...] = ()
        self._assigned_signature: tuple | None = None
        self._last_health_signature: tuple | None = None
        self._last_safety_report = SafetyTickReport((), None, None, None, None)
        self._dirty = True
        self._recent_events: list[dict] = []
        self.fault_injector = FaultInjector()

        for drone_id in range(1, self.n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self._on_state(did, msg),
                10,
            )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.create_publisher(DesiredFormation, "/swarm/desired_formation", qos)
        self.health_publisher = self.create_publisher(String, "/swarm/fleet_health", qos)
        self.safety_publisher = self.create_publisher(String, "/swarm/safety_status", qos)
        self.fault_stats_publisher = self.create_publisher(String, "/swarm/master_fault_stats", 10)
        self.create_subscription(String, "/swarm/fault_config", self._on_fault_config, qos)
        self.add_on_set_parameters_callback(self._on_parameters_set)

        self._on_tick()
        self.create_timer(0.1, self._on_tick)
        self.create_timer(1.0, self._publish_periodic)

    def _on_fault_config(self, msg: String) -> None:
        try:
            spec = FaultSpec.from_json(msg.data)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Ignoring invalid /swarm/fault_config: {exc}")
            return
        self.fault_injector.configure(spec)

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        now_mono = time.monotonic()
        if self.fault_injector.should_drop_coordination_upstream(drone_id, now_mono):
            return
        self.health_monitor.record_state(
            drone_id,
            received_at_mono=now_mono,
            alive=bool(msg.alive),
            comms_healthy=bool(msg.comms_healthy),
            position=(float(msg.x), float(msg.y), float(msg.z)),
            velocity=(float(msg.vx), float(msg.vy), float(msg.vz)),
        )

    def _config(self) -> tuple[str, int, float, float, bool, bool]:
        preset = normalize_preset(str(self.get_parameter("formation_preset").value))
        grid_width = int(self.get_parameter("grid_width").value)
        spacing_m = float(self.get_parameter("spacing_m").value)
        altitude_m = float(self.get_parameter("altitude_m").value)
        use_hungarian = bool(self.get_parameter("use_hungarian").value)
        rebalance_on_loss = bool(self.get_parameter("rebalance_on_loss").value)
        return preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss

    def _on_parameters_set(self, params) -> SetParametersResult:
        values = {
            "formation_preset": str(self.get_parameter("formation_preset").value),
            "grid_width": int(self.get_parameter("grid_width").value),
            "spacing_m": float(self.get_parameter("spacing_m").value),
            "altitude_m": float(self.get_parameter("altitude_m").value),
            "use_hungarian": bool(self.get_parameter("use_hungarian").value),
            "rebalance_on_loss": bool(self.get_parameter("rebalance_on_loss").value),
            "min_separation_m": float(self.get_parameter("min_separation_m").value),
            "max_speed_mps": float(self.get_parameter("max_speed_mps").value),
        }
        formation_keys = {"formation_preset", "grid_width", "spacing_m", "altitude_m", "use_hungarian", "rebalance_on_loss"}
        formation_changed = False
        for p in params:
            if p.name in values:
                values[p.name] = p.value
            if p.name in formation_keys:
                formation_changed = True
        try:
            normalize_preset(str(values["formation_preset"]))
            gw = int(values["grid_width"])
            sp = float(values["spacing_m"])
            alt = float(values["altitude_m"])
            if gw < 1 or not isfinite(sp) or sp <= 0 or not isfinite(alt) or alt <= 0:
                raise ValueError("grid_width, spacing_m, and altitude_m must be finite and positive")
            self.safety_monitor.update_limits(
                min_separation_m=float(values["min_separation_m"]),
                max_speed_mps=float(values["max_speed_mps"]),
            )
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        if formation_changed:
            self._dirty = True
        return SetParametersResult(successful=True)

    def _on_tick(self) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        snapshot = self.health_monitor.evaluate(now_mono, now_wall)

        for ev in snapshot.newly_lost:
            self._recent_events.append({
                "drone_id": ev.drone_id,
                "event": ev.event,
                "wall_time_s": ev.at_wall,
                "reason": ev.reason,
                "elapsed_since_last_healthy_s": ev.elapsed_since_last_healthy_s,
            })
            self.get_logger().warning(
                f"HEALTH_LOSS drone={ev.drone_id} reason={ev.reason} "
                f"elapsed_since_healthy={ev.elapsed_since_last_healthy_s:.3f}s "
                f"active={list(snapshot.active_for_assignment_ids)} lost={list(snapshot.lost_ids)}"
            )
            self._dirty = True

        for ev in snapshot.newly_recovered:
            self._recent_events.append({
                "drone_id": ev.drone_id,
                "event": ev.event,
                "wall_time_s": ev.at_wall,
                "reason": ev.reason,
                "elapsed_since_last_healthy_s": ev.elapsed_since_last_healthy_s,
            })
            self.get_logger().info(
                f"HEALTH_RECOVERED drone={ev.drone_id} active={list(snapshot.active_for_assignment_ids)} lost={list(snapshot.lost_ids)}"
            )
            self._dirty = True

        health_sig = (tuple(sorted(snapshot.states.items())), snapshot.lost_ids)
        if health_sig != self._last_health_signature:
            self._last_health_signature = health_sig
            self._publish_health(snapshot, now_wall)

        safety_report = self.safety_monitor.check(
            snapshot.healthy_positions,
            snapshot.healthy_velocities,
            now_wall,
        )
        self._last_safety_report = safety_report
        for v in safety_report.violations:
            self.get_logger().warning(
                f"SAFETY_VIOLATION kind={v.kind} drones={list(v.drone_ids)} "
                f"measured={v.measured:.3f} limit={v.limit:.3f} total={self.safety_monitor.total_violations}"
            )
        if safety_report.violations:
            self._publish_safety(safety_report, now_wall)

        self._recompute_and_publish(snapshot)

    def _recompute_and_publish(self, snapshot: HealthSnapshot) -> None:
        preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss = self._config()
        live_positions = snapshot.healthy_positions

        if rebalance_on_loss:
            active_ids = snapshot.active_for_assignment_ids
            all_active_online = all(did in live_positions for did in active_ids) and len(active_ids) > 0
            fleet_key: tuple = ("active", active_ids, all_active_online)
        else:
            active_ids = tuple(range(1, self.n_drones + 1))
            fleet_key = ("all", len(live_positions) == self.n_drones)

        sig = (preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss, fleet_key)
        if not self._dirty and sig == self._assigned_signature:
            return

        previous_xyz = {t.drone_id: t.xyz for t in self._targets}
        if not active_ids:
            self._targets = ()
            total_cost = 0.0
        elif use_hungarian and live_positions:
            slots = preset_slots(
                preset,
                len(active_ids),
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
            )
            fallback_by_id = {did: slot.xyz for did, slot in zip(active_ids, slots)}
            pos_map = {
                did: live_positions.get(did, previous_xyz.get(did, fallback_by_id[did]))
                for did in active_ids
            }
            res = assign_hungarian(pos_map, slots)
            self._targets = res.targets
            total_cost = res.total_cost_m
        else:
            slots = preset_slots(
                preset,
                len(active_ids),
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
            )
            self._targets = tuple(
                FormationTarget(drone_id=did, x=s.x, y=s.y, z=s.z, yaw=s.yaw)
                for did, s in zip(active_ids, slots)
            )
            total_cost = 0.0

        self._assigned_signature = sig
        self._dirty = False
        self.get_logger().info(
            f"ASSIGNMENT preset={preset} hungarian={use_hungarian} "
            f"assigned={len(self._targets)}/{self.n_drones} live={len(live_positions)} "
            f"lost={list(snapshot.lost_ids)} cost={total_cost:.3f}m "
            f"targets={[(t.drone_id, round(t.x, 2), round(t.y, 2)) for t in self._targets]}"
        )
        self._publish_formation(preset)

    def _publish_periodic(self) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        snapshot = self.health_monitor.evaluate(now_mono, now_wall)
        preset, *_ = self._config()
        self._publish_formation(preset)
        self._publish_health(snapshot, now_wall)
        self._publish_safety(self._last_safety_report, now_wall)
        self.fault_stats_publisher.publish(String(data=json.dumps(self.fault_injector.stats_dict())))

    def _publish_safety(self, report: SafetyTickReport, now_wall: float) -> None:
        payload = self.safety_monitor.to_payload(report, now_wall)
        self.safety_publisher.publish(String(data=json.dumps(payload)))

    def _publish_health(self, snapshot: HealthSnapshot, now_wall: float) -> None:
        payload = {
            "wall_time_s": now_wall,
            "stale_timeout_s": self.health_monitor.stale_timeout_s,
            "healthy_ids": list(snapshot.healthy_ids),
            "lost_ids": list(snapshot.lost_ids),
            "active_for_assignment_ids": list(snapshot.active_for_assignment_ids),
            "states": {str(k): v for k, v in snapshot.states.items()},
            "recent_events": self._recent_events[-10:],
        }
        self.health_publisher.publish(String(data=json.dumps(payload)))

    def _publish_formation(self, preset: str) -> None:
        message = DesiredFormation()
        message.formation_type = formation_type_code(preset)
        message.targets = [
            DesiredDronePose(
                drone_id=target.drone_id,
                x=target.x,
                y=target.y,
                z=target.z,
                yaw=target.yaw,
            )
            for target in self._targets
        ]
        self.publisher.publish(message)


def main() -> None:
    """Start the master formation publisher."""
    rclpy.init()
    node = MasterNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
