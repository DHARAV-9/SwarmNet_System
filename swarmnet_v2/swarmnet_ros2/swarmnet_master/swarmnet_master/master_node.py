"""Master formation node publishing preset targets with Hungarian assignment."""

from __future__ import annotations

from math import isfinite
import time

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarmnet_msgs.msg import DesiredDronePose, DesiredFormation, DroneState

from swarmnet_master.assignment import assign_hungarian, reassign_formation
from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationTarget,
    formation_targets,
    formation_type_code,
    normalize_preset,
)
from swarmnet_master.routing import validate_fleet_size


class MasterNode(Node):
    """Latched formation master supporting presets and Hungarian assignment."""

    def __init__(self) -> None:
        super().__init__("swarmnet_master")
        self.declare_parameter("n_drones", 2)
        self.declare_parameter("formation_preset", "grid")
        self.declare_parameter("grid_width", DEFAULT_GRID_WIDTH)
        self.declare_parameter("spacing_m", DEFAULT_SPACING_M)
        self.declare_parameter("altitude_m", DEFAULT_ALTITUDE_M)
        self.declare_parameter("use_hungarian", True)
        self.declare_parameter("rebalance_on_loss", False)
        self.declare_parameter("state_timeout_s", 2.5)

        self.n_drones = int(self.get_parameter("n_drones").value)
        validate_fleet_size(self.n_drones)
        self.state_timeout_s = float(self.get_parameter("state_timeout_s").value)

        self._states: dict[int, tuple[float, DroneState]] = {}
        self._targets: tuple[FormationTarget, ...] = ()
        self._assigned_signature: tuple | None = None
        self._dirty = True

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
        self.add_on_set_parameters_callback(self._on_parameters_set)

        self._recompute_and_publish()
        self.create_timer(0.1, self._on_tick)
        self.create_timer(1.0, self._publish_current)

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        self._states[drone_id] = (time.monotonic(), msg)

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
        }
        for p in params:
            if p.name in values:
                values[p.name] = p.value
        try:
            normalize_preset(str(values["formation_preset"]))
            gw = int(values["grid_width"])
            sp = float(values["spacing_m"])
            alt = float(values["altitude_m"])
            if gw < 1 or not isfinite(sp) or sp <= 0 or not isfinite(alt) or alt <= 0:
                raise ValueError("grid_width, spacing_m, and altitude_m must be finite and positive")
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        self._dirty = True
        return SetParametersResult(successful=True)

    def _healthy_positions(self, now: float) -> dict[int, tuple[float, float, float]]:
        healthy: dict[int, tuple[float, float, float]] = {}
        for drone_id in range(1, self.n_drones + 1):
            entry = self._states.get(drone_id)
            if entry is None or (now - entry[0]) >= self.state_timeout_s:
                continue
            msg = entry[1]
            if not (msg.alive and msg.comms_healthy):
                continue
            pos = (float(msg.x), float(msg.y), float(msg.z))
            if all(map(isfinite, pos)):
                healthy[drone_id] = pos
        return healthy

    def _on_tick(self) -> None:
        self._recompute_and_publish()

    def _recompute_and_publish(self) -> None:
        preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss = self._config()
        live_positions = self._healthy_positions(time.monotonic())

        if rebalance_on_loss:
            fleet_key: tuple = ("active", tuple(sorted(live_positions)))
        else:
            fleet_key = ("all", len(live_positions) == self.n_drones)

        sig = (preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss, fleet_key)
        if not self._dirty and sig == self._assigned_signature:
            return

        previous_xyz = {t.drone_id: t.xyz for t in self._targets}
        if rebalance_on_loss and live_positions:
            if use_hungarian:
                res = reassign_formation(
                    preset,
                    live_positions,
                    spacing_m=spacing_m,
                    altitude_m=altitude_m,
                    grid_width=grid_width,
                )
                self._targets = res.targets
                total_cost = res.total_cost_m
            else:
                from swarmnet_master.formation import preset_slots

                active_ids = sorted(live_positions)
                slots = preset_slots(
                    preset, len(active_ids), spacing_m=spacing_m, altitude_m=altitude_m, grid_width=grid_width
                )
                self._targets = tuple(
                    FormationTarget(drone_id=did, x=s.x, y=s.y, z=s.z, yaw=s.yaw)
                    for did, s in zip(active_ids, slots)
                )
                total_cost = float("nan")
        elif rebalance_on_loss and self._targets:
            # Avoid publishing empty targets if every stream transiently drops before any drone stays up.
            self._targets = ()
            total_cost = 0.0
        elif use_hungarian and live_positions:
            pos_map = dict(live_positions)
            defaults = formation_targets(
                preset,
                self.n_drones,
                grid_width=grid_width,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
            )
            default_by_id = {t.drone_id: t.xyz for t in defaults}
            for drone_id in range(1, self.n_drones + 1):
                if drone_id not in pos_map:
                    pos_map[drone_id] = previous_xyz.get(drone_id, default_by_id[drone_id])
            res = reassign_formation(
                preset,
                pos_map,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
            )
            self._targets = res.targets
            total_cost = res.total_cost_m
        else:
            self._targets = tuple(
                formation_targets(
                    preset,
                    self.n_drones,
                    grid_width=grid_width,
                    spacing_m=spacing_m,
                    altitude_m=altitude_m,
                )
            )
            total_cost = 0.0

        self._assigned_signature = sig
        self._dirty = False
        self.get_logger().info(
            f"ASSIGNMENT preset={preset} hungarian={use_hungarian} "
            f"assigned={len(self._targets)}/{self.n_drones} live={len(live_positions)} "
            f"cost={total_cost:.3f}m targets={[(t.drone_id, round(t.x, 2), round(t.y, 2)) for t in self._targets]}"
        )
        self._publish_current()

    def _publish_current(self) -> None:
        preset, *_ = self._config()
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
