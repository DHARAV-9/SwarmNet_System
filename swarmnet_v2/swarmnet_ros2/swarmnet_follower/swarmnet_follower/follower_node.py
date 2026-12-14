"""Relay desired positions to MAVROS2 and publish measured vehicle state."""

from __future__ import annotations

import json
import time
from math import isfinite, isnan

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_follower.degraded_loiter import DegradedLoiterController
from swarmnet_follower.fault_injector import FaultInjector, FaultSpec
from swarmnet_follower.frames import LocalFrame
from swarmnet_follower.telemetry import Telemetry
from swarmnet_follower.topics import state_topic


class FollowerNode(Node):
    """Hold one drone at its target using a continuous MAVROS position stream."""

    def __init__(self) -> None:
        super().__init__("swarmnet_follower")
        self.declare_parameter("drone_id", 1)
        self.declare_parameter("hold_rate_hz", 20.0)
        fixed = ParameterDescriptor(read_only=True)
        self.declare_parameter("telemetry_timeout_s", 2.0, fixed)
        self.declare_parameter("battery_timeout_s", 5.0, fixed)
        self.declare_parameter("heartbeat_timeout_s", 4.0, fixed)
        self.declare_parameter("mavros_local_frame_id", "map", fixed)
        self.declare_parameter("mavros_velocity_frame_id", "base_link", fixed)
        self.declare_parameter("local_origin_world_enu", [float("nan")] * 3, fixed)
        self.declare_parameter("behavior_mode", "hold_last_command", fixed)
        self.declare_parameter("t_degrade_s", 1.5, fixed)
        self.declare_parameter("safe_altitude_offset_m", 1.5, fixed)
        self.declare_parameter("restore_hold_s", 0.5, fixed)
        self.declare_parameter("descent_rate_mps", 0.75, fixed)
        self.drone_id = int(self.get_parameter("drone_id").value)
        self.local_frame_id = self.get_parameter("mavros_local_frame_id").value
        self.velocity_frame_id = self.get_parameter("mavros_velocity_frame_id").value
        origin = tuple(self.get_parameter("local_origin_world_enu").value)
        self.frame = None if len(origin) == 3 and all(map(isnan, origin)) else LocalFrame(origin)
        if self.frame is None:
            self.get_logger().warning("Configure local_origin_world_enu; world position and setpoints are disabled.")
        self.telemetry = Telemetry(
            self.get_parameter("telemetry_timeout_s").value,
            self.get_parameter("battery_timeout_s").value,
            heartbeat_timeout_s=self.get_parameter("heartbeat_timeout_s").value,
        )
        self.fault_injector = FaultInjector()
        self.loiter = DegradedLoiterController(
            behavior_mode=str(self.get_parameter("behavior_mode").value),
            t_degrade_s=float(self.get_parameter("t_degrade_s").value),
            safe_altitude_offset_m=float(self.get_parameter("safe_altitude_offset_m").value),
            restore_hold_s=float(self.get_parameter("restore_hold_s").value),
            descent_rate_mps=float(self.get_parameter("descent_rate_mps").value),
        )
        self._battery_frozen = False
        self._last_behavior_state = self.loiter.state
        self.desired: tuple[float, float, float, float] | None = None
        self.desired_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.desired_velocity_ff: bool = False
        formation_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            DesiredFormation,
            "/swarm/desired_formation",
            self.on_desired_formation,
            formation_qos,
        )
        self.create_subscription(
            String,
            "/swarm/fleet_health",
            self.on_fleet_health,
            formation_qos,
        )
        self.create_subscription(
            String,
            "/swarm/fault_config",
            self.on_fault_config,
            formation_qos,
        )
        namespace = f"/drone_{self.drone_id}/mavros/bridge"
        self.create_subscription(PoseStamped, f"{namespace}/local_position/pose",
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f"{namespace}/local_position/velocity_local",
                                 self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(BatteryState, f"{namespace}/battery", self.on_battery, qos_profile_sensor_data)
        self.create_subscription(State, f"{namespace}/state", self.on_connection, qos_profile_sensor_data)
        self.setpoint_publisher = self.create_publisher(
            PositionTarget,
            f"{namespace}/setpoint_raw/local",
            10,
        )
        self.state_publisher = self.create_publisher(
            DroneState,
            state_topic(self.drone_id),
            10,
        )
        self.fault_status_publisher = self.create_publisher(
            String,
            f"/swarm/drone_{self.drone_id}/fault_status",
            10,
        )
        hold_rate = float(self.get_parameter("hold_rate_hz").value)
        self.create_timer(1.0 / hold_rate, self.publish_hold_setpoint)
        self.create_timer(0.1, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.5, self.publish_fault_status, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_fault_config(self, message: String) -> None:
        """Apply fault injector configuration published on /swarm/fault_config."""
        try:
            spec = FaultSpec.from_json(message.data)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Ignoring invalid /swarm/fault_config: {exc}")
            return
        self.fault_injector.configure(spec)

    def on_fleet_health(self, message: String) -> None:
        """Track HealthMonitor view of this drone unless gated by coordination outage."""
        now_mono = time.monotonic()
        if self.fault_injector.should_drop_coordination_downstream(self.drone_id, now_mono):
            return
        try:
            payload = json.loads(message.data)
            healthy = {int(did) for did in payload.get("healthy_ids", [])}
        except (ValueError, TypeError, json.JSONDecodeError):
            return
        self.loiter.on_health_status(healthy_ids=healthy, drone_id=self.drone_id)

    def on_desired_formation(self, message: DesiredFormation) -> None:
        """Store this follower's desired world ENU pose unless dropped by coordination fault."""
        now_mono = time.monotonic()
        if self.fault_injector.should_drop_coordination_downstream(self.drone_id, now_mono):
            return
        for target in message.targets:
            if target.drone_id == self.drone_id:
                desired = float(target.x), float(target.y), float(target.z), float(target.yaw)
                vel = float(target.vx), float(target.vy), float(target.vz)
                if all(map(isfinite, desired)):
                    self.desired = desired
                    if bool(target.velocity_ff) and all(map(isfinite, vel)):
                        self.desired_velocity = vel
                        self.desired_velocity_ff = True
                    else:
                        self.desired_velocity = (0.0, 0.0, 0.0)
                        self.desired_velocity_ff = False
                    self.loiter.on_desired_received(desired, now_mono)
                return

    def on_pose(self, message: PoseStamped) -> None:
        position = message.pose.position
        self.telemetry.position = (
            ((position.x, position.y, position.z), time.monotonic())
            if message.header.frame_id == self.local_frame_id else None
        )

    def on_velocity(self, message: TwistStamped) -> None:
        velocity = message.twist.linear
        self.telemetry.velocity = (
            ((velocity.x, velocity.y, velocity.z), time.monotonic())
            if message.header.frame_id in {self.local_frame_id, self.velocity_frame_id} else None
        )

    def on_battery(self, message: BatteryState) -> None:
        self.telemetry.battery = message.percentage, time.monotonic()

    def on_connection(self, message: State) -> None:
        self.telemetry.update_connection(message.connected, time.monotonic())

    def publish_hold_setpoint(self) -> None:
        """Stream a local position target at 20 Hz unless gated by offboard drop injection."""
        now_mono = time.monotonic()
        if self.frame is None or not self.telemetry.connected(now_mono):
            return
        reading = self.telemetry.snapshot(now_mono, self.frame)
        measured_pos = reading.position if reading.alive and all(map(isfinite, reading.position)) else None
        step = self.loiter.step(now_mono_s=now_mono, measured_pos=measured_pos)
        if step.state != self._last_behavior_state:
            self.get_logger().info(
                f"drone_{self.drone_id} behavior_state {self._last_behavior_state} -> {step.state} "
                f"(age={step.desired_age_s} target={step.target})"
            )
            self._last_behavior_state = step.state
        if step.target is None:
            return
        if self.fault_injector.should_drop_offboard_tx(self.drone_id, now_mono):
            return
        x, y, z, yaw = step.target
        lx, ly, lz = self.frame.world_to_local((x, y, z))
        message = PositionTarget()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.local_frame_id
        message.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        message.position.x = lx
        message.position.y = ly
        message.position.z = lz
        message.yaw = float(yaw)
        base_mask = (
            PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        if step.state == "NORMAL" and self.desired_velocity_ff:
            vx, vy, vz = self.desired_velocity
            message.type_mask = base_mask
            message.velocity.x = vx
            message.velocity.y = vy
            message.velocity.z = vz
        else:
            message.type_mask = (
                base_mask
                | PositionTarget.IGNORE_VX
                | PositionTarget.IGNORE_VY
                | PositionTarget.IGNORE_VZ
            )
        self.setpoint_publisher.publish(message)

    def publish_state(self) -> None:
        """Publish measured state, including an unhealthy state on data loss."""
        reading = self.telemetry.snapshot(time.monotonic(), self.frame)
        if reading.alive and not reading.battery_valid and not self._battery_frozen:
            self._battery_frozen = True
            self.get_logger().warning(
                f"drone_{self.drone_id} battery_status frozen/stale (battery_valid=False) while pose/comms alive"
            )
        elif reading.alive and reading.battery_valid and self._battery_frozen:
            self._battery_frozen = False
            self.get_logger().info(f"drone_{self.drone_id} battery_status recovered (battery_valid=True)")
        message = DroneState()
        message.drone_id = self.drone_id
        message.x, message.y, message.z = reading.position
        message.vx, message.vy, message.vz = reading.velocity
        message.battery = reading.battery_percent
        message.battery_valid = reading.battery_valid
        message.alive = reading.alive
        message.comms_healthy = reading.comms_healthy
        message.timestamp = time.time()
        self.state_publisher.publish(message)

    def publish_fault_status(self) -> None:
        """Publish follower behavior state and fault injector drop counters."""
        now_mono = time.monotonic()
        payload = {
            "drone_id": self.drone_id,
            "wall_time_s": time.time(),
            "mono_s": now_mono,
            "behavior_mode": self.loiter.behavior_mode,
            "behavior_state": self.loiter.state,
            "desired_age_s": self.loiter.desired_age_s(now_mono),
            "degraded_entries": self.loiter.degraded_entries,
            "fault_stats": self.fault_injector.stats_dict(),
        }
        self.fault_status_publisher.publish(String(data=json.dumps(payload)))


def main() -> None:
    """Start one follower node."""
    rclpy.init()
    node = FollowerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
