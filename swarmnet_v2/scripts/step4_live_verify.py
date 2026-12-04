"""Verify follower_node against a live PX4 SITL vehicle and PX4 process kill."""

from __future__ import annotations

import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from swarmnet_msgs.msg import DesiredDronePose, DesiredFormation, DroneState

KILL_REQUEST_FILE = Path("/evidence/.step4_kill_request")
KILL_DONE_FILE = Path("/evidence/.step4_kill_done")
STATED_TIMEOUT_S = 2.0
TIMER_PERIOD_S = 0.1


class Step4LiveVerifier(Node):
    """Drive one live PX4 vehicle via follower_node and verify state tracking and staleness."""

    def __init__(self) -> None:
        super().__init__("step4_live_verifier")
        self.states: list[tuple[float, DroneState]] = []
        self.mavros_pose: tuple[float, PoseStamped] | None = None
        self.mavros_pose_count = 0
        self.mavros_state: State | None = None

        formation_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.desired_pub = self.create_publisher(DesiredFormation, "/swarm/desired_formation", formation_qos)
        self.create_subscription(DroneState, "/swarm/drone_1/state", self.on_drone_state, 10)
        self.create_subscription(
            PoseStamped, "/drone_1/mavros/bridge/local_position/pose", self.on_mavros_pose, qos_profile_sensor_data
        )
        self.create_subscription(State, "/drone_1/mavros/bridge/state", self.on_mavros_state, qos_profile_sensor_data)
        self.mode_client = self.create_client(SetMode, "/drone_1/mavros/bridge/set_mode")
        self.arm_client = self.create_client(CommandBool, "/drone_1/mavros/bridge/cmd/arming")

    def on_drone_state(self, msg: DroneState) -> None:
        self.states.append((time.time(), msg))

    def on_mavros_pose(self, msg: PoseStamped) -> None:
        self.mavros_pose = (time.time(), msg)
        self.mavros_pose_count += 1

    def on_mavros_state(self, msg: State) -> None:
        self.mavros_state = msg

    def wait_for(self, label: str, predicate, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f"Timeout waiting for: {label}")

    def latest_state(self) -> DroneState | None:
        return self.states[-1][1] if self.states else None

    def publish_target(self, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        msg = DesiredFormation(targets=[DesiredDronePose(drone_id=1, x=x, y=y, z=z, yaw=yaw)])
        self.desired_pub.publish(msg)

    def call_mode(self, mode: str) -> None:
        req = SetMode.Request(custom_mode=mode)
        fut = self.mode_client.call_async(req)
        self.wait_for(f"set_mode {mode}", fut.done, 10.0)
        res = fut.result()
        print(f"set_mode({mode}) -> mode_sent={res.mode_sent}", flush=True)
        if not res.mode_sent:
            raise RuntimeError(f"PX4 rejected set_mode({mode})")

    def call_arm(self, arm: bool) -> None:
        req = CommandBool.Request(value=arm)
        fut = self.arm_client.call_async(req)
        self.wait_for(f"arm({arm})", fut.done, 10.0)
        res = fut.result()
        print(f"arm({arm}) -> success={res.success} result={res.result}", flush=True)
        if not res.success:
            raise RuntimeError(f"PX4 rejected arm({arm}): result={res.result}")

    def run(self) -> None:
        KILL_REQUEST_FILE.unlink(missing_ok=True)
        KILL_DONE_FILE.unlink(missing_ok=True)

        # 1. Wait for live MAVROS & follower_node healthy state on ground
        self.wait_for(
            "live follower state healthy and MAVROS services ready",
            lambda: (
                self.latest_state() is not None
                and self.latest_state().alive
                and self.latest_state().comms_healthy
                and self.mavros_pose is not None
                and self.mavros_state is not None
                and self.mavros_state.connected
                and self.mode_client.service_is_ready()
                and self.arm_client.service_is_ready()
            ),
            45.0,
        )

        # Publish desired hover target z=2.0 BEFORE arming; confirm state stays near ground
        self.publish_target(0.0, 0.0, 2.0)
        prestream_end = time.monotonic() + 2.5
        self.wait_for("prestream setpoints from follower_node", lambda: time.monotonic() >= prestream_end, 4.0)
        ground_state = self.latest_state()
        ground_mavros = self.mavros_pose[1].pose.position
        print(
            f"GROUND_CHECK desired=(0.0, 0.0, 2.0) "
            f"follower_state=({ground_state.x:.3f}, {ground_state.y:.3f}, {ground_state.z:.3f}) "
            f"mavros_pose=({ground_mavros.x:.3f}, {ground_mavros.y:.3f}, {ground_mavros.z:.3f}) "
            f"battery={ground_state.battery:.1f}%",
            flush=True,
        )
        assert abs(ground_state.z) < 0.35, f"Expected ground z near 0, got {ground_state.z}"
        assert abs(ground_state.z - ground_mavros.z) < 0.2

        # 2. Switch to OFFBOARD and arm; verify follower_node state climbs to ~2.0 m
        self.call_mode("OFFBOARD")
        self.wait_for("mode==OFFBOARD", lambda: self.mavros_state.mode == "OFFBOARD", 10.0)
        self.call_arm(True)
        self.wait_for(
            "aircraft climb to z~2.0m",
            lambda: (
                self.latest_state().alive
                and abs(self.latest_state().z - 2.0) < 0.35
                and abs(self.latest_state().z - self.mavros_pose[1].pose.position.z) < 0.25
            ),
            30.0,
        )
        hover1_state = self.latest_state()
        hover1_mavros = self.mavros_pose[1].pose.position
        print(
            f"HOVER_1 desired=(0.0, 0.0, 2.0) "
            f"follower_state=({hover1_state.x:.3f}, {hover1_state.y:.3f}, {hover1_state.z:.3f}) "
            f"mavros_pose=({hover1_mavros.x:.3f}, {hover1_mavros.y:.3f}, {hover1_mavros.z:.3f})",
            flush=True,
        )

        # 3. Move desired target to x=1.2m East; verify follower_node follows real aircraft movement
        self.publish_target(1.2, 0.0, 2.0)
        self.wait_for(
            "aircraft move to x~1.2m",
            lambda: (
                self.latest_state().alive
                and abs(self.latest_state().x - 1.2) < 0.35
                and abs(self.latest_state().x - self.mavros_pose[1].pose.position.x) < 0.25
            ),
            25.0,
        )
        moved_state = self.latest_state()
        moved_mavros = self.mavros_pose[1].pose.position
        print(
            f"MOVED_CHECK desired=(1.2, 0.0, 2.0) "
            f"follower_state=({moved_state.x:.3f}, {moved_state.y:.3f}, {moved_state.z:.3f}) "
            f"mavros_pose=({moved_mavros.x:.3f}, {moved_mavros.y:.3f}, {moved_mavros.z:.3f})",
            flush=True,
        )

        # 4. Trigger PX4 process kill and verify follower_node detects staleness on its 10 Hz timer
        KILL_REQUEST_FILE.write_text(f"{time.time():.6f}\n", encoding="utf-8")
        print("PX4_KILL_REQUESTED", flush=True)
        self.wait_for(
            "PX4 kill timestamp recorded",
            lambda: KILL_DONE_FILE.exists() and bool(KILL_DONE_FILE.read_text(encoding="utf-8").strip()),
            15.0,
        )
        t_kill = float(KILL_DONE_FILE.read_text(encoding="utf-8").strip())
        pose_at_kill_ts = self.mavros_pose[0] if self.mavros_pose else t_kill
        poses_at_kill = self.mavros_pose_count

        # Collect state ticks for 3.5 s after t_kill (2.0 s timeout + 1.5 s sustained unhealthy tail)
        post_kill_start = len(self.states)
        collect_until = time.monotonic() + 3.5
        self.wait_for("post-kill state window", lambda: time.monotonic() >= collect_until, 5.0)
        poses_after = self.mavros_pose_count
        print(
            f"PX4_KILLED t_kill={t_kill:.6f} last_mavros_pose_ts={pose_at_kill_ts:.6f} "
            f"mavros_poses_during_window={poses_after - poses_at_kill}",
            flush=True,
        )

        post_kill = [(ts, m) for ts, m in self.states[post_kill_start:] if ts >= t_kill]
        for ts, m in post_kill:
            print(
                f"STATE_TICK t={ts:.6f} dt_kill={ts - t_kill:+.3f}s "
                f"alive={m.alive} comms_healthy={m.comms_healthy} "
                f"x={m.x:.3f} battery={m.battery:.1f}",
                flush=True,
            )

        assert len(post_kill) >= 20, f"Expected ~10 Hz state ticks after kill, got {len(post_kill)}"
        first_unhealthy_idx = next(
            (i for i, (_, m) in enumerate(post_kill) if not m.alive and not m.comms_healthy),
            None,
        )
        assert first_unhealthy_idx is not None, "follower_node never flipped alive=False after PX4 kill"
        first_unhealthy_ts, first_unhealthy_msg = post_kill[first_unhealthy_idx]
        latency_from_kill = first_unhealthy_ts - t_kill
        latency_from_last_pose = first_unhealthy_ts - pose_at_kill_ts
        # Allow 2.0 s stated timeout + one 0.1 s timer period + 0.1 s scheduling margin = 2.2 s
        assert latency_from_kill <= STATED_TIMEOUT_S + TIMER_PERIOD_S + 0.1, (
            f"Staleness flip took {latency_from_kill:.3f}s (> {STATED_TIMEOUT_S + TIMER_PERIOD_S + 0.1:.1f}s)"
        )

        # Every tick from first_unhealthy_idx onward must stay not-alive with NaN measurements
        unhealthy_tail = [m for _, m in post_kill[first_unhealthy_idx:]]
        assert len(unhealthy_tail) >= 10, f"Expected >= 10 unhealthy ticks after flip, got {len(unhealthy_tail)}"
        assert all(not m.alive and not m.comms_healthy for m in unhealthy_tail), (
            "State flipped back to alive after staleness"
        )
        assert all(
            all(math.isnan(v) for v in (m.x, m.y, m.z, m.vx, m.vy, m.vz, m.battery))
            for m in unhealthy_tail
        ), "Expected NaN telemetry after staleness"

        print(
            f"PX4_KILL_VERIFIED t_kill={t_kill:.6f} t_flip={first_unhealthy_ts:.6f} "
            f"kill_to_not_alive_s={latency_from_kill:.3f} "
            f"last_pose_to_not_alive_s={latency_from_last_pose:.3f} "
            f"stated_timeout_s={STATED_TIMEOUT_S:.1f} unhealthy_ticks={len(unhealthy_tail)}",
            flush=True,
        )


def main() -> None:
    rclpy.init()
    node = Step4LiveVerifier()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
