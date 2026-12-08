"""ROS2 node recording Gazebo truth, measured DroneState, target, sim and wall time."""

from __future__ import annotations

import json
import math
import signal
import socket
import threading
import time
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarmnet_msgs.msg import DesiredFormation, DroneState

from swarmnet_metrics.stats import SampleRow, compute_summary, make_sample_row, write_csv, write_summary

NAN3 = (math.nan, math.nan, math.nan)


class MetricCollector(Node):
    """Collect synchronized Gazebo truth, estimated pose, target, and sim/wall times."""

    def __init__(self) -> None:
        super().__init__("swarmnet_metric_collector")
        self.declare_parameter("n_drones", 2)
        self.declare_parameter("truth_port", 17000)
        self.declare_parameter("truth_timeout_s", 2.0)
        self.declare_parameter("state_timeout_s", 2.0)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("duration_s", 0.0)
        self.declare_parameter("csv_path", "/evidence/step6_metrics.csv")
        self.declare_parameter("summary_path", "/evidence/step6_summary.json")
        self.declare_parameter("preserve_omitted_targets", False)

        self.n_drones = int(self.get_parameter("n_drones").value)
        self.truth_port = int(self.get_parameter("truth_port").value)
        self.truth_timeout_s = float(self.get_parameter("truth_timeout_s").value)
        self.state_timeout_s = float(self.get_parameter("state_timeout_s").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.duration_s = float(self.get_parameter("duration_s").value)
        self.csv_path = Path(self.get_parameter("csv_path").value)
        self.summary_path = Path(self.get_parameter("summary_path").value)
        self.preserve_omitted_targets = bool(self.get_parameter("preserve_omitted_targets").value)

        self.start_mono = time.monotonic()
        self.rows: list[SampleRow] = []
        self.done = False
        self.flushed = False

        self.states: dict[int, tuple[float, DroneState]] = {}
        self.targets: dict[int, tuple[float, float, float]] = {}

        self.truth_lock = threading.Lock()
        self.gt_poses: dict[int, tuple[float, float, float]] = {}
        self.sim_time_s: float = math.nan
        self.gz_rtf: float = math.nan
        self.truth_mono: float = 0.0

        self._stop_event = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", self.truth_port))
        self._sock.settimeout(0.2)
        self._truth_thread = threading.Thread(target=self._recv_truth, daemon=True)
        self._truth_thread.start()

        formation_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self.on_formation, formation_qos)
        for drone_id in range(1, self.n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self.on_state(did, msg),
                10,
            )

        self.create_timer(1.0 / self.rate_hz, self.sample, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _recv_truth(self) -> None:
        while not self._stop_event.is_set():
            try:
                data, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            poses = {}
            for key, coords in payload.get("poses", {}).items():
                if len(coords) == 3:
                    poses[int(key)] = (float(coords[0]), float(coords[1]), float(coords[2]))
            sim_t = payload.get("sim_time_s")
            gz_rtf = payload.get("gz_rtf")
            with self.truth_lock:
                self.gt_poses.update(poses)
                self.sim_time_s = float(sim_t) if sim_t is not None else math.nan
                self.gz_rtf = float(gz_rtf) if gz_rtf is not None else math.nan
                self.truth_mono = time.monotonic()

    def on_state(self, drone_id: int, message: DroneState) -> None:
        self.states[drone_id] = (time.monotonic(), message)

    def on_formation(self, message: DesiredFormation) -> None:
        updated = {
            int(target.drone_id): (float(target.x), float(target.y), float(target.z))
            for target in message.targets
        }
        if self.preserve_omitted_targets:
            self.targets.update(updated)
        else:
            self.targets = updated

    def sample(self) -> None:
        if self.done:
            return
        now_mono = time.monotonic()
        elapsed = now_mono - self.start_mono
        now_wall = time.time()

        with self.truth_lock:
            truth_fresh = self.truth_mono > 0.0 and (now_mono - self.truth_mono) < self.truth_timeout_s
            sim_time_s = self.sim_time_s if truth_fresh else math.nan
            gz_rtf = self.gz_rtf if truth_fresh else math.nan
            gt_snapshot = dict(self.gt_poses) if truth_fresh else {}

        for drone_id in range(1, self.n_drones + 1):
            gt = gt_snapshot.get(drone_id, NAN3)
            target = self.targets.get(drone_id, NAN3)
            state_entry = self.states.get(drone_id)
            if state_entry is not None and (now_mono - state_entry[0]) < self.state_timeout_s:
                msg = state_entry[1]
                est = (float(msg.x), float(msg.y), float(msg.z))
                battery_valid = bool(msg.battery_valid)
                alive = bool(msg.alive)
                comms_healthy = bool(msg.comms_healthy)
            else:
                est = NAN3
                battery_valid = False
                alive = False
                comms_healthy = False

            self.rows.append(
                make_sample_row(
                    wall_time_s=now_wall,
                    elapsed_wall_s=elapsed,
                    sim_time_s=sim_time_s,
                    gz_rtf=gz_rtf,
                    drone_id=drone_id,
                    gt=gt,
                    est=est,
                    target=target,
                    alive=alive,
                    comms_healthy=comms_healthy,
                    battery_valid=battery_valid,
                )
            )

        if self.duration_s > 0.0 and elapsed >= self.duration_s:
            self.done = True
            self.flush()

    def flush(self) -> dict:
        if self.flushed:
            return {}
        self.flushed = True
        summary = compute_summary(self.rows)
        write_csv(self.csv_path, self.rows)
        write_summary(self.summary_path, summary)
        print(json.dumps({"csv_path": str(self.csv_path), "summary": summary}, indent=2), flush=True)
        return summary

    def close(self) -> None:
        self._stop_event.set()
        try:
            self._sock.close()
        except OSError:
            pass
        if not self.flushed and self.rows:
            self.flush()


def main() -> None:
    rclpy.init()
    node = MetricCollector()

    def _request_stop(_signum, _frame) -> None:
        node.done = True

    signal.signal(signal.SIGTERM, _request_stop)
    signal.signal(signal.SIGINT, _request_stop)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
