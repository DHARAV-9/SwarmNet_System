#!/usr/bin/env python3
"""Stream Gazebo Harmonic ground-truth poses, sim time, and RTF over UDP."""

from __future__ import annotations

import argparse
import json
import re
import socket
import threading
import time

from gz.msgs10 import pose_v_pb2, world_stats_pb2
from gz.transport13 import Node

MODEL_PATTERN = re.compile(r"^x500(?:_mono_cam)?_(\d+)$")


class TruthState:
    """Thread-safe snapshot of latest Gazebo poses and simulation clock."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.poses: dict[str, list[float]] = {}
        self.sim_time_s: float | None = None
        self.gz_rtf: float | None = None
        self.pose_wall_s: float | None = None

    def on_poses(self, msg: pose_v_pb2.Pose_V) -> None:
        updated: dict[str, list[float]] = {}
        for pose in msg.pose:
            match = MODEL_PATTERN.match(pose.name)
            if match is None:
                continue
            drone_id = str(int(match.group(1)) + 1)
            pos = pose.position
            updated[drone_id] = [float(pos.x), float(pos.y), float(pos.z)]
        if not updated:
            return
        with self.lock:
            self.poses.update(updated)
            self.pose_wall_s = time.time()

    def on_stats(self, msg: world_stats_pb2.WorldStatistics) -> None:
        sim_time_s = float(msg.sim_time.sec) + float(msg.sim_time.nsec) * 1e-9
        with self.lock:
            self.sim_time_s = sim_time_s
            self.gz_rtf = float(msg.real_time_factor)

    def snapshot(self) -> dict | None:
        with self.lock:
            if not self.poses or self.sim_time_s is None:
                return None
            return {
                "wall_time_s": time.time(),
                "pose_wall_s": self.pose_wall_s,
                "sim_time_s": self.sim_time_s,
                "gz_rtf": self.gz_rtf,
                "poses": dict(self.poses),
            }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="default")
    parser.add_argument("--target-host", default="ros2_nodes")
    parser.add_argument("--port", type=int, default=17000)
    parser.add_argument("--rate-hz", type=float, default=20.0)
    args = parser.parse_args()

    state = TruthState()
    node = Node()
    pose_topic = f"/world/{args.world}/pose/info"
    stats_topic = f"/world/{args.world}/stats"
    if not node.subscribe(pose_v_pb2.Pose_V, pose_topic, state.on_poses):
        raise RuntimeError(f"Failed to subscribe to {pose_topic}")
    if not node.subscribe(world_stats_pb2.WorldStatistics, stats_topic, state.on_stats):
        raise RuntimeError(f"Failed to subscribe to {stats_topic}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / args.rate_hz
    print(f"Streaming Gazebo truth from {pose_topic} and {stats_topic} to {args.target_host}:{args.port}", flush=True)
    try:
        while True:
            payload = state.snapshot()
            if payload is not None:
                sock.sendto(json.dumps(payload).encode("utf-8"), (args.target_host, args.port))
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
