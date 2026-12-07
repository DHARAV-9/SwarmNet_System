#!/usr/bin/env python3
"""Drive pre-loss hold, signal PX4 instance kill, and record rebalance convergence."""

from __future__ import annotations

import argparse
import json
from math import dist, isfinite
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from swarmnet_msgs.msg import DesiredFormation, DroneState

KILL_REQUEST_FILE = Path("/evidence/.part1_kill_request")
KILL_DONE_FILE = Path("/evidence/.part1_kill_done")


class RebalanceDriver(Node):
    """Observe /swarm/drone_<id>/state, /swarm/fleet_health, and /swarm/desired_formation."""

    def __init__(self, n_drones: int, target_drone_id: int) -> None:
        super().__init__("part1_rebalance_driver")
        self.n_drones = n_drones
        self.target_drone_id = target_drone_id
        self.targets: dict[int, tuple[float, float, float]] = {}
        self.states: dict[int, tuple[float, DroneState]] = {}
        self.health_payload: dict | None = None
        self.kill_requested_wall_s: float | None = None
        self.follower_unhealthy_wall_s: float | None = None
        self.health_loss_detected_wall_s: float | None = None
        self.rebalanced_formation_wall_s: float | None = None

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, qos)
        self.create_subscription(String, "/swarm/fleet_health", self._on_health, qos)
        for drone_id in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self._on_state(did, msg),
                10,
            )

    def _on_formation(self, msg: DesiredFormation) -> None:
        now_wall = time.time()
        updated = {
            int(t.drone_id): (float(t.x), float(t.y), float(t.z))
            for t in msg.targets
        }
        self.targets = updated
        if (
            self.kill_requested_wall_s is not None
            and self.rebalanced_formation_wall_s is None
            and self.target_drone_id not in updated
            and len(updated) == self.n_drones - 1
        ):
            self.rebalanced_formation_wall_s = now_wall
            print(
                f"[driver] rebalanced DesiredFormation len={len(updated)} dt={now_wall - self.kill_requested_wall_s:.3f}s",
                flush=True,
            )

    def _on_health(self, msg: String) -> None:
        now_wall = time.time()
        payload = json.loads(msg.data)
        self.health_payload = payload
        if (
            self.kill_requested_wall_s is not None
            and self.health_loss_detected_wall_s is None
            and self.target_drone_id in payload.get("lost_ids", [])
        ):
            self.health_loss_detected_wall_s = now_wall
            print(
                f"[driver] HealthMonitor lost_ids={payload.get('lost_ids')} dt={now_wall - self.kill_requested_wall_s:.3f}s",
                flush=True,
            )

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        now_wall = time.time()
        self.states[drone_id] = (time.monotonic(), msg)
        if (
            drone_id == self.target_drone_id
            and self.kill_requested_wall_s is not None
            and self.follower_unhealthy_wall_s is None
            and (not msg.alive or not msg.comms_healthy)
        ):
            self.follower_unhealthy_wall_s = now_wall
            print(
                f"[driver] drone_{drone_id} DroneState alive={msg.alive} comms={msg.comms_healthy} dt={now_wall - self.kill_requested_wall_s:.3f}s",
                flush=True,
            )

    def _spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def max_error_for(self, expected_ids: tuple[int, ...]) -> float | None:
        now = time.monotonic()
        if set(self.targets) != set(expected_ids):
            return None
        errors: list[float] = []
        for did in expected_ids:
            entry = self.states.get(did)
            target = self.targets.get(did)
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
        expected_ids: tuple[int, ...],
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
            err = self.max_error_for(expected_ids)
            if err is not None and err <= tolerance_m:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= stable_s:
                    print(f"[{label}] converged active={list(expected_ids)} max_err={err:.3f}m", flush=True)
                    return
            else:
                stable_since = None
            if now - last_log >= 2.0:
                print(
                    f"[{label}] target_ids={sorted(self.targets)} max_err={f'{err:.3f}m' if err is not None else 'NaN'}",
                    flush=True,
                )
                last_log = now
        raise TimeoutError(f"Timed out waiting for {label} (targets={self.targets})")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--kill-drone-id", type=int, default=3)
    parser.add_argument("--hold-s", type=float, default=10.0)
    parser.add_argument("--tolerance", type=float, default=0.40)
    parser.add_argument("--stable-s", type=float, default=2.0)
    parser.add_argument("--stated-timeout-s", type=float, default=2.5)
    parser.add_argument("--output", default="/evidence/part1_step2_events.json")
    args = parser.parse_args()

    KILL_REQUEST_FILE.unlink(missing_ok=True)
    KILL_DONE_FILE.unlink(missing_ok=True)

    full_ids = tuple(range(1, args.n_drones + 1))
    surviving_ids = tuple(d for d in full_ids if d != args.kill_drone_id)

    rclpy.init()
    node = RebalanceDriver(args.n_drones, args.kill_drone_id)
    try:
        # 1. Hold initial N-drone grid
        node.wait_converged(full_ids, args.tolerance, args.stable_s, 30.0, "pre_loss_init")
        pre_start = time.time()
        node._spin_for(args.hold_s)
        pre_end = time.time()
        pre_targets = {str(k): list(v) for k, v in sorted(node.targets.items())}

        # 2. Request host to SIGKILL target PX4 instance
        node.kill_requested_wall_s = time.time()
        KILL_REQUEST_FILE.write_text(
            json.dumps({
                "drone_id": args.kill_drone_id,
                "px4_instance": args.kill_drone_id - 1,
                "requested_wall_s": node.kill_requested_wall_s,
            }),
            encoding="utf-8",
        )
        print(f"[driver] kill requested for drone {args.kill_drone_id} (instance {args.kill_drone_id - 1})", flush=True)

        # Wait until kill_done arrives and rebalance formation completes convergence
        node.wait_converged(surviving_ids, args.tolerance, args.stable_s, 45.0, "post_loss_rebalance")
        rebal_end = time.time()
        if not KILL_DONE_FILE.exists():
            raise RuntimeError("Host did not write kill-done timestamp file")
        kill_done_info = json.loads(KILL_DONE_FILE.read_text(encoding="utf-8"))
        kill_wall_s = float(kill_done_info["kill_wall_s"])

        # 3. Hold re-filled (N-1)-drone formation cleanly
        node._spin_for(args.hold_s)
        post_end = time.time()
        post_targets = {str(k): list(v) for k, v in sorted(node.targets.items())}

        if node.health_loss_detected_wall_s is None or node.rebalanced_formation_wall_s is None:
            raise RuntimeError("Missing health loss or formation rebalance detection timestamps")

        detection_from_kill_s = node.health_loss_detected_wall_s - kill_wall_s
        rebalance_from_kill_s = node.rebalanced_formation_wall_s - kill_wall_s
        follower_from_kill_s = (
            node.follower_unhealthy_wall_s - kill_wall_s
            if node.follower_unhealthy_wall_s is not None
            else None
        )

        report = {
            "n_drones": args.n_drones,
            "killed_drone_id": args.kill_drone_id,
            "killed_px4_instance": args.kill_drone_id - 1,
            "stated_detection_timeout_s": args.stated_timeout_s,
            "timestamps": {
                "kill_requested_wall_s": node.kill_requested_wall_s,
                "kill_wall_s": kill_wall_s,
                "follower_unhealthy_wall_s": node.follower_unhealthy_wall_s,
                "health_loss_detected_wall_s": node.health_loss_detected_wall_s,
                "rebalanced_formation_wall_s": node.rebalanced_formation_wall_s,
            },
            "latencies_from_kill_s": {
                "follower_unhealthy_s": round(follower_from_kill_s, 3) if follower_from_kill_s is not None else None,
                "master_health_loss_detected_s": round(detection_from_kill_s, 3),
                "formation_rebalanced_s": round(rebalance_from_kill_s, 3),
            },
            "final_health_payload": node.health_payload,
            "phases": [
                {
                    "name": "pre_loss_hold",
                    "start_wall_s": pre_start,
                    "end_wall_s": pre_end,
                    "active_ids": list(full_ids),
                    "targets": pre_targets,
                },
                {
                    "name": "rebalance_transition",
                    "start_wall_s": kill_wall_s,
                    "end_wall_s": rebal_end,
                    "active_ids": list(surviving_ids),
                    "targets": post_targets,
                },
                {
                    "name": "post_rebalance_hold",
                    "start_wall_s": rebal_end,
                    "end_wall_s": post_end,
                    "active_ids": list(surviving_ids),
                    "targets": post_targets,
                },
            ],
        }
        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"REBALANCE_COMPLETE detection_s={detection_from_kill_s:.3f}s rebalance_s={rebalance_from_kill_s:.3f}s", flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
