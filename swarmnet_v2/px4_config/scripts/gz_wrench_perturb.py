#!/usr/bin/env python3
"""Apply and clear a timed persistent wrench on a Gazebo Harmonic model."""

from __future__ import annotations

import argparse
import time

from gz.msgs10 import entity_pb2, entity_wrench_pb2
from gz.transport13 import Node


def _wait_for_connections(*pubs, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if all(pub.has_connections() for pub in pubs):
            return
        time.sleep(0.05)
    raise TimeoutError("Timed out waiting for Gazebo wrench topic subscribers")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="default")
    parser.add_argument("--entity", default="x500_0")
    parser.add_argument("--fx", type=float, default=8.0)
    parser.add_argument("--fy", type=float, default=0.0)
    parser.add_argument("--fz", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=3.0)
    args = parser.parse_args()

    node = Node()
    persistent_topic = f"/world/{args.world}/wrench/persistent"
    clear_topic = f"/world/{args.world}/wrench/clear"
    persistent_pub = node.advertise(persistent_topic, entity_wrench_pb2.EntityWrench)
    clear_pub = node.advertise(clear_topic, entity_pb2.Entity)
    if not persistent_pub.valid() or not clear_pub.valid():
        raise RuntimeError(f"Failed to advertise wrench topics on world {args.world}")

    _wait_for_connections(persistent_pub, clear_pub)
    time.sleep(0.1)

    target = entity_pb2.Entity()
    target.name = args.entity
    target.type = entity_pb2.Entity.MODEL

    cmd = entity_wrench_pb2.EntityWrench()
    cmd.entity.CopyFrom(target)
    cmd.wrench.force.x = args.fx
    cmd.wrench.force.y = args.fy
    cmd.wrench.force.z = args.fz

    if not persistent_pub.publish(cmd):
        raise RuntimeError(f"Failed to publish wrench on {persistent_topic}")
    print(
        f"Applied persistent wrench force=({args.fx}, {args.fy}, {args.fz}) N "
        f"to {args.entity} for {args.duration:.2f} s",
        flush=True,
    )
    try:
        time.sleep(args.duration)
    finally:
        clear_pub.publish(target)
        time.sleep(0.05)
        clear_pub.publish(target)
        print(f"Cleared persistent wrench on {args.entity}", flush=True)


if __name__ == "__main__":
    main()
