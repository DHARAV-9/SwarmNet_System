from __future__ import annotations

import math
import time
from collections import deque
from typing import Any

from swarmnet.comms.fault_sim import FaultSimulator
from swarmnet.core.drone_node import DroneNode
from swarmnet.flocking.formation import formation_target
from swarmnet.flocking.reynolds import Vector2D


class VirtualClock:
    """Deterministic clock for driving DroneNode ticks without sleeping."""

    def __init__(self, wall_start: float | None = None, mono_start: float | None = None) -> None:
        self.wall_now = time.time() if wall_start is None else wall_start
        self.mono_now = time.monotonic() if mono_start is None else mono_start

    def time(self) -> float:
        return self.wall_now

    def monotonic(self) -> float:
        return self.mono_now

    def advance(self, seconds: float) -> None:
        self.wall_now += seconds
        self.mono_now += seconds


class InMemoryBus:
    """In-memory message router replacing ZeroMQ sockets for deterministic tests."""

    def __init__(self) -> None:
        self.queues: dict[int, deque[dict[str, Any]]] = {}
        self.alive: set[int] = set()
        self.broadcasts: list[dict[str, Any]] = []

    def register(self, drone_id: int) -> None:
        self.queues.setdefault(drone_id, deque())
        self.alive.add(drone_id)

    def unregister(self, drone_id: int) -> None:
        self.alive.discard(drone_id)


class InMemoryMessenger:
    """Messenger test double backed by InMemoryBus."""

    def __init__(
        self,
        drone_id: int,
        peer_ids: list[int],
        fault_sim: FaultSimulator | None = None,
        *,
        bus: InMemoryBus,
    ) -> None:
        self.drone_id = drone_id
        self.peer_ids = peer_ids
        self.fault_sim = fault_sim or FaultSimulator(0.0)
        self.bus = bus
        self.sent_count = 0
        self.bus.register(drone_id)

    def send_to(self, peer_id: int, msg: dict[str, Any]) -> bool:
        if self.fault_sim.should_drop():
            return False
        if peer_id not in self.bus.alive:
            return False
        self.bus.queues[peer_id].append(dict(msg))
        self.sent_count += 1
        return True

    def send_to_all(self, msg: dict[str, Any]) -> int:
        sent = 0
        for pid in self.peer_ids:
            if self.send_to(pid, msg):
                sent += 1
        return sent

    def broadcast(self, msg: dict[str, Any]) -> None:
        self.bus.broadcasts.append(dict(msg))

    def drain_all(self, timeout_ms: int = 0) -> list[dict[str, Any]]:
        queue = self.bus.queues[self.drone_id]
        items = list(queue)
        queue.clear()
        return items

    def close(self) -> None:
        self.bus.unregister(self.drone_id)


def build_cluster(monkeypatch, n: int = 5) -> tuple[VirtualClock, InMemoryBus, dict[int, DroneNode]]:
    clock = VirtualClock()
    monkeypatch.setattr(time, "time", clock.time)
    monkeypatch.setattr(time, "monotonic", clock.monotonic)

    bus = InMemoryBus()
    monkeypatch.setattr(
        "swarmnet.core.drone_node.Messenger",
        lambda drone_id, peer_ids, fault_sim=None: InMemoryMessenger(
            drone_id, peer_ids, fault_sim, bus=bus
        ),
    )

    nodes: dict[int, DroneNode] = {}
    for i in range(n):
        nodes[i] = DroneNode(drone_id=i, n_total=n, loss_rate=0.0, seed=100 + i)
        # Stagger initial election timers slightly like launcher.py
        clock.advance(0.05)
    return clock, bus, nodes


def step_cluster(clock: VirtualClock, nodes: dict[int, DroneNode], duration_s: float, dt_s: float = 0.05) -> None:
    steps = max(1, int(round(duration_s / dt_s)))
    for _ in range(steps):
        clock.advance(dt_s)
        for node in list(nodes.values()):
            if node.state.alive:
                node._tick()


def current_leader(nodes: dict[int, DroneNode]) -> DroneNode | None:
    leaders = [
        node
        for node in nodes.values()
        if node.state.alive and node.state.raft_state == "leader"
    ]
    if not leaders:
        return None
    return max(leaders, key=lambda n: n.state.current_term)


def test_kill_follower_reforms_circle_with_remaining_drones(monkeypatch):
    clock, bus, nodes = build_cluster(monkeypatch, n=5)
    step_cluster(clock, nodes, duration_s=1.2)

    leader = current_leader(nodes)
    assert leader is not None

    bus.queues[leader.drone_id].append(
        {"type": "control", "command": "set_waypoint", "x": 400.0, "y": 300.0}
    )
    bus.queues[leader.drone_id].append(
        {"type": "control", "command": "set_formation", "shape": "circle"}
    )
    step_cluster(clock, nodes, duration_s=4.0)

    for node in nodes.values():
        assert node._formation_shape == "circle"
        assert node._alive_count == 5

    # Kill one follower
    follower_id = next(i for i in nodes if i != leader.drone_id)
    bus.queues[follower_id].append({"type": "control", "command": "kill"})
    nodes[follower_id]._tick()
    bus.unregister(follower_id)
    assert not nodes[follower_id].state.alive

    # Advance past gossip expiry + allow remaining 4 drones to converge to 4 circle slots
    step_cluster(clock, nodes, duration_s=8.0)

    survivors = [node for i, node in nodes.items() if i != follower_id]
    alive_ids = sorted(node.drone_id for node in survivors)
    assert len(survivors) == 4

    waypoint = Vector2D(400.0, 300.0)
    for node in survivors:
        assert node._alive_count == 4
        assert list(node._alive_slot_ids) == alive_ids
        assert node.gossip.state_table.get(follower_id) is not None
        assert not node.gossip.state_table.get(follower_id).alive
        expected = formation_target(
            waypoint, node.drone_id, n_total=5, shape="circle", alive_ids=alive_ids
        )
        pos = Vector2D(node.state.x, node.state.y)
        assert pos.distance_to(expected) < 12.0


def test_kill_leader_elects_new_leader_and_continues_formation(monkeypatch):
    clock, bus, nodes = build_cluster(monkeypatch, n=5)
    step_cluster(clock, nodes, duration_s=1.2)

    old_leader = current_leader(nodes)
    assert old_leader is not None
    old_leader_id = old_leader.drone_id
    old_term = old_leader.state.current_term

    # Move waypoint away from default and set circle formation
    bus.queues[old_leader_id].append(
        {"type": "control", "command": "set_waypoint", "x": 260.0, "y": 220.0}
    )
    bus.queues[old_leader_id].append(
        {"type": "control", "command": "set_formation", "shape": "circle"}
    )
    step_cluster(clock, nodes, duration_s=1.0)

    for node in nodes.values():
        assert node._formation_shape == "circle"
        assert math.isclose(node._waypoint.x, 260.0, abs_tol=0.1)
        assert math.isclose(node._waypoint.y, 220.0, abs_tol=0.1)

    # Kill the leader
    bus.queues[old_leader_id].append({"type": "control", "command": "kill"})
    nodes[old_leader_id]._tick()
    bus.unregister(old_leader_id)
    assert not nodes[old_leader_id].state.alive

    # Advance through election timeout, gossip expiry, and circle convergence
    step_cluster(clock, nodes, duration_s=8.0)

    new_leader = current_leader(nodes)
    assert new_leader is not None
    assert new_leader.drone_id != old_leader_id
    assert new_leader.state.current_term > old_term
    assert new_leader._waypoint_announced_term == new_leader.state.current_term
    assert new_leader._formation_shape == "circle"
    assert math.isclose(new_leader._waypoint.x, 260.0, abs_tol=0.1)
    assert math.isclose(new_leader._waypoint.y, 220.0, abs_tol=0.1)

    survivors = [node for i, node in nodes.items() if i != old_leader_id]
    alive_ids = sorted(node.drone_id for node in survivors)
    waypoint = Vector2D(260.0, 220.0)
    for node in survivors:
        assert node.state.leader_id == new_leader.drone_id
        assert node._alive_count == 4
        assert node._formation_shape == "circle"
        expected = formation_target(
            waypoint, node.drone_id, n_total=5, shape="circle", alive_ids=alive_ids
        )
        pos = Vector2D(node.state.x, node.state.y)
        assert pos.distance_to(expected) < 12.0
