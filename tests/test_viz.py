from __future__ import annotations

import os
import time

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

from swarmnet.viz.pygame_viz import DroneSnapshot, PygameVisualizer, STALE_AFTER_SECONDS


def make_snapshot(
    drone_id: int,
    *,
    x: float = 100.0,
    y: float = 100.0,
    raft_state: str = "follower",
    last_seen: float | None = None,
    alive: bool = True,
) -> DroneSnapshot:
    return DroneSnapshot(
        drone_id=drone_id,
        x=x,
        y=y,
        vx=0.0,
        vy=0.0,
        raft_state=raft_state,
        term=2,
        battery=95.0,
        leader_id=0,
        last_seen=time.time() if last_seen is None else last_seen,
        alive=alive,
    )


def test_viz_excludes_stale_and_dead_drones_from_members_leader_and_slots(monkeypatch):
    monkeypatch.setattr(PygameVisualizer, "_connect_sockets", lambda self: None)
    viz = PygameVisualizer(n_total=5, base_port=6900, fps=30)
    try:
        now = time.time()
        stale_ts = now - STALE_AFTER_SECONDS - 1.0
        viz.snapshots = {
            0: make_snapshot(0, x=200.0, y=200.0, raft_state="follower", last_seen=now),
            1: make_snapshot(1, x=250.0, y=200.0, raft_state="leader", last_seen=now),
            2: make_snapshot(2, x=200.0, y=250.0, raft_state="follower", last_seen=now),
            3: make_snapshot(3, x=50.0, y=50.0, raft_state="leader", last_seen=stale_ts),
            4: make_snapshot(4, x=60.0, y=60.0, raft_state="follower", last_seen=now, alive=False),
        }

        live_ids = [s.drone_id for s in viz._live_snapshots(now)]
        assert live_ids == [0, 1, 2]
        assert viz._leader_id() == 1

        overlay_calls: list[tuple[int, int, str]] = []
        import swarmnet.viz.pygame_viz as pv_mod

        orig_target = pv_mod.formation_target

        def spy_target(waypoint, drone_id, n_total, shape="v", *args, **kwargs):
            overlay_calls.append((drone_id, n_total, shape))
            return orig_target(waypoint, drone_id, n_total, shape, *args, **kwargs)

        monkeypatch.setattr(pv_mod, "formation_target", spy_target)
        viz.formation_shape = "circle"
        viz._draw()

        assert overlay_calls == [(0, 3, "circle"), (1, 3, "circle"), (2, 3, "circle")]
    finally:
        viz.close()
