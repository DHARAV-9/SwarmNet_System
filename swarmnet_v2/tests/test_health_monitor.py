"""Unit tests for HealthMonitor telemetry staleness detection and formation rebalance."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_master"))

from swarmnet_master.assignment import reassign_formation
from swarmnet_master.formation import grid_targets
from swarmnet_master.health_monitor import HEALTH_HEALTHY, HEALTH_LOST, HEALTH_UNKNOWN, HealthMonitor


def test_health_monitor_detects_explicit_unhealthy_flags():
    mon = HealthMonitor(n_drones=5, stale_timeout_s=2.5, recovery_hold_s=0.5)
    for did in range(1, 6):
        mon.record_state(did, received_at_mono=10.0, alive=True, comms_healthy=True, position=(float(did), 0.0, 2.5))

    snap1 = mon.evaluate(now_mono=10.0, now_wall=100.0)
    assert snap1.healthy_ids == (1, 2, 3, 4, 5)
    assert snap1.lost_ids == ()
    assert snap1.newly_lost == ()

    # Follower 3 sees PX4 stall and flips alive=False, comms_healthy=False
    mon.record_state(3, received_at_mono=11.3, alive=False, comms_healthy=False, position=(math.nan, math.nan, math.nan))
    snap2 = mon.evaluate(now_mono=11.3, now_wall=101.3)
    assert snap2.lost_ids == (3,)
    assert snap2.healthy_ids == (1, 2, 4, 5)
    assert snap2.active_for_assignment_ids == (1, 2, 4, 5)
    assert len(snap2.newly_lost) == 1
    assert snap2.newly_lost[0].drone_id == 3
    assert snap2.newly_lost[0].event == HEALTH_LOST


def test_health_monitor_detects_silence_past_stated_timeout():
    mon = HealthMonitor(n_drones=3, stale_timeout_s=2.5)
    for did in (1, 2, 3):
        mon.record_state(did, received_at_mono=20.0, alive=True, comms_healthy=True, position=(float(did), 0.0, 2.5))
    assert mon.evaluate(20.0, 200.0).healthy_ids == (1, 2, 3)

    # Refresh drones 1 and 3, go completely silent on drone 2
    mon.record_state(1, received_at_mono=22.4, alive=True, comms_healthy=True, position=(1.0, 0.0, 2.5))
    mon.record_state(3, received_at_mono=22.4, alive=True, comms_healthy=True, position=(3.0, 0.0, 2.5))
    assert mon.evaluate(22.4, 202.4).lost_ids == ()

    snap = mon.evaluate(22.5, 202.5)
    assert snap.lost_ids == (2,)
    assert snap.active_for_assignment_ids == (1, 3)
    assert snap.newly_lost[0].elapsed_since_last_healthy_s == pytest.approx(2.5)
    assert "telemetry_silence" in snap.newly_lost[0].reason


def test_unknown_startup_does_not_trigger_loss_until_online():
    mon = HealthMonitor(n_drones=2, stale_timeout_s=2.5)
    mon.record_state(1, received_at_mono=1.0, alive=True, comms_healthy=True, position=(0.0, 0.0, 0.2))
    snap = mon.evaluate(1.5, 1.5)
    assert snap.states[1] == HEALTH_HEALTHY
    assert snap.states[2] == HEALTH_UNKNOWN
    assert snap.lost_ids == ()
    assert snap.active_for_assignment_ids == (1, 2)


def test_recovery_requires_hysteresis_and_rebalance_refills_formation():
    mon = HealthMonitor(n_drones=5, stale_timeout_s=2.5, recovery_hold_s=0.5)
    for t in grid_targets(5, grid_width=3, spacing_m=2.0, altitude_m=2.5):
        mon.record_state(t.drone_id, received_at_mono=30.0, alive=True, comms_healthy=True, position=t.xyz)
    mon.evaluate(30.0, 300.0)

    # Lose drone 3
    mon.record_state(3, received_at_mono=31.0, alive=False, comms_healthy=False, position=(math.nan, math.nan, math.nan))
    lost_snap = mon.evaluate(31.0, 301.0)
    assert lost_snap.lost_ids == (3,)
    rebalanced = reassign_formation(
        "grid", lost_snap.healthy_positions, spacing_m=2.0, altitude_m=2.5, grid_width=3
    )
    assert [t.drone_id for t in rebalanced.targets] == [1, 2, 4, 5]
    assert len(rebalanced.targets) == 4

    # Single healthy tick at t=32.0 does not clear LOST immediately before 0.5 s hold
    for did in (1, 2, 4, 5):
        mon.record_state(did, received_at_mono=32.0, alive=True, comms_healthy=True, position=(float(did), 0.0, 2.5))
    mon.record_state(3, received_at_mono=32.0, alive=True, comms_healthy=True, position=(2.0, -1.0, 2.5))
    assert mon.evaluate(32.0, 302.0).lost_ids == (3,)
    for did in (1, 2, 4, 5):
        mon.record_state(did, received_at_mono=32.6, alive=True, comms_healthy=True, position=(float(did), 0.0, 2.5))
    mon.record_state(3, received_at_mono=32.6, alive=True, comms_healthy=True, position=(2.0, -1.0, 2.5))
    rec_snap = mon.evaluate(32.6, 302.6)
    assert rec_snap.lost_ids == ()
    assert len(rec_snap.newly_recovered) == 1
