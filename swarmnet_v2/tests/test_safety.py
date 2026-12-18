"""Unit tests for SafetyMonitor minimum-separation and velocity-limit checks."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_master"))

from swarmnet_master.safety import (
    DEFAULT_HIT_COLLISION_DIST_M,
    DEFAULT_HIT_DRONE_RADIUS_M,
    VIOLATION_MIN_SEPARATION,
    VIOLATION_VELOCITY_LIMIT,
    VIRTUAL_HIT_NOTE,
    HitObstacle,
    SafetyMonitor,
    VirtualHitDetector,
)


def test_safe_hover_records_zero_violations():
    mon = SafetyMonitor(min_separation_m=1.2, max_speed_mps=3.0)
    positions = {
        1: (-2.0, 0.0, 2.5),
        2: (0.0, 0.0, 2.5),
        3: (2.0, 0.0, 2.5),
    }
    velocities = {1: (0.05, 0.0, 0.0), 2: (0.0, -0.1, 0.0), 3: (0.0, 0.0, 0.05)}
    report = mon.check(positions, velocities, wall_time_s=10.0)
    assert report.violations == ()
    assert report.min_observed_separation_m == pytest.approx(2.0)
    assert report.closest_pair == (1, 2)
    assert report.max_observed_speed_mps == pytest.approx(0.1)
    assert mon.total_violations == 0


def test_close_approach_and_excess_speed_log_every_violation():
    mon = SafetyMonitor(min_separation_m=1.2, max_speed_mps=3.0)
    positions = {
        1: (0.0, 0.0, 2.5),
        2: (0.8, 0.0, 2.5),   # 0.8 m from 1 -> violation
        3: (0.8, 0.9, 2.5),   # 0.9 m from 2, ~1.204 m from 1 -> pair (2,3) also violates
        4: (4.0, 0.0, 2.5),
    }
    velocities = {
        1: (3.0, 2.0, 0.0),   # speed sqrt(13) ~= 3.6056 m/s -> violation
        2: (0.5, 0.0, 0.0),
        3: (math.nan, 0.0, 0.0),  # ignored cleanly
        4: (0.0, 0.0, -3.5),  # speed 3.5 m/s -> violation
    }

    report = mon.check(positions, velocities, wall_time_s=50.0)
    sep_violations = [v for v in report.violations if v.kind == VIOLATION_MIN_SEPARATION]
    spd_violations = [v for v in report.violations if v.kind == VIOLATION_VELOCITY_LIMIT]

    assert [(v.drone_ids, round(v.measured, 3)) for v in sep_violations] == [
        ((1, 2), 0.8),
        ((2, 3), 0.9),
    ]
    assert [v.drone_ids for v in spd_violations] == [(1,), (4,)]
    assert mon.separation_violation_count == 2
    assert mon.velocity_violation_count == 2
    assert mon.total_violations == 4
    assert mon.min_ever_separation_m == pytest.approx(0.8)
    assert mon.max_ever_speed_mps == pytest.approx(math.hypot(3.0, 2.0))


def test_limit_updates_and_invalid_limits_rejected():
    mon = SafetyMonitor(min_separation_m=1.2, max_speed_mps=3.0)
    mon.update_limits(min_separation_m=1.5, max_speed_mps=2.0)
    assert mon.min_separation_m == 1.5
    assert mon.max_speed_mps == 2.0
    with pytest.raises(ValueError, match="min_separation_m"):
        mon.update_limits(min_separation_m=0.0)
    with pytest.raises(ValueError, match="max_speed_mps"):
        mon.update_limits(max_speed_mps=math.nan)


def test_virtual_hit_detector_defaults_and_limits():
    det = VirtualHitDetector()
    assert det.drone_radius_m == pytest.approx(DEFAULT_HIT_DRONE_RADIUS_M)
    assert det.collision_distance_m == pytest.approx(DEFAULT_HIT_COLLISION_DIST_M)
    det.update_limits(drone_radius_m=0.45, collision_distance_m=0.90)
    assert det.drone_radius_m == pytest.approx(0.45)
    assert det.collision_distance_m == pytest.approx(0.90)
    payload = det.to_payload()
    assert payload["virtual_only_note"] == VIRTUAL_HIT_NOTE
    with pytest.raises(ValueError, match="drone_radius_m"):
        det.update_limits(drone_radius_m=0.0)
    with pytest.raises(ValueError, match="collision_distance_m"):
        det.update_limits(collision_distance_m=math.nan)


def test_virtual_hit_detector_drone_drone_and_edge_latch():
    det = VirtualHitDetector(drone_radius_m=0.35, collision_distance_m=0.70)
    positions = {1: (0.0, 0.0, 2.5), 2: (0.55, 0.0, 2.5)}
    evs1 = det.check(positions, obstacles=(), wall_time_s=100.0)
    assert [e.drone_id for e in evs1] == [1, 2]
    assert all(e.target_type == "drone_drone" for e in evs1)
    assert "D1 HIT D2" in evs1[0].message
    assert "D2 HIT D1" in evs1[1].message

    # Repeated ticks while overlapping do not spam duplicate hit events
    assert det.check(positions, obstacles=(), wall_time_s=100.2) == ()

    # Separating resets edge latch while crashed marker ledger remains until cleared
    assert det.check({1: (0.0, 0.0, 2.5), 2: (2.0, 0.0, 2.5)}, obstacles=(), wall_time_s=101.0) == ()
    assert set(det.crashed_drones.keys()) == {1, 2}


def test_virtual_hit_detector_building_nofly_and_altitude():
    det = VirtualHitDetector(drone_radius_m=0.35, collision_distance_m=0.70)
    square_bldg = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
    square_nfz = ((9.0, -1.0), (11.0, -1.0), (11.0, 1.0), (9.0, 1.0))

    # 1. Drone at x=1.25 is 0.25m from building edge (< 0.35m) -> hits building even above 5m if fly_over=False
    obs_blocked = (
        HitObstacle("b1", "Block-1", square_bldg, category="building", height_m=5.0, allow_fly_over=False),
        HitObstacle("nf1", "Zone-A", square_nfz, category="nofly"),
    )
    evs = det.check(
        {2: (1.25, 0.0, 8.0), 3: (8.80, 0.0, 2.5)},
        obstacles=obs_blocked,
        wall_time_s=200.0,
    )
    msgs = [e.message for e in evs]
    assert "D2 HIT building (Block-1)" in msgs
    assert "D3 HIT no-fly (Zone-A)" in msgs

    # 2. Fly-over allowed and above known building height + 1m -> no hit
    det.clear_hits()
    obs_over = (
        HitObstacle("b1", "Low-Roof", square_bldg, category="building", height_m=5.0, allow_fly_over=True),
    )
    assert det.check({2: (0.0, 0.0, 6.2)}, obstacles=obs_over, wall_time_s=205.0) == ()

    # Unknown height always blocks even when allow_fly_over=True
    obs_unknown = (
        HitObstacle("b2", "Unknown-H", square_bldg, category="building", height_m=None, allow_fly_over=True),
    )
    evs_unk = det.check({2: (0.0, 0.0, 25.0)}, obstacles=obs_unknown, wall_time_s=206.0)
    assert len(evs_unk) == 1
    assert "D2 HIT building (Unknown-H)" in evs_unk[0].message


def test_virtual_hit_detector_demo_and_clear():
    det = VirtualHitDetector()
    ev = det.trigger_demo_hit(drone_id=2, target_type="building", target_label="Demo Building", position_xy=(4.0, 5.0), wall_time_s=300.0)
    assert ev.demo is True
    assert ev.message == "D2 HIT building (Demo Building)"
    payload = det.to_payload()
    assert payload["total_hits"] == 1
    assert payload["crashed_drones"]["2"]["crashed"] is True
    det.clear_hits()
    cleared = det.to_payload()
    assert cleared["crashed_drones"] == {}
    assert cleared["recent_hits"] == []
