"""Unit tests for SafetyMonitor minimum-separation and velocity-limit checks."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_master"))

from swarmnet_master.safety import (
    VIOLATION_MIN_SEPARATION,
    VIOLATION_VELOCITY_LIMIT,
    SafetyMonitor,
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
