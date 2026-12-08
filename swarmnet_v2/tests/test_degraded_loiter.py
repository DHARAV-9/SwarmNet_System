"""Unit tests for hold-last-command vs degraded_safe_loiter follower state machine."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_follower"))

from swarmnet_follower.degraded_loiter import (
    BEHAVIOR_DEGRADED_LOITER,
    BEHAVIOR_HOLD_LAST,
    STATE_DEGRADED,
    STATE_NORMAL,
    STATE_RECOVERING_DESCENT,
    DegradedLoiterController,
)


def test_hold_last_command_never_degrades_or_climbs() -> None:
    ctrl = DegradedLoiterController(behavior_mode=BEHAVIOR_HOLD_LAST)
    ctrl.on_desired_received((-2.0, -1.0, 2.5, 0.0), 10.0)
    step = ctrl.step(now_mono_s=25.0, measured_pos=(-2.02, -0.98, 2.5))
    assert step.state == STATE_NORMAL
    assert step.target == (-2.0, -1.0, 2.5, 0.0)
    assert ctrl.degraded_entries == 0


def test_degraded_safe_loiter_ignores_short_heartbeat_gap_and_ground_idle() -> None:
    ctrl = DegradedLoiterController(behavior_mode=BEHAVIOR_DEGRADED_LOITER)
    ctrl.on_desired_received((0.0, -1.0, 2.5, 0.0), 10.0)
    # On ground (z < 1.0 m) must not climb.
    ground_step = ctrl.step(now_mono_s=20.0, measured_pos=(0.0, -1.0, 0.1))
    assert ground_step.state == STATE_NORMAL

    # Airborne with 1.0 Hz normal heartbeats (< 1.5 s threshold) stays NORMAL.
    ctrl.on_desired_received((0.0, -1.0, 2.5, 0.0), 21.0)
    air_step = ctrl.step(now_mono_s=22.4, measured_pos=(0.02, -1.02, 2.48))
    assert air_step.state == STATE_NORMAL
    assert air_step.target == (0.0, -1.0, 2.5, 0.0)


def test_degraded_safe_loiter_climbs_at_1_5s_and_recovers_after_health_and_0_5s() -> None:
    ctrl = DegradedLoiterController(
        behavior_mode=BEHAVIOR_DEGRADED_LOITER,
        t_degrade_s=1.5,
        safe_altitude_offset_m=1.5,
        restore_hold_s=0.5,
        descent_rate_mps=0.75,
    )
    ctrl.on_desired_received((-2.0, -1.0, 2.5, 0.0), 10.0)
    assert ctrl.step(now_mono_s=11.49, measured_pos=(-1.95, -1.03, 2.51)).state == STATE_NORMAL

    # Cross T_degrade = 1.5 s -> enter DEGRADED, lock measured XY, climb to 4.0 m.
    degraded = ctrl.step(now_mono_s=11.55, measured_pos=(-1.95, -1.03, 2.51))
    assert degraded.state == STATE_DEGRADED
    assert degraded.entered_degraded
    assert degraded.target == pytest.approx((-1.95, -1.03, 4.0, 0.0))

    # Master marked drone LOST before outage ends -> restore must wait for HEALTHY + 0.5 s fresh formation.
    ctrl.on_health_status(healthy_ids={1, 2, 4, 5}, drone_id=3)
    ctrl.on_desired_received((-1.0, -1.38, 2.5, 0.0), 18.0)
    still_wait = ctrl.step(now_mono_s=18.6, measured_pos=(-1.95, -1.03, 4.0))
    assert still_wait.state == STATE_DEGRADED

    # Master marks HEALTHY + delivers fresh formation -> 0.5 s hold -> RECOVERING_DESCENT holding locked XY.
    ctrl.on_health_status(healthy_ids={1, 2, 3, 4, 5}, drone_id=3)
    ctrl.on_desired_received((-1.0, -1.38, 2.5, 0.0), 19.0)
    before_hold = ctrl.step(now_mono_s=19.4, measured_pos=(-1.95, -1.03, 4.0))
    assert before_hold.state == STATE_DEGRADED

    # Heartbeat continues cleanly past 0.5 s -> begin smooth descent at locked XY.
    desc_start = ctrl.step(now_mono_s=19.55, measured_pos=(-1.95, -1.03, 4.0))
    assert desc_start.state == STATE_RECOVERING_DESCENT
    assert desc_start.target[0] == pytest.approx(-1.95)
    assert desc_start.target[1] == pytest.approx(-1.03)
    assert 3.7 < desc_start.target[2] < 4.0

    # Complete descent at 0.75 m/s over ~2.0 s under continued 1 Hz heartbeats -> NORMAL at new circle target.
    t = 19.60
    last = desc_start
    next_hb = 20.0
    while t < 23.0 and last.state == STATE_RECOVERING_DESCENT:
        if t >= next_hb:
            ctrl.on_desired_received((-1.0, -1.38, 2.5, 0.0), t)
            next_hb += 1.0
        last = ctrl.step(now_mono_s=t, measured_pos=(-1.95, -1.03, last.target[2]))
        t += 0.05
    assert last.state == STATE_NORMAL
    assert last.exited_degraded
    assert last.target == pytest.approx((-1.0, -1.38, 2.5, 0.0))


def test_re_outage_during_descent_returns_to_4m_without_stacking_offset() -> None:
    ctrl = DegradedLoiterController(behavior_mode=BEHAVIOR_DEGRADED_LOITER)
    ctrl.on_desired_received((0.0, 0.0, 2.5, 0.0), 10.0)
    ctrl.step(now_mono_s=11.6, measured_pos=(0.0, 0.0, 2.5))
    assert ctrl.state == STATE_DEGRADED
    ctrl.on_desired_received((1.0, 0.0, 2.5, 0.0), 14.0)
    ctrl.step(now_mono_s=14.6, measured_pos=(0.0, 0.0, 4.0))
    assert ctrl.state == STATE_RECOVERING_DESCENT

    re_degraded = ctrl.step(now_mono_s=15.6, measured_pos=(0.0, 0.0, 3.2))
    assert re_degraded.state == STATE_DEGRADED
    assert re_degraded.target[2] == pytest.approx(4.0)
