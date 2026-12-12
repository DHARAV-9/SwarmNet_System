"""Unit tests for translated formation slots and VirtualLeader kinematics/gates."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.formation import formation_targets, preset_slots  # noqa: E402
from swarmnet_master.virtual_leader import (  # noqa: E402
    STATE_ARRIVED,
    STATE_CANCELLED,
    STATE_CANCELLING,
    STATE_HALTED_ERROR_TIMEOUT,
    STATE_MOVING,
    STATE_PAUSED_ERROR,
    STATE_PAUSED_STALE,
    VirtualLeader,
    VirtualLeaderConfig,
)


def test_preset_slots_translate_rigidly_around_center() -> None:
    """Every preset shifts rigidly by (center_x, center_y) preserving pairwise separations."""
    for preset in ("grid", "v", "circle", "line"):
        base = preset_slots(preset, 5, spacing_m=2.0, altitude_m=2.5, grid_width=3)
        shifted = preset_slots(preset, 5, spacing_m=2.0, altitude_m=2.5, grid_width=3, center_x=15.0, center_y=-8.0)
        for b, s in zip(base, shifted):
            assert s.x == pytest.approx(b.x + 15.0, abs=1e-9)
            assert s.y == pytest.approx(b.y - 8.0, abs=1e-9)
            assert s.z == pytest.approx(b.z, abs=1e-9)

        tgts = formation_targets(preset, 5, spacing_m=2.0, altitude_m=2.5, grid_width=3, center_x=15.0, center_y=-8.0)
        assert [t.drone_id for t in tgts] == [1, 2, 3, 4, 5]


def test_virtual_leader_20m_respects_speed_and_accel_limits() -> None:
    """Straight 20 m flight must obey v<=1.5, |dv/dt|<=0.75, and arrive cleanly."""
    cfg = VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75, goal_tolerance_m=0.5)
    leader = VirtualLeader(cfg)
    now = 100.0
    leader.set_goal(20.0, 0.0, now_mono=now)

    prev_speed = 0.0
    max_observed_speed = 0.0
    max_observed_accel = 0.0
    dt = 0.1
    for _ in range(300):
        now += dt
        step = leader.step(dt_s=dt, now_mono=now, max_drone_error_m=0.1)
        accel = abs(step.speed_mps - prev_speed) / dt
        max_observed_speed = max(max_observed_speed, step.speed_mps)
        max_observed_accel = max(max_observed_accel, accel)
        prev_speed = step.speed_mps
        assert step.center_xy[0] <= 20.0 + 1e-6
        assert step.center_xy[1] == pytest.approx(0.0, abs=1e-9)
        if step.state == STATE_ARRIVED:
            break

    assert leader.state == STATE_ARRIVED
    assert max_observed_speed <= cfg.max_speed_mps + 1e-9
    assert max_observed_accel <= cfg.max_accel_mps2 + 1e-6
    assert math.dist(leader.center_xy, (20.0, 0.0)) <= 0.05


def test_error_slowdown_pause_resume_and_10s_timeout_halt() -> None:
    """Leader slows at 1.0 m error, pauses at >=2.5 m, resumes cleanly, or halts after >10 s pause."""
    cfg = VirtualLeaderConfig(
        max_speed_mps=1.5,
        max_accel_mps2=0.75,
        error_slowdown_m=1.0,
        error_pause_m=2.5,
        pause_timeout_s=10.0,
    )
    leader = VirtualLeader(cfg)
    assert leader.error_speed_scale(0.5) == pytest.approx(1.0)
    assert leader.error_speed_scale(1.75) == pytest.approx(0.5)
    assert leader.error_speed_scale(2.5) == pytest.approx(0.0)

    t = 0.0
    leader.set_goal(20.0, 0.0, now_mono=t)
    # Accelerate up with healthy tracking
    for _ in range(25):
        t += 0.1
        leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=0.2)
    assert leader.speed_mps == pytest.approx(1.5, abs=1e-3)

    # Trigger brief pause (3.0 s) then recover cleanly
    for _ in range(30):
        t += 0.1
        step = leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=3.0)
    assert step.state == STATE_PAUSED_ERROR
    assert step.speed_mps == pytest.approx(0.0)

    t += 0.1
    resumed = leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=0.4)
    assert resumed.state == STATE_MOVING

    # Now pause longer than 10.0 s -> must halt mission cleanly with reason
    for _ in range(105):
        t += 0.1
        step = leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=2.6)
        if step.state == STATE_HALTED_ERROR_TIMEOUT:
            break
    assert step.state == STATE_HALTED_ERROR_TIMEOUT
    assert "10.0s" in step.reason
    assert step.speed_mps == 0.0
    assert step.goal_xy is None


def test_cancel_decelerates_and_stale_halts_immediately() -> None:
    """Cancel ramps speed smoothly to zero; stale-halt stops in place immediately."""
    leader = VirtualLeader(VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75))
    t = 0.0
    leader.set_goal(50.0, 0.0, now_mono=t)
    for _ in range(30):
        t += 0.1
        leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=0.1)
    assert leader.speed_mps == pytest.approx(1.5)

    leader.cancel("user stopped")
    assert leader.state == STATE_CANCELLING
    for _ in range(25):
        t += 0.1
        step = leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=0.1)
    assert step.state == STATE_CANCELLED
    assert step.speed_mps == 0.0

    # New mission interrupted by stale telemetry halts immediately
    leader.set_goal(50.0, 0.0, now_mono=t)
    for _ in range(15):
        t += 0.1
        leader.step(dt_s=0.1, now_mono=t, max_drone_error_m=0.1)
    cx, cy = leader.center_xy
    leader.halt_stale("drone 3 stale")
    assert leader.state == STATE_PAUSED_STALE
    assert leader.speed_mps == 0.0
    assert leader.center_xy == (cx, cy)


def test_config_validation_rejects_bad_limits() -> None:
    """Negative limits or inverted slowdown thresholds must raise ValueError."""
    with pytest.raises(ValueError):
        VirtualLeaderConfig(max_speed_mps=0.0)
    with pytest.raises(ValueError):
        VirtualLeaderConfig(error_slowdown_m=2.5, error_pause_m=2.0)
    with pytest.raises(ValueError):
        VirtualLeader().set_goal(float("nan"), 0.0, now_mono=0.0)
