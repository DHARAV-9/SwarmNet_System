"""Unit tests for translated formation slots and VirtualLeader kinematics/gates."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.formation import (  # noqa: E402
    SPACING_CHANGE_SPEED_SCALE,
    formation_targets,
    preset_slots,
    step_spacing_ramp,
)
from swarmnet_master.safety import SafetyMonitor  # noqa: E402
from swarmnet_master.virtual_leader import (  # noqa: E402
    STATE_ARRIVED,
    STATE_CANCELLED,
    STATE_CANCELLING,
    STATE_HALTED_ERROR_TIMEOUT,
    STATE_IDLE,
    STATE_MOVING,
    STATE_PAUSED_ERROR,
    STATE_PAUSED_STALE,
    VirtualLeader,
    VirtualLeaderConfig,
    build_route_plan,
    estimate_route_eta,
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


def test_route_corner_speed_limits_and_eta_accuracy() -> None:
    """Multi-waypoint route must obey v <= sqrt(a_lat * R) on every fillet and match predicted ETA."""
    cfg = VirtualLeaderConfig(
        max_speed_mps=1.5,
        max_accel_mps2=0.75,
        max_lateral_accel_mps2=0.5,
        corner_fillet_m=3.0,
        goal_tolerance_m=0.5,
    )
    # 90 deg turn at (20, 0) [R=3.0 -> v<=sqrt(1.5)=1.225] and sharp 135 deg turn at (20, 20) [R=1.243 -> v<=0.788]
    wps = [(20.0, 0.0), (20.0, 20.0), (5.0, 5.0), (5.0, 25.0)]
    plan = build_route_plan((0.0, 0.0), wps, cfg)
    assert len(plan.corners) == 3
    for corner in plan.corners:
        expected_cap = min(cfg.max_speed_mps, math.sqrt(cfg.max_lateral_accel_mps2 * corner.radius_m))
        assert corner.speed_limit_mps == pytest.approx(expected_cap, abs=1e-6)
        assert corner.speed_limit_mps < cfg.max_speed_mps
    assert len(plan.preview_xy) > len(wps) + 1

    leader = VirtualLeader(cfg)
    t = 0.0
    dt = 0.05
    leader.set_route(wps, now_mono=t)
    observed_max_v = 0.0
    for _ in range(3000):
        t += dt
        step = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.1)
        observed_max_v = max(observed_max_v, step.speed_mps)
        if step.route_corner_speed_limit_mps is not None and step.route_corner_speed_limit_mps < cfg.max_speed_mps - 1e-4:
            # Allow one dt quantization tolerance on arc exit
            assert step.speed_mps <= step.route_corner_speed_limit_mps + 0.04
        if step.state == STATE_ARRIVED:
            break
    assert leader.state == STATE_ARRIVED
    assert observed_max_v <= cfg.max_speed_mps + 1e-6
    assert abs(t - plan.eta_s) <= 1.0


def test_route_corner_inner_side_follower_separation() -> None:
    """Measure N=5 follower separation through sharp corners to ensure no inner-side compression < 1.2 m."""
    cfg = VirtualLeaderConfig(
        max_speed_mps=1.5,
        max_accel_mps2=0.75,
        max_lateral_accel_mps2=0.5,
        corner_fillet_m=3.0,
        goal_tolerance_m=0.30,
    )
    wps = [(18.0, 0.0), (18.0, 18.0), (0.0, 18.0), (0.0, 0.0)]
    leader = VirtualLeader(cfg)
    slots = preset_slots("grid", 5, spacing_m=2.0, altitude_m=2.5, grid_width=3)
    drones = {idx + 1: [s.x, s.y, s.z] for idx, s in enumerate(slots)}
    zeros = {did: (0.0, 0.0, 0.0) for did in drones}
    safety = SafetyMonitor(min_separation_m=1.2, max_speed_mps=3.0)

    t = 0.0
    dt = 0.05
    tau_lag_s = 0.45  # first-order closed-loop tracking lag
    leader.set_route(wps, now_mono=t)
    min_sep_overall = float("inf")
    min_sep_in_corners = float("inf")
    for _ in range(3000):
        t += dt
        targets = formation_targets(
            "grid", 5, spacing_m=2.0, altitude_m=2.5, grid_width=3,
            center_x=leader.center_x, center_y=leader.center_y,
        )
        max_err = max(math.dist(drones[tgt.drone_id], tgt.xyz) for tgt in targets)
        step = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=max_err)
        alpha = dt / (tau_lag_s + dt)
        for tgt in targets:
            pos = drones[tgt.drone_id]
            pos[0] += alpha * (tgt.x - pos[0])
            pos[1] += alpha * (tgt.y - pos[1])
            pos[2] += alpha * (tgt.z - pos[2])
        rep = safety.check({did: tuple(p) for did, p in drones.items()}, zeros, t)  # type: ignore[arg-type]
        if rep.min_observed_separation_m is not None:
            min_sep_overall = min(min_sep_overall, rep.min_observed_separation_m)
            if step.route_corner_speed_limit_mps is not None and step.route_corner_speed_limit_mps < cfg.max_speed_mps - 1e-4:
                min_sep_in_corners = min(min_sep_in_corners, rep.min_observed_separation_m)
        if step.state == STATE_ARRIVED:
            break

    assert leader.state == STATE_ARRIVED
    assert safety.total_violations == 0
    assert min_sep_in_corners < float("inf")
    assert min_sep_in_corners >= 1.2
    assert min_sep_overall >= 1.2


def test_route_180_degree_reversal_halts_smoothly() -> None:
    """Near-180-degree backtrack stops cleanly at cusp before reversing direction."""
    cfg = VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75, max_lateral_accel_mps2=0.5, corner_fillet_m=3.0)
    wps = [(12.0, 0.0), (0.0, 0.0)]
    leader = VirtualLeader(cfg)
    leader.set_route(wps, now_mono=0.0)
    t = 0.0
    speeds_near_12: list[float] = []
    for _ in range(1200):
        t += 0.05
        step = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05)
        if abs(step.center_xy[0] - 12.0) < 0.15:
            speeds_near_12.append(step.speed_mps)
        if step.state == STATE_ARRIVED:
            break
    assert leader.state == STATE_ARRIVED
    assert min(speeds_near_12) <= 0.15
    assert math.dist(leader.center_xy, (0.0, 0.0)) <= 0.05


def test_estimate_route_eta_caps_and_approximate_flag() -> None:
    """Long routes (>2000m) or iteration-capped runs must fall back to distance / max_speed as approximate."""
    cfg = VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75, max_lateral_accel_mps2=0.5, corner_fillet_m=3.0)
    short_plan = build_route_plan((0.0, 0.0), [(25.0, 0.0), (25.0, 25.0)], cfg)
    assert short_plan.eta_is_approximate is False

    far_plan = build_route_plan((0.0, 0.0), [(3000.0, 0.0)], cfg)
    assert far_plan.eta_is_approximate is True
    assert far_plan.eta_s == pytest.approx(3000.0 / 1.5, rel=1e-6)

    mid_plan = build_route_plan((0.0, 0.0), [(500.0, 0.0)], cfg)
    eta_capped, is_approx = estimate_route_eta(mid_plan, cfg, max_iterations=10, max_exact_length_m=10_000.0)
    assert is_approx is True
    assert eta_capped > 0.0 and eta_capped < 500.0


def test_arrival_chain_hold_and_finish() -> None:
    """VirtualLeader holds in ARRIVED, supports chained route from hold, and finishes to IDLE cleanly."""
    cfg = VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75, goal_tolerance_m=0.30)
    leader = VirtualLeader(cfg, initial_xy=(2.0, -1.0))
    leader.set_goal(10.0, -1.0, now_mono=0.0)
    t = 0.0
    for _ in range(400):
        t += 0.05
        step = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05)
        if step.state == STATE_ARRIVED:
            break
    assert leader.state == STATE_ARRIVED
    assert math.dist(leader.center_xy, (10.0, -1.0)) <= 0.05

    # Unanswered hold stays put across 12 s
    for _ in range(240):
        t += 0.05
        step_hold = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05)
        assert step_hold.state == STATE_ARRIVED
        assert step_hold.speed_mps == 0.0
        assert math.dist(step_hold.center_xy, (10.0, -1.0)) <= 1e-6

    # prepare_chain retains arrived coordinates and clears old route, then chains new leg from (10, -1)
    leader.prepare_chain("holding for next waypoint")
    assert leader.state == STATE_ARRIVED
    assert math.dist(leader.center_xy, (10.0, -1.0)) <= 1e-6
    plan = leader.set_route([(10.0, 9.0)], now_mono=t)
    assert math.dist(plan.waypoints_xy[0], (10.0, 9.0)) <= 1e-6
    assert math.dist(plan.preview_xy[0], (10.0, -1.0)) <= 0.2
    for _ in range(400):
        t += 0.05
        step2 = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05)
        if step2.state == STATE_ARRIVED:
            break
    assert leader.state == STATE_ARRIVED
    assert math.dist(leader.center_xy, (10.0, 9.0)) <= 0.05

    # finish transitions cleanly to IDLE while holding at (10, 9)
    leader.finish("mission finished")
    assert leader.state == STATE_IDLE
    assert math.dist(leader.center_xy, (10.0, 9.0)) <= 0.05
    step_done = leader.step(dt_s=0.05, now_mono=t + 0.05, max_drone_error_m=0.05)
    assert step_done.route_waypoints_xy == ()
    assert step_done.goal_xy is None


def test_virtual_leader_slows_while_spacing_changes_during_motion() -> None:
    """Fleet cruise speed must slow down within accel limits while formation spacing ramps mid-flight."""
    leader = VirtualLeader(VirtualLeaderConfig(max_speed_mps=1.5, max_accel_mps2=0.75))
    t = 0.0
    leader.set_goal(40.0, 0.0, now_mono=t)
    # Accelerate up to full 1.5 m/s cruise first
    for _ in range(60):
        t += 0.05
        step = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05, external_speed_scale=1.0)
    assert step.speed_mps == pytest.approx(1.5, abs=1e-4)

    # Trigger spacing change 2.0 -> 3.0 m at 0.5 m/s (takes 2.0 s); fleet slows to 1.5 * SPACING_CHANGE_SPEED_SCALE
    cur_sp = 2.0
    min_slow_spd = 999.0
    for _ in range(45):
        t += 0.05
        cur_sp, changing = step_spacing_ramp(cur_sp, 3.0, 0.05, max_rate_mps=0.5)
        scale = SPACING_CHANGE_SPEED_SCALE if changing else 1.0
        step = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05, external_speed_scale=scale)
        if changing:
            min_slow_spd = min(min_slow_spd, step.speed_mps)
    assert cur_sp == pytest.approx(3.0)
    assert min_slow_spd <= 1.5 * SPACING_CHANGE_SPEED_SCALE + 0.05
    # After ramp finishes, cruise resumes smoothly back toward 1.5 m/s
    for _ in range(40):
        t += 0.05
        step_resumed = leader.step(dt_s=0.05, now_mono=t, max_drone_error_m=0.05, external_speed_scale=1.0)
    assert step_resumed.speed_mps == pytest.approx(1.5, abs=1e-4)


def test_virtual_leader_speed_change_mid_corner_respects_centripetal_and_accel_limits() -> None:
    """Raising target speed mid-corner must still obey v <= sqrt(a_lat * R) on the arc and accelerate after exit."""
    cfg = VirtualLeaderConfig(
        max_speed_mps=3.0,
        max_accel_mps2=0.75,
        max_lateral_accel_mps2=0.5,
        corner_fillet_m=3.0,
        goal_tolerance_m=0.3,
    )
    leader = VirtualLeader(cfg)
    leader.set_target_speed(0.5)
    t = 0.0
    dt = 0.05
    wps = [(18.0, 0.0), (18.0, 22.0)]
    plan = leader.set_route(wps, now_mono=t)
    c0 = plan.corners[0]
    expected_corner_cap = math.sqrt(cfg.max_lateral_accel_mps2 * c0.radius_m)  # sqrt(0.5 * 3.0) ~= 1.2247

    raised_mid_corner = False
    arc_max_speed = 0.0
    straight_after_speed = 0.0
    prev_spd = 0.0
    for _ in range(1500):
        t += dt
        step = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.05)
        assert abs(step.speed_mps - prev_spd) <= cfg.max_accel_mps2 * dt + 1e-6
        prev_spd = step.speed_mps
        s_now = leader._route_s
        if c0.entry_s <= s_now <= c0.exit_s:
            if not raised_mid_corner:
                raised_mid_corner = True
                leader.set_target_speed(3.0)
            arc_max_speed = max(arc_max_speed, step.speed_mps)
            assert step.speed_mps <= expected_corner_cap + 0.04
        elif raised_mid_corner and s_now > c0.exit_s + 1.0 and step.state == STATE_MOVING:
            straight_after_speed = max(straight_after_speed, step.speed_mps)
        if step.state == STATE_ARRIVED:
            break

    assert raised_mid_corner is True
    assert arc_max_speed <= expected_corner_cap + 0.04
    assert straight_after_speed > expected_corner_cap + 0.5
    assert leader.state == STATE_ARRIVED


def test_virtual_leader_zero_speed_hold_then_resume_goal_and_route() -> None:
    """Setting speed to 0 m/s stops smoothly in STATE_MOVING without ARRIVED/CANCELLED, then resumes cleanly."""
    cfg = VirtualLeaderConfig(max_speed_mps=3.0, max_accel_mps2=0.75, goal_tolerance_m=0.3)
    leader = VirtualLeader(cfg)
    leader.set_target_speed(2.0)
    with pytest.raises(ValueError):
        leader.set_target_speed(-0.1)
    with pytest.raises(ValueError):
        leader.set_target_speed(3.5)

    t = 0.0
    dt = 0.05
    leader.set_goal(25.0, 0.0, now_mono=t)
    for _ in range(70):
        t += dt
        step = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.05)
    assert step.speed_mps == pytest.approx(2.0, abs=1e-4)

    # Drop slider to 0 m/s mid-flight
    leader.set_target_speed(0.0)
    for _ in range(70):
        t += dt
        step_stop = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.05)
    assert step_stop.speed_mps == 0.0
    assert step_stop.state == STATE_MOVING
    paused_xy = step_stop.center_xy

    # Confirm holding stationary over several ticks
    for _ in range(20):
        t += dt
        step_hold = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.05)
        assert step_hold.center_xy == paused_xy
        assert step_hold.state == STATE_MOVING

    # Resume at 2.5 m/s to arrival
    leader.set_target_speed(2.5)
    resumed_peak = 0.0
    for _ in range(600):
        t += dt
        step_res = leader.step(dt_s=dt, now_mono=t, max_drone_error_m=0.05)
        resumed_peak = max(resumed_peak, step_res.speed_mps)
        if step_res.state == STATE_ARRIVED:
            break
    assert leader.state == STATE_ARRIVED
    assert resumed_peak >= 2.2
    assert math.dist(leader.center_xy, (25.0, 0.0)) <= 0.05
