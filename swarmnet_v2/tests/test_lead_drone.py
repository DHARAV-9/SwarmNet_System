"""Unit tests for lead-drone slot generation, Hungarian follower assignment, filtering, teleop, and safety."""

from __future__ import annotations

from math import hypot
from pathlib import Path
import py_compile
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
FOLLOWER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_follower"
for root in (MASTER_ROOT, FOLLOWER_ROOT):
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))

from swarmnet_master.formation import lead_follower_slots  # noqa: E402
from swarmnet_master.health_monitor import HealthMonitor  # noqa: E402
from swarmnet_master.lead_drone import (  # noqa: E402
    LEAD_STATE_GOAL,
    LEAD_STATE_HOLD,
    LEAD_STATE_IDLE,
    LEAD_STATE_STALE,
    LEAD_STATE_TELEOP,
    LEAD_STATE_TELEOP_DEADMAN,
    LeadDroneConfig,
    LeadDroneController,
)


def _pairwise_min_sep(points: list[tuple[float, float, float]]) -> float:
    best = float("inf")
    for i in range(len(points)):
        for j in range(i + 1, len(points)):
            best = min(
                best,
                hypot(points[i][0] - points[j][0], points[i][1] - points[j][1]),
            )
    return best


def test_lead_drone_and_follower_compile() -> None:
    """Verify lead_drone.py, master_node.py, and follower_node.py compile cleanly."""
    for path in (
        MASTER_ROOT / "swarmnet_master" / "lead_drone.py",
        MASTER_ROOT / "swarmnet_master" / "master_node.py",
        MASTER_ROOT / "swarmnet_master" / "health_monitor.py",
        FOLLOWER_ROOT / "swarmnet_follower" / "follower_node.py",
    ):
        py_compile.compile(str(path), doraise=True)


@pytest.mark.parametrize("preset", ["grid", "v", "circle", "line"])
@pytest.mark.parametrize("n_followers", [0, 1, 4, 9])
def test_lead_follower_slots_reserve_center_and_preserve_spacing(preset: str, n_followers: int) -> None:
    """Lead slot stays at (cx, cy) and every follower slot maintains >= spacing_m pairwise separation."""
    spacing = 2.0
    cx, cy, alt = 3.5, -2.0, 2.5
    lead_slot, follower_slots = lead_follower_slots(
        preset, n_followers, spacing_m=spacing, altitude_m=alt, center_x=cx, center_y=cy
    )
    assert (lead_slot.x, lead_slot.y, lead_slot.z) == pytest.approx((cx, cy, alt))
    assert len(follower_slots) == n_followers
    all_pts = [lead_slot.xyz] + [s.xyz for s in follower_slots]
    if len(all_pts) >= 2:
        assert _pairwise_min_sep(all_pts) >= spacing - 1e-6


def test_lead_switch_one_to_three_emits_unique_commands_and_transit_lift() -> None:
    """Switching lead 1 -> 3 assigns followers around 3 with one command per drone and transit lift on crossing."""
    ctrl = LeadDroneController(LeadDroneConfig())
    positions = {
        1: (0.0, 0.0, 2.5),
        2: (2.0, 0.0, 2.5),
        3: (-2.0, 0.0, 2.5),
        4: (0.0, 2.0, 2.5),
        5: (0.0, -2.0, 2.5),
    }
    zeros = {did: (0.0, 0.0, 0.0) for did in positions}
    active = (1, 2, 3, 4, 5)

    ctrl.select_lead(1, measured_pos=positions[1], altitude_m=2.5)
    t1 = ctrl.step(
        dt_s=0.1,
        now_mono=1.0,
        preset="grid",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=active,
        live_positions=positions,
        live_velocities=zeros,
    )
    assert t1.lead_drone_id == 1
    assert [t.drone_id for t in t1.targets] == [1, 2, 3, 4, 5]
    by_id_1 = {t.drone_id: t for t in t1.targets}
    assert (by_id_1[1].x, by_id_1[1].y) == pytest.approx((0.0, 0.0))

    # Simulate switching lead from drone 1 to drone 3 where follower 5 must cross near lead 3 toward (0, 0)
    swap_positions = {
        1: (-2.0, -2.0, 2.5),
        2: (-4.0, 0.0, 2.5),
        3: (-2.0, 0.0, 2.5),
        4: (-2.0, 2.0, 2.5),
        5: (-3.2, 1.2, 2.5),
    }
    ctrl.select_lead(3, measured_pos=swap_positions[3], altitude_m=2.5)
    t2 = ctrl.step(
        dt_s=0.1,
        now_mono=2.0,
        preset="grid",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=active,
        live_positions=swap_positions,
        live_velocities=zeros,
    )
    assert t2.lead_drone_id == 3
    ids = [t.drone_id for t in t2.targets]
    assert len(ids) == len(set(ids)) == 5
    by_id_2 = {t.drone_id: t for t in t2.targets}
    assert (by_id_2[3].x, by_id_2[3].y) == pytest.approx((-2.0, 0.0))

    # At least one crossing follower enters Phase 1 (climb first at hold XY before crossing horizontally)
    lifted = [d for d in (1, 2, 4, 5) if by_id_2[d].z >= 4.0]
    assert lifted
    # Simulate lifted follower(s) reaching climb gate (> 2.5 + 1.15 m) -> Phase 2 crosses cleanly to final slot
    climbed_positions = dict(swap_positions)
    for d in lifted:
        p = climbed_positions[d]
        climbed_positions[d] = (p[0], p[1], 3.8)
    t3 = ctrl.step(
        dt_s=0.1,
        now_mono=2.5,
        preset="grid",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=active,
        live_positions=climbed_positions,
        live_velocities=zeros,
    )
    by_id_3 = {t.drone_id: t for t in t3.targets}
    for d in lifted:
        assert by_id_3[d].z >= 4.0
    assert _pairwise_min_sep([(t.x, t.y, t.z) for t in t3.targets]) >= 1.99


def test_exponential_filter_and_velocity_feed_forward() -> None:
    """Lead filtered position smooths jumps and velocity feed-forward obeys deadband and clamp."""
    cfg = LeadDroneConfig(filter_alpha_pos=0.5, filter_alpha_vel=0.5, ff_deadband_mps=0.1, max_ff_speed_mps=1.5)
    ctrl = LeadDroneController(cfg)
    ctrl.select_lead(1, measured_pos=(0.0, 0.0, 2.5), measured_vel=(0.0, 0.0, 0.0), altitude_m=2.5)

    # Tiny noise below deadband -> zero velocity feed-forward
    out_small = ctrl.step(
        dt_s=0.1,
        now_mono=1.0,
        preset="grid",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=(1, 2),
        live_positions={1: (0.0, 0.0, 2.5), 2: (-2.0, 0.0, 2.5)},
        live_velocities={1: (0.05, 0.0, 0.0), 2: (0.0, 0.0, 0.0)},
    )
    f2_small = {t.drone_id: t for t in out_small.targets}[2]
    assert f2_small.velocity_ff is False
    assert (f2_small.vx, f2_small.vy) == pytest.approx((0.0, 0.0))

    # Strong velocity -> smoothed position/velocity feed-forward enabled & clamped <= 1.5 m/s
    out_fast = ctrl.step(
        dt_s=0.1,
        now_mono=1.1,
        preset="grid",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=(1, 2),
        live_positions={1: (2.0, 0.0, 2.5), 2: (-1.0, 0.0, 2.5)},
        live_velocities={1: (4.0, 0.0, 0.0), 2: (0.0, 0.0, 0.0)},
    )
    f2_fast = {t.drone_id: t for t in out_fast.targets}[2]
    assert out_fast.filtered_pos[0] == pytest.approx(1.0)
    assert f2_fast.velocity_ff is True
    assert hypot(f2_fast.vx, f2_fast.vy) <= 1.5 + 1e-6


def test_teleop_deadman_geofence_and_stale_freeze_no_auto_promotion() -> None:
    """Verify deadman stop <= 0.5 s idle + decel, geofence clamp, and stale freeze without promoting."""
    cfg = LeadDroneConfig(
        max_speed_mps=1.5,
        max_accel_mps2=0.75,
        deadman_timeout_s=0.5,
        geofence_radius_m=20.0,
    )
    ctrl = LeadDroneController(cfg)
    ctrl.select_lead(2, measured_pos=(0.0, 0.0, 2.5), altitude_m=2.5)
    positions = {1: (-2.0, 0.0, 2.5), 2: (0.0, 0.0, 2.5), 3: (2.0, 0.0, 2.5)}
    zeros = {did: (0.0, 0.0, 0.0) for did in positions}

    ok, _ = ctrl.set_teleop(1.5, 0.0, now_mono=10.0)
    assert ok is True
    assert ctrl.state == LEAD_STATE_TELEOP

    # Keepalive frames accelerate within 0.75 m/s^2
    t = 10.0
    for _ in range(10):
        t += 0.1
        if t < 10.45:
            ctrl.set_teleop(1.5, 0.0, now_mono=t)
        out = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2, 3),
            live_positions=positions,
            live_velocities=zeros,
        )
        assert out.speed_mps <= 1.5 + 1e-6

    # Stop feeding teleop -> deadman kicks in > 0.5 s later and decelerates to zero
    while t < 14.0 and ctrl.state != LEAD_STATE_TELEOP_DEADMAN:
        t += 0.1
        out = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2, 3),
            live_positions=positions,
            live_velocities=zeros,
        )
    assert ctrl.state == LEAD_STATE_TELEOP_DEADMAN
    assert out.speed_mps == pytest.approx(0.0)

    # Push near geofence (radius 20 m minus follower ring 2 m = 18 m safe radius)
    ok, _ = ctrl.set_goal(17.5, 0.0)
    assert ok and ctrl.state == LEAD_STATE_GOAL
    for _ in range(250):
        t += 0.1
        out = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2, 3),
            live_positions=positions,
            live_velocities=zeros,
        )
        positions[2] = (out.commanded_xy[0], out.commanded_xy[1], 2.5)
        positions[1] = (out.commanded_xy[0] - 2.0, out.commanded_xy[1], 2.5)
        positions[3] = (out.commanded_xy[0] + 2.0, out.commanded_xy[1], 2.5)
        assert hypot(*out.commanded_xy) <= 18.0 + 1e-6

    # Drive outward via teleop against geofence -> clamps cleanly inside safe boundary
    for _ in range(100):
        t += 0.1
        ctrl.set_teleop(1.5, 0.0, now_mono=t)
        out = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2, 3),
            live_positions=positions,
            live_velocities=zeros,
        )
        positions[2] = (out.commanded_xy[0], out.commanded_xy[1], 2.5)
        positions[1] = (out.commanded_xy[0] - 2.0, out.commanded_xy[1], 2.5)
        positions[3] = (out.commanded_xy[0] + 2.0, out.commanded_xy[1], 2.5)
    assert hypot(*out.commanded_xy) <= 18.0 + 1e-6
    assert out.speed_mps == pytest.approx(0.0)

    # Stale lead drone freezes with ZERO auto-promotion
    ctrl.freeze_stale("lead drone 2 telemetry stale (dt=2.10s)")
    out_stale = ctrl.step(
        dt_s=0.1,
        now_mono=t + 0.1,
        preset="line",
        spacing_m=2.0,
        altitude_m=2.5,
        active_ids=(1, 3),
        live_positions={1: (-2.0, 0.0, 2.5), 3: (2.0, 0.0, 2.5)},
        live_velocities={1: (0.0, 0.0, 0.0), 3: (0.0, 0.0, 0.0)},
    )
    assert out_stale.lead_drone_id == 2
    assert out_stale.state == LEAD_STATE_STALE
    assert out_stale.speed_mps == pytest.approx(0.0)
    assert all(tgt.velocity_ff is False for tgt in out_stale.targets)

    # Clearing lead resets controller cleanly to IDLE
    ctrl.clear_lead()
    assert ctrl.lead_drone_id is None
    assert ctrl.state == LEAD_STATE_IDLE


def test_lead_clearance_brake_and_setpoint_leash() -> None:
    """Lead slows smoothly for downstream follower < 2.0 m and cmd_xy stays within 0.35 m leash."""
    default_cfg = LeadDroneConfig()
    assert default_cfg.max_accel_mps2 == pytest.approx(0.4)
    assert default_cfg.cmd_leash_m == pytest.approx(0.35)
    assert default_cfg.follower_brake_start_m == pytest.approx(2.0)
    assert default_cfg.follower_brake_stop_m == pytest.approx(1.4)

    ctrl = LeadDroneController(default_cfg)
    ctrl.select_lead(1, measured_pos=(0.0, 0.0, 2.5), altitude_m=2.5)
    ctrl.set_goal(20.0, 0.0)

    # With lagging measured position fixed at (0, 0), cmd_xy must stay leashed <= 0.35 m ahead
    t = 1.0
    for _ in range(15):
        t += 0.1
        out_leash = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2),
            live_positions={1: (0.0, 0.0, 2.5), 2: (2.2, 0.0, 2.5)},
            live_velocities={1: (0.0, 0.0, 0.0), 2: (0.0, 0.0, 0.0)},
        )
    assert hypot(*out_leash.commanded_xy) <= 0.35 + 1e-6
    assert out_leash.speed_mps > 0.5

    # Simulate physical advance and bring follower 2 inside 1.40 m clearance -> lead brakes to 0
    for _ in range(30):
        t += 0.1
        out_braked = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2),
            live_positions={1: (out_leash.commanded_xy[0], 0.0, 2.5), 2: (out_leash.commanded_xy[0] + 1.35, 0.0, 2.5)},
            live_velocities={1: (0.0, 0.0, 0.0), 2: (0.0, 0.0, 0.0)},
        )
    assert out_braked.speed_mps <= 0.05


def test_health_monitor_drone_stale_reason() -> None:
    """Verify HealthMonitor.drone_stale_reason detects stale specific lead drone without affecting peers."""
    mon = HealthMonitor(3, stale_timeout_s=1.5)
    for did in (1, 2, 3):
        mon.record_state(
            did,
            received_at_mono=10.0,
            alive=True,
            comms_healthy=True,
            position=(float(did), 0.0, 2.5),
            velocity=(0.0, 0.0, 0.0),
        )
    mon.evaluate(now_mono=10.0, now_wall=1000.0)
    assert mon.drone_stale_reason(1, now_mono=10.5, stale_timeout_s=1.5) is None
    reason = mon.drone_stale_reason(1, now_mono=12.0, stale_timeout_s=1.5)
    assert reason is not None
    assert "1" in reason
    assert mon.drone_stale_reason(2, now_mono=10.5, stale_timeout_s=1.5) is None


def test_lead_drone_clamps_around_dynamic_geofence_center() -> None:
    """Teleop and click-to-go must clamp around moved geofence (center_x_m, center_y_m)."""
    ctrl = LeadDroneController(
        LeadDroneConfig(max_speed_mps=1.5, max_accel_mps2=0.75, deadman_timeout_s=0.5, geofence_radius_m=50.0)
    )
    ctrl.select_lead(2, measured_pos=(15.0, -10.0, 2.5), altitude_m=2.5)
    ctrl.update_geofence(center_x_m=15.0, center_y_m=-10.0, radius_m=10.0)
    positions = {1: (13.0, -10.0, 2.5), 2: (15.0, -10.0, 2.5), 3: (17.0, -10.0, 2.5)}
    zeros = {did: (0.0, 0.0, 0.0) for did in positions}

    # Radius 10.0 m minus 2.0 m follower radius = 8.0 m around (15.0, -10.0)
    t = 1.0
    for _ in range(100):
        t += 0.1
        ctrl.set_teleop(1.5, 0.0, now_mono=t)
        out = ctrl.step(
            dt_s=0.1,
            now_mono=t,
            preset="line",
            spacing_m=2.0,
            altitude_m=2.5,
            active_ids=(1, 2, 3),
            live_positions=positions,
            live_velocities=zeros,
        )
        positions[2] = (out.commanded_xy[0], out.commanded_xy[1], 2.5)
        positions[1] = (out.commanded_xy[0] - 2.0, out.commanded_xy[1], 2.5)
        positions[3] = (out.commanded_xy[0] + 2.0, out.commanded_xy[1], 2.5)
    assert hypot(out.commanded_xy[0] - 15.0, out.commanded_xy[1] + 10.0) <= 8.0 + 1e-6


def test_lead_drone_spacing_ramp_slows_and_keeps_slots() -> None:
    """Ramping spacing_m slows lead speed via external_speed_scale without swapping follower slots or lifting Z."""
    ctrl = LeadDroneController(LeadDroneConfig(max_speed_mps=1.5, max_accel_mps2=2.0, cmd_leash_m=None))
    positions = {
        1: (0.0, 0.0, 2.5),
        2: (-2.0, -2.0, 2.5),
        3: (2.0, -2.0, 2.5),
        4: (-2.0, 2.0, 2.5),
        5: (2.0, 2.0, 2.5),
    }
    zeros = {did: (0.0, 0.0, 0.0) for did in positions}
    ctrl.select_lead(1, measured_pos=positions[1], measured_vel=(0.0, 0.0, 0.0), altitude_m=2.5)
    ctrl.set_goal(30.0, 0.0)
    out0 = ctrl.step(
        dt_s=0.1, now_mono=0.1, preset="grid", spacing_m=2.0, altitude_m=2.5,
        active_ids=(1, 2, 3, 4, 5), live_positions=positions, live_velocities=zeros, external_speed_scale=1.0,
    )
    initial_mapping = dict(ctrl._follower_slot_indices)

    t = 0.1
    for step_idx in range(15):
        t += 0.1
        out = ctrl.step(
            dt_s=0.1, now_mono=t, preset="grid", spacing_m=2.0 + 0.05 * (step_idx + 1), altitude_m=2.5,
            active_ids=(1, 2, 3, 4, 5), live_positions=positions, live_velocities=zeros, external_speed_scale=0.4,
        )
        assert ctrl._follower_slot_indices == initial_mapping
        assert all(abs(tgt.z - 2.5) < 1e-6 for tgt in out.targets)
    assert out.speed_mps <= 1.5 * 0.4 + 1e-6
    assert out0.lead_drone_id == 1


def test_lead_drone_target_speed_zero_pause_resume_and_teleop_scaling() -> None:
    """LeadDroneController supports dynamic 0..hard_cap speed changes cleanly across goal & teleop."""
    ctrl = LeadDroneController(LeadDroneConfig(max_speed_mps=3.0, max_accel_mps2=0.8, cmd_leash_m=None))
    ctrl.set_target_speed(2.0, hard_cap_mps=3.0)
    positions = {1: (0.0, 0.0, 2.5), 2: (-3.0, -3.0, 2.5), 3: (3.0, -3.0, 2.5)}
    zeros = {did: (0.0, 0.0, 0.0) for did in positions}
    ctrl.select_lead(1, measured_pos=positions[1], measured_vel=(0.0, 0.0, 0.0), altitude_m=2.5)
    ctrl.set_goal(20.0, 0.0)
    t = 0.0
    for _ in range(30):
        t += 0.1
        out = ctrl.step(
            dt_s=0.1, now_mono=t, preset="grid", spacing_m=3.0, altitude_m=2.5,
            active_ids=(1, 2, 3), live_positions=positions, live_velocities=zeros,
        )
        positions = {c.drone_id: (c.x, c.y, c.z) for c in out.targets}
    assert out.speed_mps == pytest.approx(2.0, abs=0.05)

    # Zero speed holds cleanly, then resumes cleanly
    ctrl.set_target_speed(0.0)
    for _ in range(35):
        t += 0.1
        out_stop = ctrl.step(
            dt_s=0.1, now_mono=t, preset="grid", spacing_m=3.0, altitude_m=2.5,
            active_ids=(1, 2, 3), live_positions=positions, live_velocities=zeros,
        )
        positions = {c.drone_id: (c.x, c.y, c.z) for c in out_stop.targets}
    assert out_stop.speed_mps == 0.0 and ctrl.state == LEAD_STATE_GOAL

    ctrl.set_target_speed(2.5)
    resumed_peak = 0.0
    for _ in range(150):
        t += 0.1
        out_res = ctrl.step(
            dt_s=0.1, now_mono=t, preset="grid", spacing_m=3.0, altitude_m=2.5,
            active_ids=(1, 2, 3), live_positions=positions, live_velocities=zeros,
        )
        positions = {c.drone_id: (c.x, c.y, c.z) for c in out_res.targets}
        resumed_peak = max(resumed_peak, out_res.speed_mps)
        if ctrl.state == LEAD_STATE_HOLD:
            break
    assert ctrl.state == LEAD_STATE_HOLD and resumed_peak >= 2.2

    ctrl.set_target_speed(2.4)
    ok_tp, _ = ctrl.set_teleop(4.0, 0.0, now_mono=t + 0.1)
    assert ok_tp and ctrl.teleop_target_vxy[0] == pytest.approx(2.4)
