"""Unit tests for geofence checks and HealthMonitor stale-mission detection."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from math import isnan

from swarmnet_master.formation import preset_slots  # noqa: E402
from swarmnet_master.health_monitor import HealthMonitor  # noqa: E402
from swarmnet_master.mission_guard import (  # noqa: E402
    WORLD_GROUND_HALF_EXTENT_M,
    GeofenceConfig,
    check_geofence,
    check_geofence_change,
    check_relocation_allowed,
    check_route_geofence,
)


def test_geofence_accepts_inside_and_rejects_outside_slots() -> None:
    """Goal and every formation slot must lie inside cylindrical geofence and altitude bounds."""
    fence = GeofenceConfig(radius_m=150.0, min_altitude_m=1.0, max_altitude_m=30.0)
    slots = preset_slots("grid", 5, spacing_m=2.0, altitude_m=2.5, grid_width=3)
    offsets = [(s.x, s.y) for s in slots]

    ok, _ = check_geofence((100.0, 0.0), offsets, 2.5, fence)
    assert ok is True

    # Center at 149.0 m puts +X=+2.0 m grid slot outside 150.0 m!
    ok_edge, reason_edge = check_geofence((149.0, 0.0), offsets, 2.5, fence)
    assert ok_edge is False
    assert "geofence radius" in reason_edge

    ok_far, reason_far = check_geofence((120.0, 120.0), offsets, 2.5, fence)
    assert ok_far is False
    assert "exceeds geofence radius" in reason_far

    ok_alt, reason_alt = check_geofence((10.0, 0.0), offsets, 0.5, fence)
    assert ok_alt is False
    assert "altitude" in reason_alt


def test_geofence_rejects_invalid_config() -> None:
    """Negative radius or inverted altitude limits must raise ValueError."""
    with pytest.raises(ValueError):
        GeofenceConfig(radius_m=0.0)
    with pytest.raises(ValueError):
        GeofenceConfig(min_altitude_m=10.0, max_altitude_m=5.0)


def test_health_monitor_first_stale_drone_triggers_at_1_5s() -> None:
    """Mission stale guard trips cleanly at >= 1.5 s silence or unhealthy comms."""
    hm = HealthMonitor(n_drones=3, stale_timeout_s=2.5, recovery_hold_s=0.5)
    t0 = 100.0
    for did in (1, 2, 3):
        hm.record_state(did, received_at_mono=t0, alive=True, comms_healthy=True, position=(0.0, 0.0, 2.5))
    hm.evaluate(t0, t0)
    assert hm.first_stale_drone(t0 + 1.0, 1.5) is None

    # Keep 1 & 2 fresh at t0 + 1.6, leave drone 3 silent since t0
    hm.record_state(1, received_at_mono=t0 + 1.6, alive=True, comms_healthy=True, position=(0.0, 0.0, 2.5))
    hm.record_state(2, received_at_mono=t0 + 1.6, alive=True, comms_healthy=True, position=(0.0, 0.0, 2.5))
    stale = hm.first_stale_drone(t0 + 1.6, 1.5)
    assert stale is not None
    assert stale[0] == 3
    assert "stale" in stale[1]


def test_shifted_geofence_and_ground_plane_bounds() -> None:
    """check_geofence shifts relative to dynamic center and rejects beyond Gazebo +-250 m ground plane."""
    shifted = GeofenceConfig(radius_m=50.0, center_x_m=40.0, center_y_m=-30.0)
    offsets = [(-2.0, 0.0), (2.0, 0.0)]

    ok_center, _ = check_geofence((40.0, -30.0), offsets, 2.5, shifted)
    assert ok_center is True

    # World origin is 50.0 m away, so +2/-2 slot at 40,-30? wait: (0,0) has (-2,0) at dist ~51.6m > 50m!
    ok_orig, reason_orig = check_geofence((0.0, 0.0), offsets, 2.5, shifted)
    assert ok_orig is False
    assert "geofence radius" in reason_orig

    # Fence near ground edge: goal at 251 m exceeds +-250 m Gazebo ground plane even if inside radius
    edge_fence = GeofenceConfig(radius_m=80.0, center_x_m=220.0, center_y_m=0.0)
    ok_ground, reason_ground = check_geofence((255.0, 0.0), offsets, 2.5, edge_fence)
    assert ok_ground is False
    assert f"+-{WORLD_GROUND_HALF_EXTENT_M:.0f}m" in reason_ground


def test_check_geofence_change_valid_invalid_and_mid_mission() -> None:
    """Validate geofence edit rejection on outside drones, outside slots, and active mission."""
    drones = {1: (10.0, 0.0), 2: (12.0, 2.0), 3: (8.0, -2.0)}
    slots = {1: (10.0, 0.0), 2: (12.0, 2.0), 3: (8.0, -2.0)}

    # Valid shift + shrink keeping all drones and slots inside
    cand_ok = GeofenceConfig(radius_m=10.0, center_x_m=10.0, center_y_m=0.0)
    ok, reason, warn = check_geofence_change(cand_ok, drones, slots, mission_active=False)
    assert ok is True
    assert warn is None
    assert "updated" in reason

    # Mid-mission edit must be rejected cleanly
    ok_mid, reason_mid, _ = check_geofence_change(
        cand_ok, drones, slots, mission_active=True, mission_reason="virtual leader MOVING"
    )
    assert ok_mid is False
    assert "active mission" in reason_mid

    # Drone outside candidate radius must be rejected
    cand_drone_out = GeofenceConfig(radius_m=2.0, center_x_m=10.0, center_y_m=0.0)
    ok_d, reason_d, _ = check_geofence_change(cand_drone_out, drones, slots, mission_active=False)
    assert ok_d is False
    assert "drone" in reason_d

    # All drones inside, but a formation slot sits outside -> rejected
    far_slots = {1: (10.0, 0.0), 2: (12.0, 2.0), 3: (25.0, 0.0)}
    ok_s, reason_s, _ = check_geofence_change(cand_ok, drones, far_slots, mission_active=False)
    assert ok_s is False
    assert "formation slot" in reason_s

    # Fence center beyond +-250m ground plane -> rejected
    cand_oob = GeofenceConfig(radius_m=50.0, center_x_m=260.0, center_y_m=0.0)
    ok_oob, reason_oob, _ = check_geofence_change(cand_oob, {}, [], mission_active=False)
    assert ok_oob is False
    assert "ground plane" in reason_oob

    # Fence center inside +-250m with all drones inside, but perimeter > +-250m -> accepted with warning
    cand_warn = GeofenceConfig(radius_m=150.0, center_x_m=120.0, center_y_m=0.0)
    ok_w, _, warn_msg = check_geofence_change(cand_warn, {1: (120.0, 0.0)}, {1: (120.0, 0.0)}, mission_active=False)
    assert ok_w is True
    assert warn_msg is not None and "+-250m" in warn_msg


def test_route_geofence_and_ground_plane_rejection() -> None:
    """check_route_geofence must reject any waypoint or slot outside active fence or +-250 m ground."""
    fence = GeofenceConfig(radius_m=50.0, center_x_m=10.0, center_y_m=0.0)
    offsets = [(-2.0, -1.0), (2.0, 1.0)]

    ok, _ = check_route_geofence([(20.0, 0.0), (20.0, 20.0), (-10.0, 20.0)], offsets, 2.5, fence)
    assert ok is True

    ok_slot, reason_slot = check_route_geofence([(20.0, 0.0), (59.0, 0.0)], offsets, 2.5, fence)
    assert ok_slot is False
    assert "waypoint 2" in reason_slot and "exceeds geofence radius" in reason_slot

    big_fence = GeofenceConfig(radius_m=100.0, center_x_m=200.0, center_y_m=0.0)
    ok_gnd, reason_gnd = check_route_geofence([(210.0, 0.0), (255.0, 0.0)], offsets, 2.5, big_fence)
    assert ok_gnd is False
    assert "waypoint 2" in reason_gnd and "250m" in reason_gnd


def test_check_relocation_allowed_gating() -> None:
    """Relocation is permitted only when fleet is idle/settled and rejected mid-mission or moving."""
    ok, _ = check_relocation_allowed(mission_active=False, max_drone_speed_mps=0.08)
    assert ok is True

    ok_act, r_act = check_relocation_allowed(mission_active=True, mission_reason="virtual leader MOVING")
    assert ok_act is False
    assert "active" in r_act and "MOVING" in r_act

    ok_spd, r_spd = check_relocation_allowed(mission_active=False, max_drone_speed_mps=1.2)
    assert ok_spd is False
    assert "moving" in r_spd
