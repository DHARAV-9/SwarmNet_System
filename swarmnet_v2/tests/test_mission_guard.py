"""Unit tests for geofence checks and HealthMonitor stale-mission detection."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.formation import preset_slots  # noqa: E402
from swarmnet_master.health_monitor import HealthMonitor  # noqa: E402
from swarmnet_master.mission_guard import GeofenceConfig, check_geofence  # noqa: E402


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
