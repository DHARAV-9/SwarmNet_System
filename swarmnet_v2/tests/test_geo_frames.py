"""Unit tests for documented WGS-84 <-> Gazebo World ENU <-> Vehicle Local ENU <-> PX4 NED conversions."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.geo import (  # noqa: E402
    WorldGeoReference,
    haversine_m,
    local_enu_to_px4_ned,
    px4_ned_to_local_enu,
)


def test_roundtrip_world_local_ned_and_latlon_under_sub_mm() -> None:
    """Every frame chain must round-trip far below the 0.5 m acceptance bound."""
    ref = WorldGeoReference.from_px4_home(
        home_lat_deg=47.397742,
        home_lon_deg=8.545594,
        home_alt_m=488.0,
        home_local_enu=(0.0, 0.0, 0.15),
        origin_world_enu=(-2.0, -2.0, 0.0),
    )

    home_world = ref.latlon_to_world_enu(47.397742, 8.545594, 488.0)
    assert math.dist(home_world, (-2.0, -2.0, 0.15)) < 1e-6

    vehicle_origin = (-2.0, 4.0, 0.0)
    for world_pt in (
        (0.0, 0.0, 2.5),
        (20.0, 0.0, 2.5),
        (-35.0, 35.0, 5.0),
        (80.0, -60.0, 10.0),
        (300.0, -400.0, 25.0),
    ):
        lat, lon, alt = ref.world_enu_to_latlon(*world_pt)
        recovered_world = ref.latlon_to_world_enu(lat, lon, alt)
        assert math.dist(world_pt, recovered_world) < 1e-6

        local_pt = ref.latlon_to_local_enu(lat, lon, alt, vehicle_origin)
        px4_ned = local_enu_to_px4_ned(local_pt)
        back_local = px4_ned_to_local_enu(px4_ned)
        back_lat, back_lon, back_alt = ref.local_enu_to_latlon(back_local, vehicle_origin)
        final_world = ref.latlon_to_world_enu(back_lat, back_lon, back_alt)
        assert math.dist(world_pt, final_world) < 1e-6


def test_haversine_matches_world_horizontal_distance() -> None:
    """Euclidean horizontal displacement in world ENU matches geodetic distance within 0.5 m."""
    ref = WorldGeoReference(lat0_deg=47.397742, lon0_deg=8.545594, alt0_m=488.0)
    for east, north in ((20.0, 0.0), (0.0, 50.0), (80.0, 60.0), (-150.0, 200.0)):
        lat, lon, _ = ref.world_enu_to_latlon(east, north, 0.0)
        d_geodesic = haversine_m(ref.lat0_deg, ref.lon0_deg, lat, lon)
        d_enu = math.hypot(east, north)
        assert abs(d_geodesic - d_enu) < 0.3


def test_multi_vehicle_same_latlon_target_different_local_frames() -> None:
    """Two drones spawned 6 m apart share the exact same world coordinate for one lat/lon target."""
    ref = WorldGeoReference.from_px4_home(
        home_lat_deg=47.397742,
        home_lon_deg=8.545594,
        home_alt_m=488.0,
        origin_world_enu=(0.0, 0.0, 0.0),
    )
    origin_1 = (-2.0, 0.0, 0.0)
    origin_2 = (4.0, 0.0, 0.0)
    tgt_lat, tgt_lon, tgt_alt = ref.world_enu_to_latlon(30.0, 40.0, 490.5)

    local_1 = ref.latlon_to_local_enu(tgt_lat, tgt_lon, tgt_alt, origin_1)
    local_2 = ref.latlon_to_local_enu(tgt_lat, tgt_lon, tgt_alt, origin_2)
    assert local_1[0] - local_2[0] == pytest.approx(6.0, abs=1e-6)
    assert local_1[1] == pytest.approx(local_2[1], abs=1e-6)


def test_invalid_coordinates_raise_value_error() -> None:
    """Out-of-bounds lat/lon or NaN coordinates must be rejected."""
    ref = WorldGeoReference(47.0, 8.0, 480.0)
    for fn in (
        lambda: WorldGeoReference(95.0, 8.0, 480.0),
        lambda: WorldGeoReference(47.0, -181.0, 480.0),
        lambda: ref.latlon_to_world_enu(float("nan"), 8.0, 480.0),
        lambda: ref.world_enu_to_latlon(0.0, float("inf"), 0.0),
        lambda: local_enu_to_px4_ned((1.0, 2.0, float("nan"))),
    ):
        with pytest.raises(ValueError):
            fn()
