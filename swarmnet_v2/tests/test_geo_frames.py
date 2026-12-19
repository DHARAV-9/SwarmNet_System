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
    _vincenty_wgs84_inverse,
    format_geodesic_readout,
    geodesic_distance_and_bearing,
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


def test_geodesic_short_far_and_relocated_india_roundtrip() -> None:
    """Verify WGS-84 geodesic distance/bearing (~100m and >5000km) and <0.5m round-trip in India."""
    zurich = (47.39797110, 8.54616353)
    vadodara = (22.3973186, 73.5478080)

    ref_zurich = WorldGeoReference(zurich[0], zurich[1], 47.487)
    short_lat, short_lon, _ = ref_zurich.world_enu_to_latlon(0.0, 100.0, 0.0)
    short_d, short_brg = geodesic_distance_and_bearing(zurich[0], zurich[1], short_lat, short_lon)
    assert short_d == pytest.approx(100.0, abs=0.2)
    assert short_brg == pytest.approx(0.0, abs=0.5)

    far_d, far_brg = geodesic_distance_and_bearing(zurich[0], zurich[1], vadodara[0], vadodara[1])
    assert far_d > 5_000_000.0
    assert far_d == pytest.approx(6_344_306.0, abs=50.0)
    assert 90.0 < far_brg < 95.0
    txt = format_geodesic_readout(zurich[0], zurich[1], vadodara[0], vadodara[1])
    assert "6344.31 km" in txt and "deg True" in txt

    ref_india = WorldGeoReference.from_px4_home(
        home_lat_deg=28.613939,
        home_lon_deg=77.209021,
        home_alt_m=216.0,
        origin_world_enu=(0.0, 0.0, 0.0),
    )
    t_lat, t_lon, t_alt = ref_india.world_enu_to_latlon(35.0, -45.0, 220.0)
    rx, ry, rz = ref_india.latlon_to_world_enu(t_lat, t_lon, t_alt)
    assert math.dist((35.0, -45.0, 220.0), (rx, ry, rz)) < 1e-4


def test_vincenty_fallback_matches_geographiclib(monkeypatch: pytest.MonkeyPatch) -> None:
    """Pure-Python Vincenty fallback works without geographiclib and matches WGS-84 to < 0.01 m."""
    pairs = [
        ((47.39797110, 8.54616353), (22.3973186, 73.5478080)),
        ((47.39797110, 8.54616353), (28.613939, 77.209021)),
        ((47.39797110, 8.54616353), (47.398870, 8.54616353)),
        ((10.0, 20.0), (10.0, 20.0)),
    ]
    for p1, p2 in pairs:
        d_lib, b_lib = geodesic_distance_and_bearing(p1[0], p1[1], p2[0], p2[1])
        d_vin, b_vin = _vincenty_wgs84_inverse(p1[0], p1[1], p2[0], p2[1])
        assert abs(d_vin - d_lib) < 0.01
        if d_lib > 1.0:
            diff_b = abs(((b_vin - b_lib + 180.0) % 360.0) - 180.0)
            assert diff_b < 0.001

    monkeypatch.setitem(sys.modules, "geographiclib", None)
    monkeypatch.setitem(sys.modules, "geographiclib.geodesic", None)
    txt = format_geodesic_readout(47.39797110, 8.54616353, 22.3973186, 73.5478080)
    assert "6344.31 km" in txt and "deg True" in txt
