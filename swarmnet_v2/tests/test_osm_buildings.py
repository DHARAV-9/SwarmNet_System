"""Unit tests for OSM building footprint loading, caching, height policies, and route planning."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time

import pytest

MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.geo import WorldGeoReference  # noqa: E402
from swarmnet_master.mission_guard import GeofenceConfig  # noqa: E402
from swarmnet_master.nofly_planner import plan_around_nofly_zones  # noqa: E402
from swarmnet_master.osm_buildings import (  # noqa: E402
    OSM_ODBL_ATTRIBUTION,
    evaluate_building_policy,
    load_buildings_for_location,
    parse_osm_height_m,
    parse_overpass_elements,
)


def test_parse_osm_height_tags_levels_and_unknown() -> None:
    assert parse_osm_height_m({"height": "9.0"}) == (9.0, "height_tag", None)
    assert parse_osm_height_m({"height": "12.5 m"}) == (12.5, "height_tag", None)
    assert parse_osm_height_m({"building:levels": "4"}) == (12.0, "levels_est", None)
    assert parse_osm_height_m({"height": "14.0", "min_height": "8.0"}) == (14.0, "height_tag", 8.0)
    assert parse_osm_height_m({"building": "yes"}) == (None, "unknown", None)


def test_bundled_zurich_fixture_loads_and_rdp_simplifies() -> None:
    res = load_buildings_for_location(
        47.397971,
        8.546164,
        47.45,
        cache_dir="/tmp/nonexistent_osm_cache_dir_probe",
        fetcher=lambda *_args: (_ for _ in ()).throw(TimeoutError("simulated overpass timeout")),
    )
    assert res.source == "fixture"
    assert res.attribution == OSM_ODBL_ATTRIBUTION
    assert "Overpass unavailable" in res.fallback_reason
    assert len(res.buildings) == 8

    # High-vertex Overpass way is simplified cleanly to <= 24 vertices
    ref = WorldGeoReference(47.397971, 8.546164, 47.45)
    ring_ll = [
        {
            "lat": ref.world_enu_to_latlon(30.0 + 10.0 * math.cos(2 * math.pi * i / 60), 10.0 * math.sin(2 * math.pi * i / 60), 0.0)[0],
            "lon": ref.world_enu_to_latlon(30.0 + 10.0 * math.cos(2 * math.pi * i / 60), 10.0 * math.sin(2 * math.pi * i / 60), 0.0)[1],
        }
        for i in range(60)
    ]
    raw = {"elements": [{"type": "way", "id": 777, "tags": {"building": "yes"}, "geometry": ring_ll}]}
    parsed = parse_overpass_elements(raw, ref)
    assert len(parsed) == 1
    assert len(parsed[0].vertices_xy) <= 24


def test_location_cache_and_remote_offline_fixture_unavailable(tmp_path: Path) -> None:
    calls = 0

    def fake_fetch(lat: float, lon: float, rad: float, _url: str, _t: float) -> dict:
        nonlocal calls
        calls += 1
        ref = WorldGeoReference(lat, lon, 0.0)
        pts = [(20.0, -5.0), (30.0, -5.0), (30.0, 5.0), (20.0, 5.0)]
        geom = [{"lat": ref.world_enu_to_latlon(x, y, 0.0)[0], "lon": ref.world_enu_to_latlon(x, y, 0.0)[1]} for x, y in pts]
        return {"elements": [{"type": "way", "id": 501, "tags": {"building": "commercial", "height": "10"}, "geometry": geom}]}

    r1 = load_buildings_for_location(47.397971, 8.546164, cache_dir=tmp_path, fetcher=fake_fetch)
    assert r1.source == "overpass"
    assert calls == 1
    assert len(r1.buildings) == 1

    # Second read comes from location cache without calling Overpass again
    r2 = load_buildings_for_location(47.397971, 8.546164, cache_dir=tmp_path, fetcher=fake_fetch)
    assert r2.source == "cache"
    assert calls == 1

    # Forced refresh calls Overpass again
    r3 = load_buildings_for_location(47.397971, 8.546164, cache_dir=tmp_path, force_refresh=True, fetcher=fake_fetch)
    assert r3.source == "overpass"
    assert calls == 2

    # Relocated 6,000 km away with Overpass down must cleanly report fixture_unavailable (no bogus Zurich overlay)
    r_far = load_buildings_for_location(
        22.307971,
        73.206164,
        cache_dir=tmp_path,
        fetcher=lambda *_args: (_ for _ in ()).throw(TimeoutError("offline")),
    )
    assert r_far.source == "fixture_unavailable"
    assert len(r_far.buildings) == 0
    assert "bundled fixture" in r_far.fallback_reason


def test_unknown_height_always_blocks_and_fly_over_off_by_default(tmp_path: Path) -> None:
    res = load_buildings_for_location(
        47.397971,
        8.546164,
        cache_dir=tmp_path,
        fetcher=lambda *_args: (_ for _ in ()).throw(TimeoutError("offline")),
    )
    ref = WorldGeoReference(47.397971, 8.546164, 47.45)

    # Default policy: fly_over OFF -> all ground/roof buildings block; only 8m overhang arch allows fly-under at 2.5m
    pol_off = evaluate_building_policy(
        res.buildings,
        drone_altitude_m=2.5,
        allow_fly_over=False,
        inflation_m=2.7,
        geo_ref=ref,
    )
    assert pol_off["allow_fly_over"] is False
    assert pol_off["total_buildings"] == 8
    assert pol_off["unknown_height_count"] == 3
    assert pol_off["fly_under_count"] == 1
    assert pol_off["fly_over_count"] == 0
    assert pol_off["active_blocking_count"] == 7

    # Enable fly-over at 5.5m -> South Canopy (4.0m) becomes 'over', Arch (min 8m) stays 'under',
    # 9m Annex + 12m North Hall + 7.5m Depot stay blocked (too low), and ALL 3 unknown-height buildings STILL block!
    pol_on = evaluate_building_policy(
        res.buildings,
        drone_altitude_m=5.5,
        allow_fly_over=True,
        inflation_m=2.7,
        geo_ref=ref,
    )
    assert pol_on["fly_over_count"] == 1
    assert pol_on["fly_under_count"] == 1
    assert pol_on["unknown_height_count"] == 3
    assert pol_on["active_blocking_count"] == 6
    by_label = {item["label"]: item for item in pol_on["ui_items"]}
    assert by_label["South Canopy"]["flight_relation"] == "over"
    assert by_label["South Canopy"]["blocks"] is False
    assert by_label["Outer Arch Bridge"]["flight_relation"] == "under"
    assert by_label["Irchel West Wing"]["flight_relation"] == "blocked"
    assert by_label["Irchel West Wing"]["blocks"] is True


def test_route_replans_around_building_and_rejects_endpoint_inside_building(tmp_path: Path) -> None:
    res = load_buildings_for_location(
        47.397971,
        8.546164,
        cache_dir=tmp_path,
        fetcher=lambda *_args: (_ for _ in ()).throw(TimeoutError("offline")),
    )
    pol = evaluate_building_policy(res.buildings, drone_altitude_m=2.5, allow_fly_over=False, inflation_m=2.7)
    t0 = time.perf_counter()
    detour = plan_around_nofly_zones(
        (0.0, 0.0),
        [(34.0, 0.0)],
        pol["blocking_zones"],
        formation_radius_m=1.7,
        safety_margin_m=1.0,
        geofence=GeofenceConfig(radius_m=150.0),
    )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    assert elapsed_ms < 250.0
    assert detour.ok is True
    assert detour.detoured is True
    assert len(detour.planned_waypoints_xy) >= 2

    inside = plan_around_nofly_zones(
        (0.0, 0.0),
        [(19.0, 0.0)],  # directly inside Irchel Lab Annex [14,24] x [-4,4]
        pol["blocking_zones"],
        formation_radius_m=1.7,
        safety_margin_m=1.0,
        geofence=GeofenceConfig(radius_m=150.0),
    )
    assert inside.ok is False
    assert "Irchel Lab Annex" in inside.reason
