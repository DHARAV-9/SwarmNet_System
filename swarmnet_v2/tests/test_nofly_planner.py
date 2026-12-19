"""Unit tests for virtual-only no-fly polygon inflation and visibility-graph detour planning."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.formation import preset_slots  # noqa: E402
from swarmnet_master.geo import WorldGeoReference  # noqa: E402
from swarmnet_master.mission_guard import GeofenceConfig  # noqa: E402
from swarmnet_master.nofly_planner import (  # noqa: E402
    DEFAULT_NOFLY_MARGIN_M,
    NoFlyZone,
    VIRTUAL_NOFLY_NOTE,
    check_nofly_zones_definition,
    check_spacing_change,
    formation_bounding_radius_m,
    inflate_polygon_beveled,
    min_path_clearance_m,
    parse_nofly_zones_json,
    plan_around_nofly_zones,
    point_to_polygon_signed_distance_m,
    segment_to_polygon_min_distance_m,
)


def test_polygon_normalization_and_validation_guards() -> None:
    """Reject degenerate/<3-vertex polygons, >+-250m bounds, active missions, and drone overlaps."""
    cw_box = [(10.0, -5.0), (10.0, 5.0), (20.0, 5.0), (20.0, -5.0)]
    z = NoFlyZone("nfz-1", cw_box, "Box")
    # Normalized to CCW (last vertex != duplicated)
    assert len(z.vertices_xy) == 4

    with pytest.raises(ValueError):
        NoFlyZone("bad-2", [(0.0, 0.0), (5.0, 0.0)])
    with pytest.raises(ValueError):
        NoFlyZone("bad-collinear", [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)])

    ok_act, r_act, _ = check_nofly_zones_definition([z], mission_active=True, mission_reason="MOVING")
    assert ok_act is False and "active mission" in r_act

    oob = NoFlyZone("oob", [(255.0, -5.0), (265.0, -5.0), (260.0, 5.0)])
    ok_oob, r_oob, _ = check_nofly_zones_definition([oob])
    assert ok_oob is False and "ground plane" in r_oob

    # Individual hovering drone at (12, 0) inside box -> rejected
    ok_in, r_in, _ = check_nofly_zones_definition([z], drone_positions_xy={1: (12.0, 0.0)}, inflation_m=3.2)
    assert ok_in is False and "inside virtual no-fly" in r_in

    # Drone at (9.5, 0.0) only 0.5m from box edge (< 1.0m safety margin) -> rejected
    ok_m, r_m, _ = check_nofly_zones_definition([z], drone_positions_xy={1: (9.5, 0.0)}, inflation_m=3.2, safety_margin_m=1.0)
    assert ok_m is False and "safety margin" in r_m

    # Idle N=5 grid centered at (0,0) with zone at x in [10, 20] -> clearly permitted
    slots = {idx + 1: (s.x, s.y) for idx, s in enumerate(preset_slots("grid", 5, spacing_m=2.0, grid_width=3))}
    ok_clean, _, inf = check_nofly_zones_definition([z], drone_positions_xy=slots, slot_targets_xy=slots, inflation_m=3.3)
    assert ok_clean is True and len(inf) == 1
    assert "no physical Gazebo obstacles" in VIRTUAL_NOFLY_NOTE


def test_outward_beveled_inflation_clearance_on_convex_and_concave() -> None:
    """Every inflated edge must keep >= inflation_m distance without sharp miter spikes."""
    slots = preset_slots("grid", 5, spacing_m=2.0, altitude_m=2.5, grid_width=3)
    r_form = formation_bounding_radius_m([(s.x, s.y) for s in slots])
    assert r_form == pytest.approx(math.hypot(2.0, 1.0), abs=1e-6)
    inflation = r_form + DEFAULT_NOFLY_MARGIN_M

    rect = [(10.0, -5.0), (20.0, -5.0), (20.0, 5.0), (10.0, 5.0)]
    inflated = inflate_polygon_beveled(rect, inflation)
    assert len(inflated) >= 8
    for i in range(len(inflated)):
        a, b = inflated[i], inflated[(i + 1) % len(inflated)]
        d_edge = segment_to_polygon_min_distance_m(a, b, rect)
        assert d_edge >= inflation - 1e-4
        d_vtx = point_to_polygon_signed_distance_m(a, rect)
        assert inflation - 1e-4 <= d_vtx <= inflation * 1.10

    # Non-convex L-shaped polygon
    l_shape = [(10.0, -10.0), (25.0, -10.0), (25.0, -2.0), (16.0, -2.0), (16.0, 10.0), (10.0, 10.0)]
    inf_l = inflate_polygon_beveled(l_shape, 3.0)
    for pt in inf_l:
        assert point_to_polygon_signed_distance_m(pt, l_shape) >= 2.95


def test_detour_planning_rejects_goal_inside_and_no_path_and_routes_around() -> None:
    """Verify shortest detour around inflated zones, goal-inside rejection, and geofence-blocked no-path."""
    r_form = math.hypot(2.0, 1.0)
    fence = GeofenceConfig(radius_m=150.0)
    # Asymmetric box centered slightly south so north route is shorter than south
    zone = NoFlyZone("wall-mid", [(12.0, -12.0), (20.0, -12.0), (20.0, 4.0), (12.0, 4.0)], "MidWall")

    # 1) Direct obstacle on (0,0) -> (32,0): must detour around north edge (+4 + 3.24 = +7.24m)
    plan = plan_around_nofly_zones(
        (0.0, 0.0),
        [(32.0, 0.0)],
        [zone],
        formation_radius_m=r_form,
        safety_margin_m=1.0,
        geofence=fence,
    )
    assert plan.ok is True and plan.detoured is True
    assert len(plan.planned_waypoints_xy) >= 2
    assert plan.planned_waypoints_xy[-1] == pytest.approx((32.0, 0.0), abs=1e-6)
    # Shorter north detour: intermediate y should be positive > +7.0 m
    assert any(y > 7.0 for _, y in plan.planned_waypoints_xy[:-1])
    assert plan.min_clearance_m is not None and plan.min_clearance_m >= r_form + 0.9

    # Verify stitched polyline respects min clearance directly
    direct_clear = min_path_clearance_m([(0.0, 0.0), *plan.planned_waypoints_xy], [zone])
    assert direct_clear is not None and direct_clear >= r_form + 0.9

    # 2) Multi-zone chicane route
    z2 = NoFlyZone("upper", [(38.0, -2.0), (46.0, -2.0), (46.0, 18.0), (38.0, 18.0)], "Upper")
    multi = plan_around_nofly_zones(
        (0.0, 0.0),
        [(32.0, 2.0), (60.0, 5.0)],
        [zone, z2],
        formation_radius_m=r_form,
        safety_margin_m=1.0,
        geofence=fence,
    )
    assert multi.ok is True and multi.detoured is True
    assert multi.min_clearance_m is not None and multi.min_clearance_m >= r_form + 0.9

    # 3) Goal inside original zone -> clean explicit rejection
    in_plan = plan_around_nofly_zones((0.0, 0.0), [(16.0, -2.0)], [zone], formation_radius_m=r_form, geofence=fence)
    assert in_plan.ok is False and "goal inside virtual no-fly zone" in in_plan.reason

    # 4) Goal inside inflated formation buffer (0.5m outside edge, < 3.24m required) -> clean rejection
    buf_plan = plan_around_nofly_zones((0.0, 0.0), [(11.5, 0.0)], [zone], formation_radius_m=r_form, geofence=fence)
    assert buf_plan.ok is False and "inflated virtual no-fly buffer" in buf_plan.reason

    # 5) Full fence barrier -> no path exists inside geofence
    small_fence = GeofenceConfig(radius_m=40.0)
    full_wall = NoFlyZone("barrier", [(12.0, -45.0), (18.0, -45.0), (18.0, 45.0), (12.0, 45.0)], "FullBarrier")
    blocked = plan_around_nofly_zones(
        (0.0, 0.0),
        [(30.0, 0.0)],
        [full_wall],
        formation_radius_m=r_form,
        geofence=small_fence,
    )
    assert blocked.ok is False and "no path exists" in blocked.reason


def test_parse_nofly_zones_json_latlon_roundtrip() -> None:
    """Lat/lon vertices in JSON convert cleanly to world ENU NoFlyZone objects."""
    ref = WorldGeoReference(47.397971, 8.546164, 47.45)
    pts_enu = [(12.0, -6.0), (22.0, -6.0), (22.0, 6.0), (12.0, 6.0)]
    wps = [
        {"lat": ref.world_enu_to_latlon(x, y, 0.0)[0], "lon": ref.world_enu_to_latlon(x, y, 0.0)[1]}
        for x, y in pts_enu
    ]
    raw = json.dumps({"zones": [{"id": "z1", "label": "Tower", "waypoints": wps}]})
    parsed = parse_nofly_zones_json(raw, geo_ref=ref)
    assert len(parsed) == 1 and parsed[0].label == "Tower"
    for (gx, gy), (ex, ey) in zip(parsed[0].vertices_xy, pts_enu):
        assert math.hypot(gx - ex, gy - ey) < 1e-4


def test_check_spacing_change_rejects_min_fence_and_nofly() -> None:
    """check_spacing_change must block <1.5m, out-of-fence slots, and slots entering no-fly polygons."""
    fence = GeofenceConfig(radius_m=10.0, center_x_m=0.0, center_y_m=0.0)
    slots_small = [(s.x, s.y) for s in preset_slots("grid", 5, spacing_m=1.2, grid_width=3)]
    ok_min, r_min = check_spacing_change(
        spacing_m=1.2, slot_offsets_xy=slots_small, altitude_m=2.5, center_xy=(0.0, 0.0), geofence=fence
    )
    assert ok_min is False and "1.5" in r_min

    slots_ok = [(s.x, s.y) for s in preset_slots("grid", 5, spacing_m=2.0, grid_width=3)]
    ok_fit, _ = check_spacing_change(
        spacing_m=2.0, slot_offsets_xy=slots_ok, altitude_m=2.5, center_xy=(0.0, 0.0), geofence=fence
    )
    assert ok_fit is True

    slots_wide = [(s.x, s.y) for s in preset_slots("line", 5, spacing_m=4.0, grid_width=3)]
    ok_fence, r_fence = check_spacing_change(
        spacing_m=4.0, slot_offsets_xy=slots_wide, altitude_m=2.5, center_xy=(5.0, 0.0), geofence=fence
    )
    assert ok_fence is False and "geofence radius" in r_fence

    zone = NoFlyZone("nf-1", ((4.5, -2.0), (8.5, -2.0), (8.5, 2.0), (4.5, 2.0)), "West Pad")
    big_fence = GeofenceConfig(radius_m=50.0, center_x_m=0.0, center_y_m=0.0)
    ok_nf, r_nf = check_spacing_change(
        spacing_m=3.0,
        slot_offsets_xy=[(s.x, s.y) for s in preset_slots("line", 5, spacing_m=3.0, grid_width=3)],
        altitude_m=2.5,
        center_xy=(0.0, 0.0),
        geofence=big_fence,
        planning_zones=(zone,),
        safety_margin_m=1.0,
    )
    assert ok_nf is False and "West Pad" in r_nf
