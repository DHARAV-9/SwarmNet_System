"""Unit tests for corridor-aware formation squeezing, hysteresis, tail clearance, and stop-and-ask gating."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.corridor import (  # noqa: E402
    DEFAULT_MIN_SINGLE_FILE_M,
    CorridorConfig,
    CorridorController,
    measure_corridor_window,
    measure_point_clearance,
    preset_lateral_half_width_m,
    required_corridor_width_m,
)
from swarmnet_master.formation import formation_type_code, preset_slots  # noqa: E402
from swarmnet_master.mission_guard import GeofenceConfig  # noqa: E402
from swarmnet_master.nofly_planner import NoFlyZone, plan_around_nofly_zones  # noqa: E402
from swarmnet_master.virtual_leader import (  # noqa: E402
    STATE_MOVING,
    STATE_PAUSED_CORRIDOR,
    VirtualLeader,
    VirtualLeaderConfig,
)


def _gap_walls(gap_width_m: float, *, x0: float = 10.0, x1: float = 18.0, outer_y: float = 160.0) -> tuple[NoFlyZone, NoFlyZone]:
    half_g = 0.5 * gap_width_m
    north = NoFlyZone("wall-n", ((x0, half_g), (x1, half_g), (x1, outer_y), (x0, outer_y)), label="North Wall")
    south = NoFlyZone("wall-s", ((x0, -outer_y), (x1, -outer_y), (x1, -half_g), (x0, -half_g)), label="South Wall")
    return north, south


def test_column_preset_rotates_with_heading_and_zero_lateral_width() -> None:
    assert formation_type_code("column") == 4
    for hdg in (0.0, math.pi / 4.0, math.pi / 2.0):
        slots = preset_slots("column", 5, spacing_m=1.70, altitude_m=2.5, heading_rad=hdg)
        assert len(slots) == 5
        assert preset_lateral_half_width_m("column", 5, spacing_m=1.70, grid_width=3, heading_rad=hdg) == 0.0
        for i in range(4):
            assert math.dist(slots[i].xyz, slots[i + 1].xyz) == pytest.approx(1.70)


def test_corridor_width_measurement_for_two_walls_and_single_wall() -> None:
    for gap_w in (3.0, 2.6, 1.5):
        walls = _gap_walls(gap_w)
        l_m, r_m, free_w = measure_point_clearance((14.0, 0.0), (1.0, 0.0), walls)
        assert l_m == pytest.approx(0.5 * gap_w, abs=1e-4)
        assert r_m == pytest.approx(0.5 * gap_w, abs=1e-4)
        assert free_w == pytest.approx(gap_w, abs=1e-4)

    # Single obstacle on north side only leaves right side unbounded -> open corridor (inf)
    single = (_gap_walls(3.0)[0],)
    _l, r_m, fw = measure_point_clearance((14.0, 0.0), (1.0, 0.0), single)
    assert math.isinf(r_m) and math.isinf(fw)


def test_corridor_controller_squeeze_hysteresis_tail_and_stop_and_ask() -> None:
    cfg = CorridorConfig()
    assert cfg.min_single_file_m == pytest.approx(DEFAULT_MIN_SINGLE_FILE_M)  # 2.5 m default

    # 1. Gap 3.0m & 2.6m squeeze -> column, keep column past tail, restore grid after hysteresis
    for gap_w in (3.0, 2.6):
        ctrl = CorridorController(cfg)
        walls = _gap_walls(gap_w, x0=10.0, x1=18.0)
        poly = ((0.0, 0.0), (30.0, 0.0))
        pos = {1: (0.0, 0.0)}

        # Approach at x=2 (lookahead sees 10m gap mouth): switches grid -> column and reduces speed
        p, sp, _hdg, spd_sc, pause_r = ctrl.evaluate(
            user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
            center_xy=(2.0, 0.0), polyline_xy=poly, zones=walls, positions_xy=pos, now_mono=1.0, mission_active=True,
        )
        assert p == "column" and sp == pytest.approx(cfg.column_spacing_m)
        assert 0.0 < spd_sc < 1.0 and pause_r is None

        # Tail check at x=20 (gap ended at 18, but tail=5m still overlaps gap): MUST hold column
        p2, *_ = ctrl.evaluate(
            user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
            center_xy=(20.0, 0.0), polyline_xy=poly, zones=walls, positions_xy={1: (20.0, 0.0)}, now_mono=25.0, mission_active=True,
        )
        assert p2 == "column"

        # Past tail at x=25: clear just started -> dwell < 1.5s holds column (hysteresis)
        p3, *_ = ctrl.evaluate(
            user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
            center_xy=(25.0, 0.0), polyline_xy=poly, zones=walls, positions_xy={1: (25.0, 0.0)}, now_mono=30.0, mission_active=True,
        )
        assert p3 == "column"

        # Dwell >= 1.5s with open width -> restores user preset grid @ 2.0m
        p4, sp4, _h4, spd4, _ = ctrl.evaluate(
            user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
            center_xy=(26.0, 0.0), polyline_xy=poly, zones=walls, positions_xy={1: (26.0, 0.0)}, now_mono=32.0, mission_active=True,
        )
        assert p4 == "grid" and sp4 == pytest.approx(2.0) and spd4 == pytest.approx(1.0)

    # 2. Moderate gap 4.2m -> tightened grid spacing (1.55m) without collapsing to column
    ctrl_med = CorridorController(cfg)
    walls_med = _gap_walls(4.2, x0=10.0, x1=18.0)
    req_sq = required_corridor_width_m("grid", 5, spacing_m=cfg.squeeze_min_spacing_m, grid_width=3)
    assert req_sq < 4.2
    pm, spm, *_ = ctrl_med.evaluate(
        user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
        center_xy=(2.0, 0.0), polyline_xy=((0.0, 0.0), (30.0, 0.0)), zones=walls_med, positions_xy={1: (2.0, 0.0)},
        now_mono=1.0, mission_active=True,
    )
    assert pm == "grid" and spm == pytest.approx(cfg.squeeze_min_spacing_m)

    # 3. 1.5m gap (< 2.5m) -> stop and ask cleanly before entering gap
    ctrl_blk = CorridorController(cfg)
    walls_narrow = _gap_walls(1.5, x0=10.0, x1=18.0)
    _pb, _spb, _hb, spdb, pause_blk = ctrl_blk.evaluate(
        user_preset="grid", user_spacing_m=2.0, n_drones=5, grid_width=3,
        center_xy=(6.0, 0.0), polyline_xy=((0.0, 0.0), (30.0, 0.0)), zones=walls_narrow, positions_xy={1: (6.0, 0.0)},
        now_mono=5.0, mission_active=True,
    )
    assert pause_blk is not None and "1.50m < min single-file 2.50m" in pause_blk
    assert spdb == 0.0 and ctrl_blk.prompt_pending is True


def test_corridor_aware_planner_and_leader_pause() -> None:
    fence = GeofenceConfig(radius_m=150.0)
    for gap_w in (3.0, 2.6, 1.5):
        walls = _gap_walls(gap_w, x0=10.0, x1=18.0, outer_y=160.0)
        res = plan_around_nofly_zones(
            (0.0, 0.0), [(28.0, 0.0)], walls, formation_radius_m=2.24, geofence=fence, corridor_aware=True, min_single_file_m=2.50
        )
        assert res.ok is True

    # Solid barrier (0m opening) still rejects cleanly even in corridor-aware mode
    solid = (NoFlyZone("solid", ((10.0, -160.0), (18.0, -160.0), (18.0, 160.0), (10.0, 160.0))),)
    res_solid = plan_around_nofly_zones(
        (0.0, 0.0), [(28.0, 0.0)], solid, formation_radius_m=2.24, geofence=fence, corridor_aware=True, min_single_file_m=2.50
    )
    assert res_solid.ok is False and "no path exists" in res_solid.reason

    # VirtualLeader PAUSED_CORRIDOR holds safely past 10s without triggering error timeout
    vl = VirtualLeader(VirtualLeaderConfig(pause_timeout_s=2.0), initial_xy=(0.0, 0.0))
    vl.set_goal(28.0, 0.0, now_mono=0.0)
    s1 = vl.step(dt_s=0.1, now_mono=0.1, max_drone_error_m=0.0, corridor_pause_reason="narrow gap 1.50m")
    assert s1.state == STATE_PAUSED_CORRIDOR and s1.speed_mps == 0.0
    s2 = vl.step(dt_s=0.1, now_mono=5.0, max_drone_error_m=0.0, corridor_pause_reason="narrow gap 1.50m")
    assert s2.state == STATE_PAUSED_CORRIDOR
    s3 = vl.step(dt_s=0.1, now_mono=5.1, max_drone_error_m=0.0, corridor_pause_reason=None)
    assert s3.state == STATE_MOVING
