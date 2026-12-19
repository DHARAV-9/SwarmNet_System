"""Tests for ROS2-independent formation presets and spacing geometry."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_master"))

from swarmnet_master.formation import (
    formation_type_code,
    grid_targets,
    normalize_preset,
    preset_slots,
    step_spacing_ramp,
)


def _min_pairwise_distance(points: list[tuple[float, float, float]]) -> float:
    return min(
        math.dist(points[i], points[j])
        for i in range(len(points))
        for j in range(i + 1, len(points))
    )


def test_grid_targets_cover_fifty_drones_with_two_meter_spacing():
    targets = grid_targets(50)

    assert len(targets) == 50
    assert targets[0].drone_id == 1
    assert targets[-1].drone_id == 50
    assert (targets[0].x, targets[0].y, targets[0].z) == (-9.0, -4.0, 5.0)
    assert (targets[-1].x, targets[-1].y) == (9.0, 4.0)
    assert len({target.x for target in targets}) == 10
    assert len({target.y for target in targets}) == 5
    assert (targets[1].x - targets[0].x) == 2.0
    assert (targets[10].y - targets[0].y) == 2.0


def test_partial_row_is_centered_and_fifty_is_not_a_limit():
    targets = grid_targets(51)
    assert len(targets) == 51
    assert targets[-1].x == 0.0
    assert targets[-1].y - targets[-2].y == 2.0


@pytest.mark.parametrize("count", [0, 255])
def test_fleet_rejects_unusable_mavlink_id(count):
    with pytest.raises(ValueError, match="MAVLink"):
        grid_targets(count)


@pytest.mark.parametrize("preset", ["grid", "V", "v", "circle", "line"])
@pytest.mark.parametrize("spacing", [2.0, 3.5])
def test_presets_respect_minimum_spacing_and_altitude(preset: str, spacing: float):
    slots = preset_slots(preset, 5, spacing_m=spacing, altitude_m=3.0, grid_width=3)
    assert len(slots) == 5
    assert all(slot.z == pytest.approx(3.0) for slot in slots)
    assert _min_pairwise_distance([slot.xyz for slot in slots]) >= spacing - 1e-9


def test_v_and_circle_geometry_for_five_drones():
    v_slots = preset_slots("V", 5, spacing_m=2.0, altitude_m=2.5)
    # Apex x=0 with symmetric left/right arms
    assert v_slots[0].x == pytest.approx(0.0)
    assert v_slots[1].x == pytest.approx(-v_slots[2].x)
    assert v_slots[3].x == pytest.approx(-v_slots[4].x)
    assert v_slots[0].y > v_slots[1].y > v_slots[3].y
    assert math.dist(v_slots[0].xyz, v_slots[1].xyz) == pytest.approx(2.0)

    c_slots = preset_slots("circle", 5, spacing_m=2.0, altitude_m=2.5)
    radii = [math.hypot(s.x, s.y) for s in c_slots]
    assert max(radii) - min(radii) < 1e-9
    for idx in range(5):
        assert math.dist(c_slots[idx].xyz, c_slots[(idx + 1) % 5].xyz) == pytest.approx(2.0)

    l_slots = preset_slots("line", 5, spacing_m=2.0, altitude_m=2.5)
    assert [s.x for s in l_slots] == pytest.approx([-4.0, -2.0, 0.0, 2.0, 4.0])
    assert all(s.y == pytest.approx(0.0) for s in l_slots)


def test_preset_normalization_and_codes():
    assert normalize_preset(" V ") == "v"
    assert formation_type_code("grid") == 0
    assert formation_type_code("V") == 1
    assert formation_type_code("circle") == 2
    assert formation_type_code("line") == 3
    with pytest.raises(ValueError, match="Unsupported formation preset"):
        normalize_preset("triangle")


def test_step_spacing_ramp_smooth_rate_limit():
    cur = 2.0
    for _ in range(10):
        cur, changing = step_spacing_ramp(cur, 3.0, 0.1, max_rate_mps=0.5)
        assert changing is True
    assert cur == pytest.approx(2.5)
    for _ in range(10):
        cur, changing = step_spacing_ramp(cur, 3.0, 0.1, max_rate_mps=0.5)
    assert cur == pytest.approx(3.0)
    cur_done, still_changing = step_spacing_ramp(cur, 3.0, 0.1, max_rate_mps=0.5)
    assert cur_done == pytest.approx(3.0)
    assert still_changing is False

    cur_dn, ch_dn = step_spacing_ramp(2.5, 1.5, 0.5, max_rate_mps=0.5)
    assert cur_dn == pytest.approx(2.25) and ch_dn is True
    with pytest.raises(ValueError):
        step_spacing_ramp(2.0, 2.5, -0.1)
