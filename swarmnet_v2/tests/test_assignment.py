"""Unit tests proving Hungarian assignment optimality and lost-drone reassignment."""

from __future__ import annotations

import itertools
import math
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_master"))

from swarmnet_master.assignment import assign_hungarian, build_cost_matrix, reassign_formation
from swarmnet_master.formation import preset_slots


@pytest.mark.parametrize("seed", list(range(20)))
@pytest.mark.parametrize("n_drones", [4, 5, 6])
def test_hungarian_matches_exact_brute_force_optimal_cost(seed: int, n_drones: int):
    rng = random.Random(seed * 100 + n_drones)
    drone_ids = rng.sample(range(1, 20), n_drones)
    positions = {
        did: (rng.uniform(-10.0, 10.0), rng.uniform(-10.0, 10.0), rng.uniform(1.0, 8.0))
        for did in drone_ids
    }
    slots = [
        (rng.uniform(-10.0, 10.0), rng.uniform(-10.0, 10.0), rng.uniform(1.0, 8.0))
        for _ in range(n_drones)
    ]

    result = assign_hungarian(positions, slots)
    assert len(result.targets) == n_drones
    assert [t.drone_id for t in result.targets] == sorted(drone_ids)
    # Distinct slot assignments
    assert len({t.xyz for t in result.targets}) == n_drones

    # Exact brute-force minimum total Euclidean distance across all N! permutations
    ordered_ids = sorted(drone_ids)
    best_cost = min(
        sum(math.dist(positions[did], slots[slot_idx]) for did, slot_idx in zip(ordered_ids, perm))
        for perm in itertools.permutations(range(n_drones))
    )
    assert result.total_cost_m == pytest.approx(best_cost, rel=1e-9, abs=1e-9)


def test_hungarian_assigns_rectangular_subset_optimally_on_random_cases():
    rng = random.Random(2026)
    for _ in range(15):
        n_active = 4
        n_slots = 6
        positions = {
            did: (rng.uniform(-6.0, 6.0), rng.uniform(-6.0, 6.0), 2.5)
            for did in (1, 3, 4, 5)
        }
        slots = [
            (rng.uniform(-6.0, 6.0), rng.uniform(-6.0, 6.0), 2.5)
            for _ in range(n_slots)
        ]
        result = assign_hungarian(positions, slots)
        best_cost = min(
            sum(math.dist(positions[did], slots[slot_idx]) for did, slot_idx in zip((1, 3, 4, 5), perm))
            for perm in itertools.permutations(range(n_slots), n_active)
        )
        assert result.cost_matrix_shape == (4, 6)
        assert result.total_cost_m == pytest.approx(best_cost, rel=1e-9, abs=1e-9)


@pytest.mark.parametrize("preset", ["grid", "v", "circle", "line"])
def test_reassign_when_drone_is_lost_shrinks_and_minimizes_travel(preset: str):
    initial_slots = preset_slots(preset, 5, spacing_m=2.0, altitude_m=2.5, grid_width=3)
    full_positions = {idx + 1: s.xyz for idx, s in enumerate(initial_slots)}

    # Lose drone 2, leaving 4 healthy vehicles
    surviving = {did: pos for did, pos in full_positions.items() if did != 2}
    reassigned = reassign_formation(preset, surviving, spacing_m=2.0, altitude_m=2.5, grid_width=3)

    assert [t.drone_id for t in reassigned.targets] == [1, 3, 4, 5]
    expected_slots = [s.xyz for s in preset_slots(preset, 4, spacing_m=2.0, altitude_m=2.5, grid_width=3)]
    assert sorted(t.xyz for t in reassigned.targets) == sorted(expected_slots)

    # Confirm optimality against all 4! assignments
    best_cost = min(
        sum(math.dist(surviving[did], slot) for did, slot in zip([1, 3, 4, 5], perm))
        for perm in itertools.permutations(expected_slots)
    )
    assert reassigned.total_cost_m == pytest.approx(best_cost, rel=1e-9, abs=1e-9)


def test_assignment_handles_empty_or_invalid_inputs():
    empty = reassign_formation("grid", {})
    assert empty.targets == ()
    assert empty.total_cost_m == 0.0

    with pytest.raises(ValueError, match="at least 2"):
        assign_hungarian({1: (0.0, 0.0, 2.0), 2: (2.0, 0.0, 2.0)}, [(0.0, 0.0, 2.0)])

    with pytest.raises(ValueError, match="finite"):
        build_cost_matrix([(math.nan, 0.0, 2.0)], [(0.0, 0.0, 2.0)])
