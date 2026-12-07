"""Minimum-cost Hungarian assignment between active drones and formation slots."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from math import isfinite

import numpy as np
from scipy.optimize import linear_sum_assignment

from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationSlot,
    FormationTarget,
    preset_slots,
)
from swarmnet_master.routing import validate_fleet_size

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class AssignmentResult:
    """Deterministic optimal assignment result from active drones to formation slots."""

    targets: tuple[FormationTarget, ...]
    total_cost_m: float
    cost_matrix_shape: tuple[int, int]


def _coerce_slot(slot: FormationSlot | Sequence[float]) -> FormationSlot:
    if isinstance(slot, FormationSlot):
        if not all(map(isfinite, (slot.x, slot.y, slot.z, slot.yaw))):
            raise ValueError("FormationSlot coordinates must be finite")
        return slot
    if len(slot) == 3:
        x, y, z = float(slot[0]), float(slot[1]), float(slot[2])
        yaw = 0.0
    elif len(slot) == 4:
        x, y, z, yaw = float(slot[0]), float(slot[1]), float(slot[2]), float(slot[3])
    else:
        raise ValueError(f"Expected 3 or 4 values for slot, got {len(slot)}")
    if not all(map(isfinite, (x, y, z, yaw))):
        raise ValueError("Slot coordinates must be finite")
    return FormationSlot(x=x, y=y, z=z, yaw=yaw)


def build_cost_matrix(
    active_positions: Sequence[Vector3],
    slots: Sequence[FormationSlot | Sequence[float]],
) -> np.ndarray:
    """Compute Euclidean distance cost matrix (n_drones x n_slots)."""
    n_drones = len(active_positions)
    n_slots = len(slots)
    costs = np.empty((n_drones, n_slots), dtype=np.float64)
    coerced = [_coerce_slot(s) for s in slots]
    for row, pos in enumerate(active_positions):
        if len(pos) != 3 or not all(map(isfinite, pos)):
            raise ValueError(f"Drone position must be 3 finite floats, got {pos!r}")
        for col, slot in enumerate(coerced):
            costs[row, col] = math.dist(pos, slot.xyz)
    return costs


def assign_hungarian(
    active_positions: Mapping[int, Vector3],
    slots: Sequence[FormationSlot | Sequence[float]],
) -> AssignmentResult:
    """Assign each active drone ID to a distinct slot minimizing total Euclidean distance."""
    coerced = [_coerce_slot(s) for s in slots]
    if not active_positions:
        return AssignmentResult(targets=(), total_cost_m=0.0, cost_matrix_shape=(0, len(coerced)))

    drone_ids = sorted(active_positions)
    for drone_id in drone_ids:
        validate_fleet_size(drone_id)
    if len(coerced) < len(drone_ids):
        raise ValueError(
            f"Need at least {len(drone_ids)} formation slots for active drones, got {len(coerced)}"
        )

    ordered_positions = [active_positions[drone_id] for drone_id in drone_ids]
    costs = build_cost_matrix(ordered_positions, coerced)
    row_ind, col_ind = linear_sum_assignment(costs)
    total_cost = float(costs[row_ind, col_ind].sum())

    assigned_by_row = {int(r): int(c) for r, c in zip(row_ind, col_ind)}
    targets = tuple(
        FormationTarget(
            drone_id=drone_ids[row],
            x=coerced[assigned_by_row[row]].x,
            y=coerced[assigned_by_row[row]].y,
            z=coerced[assigned_by_row[row]].z,
            yaw=coerced[assigned_by_row[row]].yaw,
        )
        for row in range(len(drone_ids))
    )
    return AssignmentResult(
        targets=targets,
        total_cost_m=total_cost,
        cost_matrix_shape=(len(drone_ids), len(coerced)),
    )


def reassign_formation(
    preset: str,
    active_positions: Mapping[int, Vector3],
    *,
    spacing_m: float = DEFAULT_SPACING_M,
    altitude_m: float = DEFAULT_ALTITUDE_M,
    grid_width: int = DEFAULT_GRID_WIDTH,
) -> AssignmentResult:
    """Regenerate a preset sized to active_positions and compute its optimal assignment."""
    if not active_positions:
        return AssignmentResult(targets=(), total_cost_m=0.0, cost_matrix_shape=(0, 0))
    slots = preset_slots(
        preset,
        len(active_positions),
        spacing_m=spacing_m,
        altitude_m=altitude_m,
        grid_width=grid_width,
    )
    return assign_hungarian(active_positions, slots)
