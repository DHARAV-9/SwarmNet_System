"""Geofence and altitude checks for click-to-go fleet missions."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import hypot, isfinite


@dataclass(frozen=True)
class GeofenceConfig:
    """Cylindrical mission geofence centered on Gazebo world origin (0, 0)."""

    radius_m: float = 150.0
    min_altitude_m: float = 1.0
    max_altitude_m: float = 30.0

    def __post_init__(self) -> None:
        if not isfinite(self.radius_m) or self.radius_m <= 0.0:
            raise ValueError(f"geofence radius_m must be finite and positive, got {self.radius_m!r}")
        if not isfinite(self.min_altitude_m) or self.min_altitude_m <= 0.0:
            raise ValueError(f"geofence min_altitude_m must be finite and positive, got {self.min_altitude_m!r}")
        if not isfinite(self.max_altitude_m) or self.max_altitude_m <= self.min_altitude_m:
            raise ValueError(f"geofence max_altitude_m must exceed min_altitude_m, got {self.max_altitude_m!r}")


def check_geofence(
    goal_xy: tuple[float, float],
    slot_offsets_xy: Sequence[tuple[float, float]],
    altitude_m: float,
    fence: GeofenceConfig,
) -> tuple[bool, str]:
    """Validate that goal center, every formation slot, and altitude fit inside geofence."""
    gx, gy = goal_xy
    if not (isfinite(gx) and isfinite(gy) and isfinite(altitude_m)):
        return False, "goal coordinates and altitude must be finite"

    if altitude_m < fence.min_altitude_m or altitude_m > fence.max_altitude_m:
        return (
            False,
            f"altitude {altitude_m:.2f}m outside allowed range [{fence.min_altitude_m:.1f}, {fence.max_altitude_m:.1f}]m",
        )

    center_dist = hypot(gx, gy)
    if center_dist > fence.radius_m:
        return (
            False,
            f"goal distance {center_dist:.2f}m exceeds geofence radius {fence.radius_m:.2f}m",
        )

    for idx, (dx, dy) in enumerate(slot_offsets_xy):
        slot_dist = hypot(gx + dx, gy + dy)
        if slot_dist > fence.radius_m:
            return (
                False,
                f"formation slot {idx} radius {slot_dist:.2f}m exceeds geofence radius {fence.radius_m:.2f}m",
            )

    return True, "inside geofence"
