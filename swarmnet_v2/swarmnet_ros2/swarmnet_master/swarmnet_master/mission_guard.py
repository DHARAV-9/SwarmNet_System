"""Geofence, world ground bounds, and altitude checks for SwarmNet v2 missions."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from math import hypot, isfinite

WORLD_GROUND_HALF_EXTENT_M = 250.0


@dataclass(frozen=True)
class GeofenceConfig:
    """Cylindrical mission geofence centered at (center_x_m, center_y_m) in Gazebo world ENU."""

    radius_m: float = 150.0
    min_altitude_m: float = 1.0
    max_altitude_m: float = 30.0
    center_x_m: float = 0.0
    center_y_m: float = 0.0

    def __post_init__(self) -> None:
        if not isfinite(self.radius_m) or self.radius_m <= 0.0:
            raise ValueError(f"geofence radius_m must be finite and positive, got {self.radius_m!r}")
        if not isfinite(self.min_altitude_m) or self.min_altitude_m <= 0.0:
            raise ValueError(f"geofence min_altitude_m must be finite and positive, got {self.min_altitude_m!r}")
        if not isfinite(self.max_altitude_m) or self.max_altitude_m <= self.min_altitude_m:
            raise ValueError(f"geofence max_altitude_m must exceed min_altitude_m, got {self.max_altitude_m!r}")
        if not (isfinite(self.center_x_m) and isfinite(self.center_y_m)):
            raise ValueError(
                f"geofence center ({self.center_x_m!r}, {self.center_y_m!r}) must be finite"
            )


def world_ground_warning_for_circle(
    center_x_m: float,
    center_y_m: float,
    radius_m: float,
    half_extent_m: float = WORLD_GROUND_HALF_EXTENT_M,
) -> str | None:
    """Warn if a cylindrical fence perimeter extends beyond the Gazebo +-250 m ground plane."""
    max_x = abs(center_x_m) + radius_m
    max_y = abs(center_y_m) + radius_m
    if max_x > half_extent_m or max_y > half_extent_m:
        return (
            f"geofence perimeter (|x|<={max_x:.1f}m, |y|<={max_y:.1f}m) extends beyond "
            f"Gazebo ground plane (+-{half_extent_m:.0f}m)"
        )
    return None


def world_ground_warning_for_points(
    points_xy: Sequence[tuple[float, float]],
    half_extent_m: float = WORLD_GROUND_HALF_EXTENT_M,
) -> str | None:
    """Return a warning if any world-ENU point lies outside +-half_extent_m."""
    for idx, (x, y) in enumerate(points_xy):
        if abs(x) > half_extent_m or abs(y) > half_extent_m:
            return (
                f"point {idx} at ({x:.1f}, {y:.1f})m exceeds Gazebo ground plane "
                f"(+-{half_extent_m:.0f}m)"
            )
    return None


def check_geofence(
    goal_xy: tuple[float, float],
    slot_offsets_xy: Sequence[tuple[float, float]],
    altitude_m: float,
    fence: GeofenceConfig,
    *,
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
) -> tuple[bool, str]:
    """Validate that goal center, every formation slot, altitude, and ground bounds fit safely."""
    gx, gy = goal_xy
    if not (isfinite(gx) and isfinite(gy) and isfinite(altitude_m)):
        return False, "goal coordinates and altitude must be finite"

    if altitude_m < fence.min_altitude_m or altitude_m > fence.max_altitude_m:
        return (
            False,
            f"altitude {altitude_m:.2f}m outside allowed range [{fence.min_altitude_m:.1f}, {fence.max_altitude_m:.1f}]m",
        )

    if world_half_extent_m is not None and (abs(gx) > world_half_extent_m or abs(gy) > world_half_extent_m):
        return (
            False,
            f"goal ({gx:.2f}, {gy:.2f})m exceeds Gazebo ground plane (+-{world_half_extent_m:.0f}m)",
        )

    center_dist = hypot(gx - fence.center_x_m, gy - fence.center_y_m)
    if center_dist > fence.radius_m:
        return (
            False,
            f"goal distance {center_dist:.2f}m exceeds geofence radius {fence.radius_m:.2f}m",
        )

    for idx, (dx, dy) in enumerate(slot_offsets_xy):
        sx = gx + dx
        sy = gy + dy
        if world_half_extent_m is not None and (abs(sx) > world_half_extent_m or abs(sy) > world_half_extent_m):
            return (
                False,
                f"formation slot {idx} at ({sx:.2f}, {sy:.2f})m exceeds Gazebo ground plane (+-{world_half_extent_m:.0f}m)",
            )
        slot_dist = hypot(sx - fence.center_x_m, sy - fence.center_y_m)
        if slot_dist > fence.radius_m:
            return (
                False,
                f"formation slot {idx} radius {slot_dist:.2f}m exceeds geofence radius {fence.radius_m:.2f}m",
            )

    return True, "inside geofence"


def check_geofence_change(
    candidate: GeofenceConfig,
    drone_positions_xy: Mapping[int, tuple[float, float]],
    slot_targets_xy: Mapping[int, tuple[float, float]] | Sequence[tuple[float, float]],
    *,
    mission_active: bool,
    mission_reason: str = "",
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
) -> tuple[bool, str, str | None]:
    """Validate a runtime geofence center/radius update against active mission & fleet containment."""
    if mission_active:
        detail = f" ({mission_reason})" if mission_reason else ""
        return False, f"cannot change geofence during an active mission{detail}", None

    if world_half_extent_m is not None and (
        abs(candidate.center_x_m) > world_half_extent_m or abs(candidate.center_y_m) > world_half_extent_m
    ):
        return (
            False,
            f"geofence center ({candidate.center_x_m:.1f}, {candidate.center_y_m:.1f})m "
            f"exceeds Gazebo ground plane (+-{world_half_extent_m:.0f}m)",
            None,
        )

    for did in sorted(drone_positions_xy):
        dx, dy = drone_positions_xy[did]
        if not (isfinite(dx) and isfinite(dy)):
            return False, f"drone {did} has non-finite position", None
        dist = hypot(dx - candidate.center_x_m, dy - candidate.center_y_m)
        if dist > candidate.radius_m:
            return (
                False,
                f"drone {did} (dist {dist:.2f}m) would end outside geofence radius {candidate.radius_m:.2f}m",
                None,
            )

    slot_items: list[tuple[int | str, tuple[float, float]]]
    if isinstance(slot_targets_xy, Mapping):
        slot_items = [(f"for drone {k}", slot_targets_xy[k]) for k in sorted(slot_targets_xy)]
    else:
        slot_items = [(f"#{idx}", xy) for idx, xy in enumerate(slot_targets_xy)]

    for label, (sx, sy) in slot_items:
        if not (isfinite(sx) and isfinite(sy)):
            return False, f"formation slot {label} has non-finite position", None
        sdist = hypot(sx - candidate.center_x_m, sy - candidate.center_y_m)
        if sdist > candidate.radius_m:
            return (
                False,
                f"formation slot {label} (dist {sdist:.2f}m) would end outside geofence radius {candidate.radius_m:.2f}m",
                None,
            )

    warn = (
        world_ground_warning_for_circle(
            candidate.center_x_m, candidate.center_y_m, candidate.radius_m, world_half_extent_m
        )
        if world_half_extent_m is not None
        else None
    )
    return True, "geofence updated", warn


def check_route_geofence(
    waypoints_xy: Sequence[tuple[float, float]],
    slot_offsets_xy: Sequence[tuple[float, float]],
    altitude_m: float,
    fence: GeofenceConfig,
    *,
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
) -> tuple[bool, str]:
    """Validate that every waypoint and its formation slots fit inside the active fence & ground plane."""
    if not waypoints_xy:
        return False, "route must contain at least one waypoint"
    for idx, wp in enumerate(waypoints_xy):
        ok, reason = check_geofence(
            wp,
            slot_offsets_xy,
            altitude_m,
            fence,
            world_half_extent_m=world_half_extent_m,
        )
        if not ok:
            return False, f"waypoint {idx + 1}: {reason}"
    return True, f"route ({len(waypoints_xy)} waypoints) inside geofence"


def check_relocation_allowed(
    *,
    mission_active: bool,
    mission_reason: str = "",
    max_drone_speed_mps: float | None = None,
) -> tuple[bool, str]:
    """Allow PX4/Gazebo home relocation only when the fleet is idle hovering or landed."""
    if mission_active:
        detail = f" ({mission_reason})" if mission_reason else ""
        return False, f"cannot relocate simulation while fleet mission is active{detail}"
    if max_drone_speed_mps is not None and isfinite(max_drone_speed_mps) and max_drone_speed_mps > 0.6:
        return False, f"cannot relocate while vehicle is moving ({max_drone_speed_mps:.2f} m/s); wait until settled"
    return True, "fleet idle or landed; relocation permitted"
