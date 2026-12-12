"""Formation preset geometry and target builders shared by master and tests."""

from __future__ import annotations

from dataclasses import dataclass
import math
from math import cos, isfinite, pi, sin, sqrt

from swarmnet_master.routing import validate_fleet_size

DEFAULT_GRID_WIDTH = 10
DEFAULT_SPACING_M = 2.0
DEFAULT_ALTITUDE_M = 5.0

FORMATION_TYPE_CODES: dict[str, int] = {
    "grid": 0,
    "v": 1,
    "circle": 2,
    "line": 3,
}


@dataclass(frozen=True)
class FormationSlot:
    """One anonymous world-ENU target slot in a formation preset."""

    x: float
    y: float
    z: float
    yaw: float = 0.0

    @property
    def xyz(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class FormationTarget:
    """A formation target assigned to one simulated drone."""

    drone_id: int
    x: float
    y: float
    z: float
    yaw: float = 0.0

    @property
    def xyz(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


def normalize_preset(preset: str) -> str:
    """Normalize a preset name to one of 'grid', 'v', 'circle', or 'line'."""
    key = preset.strip().lower()
    if key not in FORMATION_TYPE_CODES:
        supported = ", ".join(FORMATION_TYPE_CODES)
        raise ValueError(f"Unsupported formation preset {preset!r}; expected one of: {supported}")
    return key


def formation_type_code(preset: str) -> int:
    """Return the uint8 DesiredFormation.formation_type code for a preset."""
    return FORMATION_TYPE_CODES[normalize_preset(preset)]


def preset_slots(
    preset: str,
    n_slots: int,
    *,
    spacing_m: float = DEFAULT_SPACING_M,
    altitude_m: float = DEFAULT_ALTITUDE_M,
    grid_width: int = DEFAULT_GRID_WIDTH,
    center_x: float = 0.0,
    center_y: float = 0.0,
) -> list[FormationSlot]:
    """Generate world-ENU formation slots around (center_x, center_y) with >= spacing_m separation."""
    normalized = normalize_preset(preset)
    validate_fleet_size(n_slots)
    if grid_width < 1 or not isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError("grid width and spacing must be positive")
    if not isfinite(altitude_m) or altitude_m <= 0:
        raise ValueError("hover altitude must be finite and positive")
    if not isfinite(center_x) or not isfinite(center_y):
        raise ValueError("formation center coordinates must be finite")

    cx, cy = float(center_x), float(center_y)
    if normalized == "grid":
        n_rows = (n_slots + grid_width - 1) // grid_width
        slots: list[FormationSlot] = []
        for idx in range(n_slots):
            row, col = divmod(idx, grid_width)
            row_width = min(grid_width, n_slots - row * grid_width)
            slots.append(
                FormationSlot(
                    x=cx + (col - (row_width - 1) / 2.0) * spacing_m,
                    y=cy + (row - (n_rows - 1) / 2.0) * spacing_m,
                    z=altitude_m,
                )
            )
        return slots

    if normalized == "line":
        return [
            FormationSlot(
                x=cx + (idx - (n_slots - 1) / 2.0) * spacing_m,
                y=cy,
                z=altitude_m,
            )
            for idx in range(n_slots)
        ]

    if normalized == "v":
        # Symmetric 45-degree half-angle V opening toward -Y (apex forward at +Y).
        # Step along each arm is spacing_m; cross-arm separation is sqrt(2) * k * spacing_m.
        raw_xy: list[tuple[float, float]] = [(0.0, 0.0)]
        step = spacing_m / sqrt(2.0)
        for idx in range(1, n_slots):
            arm_rank = (idx + 1) // 2
            side = -1.0 if idx % 2 == 1 else 1.0
            raw_xy.append((side * arm_rank * step, -arm_rank * step))
        mean_y = sum(y for _, y in raw_xy) / len(raw_xy)
        return [FormationSlot(x=cx + x, y=cy + (y - mean_y), z=altitude_m) for x, y in raw_xy]

    # circle: choose radius so adjacent chord distance is exact spacing_m.
    if n_slots == 1:
        return [FormationSlot(x=cx, y=cy, z=altitude_m)]
    radius = spacing_m / (2.0 * math.sin(pi / n_slots))
    slots = []
    for idx in range(n_slots):
        theta = (pi / 2.0) - (2.0 * pi * idx) / n_slots
        slots.append(
            FormationSlot(
                x=cx + radius * cos(theta),
                y=cy + radius * sin(theta),
                z=altitude_m,
            )
        )
    return slots


def formation_targets(
    preset: str,
    n_drones: int,
    *,
    grid_width: int = DEFAULT_GRID_WIDTH,
    spacing_m: float = DEFAULT_SPACING_M,
    altitude_m: float = DEFAULT_ALTITUDE_M,
    center_x: float = 0.0,
    center_y: float = 0.0,
) -> list[FormationTarget]:
    """Assign drone IDs 1..n_drones sequentially onto a preset's slots."""
    slots = preset_slots(
        preset,
        n_slots=n_drones,
        spacing_m=spacing_m,
        altitude_m=altitude_m,
        grid_width=grid_width,
        center_x=center_x,
        center_y=center_y,
    )
    return [
        FormationTarget(drone_id=idx + 1, x=slot.x, y=slot.y, z=slot.z, yaw=slot.yaw)
        for idx, slot in enumerate(slots)
    ]


def grid_targets(
    n_drones: int,
    grid_width: int = DEFAULT_GRID_WIDTH,
    spacing_m: float = DEFAULT_SPACING_M,
    altitude_m: float = DEFAULT_ALTITUDE_M,
) -> list[FormationTarget]:
    """Lay out centered rows with up to ten columns by default."""
    return formation_targets(
        "grid",
        n_drones,
        grid_width=grid_width,
        spacing_m=spacing_m,
        altitude_m=altitude_m,
    )
