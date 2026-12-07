"""Runtime minimum-separation and velocity-limit safety monitor over measured states.

This check observes measured DroneState positions and velocities and logs every
threshold violation. It is NOT an ORCA or collision-free control guarantee.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
import math
from math import isfinite

Vector3 = tuple[float, float, float]

VIOLATION_MIN_SEPARATION = "MIN_SEPARATION"
VIOLATION_VELOCITY_LIMIT = "VELOCITY_LIMIT"


@dataclass(frozen=True)
class SafetyViolation:
    """Single separation or speed violation detected at one evaluation tick."""

    kind: str
    drone_ids: tuple[int, ...]
    measured: float
    limit: float
    wall_time_s: float

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "drone_ids": list(self.drone_ids),
            "measured": round(self.measured, 4),
            "limit": round(self.limit, 4),
            "wall_time_s": self.wall_time_s,
        }


@dataclass(frozen=True)
class SafetyTickReport:
    """Summary of one 10 Hz safety check pass."""

    violations: tuple[SafetyViolation, ...]
    min_observed_separation_m: float | None
    closest_pair: tuple[int, int] | None
    max_observed_speed_mps: float | None
    fastest_drone_id: int | None


@dataclass
class SafetyMonitor:
    """Monitor pairwise distance and speed limits using measured DroneState values."""

    min_separation_m: float = 1.2
    max_speed_mps: float = 3.0
    max_history: int = 200
    total_violations: int = field(default=0, init=False)
    separation_violation_count: int = field(default=0, init=False)
    velocity_violation_count: int = field(default=0, init=False)
    min_ever_separation_m: float | None = field(default=None, init=False)
    max_ever_speed_mps: float | None = field(default=None, init=False)
    recent_violations: list[SafetyViolation] = field(default_factory=list, init=False)

    def __post_init__(self) -> None:
        self._validate_limits(self.min_separation_m, self.max_speed_mps)

    @staticmethod
    def _validate_limits(min_separation_m: float, max_speed_mps: float) -> None:
        if not isfinite(min_separation_m) or min_separation_m <= 0.0:
            raise ValueError("min_separation_m must be finite and positive")
        if not isfinite(max_speed_mps) or max_speed_mps <= 0.0:
            raise ValueError("max_speed_mps must be finite and positive")

    def update_limits(
        self,
        *,
        min_separation_m: float | None = None,
        max_speed_mps: float | None = None,
    ) -> None:
        new_sep = self.min_separation_m if min_separation_m is None else float(min_separation_m)
        new_spd = self.max_speed_mps if max_speed_mps is None else float(max_speed_mps)
        self._validate_limits(new_sep, new_spd)
        self.min_separation_m = new_sep
        self.max_speed_mps = new_spd

    def _record(self, violation: SafetyViolation) -> None:
        self.total_violations += 1
        if violation.kind == VIOLATION_MIN_SEPARATION:
            self.separation_violation_count += 1
        elif violation.kind == VIOLATION_VELOCITY_LIMIT:
            self.velocity_violation_count += 1
        self.recent_violations.append(violation)
        if len(self.recent_violations) > self.max_history:
            del self.recent_violations[: len(self.recent_violations) - self.max_history]

    def check(
        self,
        positions: Mapping[int, Vector3],
        velocities: Mapping[int, Vector3],
        wall_time_s: float,
    ) -> SafetyTickReport:
        """Evaluate pairwise separations and vehicle speeds on one snapshot."""
        violations: list[SafetyViolation] = []
        valid_ids = [
            did
            for did in sorted(positions)
            if len(positions[did]) == 3 and all(map(isfinite, positions[did]))
        ]

        min_sep: float | None = None
        closest_pair: tuple[int, int] | None = None
        for idx in range(len(valid_ids)):
            di = valid_ids[idx]
            pi = positions[di]
            for jdx in range(idx + 1, len(valid_ids)):
                dj = valid_ids[jdx]
                dist_m = math.dist(pi, positions[dj])
                if min_sep is None or dist_m < min_sep:
                    min_sep = dist_m
                    closest_pair = (di, dj)
                if dist_m < self.min_separation_m:
                    v = SafetyViolation(
                        kind=VIOLATION_MIN_SEPARATION,
                        drone_ids=(di, dj),
                        measured=dist_m,
                        limit=self.min_separation_m,
                        wall_time_s=wall_time_s,
                    )
                    violations.append(v)
                    self._record(v)

        if min_sep is not None and (
            self.min_ever_separation_m is None or min_sep < self.min_ever_separation_m
        ):
            self.min_ever_separation_m = min_sep

        max_spd: float | None = None
        fastest_id: int | None = None
        for did in sorted(velocities):
            vel = velocities[did]
            if len(vel) != 3 or not all(map(isfinite, vel)):
                continue
            speed_mps = math.sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2])
            if max_spd is None or speed_mps > max_spd:
                max_spd = speed_mps
                fastest_id = did
            if speed_mps > self.max_speed_mps:
                v = SafetyViolation(
                    kind=VIOLATION_VELOCITY_LIMIT,
                    drone_ids=(did,),
                    measured=speed_mps,
                    limit=self.max_speed_mps,
                    wall_time_s=wall_time_s,
                )
                violations.append(v)
                self._record(v)

        if max_spd is not None and (
            self.max_ever_speed_mps is None or max_spd > self.max_ever_speed_mps
        ):
            self.max_ever_speed_mps = max_spd

        return SafetyTickReport(
            violations=tuple(violations),
            min_observed_separation_m=min_sep,
            closest_pair=closest_pair,
            max_observed_speed_mps=max_spd,
            fastest_drone_id=fastest_id,
        )

    def to_payload(self, tick: SafetyTickReport, wall_time_s: float) -> dict:
        """Build a JSON-serializable summary payload for /swarm/safety_status."""
        return {
            "wall_time_s": wall_time_s,
            "limits": {
                "min_separation_m": self.min_separation_m,
                "max_speed_mps": self.max_speed_mps,
            },
            "tick": {
                "min_separation_m": round(tick.min_observed_separation_m, 4)
                if tick.min_observed_separation_m is not None
                else None,
                "closest_pair": list(tick.closest_pair) if tick.closest_pair else None,
                "max_speed_mps": round(tick.max_observed_speed_mps, 4)
                if tick.max_observed_speed_mps is not None
                else None,
                "fastest_drone_id": tick.fastest_drone_id,
                "violations": [v.to_dict() for v in tick.violations],
            },
            "cumulative": {
                "total_violations": self.total_violations,
                "separation_violation_count": self.separation_violation_count,
                "velocity_violation_count": self.velocity_violation_count,
                "min_ever_separation_m": round(self.min_ever_separation_m, 4)
                if self.min_ever_separation_m is not None
                else None,
                "max_ever_speed_mps": round(self.max_ever_speed_mps, 4)
                if self.max_ever_speed_mps is not None
                else None,
            },
            "recent_violations": [v.to_dict() for v in self.recent_violations[-20:]],
        }
