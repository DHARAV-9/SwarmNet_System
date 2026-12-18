"""Runtime minimum-separation and velocity-limit safety monitor over measured states.

This check observes measured DroneState positions and velocities and logs every
threshold violation. It is NOT an ORCA or collision-free control guarantee.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import math
from math import isfinite

from swarmnet_master.nofly_planner import point_in_polygon, point_to_polygon_signed_distance_m

Vector3 = tuple[float, float, float]

VIOLATION_MIN_SEPARATION = "MIN_SEPARATION"
VIOLATION_VELOCITY_LIMIT = "VELOCITY_LIMIT"

DEFAULT_HIT_DRONE_RADIUS_M = 0.35
DEFAULT_HIT_COLLISION_DIST_M = 0.70
VIRTUAL_HIT_NOTE = "Virtual hit only — nothing physical happens in Gazebo."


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


@dataclass(frozen=True)
class HitObstacle:
    """2D polygon obstacle checked by VirtualHitDetector."""

    zone_id: str
    label: str
    vertices_xy: tuple[tuple[float, float], ...]
    category: str = "nofly"  # 'building' or 'nofly'
    height_m: float | None = None
    min_height_m: float | None = None
    allow_fly_over: bool = False


@dataclass(frozen=True)
class VirtualHitEvent:
    """Single virtual hit event against a building, no-fly polygon, or another drone."""

    hit_seq: int
    drone_id: int
    target_type: str  # 'building', 'nofly', 'drone_drone'
    target_label: str
    other_drone_id: int | None
    measured_m: float
    limit_m: float
    position_xy: tuple[float, float]
    wall_time_s: float
    message: str
    demo: bool = False

    def to_dict(self) -> dict:
        return {
            "hit_seq": self.hit_seq,
            "drone_id": self.drone_id,
            "target_type": self.target_type,
            "target_label": self.target_label,
            "other_drone_id": self.other_drone_id,
            "measured_m": round(self.measured_m, 4),
            "limit_m": round(self.limit_m, 4),
            "position_xy": [round(self.position_xy[0], 4), round(self.position_xy[1], 4)],
            "wall_time_s": self.wall_time_s,
            "message": self.message,
            "demo": self.demo,
        }


@dataclass
class VirtualHitDetector:
    """Virtual hit detector & crashed-state ledger (visualization only; no physical Gazebo impact)."""

    drone_radius_m: float = DEFAULT_HIT_DRONE_RADIUS_M
    collision_distance_m: float = DEFAULT_HIT_COLLISION_DIST_M
    max_history: int = 50
    hit_seq: int = field(default=0, init=False)
    total_hits: int = field(default=0, init=False)
    crashed_drones: dict[int, dict] = field(default_factory=dict, init=False)
    recent_hits: list[VirtualHitEvent] = field(default_factory=list, init=False)
    _active_keys: set[tuple[int, str, str]] = field(default_factory=set, init=False)

    def __post_init__(self) -> None:
        self._validate_limits(self.drone_radius_m, self.collision_distance_m)

    @staticmethod
    def _validate_limits(drone_radius_m: float, collision_distance_m: float) -> None:
        if not isfinite(drone_radius_m) or drone_radius_m <= 0.0:
            raise ValueError("drone_radius_m must be finite and positive")
        if not isfinite(collision_distance_m) or collision_distance_m <= 0.0:
            raise ValueError("collision_distance_m must be finite and positive")

    def update_limits(
        self,
        *,
        drone_radius_m: float | None = None,
        collision_distance_m: float | None = None,
    ) -> None:
        new_r = self.drone_radius_m if drone_radius_m is None else float(drone_radius_m)
        new_c = self.collision_distance_m if collision_distance_m is None else float(collision_distance_m)
        self._validate_limits(new_r, new_c)
        self.drone_radius_m = new_r
        self.collision_distance_m = new_c

    def _record_hit(
        self,
        *,
        drone_id: int,
        target_type: str,
        target_label: str,
        other_drone_id: int | None,
        measured_m: float,
        limit_m: float,
        position_xy: tuple[float, float],
        wall_time_s: float,
        message: str,
        demo: bool = False,
    ) -> VirtualHitEvent:
        self.hit_seq += 1
        self.total_hits += 1
        ev = VirtualHitEvent(
            hit_seq=self.hit_seq,
            drone_id=int(drone_id),
            target_type=str(target_type),
            target_label=str(target_label),
            other_drone_id=other_drone_id,
            measured_m=float(measured_m),
            limit_m=float(limit_m),
            position_xy=(float(position_xy[0]), float(position_xy[1])),
            wall_time_s=float(wall_time_s),
            message=message,
            demo=bool(demo),
        )
        self.crashed_drones[int(drone_id)] = {
            "drone_id": int(drone_id),
            "crashed": True,
            "target_type": ev.target_type,
            "target_label": ev.target_label,
            "message": ev.message,
            "position_xy": [round(ev.position_xy[0], 4), round(ev.position_xy[1], 4)],
            "wall_time_s": ev.wall_time_s,
            "hit_seq": ev.hit_seq,
            "demo": ev.demo,
        }
        self.recent_hits.append(ev)
        if len(self.recent_hits) > self.max_history:
            del self.recent_hits[: len(self.recent_hits) - self.max_history]
        return ev

    @staticmethod
    def _altitude_blocks(obs: HitObstacle, alt_m: float) -> bool:
        if obs.category != "building":
            return True
        if obs.min_height_m is not None and alt_m <= obs.min_height_m - 1.0:
            return False
        if obs.allow_fly_over and obs.height_m is not None and alt_m >= obs.height_m + 1.0:
            return False
        return True

    def check(
        self,
        positions: Mapping[int, Vector3],
        obstacles: Sequence[HitObstacle],
        wall_time_s: float,
    ) -> tuple[VirtualHitEvent, ...]:
        """Evaluate live drone radii against buildings/no-fly zones and pairwise collision distance."""
        valid_ids = [
            did
            for did in sorted(positions)
            if len(positions[did]) == 3 and all(map(isfinite, positions[did]))
        ]
        now_active: set[tuple[int, str, str]] = set()
        new_events: list[VirtualHitEvent] = []

        # 1. Pairwise drone-drone collision check
        for idx in range(len(valid_ids)):
            di = valid_ids[idx]
            pi = positions[di]
            for jdx in range(idx + 1, len(valid_ids)):
                dj = valid_ids[jdx]
                pj = positions[dj]
                dist_m = math.dist(pi, pj)
                if dist_m < self.collision_distance_m:
                    for a, pa, b in ((di, pi, dj), (dj, pj, di)):
                        key = (a, "drone_drone", f"D{b}")
                        now_active.add(key)
                        if key not in self._active_keys:
                            new_events.append(
                                self._record_hit(
                                    drone_id=a,
                                    target_type="drone_drone",
                                    target_label=f"D{b}",
                                    other_drone_id=b,
                                    measured_m=dist_m,
                                    limit_m=self.collision_distance_m,
                                    position_xy=(pa[0], pa[1]),
                                    wall_time_s=wall_time_s,
                                    message=f"D{a} HIT D{b} ({dist_m:.2f}m < {self.collision_distance_m:.2f}m)",
                                )
                            )

        # 2. Drone radius vs building / virtual no-fly polygon
        for did in valid_ids:
            px, py, pz = positions[did]
            p2 = (px, py)
            for obs in obstacles:
                if len(obs.vertices_xy) < 3 or not self._altitude_blocks(obs, pz):
                    continue
                inside = point_in_polygon(p2, obs.vertices_xy)
                signed_d = -0.01 if inside else point_to_polygon_signed_distance_m(p2, obs.vertices_xy)
                if inside or signed_d < self.drone_radius_m:
                    lbl = obs.label or obs.zone_id
                    cat = "building" if obs.category == "building" else "nofly"
                    key = (did, cat, lbl)
                    now_active.add(key)
                    if key not in self._active_keys:
                        cat_txt = "building" if cat == "building" else "no-fly"
                        new_events.append(
                            self._record_hit(
                                drone_id=did,
                                target_type=cat,
                                target_label=lbl,
                                other_drone_id=None,
                                measured_m=max(0.0, signed_d),
                                limit_m=self.drone_radius_m,
                                position_xy=p2,
                                wall_time_s=wall_time_s,
                                message=f"D{did} HIT {cat_txt} ({lbl})",
                            )
                        )

        self._active_keys = now_active
        return tuple(new_events)

    def trigger_demo_hit(
        self,
        *,
        drone_id: int = 2,
        target_type: str = "building",
        target_label: str = "Demo Building",
        position_xy: tuple[float, float] = (0.0, 0.0),
        wall_time_s: float | None = None,
    ) -> VirtualHitEvent:
        """Record a synthetic virtual-only hit for UI demonstration (nothing physical happens)."""
        t_wall = float(wall_time_s) if wall_time_s is not None else 0.0
        ttype = str(target_type or "building").strip().lower()
        if ttype not in ("building", "nofly", "drone_drone"):
            ttype = "building"
        lbl = str(target_label or "Demo Building").strip() or "Demo Building"
        cat_txt = "building" if ttype == "building" else ("no-fly" if ttype == "nofly" else lbl)
        msg = f"D{drone_id} HIT {cat_txt}" + (f" ({lbl})" if ttype != "drone_drone" else "")
        return self._record_hit(
            drone_id=drone_id,
            target_type=ttype,
            target_label=lbl,
            other_drone_id=None,
            measured_m=0.0,
            limit_m=self.drone_radius_m,
            position_xy=position_xy,
            wall_time_s=t_wall,
            message=msg,
            demo=True,
        )

    def clear_hits(self) -> None:
        """Reset latched virtual crashed states and active hit edge latches."""
        self.crashed_drones.clear()
        self.recent_hits.clear()
        self._active_keys.clear()

    def to_payload(self) -> dict:
        return {
            "virtual_only_note": VIRTUAL_HIT_NOTE,
            "drone_radius_m": self.drone_radius_m,
            "collision_distance_m": self.collision_distance_m,
            "hit_seq": self.hit_seq,
            "total_hits": self.total_hits,
            "crashed_drones": {str(k): dict(v) for k, v in sorted(self.crashed_drones.items())},
            "recent_hits": [h.to_dict() for h in reversed(self.recent_hits[-20:])],
        }
