"""Fleet telemetry health monitor with stated staleness timeouts and hysteresis."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite

from swarmnet_master.routing import validate_fleet_size

Vector3 = tuple[float, float, float]

HEALTH_UNKNOWN = "UNKNOWN"
HEALTH_HEALTHY = "HEALTHY"
HEALTH_LOST = "LOST"


@dataclass(frozen=True)
class HealthEvent:
    """State transition recorded when a drone becomes healthy, lost, or recovers."""

    drone_id: int
    event: str
    at_mono: float
    at_wall: float
    reason: str
    elapsed_since_last_healthy_s: float | None


@dataclass(frozen=True)
class HealthSnapshot:
    """Immutable view of fleet health at one evaluation step."""

    states: dict[int, str]
    healthy_ids: tuple[int, ...]
    lost_ids: tuple[int, ...]
    active_for_assignment_ids: tuple[int, ...]
    healthy_positions: dict[int, Vector3]
    healthy_velocities: dict[int, Vector3]
    newly_lost: tuple[HealthEvent, ...]
    newly_recovered: tuple[HealthEvent, ...]


@dataclass
class _DroneRecord:
    status: str = HEALTH_UNKNOWN
    last_msg_at: float | None = None
    last_healthy_at: float | None = None
    last_healthy_pos: Vector3 | None = None
    last_healthy_vel: Vector3 | None = None
    healthy_streak_start: float | None = None
    last_msg_alive: bool = False
    last_msg_comms_healthy: bool = False
    last_reason: str = "no telemetry received yet"


@dataclass
class HealthMonitor:
    """Monitor per-drone DroneState staleness and trigger loss/recovery events."""

    n_drones: int
    stale_timeout_s: float = 2.5
    recovery_hold_s: float = 0.5
    _records: dict[int, _DroneRecord] = field(init=False)

    def __post_init__(self) -> None:
        validate_fleet_size(self.n_drones)
        if not isfinite(self.stale_timeout_s) or self.stale_timeout_s <= 0.0:
            raise ValueError("stale_timeout_s must be finite and positive")
        if not isfinite(self.recovery_hold_s) or self.recovery_hold_s < 0.0:
            raise ValueError("recovery_hold_s must be finite and non-negative")
        self._records = {drone_id: _DroneRecord() for drone_id in range(1, self.n_drones + 1)}

    def record_state(
        self,
        drone_id: int,
        *,
        received_at_mono: float,
        alive: bool,
        comms_healthy: bool,
        position: Vector3,
        velocity: Vector3 | None = None,
    ) -> None:
        """Ingest one DroneState observation."""
        rec = self._records.get(drone_id)
        if rec is None:
            return
        pos_valid = len(position) == 3 and all(map(isfinite, position))
        is_healthy = bool(alive and comms_healthy and pos_valid)
        rec.last_msg_at = received_at_mono
        rec.last_msg_alive = bool(alive)
        rec.last_msg_comms_healthy = bool(comms_healthy)

        if is_healthy:
            rec.last_healthy_at = received_at_mono
            rec.last_healthy_pos = (float(position[0]), float(position[1]), float(position[2]))
            if velocity is not None and len(velocity) == 3 and all(map(isfinite, velocity)):
                rec.last_healthy_vel = (float(velocity[0]), float(velocity[1]), float(velocity[2]))
            else:
                rec.last_healthy_vel = None
            if rec.healthy_streak_start is None:
                rec.healthy_streak_start = received_at_mono
            rec.last_reason = "ok"
        else:
            rec.healthy_streak_start = None
            reasons = []
            if not alive:
                reasons.append("alive=False")
            if not comms_healthy:
                reasons.append("comms_healthy=False")
            if not pos_valid:
                reasons.append("nonfinite_pose")
            rec.last_reason = ",".join(reasons) if reasons else "unhealthy"

    def evaluate(self, now_mono: float, now_wall: float) -> HealthSnapshot:
        """Advance state transitions up to now_mono and return current health snapshot."""
        newly_lost: list[HealthEvent] = []
        newly_recovered: list[HealthEvent] = []
        healthy_positions: dict[int, Vector3] = {}
        healthy_velocities: dict[int, Vector3] = {}
        healthy_ids: list[int] = []
        lost_ids: list[int] = []
        states: dict[int, str] = {}

        for drone_id, rec in sorted(self._records.items()):
            fresh_healthy = (
                rec.last_healthy_at is not None
                and (now_mono - rec.last_healthy_at) < self.stale_timeout_s
                and rec.last_msg_alive
                and rec.last_msg_comms_healthy
                and rec.last_healthy_pos is not None
            )

            if rec.status == HEALTH_UNKNOWN:
                if fresh_healthy:
                    rec.status = HEALTH_HEALTHY
            elif rec.status == HEALTH_HEALTHY:
                if not fresh_healthy:
                    age = (
                        now_mono - rec.last_healthy_at
                        if rec.last_healthy_at is not None
                        else None
                    )
                    if rec.last_msg_at is None or (now_mono - rec.last_msg_at) >= self.stale_timeout_s:
                        reason = f"telemetry_silence>={self.stale_timeout_s:.2f}s"
                    else:
                        reason = rec.last_reason
                    rec.status = HEALTH_LOST
                    newly_lost.append(
                        HealthEvent(
                            drone_id=drone_id,
                            event=HEALTH_LOST,
                            at_mono=now_mono,
                            at_wall=now_wall,
                            reason=reason,
                            elapsed_since_last_healthy_s=age,
                        )
                    )
            elif rec.status == HEALTH_LOST:
                if (
                    fresh_healthy
                    and rec.healthy_streak_start is not None
                    and (now_mono - rec.healthy_streak_start) >= self.recovery_hold_s
                ):
                    age = (
                        now_mono - rec.last_healthy_at
                        if rec.last_healthy_at is not None
                        else 0.0
                    )
                    rec.status = HEALTH_HEALTHY
                    newly_recovered.append(
                        HealthEvent(
                            drone_id=drone_id,
                            event="RECOVERED",
                            at_mono=now_mono,
                            at_wall=now_wall,
                            reason="telemetry_healthy",
                            elapsed_since_last_healthy_s=age,
                        )
                    )

            states[drone_id] = rec.status
            if rec.status == HEALTH_HEALTHY and rec.last_healthy_pos is not None:
                healthy_ids.append(drone_id)
                healthy_positions[drone_id] = rec.last_healthy_pos
                if rec.last_healthy_vel is not None:
                    healthy_velocities[drone_id] = rec.last_healthy_vel
            elif rec.status == HEALTH_LOST:
                lost_ids.append(drone_id)

        lost_set = set(lost_ids)
        active_for_assignment = tuple(
            drone_id for drone_id in range(1, self.n_drones + 1) if drone_id not in lost_set
        )
        return HealthSnapshot(
            states=states,
            healthy_ids=tuple(healthy_ids),
            lost_ids=tuple(lost_ids),
            active_for_assignment_ids=active_for_assignment,
            healthy_positions=healthy_positions,
            healthy_velocities=healthy_velocities,
            newly_lost=tuple(newly_lost),
            newly_recovered=tuple(newly_recovered),
        )

    def drone_stale_reason(self, drone_id: int, now_mono: float, stale_timeout_s: float) -> str | None:
        """Return human-readable stale/unhealthy reason for one drone_id, or None if healthy."""
        if not isfinite(stale_timeout_s) or stale_timeout_s <= 0.0:
            raise ValueError("stale_timeout_s must be finite and positive")
        rec = self._records.get(drone_id)
        if rec is None:
            return f"unknown drone {drone_id}"
        if rec.status == HEALTH_LOST:
            return f"drone {drone_id} status=LOST ({rec.last_reason})"
        if rec.last_healthy_at is None:
            return f"drone {drone_id} never reported healthy telemetry"
        age = now_mono - rec.last_healthy_at
        if age >= stale_timeout_s:
            return f"drone {drone_id} telemetry stale ({age:.2f}s >= {stale_timeout_s:.2f}s)"
        if not rec.last_msg_alive or not rec.last_msg_comms_healthy:
            return f"drone {drone_id} unhealthy ({rec.last_reason})"
        return None

    def first_stale_drone(self, now_mono: float, stale_timeout_s: float) -> tuple[int, str] | None:
        """Return (drone_id, reason) for the first missing/unhealthy/stale vehicle under stale_timeout_s."""
        for drone_id in sorted(self._records):
            reason = self.drone_stale_reason(drone_id, now_mono, stale_timeout_s)
            if reason is not None:
                return drone_id, reason
        return None
