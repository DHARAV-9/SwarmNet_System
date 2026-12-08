"""Pure-Python follower behavior controller: hold-last-command vs degraded_safe_loiter."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

BEHAVIOR_HOLD_LAST = "hold_last_command"
BEHAVIOR_DEGRADED_LOITER = "degraded_safe_loiter"

STATE_NORMAL = "NORMAL"
STATE_DEGRADED = "DEGRADED"
STATE_RECOVERING_DESCENT = "RECOVERING_DESCENT"

Pose4 = tuple[float, float, float, float]
Point3 = tuple[float, float, float]


def normalize_behavior_mode(mode: str) -> str:
    """Normalize CLI/ROS behavior string to hold_last_command or degraded_safe_loiter."""
    key = mode.strip().lower().replace("-", "_")
    if key in ("hold_last", "hold_last_command", "hold"):
        return BEHAVIOR_HOLD_LAST
    if key in ("degraded_safe_loiter", "degraded", "safe_loiter"):
        return BEHAVIOR_DEGRADED_LOITER
    raise ValueError(f"Unsupported behavior_mode {mode!r}")


@dataclass(frozen=True)
class BehaviorStep:
    """Active control decision produced for one 20 Hz setpoint tick."""

    state: str
    target: Pose4 | None
    desired_age_s: float | None
    entered_degraded: bool
    exited_degraded: bool


class DegradedLoiterController:
    """Manage hold-last-command vs degraded_safe_loiter waypoint transitions."""

    def __init__(
        self,
        *,
        behavior_mode: str = BEHAVIOR_HOLD_LAST,
        t_degrade_s: float = 1.5,
        safe_altitude_offset_m: float = 1.5,
        restore_hold_s: float = 0.5,
        descent_rate_mps: float = 0.75,
        min_arm_alt_m: float = 1.0,
    ) -> None:
        self.behavior_mode = normalize_behavior_mode(behavior_mode)
        if not isfinite(t_degrade_s) or t_degrade_s <= 0.0:
            raise ValueError("t_degrade_s must be finite and positive")
        if not isfinite(safe_altitude_offset_m) or safe_altitude_offset_m <= 0.0:
            raise ValueError("safe_altitude_offset_m must be finite and positive")
        if not isfinite(restore_hold_s) or restore_hold_s < 0.0:
            raise ValueError("restore_hold_s must be finite and non-negative")
        if not isfinite(descent_rate_mps) or descent_rate_mps <= 0.0:
            raise ValueError("descent_rate_mps must be finite and positive")

        self.t_degrade_s = float(t_degrade_s)
        self.safe_altitude_offset_m = float(safe_altitude_offset_m)
        self.restore_hold_s = float(restore_hold_s)
        self.descent_rate_mps = float(descent_rate_mps)
        self.min_arm_alt_m = float(min_arm_alt_m)

        self.desired: Pose4 | None = None
        self.nominal_z: float | None = None
        self.last_desired_at: float | None = None
        self.airborne: bool = False
        self.master_healthy: bool = True

        self.state: str = STATE_NORMAL
        self.locked_xy: tuple[float, float] | None = None
        self.safe_z: float | None = None
        self.descent_z: float | None = None
        self.restore_streak_start: float | None = None
        self.last_step_at: float | None = None
        self.degraded_entries: int = 0

    def on_desired_received(self, target: Pose4 | None, now_mono_s: float) -> None:
        """Record an accepted DesiredFormation update (only refreshes cadence if drone has a slot)."""
        if target is None or not all(map(isfinite, target)):
            return
        self.desired = target
        self.nominal_z = float(target[2])
        self.last_desired_at = float(now_mono_s)
        if self.state == STATE_DEGRADED and self.restore_streak_start is None:
            self.restore_streak_start = float(now_mono_s)

    def on_health_status(self, *, healthy_ids: set[int] | tuple[int, ...], drone_id: int) -> None:
        """Update MasterNode HealthMonitor view of this drone."""
        self.master_healthy = drone_id in healthy_ids

    def update_airborne(self, measured_pos: Point3 | None) -> None:
        """Mark drone airborne once measured ENU altitude exceeds ground/arm threshold."""
        if measured_pos is not None and all(map(isfinite, measured_pos)) and measured_pos[2] >= self.min_arm_alt_m:
            self.airborne = True

    def desired_age_s(self, now_mono_s: float) -> float | None:
        """Age in seconds since last valid DesiredFormation containing this drone."""
        if self.last_desired_at is None:
            return None
        return max(0.0, float(now_mono_s) - self.last_desired_at)

    def step(self, *, now_mono_s: float, measured_pos: Point3 | None) -> BehaviorStep:
        """Advance state machine and return active world-ENU Pose4 setpoint."""
        self.update_airborne(measured_pos)
        age = self.desired_age_s(now_mono_s)
        if self.desired is None:
            self.last_step_at = now_mono_s
            return BehaviorStep(self.state, None, age, False, False)

        if self.behavior_mode == BEHAVIOR_HOLD_LAST:
            self.state = STATE_NORMAL
            self.last_step_at = now_mono_s
            return BehaviorStep(STATE_NORMAL, self.desired, age, False, False)

        dt = 0.05 if self.last_step_at is None else max(0.0, min(0.5, now_mono_s - self.last_step_at))
        self.last_step_at = now_mono_s
        entered = False
        exited = False

        stale_now = self.airborne and age is not None and age > self.t_degrade_s
        if self.state == STATE_NORMAL:
            if stale_now:
                self._enter_degraded(measured_pos)
                entered = True
        elif self.state == STATE_DEGRADED:
            if stale_now or not self.master_healthy:
                self.restore_streak_start = None
            elif self.restore_streak_start is None:
                self.restore_streak_start = now_mono_s
            if (
                not stale_now
                and self.master_healthy
                and self.restore_streak_start is not None
                and (now_mono_s - self.restore_streak_start) >= self.restore_hold_s
            ):
                self.state = STATE_RECOVERING_DESCENT
                base_z = self.safe_z if self.safe_z is not None else float(self.desired[2])
                self.descent_z = max(float(self.desired[2]), base_z - self.descent_rate_mps * dt)
        elif self.state == STATE_RECOVERING_DESCENT:
            if stale_now:
                self._enter_degraded(measured_pos)
                entered = True
            else:
                target_z = float(self.desired[2])
                current_z = target_z if self.descent_z is None else self.descent_z
                next_z = max(target_z, current_z - self.descent_rate_mps * dt)
                self.descent_z = next_z
                if next_z <= target_z + 0.05:
                    self.state = STATE_NORMAL
                    self.locked_xy = None
                    self.safe_z = None
                    self.descent_z = None
                    exited = True

        target = self._active_pose()
        return BehaviorStep(self.state, target, age, entered, exited)

    def _enter_degraded(self, measured_pos: Point3 | None) -> None:
        assert self.desired is not None
        if measured_pos is not None and all(map(isfinite, measured_pos)):
            self.locked_xy = (float(measured_pos[0]), float(measured_pos[1]))
        else:
            self.locked_xy = (float(self.desired[0]), float(self.desired[1]))
        base_z = self.nominal_z if self.nominal_z is not None else float(self.desired[2])
        self.safe_z = base_z + self.safe_altitude_offset_m
        self.restore_streak_start = None
        self.descent_z = None
        self.state = STATE_DEGRADED
        self.degraded_entries += 1

    def _active_pose(self) -> Pose4:
        assert self.desired is not None
        if self.state == STATE_DEGRADED and self.locked_xy is not None and self.safe_z is not None:
            return (self.locked_xy[0], self.locked_xy[1], self.safe_z, float(self.desired[3]))
        if self.state == STATE_RECOVERING_DESCENT and self.locked_xy is not None and self.descent_z is not None:
            return (self.locked_xy[0], self.locked_xy[1], self.descent_z, float(self.desired[3]))
        return self.desired
