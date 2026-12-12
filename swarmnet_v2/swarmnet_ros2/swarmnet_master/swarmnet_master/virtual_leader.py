"""Kinematic virtual leader translating formation center toward goals with safety gates."""

from __future__ import annotations

from dataclasses import dataclass
from math import hypot, isfinite, sqrt

STATE_IDLE = "IDLE"
STATE_MOVING = "MOVING"
STATE_PAUSED_ERROR = "PAUSED_ERROR"
STATE_HALTED_ERROR_TIMEOUT = "HALTED_ERROR_TIMEOUT"
STATE_PAUSED_STALE = "PAUSED_STALE"
STATE_CANCELLING = "CANCELLING"
STATE_CANCELLED = "CANCELLED"
STATE_ARRIVED = "ARRIVED"
STATE_REJECTED_GEOFENCE = "REJECTED_GEOFENCE"


@dataclass(frozen=True)
class VirtualLeaderConfig:
    """Limits and thresholds governing virtual-leader straight-line motion."""

    max_speed_mps: float = 1.5
    max_accel_mps2: float = 0.75
    goal_tolerance_m: float = 0.5
    error_slowdown_m: float = 1.0
    error_pause_m: float = 2.5
    pause_timeout_s: float = 10.0
    settle_center_epsilon_m: float = 0.03

    def __post_init__(self) -> None:
        for name, val in (
            ("max_speed_mps", self.max_speed_mps),
            ("max_accel_mps2", self.max_accel_mps2),
            ("goal_tolerance_m", self.goal_tolerance_m),
            ("error_slowdown_m", self.error_slowdown_m),
            ("error_pause_m", self.error_pause_m),
            ("pause_timeout_s", self.pause_timeout_s),
            ("settle_center_epsilon_m", self.settle_center_epsilon_m),
        ):
            if not isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be finite and positive, got {val!r}")
        if self.error_pause_m <= self.error_slowdown_m:
            raise ValueError("error_pause_m must exceed error_slowdown_m")


@dataclass(frozen=True)
class LeaderStep:
    """Snapshot produced at each virtual-leader update tick."""

    center_xy: tuple[float, float]
    goal_xy: tuple[float, float] | None
    state: str
    reason: str
    speed_mps: float
    heading_xy: tuple[float, float]
    dist_remaining_m: float
    speed_scale: float
    error_pause_elapsed_s: float
    changed_state: bool


class VirtualLeader:
    """Smooth straight-line formation centroid tracker with error-aware slowdown and safety halts."""

    def __init__(self, config: VirtualLeaderConfig | None = None, initial_xy: tuple[float, float] = (0.0, 0.0)) -> None:
        self.config = config or VirtualLeaderConfig()
        if not (isfinite(initial_xy[0]) and isfinite(initial_xy[1])):
            raise ValueError(f"initial_xy must be finite, got {initial_xy!r}")
        self.center_x: float = float(initial_xy[0])
        self.center_y: float = float(initial_xy[1])
        self.goal_xy: tuple[float, float] | None = None
        self.state: str = STATE_IDLE
        self.reason: str = "idle at origin"
        self.speed_mps: float = 0.0
        self.heading_xy: tuple[float, float] = (1.0, 0.0)
        self._pause_started_at: float | None = None
        self._mission_started_at: float | None = None

    @property
    def center_xy(self) -> tuple[float, float]:
        return (self.center_x, self.center_y)

    @property
    def active(self) -> bool:
        return self.state in (STATE_MOVING, STATE_PAUSED_ERROR, STATE_CANCELLING)

    def error_speed_scale(self, max_drone_error_m: float | None) -> float:
        """Compute [0, 1] speed multiplier from the worst active drone tracking error."""
        if max_drone_error_m is None or not isfinite(max_drone_error_m):
            return 1.0
        cfg = self.config
        if max_drone_error_m <= cfg.error_slowdown_m:
            return 1.0
        if max_drone_error_m >= cfg.error_pause_m:
            return 0.0
        return (cfg.error_pause_m - max_drone_error_m) / (cfg.error_pause_m - cfg.error_slowdown_m)

    def set_goal(self, goal_x: float, goal_y: float, *, now_mono: float) -> None:
        """Command a new world-ENU 2D destination for the formation centroid."""
        if not (isfinite(goal_x) and isfinite(goal_y)):
            raise ValueError(f"goal must be finite, got ({goal_x!r}, {goal_y!r})")
        gx, gy = float(goal_x), float(goal_y)
        dx = gx - self.center_x
        dy = gy - self.center_y
        dist = hypot(dx, dy)
        self.goal_xy = (gx, gy)
        self._pause_started_at = None
        self._mission_started_at = now_mono
        if dist <= self.config.settle_center_epsilon_m:
            self.center_x, self.center_y = gx, gy
            self.speed_mps = 0.0
            self.state = STATE_ARRIVED
            self.reason = "already at goal"
            return
        self.heading_xy = (dx / dist, dy / dist)
        self.state = STATE_MOVING
        self.reason = f"moving toward ({gx:.2f}, {gy:.2f})"

    def reject_goal(self, reason: str) -> None:
        """Record a rejected goal (e.g. geofence violation) without disturbing hold state."""
        if self.active:
            self.goal_xy = None
            self.speed_mps = 0.0
            self._pause_started_at = None
        self.state = STATE_REJECTED_GEOFENCE
        self.reason = reason

    def cancel(self, reason: str = "mission cancelled") -> None:
        """Stop active travel safely respecting acceleration limits."""
        if not self.active:
            if self.state != STATE_CANCELLED:
                self.state = STATE_CANCELLED
                self.reason = reason
            return
        self.goal_xy = None
        self._pause_started_at = None
        if self.speed_mps <= 1e-6:
            self.speed_mps = 0.0
            self.state = STATE_CANCELLED
            self.reason = reason
        else:
            self.state = STATE_CANCELLING
            self.reason = reason

    def halt_stale(self, reason: str) -> None:
        """Immediately freeze formation center when any vehicle telemetry turns stale/lost."""
        self.goal_xy = None
        self.speed_mps = 0.0
        self._pause_started_at = None
        self.state = STATE_PAUSED_STALE
        self.reason = reason

    def step(
        self,
        *,
        dt_s: float,
        now_mono: float,
        max_drone_error_m: float | None = None,
    ) -> LeaderStep:
        """Advance virtual-leader kinematics by dt_s using trapezoidal limits and error gates."""
        if not isfinite(dt_s) or dt_s < 0.0:
            raise ValueError(f"dt_s must be finite and non-negative, got {dt_s!r}")

        prev_state = self.state
        cfg = self.config
        scale = self.error_speed_scale(max_drone_error_m)
        pause_elapsed = 0.0

        if self.state == STATE_CANCELLING:
            self.speed_mps = max(0.0, self.speed_mps - cfg.max_accel_mps2 * dt_s)
            move = self.speed_mps * dt_s
            self.center_x += self.heading_xy[0] * move
            self.center_y += self.heading_xy[1] * move
            if self.speed_mps <= 1e-6:
                self.speed_mps = 0.0
                self.state = STATE_CANCELLED
            return self._snapshot(scale=1.0, pause_elapsed=0.0, prev_state=prev_state)

        if self.state not in (STATE_MOVING, STATE_PAUSED_ERROR) or self.goal_xy is None:
            return self._snapshot(scale=scale, pause_elapsed=0.0, prev_state=prev_state)

        gx, gy = self.goal_xy
        dx = gx - self.center_x
        dy = gy - self.center_y
        dist = hypot(dx, dy)
        if dist > 1e-9:
            self.heading_xy = (dx / dist, dy / dist)

        # Track error-pause timeout cleanly across ticks even once centroid nears goal
        if scale <= 0.0:
            if self._pause_started_at is None:
                self._pause_started_at = now_mono
            pause_elapsed = max(0.0, now_mono - self._pause_started_at)
            if pause_elapsed > cfg.pause_timeout_s:
                self.goal_xy = None
                self.speed_mps = 0.0
                self.state = STATE_HALTED_ERROR_TIMEOUT
                self.reason = (
                    f"halted after error pause exceeded {cfg.pause_timeout_s:.1f}s "
                    f"(max_error={max_drone_error_m:.2f}m >= {cfg.error_pause_m:.2f}m)"
                )
                return self._snapshot(scale=0.0, pause_elapsed=pause_elapsed, prev_state=prev_state)
            self.state = STATE_PAUSED_ERROR
            self.reason = (
                f"paused on tracking error {max_drone_error_m:.2f}m "
                f"({pause_elapsed:.1f}s / {cfg.pause_timeout_s:.1f}s)"
            )
        else:
            self._pause_started_at = None
            if self.state == STATE_PAUSED_ERROR:
                self.state = STATE_MOVING
                self.reason = f"resumed toward ({gx:.2f}, {gy:.2f})"

        half_step_v = 0.5 * cfg.max_accel_mps2 * dt_s
        v_brake = max(0.0, -half_step_v + sqrt(half_step_v * half_step_v + 2.0 * cfg.max_accel_mps2 * dist))
        v_target = min(cfg.max_speed_mps * scale, v_brake)

        if self.speed_mps <= v_target:
            self.speed_mps = min(v_target, self.speed_mps + cfg.max_accel_mps2 * dt_s)
        else:
            self.speed_mps = max(v_target, self.speed_mps - cfg.max_accel_mps2 * dt_s)

        if dist > 1e-6 and self.speed_mps > 0.0:
            move = min(dist, self.speed_mps * dt_s)
            self.center_x += self.heading_xy[0] * move
            self.center_y += self.heading_xy[1] * move
            dist = hypot(gx - self.center_x, gy - self.center_y)

        if dist <= cfg.settle_center_epsilon_m and self.speed_mps <= 1e-6:
            self.center_x, self.center_y = gx, gy
            self.speed_mps = 0.0
            fleet_settled = max_drone_error_m is None or max_drone_error_m <= cfg.goal_tolerance_m
            if fleet_settled:
                self.goal_xy = None
                self._pause_started_at = None
                self.state = STATE_ARRIVED
                self.reason = f"arrived at ({gx:.2f}, {gy:.2f}) within {cfg.goal_tolerance_m:.2f}m"

        return self._snapshot(scale=scale, pause_elapsed=pause_elapsed, prev_state=prev_state)

    def _snapshot(self, *, scale: float, pause_elapsed: float, prev_state: str) -> LeaderStep:
        dist_rem = hypot(self.goal_xy[0] - self.center_x, self.goal_xy[1] - self.center_y) if self.goal_xy else 0.0
        return LeaderStep(
            center_xy=(self.center_x, self.center_y),
            goal_xy=self.goal_xy,
            state=self.state,
            reason=self.reason,
            speed_mps=self.speed_mps,
            heading_xy=self.heading_xy,
            dist_remaining_m=dist_rem,
            speed_scale=scale,
            error_pause_elapsed_s=pause_elapsed,
            changed_state=(self.state != prev_state),
        )
