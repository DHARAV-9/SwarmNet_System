"""Kinematic virtual leader translating formation center along straight goals or corner-limited routes."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import acos, atan2, cos, hypot, isfinite, pi, sin, sqrt, tan

STATE_IDLE = "IDLE"
STATE_MOVING = "MOVING"
STATE_PAUSED_ERROR = "PAUSED_ERROR"
STATE_HALTED_ERROR_TIMEOUT = "HALTED_ERROR_TIMEOUT"
STATE_PAUSED_STALE = "PAUSED_STALE"
STATE_PAUSED_CORRIDOR = "PAUSED_CORRIDOR"
STATE_CANCELLING = "CANCELLING"
STATE_CANCELLED = "CANCELLED"
STATE_ARRIVED = "ARRIVED"
STATE_REJECTED_GEOFENCE = "REJECTED_GEOFENCE"


@dataclass(frozen=True)
class VirtualLeaderConfig:
    """Limits and thresholds governing virtual-leader straight and multi-waypoint motion."""

    max_speed_mps: float = 1.5
    max_accel_mps2: float = 0.75
    goal_tolerance_m: float = 0.5
    error_slowdown_m: float = 1.0
    error_pause_m: float = 2.5
    pause_timeout_s: float = 10.0
    settle_center_epsilon_m: float = 0.03
    max_lateral_accel_mps2: float = 0.5
    corner_fillet_m: float = 3.0

    def __post_init__(self) -> None:
        for name, val in (
            ("max_speed_mps", self.max_speed_mps),
            ("max_accel_mps2", self.max_accel_mps2),
            ("goal_tolerance_m", self.goal_tolerance_m),
            ("error_slowdown_m", self.error_slowdown_m),
            ("error_pause_m", self.error_pause_m),
            ("pause_timeout_s", self.pause_timeout_s),
            ("settle_center_epsilon_m", self.settle_center_epsilon_m),
            ("max_lateral_accel_mps2", self.max_lateral_accel_mps2),
            ("corner_fillet_m", self.corner_fillet_m),
        ):
            if not isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be finite and positive, got {val!r}")
        if self.error_pause_m <= self.error_slowdown_m:
            raise ValueError("error_pause_m must exceed error_slowdown_m")


@dataclass(frozen=True)
class CornerCap:
    """Turn radius and centripetal speed limit (v <= sqrt(a_lat * R)) at one interior vertex."""

    vertex_index: int
    vertex_xy: tuple[float, float]
    turn_rad: float
    fillet_trim_m: float
    radius_m: float
    speed_limit_mps: float
    entry_s: float
    exit_s: float
    intrinsic_speed_limit_mps: float = float("inf")


@dataclass(frozen=True)
class _LineSeg:
    p0: tuple[float, float]
    p1: tuple[float, float]
    s0: float
    s1: float
    length: float
    dir_xy: tuple[float, float]
    speed_limit_mps: float
    waypoint_index: int
    intrinsic_speed_limit_mps: float = float("inf")


@dataclass(frozen=True)
class _ArcSeg:
    cx: float
    cy: float
    radius_m: float
    start_angle: float
    sweep_rad: float
    s0: float
    s1: float
    length: float
    speed_limit_mps: float
    waypoint_index: int
    intrinsic_speed_limit_mps: float = float("inf")


_RouteSeg = _LineSeg | _ArcSeg


@dataclass(frozen=True)
class RoutePlan:
    """Arc-length parameterized route with circular corner fillets and speed profile."""

    start_xy: tuple[float, float]
    waypoints_xy: tuple[tuple[float, float], ...]
    segments: tuple[_RouteSeg, ...]
    corners: tuple[CornerCap, ...]
    total_length_m: float
    eta_s: float
    preview_xy: tuple[tuple[float, float], ...]
    min_corner_speed_mps: float
    min_corner_radius_m: float | None
    eta_is_approximate: bool = False

    def _seg_at(self, s_m: float) -> _RouteSeg | None:
        if not self.segments or self.total_length_m <= 1e-9:
            return None
        s = max(0.0, min(self.total_length_m, float(s_m)))
        for cand in self.segments:
            if s <= cand.s1 + 1e-9:
                return cand
        return self.segments[-1]

    def sample(self, s_m: float) -> tuple[tuple[float, float], tuple[float, float], float, int]:
        """Evaluate (pos_xy, tangent_xy, active_speed_limit_mps, waypoint_index) at arc position s_m."""
        seg = self._seg_at(s_m)
        if seg is None:
            end_xy = self.waypoints_xy[-1] if self.waypoints_xy else self.start_xy
            return end_xy, (1.0, 0.0), 0.0, len(self.waypoints_xy)
        s = max(0.0, min(self.total_length_m, float(s_m)))
        ds = max(0.0, min(seg.length, s - seg.s0))
        if isinstance(seg, _LineSeg):
            t = ds / max(seg.length, 1e-9)
            pos = (
                seg.p0[0] + (seg.p1[0] - seg.p0[0]) * t,
                seg.p0[1] + (seg.p1[1] - seg.p0[1]) * t,
            )
            return pos, seg.dir_xy, seg.speed_limit_mps, seg.waypoint_index
        ang = seg.start_angle + (ds / max(seg.radius_m, 1e-9)) * (1.0 if seg.sweep_rad >= 0.0 else -1.0)
        pos = (seg.cx + seg.radius_m * cos(ang), seg.cy + seg.radius_m * sin(ang))
        sign = 1.0 if seg.sweep_rad >= 0.0 else -1.0
        tx, ty = -sign * sin(ang), sign * cos(ang)
        tn = hypot(tx, ty)
        tangent = (tx / tn, ty / tn) if tn > 1e-9 else (1.0, 0.0)
        return pos, tangent, seg.speed_limit_mps, seg.waypoint_index

    def intrinsic_limit_at(self, s_m: float) -> float:
        """Return pure geometric (centripetal/cusp) speed cap at s_m independent of cruise speed."""
        seg = self._seg_at(s_m)
        return float(seg.intrinsic_speed_limit_mps) if seg is not None else 0.0

    def allowed_speed_at(
        self,
        s_m: float,
        cfg: VirtualLeaderConfig,
        dt_s: float,
        *,
        max_cruise_mps: float | None = None,
    ) -> float:
        """Return longitudinal + corner + lookahead-braking speed bound at arc distance s_m."""
        if self.total_length_m <= 1e-9 or not self.segments:
            return 0.0
        cruise_lim = cfg.max_speed_mps if max_cruise_mps is None else max(0.0, min(cfg.max_speed_mps, float(max_cruise_mps)))
        if cruise_lim <= 0.0:
            return 0.0
        s = max(0.0, min(self.total_length_m, float(s_m)))
        best = min(cruise_lim, self.intrinsic_limit_at(s))

        def _brake_limit(dist_m: float, end_speed: float) -> float:
            d = max(0.0, dist_m)
            half_step = 0.5 * cfg.max_accel_mps2 * dt_s
            return max(
                0.0,
                -half_step + sqrt(half_step * half_step + end_speed * end_speed + 2.0 * cfg.max_accel_mps2 * d),
            )

        for seg in self.segments:
            if seg.s0 >= s:
                best = min(best, _brake_limit(seg.s0 - s, min(cruise_lim, seg.intrinsic_speed_limit_mps)))
        for corner in self.corners:
            if corner.entry_s >= s:
                best = min(best, _brake_limit(corner.entry_s - s, min(cruise_lim, corner.intrinsic_speed_limit_mps)))
        best = min(best, _brake_limit(self.total_length_m - s, 0.0))
        return max(0.0, best)


def build_route_plan(
    start_xy: tuple[float, float],
    waypoints_xy: Sequence[tuple[float, float]],
    cfg: VirtualLeaderConfig,
) -> RoutePlan:
    """Build a G1 polyline + circular-fillet route with corner speed limits v <= sqrt(a_lat * R)."""
    if not (isfinite(start_xy[0]) and isfinite(start_xy[1])):
        raise ValueError(f"start_xy must be finite, got {start_xy!r}")
    if not waypoints_xy:
        raise ValueError("Route must contain at least one waypoint")

    dedup: list[tuple[float, float]] = []
    prev = (float(start_xy[0]), float(start_xy[1]))
    for idx, raw in enumerate(waypoints_xy):
        wx, wy = float(raw[0]), float(raw[1])
        if not (isfinite(wx) and isfinite(wy)):
            raise ValueError(f"Waypoint {idx} must be finite, got {raw!r}")
        if hypot(wx - prev[0], wy - prev[1]) > 0.05 or idx == len(waypoints_xy) - 1:
            dedup.append((wx, wy))
            prev = (wx, wy)

    vertices = [(float(start_xy[0]), float(start_xy[1])), *dedup]
    m = len(dedup)
    if m == 0 or (m == 1 and hypot(vertices[1][0] - vertices[0][0], vertices[1][1] - vertices[0][1]) <= 1e-6):
        end_xy = dedup[-1] if dedup else (float(start_xy[0]), float(start_xy[1]))
        return RoutePlan(
            start_xy=vertices[0],
            waypoints_xy=tuple(dedup),
            segments=(),
            corners=(),
            total_length_m=0.0,
            eta_s=0.0,
            preview_xy=(vertices[0], end_xy) if dedup else (vertices[0],),
            min_corner_speed_mps=cfg.max_speed_mps,
            min_corner_radius_m=None,
        )

    leg_lengths = [hypot(vertices[i + 1][0] - vertices[i][0], vertices[i + 1][1] - vertices[i][1]) for i in range(m)]
    leg_dirs = [
        (
            (vertices[i + 1][0] - vertices[i][0]) / leg_lengths[i],
            (vertices[i + 1][1] - vertices[i][1]) / leg_lengths[i],
        )
        if leg_lengths[i] > 1e-9
        else (1.0, 0.0)
        for i in range(m)
    ]

    # Compute trim distance and corner radius at each interior vertex 1..m-1
    trims = [0.0] * (m + 1)
    corner_specs: dict[int, tuple[float, float, float, float]] = {}  # idx -> (turn_rad, radius_m, speed_lim, cross_z)
    for i in range(1, m):
        l_prev, l_next = leg_lengths[i - 1], leg_lengths[i]
        if l_prev <= 1e-6 or l_next <= 1e-6:
            continue
        u = leg_dirs[i - 1]
        v = leg_dirs[i]
        dot = max(-1.0, min(1.0, u[0] * v[0] + u[1] * v[1]))
        turn_rad = acos(dot)
        cross_z = u[0] * v[1] - u[1] * v[0]
        if turn_rad < 1e-3:
            continue
        if turn_rad > pi - 0.15:
            # Near-180-degree reversal: halt cleanly at vertex rather than cutting a degenerate arc
            corner_specs[i] = (turn_rad, 0.0, 0.0, cross_z)
            continue
        trim_d = min(cfg.corner_fillet_m, 0.45 * l_prev, 0.45 * l_next)
        radius_m = trim_d / max(tan(turn_rad * 0.5), 1e-9)
        intrinsic_lim = sqrt(cfg.max_lateral_accel_mps2 * radius_m)
        speed_lim = min(cfg.max_speed_mps, intrinsic_lim)
        trims[i] = trim_d
        corner_specs[i] = (turn_rad, radius_m, speed_lim, intrinsic_lim, cross_z)

    segments: list[_RouteSeg] = []
    corners: list[CornerCap] = []
    preview_pts: list[tuple[float, float]] = [vertices[0]]
    s_acc = 0.0

    for i in range(m):
        u = leg_dirs[i]
        p_start = (vertices[i][0] + trims[i] * u[0], vertices[i][1] + trims[i] * u[1])
        p_end = (vertices[i + 1][0] - trims[i + 1] * u[0], vertices[i + 1][1] - trims[i + 1] * u[1])
        seg_len = hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])
        if seg_len > 1e-6:
            segments.append(
                _LineSeg(
                    p0=p_start,
                    p1=p_end,
                    s0=s_acc,
                    s1=s_acc + seg_len,
                    length=seg_len,
                    dir_xy=u,
                    speed_limit_mps=cfg.max_speed_mps,
                    waypoint_index=i + 1,
                    intrinsic_speed_limit_mps=float("inf"),
                )
            )
            s_acc += seg_len
            if hypot(p_end[0] - preview_pts[-1][0], p_end[1] - preview_pts[-1][1]) > 1e-6:
                preview_pts.append(p_end)

        c_idx = i + 1
        if c_idx in corner_specs:
            if len(corner_specs[c_idx]) == 4:
                turn_rad, radius_m, speed_lim, cross_z = corner_specs[c_idx]
                intrinsic_lim = 0.0
            else:
                turn_rad, radius_m, speed_lim, intrinsic_lim, cross_z = corner_specs[c_idx]
            if trims[c_idx] <= 1e-6 or radius_m <= 1e-6:
                corners.append(
                    CornerCap(
                        vertex_index=c_idx,
                        vertex_xy=vertices[c_idx],
                        turn_rad=turn_rad,
                        fillet_trim_m=0.0,
                        radius_m=0.0,
                        speed_limit_mps=0.0,
                        entry_s=s_acc,
                        exit_s=s_acc,
                        intrinsic_speed_limit_mps=0.0,
                    )
                )
                continue
            v = leg_dirs[c_idx]
            sign = 1.0 if cross_z >= 0.0 else -1.0
            nx, ny = -u[1] * sign, u[0] * sign
            a_pt = p_end
            cx = a_pt[0] + radius_m * nx
            cy = a_pt[1] + radius_m * ny
            start_angle = atan2(a_pt[1] - cy, a_pt[0] - cx)
            sweep_rad = turn_rad * sign
            arc_len = radius_m * turn_rad
            arc_seg = _ArcSeg(
                cx=cx,
                cy=cy,
                radius_m=radius_m,
                start_angle=start_angle,
                sweep_rad=sweep_rad,
                s0=s_acc,
                s1=s_acc + arc_len,
                length=arc_len,
                speed_limit_mps=speed_lim,
                waypoint_index=c_idx + 1,
                intrinsic_speed_limit_mps=intrinsic_lim,
            )
            segments.append(arc_seg)
            corners.append(
                CornerCap(
                    vertex_index=c_idx,
                    vertex_xy=vertices[c_idx],
                    turn_rad=turn_rad,
                    fillet_trim_m=trims[c_idx],
                    radius_m=radius_m,
                    speed_limit_mps=speed_lim,
                    entry_s=s_acc,
                    exit_s=s_acc + arc_len,
                    intrinsic_speed_limit_mps=intrinsic_lim,
                )
            )
            steps = max(2, int(round(turn_rad / (pi / 18.0))))
            for step_i in range(1, steps + 1):
                ang = start_angle + sweep_rad * (step_i / steps)
                preview_pts.append((cx + radius_m * cos(ang), cy + radius_m * sin(ang)))
            s_acc += arc_len

    temp_plan = RoutePlan(
        start_xy=vertices[0],
        waypoints_xy=tuple(dedup),
        segments=tuple(segments),
        corners=tuple(corners),
        total_length_m=s_acc,
        eta_s=0.0,
        preview_xy=tuple(preview_pts),
        min_corner_speed_mps=min((c.speed_limit_mps for c in corners), default=cfg.max_speed_mps),
        min_corner_radius_m=min((c.radius_m for c in corners), default=None),
    )
    eta_s, eta_approx = estimate_route_eta(temp_plan, cfg)
    return RoutePlan(
        start_xy=temp_plan.start_xy,
        waypoints_xy=temp_plan.waypoints_xy,
        segments=temp_plan.segments,
        corners=temp_plan.corners,
        total_length_m=temp_plan.total_length_m,
        eta_s=eta_s,
        preview_xy=temp_plan.preview_xy,
        min_corner_speed_mps=temp_plan.min_corner_speed_mps,
        min_corner_radius_m=temp_plan.min_corner_radius_m,
        eta_is_approximate=eta_approx,
    )


def estimate_route_eta(
    plan: RoutePlan,
    cfg: VirtualLeaderConfig,
    *,
    dt_s: float = 0.05,
    max_iterations: int = 50_000,
    max_exact_length_m: float = 2000.0,
) -> tuple[float, bool]:
    """Integrate speed bounds up to caps; fall back to distance / max_speed (approximate) beyond them."""
    if plan.total_length_m <= 1e-6 or not plan.segments:
        return 0.0, False
    cruise_v = max(float(cfg.max_speed_mps), 0.1)
    if plan.total_length_m > max_exact_length_m:
        return plan.total_length_m / cruise_v, True

    s = 0.0
    v = 0.0
    t = 0.0
    iters = 0
    max_t = max(120.0, (plan.total_length_m / max(cfg.max_speed_mps * 0.25, 0.2)) + 60.0)
    while iters < max_iterations and t < max_t and (plan.total_length_m - s) > cfg.settle_center_epsilon_m:
        iters += 1
        v_target = plan.allowed_speed_at(s, cfg, dt_s)
        if v <= v_target:
            v = min(v_target, v + cfg.max_accel_mps2 * dt_s)
        else:
            v = max(v_target, v - cfg.max_accel_mps2 * dt_s)
        if v <= 1e-5 and v_target <= 1e-5:
            # Creeping right at zero-speed reversal or terminal epsilon: nudge past cusp cleanly
            s += min(0.05, plan.total_length_m - s)
            v = min(cfg.max_speed_mps, cfg.max_accel_mps2 * dt_s)
        else:
            s = min(plan.total_length_m, s + v * dt_s)
        t += dt_s
    if (plan.total_length_m - s) > cfg.settle_center_epsilon_m:
        rem = max(0.0, plan.total_length_m - s)
        return t + (rem / cruise_v), True
    return t, False


def estimate_route_eta_s(
    plan: RoutePlan,
    cfg: VirtualLeaderConfig,
    *,
    dt_s: float = 0.05,
    max_iterations: int = 50_000,
    max_exact_length_m: float = 2000.0,
) -> float:
    """Return estimated route ETA in seconds (capped against large-distance loops)."""
    eta_s, _ = estimate_route_eta(
        plan,
        cfg,
        dt_s=dt_s,
        max_iterations=max_iterations,
        max_exact_length_m=max_exact_length_m,
    )
    return eta_s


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
    route_waypoints_xy: tuple[tuple[float, float], ...] = ()
    route_path_xy: tuple[tuple[float, float], ...] = ()
    route_waypoint_index: int = 0
    route_eta_remaining_s: float = 0.0
    route_corner_speed_limit_mps: float | None = None


class VirtualLeader:
    """Smooth formation centroid tracker supporting single goals and corner-limited waypoint routes."""

    def __init__(self, config: VirtualLeaderConfig | None = None, initial_xy: tuple[float, float] = (0.0, 0.0)) -> None:
        self.config = config or VirtualLeaderConfig()
        self.target_speed_mps: float = float(self.config.max_speed_mps)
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
        self._route_plan: RoutePlan | None = None
        self._route_s: float = 0.0
        self._route_stopped_corners: set[int] = set()
        self._mission_wall_elapsed_s: float = 0.0
        self._cached_eta: tuple[float, float] | None = None

    def set_target_speed(self, speed_mps: float, *, hard_cap_mps: float | None = None) -> float:
        """Set dynamic commanded cruise speed in [0.0, hard_cap] without interrupting active motion."""
        cap = self.config.max_speed_mps if hard_cap_mps is None else float(hard_cap_mps)
        if not isfinite(cap) or cap <= 0.0:
            raise ValueError(f"hard_cap_mps must be finite and positive, got {cap!r}")
        spd = float(speed_mps)
        if not isfinite(spd) or spd < 0.0 or spd > cap + 1e-9:
            raise ValueError(f"target_speed_mps must be in [0.0, {cap:.2f}], got {speed_mps!r}")
        if abs(cap - self.config.max_speed_mps) > 1e-9:
            self.config = replace(self.config, max_speed_mps=cap)
            self._cached_eta = None
        if abs(spd - self.target_speed_mps) > 1e-9:
            self.target_speed_mps = min(cap, max(0.0, spd))
            self._cached_eta = None
        return self.target_speed_mps

    @property
    def center_xy(self) -> tuple[float, float]:
        return (self.center_x, self.center_y)

    @property
    def active(self) -> bool:
        return self.state in (STATE_MOVING, STATE_PAUSED_ERROR, STATE_PAUSED_CORRIDOR, STATE_CANCELLING)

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
        self._route_plan = None
        self._route_s = 0.0
        self._route_stopped_corners.clear()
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

    def set_route(self, waypoints_xy: Sequence[tuple[float, float]], *, now_mono: float) -> RoutePlan:
        """Command a multi-waypoint polyline route with circular corner fillets and corner speed limits."""
        plan = build_route_plan((self.center_x, self.center_y), waypoints_xy, self.config)
        self._route_plan = plan
        self._route_s = 0.0
        self._route_stopped_corners.clear()
        self._cached_eta = None
        self.goal_xy = plan.waypoints_xy[-1]
        self._pause_started_at = None
        self._mission_started_at = now_mono
        if plan.total_length_m <= self.config.settle_center_epsilon_m:
            self.center_x, self.center_y = self.goal_xy
            self.speed_mps = 0.0
            self.state = STATE_ARRIVED
            self.reason = "already at route goal"
            return plan
        _, heading, _, _ = plan.sample(0.0)
        self.heading_xy = heading
        self.state = STATE_MOVING
        self.reason = (
            f"following {len(plan.waypoints_xy)}-point route "
            f"({plan.total_length_m:.1f}m, ETA {plan.eta_s:.1f}s)"
        )
        return plan

    def reject_goal(self, reason: str) -> None:
        """Record a rejected goal/route (e.g. geofence violation) without disturbing hold state."""
        if self.active:
            self.goal_xy = None
            self.speed_mps = 0.0
            self._pause_started_at = None
            self._route_plan = None
        self.state = STATE_REJECTED_GEOFENCE
        self.reason = reason

    def cancel(self, reason: str = "mission cancelled") -> None:
        """Stop active travel safely respecting acceleration limits."""
        if not self.active:
            if self.state != STATE_CANCELLED:
                self.state = STATE_CANCELLED
                self.reason = reason
            self._route_plan = None
            return
        self.goal_xy = None
        self._route_plan = None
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
        self._route_plan = None
        self.speed_mps = 0.0
        self._pause_started_at = None
        self.state = STATE_PAUSED_STALE
        self.reason = reason

    def prepare_chain(self, reason: str = "holding for next waypoint") -> None:
        """Hold arrived center position and clear completed route geometry before adding waypoints."""
        if self.active:
            raise RuntimeError(f"cannot prepare waypoint chain while virtual leader is {self.state}")
        self.goal_xy = None
        self._route_plan = None
        self._route_s = 0.0
        self._route_stopped_corners.clear()
        self.speed_mps = 0.0
        self._pause_started_at = None
        self.state = STATE_ARRIVED
        self.reason = reason

    def finish(self, reason: str = "mission finished; holding position") -> None:
        """Complete an arrived/stopped mission cleanly into IDLE while holding current position."""
        if self.active:
            raise RuntimeError(f"cannot finish mission while virtual leader is {self.state}")
        self.goal_xy = None
        self._route_plan = None
        self._route_s = 0.0
        self._route_stopped_corners.clear()
        self.speed_mps = 0.0
        self._pause_started_at = None
        self.state = STATE_IDLE
        self.reason = reason

    def step(
        self,
        *,
        dt_s: float,
        now_mono: float,
        max_drone_error_m: float | None = None,
        external_speed_scale: float = 1.0,
        corridor_pause_reason: str | None = None,
    ) -> LeaderStep:
        """Advance virtual-leader kinematics by dt_s using trapezoidal limits, corner limits, and corridor gates."""
        if not isfinite(dt_s) or dt_s < 0.0:
            raise ValueError(f"dt_s must be finite and non-negative, got {dt_s!r}")

        prev_state = self.state
        cfg = self.config
        ext_scale = max(0.0, min(1.0, float(external_speed_scale)))
        scale = min(self.error_speed_scale(max_drone_error_m), ext_scale)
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

        if corridor_pause_reason and self.state in (STATE_MOVING, STATE_PAUSED_ERROR, STATE_PAUSED_CORRIDOR):
            self.speed_mps = max(0.0, self.speed_mps - cfg.max_accel_mps2 * dt_s)
            if self.speed_mps <= 1e-6:
                self.speed_mps = 0.0
            self._pause_started_at = None
            self.state = STATE_PAUSED_CORRIDOR
            self.reason = str(corridor_pause_reason)
            return self._snapshot(scale=0.0, pause_elapsed=0.0, prev_state=prev_state)

        if self.state == STATE_PAUSED_CORRIDOR and self.goal_xy is not None:
            self.state = STATE_MOVING
            self.reason = f"corridor cleared; resuming toward ({self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f})"

        if self.state not in (STATE_MOVING, STATE_PAUSED_ERROR) or self.goal_xy is None:
            return self._snapshot(scale=scale, pause_elapsed=0.0, prev_state=prev_state)

        # Track error-pause timeout cleanly across ticks (corridor holds do not trigger error timeout)
        if self.error_speed_scale(max_drone_error_m) <= 0.0:
            if self._pause_started_at is None:
                self._pause_started_at = now_mono
            pause_elapsed = max(0.0, now_mono - self._pause_started_at)
            if pause_elapsed > cfg.pause_timeout_s:
                self.goal_xy = None
                self._route_plan = None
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
                self.reason = f"resumed toward ({self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f})"

        if self._route_plan is not None:
            return self._step_route(dt_s=dt_s, scale=scale, pause_elapsed=pause_elapsed, prev_state=prev_state, max_drone_error_m=max_drone_error_m)

        gx, gy = self.goal_xy
        dx = gx - self.center_x
        dy = gy - self.center_y
        dist = hypot(dx, dy)
        if dist > 1e-9:
            self.heading_xy = (dx / dist, dy / dist)

        half_step_v = 0.5 * cfg.max_accel_mps2 * dt_s
        v_brake = max(0.0, -half_step_v + sqrt(half_step_v * half_step_v + 2.0 * cfg.max_accel_mps2 * dist))
        v_target = min(self.target_speed_mps * scale, v_brake)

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

    def _step_route(
        self,
        *,
        dt_s: float,
        scale: float,
        pause_elapsed: float,
        prev_state: str,
        max_drone_error_m: float | None,
    ) -> LeaderStep:
        assert self._route_plan is not None and self.goal_xy is not None
        plan = self._route_plan
        cfg = self.config
        dist_rem = max(0.0, plan.total_length_m - self._route_s)
        v_route_lim = plan.allowed_speed_at(
            self._route_s, cfg, max(dt_s, 1e-3), max_cruise_mps=self.target_speed_mps
        )
        v_target = min(v_route_lim, self.target_speed_mps * scale)

        if self.speed_mps <= v_target:
            self.speed_mps = min(v_target, self.speed_mps + cfg.max_accel_mps2 * dt_s)
        else:
            self.speed_mps = max(v_target, self.speed_mps - cfg.max_accel_mps2 * dt_s)

        if dist_rem > 1e-6 and self.speed_mps > 0.0:
            step_s = min(dist_rem, self.speed_mps * dt_s)
            self._route_s += step_s
        elif scale > 0.0 and self.target_speed_mps > 0.0:
            # Advance cleanly past exact-zero cusp reversal stops once speed reaches 0
            for c in plan.corners:
                if (
                    c.vertex_index not in self._route_stopped_corners
                    and c.speed_limit_mps <= 1e-6
                    and abs(self._route_s - c.entry_s) <= 0.05
                    and self.speed_mps <= 1e-4
                ):
                    self._route_stopped_corners.add(c.vertex_index)
                    self._route_s = min(plan.total_length_m, c.exit_s + 0.02)
                    break

        pos_xy, heading_xy, _seg_lim, wp_idx = plan.sample(self._route_s)
        eff_seg_lim = min(self.target_speed_mps, plan.intrinsic_limit_at(self._route_s))
        self.center_x, self.center_y = pos_xy
        self.heading_xy = heading_xy
        dist_rem = max(0.0, plan.total_length_m - self._route_s)

        if dist_rem <= cfg.settle_center_epsilon_m and self.speed_mps <= 1e-6:
            gx, gy = self.goal_xy
            self.center_x, self.center_y = gx, gy
            self.speed_mps = 0.0
            fleet_settled = max_drone_error_m is None or max_drone_error_m <= cfg.goal_tolerance_m
            if fleet_settled:
                self.goal_xy = None
                self._pause_started_at = None
                self.state = STATE_ARRIVED
                self.reason = f"arrived at route end ({gx:.2f}, {gy:.2f}) within {cfg.goal_tolerance_m:.2f}m"

        return self._snapshot(
            scale=scale,
            pause_elapsed=pause_elapsed,
            prev_state=prev_state,
            seg_speed_limit=eff_seg_lim,
            wp_index=wp_idx,
        )

    def _snapshot(
        self,
        *,
        scale: float,
        pause_elapsed: float,
        prev_state: str,
        seg_speed_limit: float | None = None,
        wp_index: int = 0,
    ) -> LeaderStep:
        if self._route_plan is not None:
            plan = self._route_plan
            dist_rem = max(0.0, plan.total_length_m - self._route_s)
            if self.target_speed_mps <= 0.0 or not self.active or plan.total_length_m <= 1e-6:
                eta_rem = 0.0
            else:
                if self._cached_eta is None or abs(self._cached_eta[0] - self.target_speed_mps) > 1e-6:
                    eta_full, _ = estimate_route_eta(plan, replace(self.config, max_speed_mps=self.target_speed_mps))
                    self._cached_eta = (self.target_speed_mps, eta_full)
                eta_rem = self._cached_eta[1] * (dist_rem / max(plan.total_length_m, 1e-6))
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
                route_waypoints_xy=plan.waypoints_xy,
                route_path_xy=plan.preview_xy,
                route_waypoint_index=wp_index,
                route_eta_remaining_s=eta_rem,
                route_corner_speed_limit_mps=seg_speed_limit,
            )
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
