"""Corridor width measurement, adaptive formation squeezing (column/spacing) with hysteresis, and stop-and-ask gating."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from math import atan2, cos, hypot, isfinite, sin
from typing import Any, Sequence

from swarmnet_master.formation import preset_slots
from swarmnet_master.nofly_planner import NoFlyZone, point_in_polygon

DEFAULT_MIN_SINGLE_FILE_M = 2.50
DEFAULT_CORRIDOR_LOOKAHEAD_M = 14.0
DEFAULT_CORRIDOR_TAIL_M = 5.0
DEFAULT_CORRIDOR_HYSTERESIS_M = 0.60
DEFAULT_CORRIDOR_RESTORE_HOLD_S = 1.50
DEFAULT_SQUEEZE_MIN_SPACING_M = 1.55
DEFAULT_COLUMN_SPACING_M = 1.70
DEFAULT_SQUEEZE_SPEED_SCALE = 0.45
DEFAULT_APPROACH_STOP_M = 4.50
DEFAULT_LATERAL_MARGIN_M = 1.25


@dataclass(frozen=True)
class CorridorConfig:
    """Parameters governing corridor width checks, squeeze formation selection, and hysteresis."""

    enabled: bool = True
    min_single_file_m: float = DEFAULT_MIN_SINGLE_FILE_M
    lookahead_m: float = DEFAULT_CORRIDOR_LOOKAHEAD_M
    tail_m: float = DEFAULT_CORRIDOR_TAIL_M
    hysteresis_m: float = DEFAULT_CORRIDOR_HYSTERESIS_M
    restore_hold_s: float = DEFAULT_CORRIDOR_RESTORE_HOLD_S
    squeeze_min_spacing_m: float = DEFAULT_SQUEEZE_MIN_SPACING_M
    column_spacing_m: float = DEFAULT_COLUMN_SPACING_M
    squeeze_speed_scale: float = DEFAULT_SQUEEZE_SPEED_SCALE
    approach_stop_m: float = DEFAULT_APPROACH_STOP_M
    lateral_margin_m: float = DEFAULT_LATERAL_MARGIN_M

    def __post_init__(self) -> None:
        if not isfinite(self.min_single_file_m) or self.min_single_file_m <= 0.5:
            raise ValueError(f"min_single_file_m must be > 0.5, got {self.min_single_file_m!r}")
        if not isfinite(self.squeeze_min_spacing_m) or self.squeeze_min_spacing_m < 1.2:
            raise ValueError("squeeze_min_spacing_m must be >= 1.2 m")
        if not isfinite(self.column_spacing_m) or self.column_spacing_m < 1.2:
            raise ValueError("column_spacing_m must be >= 1.2 m")
        if not isfinite(self.squeeze_speed_scale) or not (0.1 <= self.squeeze_speed_scale <= 1.0):
            raise ValueError("squeeze_speed_scale must be in [0.1, 1.0]")


@dataclass(frozen=True)
class CorridorWindowMeasurement:
    """Measured minimum free width across [s_cur - tail, s_cur + lookahead] along a route."""

    min_width_m: float
    ahead_min_width_m: float
    bottleneck_s_m: float | None
    bottleneck_entry_dist_m: float | None
    narrow_blocked_entry_dist_m: float | None
    narrow_blocked_width_m: float | None
    tangent_heading_rad: float
    sample_count: int


def preset_lateral_half_width_m(
    preset: str,
    n_drones: int,
    *,
    spacing_m: float,
    grid_width: int,
    heading_rad: float = 0.0,
) -> float:
    """Compute maximum lateral offset perpendicular to travel heading for a formation preset."""
    if str(preset).strip().lower() == "column":
        return 0.0
    slots = preset_slots(
        preset,
        n_drones,
        spacing_m=spacing_m,
        altitude_m=2.5,
        grid_width=grid_width,
        center_x=0.0,
        center_y=0.0,
        heading_rad=heading_rad,
    )
    nx, ny = -sin(heading_rad), cos(heading_rad)
    return max((abs(s.x * nx + s.y * ny) for s in slots), default=0.0)


def required_corridor_width_m(
    preset: str,
    n_drones: int,
    *,
    spacing_m: float,
    grid_width: int,
    heading_rad: float = 0.0,
    lateral_margin_m: float = DEFAULT_LATERAL_MARGIN_M,
    min_single_file_m: float = DEFAULT_MIN_SINGLE_FILE_M,
) -> float:
    """Total corridor width needed for preset + two-sided lateral margins."""
    if str(preset).strip().lower() == "column":
        return float(min_single_file_m)
    half_w = preset_lateral_half_width_m(
        preset,
        n_drones,
        spacing_m=spacing_m,
        grid_width=grid_width,
        heading_rad=heading_rad,
    )
    return 2.0 * (half_w + float(lateral_margin_m))


def measure_point_clearance(
    pt_xy: tuple[float, float],
    heading_xy: tuple[float, float],
    zones: Sequence[NoFlyZone],
    *,
    slab_half_m: float = 0.65,
) -> tuple[float, float, float]:
    """Return (left_clearance_m, right_clearance_m, total_free_width_m) perpendicular to heading."""
    if not zones:
        return float("inf"), float("inf"), float("inf")
    ux, uy = heading_xy
    umag = hypot(ux, uy)
    tx, ty = (ux / umag, uy / umag) if umag > 1e-9 else (1.0, 0.0)
    nx, ny = -ty, tx
    px, py = float(pt_xy[0]), float(pt_xy[1])

    left_min = float("inf")
    right_min = float("inf")
    for z in zones:
        if point_in_polygon((px, py), z.vertices_xy):
            return 0.0, 0.0, 0.0
        local = [
            ((vx - px) * tx + (vy - py) * ty, (vx - px) * nx + (vy - py) * ny)
            for vx, vy in z.vertices_xy
        ]
        n = len(local)
        for i in range(n):
            a0, l0 = local[i]
            a1, l1 = local[(i + 1) % n]
            if abs(a0) <= slab_half_m:
                if abs(l0) <= 1e-4:
                    return 0.0, 0.0, 0.0
                if l0 > 0.0:
                    left_min = min(left_min, l0)
                else:
                    right_min = min(right_min, -l0)
            da = a1 - a0
            if abs(da) > 1e-9:
                # Exact cross-section along = 0.0 and slab faces +/-slab_half_m
                for a_plane in (0.0, -slab_half_m, slab_half_m):
                    t = (a_plane - a0) / da
                    if 0.0 <= t <= 1.0:
                        l_int = l0 + t * (l1 - l0)
                        if abs(l_int) <= 1e-4:
                            return 0.0, 0.0, 0.0
                        if l_int > 0.0:
                            left_min = min(left_min, l_int)
                        else:
                            right_min = min(right_min, -l_int)
            dl = l1 - l0
            if abs(dl) > 1e-9:
                t0 = (0.0 - l0) / dl
                if 0.0 <= t0 <= 1.0:
                    a_int = a0 + t0 * (a1 - a0)
                    if abs(a_int) <= slab_half_m:
                        return 0.0, 0.0, 0.0

    if math.isfinite(left_min) and math.isfinite(right_min):
        free_w = left_min + right_min
    else:
        free_w = float("inf")
    return left_min, right_min, free_w


def _sample_polyline_at(
    polyline_xy: Sequence[tuple[float, float]],
    cum_s: Sequence[float],
    target_s: float,
) -> tuple[tuple[float, float], tuple[float, float]]:
    if len(polyline_xy) < 2 or cum_s[-1] <= 1e-9:
        return (polyline_xy[0] if polyline_xy else (0.0, 0.0)), (1.0, 0.0)
    s = max(0.0, min(cum_s[-1], float(target_s)))
    for i in range(len(polyline_xy) - 1):
        s0, s1 = cum_s[i], cum_s[i + 1]
        ds = s1 - s0
        if ds <= 1e-9:
            continue
        if s <= s1 + 1e-9 or i == len(polyline_xy) - 2:
            t = max(0.0, min(1.0, (s - s0) / ds))
            ax, ay = polyline_xy[i]
            bx, by = polyline_xy[i + 1]
            return (ax + t * (bx - ax), ay + t * (by - ay)), ((bx - ax) / ds, (by - ay) / ds)
    return polyline_xy[-1], (1.0, 0.0)


def project_s_on_polyline(
    pt_xy: tuple[float, float],
    polyline_xy: Sequence[tuple[float, float]],
) -> tuple[float, float, tuple[float, float]]:
    """Return (arc_s_m, lateral_error_m, tangent_xy) of pt_xy against polyline_xy."""
    if len(polyline_xy) < 2:
        p0 = polyline_xy[0] if polyline_xy else (0.0, 0.0)
        return 0.0, hypot(pt_xy[0] - p0[0], pt_xy[1] - p0[1]), (1.0, 0.0)
    cum = 0.0
    best_dist = float("inf")
    best_s = 0.0
    best_tan = (1.0, 0.0)
    for i in range(len(polyline_xy) - 1):
        ax, ay = polyline_xy[i]
        bx, by = polyline_xy[i + 1]
        dx, dy = bx - ax, by - ay
        seg_len = hypot(dx, dy)
        if seg_len <= 1e-9:
            continue
        tx, ty = dx / seg_len, dy / seg_len
        t = max(0.0, min(1.0, ((pt_xy[0] - ax) * tx + (pt_xy[1] - ay) * ty) / seg_len))
        px, py = ax + t * dx, ay + t * dy
        d = hypot(pt_xy[0] - px, pt_xy[1] - py)
        if d < best_dist:
            best_dist = d
            best_s = cum + t * seg_len
            best_tan = (tx, ty)
        cum += seg_len
    return best_s, best_dist, best_tan


def measure_corridor_window(
    polyline_xy: Sequence[tuple[float, float]],
    s_cur_m: float,
    zones: Sequence[NoFlyZone],
    *,
    wide_threshold_m: float,
    min_single_file_m: float = DEFAULT_MIN_SINGLE_FILE_M,
    tail_m: float = DEFAULT_CORRIDOR_TAIL_M,
    lookahead_m: float = DEFAULT_CORRIDOR_LOOKAHEAD_M,
    step_m: float = 0.5,
) -> CorridorWindowMeasurement:
    """Scan [s_cur - tail_m, s_cur + lookahead_m] along route and locate pinch points."""
    if len(polyline_xy) < 2:
        return CorridorWindowMeasurement(
            min_width_m=float("inf"),
            ahead_min_width_m=float("inf"),
            bottleneck_s_m=None,
            bottleneck_entry_dist_m=None,
            narrow_blocked_entry_dist_m=None,
            narrow_blocked_width_m=None,
            tangent_heading_rad=0.0,
            sample_count=0,
        )
    cum_s = [0.0]
    for i in range(len(polyline_xy) - 1):
        cum_s.append(cum_s[-1] + hypot(polyline_xy[i + 1][0] - polyline_xy[i][0], polyline_xy[i + 1][1] - polyline_xy[i][1]))
    total_len = cum_s[-1]
    _, cur_tan = _sample_polyline_at(polyline_xy, cum_s, s_cur_m)
    cur_heading = atan2(cur_tan[1], cur_tan[0])

    if not zones or total_len <= 1e-9:
        return CorridorWindowMeasurement(
            min_width_m=float("inf"),
            ahead_min_width_m=float("inf"),
            bottleneck_s_m=None,
            bottleneck_entry_dist_m=None,
            narrow_blocked_entry_dist_m=None,
            narrow_blocked_width_m=None,
            tangent_heading_rad=cur_heading,
            sample_count=1,
        )

    s_start = max(0.0, float(s_cur_m) - float(tail_m))
    s_end = min(total_len, float(s_cur_m) + float(lookahead_m))
    samples_s: list[float] = []
    cur = s_start
    while cur < s_end - 1e-6:
        samples_s.append(cur)
        cur += step_m
    samples_s.append(s_end)

    min_w = float("inf")
    ahead_min_w = float("inf")
    bottleneck_s: float | None = None
    first_squeeze_entry_s: float | None = None
    first_blocked_entry_s: float | None = None
    first_blocked_w: float | None = None

    for s in samples_s:
        pt, tan = _sample_polyline_at(polyline_xy, cum_s, s)
        _l, _r, fw = measure_point_clearance(pt, tan, zones)
        if fw < min_w:
            min_w = fw
            bottleneck_s = s
        if s >= float(s_cur_m) - 1e-6:
            if fw < ahead_min_w:
                ahead_min_w = fw
            if fw < wide_threshold_m and first_squeeze_entry_s is None:
                first_squeeze_entry_s = s
            if fw < min_single_file_m and first_blocked_entry_s is None:
                first_blocked_entry_s = s
                first_blocked_w = fw

    entry_dist = (max(0.0, first_squeeze_entry_s - s_cur_m) if first_squeeze_entry_s is not None else None)
    blk_dist = (max(0.0, first_blocked_entry_s - s_cur_m) if first_blocked_entry_s is not None else None)
    return CorridorWindowMeasurement(
        min_width_m=min_w,
        ahead_min_width_m=ahead_min_w,
        bottleneck_s_m=bottleneck_s,
        bottleneck_entry_dist_m=entry_dist,
        narrow_blocked_entry_dist_m=blk_dist,
        narrow_blocked_width_m=first_blocked_w,
        tangent_heading_rad=cur_heading,
        sample_count=len(samples_s),
    )


@dataclass
class CorridorController:
    """Tracks corridor free width, hysteresis formation transitions, and stop-and-ask state."""

    config: CorridorConfig = field(default_factory=CorridorConfig)
    active_mode: str = "normal"  # "normal" | "squeezed_spacing" | "column" | "blocked"
    active_preset: str = "grid"
    active_spacing_m: float = 2.0
    heading_rad: float = 0.0
    speed_scale: float = 1.0
    last_measured_width_m: float | None = None
    last_ahead_entry_dist_m: float | None = None
    prompt_pending: bool = False
    prompt_reason: str = ""
    override_allow_narrow: bool = False
    _clear_since_mono: float | None = None
    _squeeze_lat_sq_sum: float = 0.0
    _squeeze_lat_count: int = 0
    _squeeze_max_lat_err_m: float | None = None
    _squeeze_min_sep_m: float | None = None
    _transition_count: int = 0
    _squeeze_events: list[dict[str, Any]] = field(default_factory=list)

    def reset_for_new_mission(self, user_preset: str, user_spacing_m: float) -> None:
        self.active_mode = "normal"
        self.active_preset = user_preset
        self.active_spacing_m = float(user_spacing_m)
        self.speed_scale = 1.0
        self.last_measured_width_m = None
        self.last_ahead_entry_dist_m = None
        self.prompt_pending = False
        self.prompt_reason = ""
        self.override_allow_narrow = False
        self._clear_since_mono = None
        self._squeeze_lat_sq_sum = 0.0
        self._squeeze_lat_count = 0
        self._squeeze_max_lat_err_m = None
        self._squeeze_min_sep_m = None
        self._transition_count = 0
        self._squeeze_events.clear()

    def evaluate(
        self,
        *,
        user_preset: str,
        user_spacing_m: float,
        n_drones: int,
        grid_width: int,
        center_xy: tuple[float, float],
        polyline_xy: Sequence[tuple[float, float]],
        zones: Sequence[NoFlyZone],
        positions_xy: dict[int, tuple[float, float]],
        now_mono: float,
        mission_active: bool,
    ) -> tuple[str, float, float, float, str | None]:
        """Update formation & speed limit along route; return (preset, spacing_m, heading_rad, speed_scale, pause_reason)."""
        cfg = self.config
        if not cfg.enabled or not mission_active or len(polyline_xy) < 2 or not zones:
            if self.active_mode != "normal" and not mission_active:
                self.active_mode = "normal"
                self.active_preset = user_preset
                self.active_spacing_m = float(user_spacing_m)
                self.speed_scale = 1.0
                self._clear_since_mono = None
            return user_preset, float(user_spacing_m), self.heading_rad, 1.0, None

        s_cur, _lat_c, cur_tan = project_s_on_polyline(center_xy, polyline_xy)
        heading = atan2(cur_tan[1], cur_tan[0])
        self.heading_rad = heading

        wide_req = required_corridor_width_m(
            user_preset,
            n_drones,
            spacing_m=user_spacing_m,
            grid_width=grid_width,
            heading_rad=heading,
            lateral_margin_m=cfg.lateral_margin_m,
            min_single_file_m=cfg.min_single_file_m,
        )
        win = measure_corridor_window(
            polyline_xy,
            s_cur,
            zones,
            wide_threshold_m=wide_req,
            min_single_file_m=cfg.min_single_file_m,
            tail_m=cfg.tail_m,
            lookahead_m=cfg.lookahead_m,
        )
        eff_w = win.min_width_m
        self.last_measured_width_m = round(eff_w, 3) if isfinite(eff_w) else None
        self.last_ahead_entry_dist_m = round(win.bottleneck_entry_dist_m, 3) if win.bottleneck_entry_dist_m is not None else None

        # 1. Hard stop-and-ask gate when passage is narrower than min_single_file_m (unless overridden)
        if (
            not self.override_allow_narrow
            and win.narrow_blocked_entry_dist_m is not None
            and win.narrow_blocked_width_m is not None
            and win.narrow_blocked_entry_dist_m <= cfg.approach_stop_m
        ):
            self.active_mode = "blocked"
            self.active_preset = "column"
            self.active_spacing_m = cfg.column_spacing_m
            self.speed_scale = 0.0
            self.prompt_pending = True
            self.prompt_reason = (
                f"Corridor width {win.narrow_blocked_width_m:.2f}m < min single-file "
                f"{cfg.min_single_file_m:.2f}m ({win.narrow_blocked_entry_dist_m:.2f}m ahead) — stopped to ask"
            )
            return self.active_preset, self.active_spacing_m, heading, 0.0, self.prompt_reason

        # 2. Measure whether user preset (with exit hysteresis if currently squeezed) fits
        need_to_restore = wide_req + (cfg.hysteresis_m if self.active_mode != "normal" else 0.0)
        if eff_w >= need_to_restore:
            if self.active_mode == "normal":
                self._clear_since_mono = None
                self.active_preset = user_preset
                self.active_spacing_m = float(user_spacing_m)
                self.speed_scale = 1.0
                return self.active_preset, self.active_spacing_m, heading, 1.0, None
            if self._clear_since_mono is None:
                self._clear_since_mono = now_mono
            if (now_mono - self._clear_since_mono) >= cfg.restore_hold_s:
                self._record_transition(self.active_mode, "normal", eff_w, now_mono)
                self.active_mode = "normal"
                self.active_preset = user_preset
                self.active_spacing_m = float(user_spacing_m)
                self.speed_scale = 1.0
                self._clear_since_mono = None
                return self.active_preset, self.active_spacing_m, heading, 1.0, None
            # Holding squeezed shape smoothly until hysteresis dwell finishes
            self._record_squeeze_sample(positions_xy, polyline_xy)
            return self.active_preset, self.active_spacing_m, heading, cfg.squeeze_speed_scale, None

        # 3. Constricted corridor ahead or around fleet tail: reset clear timer & squeeze
        self._clear_since_mono = None
        self.prompt_pending = False
        self.prompt_reason = ""

        # Check if squeezed spacing of user preset fits cleanly (without dropping below 1.2m min sep)
        sq_req = required_corridor_width_m(
            user_preset,
            n_drones,
            spacing_m=cfg.squeeze_min_spacing_m,
            grid_width=grid_width,
            heading_rad=heading,
            lateral_margin_m=cfg.lateral_margin_m,
            min_single_file_m=cfg.min_single_file_m,
        )
        if user_preset != "column" and user_spacing_m > cfg.squeeze_min_spacing_m and eff_w >= sq_req:
            next_mode = "squeezed_spacing"
            next_preset = user_preset
            next_spacing = cfg.squeeze_min_spacing_m
        else:
            next_mode = "column"
            next_preset = "column"
            next_spacing = cfg.column_spacing_m

        if self.active_mode != next_mode:
            self._record_transition(self.active_mode, next_mode, eff_w, now_mono)
        self.active_mode = next_mode
        self.active_preset = next_preset
        self.active_spacing_m = next_spacing
        self.speed_scale = cfg.squeeze_speed_scale

        # If approaching gap mouth in column mode and drones haven't settled close to centerline yet, pause advance briefly
        self._record_squeeze_sample(positions_xy, polyline_xy)
        if (
            next_mode == "column"
            and win.bottleneck_entry_dist_m is not None
            and win.bottleneck_entry_dist_m <= 5.0
            and positions_xy
        ):
            max_lat = max(
                project_s_on_polyline(pxy, polyline_xy)[1]
                for pxy in positions_xy.values()
            )
            if max_lat > 0.55:
                self.speed_scale = 0.0

        return self.active_preset, self.active_spacing_m, heading, self.speed_scale, None

    def _record_transition(self, old_mode: str, new_mode: str, width_m: float, wall_mono: float) -> None:
        self._transition_count += 1
        self._squeeze_events.append({
            "seq": self._transition_count,
            "from": old_mode,
            "to": new_mode,
            "width_m": round(width_m, 3) if isfinite(width_m) else None,
            "mono_s": round(wall_mono, 3),
        })
        if len(self._squeeze_events) > 25:
            del self._squeeze_events[: len(self._squeeze_events) - 25]

    def _record_squeeze_sample(
        self,
        positions_xy: dict[int, tuple[float, float]],
        polyline_xy: Sequence[tuple[float, float]],
    ) -> None:
        if not positions_xy or len(polyline_xy) < 2:
            return
        for pxy in positions_xy.values():
            _s, lat_d, _tan = project_s_on_polyline(pxy, polyline_xy)
            self._squeeze_lat_sq_sum += lat_d * lat_d
            self._squeeze_lat_count += 1
            if self._squeeze_max_lat_err_m is None or lat_d > self._squeeze_max_lat_err_m:
                self._squeeze_max_lat_err_m = lat_d
        pts = list(positions_xy.values())
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                sep = hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                if self._squeeze_min_sep_m is None or sep < self._squeeze_min_sep_m:
                    self._squeeze_min_sep_m = sep

    def to_payload(self) -> dict[str, Any]:
        rms_lat = (
            math.sqrt(self._squeeze_lat_sq_sum / self._squeeze_lat_count)
            if self._squeeze_lat_count > 0
            else None
        )
        return {
            "enabled": bool(self.config.enabled),
            "min_single_file_m": self.config.min_single_file_m,
            "squeeze_speed_scale": self.config.squeeze_speed_scale,
            "active_mode": self.active_mode,
            "active_preset": self.active_preset,
            "active_spacing_m": round(self.active_spacing_m, 3),
            "heading_rad": round(self.heading_rad, 4),
            "speed_scale": round(self.speed_scale, 3),
            "free_width_m": self.last_measured_width_m,
            "ahead_entry_dist_m": self.last_ahead_entry_dist_m,
            "prompt_pending": bool(self.prompt_pending),
            "prompt_reason": self.prompt_reason,
            "transition_count": self._transition_count,
            "squeeze_metrics": {
                "sample_count": self._squeeze_lat_count,
                "lateral_rms_m": round(rms_lat, 4) if rms_lat is not None else None,
                "lateral_max_m": round(self._squeeze_max_lat_err_m, 4) if self._squeeze_max_lat_err_m is not None else None,
                "min_separation_m": round(self._squeeze_min_sep_m, 4) if self._squeeze_min_sep_m is not None else None,
            },
            "recent_transitions": list(self._squeeze_events[-10:]),
        }
