"""Virtual-only no-fly polygon inflation and visibility-graph detour planner."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import json
import math
from math import acos, cos, hypot, isfinite, pi, sin
from typing import Any, Sequence

from swarmnet_master.formation import MIN_SPACING_M
from swarmnet_master.mission_guard import (
    GeofenceConfig,
    WORLD_GROUND_HALF_EXTENT_M,
    check_geofence,
    check_route_geofence,
)

DEFAULT_NOFLY_MARGIN_M = 1.0
MAX_NOFLY_ZONES = 16
MAX_TOTAL_OBSTACLES = 80
MAX_VERTICES_PER_ZONE = 32
VIRTUAL_NOFLY_NOTE = "Virtual no-fly zones only (no physical Gazebo obstacles)."


@dataclass(frozen=True)
class NoFlyZone:
    """Normalized 2D world-ENU polygon representing a virtual no-fly area."""

    zone_id: str
    vertices_xy: tuple[tuple[float, float], ...]
    label: str = ""

    def __post_init__(self) -> None:
        cleaned = _normalize_polygon_vertices(self.vertices_xy, label=self.label or self.zone_id)
        object.__setattr__(self, "vertices_xy", cleaned)


@dataclass(frozen=True)
class InflatedNoFlyZone:
    """Original polygon plus its outward beveled boundary inflated by formation radius + margin."""

    zone: NoFlyZone
    inflated_xy: tuple[tuple[float, float], ...]
    inflation_m: float

    def aabb(self) -> tuple[float, float, float, float]:
        xs = [p[0] for p in self.inflated_xy]
        ys = [p[1] for p in self.inflated_xy]
        return (min(xs), min(ys), max(xs), max(ys))


@dataclass(frozen=True)
class NoFlyPlanResult:
    """Result of planning a single goal or multi-waypoint route around virtual no-fly zones."""

    ok: bool
    reason: str
    planned_waypoints_xy: tuple[tuple[float, float], ...]
    detoured: bool
    inflated_zones: tuple[InflatedNoFlyZone, ...]
    min_clearance_m: float | None


def formation_bounding_radius_m(slot_offsets_xy: Sequence[tuple[float, float]]) -> float:
    """Return the maximum horizontal offset distance from formation center among all slots."""
    if not slot_offsets_xy:
        return 0.0
    return max(hypot(float(x), float(y)) for x, y in slot_offsets_xy)


def polygon_signed_area(vertices_xy: Sequence[tuple[float, float]]) -> float:
    """Return signed shoelace area (positive for CCW vertex ordering)."""
    n = len(vertices_xy)
    if n < 3:
        return 0.0
    acc = 0.0
    for i in range(n):
        x1, y1 = vertices_xy[i]
        x2, y2 = vertices_xy[(i + 1) % n]
        acc += x1 * y2 - x2 * y1
    return 0.5 * acc


def _normalize_polygon_vertices(
    raw_vertices: Sequence[tuple[float, float]],
    *,
    label: str = "zone",
) -> tuple[tuple[float, float], ...]:
    pts: list[tuple[float, float]] = []
    for raw in raw_vertices:
        if len(raw) != 2:
            raise ValueError(f"no-fly {label}: each vertex must have (x, y)")
        x, y = float(raw[0]), float(raw[1])
        if not (isfinite(x) and isfinite(y)):
            raise ValueError(f"no-fly {label}: non-finite vertex coordinate")
        if not pts or hypot(x - pts[-1][0], y - pts[-1][1]) > 1e-4:
            pts.append((x, y))
    if len(pts) >= 2 and hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) <= 1e-4:
        pts.pop()
    if len(pts) < 3:
        raise ValueError(f"no-fly {label}: polygon must have at least 3 distinct vertices")
    if len(pts) > MAX_VERTICES_PER_ZONE:
        raise ValueError(f"no-fly {label}: polygon exceeds {MAX_VERTICES_PER_ZONE} vertices")
    area = polygon_signed_area(pts)
    if abs(area) < 0.05:
        raise ValueError(f"no-fly {label}: polygon area too small or collinear ({abs(area):.4f} m^2)")
    if area < 0.0:
        pts.reverse()
    return tuple(pts)


def point_in_polygon(pt: tuple[float, float], poly_xy: Sequence[tuple[float, float]]) -> bool:
    """Return True if pt lies strictly inside or on the boundary of poly_xy."""
    px, py = float(pt[0]), float(pt[1])
    n = len(poly_xy)
    for i in range(n):
        ax, ay = poly_xy[i]
        bx, by = poly_xy[(i + 1) % n]
        if point_to_segment_distance_m((px, py), (ax, ay), (bx, by)) <= 1e-7:
            return True
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly_xy[i]
        xj, yj = poly_xy[j]
        intersects = (yi > py) != (yj > py) and (
            px < (xj - xi) * (py - yi) / ((yj - yi) if abs(yj - yi) > 1e-12 else 1e-12) + xi
        )
        if intersects:
            inside = not inside
        j = i
    return inside


def point_to_segment_distance_m(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> float:
    """Minimum Euclidean distance from point p to closed line segment a--b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    proj_x = a[0] + t * dx
    proj_y = a[1] + t * dy
    return hypot(p[0] - proj_x, p[1] - proj_y)


def _orient(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_intersect_proper_or_touch(
    a1: tuple[float, float],
    a2: tuple[float, float],
    b1: tuple[float, float],
    b2: tuple[float, float],
) -> bool:
    """Return True if segments a1--a2 and b1--b2 intersect anywhere."""
    if (
        max(a1[0], a2[0]) < min(b1[0], b2[0]) - 1e-9
        or max(b1[0], b2[0]) < min(a1[0], a2[0]) - 1e-9
        or max(a1[1], a2[1]) < min(b1[1], b2[1]) - 1e-9
        or max(b1[1], b2[1]) < min(a1[1], a2[1]) - 1e-9
    ):
        return False
    o1 = _orient(a1, a2, b1)
    o2 = _orient(a1, a2, b2)
    o3 = _orient(b1, b2, a1)
    o4 = _orient(b1, b2, a2)
    eps = 1e-9
    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True
    if abs(o1) <= eps and point_to_segment_distance_m(b1, a1, a2) <= 1e-7:
        return True
    if abs(o2) <= eps and point_to_segment_distance_m(b2, a1, a2) <= 1e-7:
        return True
    if abs(o3) <= eps and point_to_segment_distance_m(a1, b1, b2) <= 1e-7:
        return True
    if abs(o4) <= eps and point_to_segment_distance_m(a2, b1, b2) <= 1e-7:
        return True
    return False


def segment_to_segment_distance_m(
    a1: tuple[float, float],
    a2: tuple[float, float],
    b1: tuple[float, float],
    b2: tuple[float, float],
) -> float:
    """Minimum Euclidean distance between closed segments a1--a2 and b1--b2."""
    if _segments_intersect_proper_or_touch(a1, a2, b1, b2):
        return 0.0
    return min(
        point_to_segment_distance_m(a1, b1, b2),
        point_to_segment_distance_m(a2, b1, b2),
        point_to_segment_distance_m(b1, a1, a2),
        point_to_segment_distance_m(b2, a1, a2),
    )


def point_to_polygon_signed_distance_m(pt: tuple[float, float], poly_xy: Sequence[tuple[float, float]]) -> float:
    """Return Euclidean distance to polygon boundary (0.0 or negative if inside/on boundary)."""
    n = len(poly_xy)
    min_edge = min(point_to_segment_distance_m(pt, poly_xy[i], poly_xy[(i + 1) % n]) for i in range(n))
    return -min_edge if point_in_polygon(pt, poly_xy) else min_edge


def segment_to_polygon_min_distance_m(
    a: tuple[float, float],
    b: tuple[float, float],
    poly_xy: Sequence[tuple[float, float]],
) -> float:
    """Return minimum clearance from closed segment a--b to polygon poly_xy (0.0 if intersecting/inside)."""
    if point_in_polygon(a, poly_xy) or point_in_polygon(b, poly_xy):
        return 0.0
    n = len(poly_xy)
    best = float("inf")
    for i in range(n):
        d = segment_to_segment_distance_m(a, b, poly_xy[i], poly_xy[(i + 1) % n])
        if d <= 1e-9:
            return 0.0
        if d < best:
            best = d
    return best


def inflate_polygon_beveled(
    vertices_xy: Sequence[tuple[float, float]],
    inflation_m: float,
    *,
    max_sector_rad: float = pi / 4.0,
) -> tuple[tuple[float, float], ...]:
    """Expand a CCW polygon outward by inflation_m with outer-tangent corner bevels."""
    pts = _normalize_polygon_vertices(vertices_xy)
    d = float(inflation_m)
    if not isfinite(d) or d < 0.0:
        raise ValueError(f"inflation_m must be finite and >= 0, got {inflation_m!r}")
    if d <= 1e-9:
        return pts

    n = len(pts)
    dirs: list[tuple[float, float]] = []
    normals: list[tuple[float, float]] = []
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        seg_len = hypot(dx, dy)
        ux, uy = dx / seg_len, dy / seg_len
        dirs.append((ux, uy))
        # For CCW polygon, outward unit normal points to right of edge direction
        normals.append((uy, -ux))

    out: list[tuple[float, float]] = []
    for i in range(n):
        prev_idx = (i - 1) % n
        vx, vy = pts[i]
        u_prev = dirs[prev_idx]
        u_curr = dirs[i]
        n_prev = normals[prev_idx]
        n_curr = normals[i]
        cross = u_prev[0] * u_curr[1] - u_prev[1] * u_curr[0]
        if cross < -1e-6:
            # Concave (reflex) vertex: intersect the two outward-shifted edge lines cleanly
            p_prev = (vx + d * n_prev[0], vy + d * n_prev[1])
            p_curr = (vx + d * n_curr[0], vy + d * n_curr[1])
            det = u_prev[0] * (-u_curr[1]) - u_prev[1] * (-u_curr[0])
            if abs(det) > 1e-6:
                rx, ry = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
                t = (rx * (-u_curr[1]) - ry * (-u_curr[0])) / det
                cand = (p_prev[0] + t * u_prev[0], p_prev[1] + t * u_prev[1])
                if hypot(cand[0] - vx, cand[1] - vy) <= max(4.0 * d, 5.0):
                    out.append(cand)
                    continue
        # Convex or collinear vertex: construct outer-tangent corner bevels so chords stay >= d from vertex
        ang_start = math.atan2(n_prev[1], n_prev[0])
        ang_end = math.atan2(n_curr[1], n_curr[0])
        # Outward normal rotates CCW from n_prev toward n_curr around a convex CCW corner
        sweep = (ang_end - ang_start) % (2.0 * pi)
        if sweep > pi + 1e-4:
            # Collinear/degenerate reflex fallback
            out.append((vx + d * n_curr[0], vy + d * n_curr[1]))
            continue
        steps = max(1, int(math.ceil(max(sweep, 1e-6) / max_sector_rad)))
        phi = sweep / steps
        # Radius tangent to circle of radius d guarantees chord distance >= d from corner vertex
        r_tangent = d / max(cos(0.5 * phi), 0.7)
        for k in range(steps):
            mid_ang = ang_start + (k + 0.5) * phi
            out.append((vx + r_tangent * cos(mid_ang), vy + r_tangent * sin(mid_ang)))

    # Deduplicate any nearly coincident output vertices
    dedup: list[tuple[float, float]] = []
    for p in out:
        if not dedup or hypot(p[0] - dedup[-1][0], p[1] - dedup[-1][1]) > 1e-3:
            dedup.append(p)
    if len(dedup) >= 2 and hypot(dedup[0][0] - dedup[-1][0], dedup[0][1] - dedup[-1][1]) <= 1e-3:
        dedup.pop()
    return tuple(dedup) if len(dedup) >= 3 else pts


def inflate_zones(zones: Sequence[NoFlyZone], inflation_m: float) -> tuple[InflatedNoFlyZone, ...]:
    """Compute outward beveled boundaries for each virtual no-fly polygon."""
    return tuple(
        InflatedNoFlyZone(
            zone=z,
            inflated_xy=inflate_polygon_beveled(z.vertices_xy, inflation_m),
            inflation_m=float(inflation_m),
        )
        for z in zones
    )


def check_nofly_zones_definition(
    zones: Sequence[NoFlyZone],
    *,
    drone_positions_xy: dict[int, tuple[float, float]] | None = None,
    slot_targets_xy: dict[int, tuple[float, float]] | Sequence[tuple[float, float]] = (),
    inflation_m: float = 0.0,
    safety_margin_m: float = DEFAULT_NOFLY_MARGIN_M,
    mission_active: bool = False,
    mission_reason: str = "",
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
    max_zones: int = MAX_NOFLY_ZONES,
) -> tuple[bool, str, tuple[InflatedNoFlyZone, ...]]:
    """Validate runtime virtual no-fly polygons against ground plane bounds, drones, and slots."""
    if mission_active:
        detail = f" ({mission_reason})" if mission_reason else ""
        return False, f"cannot modify no-fly zones during an active mission{detail}", ()
    if len(zones) > max_zones:
        return False, f"too many no-fly zones ({len(zones)} > {max_zones})", ()

    if world_half_extent_m is not None:
        half = float(world_half_extent_m)
        for z in zones:
            name = z.label or z.zone_id
            for idx, (vx, vy) in enumerate(z.vertices_xy):
                if abs(vx) > half or abs(vy) > half:
                    return (
                        False,
                        f"no-fly zone '{name}' vertex {idx + 1} ({vx:.1f}, {vy:.1f})m exceeds Gazebo ground plane (+-{half:.0f}m)",
                        (),
                    )

    inflated = inflate_zones(zones, inflation_m)
    drone_req_m = max(0.0, float(safety_margin_m))

    if drone_positions_xy:
        for did, pos in sorted(drone_positions_xy.items()):
            for iz in inflated:
                name = iz.zone.label or iz.zone.zone_id
                if point_in_polygon(pos, iz.zone.vertices_xy):
                    return False, f"drone {did} is inside virtual no-fly zone '{name}'", ()
                d_m = point_to_polygon_signed_distance_m(pos, iz.zone.vertices_xy)
                if d_m < drone_req_m - 0.05:
                    return (
                        False,
                        f"drone {did} ({d_m:.2f}m) violates safety margin ({drone_req_m:.2f}m) of '{name}'",
                        (),
                    )

    if isinstance(slot_targets_xy, dict):
        slot_items = [(f"drone {did}", xy) for did, xy in sorted(slot_targets_xy.items())]
    else:
        slot_items = [(f"#{idx + 1}", xy) for idx, xy in enumerate(slot_targets_xy)]
    for lbl, sxy in slot_items:
        for iz in inflated:
            name = iz.zone.label or iz.zone.zone_id
            if point_in_polygon(sxy, iz.zone.vertices_xy):
                return False, f"formation slot {lbl} is inside virtual no-fly zone '{name}'", ()
            d_s = point_to_polygon_signed_distance_m(sxy, iz.zone.vertices_xy)
            if d_s < drone_req_m - 0.05:
                return (
                    False,
                    f"formation slot {lbl} ({d_s:.2f}m) violates safety margin ({drone_req_m:.2f}m) of '{name}'",
                    (),
                )

    return True, f"{len(zones)} virtual no-fly zone(s) active", inflated


def _segment_within_geofence(
    a: tuple[float, float],
    b: tuple[float, float],
    geofence: GeofenceConfig | None,
    formation_radius_m: float,
    world_half_extent_m: float | None,
) -> bool:
    if world_half_extent_m is not None:
        half = float(world_half_extent_m)
        if abs(a[0]) > half or abs(a[1]) > half or abs(b[0]) > half or abs(b[1]) > half:
            return False
    if geofence is None:
        return True
    max_r = max(0.0, float(geofence.radius_m) - max(0.0, float(formation_radius_m)))
    return (
        hypot(a[0] - geofence.center_x_m, a[1] - geofence.center_y_m) <= max_r + 1e-6
        and hypot(b[0] - geofence.center_x_m, b[1] - geofence.center_y_m) <= max_r + 1e-6
    )


def _segment_clear_of_zones(
    a: tuple[float, float],
    b: tuple[float, float],
    inflated: Sequence[InflatedNoFlyZone],
    *,
    clearance_tol: float = 0.05,
    aabbs: Sequence[tuple[float, float, float, float]] | None = None,
) -> bool:
    s_min_x = min(a[0], b[0])
    s_max_x = max(a[0], b[0])
    s_min_y = min(a[1], b[1])
    s_max_y = max(a[1], b[1])
    for idx, iz in enumerate(inflated):
        if aabbs is not None:
            bx0, by0, bx1, by1 = aabbs[idx]
            if s_max_x < bx0 - 0.1 or s_min_x > bx1 + 0.1 or s_max_y < by0 - 0.1 or s_min_y > by1 + 0.1:
                continue
        # Strict check: center-to-center line cannot breach original polygon + required inflation
        d_orig = segment_to_polygon_min_distance_m(a, b, iz.zone.vertices_xy)
        if d_orig < max(0.0, iz.inflation_m - clearance_tol):
            return False
        # Also ensure segment doesn't cross interior of the beveled inflated polygon
        mid = (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]))
        if point_in_polygon(mid, iz.inflated_xy):
            # Allow strictly grazing vertices along outer bevel chord boundary
            if point_to_polygon_signed_distance_m(mid, iz.zone.vertices_xy) < max(0.0, iz.inflation_m - clearance_tol):
                return False
    return True


def _point_clearance_error(
    pt: tuple[float, float],
    inflated: Sequence[InflatedNoFlyZone],
    *,
    kind: str,
    allow_buffer_overlap: bool = False,
) -> str | None:
    for iz in inflated:
        name = iz.zone.label or iz.zone.zone_id
        if point_in_polygon(pt, iz.zone.vertices_xy):
            return f"{kind} inside virtual no-fly zone '{name}'"
        if not allow_buffer_overlap and iz.inflation_m > 0.0:
            d = point_to_polygon_signed_distance_m(pt, iz.zone.vertices_xy)
            if d < iz.inflation_m - 1e-3:
                return (
                    f"{kind} inside inflated virtual no-fly buffer of '{name}' "
                    f"(clearance {d:.2f}m < required {iz.inflation_m:.2f}m)"
                )
    return None


def _shortest_path_leg(
    a: tuple[float, float],
    b: tuple[float, float],
    inflated: Sequence[InflatedNoFlyZone],
    geofence: GeofenceConfig | None,
    formation_radius_m: float,
    world_half_extent_m: float | None,
) -> list[tuple[float, float]] | None:
    aabbs = [iz.aabb() for iz in inflated]
    if (
        _segment_within_geofence(a, b, geofence, formation_radius_m, world_half_extent_m)
        and _segment_clear_of_zones(a, b, inflated, aabbs=aabbs)
    ):
        return [a, b]

    # Build graph nodes: a, b, and outer beveled vertices at inflation_m + 0.08m
    nodes: list[tuple[float, float]] = [a, b]
    for iz in inflated:
        outer_poly = inflate_polygon_beveled(iz.zone.vertices_xy, iz.inflation_m + 0.08)
        for nudge in outer_poly:
            if _point_clearance_error(nudge, inflated, kind="vertex", allow_buffer_overlap=False) is not None:
                continue
            if not _segment_within_geofence(nudge, nudge, geofence, formation_radius_m, world_half_extent_m):
                continue
            if all(hypot(nudge[0] - ex[0], nudge[1] - ex[1]) > 0.02 for ex in nodes):
                nodes.append(nudge)

    m = len(nodes)
    adj: list[list[tuple[int, float]]] = [[] for _ in range(m)]
    for i in range(m):
        for j in range(i + 1, m):
            u, v = nodes[i], nodes[j]
            if not _segment_within_geofence(u, v, geofence, formation_radius_m, world_half_extent_m):
                continue
            if _segment_clear_of_zones(u, v, inflated, aabbs=aabbs):
                w = hypot(v[0] - u[0], v[1] - u[1])
                adj[i].append((j, w))
                adj[j].append((i, w))

    dist = [float("inf")] * m
    parent = [-1] * m
    dist[0] = 0.0
    pq: list[tuple[float, int]] = [(0.0, 0)]
    while pq:
        d_cur, u_idx = heapq.heappop(pq)
        if d_cur > dist[u_idx] + 1e-9:
            continue
        if u_idx == 1:
            break
        for v_idx, w in adj[u_idx]:
            nd = d_cur + w
            if nd + 1e-9 < dist[v_idx]:
                dist[v_idx] = nd
                parent[v_idx] = u_idx
                heapq.heappush(pq, (nd, v_idx))

    if parent[1] == -1:
        return None
    rev: list[tuple[float, float]] = []
    cur = 1
    while cur != -1:
        rev.append(nodes[cur])
        cur = parent[cur]
    rev.reverse()
    return rev


def plan_around_nofly_zones(
    start_xy: tuple[float, float],
    waypoints_xy: Sequence[tuple[float, float]],
    zones: Sequence[NoFlyZone],
    *,
    formation_radius_m: float,
    safety_margin_m: float = DEFAULT_NOFLY_MARGIN_M,
    geofence: GeofenceConfig | None = None,
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
    corridor_aware: bool = False,
    min_single_file_m: float = 2.50,
) -> NoFlyPlanResult:
    """Validate goals against virtual no-fly polygons and compute shortest safe detour waypoints."""
    if not waypoints_xy:
        return NoFlyPlanResult(False, "route must contain at least one waypoint", (), False, (), None)
    inflation_m = max(0.0, float(formation_radius_m) + float(safety_margin_m))
    inflated = inflate_zones(zones, inflation_m)

    if not zones:
        return NoFlyPlanResult(
            ok=True,
            reason="no virtual no-fly zones active",
            planned_waypoints_xy=tuple((float(x), float(y)) for x, y in waypoints_xy),
            detoured=False,
            inflated_zones=(),
            min_clearance_m=None,
        )

    start = (float(start_xy[0]), float(start_xy[1]))
    start_err = _point_clearance_error(start, inflated, kind="start position", allow_buffer_overlap=True)
    if start_err is not None:
        return NoFlyPlanResult(False, start_err, (), False, inflated, 0.0)

    wps = [(float(x), float(y)) for x, y in waypoints_xy]
    if corridor_aware:
        corridor_inf_val = max(0.35, 0.5 * float(min_single_file_m) - 0.05)
        check_inf = inflate_zones(zones, min(inflation_m, corridor_inf_val))
        for idx, wp in enumerate(wps):
            label = "goal" if len(wps) == 1 else f"waypoint {idx + 1}"
            err = _point_clearance_error(wp, check_inf, kind=label, allow_buffer_overlap=False)
            if err is not None:
                return NoFlyPlanResult(False, err, (), False, inflated, None)
    else:
        for idx, wp in enumerate(wps):
            label = "goal" if len(wps) == 1 else f"waypoint {idx + 1}"
            err = _point_clearance_error(wp, inflated, kind=label, allow_buffer_overlap=False)
            if err is not None:
                return NoFlyPlanResult(False, err, (), False, inflated, None)

    stitched: list[tuple[float, float]] = [start]
    detoured = False
    for idx, wp in enumerate(wps):
        leg_start = stitched[-1]
        leg = _shortest_path_leg(
            leg_start,
            wp,
            inflated,
            geofence,
            formation_radius_m,
            world_half_extent_m,
        )
        # If corridor_aware is enabled and full-width direct path detoured/blocked, check single-file passage (>= min_single_file_m)
        if corridor_aware and (leg is None or len(leg) > 2):
            corridor_inf_val = max(0.35, 0.5 * float(min_single_file_m) - 0.05)
            corridor_inflated = inflate_zones(zones, corridor_inf_val)
            if _segment_within_geofence(leg_start, wp, geofence, 0.5 * float(min_single_file_m), world_half_extent_m) and _segment_clear_of_zones(leg_start, wp, corridor_inflated):
                # Prefer direct corridor passage ONLY when an actual pair/canyon forces >=2-sided narrow clearance vs isolated single-side detour
                near_sides = [
                    z for z in zones
                    if segment_to_polygon_min_distance_m(leg_start, wp, z.vertices_xy) < inflation_m
                ]
                if len(near_sides) >= 2 or leg is None:
                    leg = [leg_start, wp]
        if leg is None and corridor_aware:
            # Allow approaching a physical sub-threshold narrow gap (0.25m <= half-width) so runtime CorridorController stops & asks; reject solid 0m walls!
            min_seg_obs = min(
                (segment_to_polygon_min_distance_m(leg_start, wp, z.vertices_xy) for z in zones),
                default=0.0,
            )
            if min_seg_obs >= 0.25:
                leg = [leg_start, wp]
        if leg is None:
            return NoFlyPlanResult(
                ok=False,
                reason=(
                    f"no path exists around virtual no-fly zones to "
                    f"{'goal' if len(wps) == 1 else f'waypoint {idx + 1}'} within geofence"
                ),
                planned_waypoints_xy=(),
                detoured=False,
                inflated_zones=inflated,
                min_clearance_m=None,
            )
        if len(leg) > 2:
            detoured = True
        for pt in leg[1:]:
            if hypot(pt[0] - stitched[-1][0], pt[1] - stitched[-1][1]) > 0.05:
                stitched.append(pt)
            elif len(wps) == 1 or pt == wp:
                stitched[-1] = pt

    planned = tuple(stitched[1:]) if len(stitched) > 1 else tuple(wps)
    min_clear = min_path_clearance_m(stitched, zones)
    msg = (
        f"detoured via {len(planned)} waypoint(s) around {len(zones)} virtual no-fly zone(s) "
        f"(min clearance {min_clear:.2f}m)"
        if detoured and min_clear is not None
        else "path clear of virtual no-fly zones"
    )
    return NoFlyPlanResult(
        ok=True,
        reason=msg,
        planned_waypoints_xy=planned,
        detoured=detoured,
        inflated_zones=inflated,
        min_clearance_m=min_clear,
    )


def min_path_clearance_m(
    polyline_xy: Sequence[tuple[float, float]],
    zones: Sequence[NoFlyZone],
) -> float | None:
    """Return minimum Euclidean clearance from a world-ENU polyline to all original no-fly zones."""
    if not zones or len(polyline_xy) < 2:
        return None
    best = float("inf")
    for i in range(len(polyline_xy) - 1):
        a, b = polyline_xy[i], polyline_xy[i + 1]
        for z in zones:
            d = segment_to_polygon_min_distance_m(a, b, z.vertices_xy)
            if d < best:
                best = d
    return best if best < float("inf") else None


def parse_nofly_zones_json(raw_json: str, geo_ref: Any | None = None) -> tuple[NoFlyZone, ...]:
    """Parse JSON list/object into normalized world-ENU NoFlyZone tuples."""
    txt = str(raw_json or "").strip()
    if not txt:
        return ()
    data = json.loads(txt)
    if isinstance(data, dict):
        items = data.get("zones", [])
    elif isinstance(data, list):
        items = data
    else:
        raise ValueError("nofly payload must be a list or {zones: [...]}")
    if not isinstance(items, list):
        raise ValueError("nofly zones field must be a list")

    parsed: list[NoFlyZone] = []
    for idx, item in enumerate(items):
        if not isinstance(item, dict):
            raise ValueError(f"zone {idx + 1} must be an object")
        zid = str(item.get("id") or f"nfz-{idx + 1}").strip() or f"nfz-{idx + 1}"
        label = str(item.get("label") or zid).strip() or zid
        if "waypoints" in item and isinstance(item["waypoints"], list):
            if geo_ref is None:
                raise RuntimeError("PX4 HomePosition not received yet to project lat/lon no-fly vertices")
            verts: list[tuple[float, float]] = []
            for v_idx, wp in enumerate(item["waypoints"]):
                if not isinstance(wp, dict) or "lat" not in wp or "lon" not in wp:
                    raise ValueError(f"zone '{label}' vertex {v_idx + 1} requires lat and lon")
                vlat, vlon = float(wp["lat"]), float(wp["lon"])
                if not (isfinite(vlat) and -90.0 <= vlat <= 90.0 and isfinite(vlon) and -180.0 <= vlon <= 180.0):
                    raise ValueError(f"zone '{label}' vertex {v_idx + 1} lat/lon out of bounds")
                wx, wy, _ = geo_ref.latlon_to_world_enu(vlat, vlon, None)
                verts.append((wx, wy))
        elif "vertices_enu" in item and isinstance(item["vertices_enu"], list):
            verts = [(float(p[0]), float(p[1])) for p in item["vertices_enu"]]
        else:
            raise ValueError(f"zone '{label}' must supply 'waypoints' (lat/lon) or 'vertices_enu'")
        parsed.append(NoFlyZone(zone_id=zid, vertices_xy=tuple(verts), label=label))
    return tuple(parsed)


def check_spacing_change(
    *,
    spacing_m: float,
    slot_offsets_xy: Sequence[tuple[float, float]],
    altitude_m: float,
    center_xy: tuple[float, float],
    geofence: GeofenceConfig,
    planning_zones: Sequence[NoFlyZone] = (),
    safety_margin_m: float = DEFAULT_NOFLY_MARGIN_M,
    active_goal_xy: tuple[float, float] | None = None,
    route_polyline_xy: Sequence[tuple[float, float]] = (),
    min_spacing_m: float = MIN_SPACING_M,
    world_half_extent_m: float | None = WORLD_GROUND_HALF_EXTENT_M,
) -> tuple[bool, str]:
    """Validate candidate formation spacing >= min_spacing_m and check all slots against fence & no-fly zones."""
    if not isfinite(spacing_m) or spacing_m < min_spacing_m:
        return False, f"spacing_m must be >= {min_spacing_m:.1f} m, got {spacing_m!r}"

    ok_f, reason_f = check_geofence(
        center_xy,
        slot_offsets_xy,
        altitude_m,
        geofence,
        world_half_extent_m=world_half_extent_m,
    )
    if not ok_f:
        return False, f"cannot set spacing_m={spacing_m:.2f}m: {reason_f}"

    if active_goal_xy is not None:
        ok_gf, reason_gf = check_geofence(
            active_goal_xy,
            slot_offsets_xy,
            altitude_m,
            geofence,
            world_half_extent_m=world_half_extent_m,
        )
        if not ok_gf:
            return False, f"cannot set spacing_m={spacing_m:.2f}m at goal: {reason_gf}"
        if route_polyline_xy:
            ok_rf, reason_rf = check_route_geofence(
                route_polyline_xy,
                slot_offsets_xy,
                altitude_m,
                geofence,
                world_half_extent_m=world_half_extent_m,
            )
            if not ok_rf:
                return False, f"cannot set spacing_m={spacing_m:.2f}m along route: {reason_rf}"

    if planning_zones:
        r_form = formation_bounding_radius_m(slot_offsets_xy)
        check_centers = [center_xy]
        if active_goal_xy is not None:
            check_centers.append(active_goal_xy)
        for cx, cy in check_centers:
            cand_world = [(cx + dx, cy + dy) for dx, dy in slot_offsets_xy]
            ok_nf, reason_nf, _ = check_nofly_zones_definition(
                planning_zones,
                drone_positions_xy=None,
                slot_targets_xy=cand_world,
                inflation_m=r_form + float(safety_margin_m),
                safety_margin_m=float(safety_margin_m),
                mission_active=False,
                world_half_extent_m=world_half_extent_m,
                max_zones=MAX_TOTAL_OBSTACLES,
            )
            if not ok_nf:
                return False, f"cannot set spacing_m={spacing_m:.2f}m: {reason_nf}"

    return True, f"spacing_m={spacing_m:.2f}m valid"
