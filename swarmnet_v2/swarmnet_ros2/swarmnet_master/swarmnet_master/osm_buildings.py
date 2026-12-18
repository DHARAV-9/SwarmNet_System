"""OpenStreetMap building footprint loader, per-location cache, and height blocking policy (virtual obstacles)."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from math import hypot, isfinite
import os
from pathlib import Path
import re
from typing import Any, Callable, Sequence
import urllib.error
import urllib.parse
import urllib.request

from swarmnet_master.geo import WorldGeoReference, geodesic_distance_and_bearing
from swarmnet_master.mission_guard import WORLD_GROUND_HALF_EXTENT_M
from swarmnet_master.nofly_planner import (
    InflatedNoFlyZone,
    NoFlyZone,
    inflate_zones,
    point_to_segment_distance_m,
    polygon_signed_area,
)
from swarmnet_master.safety import HitObstacle

OSM_ODBL_ATTRIBUTION = "Building footprints \u00a9 OpenStreetMap contributors (ODbL)"
DEFAULT_OVERPASS_URL = "https://overpass-api.de/api/interpreter"
DEFAULT_BUILDING_RADIUS_M = 180.0
DEFAULT_FIXTURE_HOME = (47.397971, 8.546164)
FLOOR_HEIGHT_M = 3.0
FLY_OVER_CLEARANCE_M = 1.0
MAX_BUILDINGS = 64

_HEIGHT_RE = re.compile(r"^\s*([+-]?\d+(?:\.\d+)?)\s*(m|meters?|ft|feet|')?\s*$", re.IGNORECASE)
_FIXTURE_FILE = Path(__file__).resolve().parent / "fixtures" / "osm_zurich_buildings_fixture.json"


@dataclass(frozen=True)
class BuildingObstacle:
    """Single virtual OSM building footprint in world ENU + WGS84 coordinates."""

    building_id: str
    label: str
    vertices_xy: tuple[tuple[float, float], ...]
    polygon_latlon: tuple[tuple[float, float], ...]
    height_m: float | None
    min_height_m: float | None
    height_source: str  # "height_tag" | "levels_est" | "unknown"
    raw_tags: dict[str, str]

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.building_id,
            "label": self.label,
            "vertices_enu": [[round(x, 3), round(y, 3)] for x, y in self.vertices_xy],
            "polygon_latlon": [[la, lo] for la, lo in self.polygon_latlon],
            "height_m": self.height_m,
            "min_height_m": self.min_height_m,
            "height_source": self.height_source,
            "raw_tags": dict(self.raw_tags),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "BuildingObstacle":
        return cls(
            building_id=str(raw["id"]),
            label=str(raw.get("label") or raw["id"]),
            vertices_xy=tuple((float(p[0]), float(p[1])) for p in raw["vertices_enu"]),
            polygon_latlon=tuple((float(p[0]), float(p[1])) for p in raw["polygon_latlon"]),
            height_m=(None if raw.get("height_m") is None else float(raw["height_m"])),
            min_height_m=(None if raw.get("min_height_m") is None else float(raw["min_height_m"])),
            height_source=str(raw.get("height_source") or "unknown"),
            raw_tags={str(k): str(v) for k, v in (raw.get("raw_tags") or {}).items()},
        )


@dataclass(frozen=True)
class BuildingLoadResult:
    """Result of loading OSM buildings from disk cache, live Overpass, or bundled fixture."""

    origin_latlon: tuple[float, float, float]
    radius_m: float
    source: str  # "cache" | "overpass" | "fixture" | "fixture_unavailable"
    fallback_reason: str
    attribution: str
    buildings: tuple[BuildingObstacle, ...]
    cache_path: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "origin_latlon": [float(self.origin_latlon[0]), float(self.origin_latlon[1]), float(self.origin_latlon[2])],
            "radius_m": float(self.radius_m),
            "source": self.source,
            "fallback_reason": self.fallback_reason,
            "attribution": self.attribution,
            "cache_path": self.cache_path,
            "buildings": [b.to_dict() for b in self.buildings],
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "BuildingLoadResult":
        orig = raw.get("origin_latlon") or [0.0, 0.0, 0.0]
        return cls(
            origin_latlon=(float(orig[0]), float(orig[1]), float(orig[2]) if len(orig) > 2 else 0.0),
            radius_m=float(raw.get("radius_m") or DEFAULT_BUILDING_RADIUS_M),
            source=str(raw.get("source") or "fixture"),
            fallback_reason=str(raw.get("fallback_reason") or ""),
            attribution=str(raw.get("attribution") or OSM_ODBL_ATTRIBUTION),
            cache_path=raw.get("cache_path"),
            buildings=tuple(BuildingObstacle.from_dict(b) for b in (raw.get("buildings") or ())),
        )


def _parse_numeric_height(raw_val: Any) -> float | None:
    if raw_val is None or isinstance(raw_val, bool):
        return None
    m = _HEIGHT_RE.match(str(raw_val))
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "m").lower()
    if unit in ("ft", "feet", "'"):
        val *= 0.3048
    if not isfinite(val) or val <= 0.0 or val > 1000.0:
        return None
    return round(val, 2)


def parse_osm_height_m(tags: dict[str, Any]) -> tuple[float | None, str, float | None]:
    """Extract (height_m, height_source, min_height_m) from OSM building tags."""
    h_tag = _parse_numeric_height(tags.get("height"))
    height_source = "unknown"
    height_m: float | None = None
    if h_tag is not None:
        height_m = h_tag
        height_source = "height_tag"
    else:
        raw_lv = tags.get("building:levels")
        if raw_lv is not None:
            lv = _parse_numeric_height(raw_lv)
            if lv is not None:
                height_m = round(lv * FLOOR_HEIGHT_M, 2)
                height_source = "levels_est"

    min_h = _parse_numeric_height(tags.get("min_height"))
    if min_h is None and tags.get("building:min_level") is not None:
        mlv = _parse_numeric_height(tags.get("building:min_level"))
        if mlv is not None:
            min_h = round(mlv * FLOOR_HEIGHT_M, 2)
    return height_m, height_source, min_h


def _rdp_open(pts: Sequence[tuple[float, float]], eps_m: float) -> list[tuple[float, float]]:
    if len(pts) <= 2:
        return list(pts)
    start, end = pts[0], pts[-1]
    max_d = -1.0
    max_idx = 0
    for idx in range(1, len(pts) - 1):
        d = point_to_segment_distance_m(pts[idx], start, end)
        if d > max_d:
            max_d = d
            max_idx = idx
    if max_d > eps_m:
        left = _rdp_open(pts[: max_idx + 1], eps_m)
        right = _rdp_open(pts[max_idx:], eps_m)
        return left[:-1] + right
    return [start, end]


def simplify_polygon_rdp(
    pts: Sequence[tuple[float, float]],
    *,
    max_vertices: int = 24,
) -> tuple[tuple[float, float], ...]:
    """Simplify a simple closed polygon ring with Ramer-Douglas-Peucker to fit max_vertices."""
    ring = list(pts)
    if len(ring) >= 2 and hypot(ring[0][0] - ring[-1][0], ring[0][1] - ring[-1][1]) < 1e-4:
        ring = ring[:-1]
    if len(ring) <= max_vertices:
        return tuple(ring)
    mid = len(ring) // 2
    for eps in (0.25, 0.5, 1.0, 2.0, 4.0):
        part1 = _rdp_open(ring[: mid + 1], eps)
        part2 = _rdp_open(ring[mid:] + [ring[0]], eps)
        cand = part1[:-1] + part2[:-1]
        if 3 <= len(cand) <= max_vertices:
            return tuple(cand)
    step = max(1, math.ceil(len(ring) / max_vertices))
    return tuple(ring[::step][:max_vertices])


def parse_overpass_elements(
    overpass_json: dict[str, Any],
    geo_ref: WorldGeoReference,
    *,
    max_radius_m: float = WORLD_GROUND_HALF_EXTENT_M - 10.0,
    max_buildings: int = MAX_BUILDINGS,
) -> tuple[BuildingObstacle, ...]:
    """Parse Overpass JSON ways into simplified world-ENU BuildingObstacle footprints."""
    elements = list(overpass_json.get("elements") or ())
    nodes_by_id: dict[int, tuple[float, float]] = {}
    for el in elements:
        if isinstance(el, dict) and el.get("type") == "node" and "lat" in el and "lon" in el:
            nodes_by_id[int(el["id"])] = (float(el["lat"]), float(el["lon"]))

    parsed: list[tuple[float, BuildingObstacle]] = []
    for el in elements:
        if not isinstance(el, dict) or el.get("type") != "way":
            continue
        tags = {str(k): str(v) for k, v in (el.get("tags") or {}).items()}
        if "building" not in tags:
            continue

        raw_ll: list[tuple[float, float]] = []
        if isinstance(el.get("geometry"), list) and el["geometry"]:
            for g in el["geometry"]:
                if isinstance(g, dict) and "lat" in g and "lon" in g:
                    raw_ll.append((float(g["lat"]), float(g["lon"])))
        elif isinstance(el.get("nodes"), list):
            for nid in el["nodes"]:
                pt = nodes_by_id.get(int(nid))
                if pt is not None:
                    raw_ll.append(pt)
        if len(raw_ll) < 3:
            continue

        raw_xy: list[tuple[float, float]] = []
        for la, lo in raw_ll:
            ex, ey, _ = geo_ref.latlon_to_world_enu(la, lo, None)
            raw_xy.append((ex, ey))

        simp_xy = simplify_polygon_rdp(raw_xy, max_vertices=24)
        if len(simp_xy) < 3:
            continue
        if abs(polygon_signed_area(simp_xy)) < 2.0:
            continue
        if any(abs(vx) > max_radius_m or abs(vy) > max_radius_m for vx, vy in simp_xy):
            continue

        if polygon_signed_area(simp_xy) < 0.0:
            simp_xy = tuple(reversed(simp_xy))
        simp_ll = tuple(
            (round(geo_ref.world_enu_to_latlon(vx, vy, 0.0)[0], 7), round(geo_ref.world_enu_to_latlon(vx, vy, 0.0)[1], 7))
            for vx, vy in simp_xy
        )
        cx = sum(p[0] for p in simp_xy) / len(simp_xy)
        cy = sum(p[1] for p in simp_xy) / len(simp_xy)
        wid = int(el.get("id") or len(parsed) + 1)
        label = str(tags.get("name") or f"Building #{wid}").strip() or f"Building #{wid}"
        height_m, height_source, min_height_m = parse_osm_height_m(tags)
        parsed.append((
            hypot(cx, cy),
            BuildingObstacle(
                building_id=f"osm-way-{wid}",
                label=label,
                vertices_xy=simp_xy,
                polygon_latlon=simp_ll,
                height_m=height_m,
                min_height_m=min_height_m,
                height_source=height_source,
                raw_tags=tags,
            ),
        ))

    parsed.sort(key=lambda item: (item[0], item[1].building_id))
    return tuple(item[1] for item in parsed[:max_buildings])


def default_osm_cache_dir() -> Path:
    env_dir = os.environ.get("SWARM_OSM_CACHE_DIR", "").strip()
    if env_dir:
        return Path(env_dir)
    ev = Path("/evidence")
    if ev.is_dir():
        return ev / ".osm_cache"
    return Path.home() / ".cache" / "swarmnet_osm"


def cache_file_for_location(
    cache_dir: Path | str,
    lat0_deg: float,
    lon0_deg: float,
    radius_m: float,
) -> Path:
    return Path(cache_dir) / f"buildings_{lat0_deg:.4f}_{lon0_deg:.4f}_{int(round(radius_m))}.json"


def _default_overpass_fetch(
    lat0_deg: float,
    lon0_deg: float,
    radius_m: float,
    overpass_url: str,
    timeout_s: float,
) -> dict[str, Any]:
    query = (
        f"[out:json][timeout:{max(5, int(round(timeout_s)) - 2)}];"
        f'way["building"](around:{int(round(radius_m))},{lat0_deg:.6f},{lon0_deg:.6f});'
        "out geom qt;"
    )
    body = urllib.parse.urlencode({"data": query}).encode("utf-8")
    req = urllib.request.Request(
        overpass_url,
        data=body,
        headers={"User-Agent": "SwarmNet-v2/1.0 (ROS2 SITL obstacle research)"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("elements"), list):
        raise ValueError("Invalid Overpass response: missing 'elements' list")
    return data


def load_buildings_for_location(
    lat0_deg: float,
    lon0_deg: float,
    alt0_m: float = 0.0,
    *,
    radius_m: float = DEFAULT_BUILDING_RADIUS_M,
    cache_dir: Path | str | None = None,
    overpass_url: str | None = None,
    timeout_s: float = 10.0,
    force_refresh: bool = False,
    fixture_path: Path | str | None = None,
    fetcher: Callable[[float, float, float, str, float], dict[str, Any]] | None = None,
) -> BuildingLoadResult:
    """Load OSM buildings from per-location cache, Overpass API, or bundled cached fixture."""
    geo_ref = WorldGeoReference(lat0_deg, lon0_deg, alt0_m)
    c_dir = Path(cache_dir) if cache_dir is not None else default_osm_cache_dir()
    c_file = cache_file_for_location(c_dir, lat0_deg, lon0_deg, radius_m)

    if not force_refresh and c_file.is_file():
        try:
            raw_cached = json.loads(c_file.read_text(encoding="utf-8"))
            bldgs = parse_overpass_elements(raw_cached, geo_ref)
            return BuildingLoadResult(
                origin_latlon=(lat0_deg, lon0_deg, alt0_m),
                radius_m=radius_m,
                source="cache",
                fallback_reason="",
                attribution=OSM_ODBL_ATTRIBUTION,
                buildings=bldgs,
                cache_path=str(c_file),
            )
        except Exception:
            pass

    url = (overpass_url or os.environ.get("SWARM_OVERPASS_URL") or DEFAULT_OVERPASS_URL).strip()
    fetch_fn = fetcher or _default_overpass_fetch
    err_detail = ""
    try:
        raw_live = fetch_fn(lat0_deg, lon0_deg, radius_m, url, timeout_s)
        c_dir.mkdir(parents=True, exist_ok=True)
        c_file.write_text(json.dumps(raw_live, indent=2), encoding="utf-8")
        bldgs = parse_overpass_elements(raw_live, geo_ref)
        return BuildingLoadResult(
            origin_latlon=(lat0_deg, lon0_deg, alt0_m),
            radius_m=radius_m,
            source="overpass",
            fallback_reason="",
            attribution=OSM_ODBL_ATTRIBUTION,
            buildings=bldgs,
            cache_path=str(c_file),
        )
    except Exception as exc:
        err_detail = f"{type(exc).__name__}: {exc}"

    fpath = Path(fixture_path) if fixture_path is not None else _FIXTURE_FILE
    if fpath.is_file():
        raw_fix = json.loads(fpath.read_text(encoding="utf-8"))
        fhome = raw_fix.get("fixture_home") or {}
        flat = float(fhome.get("lat0_deg", DEFAULT_FIXTURE_HOME[0]))
        flon = float(fhome.get("lon0_deg", DEFAULT_FIXTURE_HOME[1]))
        dist_m, _ = geodesic_distance_and_bearing(lat0_deg, lon0_deg, flat, flon)
        if dist_m <= 2500.0:
            bldgs = parse_overpass_elements(raw_fix, geo_ref)
            return BuildingLoadResult(
                origin_latlon=(lat0_deg, lon0_deg, alt0_m),
                radius_m=radius_m,
                source="fixture",
                fallback_reason=(
                    f"Overpass unavailable ({err_detail}); using bundled cached fixture for active home."
                ),
                attribution=OSM_ODBL_ATTRIBUTION,
                buildings=bldgs,
                cache_path=str(fpath),
            )
        return BuildingLoadResult(
            origin_latlon=(lat0_deg, lon0_deg, alt0_m),
            radius_m=radius_m,
            source="fixture_unavailable",
            fallback_reason=(
                f"Overpass unavailable ({err_detail}) and relocated home is {dist_m / 1000.0:.1f} km "
                f"from bundled fixture with no local cache."
            ),
            attribution=OSM_ODBL_ATTRIBUTION,
            buildings=(),
            cache_path=None,
        )

    return BuildingLoadResult(
        origin_latlon=(lat0_deg, lon0_deg, alt0_m),
        radius_m=radius_m,
        source="fixture_unavailable",
        fallback_reason=f"Overpass unavailable ({err_detail}) and no cached fixture found.",
        attribution=OSM_ODBL_ATTRIBUTION,
        buildings=(),
        cache_path=None,
    )


def serialize_buildings_payload(res: BuildingLoadResult) -> str:
    return json.dumps(res.to_dict())


def deserialize_buildings_payload(raw_json: str) -> BuildingLoadResult:
    txt = str(raw_json or "").strip()
    if not txt:
        return BuildingLoadResult(
            origin_latlon=(0.0, 0.0, 0.0),
            radius_m=DEFAULT_BUILDING_RADIUS_M,
            source="off",
            fallback_reason="",
            attribution=OSM_ODBL_ATTRIBUTION,
            buildings=(),
        )
    data = json.loads(txt)
    if not isinstance(data, dict):
        raise ValueError("osm_buildings_json must be a JSON object")
    return BuildingLoadResult.from_dict(data)


def evaluate_building_policy(
    buildings: Sequence[BuildingObstacle],
    *,
    drone_altitude_m: float,
    allow_fly_over: bool = False,
    inflation_m: float = 2.7,
    geo_ref: WorldGeoReference | None = None,
) -> dict[str, Any]:
    """Classify each building as blocking / over / under for planning, hit detection, and UI rendering."""
    allow_over = bool(allow_fly_over)
    alt = float(drone_altitude_m)
    blocking_zones: list[NoFlyZone] = []
    hit_obstacles: list[HitObstacle] = []
    ui_items: list[dict[str, Any]] = []
    known_h = 0
    unknown_h = 0
    over_cnt = 0
    under_cnt = 0
    blocking_cnt = 0

    for b in buildings:
        if b.height_m is None:
            unknown_h += 1
        else:
            known_h += 1

        if b.height_m is None:
            relation = "blocked"
            blocks = True
            reason = "unknown height blocks"
        elif b.min_height_m is not None and alt <= b.min_height_m - FLY_OVER_CLEARANCE_M:
            relation = "under"
            blocks = False
            reason = f"flying under overhang (alt {alt:.1f}m <= min {b.min_height_m:.1f}m-{FLY_OVER_CLEARANCE_M:.0f}m)"
        elif allow_over and alt >= b.height_m + FLY_OVER_CLEARANCE_M:
            relation = "over"
            blocks = False
            reason = f"flying over (alt {alt:.1f}m >= h {b.height_m:.1f}m+{FLY_OVER_CLEARANCE_M:.0f}m)"
        else:
            relation = "blocked"
            blocks = True
            reason = (
                f"fly-over OFF (h={b.height_m:.1f}m)"
                if not allow_over
                else f"altitude {alt:.1f}m < roof+1m ({b.height_m + FLY_OVER_CLEARANCE_M:.1f}m)"
            )

        inflated_latlon: list[list[float]] = []
        if blocks:
            blocking_cnt += 1
            nz = NoFlyZone(zone_id=b.building_id, vertices_xy=b.vertices_xy, label=b.label)
            blocking_zones.append(nz)
            inf: InflatedNoFlyZone = inflate_zones((nz,), inflation_m)[0]
            inflated_enu = [[round(x, 3), round(y, 3)] for x, y in inf.inflated_xy]
            if geo_ref is not None:
                inflated_latlon = [
                    [round(la, 7), round(lo, 7)]
                    for la, lo, _ in (geo_ref.world_enu_to_latlon(vx, vy, 0.0) for vx, vy in inf.inflated_xy)
                ]
        else:
            if relation == "over":
                over_cnt += 1
            elif relation == "under":
                under_cnt += 1
            inflated_enu = []

        hit_obstacles.append(
            HitObstacle(
                zone_id=b.building_id,
                label=b.label,
                vertices_xy=b.vertices_xy,
                category="building",
                height_m=b.height_m,
                min_height_m=b.min_height_m,
                allow_fly_over=allow_over,
            )
        )
        ui_items.append({
            "id": b.building_id,
            "label": b.label,
            "category": "building",
            "height_m": b.height_m,
            "min_height_m": b.min_height_m,
            "height_source": b.height_source,
            "blocks": blocks,
            "flight_relation": relation,
            "status_reason": reason,
            "vertices_enu": [[round(x, 3), round(y, 3)] for x, y in b.vertices_xy],
            "inflated_enu": inflated_enu,
            "polygon_latlon": [[la, lo] for la, lo in b.polygon_latlon],
            "inflated_latlon": inflated_latlon,
        })

    if not buildings:
        mode_summary = "No OSM buildings loaded"
    elif not allow_over:
        mode_summary = (
            f"Fly-over OFF — {blocking_cnt}/{len(buildings)} buildings block "
            f"({unknown_h} unknown height always block, {under_cnt} fly-under)"
        )
    else:
        mode_summary = (
            f"Fly-over ON (alt {alt:.1f}m) — {over_cnt} over, {under_cnt} under, "
            f"{blocking_cnt} blocked ({unknown_h} unknown height always block)"
        )

    return {
        "total_buildings": len(buildings),
        "known_height_count": known_h,
        "unknown_height_count": unknown_h,
        "active_blocking_count": blocking_cnt,
        "fly_over_count": over_cnt,
        "fly_under_count": under_cnt,
        "allow_fly_over": allow_over,
        "drone_altitude_m": round(alt, 2),
        "flight_mode_summary": mode_summary,
        "blocking_zones": tuple(blocking_zones),
        "hit_obstacles": tuple(hit_obstacles),
        "ui_items": ui_items,
    }
