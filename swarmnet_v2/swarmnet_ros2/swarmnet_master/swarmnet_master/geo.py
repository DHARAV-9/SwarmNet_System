"""Documented coordinate conversions linking WGS-84 lat/lon, Gazebo world ENU, local ENU, and PX4 NED.

Frame conventions used across SwarmNet v2:
1. Geodetic (WGS-84): (lat_deg, lon_deg, alt_m) [degrees N, degrees E, meters AMSL].
2. Gazebo world ENU: (east_m, north_m, up_m) centered at Gazebo world origin (0, 0, 0).
   The geodetic anchor (lat0_deg, lon0_deg, alt0_m) is derived from PX4 HomePosition
   and that vehicle's calibrated local_origin_world_enu offset.
3. Vehicle k local ENU: (east_k, north_k, up_k) in MAVROS /drone_k/mavros/bridge/local_position/pose.
   world_enu = local_enu + origin_world_enu[k]
   local_enu = world_enu - origin_world_enu[k]
4. Vehicle k PX4 NED: (north_k, east_k, down_k) inside PX4 FMU.
   px4_ned = (local_north, local_east, -local_up)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, sqrt

Vector3 = tuple[float, float, float]
GeoPoint = tuple[float, float, float]

# WGS-84 reference ellipsoid constants
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_B = WGS84_A * (1.0 - WGS84_F)
WGS84_E2 = 2.0 * WGS84_F - WGS84_F * WGS84_F
WGS84_EP2 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B)


def _validate_vec3(vec: Vector3, name: str) -> Vector3:
    if len(vec) != 3 or not all(map(isfinite, vec)):
        raise ValueError(f"{name} must contain three finite floats, got {vec!r}")
    return float(vec[0]), float(vec[1]), float(vec[2])


def _validate_geo(lat_deg: float, lon_deg: float, alt_m: float) -> GeoPoint:
    lat = float(lat_deg)
    lon = float(lon_deg)
    alt = float(alt_m)
    if not (isfinite(lat) and -90.0 <= lat <= 90.0):
        raise ValueError(f"latitude out of range [-90, 90]: {lat_deg!r}")
    if not (isfinite(lon) and -180.0 <= lon <= 180.0):
        raise ValueError(f"longitude out of range [-180, 180]: {lon_deg!r}")
    if not isfinite(alt):
        raise ValueError(f"altitude must be finite, got {alt_m!r}")
    return lat, lon, alt


def local_enu_to_px4_ned(vector: Vector3) -> Vector3:
    """Convert vehicle-local ENU (east, north, up) to PX4 NED (north, east, down)."""
    east, north, up = _validate_vec3(vector, "local_enu")
    return north, east, -up


def px4_ned_to_local_enu(vector: Vector3) -> Vector3:
    """Convert PX4 NED (north, east, down) to vehicle-local ENU (east, north, up)."""
    north, east, down = _validate_vec3(vector, "px4_ned")
    return east, north, -down


def world_to_local_enu(world_enu: Vector3, origin_world_enu: Vector3) -> Vector3:
    """Convert Gazebo world ENU to vehicle k local ENU given origin_world_enu."""
    ew, nw, uw = _validate_vec3(world_enu, "world_enu")
    oe, on, ou = _validate_vec3(origin_world_enu, "origin_world_enu")
    return ew - oe, nw - on, uw - ou


def local_to_world_enu(local_enu: Vector3, origin_world_enu: Vector3) -> Vector3:
    """Convert vehicle k local ENU to Gazebo world ENU given origin_world_enu."""
    el, nl, ul = _validate_vec3(local_enu, "local_enu")
    oe, on, ou = _validate_vec3(origin_world_enu, "origin_world_enu")
    return el + oe, nl + on, ul + ou


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> Vector3:
    """Convert WGS-84 (lat, lon, alt) to Earth-Centered Earth-Fixed (X, Y, Z) meters."""
    lat_v, lon_v, alt_v = _validate_geo(lat_deg, lon_deg, alt_m)
    phi = radians(lat_v)
    lam = radians(lon_v)
    sin_p = sin(phi)
    cos_p = cos(phi)
    n_rad = WGS84_A / sqrt(1.0 - WGS84_E2 * sin_p * sin_p)
    x = (n_rad + alt_v) * cos_p * cos(lam)
    y = (n_rad + alt_v) * cos_p * sin(lam)
    z = (n_rad * (1.0 - WGS84_E2) + alt_v) * sin_p
    return x, y, z


def ecef_to_geodetic(x: float, y: float, z: float) -> GeoPoint:
    """Convert ECEF (X, Y, Z) meters to WGS-84 (lat_deg, lon_deg, alt_m) using Bowring's formula."""
    xv, yv, zv = _validate_vec3((x, y, z), "ecef")
    p = hypot(xv, yv)
    if p < 1e-12:
        lat = 90.0 if zv >= 0.0 else -90.0
        alt = abs(zv) - WGS84_B
        return lat, 0.0, alt
    theta = atan2(zv * WGS84_A, p * WGS84_B)
    sin_t = sin(theta)
    cos_t = cos(theta)
    phi = atan2(
        zv + WGS84_EP2 * WGS84_B * (sin_t ** 3),
        p - WGS84_E2 * WGS84_A * (cos_t ** 3),
    )
    lam = atan2(yv, xv)
    sin_p = sin(phi)
    n_rad = WGS84_A / sqrt(1.0 - WGS84_E2 * sin_p * sin_p)
    alt = p / cos(phi) - n_rad if abs(cos(phi)) > 1e-12 else abs(zv) - WGS84_B
    return degrees(phi), degrees(lam), alt


def haversine_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """Return great-circle horizontal distance in meters between two lat/lon points."""
    p1 = geodetic_to_ecef(lat1_deg, lon1_deg, 0.0)
    p2 = geodetic_to_ecef(lat2_deg, lon2_deg, 0.0)
    chord = math.dist(p1, p2)
    r_mean = 6371000.0
    ratio = min(1.0, chord / (2.0 * r_mean))
    return 2.0 * r_mean * math.asin(ratio)


def _vincenty_wgs84_inverse(
    lat1_deg: float,
    lon1_deg: float,
    lat2_deg: float,
    lon2_deg: float,
) -> tuple[float, float]:
    """Pure-Python WGS-84 Vincenty inverse solver returning (distance_m, initial_bearing_deg)."""
    phi1 = radians(lat1_deg)
    phi2 = radians(lat2_deg)
    lon_diff = radians(lon2_deg - lon1_deg)
    if abs(lat1_deg - lat2_deg) <= 1e-12 and abs(lon1_deg - lon2_deg) <= 1e-12:
        return 0.0, 0.0

    u1 = math.atan((1.0 - WGS84_F) * math.tan(phi1))
    u2 = math.atan((1.0 - WGS84_F) * math.tan(phi2))
    sin_u1, cos_u1 = sin(u1), cos(u1)
    sin_u2, cos_u2 = sin(u2), cos(u2)

    lam = lon_diff
    sin_sigma = 0.0
    cos_sigma = 0.0
    sigma = 0.0
    sin_alpha = 0.0
    cos2_alpha = 0.0
    cos2_sigma_m = 0.0
    for _ in range(150):
        sin_lam = sin(lam)
        cos_lam = cos(lam)
        t1 = cos_u2 * sin_lam
        t2 = cos_u1 * sin_u2 - sin_u1 * cos_u2 * cos_lam
        sin_sigma = hypot(t1, t2)
        if sin_sigma == 0.0:
            return 0.0, 0.0
        cos_sigma = sin_u1 * sin_u2 + cos_u1 * cos_u2 * cos_lam
        sigma = atan2(sin_sigma, cos_sigma)
        sin_alpha = (cos_u1 * cos_u2 * sin_lam) / sin_sigma
        cos2_alpha = 1.0 - sin_alpha * sin_alpha
        cos2_sigma_m = (cos_sigma - 2.0 * sin_u1 * sin_u2 / cos2_alpha) if cos2_alpha != 0.0 else 0.0
        c_val = (WGS84_F / 16.0) * cos2_alpha * (4.0 + WGS84_F * (4.0 - 3.0 * cos2_alpha))
        lam_prev = lam
        lam = lon_diff + (1.0 - c_val) * WGS84_F * sin_alpha * (
            sigma + c_val * sin_sigma * (cos2_sigma_m + c_val * cos_sigma * (-1.0 + 2.0 * cos2_sigma_m * cos2_sigma_m))
        )
        if abs(lam - lam_prev) <= 1e-12:
            break
    else:
        # Near-antipodal fallback using spherical great-circle formulas
        dist_m = haversine_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
        y = sin(lon_diff) * cos(phi2)
        x = cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(lon_diff)
        return dist_m, (degrees(atan2(y, x)) + 360.0) % 360.0

    u_sq = cos2_alpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B)
    a_coef = 1.0 + (u_sq / 16384.0) * (4096.0 + u_sq * (-768.0 + u_sq * (320.0 - 175.0 * u_sq)))
    b_coef = (u_sq / 1024.0) * (256.0 + u_sq * (-128.0 + u_sq * (74.0 - 47.0 * u_sq)))
    d_sigma = b_coef * sin_sigma * (
        cos2_sigma_m
        + (b_coef / 4.0)
        * (
            cos_sigma * (-1.0 + 2.0 * cos2_sigma_m * cos2_sigma_m)
            - (b_coef / 6.0)
            * cos2_sigma_m
            * (-3.0 + 4.0 * sin_sigma * sin_sigma)
            * (-3.0 + 4.0 * cos2_sigma_m * cos2_sigma_m)
        )
    )
    dist_m = WGS84_B * a_coef * (sigma - d_sigma)
    fwd_az = atan2(cos_u2 * sin(lam), cos_u1 * sin_u2 - sin_u1 * cos_u2 * cos(lam))
    bearing_deg = (degrees(fwd_az) + 360.0) % 360.0
    return float(dist_m), float(bearing_deg)


def geodesic_distance_and_bearing(
    lat1_deg: float,
    lon1_deg: float,
    lat2_deg: float,
    lon2_deg: float,
) -> tuple[float, float]:
    """Return WGS-84 geodesic (distance_m, initial_bearing_deg), falling back to Vincenty if geographiclib is absent."""
    lat1, lon1, _ = _validate_geo(lat1_deg, lon1_deg, 0.0)
    lat2, lon2, _ = _validate_geo(lat2_deg, lon2_deg, 0.0)
    try:
        from geographiclib.geodesic import Geodesic  # type: ignore[import-not-found]
    except ImportError:
        return _vincenty_wgs84_inverse(lat1, lon1, lat2, lon2)

    res = Geodesic.WGS84.Inverse(lat1, lon1, lat2, lon2)
    dist_m = float(res["s12"])
    azi1 = res.get("azi1")
    bearing_deg = (float(azi1) % 360.0) if azi1 is not None and isfinite(float(azi1)) else 0.0
    return dist_m, bearing_deg


def format_geodesic_readout(
    lat1_deg: float,
    lon1_deg: float,
    lat2_deg: float,
    lon2_deg: float,
) -> str:
    """Format human-readable WGS-84 great-circle distance and true bearing from home."""
    dist_m, brg_deg = geodesic_distance_and_bearing(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
    dist_txt = f"{dist_m / 1000.0:.2f} km" if dist_m >= 1000.0 else f"{dist_m:.1f} m"
    return f"{dist_txt} @ {brg_deg:05.1f} deg True"


@dataclass(frozen=True)
class WorldGeoReference:
    """Geodetic anchor mapped exactly to Gazebo world ENU (0, 0, 0)."""

    lat0_deg: float
    lon0_deg: float
    alt0_m: float

    def __post_init__(self) -> None:
        lat, lon, alt = _validate_geo(self.lat0_deg, self.lon0_deg, self.alt0_m)
        object.__setattr__(self, "lat0_deg", lat)
        object.__setattr__(self, "lon0_deg", lon)
        object.__setattr__(self, "alt0_m", alt)

    @classmethod
    def from_px4_home(
        cls,
        *,
        home_lat_deg: float,
        home_lon_deg: float,
        home_alt_m: float,
        home_local_enu: Vector3 = (0.0, 0.0, 0.0),
        origin_world_enu: Vector3 = (0.0, 0.0, 0.0),
    ) -> WorldGeoReference:
        """Solve the Gazebo world (0,0,0) lat/lon/alt anchor from one vehicle's PX4 home.

        PX4 reports home geo `(home_lat_deg, home_lon_deg, home_alt_m)` together with its
        local ENU offset `home_local_enu`. Adding calibrated `origin_world_enu` gives the
        home point's Gazebo world ENU vector `p_home_world`. We solve for world (0,0,0)
        such that `world_enu_to_latlon(*p_home_world)` recovers the input home geo exactly.
        """
        _validate_geo(home_lat_deg, home_lon_deg, home_alt_m)
        p_home_world = local_to_world_enu(home_local_enu, origin_world_enu)

        # Iterative fixed-point refinement aligns the ECEF tangent plane rotated at origin0
        # so the mapped home coordinate matches (home_lat_deg, home_lon_deg, home_alt_m) to < 1e-10 m.
        guess = cls(home_lat_deg, home_lon_deg, home_alt_m)
        for _ in range(4):
            lat0, lon0, alt0 = guess.world_enu_to_latlon(
                -p_home_world[0],
                -p_home_world[1],
                -p_home_world[2],
            )
            guess = cls(lat0, lon0, alt0)
            pred_lat, pred_lon, pred_alt = guess.world_enu_to_latlon(*p_home_world)
            err_lat = home_lat_deg - pred_lat
            err_lon = home_lon_deg - pred_lon
            err_alt = home_alt_m - pred_alt
            guess = cls(guess.lat0_deg + err_lat, guess.lon0_deg + err_lon, guess.alt0_m + err_alt)
        return guess

    def _basis(self) -> tuple[Vector3, float, float, float, float]:
        x0, y0, z0 = geodetic_to_ecef(self.lat0_deg, self.lon0_deg, self.alt0_m)
        phi = radians(self.lat0_deg)
        lam = radians(self.lon0_deg)
        return (x0, y0, z0), sin(phi), cos(phi), sin(lam), cos(lam)

    def latlon_to_world_enu(self, lat_deg: float, lon_deg: float, alt_m: float | None = None) -> Vector3:
        """Convert WGS-84 (lat, lon, alt) to Gazebo world ENU meters."""
        z_target = self.alt0_m if alt_m is None else float(alt_m)
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, z_target)
        (x0, y0, z0), sin_p, cos_p, sin_l, cos_l = self._basis()
        dx, dy, dz = x - x0, y - y0, z - z0
        east = -sin_l * dx + cos_l * dy
        north = -sin_p * cos_l * dx - sin_p * sin_l * dy + cos_p * dz
        up = cos_p * cos_l * dx + cos_p * sin_l * dy + sin_p * dz
        return east, north, up

    def world_enu_to_latlon(self, east_m: float, north_m: float, up_m: float = 0.0) -> GeoPoint:
        """Convert Gazebo world ENU meters to WGS-84 (lat_deg, lon_deg, alt_m)."""
        e, n, u = _validate_vec3((east_m, north_m, up_m), "world_enu")
        (x0, y0, z0), sin_p, cos_p, sin_l, cos_l = self._basis()
        dx = -sin_l * e - sin_p * cos_l * n + cos_p * cos_l * u
        dy = cos_l * e - sin_p * sin_l * n + cos_p * sin_l * u
        dz = cos_p * n + sin_p * u
        return ecef_to_geodetic(x0 + dx, y0 + dy, z0 + dz)

    def latlon_to_local_enu(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float | None,
        origin_world_enu: Vector3,
    ) -> Vector3:
        """Convert WGS-84 point directly into vehicle k local ENU."""
        world = self.latlon_to_world_enu(lat_deg, lon_deg, alt_m)
        return world_to_local_enu(world, origin_world_enu)

    def local_enu_to_latlon(
        self,
        local_enu: Vector3,
        origin_world_enu: Vector3,
    ) -> GeoPoint:
        """Convert vehicle k local ENU position into WGS-84 (lat_deg, lon_deg, alt_m)."""
        world = local_to_world_enu(local_enu, origin_world_enu)
        return self.world_enu_to_latlon(*world)

    def latlon_to_px4_ned(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float | None,
        origin_world_enu: Vector3,
    ) -> Vector3:
        """Convert WGS-84 point into vehicle k PX4 NED."""
        local_enu = self.latlon_to_local_enu(lat_deg, lon_deg, alt_m, origin_world_enu)
        return local_enu_to_px4_ned(local_enu)

    def px4_ned_to_latlon(
        self,
        px4_ned: Vector3,
        origin_world_enu: Vector3,
    ) -> GeoPoint:
        """Convert vehicle k PX4 NED position into WGS-84 (lat_deg, lon_deg, alt_m)."""
        local_enu = px4_ned_to_local_enu(px4_ned)
        return self.local_enu_to_latlon(local_enu, origin_world_enu)
