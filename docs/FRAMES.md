# SwarmNet v2 Coordinate Frames Specification

This document defines the canonical coordinate frames and conversions implemented in
[geo.py](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/geo.py)
and
[frames.py](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/frames.py).

## 1. Frame Definitions

| Frame | Symbol | Axes / Units | Origin |
|---|---|---|---|
| **Geodetic (WGS-84)** | `(lat, lon, alt)` | Degrees N, Degrees E, Meters AMSL | WGS-84 ellipsoid |
| **Gazebo World ENU** | `(E_w, N_w, U_w)` | `+X` East, `+Y` North, `+Z` Up (m) | Gazebo world `(0, 0, 0)` |
| **Vehicle `k` Local ENU** | `(e_k, n_k, u_k)` | `+X` East, `+Y` North, `+Z` Up (m) | Vehicle `k` EKF2 origin (`/drone_k/mavros/bridge/local_position/pose`) |
| **Vehicle `k` PX4 NED** | `(n_ned, e_ned, d_ned)` | `+X` North, `+Y` East, `+Z` Down (m) | Vehicle `k` PX4 internal local origin |

## 2. Exact Transformations

1. **PX4 NED ↔ Vehicle `k` Local ENU (`frames.py`, `geo.py`):**
   - `px4_ned = (n_k, e_k, -u_k)`
   - `local_enu = (e_ned, n_ned, -d_ned)`

2. **Vehicle `k` Local ENU ↔ Gazebo World ENU (`LocalFrame`, `geo.py`):**
   - Calibrated at startup by `fleet_hover_control.py calibrate`:
     `origin_world_enu[k] = gt_world_enu[k] - mavros_local_enu[k]`
   - `world_enu = local_enu + origin_world_enu[k]`
   - `local_enu = world_enu - origin_world_enu[k]`

3. **Gazebo World ENU ↔ Geodetic WGS-84 (`WorldGeoReference`, `geo.py`):**
   - Anchored from a reference vehicle `k`'s PX4 `HomePosition`
     (`/drone_k/mavros/bridge/home_position/home`):
     - `p_home_world = local_to_world_enu(home_local_enu, origin_world_enu[k])`
     - `WorldGeoReference.from_px4_home(...)` solves the WGS-84 coordinate `(lat0_deg, lon0_deg, alt0_m)` mapped to Gazebo world `(0, 0, 0)` via ECEF tangent-plane projection on the WGS-84 ellipsoid (`a = 6378137.0 m`, `f = 1 / 298.257223563`).
   - `world_enu_to_latlon(E_w, N_w, U_w)` rotates ENU into ECEF at `(lat0_deg, lon0_deg, alt0_m)` and converts ECEF back to geodetic `(lat, lon, alt)`.
   - `latlon_to_world_enu(lat, lon, alt)` converts geodetic to ECEF and projects into the world ENU frame at `(lat0_deg, lon0_deg, alt0_m)`.

## 3. Gazebo World Bounds & SITL Verification
Verified live from `clean_sim.sh` (`N=2` PX4 SITL, MAVROS2, Gazebo Harmonic `default.sdf`, evidence in [step1_frames_verify.json](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/logs/evidence/step1_frames_verify.json) and [step1_frames_verify.txt](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/logs/evidence/step1_frames_verify.txt)):

- **Gazebo World Extent:** Collision `<plane>` (`normal 0 0 1`) + visual ground plane `500.0 m × 500.0 m` (`half_extent_m = 250.0 m`, i.e., `±250 m` around world `(0, 0)`), matching [mission_guard.py](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/mission_guard.py) `WORLD_GROUND_HALF_EXTENT_M = 250.0`.
  - **Enforcement:** Runtime geofence center edits (`check_geofence_change`) and mission goals/slots (`check_geofence`) beyond `±250 m` are rejected cleanly; geofence circles whose perimeter crosses `±250 m` while center and drones remain inside emit a `geofence_world_warning` banner in `/swarm/mission_status` and the Map UI (which also draws a dashed `±250 m` Gazebo ground-plane outline). Waypoint routes and virtual no-fly zones follow the same `±250 m` guard.
- **Solved World Origin (`from_px4_home` via Drone 1):**
  `lat0 = 47.39797121 deg`, `lon0 = 8.54616374 deg`, `alt0 = 47.4869 m` (matching `default.sdf` `spherical_coordinates` `[47.39797106, 8.54616374, 0.0]` horizontally within `~1.7 cm`; PX4 `HomePosition.geo.altitude` and MAVROS `NavSatFix.altitude` both use WGS-84 ellipsoid height with `0.012–0.027 m` agreement).
- **Measured Errors (target `< 0.5 m`):**
  - Known world point `(50.0, -35.0, 12.5)` through `World ENU -> Lat/Lon -> Local ENU -> PX4 NED -> back`: **`3.42e-10 m`**.
  - Live Vehicle 1 `NavSatFix` vs Gazebo GT horizontal error: **`0.0164 m`**; local ENU round-trip vs GT: **`0.0198 m`**.
  - Live Vehicle 2 `NavSatFix` vs Gazebo GT horizontal error: **`0.0489 m`**; local ENU round-trip vs GT: **`0.0114 m`**.
