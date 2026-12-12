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
- Pending live Step 1 verification run from `clean_sim.sh` (filled below after run).
