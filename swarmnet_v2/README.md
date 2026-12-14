# SwarmNet v2 — Phases 1–2

## Ordered repair completed (Steps 1–8)

The audit is at `../docs/SwarmNet_v2_Audit_2026-10-31.txt`. Code stays in
`swarmnet_v2/`. Earlier phase scaffolding does not demonstrate working flight.
Follow `../docs/REPAIR_REPORT.md` for all measured results, evidence logs, and
remaining open issues.

Step 1 selects PX4 **v1.16.0** (commit
`6ea3539157ca358c70a515878b77077af7d4611d`), Gazebo **Harmonic**, ROS2
**Humble**, and native Linux ARM64. Both Dockerfiles pin their Ubuntu 22.04
or ROS Humble base to an ARM64 manifest digest. PX4 is built in the image;
do not bind an unpinned host checkout over `/opt/PX4-Autopilot`.

MAPPO training will run natively on macOS in a later step. There is no
PyTorch/MPS service in Compose. Linux containers do not provide Apple Metal.

The Docker Desktop allocation observed during Steps 1–7 was 10 CPUs and
`8,218,034,176` bytes (`7.65 GiB`) RAM. In Step 7, Compose service caps were
rebalanced from the initial `5 GiB / 3.0 CPU` (`px4_sitl`) + `1.5 GiB / 1.0 CPU`
(`ros2_nodes`) to **`2 GiB / 6.5 CPUs`** (`px4_sitl`) and **`3 GiB / 3.0 CPUs`**
(`ros2_nodes`), keeping total Compose caps at `5.0 GiB` within the `7.65 GiB`
VM. Raising Docker Desktop RAM to `10 GiB` on a `16 GB` Mac is still recommended
when running concurrent workloads or exploring `N > 10`. No Docker Desktop
setting has been modified automatically.

The verified MAVLink route has no overlapping host publications: PX4 instance
`i` sends GCS telemetry from UDP `18570+i` to `host.docker.internal:14550`
(`192.168.65.254:14550`), which Docker Desktop NATs to QGroundControl v5.1.5
listening on `UDP *:14550` on macOS with bidirectional return traffic to
`18570+i`. PX4 offboard local ports are `15000+i` and ROS2 MAVROS listening
ports are `16000+i`, inside the bridge; no host UDP ranges are published.
Step 3 verified this QGC route (`sysid=255, compid=190`, `heartbeat_type_gcs: True`,
mean ping 42 ms) and a complete `arm -> takeoff (2 m) -> hover (30 s) -> land -> disarm`
cycle via XRCE-DDS (`flight_cycle.py` with `vehicle_status_v1`) using sim-only
`NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`, and `COM_RC_IN_MODE=4`.

Run the recorded Step 1 gate from the repository root:

```bash
./venv/bin/python swarmnet_v2/scripts/step1_gate.py --attempt 1
```

It saves command outputs in `logs/evidence/step1_*.txt`, pulls and runs both
base images, builds sequentially, records built image content IDs in
`.env.lock`, and starts the services with those IDs. Base manifest digests
and local Docker image IDs are distinct; the lock identifies local builds,
not images published to a registry. The gate must pass before Step 2.
After two failed attempts stop and inspect the evidence.

Repair checkpoint: Steps 1–6 passed and Step 7 verified **`N=5`** as the
verified fleet baseline with completely healthy 60 s real-telemetry hover
(`RTF = 0.988`, peak RAM `1.04 GiB`, `0.064 m` RMS truth error). A pre-Part-1
fix then decoupled `battery_valid` from pose/comms `alive` in `telemetry.py` and
`DroneState.msg`; on a single `N=10` 60 s scaling run, **`10/10`** pose/comms
streams stayed healthy (`RTF = 0.9868`, peak RAM `2.57 GiB`, `0.0585 m` RMS truth
error), while PX4 `BatterySimulator` freezes were still logged on 2/10 instances
(`[3, 7]`). Part 1 proceeds on the verified **`N=5`** baseline with `N=10` as
a separate scaling experiment.

## Step 4: measured state contract

- The follower reads pose and world-aligned local velocity, battery percentage,
  and heartbeat-derived connection state under `/drone_<id>/mavros/bridge`.
  MAVROS already converts PX4 NED telemetry to its local ENU frame. The follower
  adds the vehicle's origin to publish position in shared world ENU. It never
  adds the position offset to velocity.
- For axes aligned with the world, `world_enu = local_enu + origin_world_enu`.
  The inverse subtracts the origin. To convert local ENU `(east, north, up)`
  to PX4 NED, use `(north, east, -up)`. This assumes a fixed, aligned origin;
  if the PX4 estimator resets its origin, recalibrate and restart the follower.
- The master publishes `DesiredFormation` containing `DesiredDronePose` on
  `/swarm/desired_formation`. Positions and yaw are in world ENU (yaw is
  counterclockwise from east). The follower subtracts its origin for MAVROS
  setpoints. Desired values are not used to populate `DroneState`.
- State is published at 10 Hz even with no desired pose or incoming data.
  If heartbeat, pose, or velocity is invalid or expires (`telemetry_timeout_s = 2.0 s`),
  or the bridge reports a disconnect, both `alive` and `comms_healthy` are false
  and unavailable fields are NaN.
- Battery validity is reported independently via `battery_valid` (`battery_timeout_s = 5.0 s`)
  and does not gate `alive`, `comms_healthy`, position, or velocity (while battery
  freezes are still logged per instance by `follower_node`, `swarmnet_metrics`, and PX4).
  Because PX4's default
  [0.5 Hz onboard MAVLink battery stream](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/mavlink/mavlink_main.cpp#L1500)
  can expire that `5.0 s` wall deadline when RTF dips below `0.4`,
  `px4_config/scripts/swarm_startup.sh` requests
  `mavlink stream -u "$offboard_local" -s BATTERY_STATUS -r 2` (`2 Hz`, sim-only).
  Age uses monotonic time since local receipt, not the ROS clock or message
  stamp. When all streams stop, expect an unhealthy update within 2.1 s of
  the last sample under normal scheduling.
  Unavailable fields are NaN (including all measurements when disconnected).
  Battery is published in percent, not fraction. The timestamp is
  publication Unix time, not sensor acquisition time.

Pass a per-node ROS parameter file to
`swarm_grid.launch.py follower_params_file:=/path/in/container/origins.yaml`.
For example, if the first vehicle's estimator origin has been verified to
coincide with the world origin:

```yaml
follower_1:
  ros__parameters:
    local_origin_world_enu: [0.0, 0.0, 0.0]
```

Calibrate each offset as a synchronized Gazebo world position minus its
MAVROS local ENU position once the estimator has settled. Do not copy
desired positions into origins. With no configured origin, world position is
unavailable and the follower sends no setpoints. No origin is auto-discovered.

The [ROS2 smoke test](scripts/step4_telemetry_smoke.py) uses explicit fixture
messages, not PX4 measurements. The remaining acceptance test is to compare
live aircraft / MAVROS movement with `/swarm/drone_1/state`, then terminate
only that PX4 process and confirm both flags drop on the next state tick
after expiry while the follower continues publishing.

## Step 5: two-vehicle SITL

With Docker Desktop running and the pinned images available locally, run from
`swarmnet_v2/`:

```bash
bash scripts/phase2-start.sh
```

This defaults to two vehicles, starts the two MAVROS bridges and formation
nodes, and leaves PX4 attached. It does not arm either vehicle. Set
`FOLLOWER_PARAMS_FILE` to a calibrated ROS parameter file inside the container
to enable follower setpoints. Leave it unset for the independent-hold
checker, which sends its own setpoints. Do not run both setpoint sources.
Stop just these services with `docker compose stop`.

| Vehicle | PX4 instance | PX4 offboard UDP | MAVROS UDP | MAVROS node | PX4 storage |
| 1 | 0 | 15000 | 16000 | `/drone_1/mavros/bridge` | `instance_0` |
| 2 | 1 | 15001 | 16001 | `/drone_2/mavros/bridge` | `instance_1` |

The first PX4 process starts Gazebo; the next attaches to that world and
spawns its own model. QGC uses one UDP listener at 14550; both PX4 instances
send to it from distinct source ports (18570 and 18571). PX4 logs and the
planned mapping are under a new directory in `logs/px4/fleet_runs/` for
each run.

The default layout fits ten columns per row, with each row centered. At
`N=50` it is **five rows × ten columns with 2 m spacing**. Spawn height is
0.15 m; the separate desired hover height is 5 m. The 254-vehicle ID
ceiling reserves 255 for GCS; it is not a performance claim. Inspect the
layout without launching any vehicles (the PX4 service must be up):

```bash
docker compose exec -T px4_sitl python3 /px4_config/scripts/drone_spawn.py --n 50 --dry-run
```

During startup, confirm both vehicles clear preflight and start reporting
via MAVROS before running the SITL checker. Check any preflight failures
rather than overriding them. When both simulators are ready, run the
SITL-only checker in a second terminal:

```bash
docker compose exec -T ros2_nodes bash -lc '
  source /opt/ros/humble/setup.bash
  source /ros2_ws/install/setup.bash
  python3 /swarmnet/scripts/step5_independent_hold.py --sitl
'
```

The checker requires two 8 s holds with measured positions within 0.35 m
of the commanded local targets. It moves only vehicle 1 and checks that vehicle 2
stays within its original tolerance throughout the move while logging each
vehicle's `observed_setpoint`. Step 5 passed (`EXIT_STATUS: 0`) with Vehicle 1
and Vehicle 2 holding distinct altitudes (`~2 m` vs `~3 m`) and Vehicle 2
remaining within `0.046 m` while Vehicle 1 moved `-0.9 m` East.

## Step 6: `swarmnet_metrics`

`swarmnet_metrics` (`ros2 pkg executables swarmnet_metrics` -> `metric_collector`)
combines Gazebo Harmonic ground truth streamed over UDP port `17000` by
`px4_config/scripts/gz_truth_streamer.py` (`/world/default/pose/info` and
`/world/default/stats`) with `/swarm/drone_<id>/state` and
`/swarm/desired_formation`, writing CSV rows and summary JSON (`RMS`, `p95`,
`max`, `min_separation_m`, `real_time_factor`, `mean_gz_rtf`, `stale_samples`,
and `per_drone` breakdown). Always start runs from `bash scripts/clean_sim.sh`
and calibrate per-vehicle `local_origin_world_enu` first:

```bash
bash scripts/clean_sim.sh
../venv/bin/python scripts/capture_evidence.py logs/evidence/step6_verify.txt -- \
  ../venv/bin/python scripts/step6_metrics_verify.py
```

Step 6 passed (`EXIT_STATUS: 0`):
- **N=2 60 s calm hover** (`logs/evidence/step6_n2_hover_summary.json`):
  `59.900 s` wall / `59.908 s` sim (`RTF = 1.000`, Gazebo mean `0.985`),
  `truth_error RMS = 0.050 m` (`p95 = 0.073 m`, `max = 0.114 m`),
  `min_separation_m = 1.888 m`, `stale_samples = 0`.
- **N=2 25 s lateral wrench perturbation** (`+8.0 N` for `3.0 s` on `x500_0`
  via `gz_wrench_perturb.py`, `logs/evidence/step6_n2_perturbed_summary.json`):
  `truth_error RMS = 0.682 m` (`p95 = 1.794 m`, `max = 3.247 m`, drone 1 max
  `3.247 m`), `min_separation_m = 0.349 m`, `stale_samples = 0`.

## Step 7: Scaling and resource profiling

`config/cyclone_config.xml` sets `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>`
(CycloneDDS defaults to `9`, which previously blocked `N >= 5`).
`scripts/profile_resources.py` monitors `("swarmnet_px4", "swarmnet_ros2")`,
and `px4_config/scripts/swarm_startup.sh` keeps full `.ulg` disk logging active on
`px4_instance=0` only (`SDLOG_MODE -1` and `logger stop` on `1..9`).
`scripts/step7_scale_run.py` runs `metric_collector` and `profile_resources.py`
concurrently for 60 s:

```bash
bash scripts/clean_sim.sh
../venv/bin/python scripts/capture_evidence.py logs/evidence/step7_n5_run.txt -- \
  ../venv/bin/python scripts/step7_scale_run.py --n 5 --grid-width 5 --spacing 2.0 --altitude 2.5 --duration 60 --budget-gb 7.65
```

| Fleet | Status | Wall / Sim (RTF) | Truth error RMS / p95 / max | Min sep | Stale samples | Peak RAM (PX4 / ROS2) | Peak CPU (PX4 / ROS2) |
| `N=2` (Step 6) | Verified | `59.90 s` / `59.91 s` (`1.000`) | `0.050 / 0.073 / 0.114 m` | `1.888 m` | `0 / 1200` | unmeasured (not profiled) | unmeasured (not profiled) |
| `N=5` (Step 7) | **Verified Part 1 baseline** | `59.81 s` / `59.10 s` (`0.988`) | `0.064 / 0.104 / 0.241 m` | `1.910 m` | `5 / 3000` (1 startup tick/drone) | `1.04 GiB` (`245.5 / 817.9 MiB`) | `290.51%` (`186.2% / 105.4%`) |
| `N=10` (Step 7 final) | Partial (`6/10` before `battery_valid` split) | `59.90 s` / `59.44 s` (`0.992`) | `0.053 / 0.086 / 0.157 m` | `1.901 m` | `2402 / 6000` (`600` each on `{1,5,7,9}`) | `2.66 GiB` (`369.9 / 2359.3 MiB`) | `681.49%` (`390.2% / 309.5%`) |
| `N=10` (Pre-Part-1) | **Scaling experiment (`10/10` pose/comms; `2` bat freezes)** | `59.89 s` / `59.10 s` (`0.987`) | `0.058 / 0.101 / 0.136 m` | `1.899 m` | `13 / 6000` (startup; `1197` bat freezes on `{3,7}`) | `2.57 GiB` (`369.6 / 2264.1 MiB`) | `715.29%` (`379.5% / 335.8%`) |

- *Verified Part 1 baseline:* `N=5` is the highest fully verified fleet size.
- *N=10 scaling experiment:* After decoupling `battery_valid` from pose/comms `alive` in `telemetry.py` and `DroneState.msg`, all `10/10` pose/comms streams remained healthy over 60 s (`RTF = 0.9868`), while PX4 `BatterySimulator` freezes were still logged on instances `{3, 7}` (`1197/6000` battery-freeze ticks). `N > 10` (including `N=50`) remains unverified.

## Part 1: Formation System (`N=5` verified)

1. **Hungarian assignment & presets (`grid`, `v`, `circle`, `line`):**
   - `swarmnet_master/formation.py` and `swarmnet_master/assignment.py` use
     `scipy.optimize.linear_sum_assignment` on Euclidean costs and support
     runtime parameter updates on `/master` (`formation_preset`, `spacing_m`,
     `altitude_m`, `grid_width`).
   - Verified via brute-force optimal-cost unit tests (`tests/test_assignment.py`,
     `tests/test_formation.py`) and live `N=5` `grid -> V -> circle` flight
     (`scripts/part1_step1_verify.py`, `RTF = 0.9990`, `grid_hold` RMS `0.0503 m`,
     `v_hold` RMS `0.0648 m`, `circle_hold` RMS `0.0502 m`, transition `min_separation_m = 1.592 m`).
2. **Health monitor & loss rebalance:**
   - `swarmnet_master/health_monitor.py` detects explicit unhealthy `DroneState`
     flags and silence past `stale_timeout_s = 2.5 s`, publishing `/swarm/fleet_health`
     and re-assigning active drones into the shrunken preset.
   - Verified in live `N=5` flight (`scripts/part1_step2_verify.py`, `RTF = 0.9972`)
     by sending `SIGKILL` to PX4 instance `2` (`drone_3`): `MasterNode` detected
     `LOST` at `2.085 s` (`<= 2.5 s`), rebalanced `[1, 2, 4, 5]` at `2.086 s`,
     and converged to `truth_error RMS = 0.0522 m`, `min_separation_m = 1.9559 m`.
3. **Runtime separation & velocity safety check:**
   - `swarmnet_master/safety.py` checks measured pairwise separations (`min_separation_m = 1.2 m`)
     and vehicle speeds (`max_speed_mps = 3.0 m/s`), logging every `SAFETY_VIOLATION`
     warning and publishing `/swarm/safety_status` (a measured-state monitor, not
     an ORCA collision-free guarantee).
   - Verified in live `N=5` flight (`scripts/part1_step3_verify.py`, `RTF = 0.9955`)
     by commanding `spacing_m: 2.0 -> 0.85 -> 2.0` (`0` calm violations, `561`
     phase violations logged during close approach at `min_separation_m = 0.748 m`,
     `0` recovery violations; `121/121` host tests passing in `logs/evidence/part1_step3_tests.txt`).

## Camera Streaming & Simulated Gazebo Camera Note

- **Software rendering limitation (Gazebo):** The Gazebo camera inside
  `px4_sitl` uses headless CPU Ogre2/`llvmpipe` software rendering (no GPU
  passthrough in Docker Desktop on macOS) and is **limited to one camera drone**
  at roughly `0.8` real time (`gz_rtf = 0.831` in standalone `N=5` Gazebo probe;
  `0.812` during initial 5-PX4 calibration idle; `0.945` OFF / `0.975` ON during
  settled `N=5` hover) when configured at `640x480`, `5 Hz` with shadows off
  (stock `1280x960 @ 30 Hz` with shadows dropped `N=5` Gazebo RTF to `0.0087`).
  Do not combine simulated camera runs with scaling (`N > 5`) or sweep runs.
- **Step 5 verified (`scripts/step5_gz_camera_verify.py`, `logs/evidence/step5_gz_camera_verify.txt`):**
  `N=5` with Drone 1 as `gz_x500_mono_cam` (`640x480 @ 5 Hz`, shadows off),
  on-demand `/drone_1/camera/image_raw/compressed` -> `/api/camera/stream?id=1`
  (`time_to_first_frame_s=3.018s`, `timeouts=0`, `reconnects=0`;
  `off (20.10s)`: `ffmpeg=0`, `ros_frames=0`, `rtf=0.979`, `gz_rtf=0.945`,
  `cpu=299.1%` (`px4=203.6%`, `ros2=95.5%`), `ram_peak=1.710 GiB`;
  `on (20.00s)`: `ffmpeg=1`, `http_frames=34`, `fps=1.99`, `640x480`, `min_pixel_std=14.14`,
  `luma_mean=204.5`, `rtf=0.996`, `gz_rtf=0.975`, `cpu=295.6%` (`px4=202.6%`,
  `ros2=93.0%`), `ram_peak=1.751 GiB`; `post_stop`: `ffmpeg=0`, `active_streams=0`,
  `gz_bridge_subscribed=False`; `min_sep=1.758m`, `MIN_SEPARATION violations=0`,
  `mavros respawns=0`).
