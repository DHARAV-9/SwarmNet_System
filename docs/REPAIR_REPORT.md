# SwarmNet V2 repair evidence

Step 1 passed on attempt 2. Step 2 passed its first gate attempt.
Step 3 passed on continuation run `step3_pass`: QGC v5.1.5 connected on
`host.docker.internal:14550` and one vehicle completed arm, 2 m takeoff, 30 s
hover, land, and disarm.
Step 4 live-aircraft gate passed on 2026-12-04 after adding `clean_sim.sh` and
accepting MAVROS2's `base_link` velocity `frame_id`. Step 5 (`N=2`) passed on
2026-12-04: two airborne vehicles held distinct targets (`2 m` and `3 m`) and
moved independently without cross-control.
Step 6 (`swarmnet_metrics`) passed for N=2 (60 s calm hover and 25 s
perturbed hover). Step 7 verified **N=5** over a 60 s hover (`RTF=0.9882`),
and ran **N=10** (`6/10` healthy ROS2 telemetry when battery freshness gated
`alive`, `RTF=0.9923`). Step 8 completed the initial test, README, and report
updates. A single pre-Part-1 telemetry update decoupled `battery_valid` from
pose/comms `alive` while still logging every `battery_status` freeze by
instance; on the single N=10 re-run, **10/10** pose/comms streams stayed healthy
over 60 s (`RTF=0.9868`), while `BatterySimulator` freezes were still recorded
on 2 instances (`3, 7`). `N=5` remains the Part 1 baseline, with `N=10` kept as a
separate scaling experiment.

## Selected stack

Code stays in `swarmnet_v2/`. The source audit is
[SwarmNet_v2_Audit_2026-10-31.txt](SwarmNet_v2_Audit_2026-10-31.txt).

| Component | Selected immutable input |
| --- | --- |
| PX4 | `v1.16.0`, commit `6ea3539157ca358c70a515878b77077af7d4611d` |
| Gazebo | Harmonic, `gz-sim8` 8.15.0, reported by the successful native build |
| PX4 base | `ubuntu:22.04@sha256:a8fb2ba88181746111cbbe2969826d6546b71226785b196c93d2c3445a25000d` (ARM64) |
| ROS2 | Humble on Jammy |
| ROS2 base | `ros:humble-ros-base-jammy@sha256:48435c01f2876ff519a0d07edf8dd3ab29a8106c907965c64385a14c76470d6b` (ARM64) |
| Training | Deferred; native macOS Python/MPS, outside Compose |

Base images are pinned by registry manifest digest. Runtime Compose also pins
the custom images: PX4 `sha256:904f450277bc59147303be7cc0ba0006adcc8c14ea20a4c7c5efe13caf0cfeff`
and ROS2 `sha256:17b9b42a77b83155dcc7d6a335a5687a39fedca1061f72f48d1f014514624f7a`
(rebuilt in Part 1 to add `python3-scipy` on top of the cached Step 2 geoid
and Step 3 XRCE/px4_msgs layers).
These images were built locally, not pushed to a public registry. Rebuilds use
`docker-compose.build.yml`; the gate saves local image content IDs in `.env.lock`.
APT/Python dependency versions are not a fully vendored reproducible lock.

PX4 v1.16.0's setup script explicitly installs Harmonic on Ubuntu 22.04:
[saved primary source](../swarmnet_v2/logs/evidence/step1_px4_setup_source.txt).
The release tag was resolved independently:
[release commit](../swarmnet_v2/logs/evidence/step1_px4_release.txt).

## Resources and networking

[Docker inspection](../swarmnet_v2/logs/evidence/step1_host.txt) and later Step 7
checks ([step7_docker_info.txt](../swarmnet_v2/logs/evidence/step7_docker_info.txt),
[step7_docker_info_n10_final.txt](../swarmnet_v2/logs/evidence/step7_docker_info_n10_final.txt))
report 10 CPUs, 8,218,034,176 bytes (7.65 GiB), and `aarch64`. Docker Desktop
RAM remained at 7.65 GiB (not raised to 10 GiB) during Steps 6–7, though the
unrelated `03_labs_main-*` / `olvvi-*` containers were stopped for `N=5`,
`N=10` attempt 3, and the final `N=10` run.

Compose service limits began at 5 GiB / 3 CPUs for `px4_sitl` and 1.5 GiB /
1 CPU for `ros2_nodes`, and were rebalanced in Step 7 after `ros2_nodes` hit
`OOMKilled=true` at 1.5 GiB and CPU starvation in early `N=10` runs: final
limits in `swarmnet_v2/docker-compose.yml` are **2 GiB / 6.5 CPUs** for
`px4_sitl` and **3 GiB / 3.0 CPUs** for `ros2_nodes`.

The endpoint plan is QGC on `host.docker.internal:14550`, PX4 offboard local
`15000+i`, ROS2 offboard listener `16000+i`, inside the bridge. Compose no
longer publishes overlapping host UDP ranges. Step 3 verified actual PX4-to-QGC
routing and GCS telemetry receipt; Step 5 verified two-vehicle offboard port
isolation (`15000->16000` and `15001->16001`).

## Gate status

| Step | Status | Evidence / reason |
| --- | --- | --- |
| 1 | Passed on attempt 2 | [Attempt 2](../swarmnet_v2/logs/evidence/step1_attempt2_gate.txt) |
| 2 | Passed on attempt 1 | [Container build/discovery](../swarmnet_v2/logs/evidence/step2_attempt1_gate.txt) |
| 3 | Passed (`step3_pass`) | [Flight cycle](../swarmnet_v2/logs/evidence/step3_pass_flight_cycle.txt), [PX4 status](../swarmnet_v2/logs/evidence/step3_pass_px4_status.txt), [Vehicle log](../swarmnet_v2/logs/evidence/step3_pass_vehicle_runtime.txt) |
| 4 | Passed (live PX4 + kill) | [Live verify](../swarmnet_v2/logs/evidence/step4_live_verify.txt), [Host tests](../swarmnet_v2/logs/evidence/step4_host_tests.txt), [ROS2 fixture test](../swarmnet_v2/logs/evidence/step4_ros_build_and_smoke.txt) |
| 5 | Passed (`N=2` hold) | [Hold log](../swarmnet_v2/logs/evidence/step5_pass_hold.txt), [Vehicle 1](../swarmnet_v2/logs/evidence/step5_pass_vehicle1.txt), [Vehicle 2](../swarmnet_v2/logs/evidence/step5_pass_vehicle2.txt) |
| 6 | Passed (`N=2` metrics + perturbation) | [Verify log](../swarmnet_v2/logs/evidence/step6_verify.txt), [Calm summary](../swarmnet_v2/logs/evidence/step6_n2_hover_summary.json), [Perturbed summary](../swarmnet_v2/logs/evidence/step6_n2_perturbed_summary.json) |
| 7 | **N=5 verified**; N=10 partial (`6/10` before `battery_valid` split; `10/10` pose/comms after split, `2/10` battery freezes) | [N=5 run](../swarmnet_v2/logs/evidence/step7_n5_run.txt), [N=5 resources](../swarmnet_v2/logs/evidence/step7_n5_resources_summary.json), [N=10 Step 7](../swarmnet_v2/logs/evidence/step7_n10_run.txt), [N=10 pre-Part-1](../swarmnet_v2/logs/evidence/pre_part1_n10_run.txt) |
| 8 | Complete (tests, README, report updated) | [Host tests](../swarmnet_v2/logs/evidence/step8_tests.txt), `swarmnet_v2/tests/test_profile_resources.py`, [README](../swarmnet_v2/README.md), this report |

Recorded Step 1 checks so far:

- [Ubuntu ARM64 manifest](../swarmnet_v2/logs/evidence/step1_ubuntu_manifest.txt)
- [ROS ARM64 manifest](../swarmnet_v2/logs/evidence/step1_ros_manifest.txt)
- [Ubuntu pull](../swarmnet_v2/logs/evidence/step1_attempt1_pull0.txt)
- [Ubuntu run: aarch64, exit 0](../swarmnet_v2/logs/evidence/step1_attempt1_run0.txt)
- [ROS pull](../swarmnet_v2/logs/evidence/step1_attempt1_pull1.txt)
- [ROS run: aarch64, exit 0](../swarmnet_v2/logs/evidence/step1_attempt1_run1.txt)
- [Compose config: exit 0](../swarmnet_v2/logs/evidence/step1_attempt1_config.txt)
- [Custom image build output](../swarmnet_v2/logs/evidence/step1_attempt1_build.txt)
- [Script syntax/diff checks: exit 0](../swarmnet_v2/logs/evidence/step1_static_checks.txt)

Attempt 1 built the ROS2 image, but PX4 dependency setup failed with
`lsb_release: command not found` (exit 127). The minimal BuildKit stage did
not trigger the upstream script's container bootstrap branch. Attempt 2
explicitly installs `lsb-release`, `sudo`, `wget`, `gnupg`, `gosu`, and
`software-properties-common` before invoking the upstream setup script.

Attempt 2 exited 0. Both bases pulled and ran as `aarch64`, both custom
images built as ARM64, and Compose reported both services healthy.
[Startup](../swarmnet_v2/logs/evidence/step1_attempt2_up.txt),
[service status](../swarmnet_v2/logs/evidence/step1_attempt2_ps.txt), and
[idle resources](../swarmnet_v2/logs/evidence/step1_attempt2_stats.txt) are saved.
Idle snapshot: PX4 880 KiB/0.02% CPU, ROS2 9.305 MiB/0.00% CPU. These
containers run `sleep infinity`; these values are not flight performance.

Highest verified flight count: **N=5 (60 s hover with real telemetry, `RTF=0.9882`, `5/5` healthy — Part 1 baseline)**.
N=10 scaling experiment (60 s hover): **10/10 physical hover and 10/10 healthy pose/velocity/comms streams after `battery_valid` split (`RTF=0.9868`)**, with PX4 `BatterySimulator` freezes still logged on **2/10 instances (`[3, 7]`)**.
N > 10 (N=20, N=50) and all Part 1–4 formation / research features: **unverified / not started**.

## Still broken / unresolved after Step 8

1. **PX4 `BatterySimulator` post-arming freeze at `N=10` (`4/10` in Step 7, `2/10` in pre-Part-1 run):**
   Even with single-instance ULog logging and staggered arming above 1.5 m,
   PX4's `BatterySimulator` still stops updating `battery_status` in uORB after
   arming on a subset of instances (`[1, 5, 7, 9]` in Step 7 final; `[3, 7]` in
   the pre-Part-1 run), emitting `Preflight Fail: Battery unhealthy` via
   `batteryCheck.cpp:273`. After decoupling `battery_valid` from `alive` in
   `telemetry.py` and `DroneState.msg`, pose/comms stay `alive=True,
   comms_healthy=True` while `battery_valid=False` and `follower_node` /
   `swarmnet_metrics` / PX4 logs continue recording every freeze by instance.
2. **`swarmnet_ros2` CPU quota saturation (`N=5` and `N=10`) and Docker VM RAM:**
   At `N=5` (with `cpus: 1.0`), `swarmnet_ros2` averaged `102.53%` CPU (`105.44%`
   peak). At `N=10` (with `cpus: 3.0`), `swarmnet_ros2` averaged `280.98%` CPU
   (`309.51%` peak), saturating its quota. Docker Desktop remained allocated at
   `7.65 GiB` (`8,218,034,176` bytes), below the requested `10 GiB`.
3. **Scaling past `N=10` and unverified regression of earlier gates:**
   No run above `N=10` was attempted. Note also that Steps 3–5 live gates
   predated the Step 7 `swarm_startup.sh` and `docker-compose.yml` edits, while
   Steps 6–7 live runs exercised the updated stack at `N=2`, `N=5`, and `N=10`.

## Step 3 result — stopped, not passed

Two launch attempts failed. No further flight attempts or later repair steps
were performed after the second failure.

1. Attempt 1 exited **2** before PX4 ran:
   `python3: can't open file '/swarmnet/scripts/capture_evidence.py': [Errno 2] No such file or directory`.
   The existing container had not been recreated with the new read-only script
   mount. Recreating only the PX4 service succeeded; a subsequent preflight
   confirmed the script was readable and both shell scripts parsed.
   [Recreation](../swarmnet_v2/logs/evidence/step3_attempt1_mount_repair.txt),
   [preflight](../swarmnet_v2/logs/evidence/step3_launch_preflight.txt).
2. Attempt 2 launched PX4 instance 0, then exited **255**:
   `/px4_config/scripts/swarm_startup.sh: 2: .: cannot open etc/init.d-posix/rcS: No such file`.
   PX4 also reported `Startup script returned with return value: 512`.
   The launcher supplied the compiled rootfs positional argument and a separate
   instance working directory, but the wrapper's relative rcS path did not
   resolve. The correct startup root/path contract remains to be repaired.
   [PX4's own output](../swarmnet_v2/logs/evidence/step3_attempt2_vehicle_runtime.txt).

Written but **unverified**: startup commands for system ID, non-overlapping
MAVLink endpoints and XRCE namespace; first-instance/standalone selection;
and the telemetry-driven arm/OFFBOARD/takeoff/hover/land/disarm script.
The failure occurred before these startup commands were consumed. Do not
interpret their presence in source as proof of working routing or lifecycle.

The native source image containing Micro XRCE-DDS Agent v2.4.3
(`73622810d984349b80bbac0ef55fc0b694d62222`) and PX4 messages from release/1.16
(`392e831c1f659429ca83902e66820d7094591410`) built successfully in the initial
layout: [build](../swarmnet_v2/logs/evidence/step3_attempt1_image_build.txt).
A corrected workspace-location image rebuild was started before the failed
launches and completed successfully (exit 0, `px4_msgs` built in 91 seconds).
Its build manifest digest is
`sha256:55ae9de19acc5eb467120926c4d80c7cca5862208367fdf5b7ee4ac61616dda3`;
it is a build artifact, not the currently activated runtime image. Its output is in
[workspace build](../swarmnet_v2/logs/evidence/step3_workspace_image_build.txt).
At the end of Step 3, the runtime image remained on the Step 2 pin. Step 5
activated the newer image for MAVROS; XRCE flight communication remains
unverified. Transitive source dependencies and APT packages are not fully locked.

Official QGroundControl **v5.1.5** was downloaded, SHA256 checked against its
release asset, mounted read-only and launched. Its executable contains ARM64.
The observed UI said **Disconnected**; no vehicle telemetry was demonstrated.
It runs from `/private/tmp/swarmnet-qgc-515/QGroundControl.app`, not a permanent
installation. [Checksum](../swarmnet_v2/logs/evidence/step3_qgc_checksum.txt),
[architecture](../swarmnet_v2/logs/evidence/step3_qgc_binary.txt),
[launch](../swarmnet_v2/logs/evidence/step3_qgc_launch.txt).
The disconnected UI observation is recorded separately as a human-readable
[UI inspection](../swarmnet_v2/logs/evidence/step3_qgc_ui_observation.txt),
not misrepresented as command stdout or successful vehicle telemetry.

## Step 3 result — passed on continuation (`step3_pass`)

Historical attempts 1 and 2 (2026-10-31) failed before startup completed; see
`step3_attempt1_*` and `step3_attempt2_*`. On continuation (2026-12-04):
- Confirmed in PX4 `v1.16.0` source (`rcAndDataLinkCheck.cpp`, `4001_gz_x500`)
  that `NAV_DLL_ACT=2` triggered `Preflight Fail: No connection to the ground control station`.
- Set sim-only `NAV_DLL_ACT 0`, `COM_RCL_EXCEPT 4`, `COM_RC_IN_MODE 4` in
  `swarm_startup.sh` (removed `set -e`), and cleared stale `etc` symlinks in `spawn_one_drone.sh`.
- Fixed `flight_cycle.py` to subscribe to `/drone_1/fmu/out/vehicle_status_v1`
  (`VehicleStatus.MESSAGE_VERSION = 1`).
- Verified QGC v5.1.5 connected via `px4_sitl:18570 -> host.docker.internal:14550`
  (`heartbeat_type_gcs: True`, `sysid:255, compid:190`, mean ping `42.00 ms`):
  [PX4 status](../swarmnet_v2/logs/evidence/step3_pass_px4_status.txt),
  [Vehicle runtime](../swarmnet_v2/logs/evidence/step3_pass_vehicle_runtime.txt).
- Verified full flight sequence (`arm -> takeoff 2 m -> hover 30 s -> land -> disarm`)
  with `EXIT_STATUS: 0`:
  [Flight cycle](../swarmnet_v2/logs/evidence/step3_pass_flight_cycle.txt),
  [In-flight status](../swarmnet_v2/logs/evidence/step3_pass_inflight_status.txt),
  [XRCE agent](../swarmnet_v2/logs/evidence/step3_pass_agent_runtime.txt).

Highest verified N: **1 flying vehicle** (arm, 2 m takeoff, 30 s hover, land,
disarm). **N=10 did not demonstrate a 60-second hover**, and RTF/CPU/RAM were
not measured yet.

## Step 4 result — passed live aircraft and PX4-kill gate

The follower consumes MAVROS vehicle-local pose, local-frame velocity,
battery, and connection state. It publishes at 10 Hz via a `STEADY_TIME`
periodic timer (`publish_state` -> `telemetry.snapshot`), independent of whether
a desired pose is assigned or callbacks arrive. State and desired formation are
separate interfaces. The world ENU transform uses a calibrated per-vehicle origin;
the [measured state contract](../swarmnet_v2/README.md#step-4-measured-state-contract)
documents the setup, units, frame assumptions, and freshness thresholds
(2.0 s for pose, velocity, and heartbeat; 5.0 s for battery).
Both health flags turn false on loss of a required stream. Unavailable fields
are NaN, not fabricated position, velocity, or battery readings.

On live verification (2026-12-04, after fixing `follower_node.py` to accept
MAVROS2's `base_link` `frame_id` on `local_position/velocity_local` and starting
from `clean_sim.sh`):
- Ground check confirmed `follower_state` reported ground position (`z=-0.004 m`,
  matching `mavros_pose` `z=-0.004 m`) while desired target was `z=2.0 m`.
- Airborne check confirmed `follower_state` climbed to `z=1.665 m` and moved East
  to `x=0.875 m`, matching `mavros_pose` (`0.875 m`).
- Killing PX4 (`SIGKILL`) caused `/swarm/drone_1/state` to flip `alive=False`,
  `comms_healthy=False`, and `NaN` measurements in `1.228 s` after kill
  (`1.359 s` after last MAVROS pose, within the `2.0 s` stated timeout) across
  24 consecutive 10 Hz unhealthy ticks:
  [live verify](../swarmnet_v2/logs/evidence/step4_live_verify.txt),
  [MAVROS log](../swarmnet_v2/logs/evidence/step4_live_mavros.txt),
  [PX4 log](../swarmnet_v2/logs/evidence/step4_live_vehicle_runtime.txt).

## Step 5 result — passed (`N=2` independent airborne holds)

Historical attempts 1 and 2 (2026-11-23) established multi-vehicle startup and
failed arming with `NAV_DLL_ACT=2`:

PX4's positional argument must name the build's `etc` directory. PX4
symlinks it as `etc` in each instance directory; using `rootfs` previously
left `etc/init.d-posix/rcS` unresolved. Both vehicles now reached PX4's
`Startup script returned successfully`. Instance 0 started Gazebo;
instance 1 used standalone mode against the same world. Their models were
`x500_0` and `x500_1`, with separate parameters and ULog files. The
[PX4 1.16 multi-vehicle guide](https://docs.px4.io/v1.16/en/sim_gazebo_gz/multi_vehicle_simulation)
documents this first-server/later-standalone pattern.

| MAV_SYS_ID | PX4 offboard → MAVROS UDP | PX4 GCS source → QGC UDP | Startup evidence |
| --- | --- | --- | --- |
| 1 | 15000 → 16000 | 18570 → 14550 | [Vehicle 1](../swarmnet_v2/logs/evidence/step5_attempt2_vehicle1.txt) |
| 2 | 15001 → 16001 | 18571 → 14550 | [Vehicle 2](../swarmnet_v2/logs/evidence/step5_attempt2_vehicle2.txt) |

The [MAVROS log](../swarmnet_v2/logs/evidence/step5_bridges.txt) records
target IDs 1.1 and 2.1 and heartbeats from both. That verifies independent
ground telemetry, not QGC receipt or absence of airborne cross-control.
The previous ROS image digest was missing locally; the pinned ARM64
Step 3 build [started successfully](../swarmnet_v2/logs/evidence/step5_compose_up_pinned.txt).

1. [Attempt 1](../swarmnet_v2/logs/evidence/step5_attempt1_hold.txt) exited 1:
   the checker assigned to rclpy's existing read-only `Node.publishers`
   property (`AttributeError: can't set attribute 'publishers'`). It sent
   no commands. The retry renamed the attribute and corrected the GCS
   link to use PX4's default MAVLink mode.
2. [Attempt 2](../swarmnet_v2/logs/evidence/step5_attempt2_hold.txt) got measured
   pose and connected state from both bridges. Both reported OFFBOARD,
   but arming returned `success=False, result=1` and the checker exited 1.
   Both PX4 logs report `Arming denied: Resolve system health failures first`
   and `Preflight Fail: No connection to the ground control station`.
   Both vehicles remained disarmed; no landing or hover was demonstrated.

### Step 5 continuation (2026-12-04)

Starting from `clean_sim.sh`, per-instance isolation was verified in
[Vehicle 1](../swarmnet_v2/logs/evidence/step5_pass_vehicle1.txt),
[Vehicle 2](../swarmnet_v2/logs/evidence/step5_pass_vehicle2.txt), and
[Manifest](../swarmnet_v2/logs/evidence/step5_pass_manifest.txt):

- **Vehicle 1:** `px4_instance=0`, `MAV_SYS_ID=1`, `UXRCE_DDS_KEY=1`,
  `uXRCE namespace: drone_1`, sim-only `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`,
  `COM_RC_IN_MODE=4`, offboard `15000->16000`, GCS `18570->14550`, spawn `(-1.0, 0.0, 0.15)`.
- **Vehicle 2:** `px4_instance=1`, `MAV_SYS_ID=2`, `UXRCE_DDS_KEY=2`,
  `uXRCE namespace: drone_2`, sim-only `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`,
  `COM_RC_IN_MODE=4`, offboard `15001->16001`, GCS `18571->14550`, spawn `(1.0, 0.0, 0.15)`.

Both vehicles armed, switched to `OFFBOARD`, held distinct altitudes (~2 m vs
~3 m) in `first hold` (max errors `0.342 m` and `0.350 m`), and when Vehicle 1
moved `-0.9 m` East in `second hold`, Vehicle 2 held its unchanged target with
`0.046 m` maximum error during the move and `0.039 m` in `second hold`, with
each vehicle's `observed_setpoint` matching only its own target before both
landed and disarmed (`EXIT_STATUS: 0`):
[Hold log](../swarmnet_v2/logs/evidence/step5_pass_hold.txt),
[MAVROS bridges](../swarmnet_v2/logs/evidence/step5_pass_bridges.txt),
[Spawn log](../swarmnet_v2/logs/evidence/step5_pass_spawn.txt).

## Step 6 — Metrics & Perturbation Check (`N=2`)

Added `swarmnet_metrics` (`metric_collector` ROS2 node), Gazebo ground-truth
streaming (`gz_truth_streamer.py`), Gazebo wrench perturbation
(`gz_wrench_perturb.py`), and `step6_metrics_verify.py`
([verify log](../swarmnet_v2/logs/evidence/step6_verify.txt)). Both runs used
live PX4 + MAVROS2 + Gazebo telemetry at 10 Hz ticks (`2` vehicles):

| Scenario | Wall (s) | Sim (s) | RTF | Mean `gz` RTF | Truth RMS / p95 / max (m) | Est RMS (m) | Est vs Truth RMS (m) | Min Sep (m) | Stale | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Calm hover (60 s) | 59.900 | 59.908 | 1.0001 | 0.9852 | 0.050 / 0.073 / 0.114 | 0.023 | 0.042 | 1.888 | 0 | [CSV](../swarmnet_v2/logs/evidence/step6_n2_hover.csv), [Summary](../swarmnet_v2/logs/evidence/step6_n2_hover_summary.json) |
| Perturbed (`+8.0 N` on drone 1, 25 s) | 24.900 | 24.852 | 0.9981 | 0.9792 | 0.682 / 1.794 / 3.247 | — | — | 0.349 | 0 | [CSV](../swarmnet_v2/logs/evidence/step6_n2_perturbed.csv), [Summary](../swarmnet_v2/logs/evidence/step6_n2_perturbed_summary.json) |

Under the `+8.0 N` lateral wrench perturbation, drone 1 reached `3.247 m` max
error (drone 2 max `0.919 m`) and minimum inter-vehicle separation dropped from
`1.888 m` to `0.349 m`, proving the collector tracks physical deviations rather
than static targets. (`truth_error` had `498` valid samples out of `500` in
the perturbed run.)

## Step 7 — Scaling (`N=5`, `N=10`) & `BatterySimulator` Investigation

### Fixes required to scale past `N=2`
- Raised `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>` in
  `swarmnet_v2/config/cyclone_config.xml` (CycloneDDS default `9`
  exhausted participant indices at `N=5`).
- Fixed `swarmnet_v2/scripts/profile_resources.py` to sample `swarmnet_px4` and
  `swarmnet_ros2`, parse IEC/SI units cleanly, and export `--summary-output`
  JSON.
- Rebalanced `swarmnet_v2/docker-compose.yml` from `px4_sitl` `5g / 3 CPU` and
  `ros2_nodes` `1.5g / 1 CPU` to `px4_sitl` `2g / 6.5 CPU` and `ros2_nodes`
  `3g / 3.0 CPU` after `ros2_nodes` hit `OOMKilled=true` on `N=10` attempt 1
  ([Attempt 1](../swarmnet_v2/logs/evidence/step7_n10_attempt1_oom.txt)).
- Set `BATTERY_STATUS -r 2` on `offboard_local` in
  `swarmnet_v2/px4_config/scripts/swarm_startup.sh` (upstream PX4
  `mavlink_main.cpp:1500` defaults `BATTERY_STATUS` to `0.5` Hz on `-m onboard`),
  then disabled PX4 ULog writing (`SDLOG_MODE -1` + `logger stop`) on
  `px4_instance != 0` and staggered arming sequentially above `1.5 m` in
  `swarmnet_v2/scripts/fleet_hover_control.py`.

### Measured results (`N=5` and `N=10`)

Docker Desktop reported `8,218,034,176` bytes (`7.65 GiB`, not `10 GiB`) and
`10` CPUs across [step7_docker_info.txt](../swarmnet_v2/logs/evidence/step7_docker_info.txt)
and [step7_docker_info_n10_final.txt](../swarmnet_v2/logs/evidence/step7_docker_info_n10_final.txt),
with unrelated `03_labs_main-*` containers stopped during `N=5`, `N=10`
attempt 3, and the final `N=10` run.

| Fleet | Status | Wall / Sim (s) | RTF (`gz` RTF) | Physical Hover | Healthy ROS2 | Truth RMS / p95 / max (m) | Min Sep (m) | Peak RAM (GiB) | Peak CPU (%) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **N=5** | **Verified** | 59.813 / 59.104 | **0.9882** (0.9702) | `5/5` | `5/5` (`5` startup stale / `3000`) | 0.064 / 0.104 / 0.241 | 1.910 | 1.038 (`px4` 245.5 MiB, `ros2` 817.9 MiB) | 290.51 (`px4` 186.20%, `ros2` 105.44%) |
| N=10 (Attempt 1) | Failed (OOM) | Timed out (`270 s`) | — | — | `ros2_nodes` `OOMKilled` at `1.5 GiB` | — | — | — | — |
| N=10 (Attempt 2) | Failed | Stalled (`107.136 -> 142.184 s` / `240 s`) | — | `9/10` | `9/10` (`d10` `Battery unhealthy`) | — | — | — | `03_labs_main-*` restarting |
| N=10 (Attempt 3) | Partial | 60 s window | — | `10/10` | `8/10` (`d1, d5` `Battery unhealthy`) | — | — | — | — |
| **N=10 (Final)** | **Partial** (`STEP7_N10_MEASURED_PARTIAL`) | 59.900 / 59.436 | **0.9923** (0.9695) | `10/10` (`mean_gt_z` 2.448–2.552 m) | **`6/10`** (`[2,3,4,6,8,10]`, `2402/6000` stale) | 0.053 / 0.086 / 0.157 | 1.901 | 2.664 (`px4` 369.9 MiB, `ros2` 2359.3 MiB) | 681.49 (`px4` 390.22%, `ros2` 309.51%) |

Evidence:
- `N=5`: [step7_n5_run.txt](../swarmnet_v2/logs/evidence/step7_n5_run.txt), [step7_n5_metrics.csv](../swarmnet_v2/logs/evidence/step7_n5_metrics.csv), [step7_n5_summary.json](../swarmnet_v2/logs/evidence/step7_n5_summary.json), [step7_n5_resources.csv](../swarmnet_v2/logs/evidence/step7_n5_resources.csv), [step7_n5_resources_summary.json](../swarmnet_v2/logs/evidence/step7_n5_resources_summary.json)
- `N=10`: [Attempt 1](../swarmnet_v2/logs/evidence/step7_n10_attempt1_oom.txt), [Attempt 2](../swarmnet_v2/logs/evidence/step7_n10_attempt2_battery.txt), [Attempt 3](../swarmnet_v2/logs/evidence/step7_n10_attempt3.txt), [Final run](../swarmnet_v2/logs/evidence/step7_n10_run.txt), [Final CSV](../swarmnet_v2/logs/evidence/step7_n10_metrics.csv), [Final summary](../swarmnet_v2/logs/evidence/step7_n10_summary.json), [Final resources CSV](../swarmnet_v2/logs/evidence/step7_n10_resources.csv), [Final resources JSON](../swarmnet_v2/logs/evidence/step7_n10_resources_summary.json)

### Root cause of the `N=10` telemetry failure (`BatterySimulator` freeze)
Inspecting PX4 ULogs in Attempt 3 (`run_z29xhzen`, `inst 0` and `inst 4`) and
the final `N=10` run (`inst 0` ULog `77 MiB`, `bat=582 [3.60, 119.56]` vs
`lp=34437 [3.60, 280.32]`; `inst 1..9` pre-boot `.ulg` `114K–133K`) established
that the affected drones hovered normally in PX4 and Gazebo, while PX4's
`BatterySimulator` stopped publishing `battery_status` in uORB after arming
(and `cpuload` stopped alongside it in Attempt 3):
- Final `N=10` `BATTERY_MONITOR` maximum inter-message gaps by instance:
  drone `1` (`93.121 s`), drone `5` (`70.803 s`), drone `7` (`60.395 s`),
  drone `9` (`50.134 s`) — corresponding to `px4_instance` `0, 4, 6, 8`.
- Once `battery_status` stalls past `5 s`, PX4 `batteryCheck.cpp:273`
  (`hrt_elapsed_time(&oldest_update) > 5_s`) reports `Preflight Fail: Battery
  unhealthy` in `vehicle_1/5/7/9.log`, and `telemetry.py:61` forces
  `alive=False, comms_healthy=False` (`stale_samples=600` per frozen instance,
  `2402 / 6000` total including 1 startup tick each on drones `4` and `8`).
- Disabling ULog recording on `9/10` instances and staggering arming kept sim
  RTF near `0.99` (`0.9923` wall/sim ratio, `0.9695` Gazebo RTF), but did
  **not** eliminate the `BatterySimulator` publish freeze on `4/10` instances.

## Pre-Part-1 Telemetry Separation & Single `N=10` Re-run

- Updated `swarmnet_msgs/msg/DroneState.msg`, `telemetry.py`, `follower_node.py`,
  and `swarmnet_metrics` (`stats.py`, `metric_collector.py`) so `alive` and
  `comms_healthy` depend only on MAVROS connection plus fresh position/velocity,
  while `battery_valid` reports battery freshness (`5.0 s`) separately.
- Preserved explicit per-instance freeze logging across all layers:
  `follower_node` (`battery_status frozen/stale` warnings), `swarmnet_metrics`
  (`battery_invalid_samples`, `battery_freeze_samples`, `battery_freeze_drones`),
  `fleet_hover_control.py` (`BATTERY_MONITOR`), and PX4 `vehicle_*.log` scans.
- Re-built ROS2 packages and passed fixture smoke test (including battery-only
  timeout while `alive=True`):
  [pre_part1_ros_build.txt](../swarmnet_v2/logs/evidence/pre_part1_ros_build.txt).
- **Single `N=10` 60 s scaling run result:**
  - Healthy pose/comms streams: **`10/10`** (`HOVER_READY n_drones=10`,
    `STEP7_N10_PASS`, `13 / 6000` startup stale samples, `0` post-startup
    pose/comms stale ticks).
  - Real-time factor: `59.895 s` wall / `59.104 s` sim (`RTF = 0.9868`,
    `mean_gz_rtf = 0.9655`).
  - Tracking & separation: `truth_error RMS = 0.0585 m` (`p95 = 0.1007 m`,
    `max = 0.1356 m`), `est_error RMS = 0.0226 m` (`5987` samples),
    `min_separation_m = 1.8995 m`.
  - Resources: `2.572 GiB` peak RAM (`swarmnet_px4` `369.6 MiB`, `swarmnet_ros2`
    `2264.1 MiB`), `715.29%` peak CPU (`swarmnet_px4` `379.52%`,
    `swarmnet_ros2` `335.77%`).
  - PX4 `BatterySimulator` freezes STILL logged by instance: drones **`3`**
    and **`7`** (`px4_instance` `2` and `6`) froze `battery_status` after arming
    (`BATTERY_MONITOR max_gap_s`: `52.39 s` and `27.102 s`; PX4
    `Preflight Fail: Battery unhealthy`; ROS2 `follower_3` and `follower_7`
    warnings; `battery_freeze_samples = 1197 / 6000`, `600` on d3 and `597` on d7).
  - Evidence: [pre_part1_n10_run.txt](../swarmnet_v2/logs/evidence/pre_part1_n10_run.txt),
    [pre_part1_n10_metrics.csv](../swarmnet_v2/logs/evidence/pre_part1_n10_metrics.csv),
    [pre_part1_n10_summary.json](../swarmnet_v2/logs/evidence/pre_part1_n10_summary.json),
    [pre_part1_n10_resources.csv](../swarmnet_v2/logs/evidence/pre_part1_n10_resources.csv),
    [pre_part1_n10_resources_summary.json](../swarmnet_v2/logs/evidence/pre_part1_n10_resources_summary.json).

## Step 8 — Summary & Highest Verified Fleet Size

- **Highest verified fleet size:** **`N=5`** (`RTF = 0.9882`, `mean_gz_rtf = 0.9702`,
  `5/5` healthy airborne hover for 60 s, `1.038 GiB` peak RAM, `290.51%` peak CPU).
- **`N=10` status:** After decoupling `battery_valid` from pose/comms `alive`
  in the single pre-Part-1 run, all `10/10` pose/comms streams stayed healthy over
  60 s (`RTF = 0.9868`, `2.572 GiB` peak RAM, `715.29%` peak CPU), while PX4
  `BatterySimulator` freezes were still logged on instances `{3, 7}`. `N=5`
  remains the verified Part 1 baseline with `N=10` kept as a scaling experiment.
- **Unverified claims:** `N > 10` (`N=20`, `N=50`), multi-machine swarms, and
  all Part 2–4 research features (`B) communication-loss resilience`, MAPPO,
  PBFT, custom EKF/MPC, ORCA) remain **unverified**.

## Part 1 — Formation System (`N=5` verified baseline)

1. **Hungarian Assignment & Presets (`formation.py`, `assignment.py`):**
   - Presets `grid`, `v`, `circle`, and `line` with configurable `spacing_m`
     (default `2.0 m`) and `scipy.optimize.linear_sum_assignment` on Euclidean
     distance costs, plus runtime preset switching via `/master` parameters.
   - Optimal total cost proven against brute-force `N!` permutations on random
     square and rectangular cases (`test_assignment.py`, `test_formation.py`).
   - **Live `N=5` `grid -> V -> circle` run** (`RTF = 0.9990`, `0` stale samples):
     - `grid_hold`: `truth_error RMS = 0.0503 m` (`p95 = 0.0775 m`, `max = 0.1115 m`), `min_separation_m = 1.8859 m`
     - `transition_to_v` (`3.60 s`, cost `5.584 m`): `min_separation_m = 1.7944 m`
     - `v_hold`: `truth_error RMS = 0.0648 m` (`p95 = 0.0941 m`, `max = 0.1184 m`), `min_separation_m = 1.9092 m`
     - `transition_to_circle` (`3.70 s`, cost `4.369 m`): `min_separation_m = 1.5917 m`
     - `circle_hold`: `truth_error RMS = 0.0502 m` (`p95 = 0.0904 m`, `max = 0.1055 m`), `min_separation_m = 1.8617 m`
   - Evidence: [part1_step1_n5_run.txt](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt), [part1_step1_n5_summary.json](../swarmnet_v2/logs/evidence/part1_step1_n5_summary.json), [part1_step1_phases.json](../swarmnet_v2/logs/evidence/part1_step1_phases.json), [part1_step1_tests.txt](../swarmnet_v2/logs/evidence/part1_step1_tests.txt).
2. **Telemetry Health Monitor & Loss Rebalance (`health_monitor.py`):**
   - Detects both explicit unhealthy `DroneState` flags and silence past the
     stated `stale_timeout_s = 2.5 s` deadline with hysteresis recovery
     (`recovery_hold_s = 0.5 s`), publishing `/swarm/fleet_health` and
     re-filling active preset slots via Hungarian assignment (`test_health_monitor.py`).
   - **Live `N=5` PX4 kill test (`drone_3` / `instance 2` `SIGKILL`, `RTF = 0.9972`):**
     - `follower_3` flipped `alive=False, comms_healthy=False` in **`1.997 s`**
     - `MasterNode` flagged `LOST` in **`2.085 s`** (`<= 2.5 s`) and re-assigned surviving `[1, 2, 4, 5]` in **`2.086 s`** (`cost = 3.307 m`)
     - `post_rebalance_hold` (`4` active drones): `truth_error RMS = 0.0522 m` (`p95 = 0.0799 m`, `max = 0.1030 m`), `min_separation_m = 1.9559 m`, `0` active stale samples (`142` stale samples recorded on killed `drone 3`)
   - Evidence: [part1_step2_n5_run.txt](../swarmnet_v2/logs/evidence/part1_step2_n5_run.txt), [part1_step2_events.json](../swarmnet_v2/logs/evidence/part1_step2_events.json), [part1_step2_n5_summary.json](../swarmnet_v2/logs/evidence/part1_step2_n5_summary.json), [part1_step2_tests.txt](../swarmnet_v2/logs/evidence/part1_step2_tests.txt).
3. **Runtime Minimum-Separation & Velocity-Limit Safety Check (`safety.py`):**
   - Evaluates measured pairwise separations (`min_separation_m = 1.2 m`) and
     speeds (`max_speed_mps`, default `3.0 m/s`), logs every violation as a
     `SAFETY_VIOLATION` warning, and publishes `/swarm/safety_status` (explicitly
     a measured-state monitor, not an ORCA collision-free guarantee; `test_safety.py`).
   - **Live `N=5` deliberate close-approach test (`spacing_m: 2.0 -> 0.85 -> 2.0`, `RTF = 0.9955`):**
     - `calm_hover` (`2.0 m`): `0` violations, `min_separation_m = 1.9585 m`, `truth_error RMS = 0.0585 m`
     - `close_approach` (`0.85 m`, speed limit tightened to `0.60 m/s`): **`561` phase violations (`536` `MIN_SEPARATION`, `25` `VELOCITY_LIMIT`)**, Gazebo `min_separation_m = 0.7482 m` (`SafetyMonitor` recorded `0.7801 m`, `max_speed = 1.3366 m/s`); all `624` cumulative violations logged identically by `master_node`
     - `recovery_hold` (`2.0 m`, speed limit `3.0 m/s`): `0` new violations, `min_separation_m = 1.9868 m`, `truth_error RMS = 0.0570 m`
   - Evidence: [part1_step3_n5_run.txt](../swarmnet_v2/logs/evidence/part1_step3_n5_run.txt), [part1_step3_events.json](../swarmnet_v2/logs/evidence/part1_step3_events.json), [part1_step3_n5_summary.json](../swarmnet_v2/logs/evidence/part1_step3_n5_summary.json), [part1_step3_tests.txt](../swarmnet_v2/logs/evidence/part1_step3_tests.txt).
- **Host test suite:** Verified `121 / 121` passing tests in [part1_step3_tests.txt](../swarmnet_v2/logs/evidence/part1_step3_tests.txt).

## Step 2 result

The native ROS2 image rebuilt with `/usr/share/GeographicLib/geoids/egm96-5.pgm`:
[image build](../swarmnet_v2/logs/evidence/step2_attempt1_build.txt).
Both Python packages now install executables under `lib/<package>` and export
`ament_python`; the message package exports `ament_cmake`.
The container command reported:

```text
Summary: 3 packages finished [13.0s]
swarmnet_master master_node
swarmnet_follower follower_node
EXIT_STATUS: 0
```

The state topic contract is `/swarm/drone_<id>/state`, also corrected in the
PRD/TRD and verifier. Five host naming tests passed:
[tests](../swarmnet_v2/logs/evidence/step2_host_tests.txt).
This gate verifies building and executable discovery, not real telemetry.

## Commit history note

Step 1 changes were committed externally during this repair as `1a14d28`
(`bug_fix`). The requested Step 1 commit command found a clean worktree.
That existing commit was preserved without rewriting history. Subsequent
repair commits use the requested `fix(step N):` prefix.
