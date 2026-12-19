# SwarmNet v2.0 — Results & Engineering Deliverable

> **Measurement status:** All baseline formation (`Step B`), communication-loss resilience (`Step C`, `50` coordination + `30` offboard seeded trials), repeated scaling runs (`Step D`, `3x` repeats each for `N = 1, 2, 5, 10`), and extended Map UI/geofence/route/relocation/virtual-no-fly runs (`ext1`, `ext3`, `part_b`, `ext4`) are backed by saved telemetry and summary JSONs under [`swarmnet_v2/logs/evidence/`](../swarmnet_v2/logs/evidence/). Unverified items (`N > 10`, multi-machine flights, active ORCA collision avoidance, live Chrome Wi-Fi-off/OSM layer-switch toggle) are labeled **unverified**.

---

## 1. Environment Table

| Component | Measured / Pinned Value | Source |
| --- | --- | --- |
| **Host Hardware** | Apple M4, `16 GiB` RAM (`17,179,869,184` B) | `sysctl -n machdep.cpu.brand_string hw.memsize` |
| **Host OS & Python** | macOS `27.2.1` (`26B131`), Python `3.11.14` (`./venv/bin/python`) | `sw_vers`, `./venv/bin/python --version` |
| **Docker Engine / VM** | Docker `28.1.1`, `aarch64`, `10` CPUs, `7.65 GiB` (`8,218,034,176` B) VM RAM *(below `10 GiB` target)* | `docker info`, `docker --version` |
| **Container Resource Caps** | `swarmnet_px4`: `2 GiB` RAM / `6.5` CPUs; `swarmnet_ros2`: `3 GiB` RAM / `3.0` CPUs | [`swarmnet_v2/docker-compose.yml`](../swarmnet_v2/docker-compose.yml) |
| **Co-resident Containers** | `olvvi-expance-trracker_new-{postgres,redis,minio}-1` idle (`~240 MiB` RAM, `~2.5%` CPU) during initial Step D; `Exited (0)` during resumed Step C & `3x` Step D repeats | `docker ps -a`, `docker stats --no-stream` |
| **PX4 SITL Image** | `swarmnet/px4-sitl:v1.16.0-arm64@sha256:904f450277bc59147303be7cc0ba0006adcc8c14ea20a4c7c5efe13caf0cfeff` | `docker images --digests`, `.env.lock` |
| **ROS2 Nodes Image** | `swarmnet/ros2-nodes:humble-arm64@sha256:17b9b42a77b83155dcc7d6a335a5687a39fedca1061f72f48d1f014514624f7a` | `docker images --digests`, `.env.lock` |
| **Pinned Base Images** | `ubuntu:22.04@sha256:a8fb2ba88181746111cbbe2969826d6546b71226785b196c93d2c3445a25000d`, `ros:humble-ros-base-jammy@sha256:48435c01f2876ff519a0d07edf8dd3ab29a8106c907965c64385a14c76470d6b` | `docker images --digests`, [`REPAIR_REPORT.md`](REPAIR_REPORT.md) |
| **Autopilot & Physics** | PX4 Autopilot `v1.16.0` (`6ea3539157ca358c70a515878b77077af7d4611d`), Gazebo Harmonic `gz-sim8` `8.15.0` | `gz sim --versions`, `git -C /opt/PX4-Autopilot` |
| **ROS2 & Solvers** | ROS2 Humble (`rmw_cyclonedds_cpp` `1.3.5-1jammy.20260907.211615`, `ros-humble-mavros` `2.16.0-1jammy.20260927.163040`), `scipy 1.8.0`, `numpy 1.21.5` | `dpkg-query`, container `python3` |
| **Measured Commits** | `ebe06b5` (Step C.1 ROS2 fault injector & `degraded_safe_loiter`), `4ad78ac` (Step C.2 pilot), `b7d07d7` (Step C.3 80-run sweeps), `cdd567e` (`3x` Step D sweep), `b422b57` (Movable geofence Step 1), `28a5bbb` (Satellite/offline tile Step 2), `f9dc9a3` (Cornered waypoint routes Step 3), `aed7dd9` / `e7e8df6` / `8f326a5` (Geodesic relocation Part B & C), `e318366` (Virtual no-fly Step 4), `9a8708c` (Arrival prompt `f1`), `4444b8e` / `3ae004c` (Virtual hits `f2`), `50522d7` / `1c2735a` (OSM building obstacles `f3`), `c548b81` (Corridor-aware formation `f4`) | `git log --oneline` |

---

## 2. Formation Accuracy & Separation (`N=5` Verified Baseline, Plus `N=2` Reference)

### 2.1 Steady Hover & Formation Transitions (`grid -> v -> circle` at `N=5`)

| Scenario / Phase | `N` | Duration (s) | RTF | `truth_error` RMS (m) | `p95` (m) | `max` (m) | `min_separation_m` (m) | Stale Samples | Evidence |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| **60 s Calm Hover (`N=2`, Step 6)** | 2 | 59.90 | 1.0001 | 0.0496 | 0.0728 | 0.1136 | 1.8880 | 0 | [`step6_n2_hover_summary.json`](../swarmnet_v2/logs/evidence/step6_n2_hover_summary.json) |
| **60 s Calm Hover (`N=5`, Step D base)** | 5 | 59.90 | 0.9987 | 0.0397 | 0.0634 | 0.1685 | 1.9029 | 0 | [`step_d_n5_summary.json`](../swarmnet_v2/logs/evidence/step_d_n5_summary.json) |
| **Transitions Overall (`grid -> v -> circle`)** | 5 | 39.90 | 0.9990 | 0.2767 | 0.4737 | 1.9220 | 1.5917 | 0 | [`part1_step1_n5_summary.json`](../swarmnet_v2/logs/evidence/part1_step1_n5_summary.json) |
| ↳ `grid_hold` | 5 | 10.00 | — | 0.0503 | 0.0775 | 0.1115 | 1.8859 | 0 | [`part1_step1_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt) |
| ↳ `transition_to_v` *(Hungarian cost `5.584 m`)* | 5 | 3.60 | — | 0.6295 | 1.3238 | 1.9220 | 1.7944 | 0 | [`part1_step1_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt) |
| ↳ `v_hold` | 5 | 9.90 | — | 0.0648 | 0.0941 | 0.1184 | 1.9092 | 0 | [`part1_step1_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt) |
| ↳ `transition_to_circle` *(Hungarian cost `4.369 m`)* | 5 | 3.70 | — | 0.6224 | 1.7820 | 1.9142 | 1.5917 | 0 | [`part1_step1_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt) |
| ↳ `circle_hold` | 5 | 9.90 | — | 0.0502 | 0.0904 | 0.1055 | 1.8617 | 0 | [`part1_step1_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step1_n5_run.txt) |

### 2.2 Fault Loss Rebalance (`HealthMonitor`) & Close-Approach Safety (`SafetyMonitor`) at `N=5`

- **Drone Kill Rebalance (`drone_3` / `instance 2` `SIGKILL`, `RTF = 0.9972`):**
  - `follower_3` flipped `alive=False, comms_healthy=False` in **`1.997 s`**; `MasterNode` declared `LOST` in **`2.085 s`** (`<= 2.5 s` timeout) and Hungarian-rebalanced `[1, 2, 4, 5]` in **`2.086 s`** (`cost = 3.307 m`).
  - Phase metrics ([`part1_step2_events.json`](../swarmnet_v2/logs/evidence/part1_step2_events.json), [`part1_step2_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step2_n5_run.txt)): `pre_loss_hold` RMS `0.0501 m` (`min_sep = 1.9511 m`), `rebalance_transition` RMS `0.5239 m` (`min_sep = 1.9067 m`), `post_rebalance_hold` (`4` active) RMS **`0.0522 m`** (`p95 = 0.0799 m`, `max = 0.1030 m`, `min_sep = 1.9559 m`, `0` active stale samples, `142` killed stale samples). Overall `min_separation_m = 1.1826 m`.
- **Deliberate Close-Approach Safety Trigger (`spacing_m: 2.0 -> 0.85 -> 2.0`, `RTF = 0.9955`):**
  - `calm_hover` (`2.0 m`): `0` violations, `min_sep = 1.9585 m`, RMS `0.0585 m` ([`part1_step3_events.json`](../swarmnet_v2/logs/evidence/part1_step3_events.json), [`part1_step3_n5_run.txt`](../swarmnet_v2/logs/evidence/part1_step3_n5_run.txt)).
  - `close_approach` (`0.85 m`, speed limit tightened to `0.60 m/s`): **`561` phase violations** (`536` `MIN_SEPARATION`, `25` `VELOCITY_LIMIT`), Gazebo `min_sep = 0.7482 m` (`SafetyMonitor` min ever `0.7801 m`, `max_speed = 1.3366 m/s`; `624` cumulative violations == `624` `master_node` logs).
  - `recovery_hold` (`2.0 m`, speed limit `3.0 m/s`): `0` new violations, `min_sep = 1.9868 m`, RMS `0.0570 m`.

### 2.3 Map UI Extensions: Movable Geofence, Satellite/Offline Layers, Waypoint Routes, Relocation & Virtual No-Fly Polygons (`N=5`)

| Scenario / Extension | Duration (s) | RTF (`gz_rtf`) | `truth_error` RMS / p95 / max (m) | `min_separation_m` (m) | Key Outcome & Evidence |
| --- | ---: | ---: | ---: | ---: | --- |
| **Step 1: Movable Geofence** | 69.90 | 0.9987 (`0.9717`) | `1.3759` / `1.5962` / `1.6683` | `1.8910` | Shift `[15.0, -0.0]`, radius `25.0 m`; legs `0.2345 m` / `0.2165 m` centroid arrival err; `0` violations; `409`/rejections on mid-mission, outside-drone, `> ±250 m`, and out-of-fence goals ([`ext1_geofence_verify.json`](../swarmnet_v2/logs/evidence/ext1_geofence_verify.json)). |
| **Step 2: Satellite / Offline Layers** | — | — | — | — | Default Esri World Imagery + swisstopo SWISSIMAGE + OSM + local `/tiles/offline/{z}/{x}/{y}.png` grid fallback (`"verify provider terms before public use"`). HTTP/unit tests pass + live Esri view confirmed; live Chrome Wi-Fi-off / OSM toggle remains **unverified**. |
| **Step 3: 4-Pt Cornered Route** | 64.06 *(flight)* | 1.0005 (`0.9825`) | `1.3413` / `1.4915` / `1.5611` | `1.811` *(corners)* / `1.9053` | `70.753 m` preview (`eta_s=51.9`, `min R=1.243 m @ 0.788 m/s`); `540` corner samples (`max exceedance 0.0002 m/s`); `0.2351 m` centroid err; `0` `MIN_SEPARATION` violations ([`ext3_route_verify.json`](../swarmnet_v2/logs/evidence/ext3_route_verify.json)). |
| **Part B+C: `6,344 km` Relocate + Camera** | 96.00 *(wall)* | 0.6542 (`0.6915`) | `1.5695` / `1.8652` / `1.9662` | `1.7845` *(goal)* / `1.838` *(route)* / `1.8883` | Zurich->Vadodara (`6344.306 km @ 091.9 deg True`) clean restart **`107.67 s`**; live frame round-trip `0.006 m`; `6,344 km` preview `1.6 ms`; relocated `57.347 m` route `0.0714 m` centroid err, `0` violations; Gz camera `640x480` `1.42 fps` (`mean std 23.45`, `0` timeouts); `3/4805` stale ([`part_b_relocate_verify.json`](../swarmnet_v2/logs/evidence/part_b_relocate_verify.json)). |
| **Step 4: Virtual-Only No-Fly Detour** | 69.20 | 0.9992 (`0.9796`) | `1.3722` / `1.5167` / `1.6074` | `1.8573` *(flight)* / `1.9082` | `"Virtual no-fly zones only (no physical Gazebo obstacles)."` Inflation `3.236 m`; detour `75.407 m`; **`min_drone_to_zone_clearance_m = 1.1298 m`**; `0.1825 m` err; `0/3465` stale; `0` violations; `409`/rejections for `> ±250 m`, drone overlap, no-path, goal-inside, and mid-mission edits ([`ext4_nofly_verify.json`](../swarmnet_v2/logs/evidence/ext4_nofly_verify.json)). |

---

## 3. Step C — Communication-Loss Fault Resilience (`N=5`, `n=5` Seeds `[101, 202, 303, 404, 505]`)

Protocol follows [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md) (`grid_width=3`, `spacing_m=2.0`, `altitude_m=2.5`, `K=2` faulted drones selected deterministically from `seed`, `25.0 s` post-fault recovery horizon, `clean_sim.sh` reset before every trial).

### 3.1 Coordination Outage Sweep (`T_outage` during `grid -> circle` Transition, 50 Runs)

Evidence: [`step_c3_coord_all_summary.json`](../swarmnet_v2/logs/evidence/step_c3_coord_all_summary.json), [`step_c3_coord_hold_run.txt`](../swarmnet_v2/logs/evidence/step_c3_coord_hold_run.txt), [`step_c3_coord_degraded_run.txt`](../swarmnet_v2/logs/evidence/step_c3_coord_degraded_run.txt). All stats reported as `mean ± std (p95)` across 5 seeds.

| Behavior | `T_outage` (s) | Pass (`n=5`) | Recovery (`n=5`) | Min Separation (m) | `<1.20 m` Exp. (s) | Fault RMS Error (m) | Recovery RMS Error (m) | Recovery Time (s) | Offboard Uptime (%) | Failure Reasons |
| --- | ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | --- |
| **`hold_last_command`** | **0.0** | **5/5** (`100%`) | 5/5 | `1.596 ± 0.121` (`1.727`) | `0.00 ± 0.00` | — | `0.239 ± 0.007` (`0.248`) | `1.778 ± 0.053` (`1.816`) | `100.0 ± 0.0` | — |
| **`hold_last_command`** | **2.0** | **4/5** (`80%`) | 5/5 | `0.913 ± 0.180` (`1.063`) | `1.50 ± 0.49` | `0.982 ± 0.041` (`1.015`) | `0.193 ± 0.025` (`0.221`) | `2.035 ± 0.334` (`2.401`) | `100.0 ± 0.0` | `1x` `<0.70 m` breach (`min 0.680 m`) |
| **`hold_last_command`** | **4.0** | **4/5** (`80%`) | 5/5 | `0.735 ± 0.262` (`0.929`) | `2.66 ± 0.68` | `0.987 ± 0.085` (`1.074`) | `0.263 ± 0.076` (`0.368`) | `2.838 ± 2.161` (`5.758`) | `100.0 ± 0.0` | `1x` `<0.70 m` breach (`min 0.292 m`) |
| **`hold_last_command`** | **8.0** | **3/5** (`60%`) | 5/5 | `0.724 ± 0.281` (`0.957`) | `5.76 ± 0.96` | `2.176 ± 2.343` (`5.402`) | `0.602 ± 0.841` (`1.738`) | `4.092 ± 4.620` (`10.432`) | `100.0 ± 0.0` | `2x` `<0.70 m` breach (`min 0.404 m`, `s303` `26.41 m` knockback) |
| **`hold_last_command`** | **12.0** | **2/5** (`40%`) | 5/5 | `0.655 ± 0.298` (`0.988`) | `10.22 ± 0.53` | `0.890 ± 0.258` (`1.197`) | `0.216 ± 0.040` (`0.256`) | `1.777 ± 0.235` (`2.049`) | `100.0 ± 0.0` | `3x` `<0.70 m` breach (`min 0.298 m`) |
| **`degraded_safe_loiter`** | **0.0** | **5/5** (`100%`) | 5/5 | `1.677 ± 0.112` (`1.758`) | `0.00 ± 0.00` | — | `0.244 ± 0.003` (`0.247`) | `1.804 ± 0.087` (`1.883`) | `100.0 ± 0.0` | — |
| **`degraded_safe_loiter`** | **2.0** | **3/5** (`60%`) | 5/5 | `1.163 ± 0.295` (`1.555`) | `0.70 ± 0.68` | `1.025 ± 0.014` (`1.041`) | `0.388 ± 0.043` (`0.425`) | `4.445 ± 0.387` (`4.873`) | `100.0 ± 0.0` | `2x` persistent `<1.20 m` (`1.3–1.4 s`, `min 0.896 m`) |
| **`degraded_safe_loiter`** | **4.0** | **5/5** (`100%`) | 5/5 | `1.323 ± 0.239` (`1.643`) | `0.20 ± 0.35` | `1.160 ± 0.077` (`1.265`) | `0.395 ± 0.039` (`0.441`) | `4.069 ± 0.125` (`4.215`) | `100.0 ± 0.0` | — *(worst single seed `1.104 m`)* |
| **`degraded_safe_loiter`** | **8.0** | **4/5** (`80%`) | 5/5 | `1.155 ± 0.194` (`1.322`) | `0.38 ± 0.46` | `1.183 ± 0.080` (`1.266`) | `0.446 ± 0.089` (`0.562`) | `4.170 ± 0.213` (`4.433`) | `100.0 ± 0.0` | `1x` persistent `<1.20 m` (`1.1 s`, `min 0.831 m`) |
| **`degraded_safe_loiter`** | **12.0** | **5/5** (`100%`) | 5/5 | `1.125 ± 0.162` (`1.240`) | `0.40 ± 0.41` | `1.219 ± 0.103` (`1.356`) | `0.444 ± 0.093` (`0.563`) | `4.181 ± 0.186` (`4.398`) | `100.0 ± 0.0` | — *(worst single seed `0.846 m`)* |

- **Coordination failure boundaries:** Both behaviors first dropped below `5/5` at **`T_outage = 2.0 s`**, but for **fundamentally different severity reasons**:
  - `hold_last_command` degraded steadily from `4/5 -> 4/5 -> 3/5 -> 2/5` (`40%`) at `12.0 s`, suffering **`7` severe breaches `< 0.70 m`** (worst `0.292 m`, including a Gazebo `26.41 m` collision knockback on seed `303` at `8.0 s`) and `10.22 s` mean `< 1.20 m` exposure at `12.0 s`.
  - `degraded_safe_loiter` recorded **`0 / 25` severe breaches `< 0.70 m`** (global worst separation across all 25 runs: `0.831 m`), cut `12.0 s` exposure `< 1.20 m` by **`96%`** (`10.22 s -> 0.40 s`), and raised `4–12 s` pass rates to **`14 / 15` (`93.3%`)**.

### 3.2 Offboard `20 Hz` Setpoint Drop-Rate Sweep (`8.0 s` Window, 30 Runs)

Because pure `offboard` TX packet drops do not interrupt `/swarm/desired_formation` heartbeats (`desired_age_s <= 1.0 s < 1.5 s`), `degraded_safe_loiter` does not trigger (`degraded_entries == 0` identically to `hold_last_command`); therefore the 6-level × 5-seed boundary sweep was run once under `hold_last_command` ([`step_c3_offboard_summary.json`](../swarmnet_v2/logs/evidence/step_c3_offboard_summary.json), [`step_c3_offboard_hold_run.txt`](../swarmnet_v2/logs/evidence/step_c3_offboard_hold_run.txt), [`step_c3_offboard_hold_resume_run.txt`](../swarmnet_v2/logs/evidence/step_c3_offboard_hold_resume_run.txt)).

| `p_drop` | Drops Observed | Pass (`n=5`) | Recovery (`n=5`) | Offboard Uptime (%) | Fault RMS Error (m) | Recovery RMS Error (m) | Recovery Time (s) | Min Separation (m) | Failure Reasons |
| ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | --- |
| **0.00** | `0.0 ± 0.0` | **5/5** (`100%`) | 5/5 | `100.00 ± 0.00` (`100.0`) | `0.063 ± 0.008` (`0.073`) | `0.061 ± 0.014` (`0.077`) | `0.039 ± 0.025` (`0.071`) | `1.915 ± 0.023` | — |
| **0.50** | `165.8 ± 9.0` | **5/5** (`100%`) | 5/5 | `100.00 ± 0.00` (`100.0`) | `0.051 ± 0.006` (`0.057`) | `0.055 ± 0.006` (`0.063`) | `0.035 ± 0.025` (`0.064`) | `1.919 ± 0.016` | — |
| **0.80** | `264.2 ± 10.4` | **4/5** (`80%`) | 5/5 | `99.39 ± 1.36` (`100.0`) | `0.050 ± 0.010` (`0.063`) | `0.049 ± 0.005` (`0.055`) | `0.048 ± 0.033` (`0.087`) | `1.915 ± 0.017` | `1x` `OFFBOARD` loss (`uptime 96.97%`) |
| **0.90** | `299.0 ± 6.9` | **0/5** (`0%`) | 5/5 | `95.09 ± 2.66` (`97.0`) | `0.211 ± 0.173` (`0.443`) | `0.067 ± 0.033` (`0.113`) | `0.484 ± 0.638` (`1.360`) | `1.927 ± 0.013` | `5x` `OFFBOARD` dropout (to `POSCTL`) |
| **0.95** | `314.2 ± 4.3` | **0/5** (`0%`) | **4/5** (`80%`) | `71.82 ± 37.01` (`92.4`) | `0.652 ± 0.216` (`0.894`) | `0.372 ± 0.429` (`0.960`) | `2.206 ± 1.180` (`3.578`) *(n=4)* | `1.924 ± 0.023` | `5x` dropout, `1x` recovery timeout (`uptime 6.06%`) |
| **1.00** | `332.0 ± 0.0` | **0/5** (`0%`) | **0/5** (`0%`) | `4.49 ± 0.39` (`4.9`) | `1.212 ± 0.001` (`1.214`) | `1.591 ± 0.001` (`1.592`) | *censored (`>25 s`)* | `1.933 ± 0.036` | `5x` `AUTO.LAND` failsafe (`0/5` recovery) |

- **Empirical offboard failure boundary:** **`p_drop = 0.80`** (`4/5` pass; sharp collapse to **`0/5` pass at `p_drop >= 0.90`**, slightly below the hypothesized `0.90–0.95` threshold because `>= 10` consecutive drops within an `8 s` / `160`-tick Bernoulli stream triggers PX4 `COM_OF_LOSS_T ~0.5 s`).

### 3.3 Negative Results & Failure Modes (Honest Assessment)

1. **`degraded_safe_loiter` underperformed baseline on short `2.0 s` outages (`60%` vs `80%` pass, `2.2x` recovery delay):** When restoration occurs shortly after the `1.5 s` trigger, faulted drones climbed unnecessarily (`fault_truth_rms_m = 1.025 m`, `recovery_time_s = 4.445 ± 0.387 s` vs `2.035 ± 0.334 s`).
2. **Vertical descent at pre-outage `locked_xy` causes transient `< 1.20 m` conflicts:** Holding pre-fault `grid` XY while descending from `4.0 m -> 2.5 m` (for `drones 2/4/5`, whose `grid` slots lie `0.78–1.08 m` horizontally from `circle` slots) caused `3` `DEGRADED_PERSISTENT_SEPARATION` (`1.1–1.4 s < 1.20 m`, min `0.831 m`) failures across `2.0 s` and `8.0 s` runs (`1` case on `8 s`, `2` on `2 s`). Moving laterally to target XY overhead at `z = 4.0 m` *before* descending would avoid this, and was left un-tuned to keep `EXPERIMENT_PLAN.md` fixed.
3. **Unrecoverable PX4 failsafe landing at `p_drop >= 0.95`:** At `p_drop = 0.95` (`1/5` seeds, `6.06%` uptime) and `1.00` (`5/5` seeds, `4.49%` uptime), PX4 transitioned through `POSCTL` into `AUTO.LAND` failsafe and settled on the ground (`2.517 m` error), never auto-recovering `OFFBOARD` when `20 Hz` resumed.

### 3.4 Fault Resilience Curves

```mermaid
xychart-beta
    title "Coordination Outage Pass Rate vs Duration T_outage (%)"
    x-axis [0, 2, 4, 8, 12]
    y-axis "Pass Rate (%)" 0 --> 105
    bar [100, 80, 80, 60, 40]
    line [100, 60, 100, 80, 100]
```
*(Bars = `hold_last_command`, Line = `degraded_safe_loiter`)*

```mermaid
xychart-beta
    title "Offboard Pass Rate & Uptime vs Bernoulli Drop Rate p_drop (%)"
    x-axis ["0.0", "0.50", "0.80", "0.90", "0.95", "1.0"]
    y-axis "Percentage (%)" 0 --> 105
    bar [100, 100, 80, 0, 0, 0]
    line [100, 100, 99.4, 95.1, 71.8, 4.5]
```
*(Bars = Pass Rate `%`, Line = Mean `offboard_uptime_pct` `%`)*

---

## 4. Step D — Repeated Fleet Scaling Experiment (`N = 1, 2, 5, 10`, `3x` Repeats Each)

Every run started from [`clean_sim.sh`](../swarmnet_v2/scripts/clean_sim.sh) with `--stagger-altitude 1.5` and simultaneous `60 s` `metric_collector` (`10 Hz`) + `profile_resources.py` (`1 Hz`). Repeated (`n=3` per `N`, prefixes `step_d_v_r{1..3}`) summary: [`step_d_repeats_summary.json`](../swarmnet_v2/logs/evidence/step_d_repeats_summary.json), [`step_d_repeats_run.txt`](../swarmnet_v2/logs/evidence/step_d_repeats_run.txt). (Initial single-run Step D baseline remains in [`step_d_scaling_summary.json`](../swarmnet_v2/logs/evidence/step_d_scaling_summary.json).)

### 4.1 Repeated Scaling Table (`n = 3` per `N`, `mean ± std (p95)`)

| `N` | RTF (`gz_rtf`) | Peak RAM (GiB) [`px4` / `ros2` MiB] | Mean CPU (%) / Peak CPU (%) | `ros2` CPU Mean / Peak (%) | Boot+Calib / Takeoff (s) | Startup Failures | Stale (Raw / Steady) | Battery Freezes (`runs affected`) | Truth RMS (m) | Min Sep (m) | Healthy (`All` / `Pose+Comms`) |
| ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | `0.9984 ± 0.0006` (`0.9989`) | `0.3352 ± 0.0030` (`0.3382`) [`143.3` / `200.5`] | `124.8 ± 0.7` / `154.2 ± 20.4` | `46.7 ± 0.4` / `70.3 ± 29.2` | `12.1 ± 0.1` / `11.5 ± 0.1` | `0 / 3` | `0.0 ± 0.0` / `0` | `0.0` (`[] x 3`) | `0.0500 ± 0.0088` | — | **3/3** / **3/3** |
| **2** | `1.0004 ± 0.0011` (`1.0011`) | `0.4787 ± 0.0019` (`0.4805`) [`168.5` / `322.1`] | `165.6 ± 4.9` / `190.5 ± 22.6` | `62.2 ± 2.9` / `90.0 ± 24.3` | `20.0 ± 0.1` / `16.6 ± 0.2` | `0 / 3` | `0.0 ± 0.0` / `0` | `0.0` (`[] x 3`) | `0.0534 ± 0.0079` | `1.9436 ± 0.0054` | **3/3** / **3/3** |
| **5** | `0.9987 ± 0.0002` (`0.9989`) | `1.0696 ± 0.0064` (`1.0759`) [`242.2` / `853.4`] | `271.4 ± 4.0` / `323.8 ± 36.0` | `113.6 ± 2.8` / `165.4 ± 37.8` | `44.7 ± 0.6` / `33.8 ± 0.6` | `0 / 3` | `1.0 ± 0.0` / `0` | `0.0` (`[] x 3`) | `0.0486 ± 0.0009` | `1.8966 ± 0.0081` | **3/3** / **3/3** |
| **10** | `0.9944 ± 0.0016` (`0.9955`) | `2.6244 ± 0.0145` (`2.6333`) [`369.7` / `2318.0`] | `680.7 ± 3.6` / `703.2 ± 1.2` | **`304.6 ± 4.9`** / **`320.4 ± 4.5`** | `117.3 ± 7.1` / `83.5 ± 6.4` | `0 / 3` *(30/30 hovered)* | `2.7 ± 2.1` / `0` | **`799.3 ± 692.2`** (`[], [2,3], [6,7]`) | `0.0562 ± 0.0068` | `1.9012 ± 0.0069` | **`1/3`** / **3/3** |

### 4.2 Largest Healthy Fleet Size & What Broke Next

- **Largest `N` holding a `60 s` hover with ALL telemetry subsystems healthy across all `3` repeats:** **`N = 5`** (`3/3` repeats, `0` steady stale samples, `0` battery freezes, `RTF = 0.9987 ± 0.0002`, `1.0696 ± 0.0064 GiB` peak RAM).
- **Largest `N` holding a `60 s` hover with pose/velocity/comms `alive`:** **`N = 10`** (`3/3` repeats, `0` steady stale samples after `1.0 s`, `RTF = 0.9944 ± 0.0016`, `2.6244 ± 0.0145 GiB` peak RAM).
- **What broke next at `N = 10` (blocking `N > 10`):**
  1. **Intermittent PX4 `BatterySimulator` freezes (`2/3` repeats affected at `N=10`):** Repeat 1 froze `0` drones (`raw_stale=1`), Repeat 2 froze drones `[2, 3]` (`1200` ticks), Repeat 3 froze drones `[6, 7]` (`1198` ticks), bringing all-subsystem reliability down to **`1 / 3` (`33.3%`)** (`mean = 799.3 ± 692.2`, `p95 = 1199.8` frozen samples). (In the longer `80`-run Step C `N=5` suite, `16 / 80` runs also logged a single-drone `BatterySimulator` freeze; Step A's `battery_valid` decoupling prevented spurious `LOST` triggers across all `16` runs.)
  2. **`swarmnet_ros2` CPU quota & RAM headroom exhaustion:** `swarmnet_ros2` averaged **`304.55 ± 4.89%` CPU** (`320.40 ± 4.51%` peak) against its `300%` (`3.0` CPU) Compose cap while consuming **`2318 ± 14.8 MiB / 3072 MiB` (`75.5%`)** of its memory limit and requiring `200.8 s` total boot+takeoff wall time. `N > 10` remains **unverified**.

### 4.3 Scaling Graphs (`n = 3` Mean Values)

```mermaid
xychart-beta
    title "Mean Peak RAM vs Fleet Size N (GiB, n=3)"
    x-axis [1, 2, 5, 10]
    y-axis "Peak Total RAM (GiB)" 0 --> 3.0
    bar [0.335, 0.479, 1.070, 2.624]
    line [0.335, 0.479, 1.070, 2.624]
```

```mermaid
xychart-beta
    title "Mean Total & ROS2 Container CPU vs Fleet Size N (%, n=3)"
    x-axis [1, 2, 5, 10]
    y-axis "Mean CPU Utilization (%)" 0 --> 750
    bar [124.8, 165.6, 271.4, 680.7]
    line [46.7, 62.2, 113.6, 304.6]
```

```mermaid
xychart-beta
    title "Hover Real-Time Factor (RTF) vs Fleet Size N (n=3)"
    x-axis [1, 2, 5, 10]
    y-axis "Real-Time Factor" 0.98 --> 1.01
    line [0.9984, 1.0004, 0.9987, 0.9944]
```

```text
3x Mean ± Std Summary
N=1 : RAM 0.335±0.003 GiB | CPU 124.8±0.7% (ROS2  46.7±0.4%) | RTF 0.9984±0.0006 | All-Healthy 3/3
N=2 : RAM 0.479±0.002 GiB | CPU 165.6±4.9% (ROS2  62.2±2.9%) | RTF 1.0004±0.0011 | All-Healthy 3/3
N=5 : RAM 1.070±0.006 GiB | CPU 271.4±4.0% (ROS2 113.6±2.8%) | RTF 0.9987±0.0002 | All-Healthy 3/3
N=10: RAM 2.624±0.015 GiB | CPU 680.7±3.6% (ROS2 304.6±4.9%) | RTF 0.9944±0.0016 | All-Healthy 1/3 (Pose 3/3)
```

---

## 5. Limitations Table

| Limitation / Risk | Observed Impact | Scope / Mitigation |
| --- | --- | --- |
| **PX4 `BatterySimulator` post-arming freeze** | Occurred in `2/3` `N=10` Step D repeats (`[2,3]`, `[6,7]`) and `16/80` Step C `N=5` trials (`0/4` in Step D `N=5` runs). | `battery_valid` decoupled from pose/comms `alive`; root PX4 `v1.16.0` lockstep cause remains open. |
| **`swarmnet_ros2` CPU saturation at `N=10`** | Mean `304.55 ± 4.89%` (`320.40 ± 4.51%` peak) vs `cpus: 3.0` limit; `2318 MiB / 3072 MiB` RAM used. | Precludes safe expansion; `N > 10` (`N=20, 50`) is **unverified**. |
| **`degraded_safe_loiter` `locked_xy` descent overlap & short-outage penalty** | Caused `3/25` persistent `<1.20 m` failures (`min 0.831 m`) during vertical descent over nearby `circle` slots and slower `~4.1–4.4 s` recovery on `2 s` outages. | Un-tuned to preserve approved [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md) behavior; overhead XY transit before descent is recommended future work. |
| **`offboard` sweep evaluated under `hold_last_command` only** | Only `hold_last_command` was run for all `30` `p_drop` trials (`degraded_safe_loiter` does not trigger when `/swarm/desired_formation` stays intact). | Clearly scoped; running separate `30` `degraded_safe_loiter` TX-drop trials would duplicate `degraded_entries == 0` unless coupled with coordination loss. |
| **Docker Desktop VM RAM at `7.65 GiB`** | Below requested `10 GiB` VM allocation. | Sufficient for `N <= 10` (`2.62 GiB` peak), insufficient headroom for higher `N` or multi-host ROS2 isolation. |
| **Simulated SITL / no active ORCA repulsion** | Headless Gazebo Harmonic without external wind gusts or real radio interference; `SafetyMonitor` logs breaches without active collision avoidance. | Formation separation relies on `>= 2.0 m` spacing, Hungarian assignment, and `DEGRADED` `+1.5 m` altitude deconfliction. |
| **Software-rendered Gazebo camera (`Ogre2`/`llvmpipe`)** | Limited to **one camera drone at ~`0.8` real time** (`gz_rtf = 0.812–0.831` during startup/probe and `0.945–0.975` during hover at `640x480`, `5 Hz`, shadows off; `+42–44%` `px4` CPU and `+0.46–0.48 GiB` RAM vs no-camera Step 4 baseline; stock `1280x960 @ 30 Hz` with shadows drops `N=5` Gazebo RTF to `0.0087`). | Do not combine Gazebo camera runs with scaling (`N > 5`) or sweep runs; Step 5 `N=5` live verification passed ([`step5_gz_camera_verify.txt`](../swarmnet_v2/logs/evidence/step5_gz_camera_verify.txt): `time_to_first_frame=3.018s`, `timeouts=0`, `34` `640x480` frames @ `1.99 fps`, `min_pixel_std=14.14`, `0` MAVROS respawns, `min_sep=1.758m`). |
| **Flat Gazebo ground plane (`±250 m`) & global relocation restart** | Gazebo physics ground plane extends only `±250 m` around the active home origin, so far map clicks cannot be flown without moving world origin. | Relocation requires a clean PX4+Gazebo restart (**`107.67 s`** measured for `Zurich -> Vadodara, 6344.3 km`, achieving `0.006 m` live round-trip error); routes/fences/zones outside `±250 m` return explicit geodesic guidance and relocation prompts (`1.6 ms` route short-circuit). |
| **Satellite tile terms & offline live Chrome toggle** | Esri World Imagery (default satellite) and swisstopo SWISSIMAGE depend on external hosts and licensing rules (**"verify provider terms before public use"**). | Local vendored Leaflet `1.9.4` + `/tiles/offline/{z}/{x}/{y}.png` grid fallback verified via HTTP/unit tests; live Chrome Wi-Fi-off / layer-toggle browser verification remains **unverified**. |
| **Virtual-only no-fly polygons** | Polygons restrict route planning and goal validation in software only (**"Virtual no-fly zones only (no physical Gazebo obstacles)."**). | Inflated outward by `formation_radius_m + safety_margin_m` (`3.236 m` at `N=5` `grid`) with per-drone/slot interior checks (`min_drone_to_zone_clearance_m = 1.1298 m` measured live). |
| **Virtual hits ("CRASHED" state)** | Hits against buildings/no-fly polygons (`0.35 m` radius) or drones (`0.70 m` collision distance) are **virtual only — nothing physical happens in Gazebo** and vehicles continue normal flight (`hit_detector` logs events and badges UI markers). | Tested live via HTTP API + Gazebo run ([`f2_virtual_hits_verify.json`](../swarmnet_v2/logs/evidence/f2_virtual_hits_verify.json)); live Chrome rendering of red flash / burst animation remains **unverified** (Chrome remote debugging unavailable). |
| **Container Overpass access (`OSM Buildings`)** | Outbound `https://overpass-api.de/api/interpreter` requests from inside `swarmnet_ros2` timed out (`15 s` & `25 s` TLS read timeouts). | Runtime loader checks per-location disk cache and falls back to bundled Zürich fixture [`osm_zurich_buildings_fixture.json`](../swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/fixtures/osm_zurich_buildings_fixture.json) with ODbL attribution; relocated locations without cache report empty `fixture_unavailable` honestly. |

---

## 6. Map Navigation Extensions (`N=5` Live Verified: Arrival Prompt, Virtual Hits, OSM Buildings, Corridor Formation)

All four features were verified cleanly on live `N=5` PX4 + Gazebo (`spacing = 2.0 m`, `altitude = 2.5 m`) starting from `clean_sim.sh` with `>= 60 s` collector windows and zero post-warmup stale samples (`320` host unit tests passing).

| Feature Step | Duration (s) | RTF (`gz_rtf`) | Min Sep (m) | `MIN_SEPARATION` Violations | Key Measured Result | Evidence |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| **1. Arrival Prompt** | 70.40 | 0.9979 (`0.9776`) | 1.9202 | 0 | Leg 1 `(16, 0)` err `0.2960 m`; `12.0 s` hold unanswered (`ARRIVED`, `0.2085 m`); chained `(16, 16)` err `0.4363 m`; return home `0.1673 m`; `finish -> IDLE`. | [`f1_arrival_verify.json`](../swarmnet_v2/logs/evidence/f1_arrival_verify.json) |
| **2. Virtual Hits** | 68.10 | 0.9974 (`0.9754`) | 1.4182 | 0 | Demo hit `D2 HIT building (Demo Building)`; reset cleared `0`; param update `0.45/0.85 -> 0.35/0.70`; real hit `D2 HIT no-fly (Virtual Wall)` (`0.3002 m < 0.35 m`) with `5/5` drones still airborne/healthy. *(Virtual only — nothing physical happens in Gazebo.)* | [`f2_virtual_hits_verify.json`](../swarmnet_v2/logs/evidence/f2_virtual_hits_verify.json) |
| **3. OSM Buildings** | 65.30 | 0.9996 (`0.9857`) | 1.9072 | 0 | Overpass timed out -> bundled fixture (`8` buildings, `3` unknown-height blocking, `1` fly-under); goal inside `Irchel Lab Annex` rejected; detour `38.25 m` arrived at `(34, 0)` (`0.1768 m` err, `0` hits); fly-over ON at `5.5 m` allowed `1` roof over while all `3` unknown heights still blocked. | [`f3_osm_buildings_verify.json`](../swarmnet_v2/logs/evidence/f3_osm_buildings_verify.json) |
| **4. Corridor Formation** | 96.40 | 0.9993 (`0.9837`) | 1.3791 | 0 | `min_single_file = 2.50 m`; squeezed `grid -> column` (`1.70 m` spacing, `0.675 m/s`) across **`3.0 m`** gap (`sync_min_sep = 1.4484 m`, in-gap lat RMS `0.0145 m` / max `0.0396 m`, arrival err `0.2086 m`) & **`2.6 m`** gap (`sync_min_sep = 1.5306 m`, in-gap lat RMS `0.0168 m` / max `0.0461 m`, arrival err `0.2020 m`), restoring `grid` after tail clearance + `1.5 s` hysteresis; **`1.5 m`** gap stopped safely at `center=(5.0625, 0.0)`, `front_x = 8.238 m` (`< 10.0 m`) in `PAUSED_CORRIDOR` (`stop & ask`), cancelled cleanly (`0` total violations, `0` virtual hits). | [`f4_corridor_verify.json`](../swarmnet_v2/logs/evidence/f4_corridor_verify.json) |

> **Corridor Lateral Error vs Threshold Note:** Measured lateral error inside the `3.0 m` and `2.6 m` corridor throats remained **`0.0145–0.0168 m` RMS** (`0.0396–0.0461 m` max). `min_single_file_m = 2.50 m` was kept as the conservative default threshold (allowing safe runtime tuning via `corridor_min_single_file_m` once the envelope is established).

---

## 7. Map UI Controls & Speed Calibration (`N=5` Live Verified)

### Step 1: Formation Spacing Control (`N=5` `grid`, smooth `0.5 m/s` ramp, `0.40` motion slowdown)
Verified cleanly from `clean_sim.sh` in [`step1_spacing_verify.json`](../swarmnet_v2/logs/evidence/step1_spacing_verify.json): `142.20 s` window, `real_time_factor = 0.9995`, `0` post-warmup stale samples, `min_separation_m = 1.4300 m` (`>= 1.2 m`), `0` `MIN_SEPARATION` violations, motion slowdown `1.35 -> 0.60 -> 1.338 m/s` during in-flight ramp, and formation RMS **`0.0238 m` @ `1.5 m`**, **`0.0311 m` @ `2.0 m`**, and **`0.0260 m` @ `3.0 m`**.

### Step 2: Shared Speed Control Sweep (`N=5`, `2.0 m` `grid`, `57.096 m` `90+135 deg` cornered route, `max_speed_mps = 3.0 m/s`)
Verified cleanly from `clean_sim.sh` in [`step2_speed_sweep.json`](../swarmnet_v2/logs/evidence/step2_speed_sweep.json) (`mean_gz_rtf = 0.9864`, `real_time_factor = 0.9995`, `0` stale samples, overall `min_separation_m = 1.5832 m`):

| Target Speed (`m/s`) | Duration (`s`) | Formation RMS / p95 / Max (`m`) | Min Sep Sync (`m`) | Cmd Max (`m/s`) | Actual Fleet Mean / Max (`m/s`) | Arrival Err (`m`) | `MIN_SEP` / `VEL_LIMIT` Violations |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `0.5` | 115.21 | 0.5733 / 0.6241 / 0.6659 | 1.9148 | 0.500 | 0.494 / 0.536 | 0.2272 | `0` / `0` |
| `1.0` | 62.43 | 1.0516 / 1.1632 / 1.2411 | 1.8940 | 1.000 | 0.910 / 1.008 | 0.2294 | `0` / `0` |
| `1.5` | 51.83 | 1.2771 / 1.4373 / 1.5003 | 1.8590 | 1.425 | 1.098 / 1.253 | 0.2326 | `0` / `0` |
| `2.0` | 47.13 | 1.4111 / 1.6224 / 1.7097 | 1.8451 | 1.618 | 1.210 / 1.404 | 0.2412 | `0` / `0` |
| `3.0` | 42.63 | 1.5803 / 1.8619 / 1.9995 | 1.8676 | 1.838 | 1.338 / 1.614 | 0.2289 | `0` / `0` |

- **Dynamic & Lead-Mode Checks:** Live `0.0 m/s` pause (`0.0 m/s` held in `MOVING`) -> `2.5 m/s` resume -> mid-corner reduction (`1.1932 -> 0.9 m/s` inside `1.225 m/s` corner cap) arrived with `0` safety violations; lead-drone shared slider (`1.4 m/s` target -> `1.277 m/s` cmd / `1.472 m/s` actual peak) and HTTP bounds rejections (`-0.5 -> 400`, `3.5 -> 409`) passed.
- **Recommended Safe Maximum Speed (`1.5 m/s`):** Labeled in UI/master as `measured 2026-12-19 (N=5, 2.0 m grid, 57.1 m 90+135 deg cornered route)` — at `<= 1.5 m/s`, `formation_max_m <= 1.5003 m` remains safely below the `2.5 m` error-pause limit with `>= 1.859 m` sync separation, whereas higher targets (`2.0–3.0 m/s`) trigger virtual-leader error slowdown (`max_err = 1.71–2.00 m`) without increasing steady corner-route cruise proportionally.
