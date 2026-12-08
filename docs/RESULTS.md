# SwarmNet v2.0 — Results & Engineering Deliverable

> **Measurement status:** Steps A, B, and D are backed by recorded simulation artifacts under [`swarmnet_v2/logs/evidence/`](../swarmnet_v2/logs/evidence/). Step C (`B) communication-loss resilience`) fault sweeps remain **unverified** pending user approval of [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md).

---

## 1. Environment Table

| Component | Measured / Pinned Value | Source |
| --- | --- | --- |
| **Host Hardware** | Apple M4, `16 GiB` RAM (`17,179,869,184` B) | `sysctl -n machdep.cpu.brand_string hw.memsize` |
| **Host OS & Python** | macOS `27.2.1` (`26B131`), Python `3.11.14` (`./venv/bin/python`) | `sw_vers`, `./venv/bin/python --version` |
| **Docker Engine / VM** | Docker `28.1.1`, `aarch64`, `10` CPUs, `7.65 GiB` (`8,218,034,176` B) VM RAM *(below `10 GiB` target)* | `docker info`, `docker --version` |
| **Container Resource Caps** | `swarmnet_px4`: `2 GiB` RAM / `6.5` CPUs; `swarmnet_ros2`: `3 GiB` RAM / `3.0` CPUs | [`swarmnet_v2/docker-compose.yml`](../swarmnet_v2/docker-compose.yml) |
| **Co-resident Containers** | `olvvi-expance-trracker_new-{postgres,redis,minio}-1` running idle (`~240 MiB` RAM, `~2.5%` CPU total) | `docker stats --no-stream` |
| **PX4 SITL Image** | `swarmnet/px4-sitl:v1.16.0-arm64@sha256:904f450277bc59147303be7cc0ba0006adcc8c14ea20a4c7c5efe13caf0cfeff` | `docker images --digests`, `.env.lock` |
| **ROS2 Nodes Image** | `swarmnet/ros2-nodes:humble-arm64@sha256:17b9b42a77b83155dcc7d6a335a5687a39fedca1061f72f48d1f014514624f7a` | `docker images --digests`, `.env.lock` |
| **Pinned Base Images** | `ubuntu:22.04@sha256:a8fb2ba88181746111cbbe2969826d6546b71226785b196c93d2c3445a25000d`, `ros:humble-ros-base-jammy@sha256:48435c01f2876ff519a0d07edf8dd3ab29a8106c907965c64385a14c76470d6b` | `docker images --digests`, [`REPAIR_REPORT.md`](REPAIR_REPORT.md) |
| **Autopilot & Physics** | PX4 Autopilot `v1.16.0` (`6ea3539157ca358c70a515878b77077af7d4611d`), Gazebo Harmonic `gz-sim8` `8.15.0` | `gz sim --versions`, `git -C /opt/PX4-Autopilot` |
| **ROS2 & Solvers** | ROS2 Humble (`rmw_cyclonedds_cpp` `1.3.5-1jammy.20260907.211615`, `ros-humble-mavros` `2.16.0-1jammy.20260927.163040`), `scipy 1.8.0`, `numpy 1.21.5` | `dpkg-query`, container `python3` |
| **Measured Baseline Commit** | `43aed7b6717bc4e5645ee2cf7f02a8c74ece1f25` (`d97539c` for ROS2/PX4 flight code + `EXPERIMENT_PLAN.md`; `ca609cc`/`43aed7b` added Step D scripts & `N=1,2,5` artifacts) | `git rev-parse HEAD` |

---

## 2. Formation Accuracy & Separation (`N=5` Verified Baseline, Plus `N=2` Reference)

### 2.1 Steady Hover & Formation Transitions (`grid -> v -> circle` at `N=5`)

| Scenario / Phase | `N` | Duration (s) | RTF | `truth_error` RMS (m) | `p95` (m) | `max` (m) | `min_separation_m` (m) | Stale Samples | Evidence |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| **60 s Calm Hover (`N=2`, Step 6)** | 2 | 59.90 | 1.0001 | 0.0496 | 0.0728 | 0.1136 | 1.8880 | 0 | [`step6_n2_hover_summary.json`](../swarmnet_v2/logs/evidence/step6_n2_hover_summary.json) |
| **60 s Calm Hover (`N=5`, Step D)** | 5 | 59.90 | 0.9987 | 0.0397 | 0.0634 | 0.1685 | 1.9029 | 0 | [`step_d_n5_summary.json`](../swarmnet_v2/logs/evidence/step_d_n5_summary.json) |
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

---

## 3. Communication-Loss Fault Resilience (`Step C`) — *Unverified / Pending Plan Approval*

Fault injector and `degraded_safe_loiter` implementation and `n=5` seeded sweeps (`seeds = [101, 202, 303, 404, 505]`) are **not yet implemented or run** pending user approval of [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md).

| Fault Sweep | Independent Variable | Behaviors Compared | Status (`mean ± std`, `p95`, pass rate) |
| --- | --- | --- | --- |
| Coordination Outage (`K=2`) | `T_outage in {0, 2, 4, 8, 12} s` | `hold-last-command` vs `degraded_safe_loiter` | **Unverified** *(awaiting approval of [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md))* |
| Offboard `20 Hz` Drop (`8 s`) | `p_drop in {0, 0.5, 0.8, 0.9, 0.95, 1.0}` | `hold-last-command` vs `degraded_safe_loiter` | **Unverified** *(awaiting approval of [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md))* |

---

## 4. Scaling Experiment (`Step D`: `N = 1, 2, 5, 10`)

Every run started from a full container/process reset via [`clean_sim.sh`](../swarmnet_v2/scripts/clean_sim.sh), staggered takeoff (`--stagger-altitude 1.5`), and a simultaneous `60 s` `metric_collector` (`10 Hz`) + `profile_resources.py` (`1 Hz`) capture. Source summary: [`step_d_scaling_summary.json`](../swarmnet_v2/logs/evidence/step_d_scaling_summary.json).

### 4.1 Scaling Measurements Table

| `N` | Wall / Sim (s) | RTF (`gz_rtf`) | Peak RAM (`px4` + `ros2`) | Mean / Peak Total CPU (`ros2` mean / peak) | Boot+Calib / Takeoff (s) | Startup Failures | Stale Telemetry (Raw / Steady `>=1 s`) | Battery Freezes (`px4` warn / failsafe) | Truth RMS (m) | Min Sep (m) | Status (`All` / `Pose+Comms`) |
| ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | 59.90 / 59.86 | **0.9993** (`0.9752`) | **0.3336 GiB** (`143.4` + `198.7 MiB`) | 122.5% / 142.2% (`42.7%` / `50.3%`) | 11.9 / 11.4 | 0 | **0 / 0** | **0** (`0` / `0`) | 0.0679 | — | **PASS (1/1)** / **PASS (1/1)** |
| **2** | 59.90 / 59.94 | **1.0007** (`0.9789`) | **0.4793 GiB** (`167.5` + `323.8 MiB`) | 166.8% / 192.8% (`60.6%` / `114.0%`) | 19.9 / 16.6 | 0 | **0 / 0** | **0** (`0` / `0`) | 0.0575 | 1.9123 | **PASS (2/2)** / **PASS (2/2)** |
| **5** | 59.90 / 59.82 | **0.9987** (`0.9835`) | **1.0604 GiB** (`242.3` + `843.8 MiB`) | 271.5% / 288.8% (`112.2%` / `126.7%`) | 45.3 / 34.2 | 0 | **0 / 0** | **0** (`0` / `0`) | 0.0397 | 1.9029 | **PASS (5/5)** / **PASS (5/5)** |
| **10** | 59.90 / 59.16 | **0.9877** (`0.9765`) | **2.6496 GiB** (`369.0` + `2345.0 MiB`) | 682.1% / 709.9% (**`304.8%` / `325.2%`**) | 98.1 / 104.8 | 0 *(10/10 hovered)* | **1 / 0** *(1 discovery tick)* | **`600` on Drone `7`** (`1` / `1`) | 0.0525 | 1.8990 | **DEGRADED (9/10)** / **PASS (10/10)** |

### 4.2 Largest Healthy Fleet Size & What Broke Next

- **Largest `N` holding a `60 s` hover with ALL telemetry subsystems healthy (`alive`, `comms_healthy`, and `battery_valid`):** **`N = 5`** (`5/5` hovered, `0` raw & `0` steady stale samples, `0` battery freezes, `RTF = 0.9987`, `1.0604 GiB` peak RAM).
- **Largest `N` holding a `60 s` hover with pose/velocity/comms `alive`:** **`N = 10`** (`10/10` physically hovering, `0` steady stale samples after `1.0 s`, `1` initial DDS discovery tick at `t < 1 s`, `RTF = 0.9877`, `2.6496 GiB` peak RAM).
- **What broke next at `N = 10` (and why no sweep beyond `N = 10` was run):**
  1. **PX4 `BatterySimulator` freeze on Drone `7` (`px4_instance = 6`):** Even with staggered arming and single-instance ULog logging, Drone `7` stopped publishing `battery_status` after arming (`last_age_s = 26.16 s`, `600 / 600` hover ticks with `battery_valid=False`, `Preflight Fail: Battery unhealthy`, and `Failsafe activated` in `vehicle_7.log`). This matches earlier `N=10` failures (`4/10` instances in [`step7_n10_run.txt`](../swarmnet_v2/logs/evidence/step7_n10_run.txt); `2/10` in [`pre_part1_n10_run.txt`](../swarmnet_v2/logs/evidence/pre_part1_n10_run.txt)).
  2. **`swarmnet_ros2` CPU quota & RAM headroom exhaustion:** At `N = 10`, `swarmnet_ros2` averaged **`304.81%` CPU** (`325.23%` peak) against its **`300%` (`3.0` CPU) Compose cap**, while consuming **`2345.0 MiB / 3072 MiB` (`76.3%`)** of its RAM limit and raising boot+takeoff setup time to **`202.9 s`** (`279.5 s` total run wall time). Therefore the headroom gate rejected `N > 10`.

### 4.3 Scaling Graphs

```mermaid
xychart-beta
    title "Peak Container RAM vs Fleet Size N (GiB)"
    x-axis [1, 2, 5, 10]
    y-axis "Peak Total RAM (GiB)" 0 --> 3.0
    bar [0.334, 0.479, 1.060, 2.650]
    line [0.334, 0.479, 1.060, 2.650]
```

```mermaid
xychart-beta
    title "Mean Total & ROS2 Container CPU vs Fleet Size N (%)"
    x-axis [1, 2, 5, 10]
    y-axis "Mean CPU Utilization (%)" 0 --> 750
    bar [122.5, 166.8, 271.5, 682.1]
    line [42.7, 60.6, 112.2, 304.8]
```

```mermaid
xychart-beta
    title "Hover Real-Time Factor (RTF) vs Fleet Size N"
    x-axis [1, 2, 5, 10]
    y-axis "Real-Time Factor" 0.95 --> 1.01
    line [0.9993, 1.0007, 0.9987, 0.9877]
```

```text
Peak Total RAM (GiB) | Mean Total CPU (%)          | ROS2 CPU vs 300% Cap
N=1 :  0.334 [##        ] |  122.5% [###             ] |  42.7% [##              ]
N=2 :  0.479 [###       ] |  166.8% [####            ] |  60.6% [###             ]
N=5 :  1.060 [#######   ] |  271.5% [#######         ] | 112.2% [######          ]
N=10:  2.650 [##################] | 682.1% [#################] | 304.8% [################!] (over 300% cap)
```

---

## 5. Limitations Table

| Limitation / Risk | Observed Impact | Scope / Mitigation |
| --- | --- | --- |
| **PX4 `BatterySimulator` post-arming freeze (`N=10`)** | Stopped `battery_status` updates on `1/10` drones in Step D (`[7]`), `2/10` in pre-Part-1 (`[3, 7]`), `4/10` in Step 7 (`[1, 5, 7, 9]`). | Decoupled `battery_valid` from pose/comms `alive` while logging freezes; root firmware/sim-lockstep cause inside PX4 `v1.16.0` remains open. |
| **`swarmnet_ros2` CPU saturation at `N=10`** | Mean `304.81%` / peak `325.23%` vs `cpus: 3.0` limit (`10` host CPUs total); `2345 MiB / 3072 MiB` RAM used. | Stops verified/scaling sweep at `N=10`; `N > 10` (`N=20, 50`) is **unverified**. |
| **Docker Desktop VM RAM at `7.65 GiB`** | Below requested `10 GiB`; `olvvi-expance-trracker_new-*` containers ran idle (`~240 MiB`). | Leaves `~5 GiB` headroom below VM limit (`N <= 10` peaks at `2.65 GiB`), but precludes multi-container expansion beyond `N=10`. |
| **No collision-avoidance controller** | `SafetyMonitor` measures and logs violations (`561` in `0.85 m` close-approach test) but does not execute ORCA/CBF trajectory repulsion. | Separation relies on formation geometry spacing (`>= 2.0 m`) and Hungarian slot preservation. |
| **Single-seed scaling runs (`Step D`)** | `N = 1, 2, 5, 10` each ran `1 x 60 s` hover (no multi-seed variance bars yet for scaling). | Step C fault sweeps will report `n = 5` seeded repeats (`mean ± std`, `p95`). |
| **Communication-loss resilience (`Step C`)** | Fault injector and `degraded_safe_loiter` have **not** been coded or tested yet. | Explicitly awaiting user approval of [`EXPERIMENT_PLAN.md`](EXPERIMENT_PLAN.md). |
