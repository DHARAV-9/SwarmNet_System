# Experiment Plan — Communication-Loss Resilience (`N=5` Baseline)

- **Extension selected:** `B) communication-loss resilience`
- **Baseline fleet:** `N=5` (`grid_width=3`, `spacing_m=2.0`, `altitude_m=2.5`, PX4 `v1.16.0` native EKF2 + position controller, Gazebo Harmonic `gz-sim8`, ROS2 Humble + MAVROS2). `N=10` remains a separate scaling experiment; `N > 10` is unverified.
- **Status:** **Plan awaiting user approval before fault-injector or behavior implementation.**

---

## 1. System Links Under Study

| Link | Topic / Path | Rate | Role |
| --- | --- | --- | --- |
| **Coordination downstream** | `/swarm/desired_formation` (`master` -> `follower_1..5`) | `1 Hz` periodic + event updates | Sends world-ENU slot assignments (`grid -> circle`) |
| **Coordination upstream** | `/swarm/drone_<id>/state` (`follower_<id>` -> `master`) | `10 Hz` | Feeds `HealthMonitor` (`stale_timeout_s=2.5 s`) & `SafetyMonitor` |
| **Offboard control link** | `/drone_<id>/mavros/bridge/setpoint_position/local` (`follower_<id>` -> PX4) | `20 Hz` | Keeps PX4 in `OFFBOARD` tracking local ENU target |

---

## 2. Hypotheses

1. **H1 (Coordination Outage During `grid -> circle` Transition):**
   When `K=2` drones experience a symmetric bidirectional coordination outage (`/swarm/desired_formation` and `/swarm/drone_<id>/state` dropped) longer than `HealthMonitor.stale_timeout_s = 2.5 s` during a `grid -> circle` transition:
   - **Baseline (`hold-last-command`)** keeps the isolated drones hovering at their pre-outage `grid` coordinates in the shared `z = 2.5 m` plane while `MasterNode` declares them `LOST` and re-assigns the surviving `N - K = 3` drones across the workspace, increasing close-approach risk (`min_separation_m < 1.20 m` / `SAFETY_VIOLATION` count > 0).
   - **Degraded Behavior (`degraded_safe_loiter`)** climbs the isolated drones out of the active plane to `z_safe = 4.0 m` (`+1.5 m` vertical offset) at latched measured XY once command staleness exceeds `1.5 s`, preserving `min_separation_m >= 1.20 m` across `N - K` re-fill and recovery.
   - **Expected Negative Tradeoff:** On short outages (`<= 2.0 s`, below `HealthMonitor` rebalance threshold) or benign isolated outages, `degraded_safe_loiter` is expected to incur **higher peak 3D `truth_error`** and **longer post-recovery `recovery_time_s`** (extra climb/descent time) than `hold-last-command`. Both positive and negative metrics will be reported honestly.

2. **H2 (Offboard `20 Hz` Setpoint Drop-Rate Boundary):**
   Under independent Bernoulli packet drops on `/drone_<id>/mavros/bridge/setpoint_position/local` (`drop_rate p in [0.0, 1.0]`), PX4 maintains `OFFBOARD` hover cleanly up to moderate drop rates (since sporadic `20 Hz` arrivals still reset PX4's offboard timeout), then exhibits a sharp **failure boundary** near `p >= 0.90–0.95` (mean inter-packet gap approaching PX4's `COM_OF_LOSS_T` threshold `~0.5–1.0 s`), causing involuntary `OFFBOARD` mode loss (`AUTO.LOITER` / failsafe).

---

## 3. Experimental Design & Variables

### Independent Variables
1. **Primary Sweep — Coordination Outage Duration (`T_outage`):**
   - `T_outage in {0.0, 2.0, 4.0, 8.0, 12.0}` seconds on the coordination link (`K=2` faulted drones selected deterministically from each repeat's `seed`), injected cleanly at `t_fault = t_transition` (when `/master` switches `formation_preset` from `grid` -> `circle`).
   - Rationale: brackets pre-loss (`2.0 s < 2.5 s` `stale_timeout_s`) vs post-rebalance (`4.0, 8.0, 12.0 s > 2.5 s`) regimes.
2. **Secondary Boundary Sweep — Offboard Link Bernoulli Drop Rate (`p_drop`):**
   - `p_drop in {0.0, 0.50, 0.80, 0.90, 0.95, 1.0}` applied for an `8.0 s` fault window on the `20 Hz` MAVROS setpoint link (`K=2` drones, seeded per repeat) to locate the empirical `OFFBOARD`-loss boundary.

### Behaviors Compared
1. **Behavior 1 — `hold-last-command` (Baseline):**
   - During coordination loss, `FollowerNode` continuously publishes its last valid `self.desired` world-ENU waypoint at `20 Hz` without altitude change or transition-age awareness.
   - During offboard drop injection, packets are dropped directly with probability `p_drop`; no degraded fail-safe action is taken by ROS2.
2. **Behavior 2 — `degraded_safe_loiter` (Defined Degraded Behavior):**
   - `MasterNode` stamps `/swarm/desired_formation` reception cadence; `FollowerNode` tracks `desired_age_s` since the last master formation heartbeat (independent monotonic clock).
   - Once `desired_age_s > T_degrade = 1.5 s`, `FollowerNode` enters `DEGRADED`:
     - Locks horizontal target to measured XY position at fault onset (stops drifting toward old transition targets).
     - Commands vertical separation altitude `z_safe = z_nominal + 1.5 m` (`4.0 m`) to vacate the `z = 2.5 m` formation plane.
   - Upon restoration (`fresh /swarm/desired_formation` received cleanly for `>= 0.5 s` and `HealthMonitor` marks the drone `HEALTHY`), the drone holds its current XY while descending smoothly into its Hungarian-reassigned `circle` slot.

### Configurable Fault Injector Design (To Build After Approval)
- Deterministic, zero-PX4-modification ROS2 fault injector configured via CLI/ROS parameters (`--seed`, `--link {coordination,offboard,both}`, `--outage-s`, `--drop-rate`, `--n-faulted`, `--start-after-s`):
  - **Downstream / Upstream coordination gating:** deterministic seeded drop mask + blackout window blocking both `/swarm/desired_formation` delivery to selected followers and `/swarm/drone_<id>/state` delivery to `master_node` (clean, reproducible via `seed`, no changes to Gazebo physics or PX4 firmware).
  - **Offboard setpoint drop gate:** seeded Bernoulli drop / blackout gate on `FollowerNode`'s `setpoint_publisher` (`20 Hz` to MAVROS2) logging every dropped vs forwarded tick (`tx_attempt`, `dropped`, `tx_sent`).
  - All fault windows (`t_fault_start`, `t_fault_end`, `faulted_drones`, `seed`, `drops_observed`) saved verbatim to JSON per run.

### Repeats & Random Seeds
- **5 repeats per cell** using fixed seeds **`[101, 202, 303, 404, 505]`**.
- Each repeat resets the simulation cleanly via `bash swarmnet_v2/scripts/clean_sim.sh` before launch (`Real telemetry only`).
- Seed controls: (a) selection of the `K=2` faulted drone IDs out of `{1, 2, 3, 4, 5}` (without bias toward a single drone position), and (b) PRNG Bernoulli drop stream for `p_drop` trials.

---

## 4. Metrics & Statistical Aggregation

Recorded at `10 Hz` by `swarmnet_metrics` (`metric_collector`) aligned to Gazebo ground truth (`/world/default/pose/info` & `/world/default/stats`) and `MasterNode` `/swarm/safety_status`:

1. **Tracking Error (`truth_error_m`):**
   - `RMS`, `p95`, and `max` 3D Euclidean ground-truth error (m) relative to active commanded targets during:
     - `fault_window` (`t_fault_start .. t_fault_end`)
     - `recovery_window` (`t_fault_end .. t_fault_end + 25.0 s`)
     - `full_run` (`pre_fault + fault + recovery`)
2. **Recovery Time (`recovery_time_s`):**
   - Wall seconds from `t_fault_end` until **all `N=5` drones** satisfy `truth_error <= 0.40 m` and `mode == "OFFBOARD"` continuously for `2.0 s`. Censored runs (`> 25.0 s`) recorded explicitly as `recovered = false` (`recovery_time_s = nan` in uncensored stats, reported separately in `recovery_rate`).
3. **Minimum Pairwise Separation (`min_separation_m`):**
   - Minimum 3D Euclidean Gazebo truth separation across **all `N=5` aircraft** (including faulted + healthy drones!) over `fault_window + recovery_window`, plus cumulative `SafetyMonitor` separation violation count (`< 1.20 m`).
4. **Control Continuity (`offboard_uptime_pct`):**
   - Percentage of ticks where all `N=5` vehicles remain `armed=True` and `mode == "OFFBOARD"`.

**Reported Statistics (per behavior × fault level across `n=5` seeded repeats):**
- **Mean**, **sample standard deviation (`std`)**, **min**, **max**, and **95th percentile (`p95`)** across the 5 repeats (`numpy` / `swarmnet_metrics` CSV + summary JSON).
- **Success rate (`passed / 5`)** cleanly plotted/tabulated to highlight the exact **failure boundary**.

---

## 5. Failure Criteria

An individual repeat is classified as **FAILED** if **any** of the following triggers:
1. **Near-Collision / Severe Separation Breach:** Gazebo ground-truth `min_separation_m < 0.70 m` at any tick during fault or recovery (or persistent separation `< 1.20 m` in `degraded_safe_loiter` failing its deconfliction goal).
2. **Recovery Failure:** Fleet does not re-converge (`truth_error <= 0.40 m` for `2.0 s` across all 5 vehicles) within **`25.0 s`** after `t_fault_end`.
3. **Unplanned Autopilot Dropout:** Any PX4 instance drops out of `OFFBOARD` mode (e.g., to `AUTO.LOITER` / `POSCTL` / failsafe) or disarms unexpectedly during a coordination trial, or at `p_drop` below threshold.
4. **Unhealthy Simulator / Telemetry:** `RTF < 0.85` over the run, or persistent stale ROS2 telemetry (`alive=False`) remaining > `5.0 s` after fault restoration.

The **failure boundary** for each policy is defined as the **lowest `T_outage` (in seconds) and lowest `p_drop` (in `[0, 1]`) where repeat pass rate drops below `5 / 5` (`< 100%`)**, reported alongside full raw CSVs, per-seed tables, and any observed negative results.

---

## 6. Execution Milestones (After Plan Approval)

1. **Step C.1:** Build deterministic `FaultInjector` helper + unit tests proving exact seed reproducibility, blackout timing, and Bernoulli drop rates (`pytest`), plus `degraded_safe_loiter` state logic + unit tests. One commit.
2. **Step C.2:** Pilot verification (`N=5`, single repeat each at `0 s` and `8 s` outage) confirming `clean_sim.sh`, CSV/JSON outputs, and metric pipeline end-to-end. One commit.
3. **Step C.3:** Full 5-seed sweeps (`T_outage` primary sweep + `p_drop` offboard boundary sweep) comparing `hold-last-command` vs `degraded_safe_loiter`, saving raw CSVs/logs to `swarmnet_v2/logs/evidence/step_c_*` and summarizing mean/std/p95 + failure boundary + negative results in `docs/REPAIR_REPORT.md` / `docs/STEP_C_RESULTS.md`. One commit.
