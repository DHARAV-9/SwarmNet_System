# SwarmNet Project Guide (v1 & v2)

> **Accuracy notice:** Every symbol name, file path, formula, parameter default, and test measurement in this guide comes directly from reading the codebase, configuration files, and saved evidence logs in [`swarmnet_v2/logs/evidence/`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/logs/evidence/). Planned features from early PRDs/TRDs or future UI steps that do not exist in code or lack saved evidence are explicitly labeled **not implemented** or *unverified*.

1. One-Paragraph Summary & Architecture Diagram

SwarmNet is a two-generation autonomous drone swarm project: **SwarmNet v1** ([`swarmnet/`](file:///Users/dharavbhatt/swaram_net/swarmnet/)) simulates `N` headless 2D drones as independent localhost Python processes communicating over ZeroMQ TCP sockets (`PULL`/`PUSH`/`PUB`/`SUB`) to elect a leader via Raft, spread state via periodic Last-Writer-Wins (LWW) gossip, allocate tasks via Contract Net auctions, and steer in formation with 2D Reynolds flocking, visualized in Pygame and a Flask dashboard; **SwarmNet v2** ([`swarmnet_v2/`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/)) upgrades the simulator to Dockerized native Linux ARM64 physics and autopilot using PX4 SITL (`v1.16.0`) and Gazebo Harmonic (`gz-sim8`) in one container (`swarmnet_px4`) connected over UDP MAVLink (`15000+i <-> 16000+i`) and UDP ground truth (`17000`) / camera MJPEG (`17050`) to ROS 2 Humble, MAVROS2, CycloneDDS, Hungarian formation assignment, virtual-leader/lead-drone kinematics, health/safety monitors, communication-fault injection, `metric_collector`, and a Leaflet Map/Camera UI (`0.0.0.0:8080`) in a second container (`swarmnet_ros2`), while forwarding GCS telemetry over UDP `18570+i -> 14550` to native macOS QGroundControl (`N=5` verified; `N=10` scaling experiment; `N > 10` and AI/ORCA/PBFT specs remain unverified).

### SwarmNet v2 Runtime Architecture

```mermaid
flowchart LR
  subgraph Host["macOS Host (ARM64)"]
    QGC["QGroundControl (UDP 14550)"]
    Browser["Web Browser (http://127.0.0.1:8080)"]
    Phone["Phone or Fixture MJPEG URL"]
    Scripts["Host Orchestrators (scripts/step*.py, step_c/d*.py)"]
  end

  subgraph PX4["Container: swarmnet_px4 (2 GiB / 6.5 CPUs)"]
    Gz["Gazebo Harmonic gz-sim8 (default world)"]
    PX4P["PX4 SITL v1.16.0 x N (instance i = id-1)"]
    TruthS["gz_truth_streamer.py (20 Hz UDP JSON)"]
    GzCam["gz_camera_bridge.py (HTTP :17050 /video)"]
    Gz -->|"gz-transport13 /world/default/pose/info & stats"| TruthS
    Gz -->|"gz-transport13 imager/image (on-demand)"| GzCam
    PX4P <-->|"Lockstep physics"| Gz
  end

  subgraph ROS2["Container: swarmnet_ros2 (3 GiB / 3.0 CPUs, CycloneDDS)"]
    Mavros["mavros_node x N (/drone_k/mavros/bridge)"]
    Fol["follower_node x N (/follower_k)"]
    Mas["master_node (/master, 10 Hz)"]
    UI["map_ui_node (:8080, CameraStreamHub max 2)"]
    Cam["camera_bridge_node (ffmpeg -> CompressedImage)"]
    Met["metric_collector (/swarmnet_metric_collector, 10 Hz)"]

    Mavros <-->|"/drone_k/mavros/bridge/{pose,vel,battery,state,home,setpoint_raw/local}"| Fol
    Mavros -->|"/drone_1/mavros/bridge/home_position/home"| Mas
    Fol -->|"/swarm/drone_k/state (10 Hz)"| Mas
    Mas -->|"/swarm/desired_formation (TRANSIENT_LOCAL)"| Fol
    Mas -->|"/swarm/{fleet_health,safety_status,mission_status}"| UI
    UI -->|"/swarm/goal, /swarm/lead_teleop, /swarm/cancel, /master/set_parameters"| Mas
    UI <-->|"/swarm/camera_streams & /swarm/camera_sources"| Cam
    Cam -->|"/drone_k/camera/{gz,phone}/image_raw/compressed"| UI
    Fol --> Met
    Mas --> Met
  end

  PX4P -->|"GCS MAVLink UDP 18570+i -> 14550"| QGC
  PX4P <-->|"Onboard MAVLink UDP 15000+i <-> 16000+i"| Mavros
  TruthS -->|"UDP 17000 JSON (gt poses + gz_rtf)"| Met
  GzCam -->|"HTTP MJPEG :17050/video"| Cam
  Phone -->|"HTTP/RTSP (SWARM_PHONE_CAMERA_URL)"| Cam
  Browser <-->|"HTTP :8080 + MJPEG streams"| UI
  Scripts -->|"docker exec / stats"| PX4
  Scripts -->|"docker exec / stats"| ROS2
```

### SwarmNet v1 Runtime Architecture

```mermaid
flowchart LR
  Launch["launcher.py (spawns N nodes + viz + dash)"]
  D0["DroneNode 0 (PULL 5600, PUB 5700)"]
  D1["DroneNode 1 (PULL 5601, PUB 5701)"]
  Dn["DroneNode i (PULL 5600+i, PUB 5700+i)"]
  Viz["pygame_viz.py (2D GUI, sliders, W/A/S/D)"]
  Dash["dashboard.py (Flask HTTP 127.0.0.1:5000)"]

  D0 <-->|"ZeroMQ PUSH->PULL JSON (Raft, Gossip, Bids) + FaultSimulator"| D1
  D1 <-->|"ZeroMQ PUSH->PULL JSON"| Dn
  D0 -->|"ZeroMQ PUB 5700 (state_broadcast ~20 Hz)"| Viz
  Dn -->|"ZeroMQ PUB 5700+i"| Viz
  D0 -->|"ZeroMQ PUB 5700"| Dash
  Dn -->|"ZeroMQ PUB 5700+i"| Dash
  Viz -->|"ZeroMQ PUSH -> PULL (waypoint, shape, flocking)"| D0
  Dash -->|"ZeroMQ PUSH -> PULL (kill, loss, tasks)"| D0
```

---

## 2. File Map & Reading Order

Every tracked/active source, config, doc, script, test, and artifact location in [`/Users/dharavbhatt/swaram_net`](file:///Users/dharavbhatt/swaram_net) is grouped below (build/cache artifacts `.git`, `venv/`, `__pycache__/`, `.pytest_cache/`, `swarmnet_v2/logs/ros2/`, `build/`, `install/`, `log/` excluded).

### Suggested Reading Order (CS Student Walkthrough)
1. **Start at the architecture docs:** [`README.md`](file:///Users/dharavbhatt/swaram_net/README.md) -> [`docs/RESULTS.md`](file:///Users/dharavbhatt/swaram_net/docs/RESULTS.md) -> [`docs/FRAMES.md`](file:///Users/dharavbhatt/swaram_net/docs/FRAMES.md).
2. **Understand v1 distributed systems (pure Python):** [`config.ini`](file:///Users/dharavbhatt/swaram_net/config.ini) -> [`swarmnet/core/state.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/state.py) -> [`swarmnet/consensus/raft.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/raft.py) -> [`swarmnet/gossip/state_table.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/gossip/state_table.py) -> [`swarmnet/flocking/reynolds.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/flocking/reynolds.py) -> [`swarmnet/core/drone_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/drone_node.py) -> [`launcher.py`](file:///Users/dharavbhatt/swaram_net/launcher.py).
3. **Understand v2 containers & boot:** [`swarmnet_v2/docker-compose.yml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/docker-compose.yml) -> [`swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/routing.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/routing.py) -> [`swarmnet_v2/px4_config/scripts/drone_spawn.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/drone_spawn.py) -> [`swarmnet_v2/px4_config/scripts/swarm_startup.sh`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/swarm_startup.sh) -> [`swarmnet_v2/swarmnet_ros2/swarmnet_master/launch/swarm_grid.launch.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/launch/swarm_grid.launch.py).
4. **Trace v2 messages, frames, & control loops:** [`swarmnet_v2/swarmnet_ros2/swarmnet_msgs/msg/`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_msgs/msg/) -> [`swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/frames.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/frames.py) -> [`telemetry.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/telemetry.py) -> [`follower_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/follower_node.py) -> [`formation.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/formation.py) -> [`assignment.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/assignment.py) -> [`master_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/master_node.py).
5. **Explore v2 navigation, UI, cameras, & experiments:** [`geo.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/geo.py) -> [`virtual_leader.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/virtual_leader.py) -> [`lead_drone.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/lead_drone.py) -> [`map_ui_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/map_ui_node.py) -> [`camera_bridge_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/camera_bridge_node.py) -> [`degraded_loiter.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/degraded_loiter.py) -> [`metric_collector.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_metrics/swarmnet_metrics/metric_collector.py).

### A. Root Files & Specification Docs

| Path | Purpose (1 line) |
| --- | --- |
| [`README.md`](file:///Users/dharavbhatt/swaram_net/README.md) | 9-line root summary pointing to `swarmnet_v2/README.md` and `docs/REPAIR_REPORT.md`. |
| [`config.ini`](file:///Users/dharavbhatt/swaram_net/config.ini) | INI parameters for v1 network ports, Raft, gossip, Reynolds flocking, world size, tasks, metrics. |
| [`requirements.txt`](file:///Users/dharavbhatt/swaram_net/requirements.txt) | Python dependencies for v1 & host test runner (`pyzmq`, `pygame`, `numpy`, `scipy`, `flask`, `matplotlib`, `pytest`, `pytest-cov`). |
| [`launcher.py`](file:///Users/dharavbhatt/swaram_net/launcher.py) | CLI entry point spawning `N` v1 `DroneNode` processes plus optional Pygame visualizer and Flask dashboard. |
| [`.gitignore`](file:///Users/dharavbhatt/swaram_net/.gitignore) / [`gitignore`](file:///Users/dharavbhatt/swaram_net/gitignore) | Root ignore patterns (`__pycache__`, `venv/`, `metrics/*.csv`, `metrics/*.png`); [`gitignore`](file:///Users/dharavbhatt/swaram_net/gitignore) is a duplicate/stray v2 ignore copy without leading dot. |
| [`SwarmNet_PRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_PRD.txt) / [`SwarmNet_TRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_TRD.txt) | Original v1 product and technical requirements specifications (`Raft`, `Gossip`, `Reynolds`, `Contract Net`). |
| [`SwarmNet_v2_PRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_PRD.txt) / [`SwarmNet_v2_TRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_TRD.txt) | Aspired 50-drone v2 research specifications (`MAPPO`, `ORCA`, `EKF`, `MPC`, `PBFT`, `FHSS`, wind plugin — mostly unbuilt). |
| [`SwarmNet_v2_README.md`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_README.md) | Idealized v2 pitch README matching the unbuilt `50`-drone PRD/TRD design. |
| [`SwarmNet_v2_Audit_2026-10-31.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_Audit_2026-10-31.txt) | Pre-repair honest gap audit (`Oct 31, 2026`); duplicated in `docs/` with one extra trailing newline. |
| [`docs/EXPERIMENT_PLAN.md`](file:///Users/dharavbhatt/swaram_net/docs/EXPERIMENT_PLAN.md) | Approved experimental protocol for Step C communication-loss resilience (`T_outage` & `p_drop` sweeps). |
| [`docs/FRAMES.md`](file:///Users/dharavbhatt/swaram_net/docs/FRAMES.md) | Canonical frame spec linking WGS-84, Gazebo World ENU, Vehicle Local ENU, and PX4 NED. |
| [`docs/REPAIR_REPORT.md`](file:///Users/dharavbhatt/swaram_net/docs/REPAIR_REPORT.md) | Chronological log of repair Steps 1–8, pre-Part-1 fix, Part 1 Steps 1–3, and PX4 `BatterySimulator` root cause. |
| [`docs/RESULTS.md`](file:///Users/dharavbhatt/swaram_net/docs/RESULTS.md) | Quantitative benchmark report covering Part 1, Step C (80 trials), Step D (3x scaling), and camera limit notes. |
| [`docs/PROJECT_GUIDE.md`](file:///Users/dharavbhatt/swaram_net/docs/PROJECT_GUIDE.md) | This complete reference guide for SwarmNet v1 and v2. |
| `docs/SwarmNet_v2_Audit_2026-10-31.txt` | Copy of `SwarmNet_v2_Audit_2026-10-31.txt` inside `docs/`. |

### B. SwarmNet v1 Package, Tests, and Metrics (`swarmnet/`, `tests/`, `metrics/`)

| Area / File | Purpose (1 line) |
| --- | --- |
| `swarmnet/__init__.py` | Package marker (`v0.1.0`). |
| `swarmnet/core/__init__.py` | Core subpackage marker. |
| [`swarmnet/core/config.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/config.py) | Parses `config.ini` (and `SWARMNET_BASE_PORT`) into typed module-level constants. |
| [`swarmnet/core/state.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/state.py) | `DroneState` dataclass tracking pose, battery, task, Raft persistent/leader state, and `has_majority()`. |
| [`swarmnet/core/drone_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/drone_node.py) | Main v1 node process loop (`~1 ms` tick) driving ZeroMQ I/O, Raft, gossip, Contract Net tasks, and Reynolds flocking. |
| `swarmnet/consensus/__init__.py` | Consensus subpackage marker. |
| [`swarmnet/consensus/raft.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/raft.py) | `RaftStateMachine` handling follower/candidate/leader ticks, randomized election timeouts, and `replicate_command()`. |
| [`swarmnet/consensus/election.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/election.py) | `start_election()`, `handle_vote_request()` (with Raft §5.4.1 log up-to-date check), and `handle_vote_response()`. |
| [`swarmnet/consensus/heartbeat.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/heartbeat.py) | `send_heartbeat()`, `handle_append_entries()`, and `handle_append_entries_response()` (majority `commit_index` advancement). |
| [`swarmnet/consensus/log.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/log.py) | Standalone `LogEntry` and 1-indexed `RaftLog` helpers (used directly by unit tests; `DroneState` stores `list[dict]`). |
| `swarmnet/gossip/__init__.py` | Exposes `GossipAgent`, `GossipStateTable`, `StateTableEntry`. |
| [`swarmnet/gossip/state_table.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/gossip/state_table.py) | Last-writer-wins (`timestamp`) drone state table with `expire_stale()` and convergence checks. |
| [`swarmnet/gossip/gossip_agent.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/gossip/gossip_agent.py) | Periodic push-gossip agent picking `fanout` random alive peers and counting convergence rounds. |
| `swarmnet/flocking/__init__.py` | Exposes flocking config/step helpers and formation functions. |
| [`swarmnet/flocking/reynolds.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/flocking/reynolds.py) | Pure-Python 2D `Vector2D` math, `separation/alignment/cohesion/waypoint` forces, speed cap, and arena clamping. |
| [`swarmnet/flocking/formation.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/flocking/formation.py) | Computes v1 `v`, `grid`, and `circle` formation offsets and re-indexes slots across live IDs. |
| `swarmnet/tasks/__init__.py` | Exposes `Task`, `TaskAllocator`, `TaskStatus`. |
| [`swarmnet/tasks/task.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/tasks/task.py) | `Task` dataclass and `TaskStatus` enum (`OPEN`, `AWARDED`, `IN_PROGRESS`, `DONE`, `FAILED`). |
| [`swarmnet/tasks/allocator.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/tasks/allocator.py) | Contract Net auction bidding (`bid_score`), bid-window winner selection, and Raft `TASK {...}` command codecs. |
| `swarmnet/comms/__init__.py` | Comms subpackage marker. |
| [`swarmnet/comms/messenger.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/comms/messenger.py) | ZeroMQ `PULL` (`BASE+id`), `PUB` (`BASE+100+id`), and per-peer `PUSH` sockets with sent-type counters. |
| [`swarmnet/comms/serializer.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/comms/serializer.py) | Compact UTF-8 JSON `encode()` / `decode()` helpers. |
| [`swarmnet/comms/fault_sim.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/comms/fault_sim.py) | Seeded Bernoulli message drop wrapper `FaultSimulator`. |
| `swarmnet/metrics/__init__.py` | Metrics subpackage marker. |
| [`swarmnet/metrics/collector.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/metrics/collector.py) | In-memory `MetricsCollector` recording `election`, `gossip`, `formation`, and `message_rate` events to CSV. |
| [`swarmnet/metrics/exporter.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/metrics/exporter.py) | CLI combining per-node metric CSVs (`gossip_metrics.csv`) and rendering `matplotlib` benchmark PNGs. |
| `swarmnet/viz/__init__.py` | Visualization subpackage marker. |
| [`swarmnet/viz/pygame_viz.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/viz/pygame_viz.py) | 2D Pygame viewer (`W/A/S/D`, `1/2/3`, `+/-`, `F`, `H`, sliders) subscribing to PUB streams and pushing controls. |
| [`swarmnet/viz/dashboard.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/viz/dashboard.py) | Flask web dashboard (`127.0.0.1:5000`) serving `/api/{status,metrics,kill,packet_loss,tasks,metrics/export}`. |
| [`swarmnet/viz/templates/index.html`](file:///Users/dharavbhatt/swaram_net/swarmnet/viz/templates/index.html) | Single-page HTML/JS dashboard UI polling `/api/status` and `/api/metrics` every 1 s. |
| [`tests/`](file:///Users/dharavbhatt/swaram_net/tests/) (`__init__.py` + 8 test files) | `test_allocator.py`, `test_dashboard.py`, `test_flocking.py`, `test_gossip.py`, `test_messenger.py`, `test_raft.py`, `test_swarm_failover.py`, `test_viz.py` (75 unit/failover tests). |
| [`metrics/`](file:///Users/dharavbhatt/swaram_net/metrics/) | 12 saved CSVs (`drone_0..11_metrics.csv`), `gossip_metrics.csv`, and 4 PNG plots from v1 runs. |

### C. SwarmNet v2 Docker, Config, and `px4_config/` (`swarmnet_v2/`)

| Path (under `swarmnet_v2/`) | Purpose (1 line) |
| --- | --- |
| [`README.md`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/README.md) | Runtime guide covering Steps 1–7, Part 1, pre-Part-1 split, and Step 5 Gazebo camera limits. |
| [`.env.example`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/.env.example) / [`.env.lock`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/.env.lock) / `.gitignore` | Compose env template, pinned built image SHA-256 IDs (`PX4_IMAGE`, `ROS_IMAGE`), and git ignore rules (`!logs/evidence/*.{txt,csv,json}`). |
| [`docker-compose.yml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/docker-compose.yml) / [`docker-compose.build.yml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/docker-compose.build.yml) | Defines `swarmnet_px4` (`2g/6.5 CPU`) + `swarmnet_ros2` (`3g/3.0 CPU`, `127.0.0.1:8080:8080`) on `swarm_net` bridge, plus build context definitions. |
| [`docker/px4/Dockerfile`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/docker/px4/Dockerfile) | Pinned `ubuntu:22.04` ARM64 image cloning/building PX4 `v1.16.0` (`px4_sitl_default`) + Gazebo Harmonic. |
| [`swarmnet_ros2/Dockerfile`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/Dockerfile) | Pinned `ros:humble-ros-base-jammy` ARM64 image installing `mavros`, CycloneDDS, `egm96-5` geoid, Micro-XRCE-DDS Agent `v2.4.3`, `px4_msgs`, `scipy`, `ffmpeg`, `PIL`. |
| [`config/cyclone_config.xml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/config/cyclone_config.xml) | Active CycloneDDS XML config (`Cycles` multicast enabled; `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>`). |
| [`config/swarm_config.yaml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/config/swarm_config.yaml) | **Unused** static config (`n_drones: 50`, `grid_width: 7`, `total_ram_budget_gb: 14.0`); not read by any runtime script/node. |
| [`px4_config/scripts/drone_spawn.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/drone_spawn.py) | Prepares run-local camera/world SDFs (when `--camera-drone-id > 0`), pre-starts headless Gazebo if needed, and spawns N PX4 SITL processes. |
| [`px4_config/scripts/spawn_one_drone.sh`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/spawn_one_drone.sh) | Sets PX4/Gazebo env vars, resolves `host.docker.internal` and `ros2_nodes` IPs, and execs `px4` with `swarm_startup.sh`. |
| [`px4_config/scripts/swarm_startup.sh`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/swarm_startup.sh) | Sets `MAV_SYS_ID`, `UXRCE_DDS_KEY`, sim-only arming params, stops `logger` on `px4_instance != 0`, and starts dual MAVLink + XRCE-DDS streams. |
| [`px4_config/scripts/gz_truth_streamer.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/gz_truth_streamer.py) | Reads Gazebo `/world/<w>/pose/info` & `/stats` via `gz.transport13` and sends 20 Hz JSON snapshots over UDP `17000`. |
| [`px4_config/scripts/gz_camera_bridge.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/gz_camera_bridge.py) | On-demand Gazebo `gz.msgs10.Image` subscriber & JPEG encoder serving HTTP MJPEG on `0.0.0.0:17050/video` only while clients connect. |
| [`px4_config/scripts/gz_wrench_perturb.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/gz_wrench_perturb.py) | Applies and clears persistent Gazebo `EntityWrench` forces for disturbance testing (Step 6). |

### D. SwarmNet v2 ROS 2 Workspace (`swarmnet_v2/swarmnet_ros2/`)

| Package / File | Purpose (1 line) |
| --- | --- |
| `swarmnet_msgs/{CMakeLists.txt,package.xml}` | `ament_cmake` build definition for custom ROS 2 interfaces. |
| [`msg/DesiredDronePose.msg`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_msgs/msg/DesiredDronePose.msg) | Per-drone target (`drone_id`, `x/y/z`, `yaw`, `vx/vy/vz`, `velocity_ff`). |
| [`msg/DesiredFormation.msg`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_msgs/msg/DesiredFormation.msg) | Fleet setpoint message (`uint8 formation_type`, `DesiredDronePose[] targets`). |
| [`msg/DroneState.msg`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_msgs/msg/DroneState.msg) | Per-drone telemetry (`drone_id`, world `x/y/z`, `vx/vy/vz`, `battery`, `battery_valid`, `alive`, `comms_healthy`, `timestamp`). |
| `swarmnet_follower/{package.xml,setup.py,setup.cfg,resource/*,__init__.py}` | `ament_python` package metadata exporting `follower_node`. |
| [`swarmnet_follower/topics.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/topics.py) | Validates `drone_id >= 1` and returns `/swarm/drone_<id>/state`. |
| [`swarmnet_follower/frames.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/frames.py) | ENU <-> PX4 NED swaps and `LocalFrame` offset translation between vehicle local ENU and world ENU. |
| [`swarmnet_follower/telemetry.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/telemetry.py) | Monotonic staleness validator (`Telemetry`, `StateReading`) decoupling `battery_valid` (`5.0 s`) from pose/vel (`2.0 s`) and heartbeat (`4.0 s`). |
| [`swarmnet_follower/degraded_loiter.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/degraded_loiter.py) | Pure-Python `hold_last_command` vs `degraded_safe_loiter` (+`1.5 m` climb & controlled `0.75 m/s` descent) state machine. |
| [`swarmnet_follower/fault_injector.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/fault_injector.py) | Deterministic seeded Bernoulli packet-drop gate (`FaultSpec`, `FaultInjector`) on coordination and offboard links. |
| [`swarmnet_follower/follower_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/follower_node.py) | Relays MAVROS telemetry to `/swarm/drone_<id>/state` (10 Hz) and `/swarm/desired_formation` to MAVROS `setpoint_raw/local` (20 Hz). |
| `swarmnet_master/{package.xml,setup.py,setup.cfg,resource/*,__init__.py}` | `ament_python` metadata exporting launch files plus `master_node`, `map_ui_node`, and `camera_bridge_node`. |
| [`launch/mavros_fleet.launch.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/launch/mavros_fleet.launch.py) | Launches `N` respawning `mavros_node` bridges under `/drone_<id>/mavros/bridge`. |
| [`launch/swarm_grid.launch.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/launch/swarm_grid.launch.py) | Launches `/master`, optional `/map_ui` & `/camera_bridge`, and `/follower_1..N`. |
| [`swarmnet_master/routing.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/routing.py) | `VehicleRoute` mapping `drone_id` (`1..254`) to `instance`, UDP ports (`15000+i`, `16000+i`, `18570+i`), and MAVROS namespace. |
| [`swarmnet_master/formation.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/formation.py) | Generates `grid`, `v`, `circle`, and `line` 3D slot offsets for fleet center and lead-follower topologies. |
| [`swarmnet_master/assignment.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/assignment.py) | Builds 3D Euclidean cost matrix and solves optimal bijective slot assignment via `linear_sum_assignment`. |
| [`swarmnet_master/geo.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/geo.py) | WGS-84 geodetic <-> ECEF (Bowring) <-> world ENU <-> local ENU <-> NED math, geodesic distance/bearing, and 4-iter `from_px4_home()` solver. |
| [`swarmnet_master/mission_guard.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/mission_guard.py) | Runtime movable cylindrical geofence + altitude (`1.0..30.0 m`) + `±250 m` Gazebo ground-plane validator (`GeofenceConfig`, `WORLD_GROUND_HALF_EXTENT_M`). |
| [`swarmnet_master/nofly_planner.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/nofly_planner.py) | Virtual-only no-fly polygon bevel inflation (`formation_bounding_radius_m + safety_margin_m`) and bounded visibility-graph Dijkstra detour planner (`VIRTUAL_NOFLY_NOTE`). |
| [`swarmnet_master/offline_tiles.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/offline_tiles.py) | Pure-Python `256x256` grid PNG tile renderer serving `/tiles/offline/{z}/{x}/{y}.png` for offline Leaflet fallback. |
| [`swarmnet_master/health_monitor.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/health_monitor.py) | Per-drone `UNKNOWN`/`HEALTHY`/`LOST` tracker with `2.5 s` stale timeout (`1.5 s` mission check) and `0.5 s` recovery hold. |
| [`swarmnet_master/safety.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/safety.py) | Passive observer logging `MIN_SEPARATION` (`< 1.2 m`) and `VELOCITY_LIMIT` (`> 3.0 m/s`) violations on measured states. |
| [`swarmnet_master/virtual_leader.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/virtual_leader.py) | Smooth straight-line & corner-filleted polyline (`v <= sqrt(a_lat * R)`) centroid planner with braking, slowdown/pause, and `10 s` timeout. |
| [`swarmnet_master/lead_drone.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/lead_drone.py) | Lead-drone controller: EMA pos/vel filtering, click-to-go, `0.5 s` deadman teleop, `0.35 m` leash, braking scale, 2-phase elevator swap lift. |
| [`swarmnet_master/master_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/master_node.py) | Main ROS 2 coordinator running 10 Hz health/safety/planner/Hungarian tick and publishing latched formation & status topics. |
| [`swarmnet_master/map_ui_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/map_ui_node.py) | Embedded HTTP server (`0.0.0.0:8080`) + Leaflet/WASD UI (Esri/swisstopo/OSM/offline grid, movable geofence, routes, virtual no-fly polygons, relocation) + `CameraStreamHub`. |
| [`swarmnet_master/camera_bridge_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/camera_bridge_node.py) | Spawns on-demand `ffmpeg` workers (`<=640x480`, `<=10 fps`) for `gz` & `phone` URLs only when `/swarm/camera_streams` requests them. |
| `swarmnet_metrics/{package.xml,setup.py,setup.cfg,resource/*,__init__.py}` | `ament_python` metadata exporting `metric_collector`. |
| [`swarmnet_metrics/metric_collector.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_metrics/swarmnet_metrics/metric_collector.py) | Time-aligns Gazebo UDP ground truth (`17000`), `DroneState`, and `DesiredFormation` at 10 Hz into CSV and summary JSON. |
| [`swarmnet_metrics/stats.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_metrics/swarmnet_metrics/stats.py) | Pure-Python RMS, p95, max error, pairwise separation, RTF calculations, and CSV/JSON writers. |
| [`swarmnet_metrics/step_c_eval.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_metrics/swarmnet_metrics/step_c_eval.py) | Step C evaluator computing `recovery_time_s`, failure criteria checks, per-cell stats, and failure boundary detection. |

### E. SwarmNet v2 Scripts, Tests, & Evidence (`swarmnet_v2/{scripts,tests,logs}/`)

**Host/container verification & runtime scripts (`swarmnet_v2/scripts/`):**
- **Harness & core fleet lifecycle:** `clean_sim.sh` (stops PX4/ROS2, resets containers, verifies clean `/tmp` & `ps`), `sim_manager.py` (clean Gazebo/PX4 home relocation lifecycle manager), `capture_evidence.py`, `fleet_hover_control.py` (`calibrate`, staggered `takeoff`, `land`), `flight_cycle.py` (Step 3 XRCE flight smoke), `profile_resources.py` (`docker stats` RAM/CPU logger).
- **Phase 1–2 / Repair gate verifiers:** `step1_gate.py`, `phase1-doctor.sh`, `phase1-verify.sh`, `phase2-start.sh`, `phase2-verify.sh`, `step3_start.sh`, `step4_telemetry_smoke.py`, `step4_live_verify.py`, `step5_independent_hold.py`, `step6_metrics_verify.py`, `step7_scale_run.py`.
- **Part 1 formation & Step C/D benchmark drivers/orchestrators:** `part1_step1_verify.py` / `part1_transition.py`, `part1_step2_verify.py` / `part1_rebalance_driver.py`, `part1_step3_verify.py` / `part1_safety_driver.py`, `step_c_sweep.py` / `step_c_driver.py`, `step_d_scaling_sweep.py`.
- **Click-to-go & Map UI verifiers:** `step1_frames_verify.py` / `step1_probe_frames.py`, `step2_virtual_leader_verify.py` / `step2_mission_driver.py`, `step3_goal_verify.py` / `step3_goal_driver.py`, `step4_map_ui_live.py`, plus extension verifiers `ext1_geofence_verify.py` / `ext1_geofence_driver.py`, `ext3_route_verify.py` / `ext3_route_driver.py`, `part_b_relocate_verify.py` / `part_b_relocate_driver.py`, `ext4_nofly_verify.py` / `ext4_nofly_driver.py`.
- **Lead-drone & Camera verifiers + standalone host UI:** `step1_lead_verify.py` / `step1_lead_driver.py`, `step2_lead_control_verify.py` / `step2_lead_driver.py`, `step3_lead_track_verify.py` / `step3_lead_track_driver.py`, `step4_camera_verify.py` / `step4_camera_driver.py`, `step5_gz_headless_probe.py`, `step5_gz_camera_verify.py`, `step1_dual_camera_verify.py` / `step1_dual_camera_driver.py`, `mjpeg_fixture_server.py`, plus `v2_web_ui.py` & `v2_telemetry_bridge.py` (earlier interactive host dashboard on port `8765`, separate from ROS2-hosted `map_ui_node` on `:8080`).

**Unit tests (`swarmnet_v2/tests/`, 22 test files):**
`test_assignment.py`, `test_camera_bridge.py`, `test_degraded_loiter.py`, `test_drone_spawn.py`, `test_fault_injector.py`, `test_follower_telemetry.py`, `test_formation.py`, `test_geo_frames.py`, `test_gz_camera_bridge.py`, `test_health_monitor.py`, `test_lead_drone.py`, `test_map_ui.py`, `test_metrics.py`, `test_mission_guard.py`, `test_nofly_planner.py`, `test_profile_resources.py`, `test_ros_names.py`, `test_safety.py`, `test_step_c_eval.py`, `test_step_d_scaling.py`, `test_v2_web_ui.py`, `test_virtual_leader.py`.

**Logs & evidence (`swarmnet_v2/logs/`):**
- `swarmnet_v2/logs/evidence/`: Saved `.txt`, `.csv`, `.json`, and `.jpg` logs from Steps 1–8 (`step1_*` .. `step8_*`), Part 1 (`part1_step1..3_*`), Pre-Part-1 `N=10` (`pre_part1_*`), Step C (`step_c1/2/3_*`, 80 trial runs × 4 files each + summaries), Step D (`step_d_*`, `step_d_v_r1..3_*`), Click-to-Go (`step1_frames_*`, `step2_*20m*`, `step3_goal_*`, `step4_map_ui_*`), Lead-Drone (`step1_lead_*`, `step2_lead_*`, `step3_lead_track_*`), Camera (`step4_camera_*`, `step5_gz_*`, `step1_dual_camera_*`, `step1_host_*_sample.jpg`), Map UI extensions & relocation (`ext1_geofence_*`, `ext3_route_*`, `part_b_*`, `ext4_nofly_*`), plus `clean_sim_test.txt`.
- `swarmnet_v2/logs/px4/`: Per-run instance storage (`step5_attempt1/`, `step5_attempt2/`, `step5_pass/`, `fleet_runs/run_*`, `.ulg` logs).

---

## 3. End-to-End Signal Flows

### Flow A: PX4 -> Telemetry -> DroneState -> Master/Formation -> Setpoints -> PX4

1. **PX4 SITL (`px4_sitl` container):** `swarm_startup.sh` starts an onboard MAVLink link (`UDP 15000+i -> 16000+i`, where `i = drone_id - 1`) streaming `LOCAL_POSITION_NED` at 20 Hz, `BATTERY_STATUS` at 2 Hz, `GLOBAL_POSITION_INT` at 5 Hz, and `HOME_POSITION` at 1 Hz.
2. **MAVROS2 Bridge (`mavros_node` at `/drone_<id>/mavros/bridge`):** Translates PX4 NED MAVLink messages to local ENU ROS 2 topics (using `qos_profile_sensor_data`):
   - `/drone_<id>/mavros/bridge/local_position/pose` (`geometry_msgs/msg/PoseStamped`, frame `"map"`)
   - `/drone_<id>/mavros/bridge/local_position/velocity_local` (`geometry_msgs/msg/TwistStamped`, frame `"base_link"` or `"map"`)
   - `/drone_<id>/mavros/bridge/battery` (`sensor_msgs/msg/BatteryState`)
   - `/drone_<id>/mavros/bridge/state` (`mavros_msgs/msg/State`, heartbeat connection status)
3. **Follower Telemetry Ingestion (`follower_node.py`):**
   - `FollowerNode.on_pose`, `on_velocity`, `on_battery`, and `on_connection` store values stamped with `time.monotonic()` in `self.telemetry` (`Telemetry` in `telemetry.py`).
   - On a 10 Hz `STEADY_TIME` timer, `FollowerNode.publish_state()` calls `self.telemetry.snapshot(now, self.frame)`, converting local ENU to world ENU via `LocalFrame.local_to_world()` and checking freshness windows (`2.0 s` pose/vel, `4.0 s` heartbeat, `5.0 s` battery). It publishes `swarmnet_msgs/msg/DroneState` on `/swarm/drone_<id>/state` (setting `NaN` vectors and `alive=False, comms_healthy=False` if stale).
4. **Master Aggregation & Formation Planning (`master_node.py`):**
   - `MasterNode._on_state()` receives `DroneState` (unless dropped by `FaultInjector.should_drop_coordination_upstream`) and records it in `HealthMonitor.record_state()`.
   - On a 10 Hz `STEADY_TIME` timer, `MasterNode._on_tick()` runs:
     - `HealthMonitor.evaluate()` -> determines `healthy_positions`, `lost_ids`, and `active_for_assignment_ids` (triggering rebalance on loss/recovery).
     - `SafetyMonitor.check()` -> checks pairwise separations and speeds, publishing `/swarm/safety_status` (`std_msgs/msg/String` JSON) on violations.
     - In **waypoint mode** (`lead_drone_id == 0`), `VirtualLeader.step()` moves the center; `_recompute_and_publish()` calls `formation.preset_slots()` and (when signature changes and `use_hungarian=True`) `assignment.assign_hungarian()` (`scipy.optimize.linear_sum_assignment`).
     - In **lead-drone mode** (`lead_drone_id > 0`), `LeadDroneController.step()` computes lead kinematics + `formation.lead_follower_slots()` + Hungarian follower slot assignment + velocity feed-forward + optional overhead role-swap lift.
   - `MasterNode._publish_formation()` publishes `swarmnet_msgs/msg/DesiredFormation` (containing `formation_type` and `DesiredDronePose[] targets`) on `/swarm/desired_formation` (`TRANSIENT_LOCAL` QoS; emitted on change, every lead tick, and on 1 Hz periodic timer).
5. **Follower Setpoint Output (`follower_node.py`):**
   - `FollowerNode.on_desired_formation()` (gated by `should_drop_coordination_downstream`) extracts its matching `DesiredDronePose`, updates `self.desired`, `self.desired_velocity`, and `self.desired_velocity_ff`, and notifies `DegradedLoiterController.on_desired_received()`.
   - On a 20 Hz `STEADY_TIME` timer (`hold_rate_hz`), `FollowerNode.publish_hold_setpoint()` steps `DegradedLoiterController.step()` (switching to `+1.5 m` climb at latched XY if in `degraded_safe_loiter` past `1.5 s`), checks `FaultInjector.should_drop_offboard_tx()`, converts target `(x, y, z)` from world ENU back to vehicle local ENU via `self.frame.world_to_local()`, and publishes `mavros_msgs/msg/PositionTarget` (`coordinate_frame = FRAME_LOCAL_NED`, `frame_id = "map"`) to `/drone_<id>/mavros/bridge/setpoint_raw/local`.
6. **MAVROS2 -> PX4:** MAVROS2 converts local ENU `PositionTarget` into PX4 MAVLink `SET_POSITION_TARGET_LOCAL_NED` over UDP `16000+i -> 15000+i`, where PX4's native EKF2 + `mc_pos_control` tracks the setpoint in `OFFBOARD` mode.

### Flow B: User Click in Leaflet Map UI (`Goal` or `Lead Selection`) -> Drones

**1. Click-to-Go Goal (`POST /api/goal`):**
1. Browser JS `map.on("click", ...)` in `map_ui_node.py` sends `POST /api/goal` with JSON `{"lat": ..., "lon": ...}` to `:8080`.
2. `MapHTTPHandler.do_POST` validates bounds via `validate_goal_payload()` and calls `MapUINode.send_goal(lat, lon)` -> `_enqueue_and_wait("goal", ...)`.
3. `MapUINode._drain_commands()` (20 Hz timer) publishes `sensor_msgs/msg/NavSatFix` on `/swarm/goal`.
4. `MasterNode._on_geo_goal()` converts `(lat, lon)` to world ENU `(gx, gy)` using `WorldGeoReference.latlon_to_world_enu()` (previously anchored by `_on_home_position()` from `/drone_<geo_ref_drone_id>/mavros/bridge/home_position/home`), then calls `MasterNode._start_world_goal(gx, gy)`.
5. `_start_world_goal()` builds slot offsets, verifies `mission_guard.check_geofence()` (`<= 150 m` including outer slots) and vehicle health (`mission_stale_timeout_s = 1.5 s`), then calls either `lead_drone.set_goal(gx, gy)` or `virtual_leader.set_goal(gx, gy)` — updating `/swarm/desired_formation` -> `FollowerNode` -> MAVROS -> PX4 as in Flow A.

**2. Lead Drone Selection (`POST /api/lead`):**
1. Clicking a drone marker (`onDroneClicked(did)`) or the lead button (`setLeadDrone(did)`) sends `POST /api/lead` with `{"id": did}` (`0` returns to waypoint mode). (Marker clicks also request camera stream slot 0 via `GET /api/camera/stream?id=<did>&src=<src>&slot=0` -> updates `/swarm/camera_streams` for `camera_bridge_node`.)
2. `MapHTTPHandler.do_POST` calls `validate_lead_payload(payload, n_drones)` -> `MapUINode.select_lead(did)` -> `_enqueue_and_wait("params", {"lead_drone_id": did})`.
3. `MapUINode._drain_commands()` calls the ROS 2 service `/master/set_parameters` (`rcl_interfaces/srv/SetParameters`).
4. `MasterNode._on_parameters_set()` checks `0 <= new_lead_id <= n_drones` and (if `> 0`) verifies healthy non-stale telemetry, then invokes `MasterNode._apply_lead_selection()`. That cancels any active `VirtualLeader`, calls `LeadDroneController.select_lead()` at the drone's measured pose, and runs `self._on_tick()` immediately so `DesiredFormation` switches cleanly with velocity feed-forward and transit clearance checks.

---

## 4. Libraries & Tools Used

| Tool / Library | What It Is | Why SwarmNet Uses It | Exact Files Using It (Directly Observed) |
| --- | --- | --- | --- |
| **ROS 2 Humble** (`rclpy`, `launch`, `std_msgs`, `std_srvs`, `geometry_msgs`, `sensor_msgs`, `rcl_interfaces`) | Robotics middleware (pub/sub, services, parameters, launch) | Connects MAVROS2 bridges, master coordinator, followers, UI node, camera bridge, and metric collector | `swarmnet_v2/swarmnet_ros2/Dockerfile`, `launch/*.py`, `follower_node.py`, `master_node.py`, `map_ui_node.py`, `camera_bridge_node.py`, `metric_collector.py`, `flight_cycle.py`, `step*_{driver,probe}.py`, `v2_telemetry_bridge.py` |
| **CycloneDDS** (`rmw_cyclonedds_cpp`) | ROS 2 DDS transport implementation | Inter-node DDS messaging across Docker `swarm_net` with `MaxAutoParticipantIndex=120` so `N >= 5` discovery succeeds | `swarmnet_v2/config/cyclone_config.xml`, `swarmnet_v2/docker-compose.yml`, `swarmnet_v2/swarmnet_ros2/Dockerfile` |
| **MAVROS2 + GeographicLib** (`mavros`, `mavros_msgs`, `egm96-5`) | ROS 2 <-> MAVLink bridge + geoid height dataset | Converts PX4 MAVLink telemetry/home/setpoints (`NED`) to/from ROS 2 (`local ENU`) per vehicle | `swarmnet_v2/swarmnet_ros2/Dockerfile`, `mavros_fleet.launch.py`, `follower_node.py`, `master_node.py`, `map_ui_node.py`, `fleet_hover_control.py`, `step*_driver.py` |
| **PX4-Autopilot `v1.16.0`** | Open-source flight controller SITL firmware | Provides EKF2 state estimation, position/velocity controller, safety/arming checks, and MAVLink/XRCE streams | `swarmnet_v2/docker/px4/Dockerfile`, `drone_spawn.py`, `spawn_one_drone.sh`, `swarm_startup.sh`, `flight_cycle.py` (with `px4_msgs` / Micro-XRCE-DDS Agent `v2.4.3`) |
| **Gazebo Harmonic (`gz-sim8`, `gz.transport13`, `gz.msgs10`)** | 3D physics + sensor simulator | Runs multi-rotor flight dynamics, exports 20 Hz ground-truth poses/RTF, applies wrench disturbances, renders `mono_cam` headless | `swarmnet_v2/docker/px4/Dockerfile`, `drone_spawn.py`, `gz_truth_streamer.py`, `gz_camera_bridge.py`, `gz_wrench_perturb.py`, `step5_gz_headless_probe.py` |
| **SciPy (`scipy.optimize.linear_sum_assignment`)** | Scientific optimization library | Solves optimal $O(N^3)$ bijective assignment between drones and formation slots | `swarmnet_v2/swarmnet_ros2/Dockerfile`, `swarmnet_master/assignment.py` (listed in v1 `requirements.txt`, unused in v1) |
| **NumPy** | Numerical array library | Builds dense cost matrices and manipulates raw image buffers | `swarmnet_master/assignment.py`, `camera_bridge_node.py`, `gz_camera_bridge.py` (listed in v1 `requirements.txt`, unused in v1) |
| **Leaflet (`1.9.4`)** | Browser interactive map JS/CSS library (CDN + OSM tiles) | Renders live drone lat/lon markers, trails, goal crosshair, and click-to-go / click-lead UI | `swarmnet_master/map_ui_node.py` (`LEAFLET_HTML`), tested via `test_map_ui.py` and `step4_map_ui_verify.json` |
| **FFmpeg + Pillow (`PIL`)** | Video transcoding CLI + Python imaging library | On-demand MJPEG/RTSP decode, frame scaling (`<=640x480`), FPS cap (`<=10`), and JPEG re-encoding | `swarmnet_v2/swarmnet_ros2/Dockerfile`, `camera_bridge_node.py`, `gz_camera_bridge.py`, `mjpeg_fixture_server.py` |
| **PyYAML** | YAML parser | Loads calibrated per-vehicle `local_origin_world_enu` parameter files in `MasterNode` | `swarmnet_v2/swarmnet_ros2/Dockerfile`, `master_node.py` (`_load_geo_ref_origin`), `fleet_hover_control.py` |
| **ZeroMQ (`pyzmq`)** | Asynchronous socket library (v1) | Peer-to-peer `PUSH`/`PULL` RPCs and `PUB`/`SUB` broadcasts between v1 drones, visualizer, and dashboard | `requirements.txt`, `swarmnet/comms/messenger.py`, `swarmnet/viz/{pygame_viz.py, dashboard.py}` |
| **Pygame / Flask / Matplotlib** | 2D GUI / web framework / plotting (v1 & host v2) | v1 2D canvas + sliders (`pygame_viz.py`), v1 web UI (`dashboard.py` + `index.html`), v1 PNG charts (`exporter.py`) | `requirements.txt`, `swarmnet/viz/*`, `swarmnet/metrics/exporter.py` (v2 uses stdlib `http.server`, no Flask) |
| **`pytest` & `pytest-cov`** | Python test runner & coverage tool | Runs all `75` v1 tests and `207` v2 unit/HTTP tests (`282` total in `2.51 s`) | `requirements.txt`, `tests/test_*.py`, `swarmnet_v2/tests/test_*.py` |
| **PyTorch (`torch`) / OpenCV (`cv2`) / `px4_msgs` ROS2 runtime** | Deep learning / computer vision / direct PX4 DDS | **NOT USED in active v1 or v2 code.** `torch` and `cv2` do not appear anywhere; MAPPO is deferred; `uXRCE-DDS` + `px4_msgs` are built in ROS2 container but only used by Step 3 smoke script `flight_cycle.py` (fleet flight uses MAVROS2). | None in `swarmnet/` or `swarmnet_v2/swarmnet_ros2/swarmnet_{master,follower,metrics}` (`flight_cycle.py` only) |

---

## 5. Algorithms & Formulas

### 5.1 Hungarian Assignment (v2)
* **Where:** `assign_hungarian()`, `build_cost_matrix()`, `reassign_formation()` in [`assignment.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/assignment.py)
* **Idea:** Given $M$ active drones and $K \ge M$ target formation slots, pair each drone to a distinct slot so the sum of straight-line 3D distances flown is minimum, reducing collisions and travel energy when changing shape or rebalancing after a drone loss.
* **Formula:** Sort active drone IDs $d_0 < \dots < d_{M-1}$, form cost matrix $C \in \mathbb{R}^{M \times K}$ with $C_{r,c} = \|p_{d_r} - s_c\|_2$, and solve $\min_{\pi} \sum_{r=0}^{M-1} C_{r,\pi(r)}$ via `scipy.optimize.linear_sum_assignment(C)`. When a drone is lost, `reassign_formation()` regenerates a smaller preset of size $M$ first.
* **Worked Example:** Drones at `d1=(0,0,2.5)`, `d2=(2,0,2.5)` and slots `s0=(2,0,2.5)`, `s1=(0,0,2.5)`. Matrix $C = \begin{bmatrix} 2.0 & 0.0 \\ 0.0 & 2.0 \end{bmatrix}$. Naive ID order costs `2.0 + 2.0 = 4.0 m`; Hungarian chooses `d1 -> s1`, `d2 -> s0` for optimal total cost `0.0 m`.

### 5.2 Formation Presets (v2 & v1)
* **Where (v2):** `preset_slots()`, `lead_follower_slots()` in [`formation.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/formation.py)
* **Formulas (v2 `preset_slots` around `(cx, cy, altitude_m)`, defaults `spacing=2.0 m`, `grid_width=10`):**
  - `grid`: `n_rows = ceil(n / w)`, `row, col = divmod(idx, w)`, `row_w = min(w, n - row*w)`, `x = cx + (col - (row_w - 1)/2)*s`, `y = cy + (row - (n_rows - 1)/2)*s`.
  - `line`: `x = cx + (idx - (n - 1)/2)*s`, `y = cy`.
  - `v`: step $d = s/\sqrt{2}$; `idx=0` at `(0,0)`; `idx>=1` uses `arm_rank = (idx+1)//2`, `side = -1` (odd) or `+1` (even), raw `(side*arm_rank*d, -arm_rank*d)`, then subtracts `mean_y` so centroid stays at `cy`.
  - `circle`: if `n==1`, `(cx, cy)`; else $R = \frac{s}{2\sin(\pi/n)}$ and $\theta_k = \frac{\pi}{2} - \frac{2\pi k}{n}$, `(cx + R cos(theta_k), cy + R sin(theta_k))`. Adjacent chord distance equals `spacing` exactly.
  - `lead_follower_slots`: reserves `(cx, cy, altitude_m)` for lead; places followers on concentric grid rings (`ring=1,2,...`), alternating `line` arms, unshifted `-arm_rank*d` `V` arms, or circle with $R = \max(s, s / (2\sin(\pi/n_f)))$.
* **Where (v1):** `formation_offset()`, `formation_target()` in [`swarmnet/flocking/formation.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/flocking/formation.py) (default `spacing=60.0` units; `v`, `grid`, `circle`; re-ranks live IDs continuously).
* **Worked Example (`circle`, `n=4`, `s=2.0 m` at origin):** $R = 2.0 / (2 \sin(\pi/4)) = 2.0 / \sqrt{2} \approx 1.4142\text{ m}$. Slots at `(0, 1.414)`, `(1.414, 0)`, `(0, -1.414)`, `(-1.414, 0)`. Chord `hypot(1.414, 1.414) = 2.000 m`.

### 5.3 Virtual Leader & Error-Aware Slowdown (v2 Waypoint Missions)
* **Where:** `VirtualLeader.error_speed_scale()`, `VirtualLeader.step()` in [`virtual_leader.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/virtual_leader.py)
* **Idea:** Moves the formation center along a straight line at bounded speed/accel while decelerating smoothly to zero at the goal, and throttles or pauses if the worst drone lags behind.
* **Formulas (`v_max=1.5 m/s`, `a_max=0.75 m/s^2`, `e_slow=1.0 m`, `e_pause=2.5 m`, `pause_timeout=10.0 s`):**
  $$\text{scale}(e_{\max}) = \begin{cases} 1.0 & e_{\max} \le 1.0 \\ 0.0 & e_{\max} \ge 2.5 \\ \dfrac{2.5 - e_{\max}}{2.5 - 1.0} & 1.0 < e_{\max} < 2.5 \end{cases}$$
  $$h = \frac{1}{2} a_{\max} \Delta t, \quad v_{\text{brake}} = \max\left(0,\; -h + \sqrt{h^2 + 2 a_{\max} d_{\text{rem}}}\right), \quad v_{\text{target}} = \min(v_{\max}\cdot\text{scale},\; v_{\text{brake}})$$
  Speed ramps by $\pm a_{\max}\Delta t$ toward $v_{\text{target}}$; if `scale == 0` continuously for `> 10.0 s`, transitions to `HALTED_ERROR_TIMEOUT` (aborts goal). Settles to `ARRIVED` when `d_rem <= 0.03 m`, `speed <= 1e-6`, and `e_max <= goal_tolerance_m`.
* **Worked Example (`dt=0.1 s`):** Suppose `e_max = 1.75 m`: `scale = (2.5 - 1.75)/1.5 = 0.50`, limiting cruise to `1.5 * 0.50 = 0.75 m/s`. If `scale = 1.0` and remaining distance is `d_rem = 0.75 m`, then `h = 0.5*0.75*0.1 = 0.0375`, `v_brake = -0.0375 + sqrt(0.0375^2 + 2*0.75*0.75) = 1.0238 m/s`, so `v_target = min(1.5, 1.0238) = 1.0238 m/s`.

### 5.4 Lead Drone Filter, Feed-Forward, Leash, Brake Scale & Deadman (v2)
* **Where:** `LeadDroneController._update_lead_filter()`, `_compute_follower_clearance_scale()`, `_step_lead_kinematics()`, `step()` in [`lead_drone.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/lead_drone.py)
* **Idea:** Smooths the lead drone's noisy GPS/MAVROS pose and velocity before placing follower slots around it, limits command lead distance (`0.35 m` leash) so followers never trail an unreachable phantom setpoint, brakes the lead if moving directly toward a close follower, enforces a `0.50 s` teleop deadman stop, and lifts crossing followers over peers during lead swaps.
* **Formulas (`alpha_pos=0.70`, `alpha_vel=0.65`, `ff_deadband=0.03 m/s`, `max_ff=2.0 m/s`, `leash=0.35 m`, `soft=2.0 m`, `stop=1.4 m`, `deadman=0.50 s`):**
  - EMA Filter: $\hat{p}_k = (1-\alpha_p)\hat{p}_{k-1} + \alpha_p p_k$, $\hat{v}_{\text{raw}} = (1-\alpha_v)\hat{v}_{k-1} + \alpha_v v_k$ (zeroed below `0.03 m/s`, clamped to `2.0 m/s`).
  - Follower Clearance Scale: For each follower at relative XY $r$ within `d_xy < 2.0 m` and closing cosine $r \cdot \hat{u} / d_{xy} > 0.25$: $\text{scale}_f = \text{clamp}((d_{xy} - 1.4) / (2.0 - 1.4), 0, 1)$, taking $\min_f \text{scale}_f$.
  - Leash Clamp: If $\|p_{\text{next},xy} - \hat{p}_{xy}\|_2 > 0.35\text{ m}$, project onto the circle of radius `0.35 m` centered at $\hat{p}_{xy}$.
  - Geofence Clamp: Effective lead radius $R_{\text{safe}} = \max(1.0, 150.0 - \max_f \|s_{f,xy}\|)$.
  - Teleop Deadman: If `now_mono - teleop_received_mono > 0.50 s`, desired velocity zeroes and ramps down at `0.4 m/s^2` until `LEAD_DEADMAN_STOPPED`.
* **Worked Example:** Old `filtered_pos_x = 1.00 m`, new `measured_pos_x = 1.20 m` -> `0.30*1.00 + 0.70*1.20 = 1.14 m`. If lead moves East `(1,0)` with a follower at `(+1.7, 0) m` ahead, closing cosine is `+1.0 > 0.25` and `scale = (1.7 - 1.4) / (2.0 - 1.4) = 0.50` (halving lead max speed to `0.75 m/s`).

### 5.5 Coordinate Frame Conversions (v2)
* **Where:** [`frames.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/frames.py) (`local_enu_to_px4_ned`, `LocalFrame`) and [`geo.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/geo.py) (`geodetic_to_ecef`, `ecef_to_geodetic`, `WorldGeoReference`)
* **Idea:** PX4 works inside NED centered on its own boot/EKF origin, MAVROS works in local ENU around that same origin, the swarm formation works in shared Gazebo World ENU `(0,0,0)`, and Map UI clicks arrive in WGS-84 `(lat, lon)`.
* **Formulas:**
  1. `local ENU <-> PX4 NED`: `(e, n, u) <-> (n, e, -u)`.
  2. `local ENU <-> world ENU`: $p_w = p_k + o_k$, calibrated via $o_k = p_{w,\text{gt},k} - p_{k,\text{mavros}}$.
  3. `Geodetic (WGS-84) <-> ECEF` (`a=6378137.0 m`, `f=1/298.257223563`): forward prime vertical radius $N(\phi)=a/\sqrt{1-e^2\sin^2\phi}$ gives $(X,Y,Z)$; inverse uses Bowring's closed form (`atan2` on $\theta$); ENU <-> ECEF rotates around $(\phi_0,\lambda_0)$ anchored to world `(0,0,0)` via 4 fixed-point iterations in `WorldGeoReference.from_px4_home()`.
* **Worked Example:** Vehicle 1 spawns at world ENU `(-2.0, 0.0, 0.0)` and MAVROS reports `(0.015, -0.001, -0.008)` -> `origin = (-2.015, +0.001, +0.008)`. At hover world ENU `(-2.0, 0.0, 2.5)`, local ENU is `(+0.015, -0.001, +2.492)`, which converts to PX4 NED `(-0.001, +0.015, -2.492)`.

### 5.6 Safety, Geofence & Virtual No-Fly Checks (v2)
* **Where:** [`safety.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/safety.py) (`SafetyMonitor.check`), [`mission_guard.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/mission_guard.py) (`check_geofence`), [`nofly_planner.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/nofly_planner.py) (`inflate_polygon_beveled`, `plan_around_nofly_zones`)
* **Idea:** `SafetyMonitor` passively audits measured `DroneState` snapshots at 10 Hz (logging `SAFETY_VIOLATION` warnings; **not** an active ORCA repulsion controller), while `check_geofence` validates goals/routes inside a runtime-movable fence inside Gazebo's `±250 m` flat ground plane, and `nofly_planner` routes formation centers around beveled virtual-only exclusion polygons (`"Virtual no-fly zones only (no physical Gazebo obstacles)."`).
* **Formulas:** Violation if any healthy pair has $\|p_i - p_j\|_2 < 1.2\text{ m}$ (`MIN_SEPARATION`) or any speed $\|v_i\|_2 > 3.0\text{ m/s}$ (`VELOCITY_LIMIT`). Geofence passes iff `1.0 <= z <= 30.0`, $\|(g_x, g_y) - c_{xy}\|_2 \le R_{\text{fence}}$ (`150.0 m` default, inside `|x|,|y| <= 250 m`), and $\|(g_x+dx_k, g_y+dy_k) - c_{xy}\|_2 \le R_{\text{fence}}$ for every slot offset. Polygons inflate outward by `formation_bounding_radius_m + safety_margin_m` (`2.236 + 1.0 = 3.236 m` for `N=5` `grid`) with corner tangents $d / \cos(\phi/2)$ and shortest-path Dijkstra on a geofence-bounded visibility graph.
* **Worked Example:** Drones at `(0,0,2.5)` and `(0.85,0,2.5)` give separation `0.85 m < 1.2 m` -> `MIN_SEPARATION` logged. Goal `(149, 0)` around home `(0, 0)` with circle radius `2.0 m` places slot at `151.0 m > 150.0 m` -> `REJECTED_GEOFENCE`.

### 5.7 Health / Staleness, Degraded Safe Loiter & Fault Injection (v2)
* **Where:** `Telemetry` ([`telemetry.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/telemetry.py)), `HealthMonitor` ([`health_monitor.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/health_monitor.py)), `DegradedLoiterController` ([`degraded_loiter.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/degraded_loiter.py)), `FaultInjector` ([`fault_injector.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/fault_injector.py)).
* **Formulas:**
  - `Telemetry`: `alive = comms_healthy = connected and fresh(pos, <2.0s) and fresh(vel, <2.0s)`, with `connected = hb_state and age < 4.0s` (in `FollowerNode`). `battery_valid = connected and fresh(bat, <5.0s)` is separate.
  - `HealthMonitor`: `HEALTHY -> LOST` if silence `>= 2.5 s` (`1.5 s` for mission halt) or `alive=False` or `nonfinite_pose`; `LOST -> HEALTHY` requires continuous healthy streak `>= 0.5 s` (`recovery_hold_s`).
  - `DegradedLoiterController`: When `behavior_mode == "degraded_safe_loiter"`, `z >= 1.0 m`, and `/swarm/desired_formation` age `> 1.5 s`, locks XY at measured position and sets `z = nominal_z + 1.5 m`. Once fresh commands + `master_healthy` hold `>= 0.5 s`, enters `RECOVERING_DESCENT` descending at `0.75 m/s` until `|z_cmd - desired_z| <= 0.05 m`.
  - `FaultInjector`: Samples `K` faulted IDs from `1..N` via `random.Random(seed).sample`, then drops packets if `rng.random() < drop_rate` during `[start_mono, end_mono)`.
* **Worked Example:** Pose/velocity stream stops at `t=10.0 s`; at `t=12.0 s` (`age=2.0s`), `FollowerNode` publishes `alive=False`. `MasterNode` either sees `alive=False` immediately (`~1.2-2.0 s` total latency observed in live tests) or trips its `2.5 s` deadline and rebalances the `N-1` survivors.

### 5.8 Camera Projection & Overlay (v2 — NOT IMPLEMENTED / UNVERIFIED)
* **Actual Code Status:** Camera streaming (`Step 4` & `Step 5` + dual-camera `Step 1`) is implemented ONLY for video transport: [`drone_spawn.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/drone_spawn.py) writes run-local SDF overrides changing PX4's `mono_cam` from `1280x960 @ 30 Hz` with shadows to `640x480 @ 5 Hz` with shadows off (`--camera-shadows` default false), [`gz_camera_bridge.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/gz_camera_bridge.py) serves HTTP MJPEG on `:17050/video` while **explicitly skipping `camera_info`**, and [`camera_bridge_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/camera_bridge_node.py) + [`map_ui_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/map_ui_node.py) display up to 2 MJPEG streams in the web dock. **3D-to-2D goal projection, camera intrinsics/extrinsics math, roll/pitch/yaw fields in `DroneState.msg`, and image target overlays are NOT implemented and remain unverified** (planned for unstarted UI extension Steps 4–5).
* **Conceptual Reference (Unimplemented — Standard Pinhole Model Only):** A target $(X_c, Y_c, Z_c)$ in camera frame ($Z_c > 0$ forward) would project to pixels $u = f_x \frac{X_c}{Z_c} + c_x$, $v = f_y \frac{Y_c}{Z_c} + c_y$, where $f_x = \frac{W}{2\tan(\text{HFOV}/2)}$. Generic illustration at `W=640`: assuming a 90° horizontal FOV (`tan(45°)=1`), $f_x = 320\text{ px}$ and $c_x = 320\text{ px}$; a target `10 m` ahead and `2 m` right gives $u = 320 \cdot (2/10) + 320 = 384\text{ px}$. **(Unverified generic example — not present in code.)**

### 5.9 Raft Consensus, Gossip Merge, Reynolds Flocking & Bidding (v1)
* **Where:** [`raft.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/raft.py), [`election.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/election.py), [`heartbeat.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/consensus/heartbeat.py), [`state_table.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/gossip/state_table.py), [`gossip_agent.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/gossip/gossip_agent.py), [`reynolds.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/flocking/reynolds.py), [`allocator.py`](file:///Users/dharavbhatt/swaram_net/swarmnet/tasks/allocator.py).
* **Formulas:**
  - **Raft Quorum & Election Timeout:** Candidate becomes leader when $|\text{votes}| \ge \lfloor N/2 \rfloor + 1$ (`has_majority`); follower timeout clamped by `raft.py:67` to `>= 3 * heartbeat_interval_ms` (`[500, 900] ms` by `config.ini` vs `100 ms` heartbeat). Log grants vote only if `candidate_term >= current_term`, `voted_for in {None, cid}`, and `(cand_last_term, cand_last_idx) >= (our_last_term, our_last_idx)`. Leader commits `idx` once majority match and `entry.term == current_term`.
  - **Gossip LWW Merge:** For incoming `StateTableEntry`, accept iff `current is None or incoming.timestamp > current.timestamp`; expire entries where `now - timestamp > 2.0 s`. Every `200 ms`, pushes full table to `fanout = 2` alive peers -> exponential spread in $O(\log N)$ rounds.
  - **Reynolds Flocking:** Neighbors within `NEIGHBOR_RADIUS = 100.0`:
    $$\hat{f}_{\text{sep}} = \text{norm}\!\left(\sum_{0 < d_j < 30} \frac{\text{norm}(p - p_j)}{d_j}\right), \quad \hat{f}_{\text{ali}} = \text{norm}(\bar{v} - v), \quad \hat{f}_{\text{coh}} = \text{norm}(\bar{p} - p), \quad \hat{f}_{\text{way}} = \text{norm}(t - p)$$
    $$v_{\text{new}} = \text{limit}(v + 1.5\hat{f}_{\text{sep}} + 1.0\hat{f}_{\text{ali}} + 1.0\hat{f}_{\text{coh}} + 2.0\hat{f}_{\text{way}},\; 5.0), \quad p_{\text{new}} = p + v_{\text{new}}\cdot \Delta t_{\text{ticks}}$$
  - **Contract Net Bid Score (`bid_score`):** $\text{score} = 0.5 \cdot \max(0, \text{battery}) + \frac{0.5}{\max(\text{dist}, 1.0)}$. Winner minimizes `(-score, bidder_id)` after `500 ms`.
* **Worked Examples:**
  - Raft at `N=5`: quorum `5//2 + 1 = 3` (tolerates `2` crashes).
  - Flocking 1 tick from rest `v=(0,0)` with target far East (`way=(1,0)`) and 1 close neighbor at `(10,0)` (`sep=(-1,0)`, `ali=coh=(0,0)`): $v_{\text{new}} = 1.5(-1,0) + 2.0(1,0) = (+0.5, 0.0)$.
  - Task bid with `battery=80.0%`, `dist=4.0`: `0.5*80 + 0.5*(1/4) = 40.125`.

---

## 6. Key Parameters & Thresholds

### SwarmNet v2 Parameters

| Parameter | Default Value | Unit | Where Set (Code Authority) | Effect if Raised | Effect if Lowered |
| --- | --- | --- | --- | --- | --- |
| `spacing_m` | `2.0` (`2.0` in launch/step scripts) | `m` | `formation.py:12`, `master_node.py:60` | Wider footprint; safer separation; may hit `150 m` geofence sooner | Tighter pack; risk of `< 1.2 m` `MIN_SEPARATION` breaches & rotor downwash |
| `stale_timeout_s` | `2.5` (`1.5` for `mission_stale_timeout_s`) | `s` | `health_monitor.py:61`, `master_node.py:64,77` | Slower loss rebalance (`drone kill`); tolerates transient DDS jitter | Premature false `LOST` rebalances on brief scheduler hiccups |
| `recovery_hold_s` | `0.5` | `s` | `health_monitor.py:62`, `master_node.py:65` | Demands longer stable telemetry before re-adding recovered drone | Faster rejoin, risk of rapid `LOST <-> HEALTHY` assignment flapping |
| `telemetry_timeout_s` / `heartbeat_timeout_s` / `battery_timeout_s` | `2.0` / `4.0` / `5.0` | `s` | `telemetry.py:23-25`, `follower_node.py:35-37` | Masks frozen PX4/MAVROS streams longer | False unhealthy flags when MAVROS/PX4 stalls briefly (esp. under low RTF) |
| `min_separation_m` / `max_speed_mps` | `1.2` / `3.0` | `m` / `m/s` | `safety.py:55-56`, `master_node.py:66-67` | Flags more/fewer violations (note `min_separation_m` flags earlier; `max_speed` flags later) | Stricter/looser safety alerting (passive logger only) |
| `leader_max_speed_mps` / `leader_max_accel_mps2` | `1.5` / `0.75` (`0.4` in lead mode) | `m/s`, `m/s^2` | `virtual_leader.py:23-24`, `lead_drone.py:27-28`, `master_node.py` | Faster transit, higher follower lag & overshoot | Gentler maneuvers, smaller formation distortion, longer travel |
| `error_slowdown_m` / `error_pause_m` / `pause_timeout_s` | `1.0` / `2.5` / `10.0` | `m` / `m` / `s` | `virtual_leader.py:26-28`, `master_node.py:71-73` | Lets fleet stretch farther before slowing/pausing; waits longer to abort | Aggressively throttles leader whenever wind/lag pushes drones > threshold |
| `goal_tolerance_m` | `0.30` (`master_node`/`lead_drone`), `0.5` (`VirtualLeaderConfig`) | `m` | `master_node.py:70`, `lead_drone.py:29`, `virtual_leader.py:25` | Arrives sooner even with steady wind/tracking bias | May stay `MOVING` / settle longer if steady error exceeds tight radius |
| `geofence_radius_m` / `min..max_altitude_m` | `150.0` / `1.0..30.0` | `m` | `mission_guard.py:14-16`, `master_node.py:74-76` | Permits longer missions (world plane is `250 m` half-extent) | Restricts mission radius tightly inside Gazebo visual plane |
| `filter_alpha_pos` / `filter_alpha_vel` | `0.70` / `0.65` | unitless `(0,1]` | `lead_drone.py:32-33`, `master_node.py:85-86` | Less lag on moving lead anchor, slightly higher setpoint jitter (`0.0023 m`) | Smoother follower targets but larger spatial/temporal follower lag |
| `cmd_leash_m` / `deadman_timeout_s` | `0.35` / `0.50` | `m` / `s` | `lead_drone.py:30,36`, `master_node.py:84,87` | Lead command pulls further ahead (`leash`); longer coast after teleop key release | Tighter lead tracking (`leash`); snappier teleop emergency stop |
| `follower_brake_start_m` / `follower_brake_stop_m` | `2.0` / `1.4` | `m` | `lead_drone.py:37-38`, `master_node.py:88-89` | Starts braking earlier when lead drives toward followers | Permits closer manual lead approach toward followers |
| `t_degrade_s` / `safe_altitude_offset_m` / `descent_rate_mps` | `1.5` / `1.5` / `0.75` | `s`, `m`, `m/s` | `degraded_loiter.py:13-17`, `follower_node.py:42-45` | Tolerates longer outage without climbing (`t_degrade_s`); larger vertical buffer | Triggers false safe climbs on brief pauses (`<= 2 s` penalty); faster descent |
| Camera `width x height @ fps` / `MAX_ACTIVE_CAMERA_STREAMS` | `640x480 @ 5 Hz` (bridge `10 Hz`) / `2` | px, Hz, count | `drone_spawn.py:35-37`, `camera_bridge_node.py:25-29` | Higher visual sharpness & bandwidth; rapidly collapses software Ogre2 RTF (`0.0087` at `1280x960@30`) | Lower Gazebo CPU & higher RTF |

### SwarmNet v1 Parameters (`config.ini` & `swarmnet/core/config.py`)

| Parameter | Default Value | Unit | File | Effect if Raised | Effect if Lowered |
| --- | --- | --- | --- | --- | --- |
| `BASE_PORT` / `DASHBOARD_PORT` | `5600` / `5000` | TCP port | `config.ini:2-3` | Shifts ZMQ `PULL` (`5600+i`), `PUB` (`5700+i`) or Flask HTTP port | Avoids port collisions on busy laptops |
| `HEARTBEAT_INTERVAL_MS` / `ELECTION_TIMEOUT_MIN..MAX_MS` | `100` / `500..900` | `ms` | `config.ini:8-10` | Lower Raft heartbeat traffic but slower failover | Faster failover (note `raft.py:67` enforces `min >= 3*heartbeat`) |
| `GOSSIP_INTERVAL_MS` / `GOSSIP_FANOUT` / `ENTRY_TIMEOUT_MS` | `200` / `2` / `2000` | `ms`, peers, `ms` | `config.ini:13-15` | More peers or faster tick -> faster convergence, higher message rate | Slower propagation; shorter timeout triggers false dead-node expiry |
| `MAX_SPEED` / `W_SEP` / `W_ALI` / `W_COH` / `W_WAY` | `5.0` / `1.5` / `1.0` / `1.0` / `2.0` | units/tick, weight | `config.ini:18-24` | Faster transit; raising `W_SEP` keeps wider spacing at cost of formation error | Smoother slow flight; lowering `W_WAY` weakens slot tracking |

---

## 7. The 10 Functions Most Worth Reading

| # | Symbol & Location | Why Read It |
| --- | --- | --- |
| 1 | `MasterNode._on_tick` ([`master_node.py:509-620`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/master_node.py#L509-L620)) | Shows the entire 10 Hz swarm brain: health evaluation, safety violation check, lead-vs-virtual-leader dispatch, and Hungarian formation publishing. |
| 2 | `FollowerNode.publish_hold_setpoint` ([`follower_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_follower/swarmnet_follower/follower_node.py)) | Reveals the safety-critical 20 Hz MAVROS setpoint loop: connection gating, `DegradedLoiterController` override, offboard fault injection, and world->local transform. |
| 3 | `LeadDroneController.step` ([`lead_drone.py:378-544`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/lead_drone.py)) | Clean example of real-world robotics pragmatism: EMA filtering, follower braking, `0.35 m` setpoint leash, velocity feed-forward, and 2-phase elevator swap deconfliction. |
| 4 | `VirtualLeader.step` ([`virtual_leader.py:154-241`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/virtual_leader.py)) | Clean discrete trapezoidal kinematics with quadratic stopping-distance braking (`v_brake`) and fleet error throttling/timeout. |
| 5 | `assign_hungarian` ([`assignment.py:69-106`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/assignment.py)) | Concise `scipy.optimize.linear_sum_assignment` integration showing exact Euclidean cost construction and deterministic ID sorting. |
| 6 | `WorldGeoReference.from_px4_home` ([`geo.py:137-172`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/geo.py)) | Demonstrates aligning a flat Gazebo ENU tangent plane to WGS-84 ECEF coordinates to `< 1e-9 m` using PX4's `HomePosition`. |
| 7 | `HealthMonitor.evaluate` ([`health_monitor.py:114-185`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/health_monitor.py)) | Textbook staleness state machine (`UNKNOWN/HEALTHY/LOST`) using monotonic clocks (`time.monotonic()`), non-finite guards, and hysteresis (`recovery_hold_s`). |
| 8 | `px4_config.scripts.drone_spawn.spawn` ([`drone_spawn.py:207-284`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/px4_config/scripts/drone_spawn.py)) | Shows how PX4 SITL instances coordinate Gazebo server vs standalone startup, unique ports/namespaces, and run-local SDF camera patching. |
| 9 | `MapUINode` & `CameraStreamHub` ([`map_ui_node.py`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/swarmnet_ros2/swarmnet_master/swarmnet_master/map_ui_node.py)) | Explains how a Python HTTP server bridges browser clicks, telemetry snapshots, and up to 2 on-demand MJPEG streams onto `rclpy` threads safely. |
| 10 | `DroneNode._tick` ([`swarmnet/core/drone_node.py:172-225`](file:///Users/dharavbhatt/swaram_net/swarmnet/core/drone_node.py)) | Best single entry point for SwarmNet v1: drains ZeroMQ once per 1 ms tick and multiplexes Raft, Contract Net bids, gossip, and flocking. |

---

## 8. How to Run, Test, and Read Results

### Run Commands

```bash
# 1. Host unit tests (both v1 + v2; 300 tests pass in ~2.3s)
./venv/bin/pytest -q tests/ swarmnet_v2/tests/

# 2. SwarmNet v1 simulation (5 drones + Pygame + Flask dashboard at http://127.0.0.1:5000)
./venv/bin/python launcher.py --n 5 --seed 42
./venv/bin/python -m swarmnet.metrics.exporter --benchmark all   # PNGs & gossip_metrics.csv in metrics/

# 3. SwarmNet v2 Docker setup & ROS2 build (from swarmnet_v2/)
./venv/bin/python swarmnet_v2/scripts/step1_gate.py --attempt 1   # Verify ARM64 pins & build images
cd swarmnet_v2
bash scripts/clean_sim.sh                                         # Always reset state before live v2 runs

# 4. Run v2 N=5 live simulation + Map/Camera UI (http://127.0.0.1:8080/)
../venv/bin/python scripts/step4_map_ui_live.py --setup-only --phone-fixture

# 5. Reproduce key verified v2 evaluations (run from swarmnet_v2/ with Docker Desktop running)
../venv/bin/python scripts/part1_step1_verify.py                  # N=5 grid -> V -> circle transitions
../venv/bin/python scripts/part1_step2_verify.py                  # N=5 PX4 kill & rebalance
../venv/bin/python scripts/part1_step3_verify.py                  # N=5 close-approach safety test
../venv/bin/python scripts/step1_lead_verify.py                   # N=5 lead drone 1 -> 3 switch
../venv/bin/python scripts/step2_lead_control_verify.py           # N=5 lead click-to-go, deadman, geofence, stale freeze
../venv/bin/python scripts/step3_lead_track_verify.py             # N=5 20m moving lead follower lag
../venv/bin/python scripts/step1_dual_camera_verify.py            # N=5 dual gz + fixture phone camera streams
../venv/bin/python scripts/ext1_geofence_verify.py               # N=5 movable runtime geofence & rejections
../venv/bin/python scripts/ext3_route_verify.py                  # N=5 4-point corner-limited waypoint route
../venv/bin/python scripts/part_b_relocate_verify.py             # N=5 6,344 km relocation + route & Gz camera re-test
../venv/bin/python scripts/ext4_nofly_verify.py                  # N=5 virtual-only no-fly polygon detour flight
../venv/bin/python scripts/step_c_sweep.py --suite all            # Step C 5-seed fault sweeps (long runtime)
../venv/bin/python scripts/step_d_scaling_sweep.py --repeats 3    # Step D 3x scaling N=1,2,5,10 (long runtime)
```

### Reading Saved CSVs & Evidence Files
* **v1 CSVs & Plots ([`metrics/`](file:///Users/dharavbhatt/swaram_net/metrics/)):** Each `drone_<id>_metrics.csv` contains rows with header `event_type,timestamp,value,swarm_size,drone_id,packet_loss` (`event_type in {"election","gossip","formation","message_rate"}`). `exporter.py` merges them into `gossip_metrics.csv` and writes 4 PNG charts (`election_time_vs_swarm_size.png`, `gossip_convergence_vs_swarm_size.png`, `formation_error_vs_packet_loss.png`, `message_throughput_per_node.png`).
* **v2 Metrics CSV Schema (`swarmnet_v2/logs/evidence/*metrics.csv`, `stats.py`):** 20 columns written at 10 Hz by `metric_collector.py`:
  `wall_time_s, elapsed_wall_s, sim_time_s, gz_rtf, drone_id, gt_x, gt_y, gt_z, est_x, est_y, est_z, target_x, target_y, target_z, truth_error_m, est_error_m, estimator_error_m, battery_valid, alive, comms_healthy`
  *(Use `truth_error_m = ||gt - target||_2` rather than `est_error_m` so autopilot estimator drift cannot hide real physical errors.)*
* **v2 Summary JSON (`*summary.json`) & Resource CSV/JSON (`*resources*.{csv,json}`):** Contains `real_time_factor` (`duration_sim_s / duration_wall_s`), `mean_gz_rtf`, `min_separation_m`, `truth_error.{rms_m, p95_m, max_m}`, `battery_freeze_drones`, and `per_drone` stats; resource summaries log `peak_total_ram_gib`, `mean/peak_total_cpu_pct`, and per-container `swarmnet_px4` / `swarmnet_ros2` usage.

---

## 9. Known Limitations, Bugs Hit, and Verified vs. Unverified Matrix

### Major Bugs Encountered & Resolved (or Open)
1. **PX4 `BatterySimulator` Freeze at Scale (`OPEN`):** On `N=10` (and `16/80` longer `N=5` trials), PX4 `BatterySimulator` stops publishing `battery_status` in uORB after arming on random instances, triggering `Preflight Fail: Battery unhealthy`. Stopping ULog on `px4_instance != 0` and staggering takeoff above `1.5 m` kept RTF `~0.99` but did not eliminate the freeze; `telemetry.py` now decouples `battery_valid` (`5.0 s`) from pose/vel `alive` (`2.0 s`) while logging freezes explicitly.
2. **Docker Desktop Memory (`7.65 GiB`) & ROS2 CPU Quota Saturation:** Host Docker VM stayed at `7.65 GiB` (below the `10 GiB` request). Raising `ros2_nodes` from `1.5 GiB / 1 CPU` (where `N=10` hit `OOMKilled`) to `3 GiB / 3.0 CPUs` enabled `N=10` (`2.62 GiB` peak RAM), but `swarmnet_ros2` still averaged `304.6%` CPU (`320.4%` peak) against its `3.0`-core cap.
3. **Headless Software-Rendered Camera (`Ogre2`/`llvmpipe`) Limit:** Stock PX4 `1280x960 @ 30 Hz` camera with shadows collapsed `N=5` Gazebo RTF to `0.0087` and broke MAVROS heartbeats. Patched SDF defaults (`640x480 @ 5 Hz`, shadows off) achieve `gz_rtf ~ 0.945-0.975` at `N=5` with `1` camera drone (`0.708` during dual-stream load test, `+42-44%` PX4 CPU, `+0.46-0.48 GiB` RAM) and remain **limited to 1 Gazebo camera drone** (`<= ~0.8` RT in idle startup; never mix with `N > 5` or Step C/D sweeps).
4. **Telemetry & Bridge Edge Bugs Fixed:** `NAV_DLL_ACT=2` blocked SITL arming without GCS; PX4 relative `rcS` broke when instance working dir differed; CycloneDDS default `MaxAutoParticipantIndex=9` blocked `N >= 5` discovery (raised to `120`); MAVROS2 published velocity with `frame_id="base_link"` rather than `"map"` (`follower_node.py` fixed); `heartbeat_timeout_s` raised to `4.0 s` so camera stalls don't drop `alive`; `Step 4/5` drivers had `frame` / `tail_msgs` / `Node.publishers` bugs later fixed.
5. **Step C `degraded_safe_loiter` Negative Tradeoffs:** Outperformed `hold_last_command` on `4-12 s` outages (`0/25` breaches `< 0.70 m` vs `7` breaches incl. a `26.41 m` knockback), **but** underperformed on short `2.0 s` outages (`60%` vs `80%` pass; `4.45 s` vs `2.04 s` recovery) and caused `3/25` `< 1.20 m` failures (`1.1-1.4 s`, min `0.831 m`) while descending vertically at pre-outage `locked_xy` over neighboring `circle` slots.
6. **Simulated Environment & Virtual Extensions Limits:** No Gazebo wind plugin, no GPS spoofing/RF hardware propagation, no physical obstacles at virtual no-fly polygons (`"Virtual no-fly zones only (no physical Gazebo obstacles)."`), and **Virtual Hits are purely visual/UI alerts (`"Virtual hit only — nothing physical happens in Gazebo."`)** where Gazebo vehicles continue flying normally. Container `https://overpass-api.de/api/interpreter` queries timed out (`15 s`/`25 s`), so OSM building loads in this offline/sandboxed container use bundled Zürich fixture `osm_zurich_buildings_fixture.json` (ODbL attribution retained, `allow_building_fly_over=False` default, unknown heights always block). Flat `±250 m` Gazebo ground plane around active home requires clean restart (`107.67 s`), and active `CorridorController` uses `min_single_file = 2.50 m` with `0.45x` squeeze speed scaling and passive `SafetyMonitor` checking.

### Verified vs. Unverified Matrix

| Capability / Claim | Status | Measured Evidence / Exact Gap |
| --- | --- | --- |
| **Host unit tests (`v1` + `v2`)** | **Verified** | `./venv/bin/pytest -q tests/ swarmnet_v2/tests/` -> **`320 passed`** |
| **N=1 QGC + XRCE flight cycle + Steps 1–6 gates** | **Verified** | QGC v5.1.5 UDP `14550` (`42 ms`), kill detection `< 2.0 s` (`1.228 s`), `N=2` no cross-control, Step 6 `N=2` hover (`RTF=1.000`, RMS `0.050 m`) vs `+8 N` perturbation (max `3.247 m`) |
| **`N=5` verified baseline hover, transitions, rebalance, safety** | **Verified** | Step D 3x: `RTF 0.9987±0.0002`, peak RAM `1.070 GiB`, RMS `0.049 m`. `grid->V->circle` min sep `1.592 m`. Kill `drone_3` rebalanced in `2.086 s`. Close-approach `0.85 m` logged `561` safety violations. |
| **Step C fault resilience (`N=5`, `n=5` seeds)** | **Verified** | 80 live runs: coord boundary `T=2.0 s` (`hold` `4/5 -> 2/5` at `12 s`; `degraded` `14/15` across `4-12 s`), offboard boundary `p_drop=0.80` (`4/5`, `0/5` at `>=0.90`). |
| **Click-to-go frames, `20 m` VL mission, cancel/stale, Leaflet UI** | **Verified** | `step1_frames_verify` (`3.42e-10 m` round-trip, `500 m` ground plane), `20 m` mission (`18.97 s`, `0.231 m` centroid err, `0` violations), cancel & `2.166 s` stale halt, `:8080` Map UI (`step4_map_ui_verify`). |
| **Click-to-go `50 m` / `100 m` 3-repeat endurance (Click-to-Go Step 5)** | **Unverified** | No `50 m` or `100 m` evidence logs exist (`logs/evidence/*50m*`, `*100m*` absent). |
| **Lead-drone mode (`1->3` switch, click/teleop/deadman, `20 m` track)** | **Verified** | `min_sep_3d >= 1.455 m`, `0` `MIN_SEPARATION` violations, `1.652 s` stale freeze (`auto_promoted=False`), `0.401 m/s^2` accel, `20 m` move (`0.212 m` fleet RMS, `0.165 m` follower lag). |
| **Camera streaming (`gz` + `phone`/fixture dual stream, max 2)** | **Verified (fixture phone + 1 gz)** | `step4` (`7.67 fps` fixture), `step5` (`gz` `640x480@5Hz`: TTFF `3.018 s`, `1.99 fps`, `std=14.14`, `0` MAVROS respawns), `step1_dual_camera` (`0/1/2` streams verified with fixture phone, RTF `0.573-0.580`). Physical live phone URL is unmeasured in automated CI logs. |
| **Extended Map UI Steps 2–5 (Resize, Input Arb, Yaw Pointer-Lock, 2D Target Projection)** | **Unverified / Not Implemented** | None of resize handle/S-M-L presets, teleop-vs-goal "Resume to target" button, mouse pointer-lock yaw (`Q/E`), `DroneState.rpy`, or camera target projection overlay are implemented yet. |
| **Map UI Extensions Steps 1–4 (Geofence, Satellite/Offline Layers, Routes, Virtual No-Fly)** | **Verified (flights + HTTP; offline Chrome toggle unverified)** | `ext1_geofence_verify` (`0.2345 m` err, `0` violations), `ext3_route_verify` (`70.753 m` 4-pt route, `min_sep = 1.811 m`, `0` violations), `ext4_nofly_verify` (`75.407 m` detour, `min_drone_to_zone_clearance_m = 1.1298 m`, `0` violations). Esri default + `"verify provider terms before public use"` + `/tiles/offline/{z}/{x}/{y}.png` HTTP fallback verified; live Chrome Wi-Fi-off/OSM toggle **unverified**. |
| **Geodesic Global Relocation & Post-Relocation Re-test (`N=5`)** | **Verified** | `part_b_relocate_verify`: Zurich -> Vadodara (`6344.306 km @ 091.9 deg True`) clean restart **`107.67 s`**, live round-trip `0.006 m`, `1.6 ms` `6,344 km` preview short-circuit, relocated `57.347 m` route (`0.0714 m` centroid err, `0` violations), Gz `640x480` camera (`1.42 fps`, `std=23.45`, `0` timeouts), `RTF = 0.6542` (`96.00 s`). |
| **Arrival Prompt (`f1`), Virtual Hits (`f2`), OSM Buildings (`f3`), Corridor Formation (`f4`)** | **Verified (`N=5` live; Chrome hit flash/burst visual unverified)** | `f1` arrival prompt (`0.296 m` / `12 s` hold / `0.4363 m` chain / `0.1673 m` return / `finish -> IDLE`, `min_sep = 1.9202 m`, `RTF = 0.9979`); `f2` virtual hits (`0.35 m` / `0.70 m` UI params, Demo Hit, live `0.3002 m` wall hit, all `5/5` airborne — virtual only, nothing physical happens in Gazebo, `min_sep = 1.4182 m`, `RTF = 0.9974`; live Chrome DOM flash/burst rendering not visually captured due to Chrome remote debugging unavailability); `f3` OSM buildings (Overpass timed out -> bundled Zürich fixture `8` bldgs, `3` unknown block, fly-over OFF default, `38.25 m` detour `0.1768 m` err, `min_sep = 1.9072 m`, `RTF = 0.9996`); `f4` corridor formation (`2.5 m` min single-file, **`3.0 m`** & **`2.6 m`** squeezed to `column` `1.70 m @ 0.675 m/s` with in-gap lat RMS `0.0145–0.0168 m` & `sync_min_sep >= 1.448 m` -> restored `grid`, **`1.5 m`** stopped at `5.06 m` in `PAUSED_CORRIDOR`, `0` `MIN_SEPARATION` violations, `RTF = 0.9993`). |
| **`N=10` 60 s hover** | **Scaling Experiment (Partial)** | Pose/comms healthy `3/3` (`RTF 0.9944`, `2.624 GiB` RAM, `304.6%` ROS2 CPU), but PX4 `BatterySimulator` freezes affected `2/3` runs (`1/3` all-subsystems healthy). |
| **`N > 10` (`N=20, 50`), MAPPO/PyTorch, EKF/MPC C++, ORCA, PBFT, FHSS, Wind** | **Unverified / Not Implemented** | Deferred or outside current baseline (`SwarmNet_v2_PRD/TRD` specs only; zero runtime code exists). |

---

## 10. Glossary

| Term | Plain-English Meaning |
| --- | --- |
| **ENU** (`East, North, Up`) | Right-handed local/world Cartesian frame (`+X` East, `+Y` North, `+Z` Up) used by ROS 2, MAVROS, Gazebo world, and SwarmNet v2 formation targets. |
| **NED** (`North, East, Down`) | Aerospace frame (`+X` North, `+Y` East, `+Z` Down) used internally by PX4 autopilot (`(n, e, -u)`). |
| **WGS-84 / ECEF** | Earth geodetic ellipsoid (`lat, lon, alt`) and Earth-Centered Earth-Fixed Cartesian `(X, Y, Z)` meters converted in `geo.py`. |
| **SITL** | Software-In-The-Loop: compiling and running real flight firmware (`PX4`) against simulated physics (`Gazebo`) rather than physical motors/GPS. |
| **RTF** (`Real-Time Factor`) | `sim_time_elapsed / wall_time_elapsed`. `RTF = 1.0` means simulation runs at real clock speed; `< 1.0` means slower than real time. |
| **OFFBOARD** | PX4 flight mode where PX4 follows external position/velocity setpoints (`> 2 Hz` heartbeat rate required) from ROS 2/MAVROS instead of RC sticks. |
| **uORB** | PX4's internal micro-object-request-broker publish/subscribe message bus inside the flight controller (`battery_status`, `vehicle_status_v1`). |
| **MAVROS2 / uXRCE-DDS** | Bridges connecting PX4 to ROS 2: MAVROS2 translates MAVLink UDP; uXRCE-DDS serializes PX4 uORB directly over UDP `8888`. |
| **CycloneDDS** | Eclipse DDS middleware chosen (`CYCLONEDDS_URI`) to pass ROS 2 topics over the Docker bridge with raised participant limit (`120`). |
| **Quorum (Raft)** | Strict majority $\lfloor N/2 \rfloor + 1$ of nodes required in v1 Raft to elect a leader or commit log entries (survives up to $\lfloor (N-1)/2 \rfloor$ crash faults). |
| **Gossip LWW** | Last-Writer-Wins epidemic state sync: nodes periodically swap tables with `k` random peers, keeping the highest timestamp per drone ID. |
| **Hungarian Algorithm** | Polynomial $O(N^3)$ solver (`linear_sum_assignment`) finding the minimum-cost 1-to-1 matching between $N$ drones and $N$ target slots. |
| **EMA / Velocity Feed-Forward** | Exponential Moving Average filter smoothing position/velocity plus forwarding velocity references so followers don't lag behind a moving lead. |
| **Command Leash & Deadman Switch** | `0.35 m` leash caps how far the commanded target can outrun filtered truth; `0.50 s` deadman halts teleop automatically if input stops arriving. |
| **Hysteresis (`recovery_hold_s`)** | Requiring a steady good condition for a hold window (`0.5 s`) before clearing `LOST`/`DEGRADED`, preventing rapid oscillation near a threshold. |
| **ORCA / PBFT / MAPPO / FHSS** | Optimal Reciprocal Collision Avoidance / Practical Byzantine Fault Tolerance / Multi-Agent PPO / Frequency-Hopping Spread Spectrum — **unimplemented v2 TRD targets**. |
| **ULog / Ogre2 `llvmpipe`** | PX4's binary flight log format (disabled on instances `1..9` to cut I/O) and CPU software 3D renderer used headless inside Docker. |

---

## Appendix: Where Code and Docs Disagree

1. **Aspired 50-drone v2 docs vs. actual `swarmnet_v2/` code ([`SwarmNet_v2_PRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_PRD.txt), [`SwarmNet_v2_TRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_TRD.txt), [`SwarmNet_v2_README.md`](file:///Users/dharavbhatt/swaram_net/SwarmNet_v2_README.md)):**
   - Docs specify **3 containers** (incl. PyTorch `ai_trainer`), **PX4 v1.14**, **`osrf/ros:humble-desktop`**, **`N=50` drones**, **50 cm spacing**, **custom C++ `ekf_node`/`mpc_node`/`orca_node`**, **MAPPO (PyTorch MPS)**, **PBFT (`PBFTMessage.msg`)**, **FHSS/jamming (`JammerState.msg`)**, **Von Kármán wind**, **RViz2**, Flask port **`5001`**, `/swarm/change_formation` / `/swarm/get_status` / `/swarm/emergency_land` services, `swarm_config.yaml`-driven settings, and host UDP **`14550-14600`** publishing.
   - **Code reality:** Only **2 containers** exist (`px4_sitl` with PX4 **v1.16.0** + `ros2_nodes` with `ros-base`), **PyTorch/ORCA/MPC/EKF/PBFT/FHSS/wind/RViz2 do not exist**, `swarmnet_msgs` defines only `DroneState`, `DesiredFormation`, `DesiredDronePose`, runtime control is Python MAVROS2 (`N=5` baseline, `N=10` scaling), UI serves Leaflet on **`8080`** (plus legacy host UI `v2_web_ui.py` on **`8765`**), `/master/set_parameters` + `/swarm/{goal,lead_teleop,cancel}` handle control, and **only `127.0.0.1:8080` is exposed** (QGC shares UDP `14550` on `host.docker.internal`).
2. **`config/swarm_config.yaml` is dead configuration:** [`swarm_config.yaml`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/config/swarm_config.yaml) declares `n_drones: 50`, `grid_width: 7`, `altitude_m: 5.0`, and `total_ram_budget_gb: 14.0`, but **zero files read it**; code uses hardcoded/launch defaults (`n_drones=2` in `swarm_grid.launch.py`, `grid_width=10` in `formation.py`, `grid_width=3, altitude_m=2.5` in `N=5` experiments, `budget=7.65 GiB`).
3. **`swarmnet_v2/README.md` camera topics & heartbeat timeout:** [`swarmnet_v2/README.md`](file:///Users/dharavbhatt/swaram_net/swarmnet_v2/README.md) still cites old Step 4/5 topic `/drone_1/camera/image_raw/compressed` (now split into `/drone_<id>/camera/{gz,phone}/image_raw/compressed`) and misses `MapUINode`, `VirtualLeader`, `LeadDroneController`, Step C, Step D 3x repeats, and dual-camera Step 1. Both `swarmnet_v2/README.md` (`L78`) and [`REPAIR_REPORT.md`](file:///Users/dharavbhatt/swaram_net/docs/REPAIR_REPORT.md) (`L220`) still state `2.0 s` for heartbeat staleness, whereas `follower_node.py:37` raised `heartbeat_timeout_s` to **`4.0 s`**.
4. **Root `README.md` ignores v1:** [`README.md`](file:///Users/dharavbhatt/swaram_net/README.md) mentions `SwarmNet v1 is the Python swarm simulator` in one sentence without any v1 install/run commands (`launcher.py` / `pytest` / Flask `:5000`), and root holds a stray `gitignore` beside `.gitignore`.
5. **Internal doc drift (`REPAIR_REPORT.md` vs `RESULTS.md` vs newest logs):** [`REPAIR_REPORT.md`](file:///Users/dharavbhatt/swaram_net/docs/REPAIR_REPORT.md) lines `113` & `423-425` still carry frozen historical Step 8 text claiming Part 2–4 / Step B-C are unverified, even though [`RESULTS.md`](file:///Users/dharavbhatt/swaram_net/docs/RESULTS.md) reports Step B, Step C (80 trials), Step D (3x repeats), and Step 5 Gazebo camera. Meanwhile `RESULTS.md` itself precedes the Click-to-Go (`step1_frames`, `step2_20m`, `step3_goal`, `step4_map_ui`), Lead-Drone (`step1..3`), and Dual-Camera (`step1_dual_camera`) evidence logs, and `VirtualLeaderConfig.goal_tolerance_m` defaults to `0.5 m` in `virtual_leader.py:25` vs `0.30 m` in `master_node.py:70` & `swarm_grid.launch.py:59`.
6. **PX4 `UXRCE-DDS` vs MAVROS2:** `swarm_startup.sh` starts `uxrce_dds_client` and `ros2_nodes` builds `px4_msgs` + `Micro-XRCE-DDS-Agent`, yet **zero swarm packages use `px4_msgs`** (only `flight_cycle.py` uses `/drone_1/fmu/*`; all fleet telemetry and setpoints go via MAVROS2). Also `spawn_one_drone.sh:30` runs `unset PX4_GZ_MODEL_NAME`, overriding `drone_spawn.py`'s `PX4_GZ_MODEL_NAME` export for camera spawns (worked anyway because `px4` attached to pre-spawned `x500_mono_cam_0`).
7. **SwarmNet v1 `config.ini` & `SwarmNet_TRD.txt` vs v1 Code ([`SwarmNet_TRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_TRD.txt), [`SwarmNet_PRD.txt`](file:///Users/dharavbhatt/swaram_net/SwarmNet_PRD.txt)):**
   - Unused `config.ini` keys: `RPC_TIMEOUT_MS=50`, `PACKET_LOSS_RATE=0.0`, `DEFAULT_N=5`, `LOG_LEVEL=INFO` are parsed by `config.py` but never read anywhere in `swarmnet/` (`launcher.py` defaults `--n 5`, `--loss 0.0`).
   - Election timeout mismatch: `config.ini` sets `500..900 ms`, whereas `SwarmNet_PRD.txt`/`TRD.txt` specify `150..300 ms` (and `raft.py:67` clamps `min >= 3 * heartbeat_interval_ms = 300 ms`).
   - Socket / protocol drift: `SwarmNet_TRD.txt` specifies **`REQ/REP` on `BASE_PORT+200+i`**, **`push/pull` gossip**, **Bully comparison (`O2`)**, **`SIGTERM` via Flask kill**, **`"K"` key in Pygame** to kill leader, and `exporter.py --benchmark all` producing benchmarks standalone — in actual v1 code there is **no `REQ/REP` (+200)** socket (`dashboard.py` subscribes to `PUB` `BASE+100+i` and sends `PUSH` controls to `BASE+i`), **gossip is push-only**, **Bully does not exist**, `kill` sends a ZeroMQ JSON command (`{"command":"kill"}`) rather than OS `SIGTERM`, Pygame has **no `"K"` binding**, and `exporter.py --benchmark all` only plots existing CSVs rather than running live benchmarks (`requirements.txt` `numpy`/`scipy` are also unused in v1).
