#!/usr/bin/env python3
"""Host orchestrator for Step 2: run live N=5 20 m virtual-leader straight-line mission."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import _docker_cmd, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    events_host = EVIDENCE_DIR / "step2_mission_events.json"
    csv_host = EVIDENCE_DIR / "step2_n5_20m.csv"
    summary_host = EVIDENCE_DIR / "step2_n5_20m_summary.json"
    for p in (events_host, csv_host, summary_host):
        p.unlink(missing_ok=True)

    subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    run_fg(
        "ros2_nodes",
        "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
        "source /opt/ros/humble/setup.bash && "
        "colcon build --base-paths /ros2_ws/src/swarmnet "
        "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
        timeout=180.0,
    )

    n = 5
    grid_width = 3
    spacing = 2.0
    altitude = 2.5
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "step2_spawn",
            start_bg(
                "px4_sitl",
                "step2_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py --n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step2_truth",
            start_bg(
                "px4_sitl",
                "step2_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step2_mavros",
            start_bg(
                "ros2_nodes",
                "step2_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step2_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step2_grid",
            start_bg(
                "ros2_nodes",
                "step2_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 min_separation_m:=1.2 max_speed_mps:=3.0 "
                f"leader_max_speed_mps:=1.5 leader_max_accel_mps2:=0.75 goal_tolerance_m:=0.5 "
                f"error_slowdown_m:=1.0 error_pause_m:=2.5 pause_timeout_s:=10.0 "
                f"follower_params_file:=/tmp/step2_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/step2_n5_20m.csv -p summary_path:=/evidence/step2_n5_20m_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step2_mission_driver.py "
                f"--n-drones {n} --goal-x 20.0 --goal-y 0.0 --settle-s 3.0 --timeout 120 "
                f"--output /evidence/step2_mission_events.json",
                timeout=140.0,
            )
        finally:
            subprocess.run(
                _docker_cmd("ros2_nodes", "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true"),
                check=False,
            )
            try:
                collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.kill()
                collector.wait()

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --timeout 120",
            timeout=140.0,
        )

        events = json.loads(events_host.read_text(encoding="utf-8"))
        summary = json.loads(summary_host.read_text(encoding="utf-8"))
        print("STEP2_METRIC_SUMMARY", json.dumps(summary, indent=2), flush=True)
        assert events["final_centroid_error_m"] <= 0.5, f"Centroid error exceeded 0.5m: {events}"
        assert events["final_per_drone_max_error_m"] <= 0.5, f"Per-drone error exceeded 0.5m: {events}"
        assert summary["n_drones"] == n and summary["stale_samples"] == 0, f"Unhealthy drones in summary: {summary}"
        print("STEP 2 LIVE 20m STRAIGHT-LINE FLIGHT PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
