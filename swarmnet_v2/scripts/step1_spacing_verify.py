#!/usr/bin/env python3
"""Host orchestrator verifying Step 1 Formation Spacing Control live on N=5."""

from __future__ import annotations

import argparse
import csv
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--wait-browser-flag",
        default="",
        help="Optional host file path to wait for after driver finishes so a browser check can run against :8080",
    )
    args = parser.parse_args()

    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    driver_json = EVIDENCE_DIR / "step1_spacing_events.json"
    csv_host = EVIDENCE_DIR / "step1_spacing_metrics.csv"
    summary_host = EVIDENCE_DIR / "step1_spacing_summary.json"
    verify_json = EVIDENCE_DIR / "step1_spacing_verify.json"
    for p in (driver_json, csv_host, summary_host, verify_json):
        p.unlink(missing_ok=True)
    if args.wait_browser_flag:
        Path(args.wait_browser_flag).unlink(missing_ok=True)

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
            "step1_spawn",
            start_bg(
                "px4_sitl",
                "step1_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py --n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step1_truth",
            start_bg(
                "px4_sitl",
                "step1_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step1_mavros",
            start_bg(
                "ros2_nodes",
                "step1_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step1_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step1_grid",
            start_bg(
                "ros2_nodes",
                "step1_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"leader_max_speed_mps:=1.5 leader_max_accel_mps2:=0.75 "
                f"leader_max_lateral_accel_mps2:=0.5 leader_corner_fillet_m:=3.0 "
                f"goal_tolerance_m:=0.30 enable_map_ui:=true map_ui_host:=0.0.0.0 map_ui_port:=8080 "
                f"enable_camera_bridge:=false corridor_aware:=true corridor_min_single_file_m:=2.5 "
                f"corridor_squeeze_speed_scale:=0.45 follower_params_file:=/tmp/step1_params.yaml",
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
                f"-p csv_path:=/evidence/step1_spacing_metrics.csv -p summary_path:=/evidence/step1_spacing_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step1_spacing_driver.py "
                f"--n-drones {n} --ui-url http://127.0.0.1:8080 --output /evidence/step1_spacing_events.json",
                timeout=300.0,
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

        if args.wait_browser_flag:
            flag_path = Path(args.wait_browser_flag)
            print(f"MAP_UI_READY_FOR_BROWSER_CHECK waiting for {flag_path}", flush=True)
            deadline = time.monotonic() + 180.0
            while not flag_path.exists() and time.monotonic() < deadline:
                time.sleep(0.5)
            flag_path.unlink(missing_ok=True)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones {n} --timeout 120",
            timeout=140.0,
        )

        events = json.loads(driver_json.read_text(encoding="utf-8"))
        summary = json.loads(summary_host.read_text(encoding="utf-8"))
        with csv_host.open("r", encoding="utf-8", newline="") as f:
            post_warmup_stale = sum(
                1
                for row in csv.DictReader(f)
                if float(row["elapsed_wall_s"]) >= 0.5
                and (row["alive"].lower() != "true" or row["comms_healthy"].lower() != "true")
            )
        combined = {
            "events": events,
            "metrics_summary": {
                "n_drones": summary.get("n_drones"),
                "duration_wall_s": summary.get("duration_wall_s"),
                "duration_sim_s": summary.get("duration_sim_s"),
                "stale_samples": summary.get("stale_samples"),
                "post_warmup_stale_samples": post_warmup_stale,
                "mean_gz_rtf": summary.get("mean_gz_rtf"),
                "real_time_factor": summary.get("real_time_factor"),
                "min_separation_m": summary.get("min_separation_m"),
                "truth_error": summary.get("truth_error"),
                "est_error": summary.get("est_error"),
            },
        }
        verify_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")
        print("STEP1_SPACING_VERIFY_COMBINED", json.dumps(combined, indent=2), flush=True)

        assert summary["n_drones"] == n and post_warmup_stale == 0 and int(summary["stale_samples"]) <= n
        assert float(summary["min_separation_m"]) >= 1.2
        assert events["min_sep_violations"] == 0
        print("STEP 1 FORMATION SPACING CONTROL LIVE VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
