#!/usr/bin/env python3
"""Host orchestrator verifying Step 2 Virtual Hits cleanly across setup + browser + complete phases."""

from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
COMPOSE_FILE = V2_ROOT / "docker-compose.yml"
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import _docker_cmd, run_fg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def start_detached(service: str, name: str, inner_cmd: str) -> None:
    """Launch a persistent background process inside a container via docker compose exec -d."""
    log_path = f"/tmp/f2_{name}.log"
    cmd = [
        "docker",
        "compose",
        "-f",
        str(COMPOSE_FILE),
        "exec",
        "-dT",
        service,
        "bash",
        "-lc",
        f"rm -f {log_path} && exec bash -lc {shlex.quote(inner_cmd)} > {log_path} 2>&1",
    ]
    res = subprocess.run(cmd)
    if res.returncode != 0:
        raise RuntimeError(f"Failed to start detached {name} in {service} (rc={res.returncode})")


def phase_setup() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    for fname in (
        "f2_phase1_setup.json",
        "f2_virtual_hits_events.json",
        "f2_virtual_hits_metrics.csv",
        "f2_virtual_hits_summary.json",
        "f2_virtual_hits_verify.json",
    ):
        (EVIDENCE_DIR / fname).unlink(missing_ok=True)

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

    start_detached(
        "px4_sitl",
        "spawn",
        f"python3 /px4_config/scripts/drone_spawn.py --n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
    )
    time.sleep(2.0)
    start_detached(
        "px4_sitl",
        "truth",
        "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
    )
    start_detached(
        "ros2_nodes",
        "mavros",
        f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
    )

    run_fg(
        "ros2_nodes",
        f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
        f"--n-drones {n} --output /tmp/f2_params.yaml --port 17000 --settle 2.0 --timeout 240",
        timeout=260.0,
    )

    start_detached(
        "ros2_nodes",
        "grid",
        f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
        f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
        f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
        f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
        f"leader_max_speed_mps:=1.5 leader_max_accel_mps2:=0.75 "
        f"leader_max_lateral_accel_mps2:=0.5 leader_corner_fillet_m:=3.0 "
        f"goal_tolerance_m:=0.30 enable_map_ui:=true map_ui_host:=0.0.0.0 map_ui_port:=8080 "
        f"enable_camera_bridge:=false hit_drone_radius_m:=0.35 hit_collision_distance_m:=0.70 "
        f"follower_params_file:=/tmp/f2_params.yaml",
    )

    run_fg(
        "ros2_nodes",
        f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
        f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
        timeout=260.0,
    )

    start_detached(
        "ros2_nodes",
        "collector",
        f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
        f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
        f"-p csv_path:=/evidence/f2_virtual_hits_metrics.csv -p summary_path:=/evidence/f2_virtual_hits_summary.json",
    )
    time.sleep(1.0)

    run_fg(
        "ros2_nodes",
        f"{ros_env} && python3 /swarmnet/scripts/f2_virtual_hits_driver.py "
        f"--n-drones {n} --phase setup --ui-url http://127.0.0.1:8080 --phase1-json /evidence/f2_phase1_setup.json",
        timeout=90.0,
    )
    print("F2_SETUP_READY_FOR_BROWSER: http://127.0.0.1:8080/ active with N=5 airborne & Demo Hit armed.", flush=True)
    return 0


def phase_complete() -> int:
    os.environ.update(load_env_lock())
    n = 5
    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    try:
        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/f2_virtual_hits_driver.py "
            f"--n-drones {n} --phase complete --ui-url http://127.0.0.1:8080 "
            f"--phase1-json /evidence/f2_phase1_setup.json --output /evidence/f2_virtual_hits_events.json --min-window-s 65.0",
            timeout=160.0,
        )

        subprocess.run(
            _docker_cmd(
                "ros2_nodes",
                "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true",
            ),
            check=False,
        )
        summary_host = EVIDENCE_DIR / "f2_virtual_hits_summary.json"
        csv_host = EVIDENCE_DIR / "f2_virtual_hits_metrics.csv"
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and not summary_host.is_file():
            time.sleep(0.25)
        if not summary_host.is_file():
            raise TimeoutError(f"Metric collector summary not written to {summary_host}")

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones {n} --timeout 120",
            timeout=140.0,
        )

        events = json.loads((EVIDENCE_DIR / "f2_virtual_hits_events.json").read_text(encoding="utf-8"))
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
        verify_json = EVIDENCE_DIR / "f2_virtual_hits_verify.json"
        verify_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")
        print("F2_VIRTUAL_HITS_VERIFY_COMBINED", json.dumps(combined, indent=2), flush=True)

        assert summary["n_drones"] == n and post_warmup_stale == 0 and int(summary["stale_samples"]) <= n, (
            f"Unhealthy drones: {summary}, post_warmup_stale={post_warmup_stale}"
        )
        assert float(summary["duration_wall_s"]) >= 60.0, f"Window < 60s: {summary['duration_wall_s']}"
        assert float(summary["min_separation_m"]) >= 1.2, f"Min sep < 1.2m: {summary['min_separation_m']}"
        assert events["min_sep_violations"] == 0, f"MIN_SEPARATION violations: {events}"
        assert events["real_threshold_hit"]["demo"] is False
        assert all(events["post_hit_airborne_health"].values())
        print("STEP 2 VIRTUAL HITS LIVE VERIFICATION PASSED.", flush=True)
        return 0
    finally:
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", choices=("setup", "complete"), required=True)
    args = parser.parse_args()
    if args.phase == "setup":
        return phase_setup()
    return phase_complete()


if __name__ == "__main__":
    raise SystemExit(main())
