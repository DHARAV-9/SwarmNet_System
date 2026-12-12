#!/usr/bin/env python3
"""Host orchestrator for Step 1: verify lead-drone selection (1 -> 3) and single command stream at N=5."""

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
    driver_json = EVIDENCE_DIR / "step1_lead_driver.json"
    metrics_csv = EVIDENCE_DIR / "step1_lead_verify.csv"
    metrics_json = EVIDENCE_DIR / "step1_lead_metrics.json"
    evidence_json = EVIDENCE_DIR / "step1_lead_verify.json"
    evidence_txt = EVIDENCE_DIR / "step1_lead_verify.txt"
    for p in (driver_json, metrics_csv, metrics_json, evidence_json, evidence_txt):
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
            "step1_spawn",
            start_bg(
                "px4_sitl",
                "step1_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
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
                f"goal_tolerance_m:=0.30 map_ui_port:=18080 follower_params_file:=/tmp/step1_params.yaml",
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
                f"-p csv_path:=/evidence/step1_lead_verify.csv "
                f"-p summary_path:=/evidence/step1_lead_metrics.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step1_lead_driver.py "
                f"--n-drones {n} --map-url http://127.0.0.1:18080 --output /evidence/step1_lead_driver.json",
                timeout=90.0,
            )
        finally:
            subprocess.run(
                _docker_cmd(
                    "ros2_nodes",
                    "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true",
                ),
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            try:
                collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.terminate()
                collector.wait(timeout=10.0)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        driver_report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics_report = json.loads(metrics_json.read_text(encoding="utf-8"))
        assert metrics_report["n_drones"] == n, f"Expected n_drones={n}, got {metrics_report}"
        assert metrics_report["stale_samples"] <= n, f"Unexpected stale samples: {metrics_report}"
        assert metrics_report["min_separation_m"] > 1.0, (
            f"Metric collector min_separation_m={metrics_report['min_separation_m']} <= 1.0 m"
        )

        combined = {
            "n_drones": n,
            "driver": driver_report,
            "metrics": metrics_report,
            "csv_path": str(metrics_csv),
        }
        evidence_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")

        p1 = driver_report["phase_lead_1"]
        p3 = driver_report["phase_lead_3"]
        summary_txt = "\n".join([
            "SwarmNet v2 Step 1 Live Lead-Drone Verification",
            f"n_drones={n} sample_count={metrics_report['sample_count']} stale_samples={metrics_report['stale_samples']}",
            f"metric_collector min_separation_m={metrics_report['min_separation_m']:.3f}m "
            f"truth_rms_m={metrics_report['truth_error']['rms_m']:.3f}m "
            f"rtf={metrics_report['real_time_factor']:.3f} gz_rtf={metrics_report['mean_gz_rtf']:.3f}",
            f"phase_lead_1: min_sep_3d={p1['min_sep_3d_m']:.3f}m min_sep_xy={p1['min_sep_xy_m']:.3f}m "
            f"final_rms={p1['final_fleet_rms_m']:.3f}m",
            f"phase_lead_3: min_sep_3d={p3['min_sep_3d_m']:.3f}m min_sep_xy={p3['min_sep_xy_m']:.3f}m "
            f"lead_err={p3['final_lead_error_m']:.3f}m final_rms={p3['final_fleet_rms_m']:.3f}m",
            "single_publisher_invariant: verified before, during lead=1, and during lead=3",
        ])
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 1 LIVE LEAD SELECTION (1 -> 3) VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
