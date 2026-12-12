#!/usr/bin/env python3
"""Host orchestrator for Step 2: verify click-to-go limits, geofence, deadman stop, and stale-lead freeze."""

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

KILL_REQ_HOST = EVIDENCE_DIR / ".step2_kill_request"
KILL_DONE_HOST = EVIDENCE_DIR / ".step2_kill_done"


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    driver_json = EVIDENCE_DIR / "step2_lead_control_driver.json"
    metrics_csv = EVIDENCE_DIR / "step2_lead_control.csv"
    metrics_json = EVIDENCE_DIR / "step2_lead_control_metrics.json"
    evidence_txt = EVIDENCE_DIR / "step2_lead_control_verify.txt"
    for p in (driver_json, metrics_csv, metrics_json, evidence_txt, KILL_REQ_HOST, KILL_DONE_HOST):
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
    kill_instance = 0  # Drone 1 (lead)
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "step2_spawn",
            start_bg(
                "px4_sitl",
                "step2_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} --keep-alive-on-loss",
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
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.75 lead_deadman_timeout_s:=0.5 "
                f"goal_tolerance_m:=0.30 map_ui_port:=18080 follower_params_file:=/tmp/step2_params.yaml",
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
                f"-p csv_path:=/evidence/step2_lead_control.csv "
                f"-p summary_path:=/evidence/step2_lead_control_metrics.json",
            )
        )
        driver = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step2_lead_driver.py "
                f"--n-drones {n} --map-url http://127.0.0.1:18080 --output /evidence/step2_lead_control_driver.json",
            )
        )
        try:
            killed = False
            deadline = time.monotonic() + 140.0
            while time.monotonic() < deadline:
                if not killed and KILL_REQ_HOST.exists():
                    subprocess.run(
                        _docker_cmd(
                            "px4_sitl",
                            f"pkill -KILL -f '[b]in/px4.* -i {kill_instance} -w' && "
                            f"! pgrep -f '[b]in/px4.* -i {kill_instance} -w'",
                        ),
                        check=True,
                    )
                    kill_wall_s = time.time()
                    KILL_DONE_HOST.write_text(json.dumps({"kill_wall_s": kill_wall_s}), encoding="utf-8")
                    killed = True
                    print(
                        f"[host] SIGKILL sent to PX4 instance {kill_instance} (lead drone 1) at t={kill_wall_s:.3f}",
                        flush=True,
                    )
                if driver.poll() is not None:
                    break
                time.sleep(0.05)
            else:
                driver.terminate()
                driver.wait(timeout=10.0)
                raise TimeoutError("Timed out waiting for step2_lead_driver.py")
            if driver.returncode != 0:
                raise RuntimeError(f"step2_lead_driver.py exited with {driver.returncode}")
        finally:
            if driver.poll() is None:
                driver.terminate()
                driver.wait(timeout=10.0)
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

        report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics = json.loads(metrics_json.read_text(encoding="utf-8"))
        assert metrics["min_separation_m"] > 1.0, f"min_separation_m={metrics['min_separation_m']} <= 1.0"
        assert report["stale_lead_freeze"]["lead_drone_id_after_kill"] == 1
        assert report["stale_lead_freeze"]["state"] == "LEAD_STALE_FROZEN"

        c = report["click_to_go"]
        g = report["geofence"]
        t = report["teleop_deadman"]
        s = report["stale_lead_freeze"]
        summary_txt = "\n".join([
            "SwarmNet v2 Step 2 Lead-Drone Control Verification",
            f"n_drones={n} min_separation_m={metrics['min_separation_m']:.3f}m "
            f"rtf={metrics['real_time_factor']:.3f} gz_rtf={metrics['mean_gz_rtf']:.3f}",
            f"click_to_go: +8.0m in {c['elapsed_s']:.2f}s max_spd={c['max_cmd_speed_mps']:.3f}m/s "
            f"max_acc={c['max_cmd_accel_mps2']:.3f}m/s^2 final_err={c['final_lead_error_m']:.3f}m",
            f"geofence: 200m={g['goal_200m']['state']} 149m={g['goal_149m']['state']}",
            f"teleop_deadman: north={t['north_moved_m']:.3f}m decel_start={t['decel_start_latency_s']}s "
            f"full_stop={t['deadman_full_stop_s']:.3f}s post_drift={t['post_stop_drift_m']:.3f}m",
            f"stale_lead: detect={s['detect_latency_s']:.3f}s state={s['state']} "
            f"lead_id={s['lead_drone_id_after_kill']} auto_promoted={s['auto_promoted']} "
            f"target_drift={s['max_target_drift_m']:.5f}m",
        ])
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 2 LEAD CONTROL (GOAL / GEOFENCE / DEADMAN / STALE FREEZE) PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        for p in (KILL_REQ_HOST, KILL_DONE_HOST):
            p.unlink(missing_ok=True)
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
