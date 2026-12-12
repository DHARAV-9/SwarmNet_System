#!/usr/bin/env python3
"""Host orchestrator for Step 3: prove geofence rejection, /swarm/cancel, and stale-drone halt at N=5."""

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

KILL_REQ_HOST = EVIDENCE_DIR / ".step3_kill_request"
KILL_DONE_HOST = EVIDENCE_DIR / ".step3_kill_done"


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    report_host = EVIDENCE_DIR / "step3_goal_events.json"
    for p in (report_host, KILL_REQ_HOST, KILL_DONE_HOST):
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
    kill_drone_id = 3
    kill_instance = kill_drone_id - 1
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "step3_spawn",
            start_bg(
                "px4_sitl",
                "step3_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} --keep-alive-on-loss",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step3_truth",
            start_bg(
                "px4_sitl",
                "step3_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step3_mavros",
            start_bg(
                "ros2_nodes",
                "step3_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step3_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step3_grid",
            start_bg(
                "ros2_nodes",
                "step3_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"goal_tolerance_m:=0.30 follower_params_file:=/tmp/step3_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        driver = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step3_goal_driver.py "
                f"--kill-drone-id {kill_drone_id} --output /evidence/step3_goal_events.json",
            )
        )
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
                    f"[host] SIGKILL sent to PX4 instance {kill_instance} (drone {kill_drone_id}) at t={kill_wall_s:.3f}",
                    flush=True,
                )
            if driver.poll() is not None:
                break
            time.sleep(0.05)
        else:
            driver.terminate()
            driver.wait(timeout=10.0)
            raise TimeoutError("Timed out waiting for step3_goal_driver.py")
        if driver.returncode != 0:
            raise RuntimeError(f"step3_goal_driver.py exited with {driver.returncode}")

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        report = json.loads(report_host.read_text(encoding="utf-8"))
        assert report["geofence_rejection"]["state"] == "REJECTED_GEOFENCE"
        assert report["cancel_demo"]["state"] == "CANCELLED"
        assert report["stale_halt_demo"]["state"] == "PAUSED_STALE"
        print("STEP 3 LIVE GOAL / CANCEL / GEOFENCE / STALE HALT VERIFICATION PASSED.", flush=True)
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
