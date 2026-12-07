#!/usr/bin/env python3
"""Run a live N=5 hover, SIGKILL one PX4 instance, and verify detection + formation rebalance."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))
sys.path.insert(0, str(REPO_ROOT / "swarmnet_ros2" / "swarmnet_metrics"))

from part1_step1_verify import _load_csv_rows
from step7_scale_run import _docker_cmd, dump_logs, run_fg, start_bg, stop_bg
from swarmnet_metrics.stats import compute_summary

EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"
KILL_REQUEST_HOST = EVIDENCE_DIR / ".part1_kill_request"
KILL_DONE_HOST = EVIDENCE_DIR / ".part1_kill_done"


def main() -> int:
    n = 5
    kill_drone_id = 3
    kill_instance = kill_drone_id - 1
    spacing = 2.0
    altitude = 2.5
    grid_width = 3
    stated_timeout = 2.5

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    csv_host = EVIDENCE_DIR / "part1_step2_n5_rebalance.csv"
    summary_host = EVIDENCE_DIR / "part1_step2_n5_summary.json"
    events_host = EVIDENCE_DIR / "part1_step2_events.json"
    for p in (csv_host, summary_host, events_host, KILL_REQUEST_HOST, KILL_DONE_HOST):
        p.unlink(missing_ok=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "p1s2_drone_spawn",
            start_bg(
                "px4_sitl",
                "p1s2_drone_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} --keep-alive-on-loss",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "p1s2_truth_streamer",
            start_bg(
                "px4_sitl",
                "p1s2_truth_streamer",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "p1s2_mavros_fleet",
            start_bg(
                "ros2_nodes",
                "p1s2_mavros_fleet",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/part1_step2_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "p1s2_swarm_grid",
            start_bg(
                "ros2_nodes",
                "p1s2_swarm_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} "
                f"altitude_m:={altitude} formation_preset:=grid use_hungarian:=true "
                f"rebalance_on_loss:=true stale_timeout_s:={stated_timeout} "
                f"follower_params_file:=/tmp/part1_step2_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 180",
            timeout=200.0,
        )

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/part1_step2_n5_rebalance.csv "
                f"-p summary_path:=/evidence/part1_step2_n5_summary.json",
            )
        )
        driver = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/part1_rebalance_driver.py "
                f"--n-drones {n} --kill-drone-id {kill_drone_id} --hold-s 10.0 "
                f"--tolerance 0.40 --stable-s 2.0 --stated-timeout-s {stated_timeout} "
                f"--output /evidence/part1_step2_events.json",
            )
        )
        try:
            killed = False
            driver_deadline = time.monotonic() + 140.0
            while time.monotonic() < driver_deadline:
                if not killed and KILL_REQUEST_HOST.exists():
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
                raise TimeoutError("Timed out waiting for part1_rebalance_driver.py")
            if driver.returncode != 0:
                raise RuntimeError(f"part1_rebalance_driver.py exited with {driver.returncode}")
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
                rc = collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.terminate()
                rc = collector.wait(timeout=10.0)
            print(f"[collector] exited rc={rc}", flush=True)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        master_logs = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -E 'HEALTH_LOSS|HEALTH_RECOVERED|ASSIGNMENT preset=' /tmp/step7_p1s2_swarm_grid.log || true"),
            capture_output=True,
            text=True,
        )
        if master_logs.stdout.strip():
            print(f"\n=== MASTER HEALTH & ASSIGNMENT LOGS ===\n{master_logs.stdout.strip()}", flush=True)

        rows = _load_csv_rows(csv_host)
        overall = json.loads(summary_host.read_text(encoding="utf-8"))
        events_doc = json.loads(events_host.read_text(encoding="utf-8"))

        phase_summaries: dict[str, dict] = {}
        for phase in events_doc["phases"]:
            active_set = set(phase["active_ids"])
            sub_rows = [
                r
                for r in rows
                if phase["start_wall_s"] <= r.wall_time_s <= phase["end_wall_s"] and r.drone_id in active_set
            ]
            s = compute_summary(sub_rows)
            phase_summaries[phase["name"]] = {
                "active_ids": phase["active_ids"],
                "sample_count": s["sample_count"],
                "duration_wall_s": s["duration_wall_s"],
                "truth_error": s["truth_error"],
                "est_error": s["est_error"],
                "min_separation_m": s["min_separation_m"],
                "stale_samples": s["stale_samples"],
            }

        combined = {
            "latencies_from_kill_s": events_doc["latencies_from_kill_s"],
            "stated_detection_timeout_s": stated_timeout,
            "overall": overall,
            "phases_active_fleet": phase_summaries,
        }
        print("\n=== PART 1 STEP 2 SUMMARY (N=5 Kill + Rebalance) ===", flush=True)
        print(json.dumps(combined, indent=2), flush=True)

        detect_s = events_doc["latencies_from_kill_s"]["master_health_loss_detected_s"]
        if detect_s > stated_timeout:
            raise AssertionError(f"Detection latency {detect_s:.3f}s exceeded timeout {stated_timeout}s")
        lost_stale = overall["per_drone"][str(kill_drone_id)]["stale_samples"]
        if lost_stale == 0:
            raise AssertionError("Killed drone recorded 0 stale samples")
        for hold_name in ("pre_loss_hold", "post_rebalance_hold"):
            hold = phase_summaries[hold_name]
            if hold["stale_samples"] != 0:
                raise AssertionError(f"Unexpected stale samples in active fleet during {hold_name}: {hold}")
            if not math.isfinite(hold["truth_error"]["rms_m"]) or hold["truth_error"]["rms_m"] > 0.25:
                raise AssertionError(f"{hold_name} active RMS too high: {hold}")
            if not math.isfinite(hold["min_separation_m"]) or hold["min_separation_m"] < 1.5:
                raise AssertionError(f"Unsafe separation in {hold_name}: {hold}")
        print("PART1_STEP2_PASS", flush=True)
        return 0
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        KILL_REQUEST_HOST.unlink(missing_ok=True)
        KILL_DONE_HOST.unlink(missing_ok=True)


if __name__ == "__main__":
    sys.exit(main())
