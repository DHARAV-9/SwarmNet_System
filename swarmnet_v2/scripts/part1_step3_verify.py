#!/usr/bin/env python3
"""Run a live N=5 deliberate close-approach test confirming SafetyMonitor logs violations."""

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


def main() -> int:
    n = 5
    spacing = 2.0
    altitude = 2.5
    grid_width = 3
    min_sep_limit = 1.2

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    csv_host = EVIDENCE_DIR / "part1_step3_n5_safety.csv"
    summary_host = EVIDENCE_DIR / "part1_step3_n5_summary.json"
    events_host = EVIDENCE_DIR / "part1_step3_events.json"
    for p in (csv_host, summary_host, events_host):
        p.unlink(missing_ok=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "p1s3_drone_spawn",
            start_bg(
                "px4_sitl",
                "p1s3_drone_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "p1s3_truth_streamer",
            start_bg(
                "px4_sitl",
                "p1s3_truth_streamer",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "p1s3_mavros_fleet",
            start_bg(
                "ros2_nodes",
                "p1s3_mavros_fleet",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/part1_step3_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "p1s3_swarm_grid",
            start_bg(
                "ros2_nodes",
                "p1s3_swarm_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} "
                f"altitude_m:={altitude} formation_preset:=grid use_hungarian:=true "
                f"min_separation_m:={min_sep_limit} max_speed_mps:=3.0 "
                f"follower_params_file:=/tmp/part1_step3_params.yaml",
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
                f"-p csv_path:=/evidence/part1_step3_n5_safety.csv "
                f"-p summary_path:=/evidence/part1_step3_n5_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/part1_safety_driver.py "
                f"--n-drones {n} --calm-hold-s 8.0 --close-spacing-m 0.85 "
                f"--close-hold-s 6.0 --recovery-hold-s 8.0 --tight-max-speed-mps 0.60 "
                f"--output /evidence/part1_step3_events.json",
                timeout=160.0,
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
                rc = collector.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                collector.terminate()
                rc = collector.wait(timeout=10.0)
            print(f"[collector] exited rc={rc}", flush=True)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones {n} --timeout 120",
            timeout=140.0,
        )

        safety_logs = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -E 'SAFETY_VIOLATION' /tmp/step7_p1s3_swarm_grid.log || true"),
            capture_output=True,
            text=True,
        )
        violation_lines = [ln for ln in safety_logs.stdout.splitlines() if "SAFETY_VIOLATION" in ln]
        print(f"\n=== MASTER SAFETY_VIOLATION LOG COUNT: {len(violation_lines)} ===", flush=True)
        for line in violation_lines[:10]:
            print(line, flush=True)
        if len(violation_lines) > 10:
            print(f"... ({len(violation_lines) - 10} more logged violations; last 3 below) ...", flush=True)
            for line in violation_lines[-3:]:
                print(line, flush=True)

        rows = _load_csv_rows(csv_host)
        overall = json.loads(summary_host.read_text(encoding="utf-8"))
        events_doc = json.loads(events_host.read_text(encoding="utf-8"))

        phase_summaries: dict[str, dict] = {}
        for phase in events_doc["phases"]:
            sub_rows = [
                r for r in rows if phase["start_wall_s"] <= r.wall_time_s <= phase["end_wall_s"]
            ]
            s = compute_summary(sub_rows)
            phase_summaries[phase["name"]] = {
                "sample_count": s["sample_count"],
                "duration_wall_s": s["duration_wall_s"],
                "truth_error": s["truth_error"],
                "min_separation_m": s["min_separation_m"],
                "stale_samples": s["stale_samples"],
                "violations_delta": phase["violations_delta"],
                "separation_violations_delta": phase["separation_violations_delta"],
                "velocity_violations_delta": phase["velocity_violations_delta"],
            }

        combined = {
            "master_safety_status": events_doc["latest_safety_status"],
            "logged_safety_warning_lines": len(violation_lines),
            "overall": overall,
            "phases": phase_summaries,
        }
        print("\n=== PART 1 STEP 3 SUMMARY (N=5 Close-Approach Safety Test) ===", flush=True)
        print(json.dumps(combined, indent=2), flush=True)

        calm = phase_summaries["calm_hover"]
        close = phase_summaries["close_approach"]
        rec = phase_summaries["recovery_hold"]
        if calm["violations_delta"] != 0 or calm["min_separation_m"] < 1.5:
            raise AssertionError(f"Expected 0 calm violations, got {calm}")
        if close["separation_violations_delta"] <= 0 or close["min_separation_m"] >= min_sep_limit:
            raise AssertionError(f"Deliberate close approach did not trigger separation violation: {close}")
        if close["velocity_violations_delta"] <= 0:
            raise AssertionError(f"Close approach did not trigger velocity-limit violation: {close}")
        logged_total = events_doc["latest_safety_status"]["cumulative"]["total_violations"]
        if len(violation_lines) < logged_total or len(violation_lines) < close["violations_delta"]:
            raise AssertionError(
                f"Logged violation count ({len(violation_lines)}) < reported total ({logged_total})"
            )
        if rec["violations_delta"] != 0 or rec["min_separation_m"] < 1.5:
            raise AssertionError(f"Expected clean recovery hold, got {rec}")
        if overall["stale_samples"] > 5:
            raise AssertionError(f"Unexpected stale samples: {overall['stale_samples']}")
        print("PART1_STEP3_PASS", flush=True)
        return 0
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)


if __name__ == "__main__":
    sys.exit(main())
