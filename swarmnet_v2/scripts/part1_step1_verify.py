#!/usr/bin/env python3
"""Run a live N=5 grid -> V -> circle formation transition with metrics and separation check."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))
sys.path.insert(0, str(REPO_ROOT / "swarmnet_ros2" / "swarmnet_metrics"))

from step7_scale_run import _docker_cmd, dump_logs, run_fg, start_bg, stop_bg
from swarmnet_metrics.stats import SampleRow, compute_summary
import subprocess

EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"


def _load_csv_rows(path: Path) -> list[SampleRow]:
    rows: list[SampleRow] = []
    with path.open("r", encoding="utf-8", newline="") as handle:
        for raw in csv.DictReader(handle):
            rows.append(
                SampleRow(
                    wall_time_s=float(raw["wall_time_s"]),
                    elapsed_wall_s=float(raw["elapsed_wall_s"]),
                    sim_time_s=float(raw["sim_time_s"]),
                    gz_rtf=float(raw["gz_rtf"]),
                    drone_id=int(raw["drone_id"]),
                    gt_x=float(raw["gt_x"]),
                    gt_y=float(raw["gt_y"]),
                    gt_z=float(raw["gt_z"]),
                    est_x=float(raw["est_x"]),
                    est_y=float(raw["est_y"]),
                    est_z=float(raw["est_z"]),
                    target_x=float(raw["target_x"]),
                    target_y=float(raw["target_y"]),
                    target_z=float(raw["target_z"]),
                    truth_error_m=float(raw["truth_error_m"]),
                    est_error_m=float(raw["est_error_m"]),
                    estimator_error_m=float(raw["estimator_error_m"]),
                    battery_valid=raw["battery_valid"].strip().lower() == "true",
                    alive=raw["alive"].strip().lower() == "true",
                    comms_healthy=raw["comms_healthy"].strip().lower() == "true",
                )
            )
    return rows


def main() -> int:
    n = 5
    spacing = 2.0
    altitude = 2.5
    grid_width = 3

    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    csv_host = EVIDENCE_DIR / "part1_step1_n5_transitions.csv"
    summary_host = EVIDENCE_DIR / "part1_step1_n5_summary.json"
    phases_host = EVIDENCE_DIR / "part1_step1_phases.json"
    for p in (csv_host, summary_host, phases_host):
        p.unlink(missing_ok=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "p1s1_drone_spawn",
            start_bg(
                "px4_sitl",
                "p1s1_drone_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "p1s1_truth_streamer",
            start_bg(
                "px4_sitl",
                "p1s1_truth_streamer",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "p1s1_mavros_fleet",
            start_bg(
                "ros2_nodes",
                "p1s1_mavros_fleet",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/part1_step1_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "p1s1_swarm_grid",
            start_bg(
                "ros2_nodes",
                "p1s1_swarm_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} "
                f"altitude_m:={altitude} formation_preset:=grid use_hungarian:=true "
                f"follower_params_file:=/tmp/part1_step1_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 180",
            timeout=200.0,
        )

        # Start continuous metric collection cleanly so SIGINT/SIGTERM flushes CSV & JSON.
        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/part1_step1_n5_transitions.csv "
                f"-p summary_path:=/evidence/part1_step1_n5_summary.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/part1_transition.py "
                f"--n-drones {n} --hold-s 10.0 --tolerance 0.40 --stable-s 2.0 "
                f"--transition-timeout 45.0 --phases-output /evidence/part1_step1_phases.json",
                timeout=160.0,
            )
        finally:
            subprocess.run(
                _docker_cmd("ros2_nodes", "pkill -INT -f '/ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector' || true"),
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

        # Extract master ASSIGNMENT log lines for auditability
        master_logs = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -E 'ASSIGNMENT preset=' /tmp/step7_p1s1_swarm_grid.log || true"),
            capture_output=True,
            text=True,
        )
        if master_logs.stdout.strip():
            print(f"\n=== MASTER ASSIGNMENT LOGS ===\n{master_logs.stdout.strip()}", flush=True)

        rows = _load_csv_rows(csv_host)
        overall = json.loads(summary_host.read_text(encoding="utf-8"))
        phases_doc = json.loads(phases_host.read_text(encoding="utf-8"))

        phase_summaries: dict[str, dict] = {}
        for phase in phases_doc["phases"]:
            sub_rows = [
                r for r in rows if phase["start_wall_s"] <= r.wall_time_s <= phase["end_wall_s"]
            ]
            s = compute_summary(sub_rows)
            phase_summaries[phase["name"]] = {
                "preset": phase["preset"],
                "sample_count": s["sample_count"],
                "duration_wall_s": s["duration_wall_s"],
                "truth_error": s["truth_error"],
                "est_error": s["est_error"],
                "min_separation_m": s["min_separation_m"],
                "stale_samples": s["stale_samples"],
            }

        combined = {"overall": overall, "phases": phase_summaries}
        print("\n=== PART 1 STEP 1 SUMMARY (N=5 grid -> V -> circle) ===", flush=True)
        print(json.dumps(combined, indent=2), flush=True)

        if overall["n_drones"] != n or overall["stale_samples"] > 5:
            raise AssertionError(f"Unexpected stale samples or fleet size: {overall}")
        if not math.isfinite(overall["min_separation_m"]) or overall["min_separation_m"] < 1.2:
            raise AssertionError(f"Unsafe separation during transitions: {overall['min_separation_m']}")
        for hold_name in ("grid_hold", "v_hold", "circle_hold"):
            hold_rms = phase_summaries[hold_name]["truth_error"]["rms_m"]
            if not math.isfinite(hold_rms) or hold_rms > 0.25:
                raise AssertionError(f"{hold_name} RMS truth error too high: {hold_rms}")
        print("PART1_STEP1_PASS", flush=True)
        return 0
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)


if __name__ == "__main__":
    sys.exit(main())
