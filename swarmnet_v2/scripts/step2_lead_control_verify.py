#!/usr/bin/env python3
"""Host orchestrator for Step 2: verify click-to-go limits, geofence, deadman stop, and stale-lead freeze."""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
MASTER_ROOT = V2_ROOT / "swarmnet_ros2" / "swarmnet_master"
METRICS_ROOT = V2_ROOT / "swarmnet_ros2" / "swarmnet_metrics"
sys.path.insert(0, str(SCRIPTS_DIR))
sys.path.insert(0, str(MASTER_ROOT))
sys.path.insert(0, str(METRICS_ROOT))

from part1_step1_verify import _load_csv_rows  # noqa: E402
from step7_scale_run import _docker_cmd, count_mavros_logs, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from swarmnet_master.lead_drone import LeadDroneConfig, LeadDroneController  # noqa: E402
from swarmnet_metrics.stats import compute_summary  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def _measure_settled_jitter(csv_path: Path, *, lead_id: int, t_start_wall: float, t_end_wall: float) -> dict[str, float]:
    """Compute follower setpoint step jitter and hover truth RMS on a settled HOLD CSV window."""
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        rows = [
            r for r in csv.DictReader(handle)
            if t_start_wall <= float(r["wall_time_s"]) <= t_end_wall
        ]
    by_drone: dict[int, list[dict[str, str]]] = {}
    for r in rows:
        by_drone.setdefault(int(r["drone_id"]), []).append(r)
    deltas: list[float] = []
    for did, rs in by_drone.items():
        if did == lead_id:
            continue
        for i in range(1, len(rs)):
            dx = float(rs[i]["target_x"]) - float(rs[i - 1]["target_x"])
            dy = float(rs[i]["target_y"]) - float(rs[i - 1]["target_y"])
            deltas.append(math.hypot(dx, dy))
    errs = [float(r["truth_error_m"]) for r in rows]
    return {
        "samples": float(len(rows)),
        "follower_jitter_rms_m": math.sqrt(sum(d * d for d in deltas) / len(deltas)) if deltas else 0.0,
        "follower_jitter_max_m": max(deltas) if deltas else 0.0,
        "hover_truth_rms_m": math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else 0.0,
        "hover_truth_max_m": max(errs) if errs else 0.0,
    }


def _replay_filter_jitter(csv_path: Path, *, lead_id: int, t_start_wall: float, t_end_wall: float) -> dict[str, dict[str, float]]:
    """Replay the same recorded lead telemetry through 0.45/0.30 vs 0.70/0.65 filters."""
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        rows = [
            r for r in csv.DictReader(handle)
            if t_start_wall <= float(r["wall_time_s"]) <= t_end_wall
        ]
    by_t: dict[float, dict[int, tuple[tuple[float, float, float], tuple[float, float, float]]]] = {}
    for r in rows:
        tw = float(r["wall_time_s"])
        pos = (float(r["est_x"]), float(r["est_y"]), float(r["est_z"]))
        by_t.setdefault(tw, {})[int(r["drone_id"])] = (pos, (0.0, 0.0, 0.0))
    ts_sorted = sorted(by_t)
    results: dict[str, dict[str, float]] = {}
    for label, a_pos, a_vel in (("alpha_0.45_0.30", 0.45, 0.30), ("alpha_0.70_0.65", 0.70, 0.65)):
        ctrl = LeadDroneController(LeadDroneConfig(filter_alpha_pos=a_pos, filter_alpha_vel=a_vel))
        first_pos = by_t[ts_sorted[0]][lead_id][0]
        ctrl.select_lead(lead_id, measured_pos=first_pos, altitude_m=2.5)
        prev_tgts: dict[int, tuple[float, float]] | None = None
        deltas: list[float] = []
        for idx, tw in enumerate(ts_sorted):
            dt = 0.1 if idx == 0 else max(0.01, min(0.25, tw - ts_sorted[idx - 1]))
            pos_map = {d: v[0] for d, v in by_t[tw].items()}
            vel_map = {d: v[1] for d, v in by_t[tw].items()}
            out = ctrl.step(
                dt_s=dt,
                now_mono=100.0 + idx * 0.1,
                preset="grid",
                spacing_m=2.0,
                altitude_m=2.5,
                active_ids=tuple(sorted(pos_map)),
                live_positions=pos_map,
                live_velocities=vel_map,
            )
            cur_tgts = {t.drone_id: (t.x, t.y) for t in out.targets if t.drone_id != lead_id}
            if prev_tgts is not None:
                for did, xy in cur_tgts.items():
                    if did in prev_tgts:
                        deltas.append(math.hypot(xy[0] - prev_tgts[did][0], xy[1] - prev_tgts[did][1]))
            prev_tgts = cur_tgts
        results[label] = {
            "replay_jitter_rms_m": math.sqrt(sum(d * d for d in deltas) / len(deltas)) if deltas else 0.0,
            "replay_jitter_max_m": max(deltas) if deltas else 0.0,
        }
    return results

KILL_REQ_HOST = EVIDENCE_DIR / ".step2_kill_request"
KILL_DONE_HOST = EVIDENCE_DIR / ".step2_kill_done"


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    driver_json = EVIDENCE_DIR / "step2_lead_control_driver.json"
    metrics_csv = EVIDENCE_DIR / "step2_lead_control.csv"
    metrics_json = EVIDENCE_DIR / "step2_lead_control_metrics.json"
    evidence_json = EVIDENCE_DIR / "step2_lead_control_verify.json"
    evidence_txt = EVIDENCE_DIR / "step2_lead_control_verify.txt"
    for p in (driver_json, metrics_csv, metrics_json, evidence_json, evidence_txt, KILL_REQ_HOST, KILL_DONE_HOST):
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
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
                f"lead_filter_alpha_pos:=0.70 lead_filter_alpha_vel:=0.65 "
                f"lead_cmd_leash_m:=0.35 lead_follower_brake_start_m:=2.0 lead_follower_brake_stop_m:=1.4 "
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

        grid_min_sep_log = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -c 'SAFETY_VIOLATION kind=MIN_SEPARATION' /tmp/step7_step2_grid.log || true"),
            capture_output=True,
            text=True,
        )
        grid_min_sep_count = int(grid_min_sep_log.stdout.strip() or "0")
        mavros_info = count_mavros_logs(service="ros2_nodes", log_path="/tmp/step7_step2_mavros.log", n_drones=n)

        report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics = json.loads(metrics_json.read_text(encoding="utf-8"))
        kill_wall_s = float(report["stale_lead_freeze"]["kill_wall_s"])
        all_rows = _load_csv_rows(metrics_csv)
        pre_kill_summary = compute_summary([r for r in all_rows if r.wall_time_s < kill_wall_s])
        surviving_ids = {did for did in range(2, n + 1)}
        post_kill_alive_summary = compute_summary([
            r for r in all_rows if r.wall_time_s >= kill_wall_s and r.drone_id in surviving_ids
        ])
        assert pre_kill_summary["min_separation_m"] >= 1.2, (
            f"Pre-kill Gazebo ground-truth min_separation_m={pre_kill_summary['min_separation_m']:.3f}m < 1.2 m"
        )
        assert post_kill_alive_summary["min_separation_m"] >= 1.2, (
            f"Post-kill active-fleet min_separation_m={post_kill_alive_summary['min_separation_m']:.3f}m < 1.2 m"
        )
        assert grid_min_sep_count == 0, (
            f"SafetyMonitor logged {grid_min_sep_count} MIN_SEPARATION violations in /tmp/step7_step2_grid.log"
        )
        assert report["stale_lead_freeze"]["lead_drone_id_after_kill"] == 1
        assert report["stale_lead_freeze"]["state"] == "LEAD_STALE_FROZEN"

        # Filter jitter & hover RMS comparison: Step 1 settled hold (0.45/0.30) vs Step 2 settled hold (0.70/0.65)
        hw = report["hover_window"]
        after_live = _measure_settled_jitter(
            metrics_csv, lead_id=hw["lead_drone_id"], t_start_wall=hw["start_wall_s"], t_end_wall=hw["end_wall_s"]
        )
        step1_csv = EVIDENCE_DIR / "step1_lead_verify.csv"
        if step1_csv.exists():
            with step1_csv.open("r", encoding="utf-8", newline="") as hf:
                s1_times = [float(r["wall_time_s"]) for r in csv.DictReader(hf)]
            s1_end = max(s1_times)
            before_live = _measure_settled_jitter(
                step1_csv, lead_id=3, t_start_wall=s1_end - 5.0, t_end_wall=s1_end
            )
            replay_cmp = _replay_filter_jitter(
                step1_csv, lead_id=3, t_start_wall=s1_end - 5.0, t_end_wall=s1_end
            )
        else:
            before_live = None
            replay_cmp = _replay_filter_jitter(
                metrics_csv, lead_id=hw["lead_drone_id"], t_start_wall=hw["start_wall_s"], t_end_wall=hw["end_wall_s"]
            )

        jitter_comparison = {
            "before_live_step1_0.45_0.30": before_live,
            "after_live_step2_0.70_0.65": after_live,
            "matched_telemetry_replay": replay_cmp,
        }
        evidence_json.write_text(
            json.dumps(
                {
                    "n_drones": n,
                    "mavros": mavros_info,
                    "safety_monitor_min_sep_violations": grid_min_sep_count,
                    "pre_kill_gz_min_sep_m": pre_kill_summary["min_separation_m"],
                    "post_kill_alive_gz_min_sep_m": post_kill_alive_summary["min_separation_m"],
                    "driver": report,
                    "metrics": metrics,
                    "filter_jitter_comparison": jitter_comparison,
                },
                indent=2,
            ),
            encoding="utf-8",
        )

        c = report["click_to_go"]
        g = report["geofence"]
        t = report["teleop_deadman"]
        s = report["stale_lead_freeze"]
        b_j = before_live["follower_jitter_rms_m"] if before_live else float("nan")
        b_h = before_live["hover_truth_rms_m"] if before_live else float("nan")
        summary_txt = "\n".join([
            "SwarmNet v2 Step 2 Lead-Drone Control Verification",
            f"n_drones={n} pre_kill_gz_min_sep={pre_kill_summary['min_separation_m']:.3f}m "
            f"post_kill_alive_gz_min_sep={post_kill_alive_summary['min_separation_m']:.3f}m "
            f"raw_all_including_killed_wreck_min_sep={metrics['min_separation_m']:.3f}m "
            f"safety_min_sep_violations={grid_min_sep_count} "
            f"rtf={metrics['real_time_factor']:.3f} gz_rtf={metrics['mean_gz_rtf']:.3f}",
            f"mavros: starts={mavros_info['mavros_starts']} deaths={mavros_info['mavros_deaths']} "
            f"respawns={mavros_info['mavros_respawns']}",
            f"click_to_go: +8.0m in {c['elapsed_s']:.2f}s max_spd={c['max_cmd_speed_mps']:.3f}m/s "
            f"max_acc={c['max_cmd_accel_mps2']:.3f}m/s^2 final_err={c['final_lead_error_m']:.3f}m "
            f"sync_min_sep={c['sync_min_sep_3d_m']:.3f}m (samples={c['sync_samples']} max_skew={c['max_sync_skew_s']:.4f}s)",
            f"geofence: 200m={g['goal_200m']['state']} 149m={g['goal_149m']['state']}",
            f"teleop_deadman: north={t['north_moved_m']:.3f}m max_acc={t['max_cmd_accel_mps2']:.3f}m/s^2 "
            f"decel_start={t['decel_start_latency_s']:.3f}s full_stop={t['deadman_full_stop_s']:.3f}s "
            f"sync_min_sep={t['sync_min_sep_3d_m']:.3f}m post_drift={t['post_stop_drift_m']:.3f}m",
            f"stale_lead: detect={s['detect_latency_s']:.3f}s state={s['state']} "
            f"lead_id={s['lead_drone_id_after_kill']} auto_promoted={s['auto_promoted']} "
            f"target_drift={s['max_target_drift_m']:.5f}m",
            f"filter_jitter_live: before(0.45/0.30) jitter_rms={b_j:.5f}m hover_rms={b_h:.5f}m | "
            f"after(0.70/0.65) jitter_rms={after_live['follower_jitter_rms_m']:.5f}m "
            f"hover_rms={after_live['hover_truth_rms_m']:.5f}m",
            f"filter_jitter_replay: 0.45/0.30_rms={replay_cmp['alpha_0.45_0.30']['replay_jitter_rms_m']:.5f}m "
            f"-> 0.70/0.65_rms={replay_cmp['alpha_0.70_0.65']['replay_jitter_rms_m']:.5f}m",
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
