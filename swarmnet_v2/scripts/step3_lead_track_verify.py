#!/usr/bin/env python3
"""Host orchestrator for Step 3: 20 m moving-lead follower tracking benchmark at N=5."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import statistics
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
from swarmnet_master.formation import lead_follower_slots  # noqa: E402
from swarmnet_metrics.stats import SampleRow, compute_summary  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def _interp_time_at_x(times: list[float], xs: list[float], target_x: float) -> float | None:
    """Interpolate earliest timestamp when Lead Gazebo X crossed target_x during East travel."""
    for i in range(1, len(times)):
        x0, x1 = xs[i - 1], xs[i]
        if x0 <= target_x <= x1 and x1 > x0 + 1e-6:
            frac = (target_x - x0) / (x1 - x0)
            return times[i - 1] + frac * (times[i] - times[i - 1])
    return None


def _compute_follower_tracking_and_lag(
    rows: list[SampleRow],
    *,
    lead_id: int,
    t_start: float,
    t_arrival: float,
    t_settled: float,
) -> dict:
    """Compute formation RMS, rigid geometry distortion, and spatial/temporal follower lag."""
    move_rows = [r for r in rows if t_start <= r.wall_time_s <= t_settled]
    by_t: dict[float, dict[int, SampleRow]] = {}
    for r in move_rows:
        by_t.setdefault(r.wall_time_s, {})[r.drone_id] = r
    ts_sorted = [tw for tw in sorted(by_t) if len(by_t[tw]) == 5]

    # Pre-move settled offsets relative to Lead 1 position/targets
    follower_ids = (2, 3, 4, 5)
    pre_rows = [by_t[tw] for tw in ts_sorted if tw <= t_start + 0.5] or [by_t[ts_sorted[0]]]
    offsets_x: dict[int, float] = {}
    offsets_y: dict[int, float] = {}
    _, nominal_slots = lead_follower_slots("grid", 4, spacing_m=2.0, altitude_m=2.5)
    # Match each follower slot offset from its pre-move target relative to Lead 1 target
    t0_snap = pre_rows[0]
    for fid in follower_ids:
        dx = t0_snap[fid].target_x - t0_snap[lead_id].target_x
        dy = t0_snap[fid].target_y - t0_snap[lead_id].target_y
        # Snap to exact nearest nominal offset so grid slot identity is exact
        best_s = min(nominal_slots, key=lambda s: math.hypot(s.x - dx, s.y - dy))
        offsets_x[fid] = best_s.x
        offsets_y[fid] = best_s.y

    lead_times = [tw for tw in ts_sorted if tw <= t_arrival + 1.0]
    lead_gt_xs = [by_t[tw][lead_id].gt_x for tw in lead_times]
    x_start = lead_gt_xs[0]
    x_end = lead_gt_xs[-1]

    follower_setpoint_errs: list[float] = []
    follower_rigid_errs: list[float] = []
    spatial_lags_m: list[float] = []
    temporal_lags_s: list[float] = []
    cruise_spatial_lags_m: list[float] = []
    cruise_temporal_lags_s: list[float] = []
    per_follower: dict[str, dict[str, float]] = {}
    per_f_spatial: dict[int, list[float]] = {fid: [] for fid in follower_ids}
    per_f_temporal: dict[int, list[float]] = {fid: [] for fid in follower_ids}
    per_f_rigid: dict[int, list[float]] = {fid: [] for fid in follower_ids}

    for tw in ts_sorted:
        if tw > t_arrival:
            continue
        snap = by_t[tw]
        l_row = snap[lead_id]
        for fid in follower_ids:
            f_row = snap[fid]
            follower_setpoint_errs.append(f_row.truth_error_m)
            rx = f_row.gt_x - (l_row.gt_x + offsets_x[fid])
            ry = f_row.gt_y - (l_row.gt_y + offsets_y[fid])
            rz = f_row.gt_z - l_row.gt_z
            r_err = math.sqrt(rx * rx + ry * ry + rz * rz)
            follower_rigid_errs.append(r_err)
            per_f_rigid[fid].append(r_err)

            # Along +X travel: positive spatial lag = follower falls behind (lead_x + offset_x - follower_x)
            slag = (l_row.gt_x + offsets_x[fid]) - f_row.gt_x
            spatial_lags_m.append(slag)
            per_f_spatial[fid].append(slag)

            # Equiv Lead X position for this follower: x_fol - offset_x
            fol_equiv_x = f_row.gt_x - offsets_x[fid]
            if x_start + 1.0 <= fol_equiv_x <= x_end - 1.0:
                t_crossed = _interp_time_at_x(lead_times, lead_gt_xs, fol_equiv_x)
                if t_crossed is not None:
                    tlag = tw - t_crossed
                    temporal_lags_s.append(tlag)
                    per_f_temporal[fid].append(tlag)
                    if x_start + 3.0 <= l_row.gt_x <= x_end - 3.0:
                        cruise_spatial_lags_m.append(slag)
                        cruise_temporal_lags_s.append(tlag)

    def _stats(vals: list[float]) -> dict[str, float]:
        if not vals:
            return {"count": 0, "mean": 0.0, "rms": 0.0, "p95": 0.0, "max": 0.0}
        svals = sorted(vals)
        p95_idx = min(len(svals) - 1, int(0.95 * (len(svals) - 1)))
        return {
            "count": len(vals),
            "mean": statistics.mean(vals),
            "rms": math.sqrt(sum(v * v for v in vals) / len(vals)),
            "p95": svals[p95_idx],
            "max": max(vals),
        }

    for fid in follower_ids:
        per_follower[str(fid)] = {
            "rigid_formation_rms_m": _stats(per_f_rigid[fid])["rms"],
            "spatial_lag_mean_m": _stats(per_f_spatial[fid])["mean"],
            "spatial_lag_max_m": _stats(per_f_spatial[fid])["max"],
            "temporal_lag_mean_s": _stats(per_f_temporal[fid])["mean"],
            "temporal_lag_max_s": _stats(per_f_temporal[fid])["max"],
        }

    travel_summary = compute_summary([r for r in rows if t_start <= r.wall_time_s <= t_arrival])
    full_summary = compute_summary(move_rows)
    return {
        "travel_fleet_summary": {
            "truth_rms_m": travel_summary["truth_error"]["rms_m"],
            "truth_p95_m": travel_summary["truth_error"]["p95_m"],
            "truth_max_m": travel_summary["truth_error"]["max_m"],
            "min_separation_m": travel_summary["min_separation_m"],
            "real_time_factor": travel_summary["real_time_factor"],
            "mean_gz_rtf": travel_summary["mean_gz_rtf"],
        },
        "settled_move_plus_hold_summary": {
            "truth_rms_m": full_summary["truth_error"]["rms_m"],
            "min_separation_m": full_summary["min_separation_m"],
        },
        "follower_setpoint_tracking_error_m": _stats(follower_setpoint_errs),
        "follower_rigid_formation_error_m": _stats(follower_rigid_errs),
        "follower_spatial_lag_m": _stats(spatial_lags_m),
        "follower_temporal_lag_s": _stats(temporal_lags_s),
        "cruise_follower_spatial_lag_m": _stats(cruise_spatial_lags_m),
        "cruise_follower_temporal_lag_s": _stats(cruise_temporal_lags_s),
        "per_follower": per_follower,
    }


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    driver_json = EVIDENCE_DIR / "step3_lead_track_driver.json"
    metrics_csv = EVIDENCE_DIR / "step3_lead_track.csv"
    metrics_json = EVIDENCE_DIR / "step3_lead_track_metrics.json"
    evidence_json = EVIDENCE_DIR / "step3_lead_track_verify.json"
    evidence_txt = EVIDENCE_DIR / "step3_lead_track_verify.txt"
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
            "step3t_spawn",
            start_bg(
                "px4_sitl",
                "step3t_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step3t_truth",
            start_bg(
                "px4_sitl",
                "step3t_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step3t_mavros",
            start_bg(
                "ros2_nodes",
                "step3t_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step3t_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step3t_grid",
            start_bg(
                "ros2_nodes",
                "step3t_grid",
                f"{ros_env} && PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
                f"lead_filter_alpha_pos:=0.70 lead_filter_alpha_vel:=0.65 "
                f"lead_cmd_leash_m:=0.35 lead_follower_brake_start_m:=2.0 lead_follower_brake_stop_m:=1.4 "
                f"goal_tolerance_m:=0.30 map_ui_port:=18080 follower_params_file:=/tmp/step3t_params.yaml",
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
                f"-p csv_path:=/evidence/step3_lead_track.csv "
                f"-p summary_path:=/evidence/step3_lead_track_metrics.json",
            )
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step3_lead_track_driver.py "
                f"--n-drones {n} --distance-m 20.0 --map-url http://127.0.0.1:18080 "
                f"--output /evidence/step3_lead_track_driver.json",
                timeout=120.0,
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

        grid_min_sep_log = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -c 'SAFETY_VIOLATION kind=MIN_SEPARATION' /tmp/step7_step3t_grid.log || true"),
            capture_output=True,
            text=True,
        )
        grid_min_sep_count = int(grid_min_sep_log.stdout.strip() or "0")
        mavros_info = count_mavros_logs(service="ros2_nodes", log_path="/tmp/step7_step3t_mavros.log", n_drones=n)

        driver_report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics_report = json.loads(metrics_json.read_text(encoding="utf-8"))
        rows = _load_csv_rows(metrics_csv)
        tracking = _compute_follower_tracking_and_lag(
            rows,
            lead_id=1,
            t_start=float(driver_report["move_start_wall_s"]),
            t_arrival=float(driver_report["arrival_wall_s"]),
            t_settled=float(driver_report["settle_end_wall_s"]),
        )

        assert metrics_report["min_separation_m"] >= 1.2, (
            f"Overall Gazebo min_separation_m={metrics_report['min_separation_m']:.3f}m < 1.2 m"
        )
        assert grid_min_sep_count == 0, f"SafetyMonitor logged {grid_min_sep_count} MIN_SEPARATION violations"
        assert metrics_report["stale_samples"] <= n

        combined = {
            "n_drones": n,
            "mavros": mavros_info,
            "safety_monitor_min_sep_violations": grid_min_sep_count,
            "driver": driver_report,
            "overall_metrics": metrics_report,
            "follower_tracking_and_lag": tracking,
        }
        evidence_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")

        tr = tracking["travel_fleet_summary"]
        fs = tracking["follower_setpoint_tracking_error_m"]
        fr = tracking["follower_rigid_formation_error_m"]
        sl = tracking["follower_spatial_lag_m"]
        tl = tracking["follower_temporal_lag_s"]
        csl = tracking["cruise_follower_spatial_lag_m"]
        ctl = tracking["cruise_follower_temporal_lag_s"]
        summary_txt = "\n".join([
            "SwarmNet v2 Step 3 Live 20 m Moving-Lead Follower Tracking Verification",
            f"n_drones={n} distance=20.0m elapsed={driver_report['move_elapsed_s']:.2f}s "
            f"max_cmd_spd={driver_report['max_cmd_speed_mps']:.3f}m/s max_cmd_acc={driver_report['max_cmd_accel_mps2']:.3f}m/s^2",
            f"mavros: starts={mavros_info['mavros_starts']} deaths={mavros_info['mavros_deaths']} "
            f"respawns={mavros_info['mavros_respawns']}",
            f"overall_gz_min_sep={metrics_report['min_separation_m']:.3f}m "
            f"travel_gz_min_sep={tr['min_separation_m']:.3f}m "
            f"sync_min_sep={driver_report['sync_min_sep_3d_m']:.3f}m "
            f"safety_min_sep_violations={grid_min_sep_count} "
            f"rtf={tr['real_time_factor']:.3f} gz_rtf={tr['mean_gz_rtf']:.3f}",
            f"travel_fleet_truth_rms={tr['truth_rms_m']:.3f}m p95={tr['truth_p95_m']:.3f}m max={tr['truth_max_m']:.3f}m",
            f"follower_setpoint_tracking: rms={fs['rms']:.3f}m p95={fs['p95']:.3f}m max={fs['max']:.3f}m",
            f"rigid_formation_distortion: rms={fr['rms']:.3f}m p95={fr['p95']:.3f}m max={fr['max']:.3f}m",
            f"follower_spatial_lag: mean={sl['mean']:.3f}m p95={sl['p95']:.3f}m max={sl['max']:.3f}m | "
            f"cruise mean={csl['mean']:.3f}m max={csl['max']:.3f}m",
            f"follower_temporal_lag: mean={tl['mean']:.3f}s p95={tl['p95']:.3f}s max={tl['max']:.3f}s | "
            f"cruise mean={ctl['mean']:.3f}s max={ctl['max']:.3f}s",
        ])
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 3 MOVING-LEAD 20M FOLLOWER TRACKING VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
