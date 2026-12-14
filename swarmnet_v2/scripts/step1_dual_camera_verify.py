#!/usr/bin/env python3
"""Host orchestrator for Step 1: N=5 dual camera sources (gz + phone/fixture) verification."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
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
from profile_resources import sample as sample_docker_stats, summarize_rows as summarize_docker_rows  # noqa: E402
from step5_gz_camera_verify import (  # noqa: E402
    _extract_resource_view,
    _fetch_gz_bridge_health,
    _slice_docker_rows,
)
from step7_scale_run import _docker_cmd, count_mavros_logs, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from swarmnet_metrics.stats import compute_summary  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def _assert_no_active_sweeps() -> None:
    res = subprocess.run(
        ["pgrep", "-fl", "step_c_sweep|step_d_scaling_sweep"],
        capture_output=True,
        text=True,
    )
    assert res.returncode != 0 or not res.stdout.strip(), f"Refusing live run while sweep active: {res.stdout}"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--window-s", type=float, default=20.0)
    parser.add_argument(
        "--browser-sentinel",
        default="",
        help="Optional sentinel JSON file; orchestrator prints READY_FOR_BROWSER and waits for this file before landing.",
    )
    parser.add_argument("--browser-wait-timeout-s", type=float, default=120.0)
    args = parser.parse_args()

    _assert_no_active_sweeps()
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)

    phases_json = EVIDENCE_DIR / "step1_dual_camera_phases.json"
    driver_json = EVIDENCE_DIR / "step1_dual_camera_driver.json"
    metrics_csv = EVIDENCE_DIR / "step1_dual_camera_metrics.csv"
    metrics_json = EVIDENCE_DIR / "step1_dual_camera_metrics.json"
    evidence_json = EVIDENCE_DIR / "step1_dual_camera_verify.json"
    evidence_txt = EVIDENCE_DIR / "step1_dual_camera_verify.txt"
    for p in (phases_json, driver_json, metrics_csv, metrics_json, evidence_json, evidence_txt):
        p.unlink(missing_ok=True)
    if args.browser_sentinel:
        Path(args.browser_sentinel).unlink(missing_ok=True)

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

    env_phone_url = os.environ.get("SWARM_PHONE_CAMERA_URL", "").strip()
    phone_source_mode = "phone" if env_phone_url else "fixture"
    phone_url = env_phone_url or "http://127.0.0.1:17060/video"
    phone_drone_id = int(os.environ.get("SWARM_PHONE_CAMERA_DRONE_ID", "1").strip() or "1")
    gz_url = "http://px4_sitl:17050/video"
    gz_drone_id = 1

    try:
        spawn_proc = start_bg(
            "px4_sitl",
            "step1_spawn",
            f"python3 /px4_config/scripts/drone_spawn.py "
            f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} "
            f"--camera-drone-id 1 --camera-width 640 --camera-height 480 --camera-fps 5.0",
        )
        bg_procs.append(("px4_sitl", "step1_spawn", spawn_proc))

        boot_deadline = time.monotonic() + 150.0
        while time.monotonic() < boot_deadline:
            if spawn_proc.poll() is not None:
                raise RuntimeError(f"step1_spawn exited early with rc={spawn_proc.returncode}")
            chk = subprocess.run(
                _docker_cmd("px4_sitl", "cat /tmp/step7_step1_spawn.log 2>/dev/null || true"),
                capture_output=True,
                text=True,
            )
            if "5 PX4 vehicles started" in chk.stdout:
                print(chk.stdout.strip(), flush=True)
                break
            time.sleep(1.0)
        else:
            raise TimeoutError("Timed out waiting for 5 PX4 vehicles to start")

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
            "px4_sitl",
            "step1_gzcam",
            start_bg(
                "px4_sitl",
                "step1_gzcam",
                "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                "exec python3 /px4_config/scripts/gz_camera_bridge.py "
                "--host 0.0.0.0 --port 17050 --model-hint x500_mono_cam_0 "
                "--max-width 640 --max-height 480 --max-fps 10.0",
            ),
        ))
        if phone_source_mode == "fixture":
            bg_procs.append((
                "ros2_nodes",
                "step1_phone_fixture",
                start_bg(
                    "ros2_nodes",
                    "step1_phone_fixture",
                    "exec python3 /swarmnet/scripts/mjpeg_fixture_server.py "
                    "--host 127.0.0.1 --port 17060 --width 640 --height 480 --fps 8.0",
                ),
            ))
            time.sleep(1.0)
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
            f"--n-drones {n} --output /tmp/step1_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step1_grid",
            start_bg(
                "ros2_nodes",
                "step1_grid",
                f"{ros_env} && export SWARM_GZ_CAMERA_URL='{gz_url}' SWARM_GZ_CAMERA_DRONE_ID={gz_drone_id} "
                f"SWARM_PHONE_CAMERA_URL='{phone_url}' SWARM_PHONE_CAMERA_DRONE_ID={phone_drone_id} && "
                f"PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
                f"lead_filter_alpha_pos:=0.70 lead_filter_alpha_vel:=0.65 "
                f"lead_cmd_leash_m:=0.35 lead_follower_brake_start_m:=2.0 lead_follower_brake_stop_m:=1.4 "
                f"enable_map_ui:=true enable_camera_bridge:=true map_ui_host:=0.0.0.0 map_ui_port:=8080 "
                f"follower_params_file:=/tmp/step1_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        pre_gz_health = _fetch_gz_bridge_health()
        assert pre_gz_health["subscribed"] is False and pre_gz_health["active_clients"] == 0, (
            f"Expected gz_camera_bridge idle before stream: {pre_gz_health}"
        )

        docker_rows: list[dict[str, str | float]] = []
        stop_sampler = threading.Event()
        sampler_errors: list[str] = []

        def _sampler_loop() -> None:
            while not stop_sampler.is_set():
                t_loop = time.monotonic()
                try:
                    tick_ts = time.time()
                    sampled = sample_docker_stats()
                    for row in sampled:
                        row["timestamp"] = tick_ts
                    docker_rows.extend(sampled)
                except Exception as exc:
                    sampler_errors.append(str(exc))
                wait_s = max(0.1, 0.9 - (time.monotonic() - t_loop))
                stop_sampler.wait(wait_s)

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/step1_dual_camera_metrics.csv "
                f"-p summary_path:=/evidence/step1_dual_camera_metrics.json",
            )
        )
        sampler_thread = threading.Thread(target=_sampler_loop, daemon=True)
        sampler_thread.start()

        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step1_dual_camera_driver.py "
                f"--gz-drone-id {gz_drone_id} --phone-drone-id {phone_drone_id} "
                f"--map-url http://127.0.0.1:8080 --window-s {args.window_s} "
                f"--phase-file /evidence/step1_dual_camera_phases.json "
                f"--output /evidence/step1_dual_camera_driver.json",
                timeout=max(120.0, args.window_s * 5.0 + 30.0),
            )
        finally:
            stop_sampler.set()
            sampler_thread.join(timeout=5.0)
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

        post_bench_gz_health = _fetch_gz_bridge_health()

        browser_check = None
        if args.browser_sentinel:
            sentinel = Path(args.browser_sentinel)
            print(f"READY_FOR_BROWSER http://127.0.0.1:8080/ sentinel={sentinel}", flush=True)
            deadline = time.monotonic() + args.browser_wait_timeout_s
            while not sentinel.exists() and time.monotonic() < deadline:
                time.sleep(0.5)
            if not sentinel.exists():
                raise TimeoutError(f"Timed out waiting for browser sentinel {sentinel}")
            browser_check = json.loads(sentinel.read_text(encoding="utf-8"))
            # Ensure browser check stops streams before landing
            subprocess.run(
                _docker_cmd(
                    "ros2_nodes",
                    "python3 -c \"import urllib.request; req=urllib.request.Request('http://127.0.0.1:8080/api/camera/stop', data=b'{}', method='POST', headers={'Content-Type':'application/json'}); print(urllib.request.urlopen(req, timeout=5).read().decode())\"",
                ),
                check=False,
            )
            time.sleep(1.5)

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        grid_min_sep_log = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -c 'SAFETY_VIOLATION kind=MIN_SEPARATION' /tmp/step7_step1_grid.log || true"),
            capture_output=True,
            text=True,
        )
        grid_min_sep_count = int(grid_min_sep_log.stdout.strip() or "0")
        mavros_info = count_mavros_logs(service="ros2_nodes", log_path="/tmp/step7_step1_mavros.log", n_drones=n)

        driver_report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics_report = json.loads(metrics_json.read_text(encoding="utf-8"))
        rows = _load_csv_rows(metrics_csv)

        per_window: dict[str, dict] = {}
        for key in ("streams_0", "streams_1", "streams_2"):
            w = driver_report[key]
            w_rows = [r for r in rows if float(w["start_wall_s"]) <= r.wall_time_s <= float(w["end_wall_s"])]
            w_metrics = compute_summary(w_rows)
            w_drows = _slice_docker_rows(docker_rows, float(w["start_wall_s"]), float(w["end_wall_s"]))
            w_res = _extract_resource_view(summarize_docker_rows(w_drows))
            per_window[key] = {"driver": w, "metrics": w_metrics, "resources": w_res}

        assert metrics_report["min_separation_m"] >= 1.2, (
            f"Overall min_separation_m={metrics_report['min_separation_m']:.3f}m < 1.2 m"
        )
        assert grid_min_sep_count == 0, f"SafetyMonitor logged {grid_min_sep_count} MIN_SEPARATION violations"
        assert post_bench_gz_health["subscribed"] is False and post_bench_gz_health["active_clients"] == 0, (
            f"Gazebo bridge stayed subscribed after benchmark stop: {post_bench_gz_health}"
        )

        combined = {
            "n_drones": n,
            "gz_drone_id": gz_drone_id,
            "phone_drone_id": phone_drone_id,
            "phone_source_mode": phone_source_mode,
            "topics": {
                "gz": f"/drone_{gz_drone_id}/camera/gz/image_raw/compressed",
                "phone": f"/drone_{phone_drone_id}/camera/phone/image_raw/compressed",
            },
            "mavros": mavros_info,
            "safety_monitor_min_sep_violations": grid_min_sep_count,
            "overall_metrics": metrics_report,
            "pre_gz_bridge": pre_gz_health,
            "post_bench_gz_bridge": post_bench_gz_health,
            "windows": per_window,
            "cap_and_stop": driver_report["cap_and_stop"],
            "browser_dual_stream_check": browser_check,
            "sampler_errors": sampler_errors,
        }
        evidence_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")

        lines = [
            "SwarmNet v2 Step 1 — Separate Gazebo + Phone Camera Streams (Max 2)",
            f"phone_source_mode={phone_source_mode} (gz={combined['topics']['gz']}, phone={combined['topics']['phone']})",
            f"overall_gz_min_sep={metrics_report['min_separation_m']:.3f}m safety_min_sep_violations={grid_min_sep_count}",
            f"mavros: starts={mavros_info['mavros_starts']} deaths={mavros_info['mavros_deaths']} respawns={mavros_info['mavros_respawns']}",
        ]
        for label, key in (("0_streams", "streams_0"), ("1_stream_gz", "streams_1"), ("2_streams_gz_phone", "streams_2")):
            wd = per_window[key]["driver"]
            wm = per_window[key]["metrics"]
            wr = per_window[key]["resources"]
            lines.append(
                f"{label} ({wd['duration_s']:.2f}s): ffmpeg_max={wd['ffmpeg_max_procs']} "
                f"rtf={wm['real_time_factor']:.3f} gz_rtf={wm['mean_gz_rtf']:.3f} "
                f"total_cpu_mean={wr['total_cpu_mean_pct']:.1f}% "
                f"(px4={wr['px4_cpu_mean_pct']:.1f}%, ros2={wr['ros2_cpu_mean_pct']:.1f}%) "
                f"ram_peak={wr['ram_peak_gib']:.3f} GiB"
            )
        lines.append(
            f"cap_and_stop: max_3viewer_streams={driver_report['cap_and_stop']['max_streams_during_3_viewers']} "
            f"post_stop_ffmpeg={driver_report['cap_and_stop']['post_stop_ffmpeg_procs']} "
            f"post_stop_gz_subscribed={post_bench_gz_health['subscribed']}"
        )
        if browser_check is not None:
            lines.append(f"browser_dual_stream_check: {json.dumps(browser_check)}")

        summary_txt = "\n".join(lines)
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 1 DUAL CAMERA VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
