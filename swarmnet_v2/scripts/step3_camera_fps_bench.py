#!/usr/bin/env python3
"""Host orchestrator running N=5 single-job 60s Gazebo camera benchmarks (2x4 grid + start/end baselines)."""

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
METRICS_ROOT = V2_ROOT / "swarmnet_ros2" / "swarmnet_metrics"
sys.path.insert(0, str(SCRIPTS_DIR))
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

CONDITIONS: tuple[dict, ...] = (
    {"label": "baseline_start", "mode": "baseline"},
    {"label": "320x240_5hz", "mode": "camera", "width": 320, "height": 240, "fps": 5.0},
    {"label": "320x240_8hz", "mode": "camera", "width": 320, "height": 240, "fps": 8.0},
    {"label": "320x240_10hz", "mode": "camera", "width": 320, "height": 240, "fps": 10.0},
    {"label": "320x240_15hz", "mode": "camera", "width": 320, "height": 240, "fps": 15.0},
    {"label": "640x480_5hz", "mode": "camera", "width": 640, "height": 480, "fps": 5.0},
    {"label": "640x480_8hz", "mode": "camera", "width": 640, "height": 480, "fps": 8.0},
    {"label": "640x480_10hz", "mode": "camera", "width": 640, "height": 480, "fps": 10.0},
    {"label": "640x480_15hz", "mode": "camera", "width": 640, "height": 480, "fps": 15.0},
    {"label": "baseline_end", "mode": "baseline"},
)


def _assert_no_active_sweeps() -> None:
    res = subprocess.run(
        ["pgrep", "-fl", "step_c_sweep|step_d_scaling_sweep|step2_speed_sweep"],
        capture_output=True,
        text=True,
    )
    assert res.returncode != 0 or not res.stdout.strip(), f"Refusing live run while sweep active: {res.stdout}"


def _probe_gz_live_rate_capability(topic_hint: str) -> dict:
    """Empirically inspect Gazebo sensor services and test whether .../set_rate alters rate without restart."""
    svc_res = subprocess.run(
        _docker_cmd(
            "px4_sitl",
            "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
            "gz service -l 2>&1 | grep -iE 'camera|sensor|image|update|rate|set_' || true",
        ),
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    topic_res = subprocess.run(
        _docker_cmd(
            "px4_sitl",
            "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
            + (f"gz topic -i -t '{topic_hint}' 2>&1 || true" if topic_hint else "echo no_topic"),
        ),
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    matching_svcs = [line.strip() for line in svc_res.stdout.splitlines() if line.strip()]
    cam_set_rate_svcs = [s for s in matching_svcs if s.endswith("/set_rate") and ("imager" in s or "camera" in s)]
    resolution_svcs = [s for s in matching_svcs if any(k in s.lower() for k in ("width", "height", "resolution", "resize"))]

    svc_info = ""
    call_result = ""
    measured_before_hz: float | None = None
    measured_after_2hz: float | None = None
    live_changed = False

    if cam_set_rate_svcs:
        svc_name = cam_set_rate_svcs[0]
        info_res = subprocess.run(
            _docker_cmd(
                "px4_sitl",
                "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                f"gz service -i -s '{svc_name}' 2>&1 || true",
            ),
            capture_output=True,
            text=True,
            timeout=15.0,
        )
        svc_info = info_res.stdout.strip()

        def _measure_6s_hz() -> float:
            h0 = _fetch_gz_bridge_health()
            t0 = time.monotonic()
            subprocess.run(
                _docker_cmd("px4_sitl", "curl -sS --max-time 6 http://127.0.0.1:17050/video >/dev/null 2>&1 || true"),
                capture_output=True,
                text=True,
                timeout=12.0,
            )
            dt = max(1e-3, time.monotonic() - t0)
            h1 = _fetch_gz_bridge_health()
            return round((int(h1["frames_received"]) - int(h0["frames_received"])) / dt, 3)

        measured_before_hz = _measure_6s_hz()
        call_res = subprocess.run(
            _docker_cmd(
                "px4_sitl",
                "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                f"gz service -s '{svc_name}' --reqtype gz.msgs.Double --reptype gz.msgs.Empty "
                "--timeout 3000 --req 'data: 2.0' 2>&1 || "
                f"gz service -s '{svc_name}' --reqtype gz.msgs.Double --reptype gz.msgs.Boolean "
                "--timeout 3000 --req 'data: 2.0' 2>&1 || true",
            ),
            capture_output=True,
            text=True,
            timeout=15.0,
        )
        call_result = call_res.stdout.strip()
        time.sleep(0.5)
        measured_after_2hz = _measure_6s_hz()
        # Verify whether asking for 2.0 Hz (when sim started at 5.0 Hz) measurably reduced wall rate
        if measured_before_hz is not None and measured_after_2hz is not None:
            live_changed = (measured_after_2hz < measured_before_hz * 0.75) and (measured_after_2hz > 0.0)

    return {
        "topic_inspected": topic_hint,
        "matching_gz_services": matching_svcs,
        "camera_set_rate_services": cam_set_rate_svcs,
        "resolution_services": resolution_svcs,
        "set_rate_service_info": svc_info,
        "set_rate_call_2hz_output": call_result,
        "measured_hz_before_set_rate": measured_before_hz,
        "measured_hz_after_set_rate_2hz": measured_after_2hz,
        "topic_info_head": [line.strip() for line in topic_res.stdout.splitlines()[:10] if line.strip()],
        "live_rate_change_supported": live_changed,
        "live_resolution_change_supported": bool(resolution_svcs),
    }


def _run_single_condition(
    cond: dict,
    *,
    window_s: float,
    probe_gz_services: bool,
) -> tuple[dict, dict | None]:
    label = str(cond["label"])
    mode = str(cond["mode"])
    width = int(cond.get("width", 640))
    height = int(cond.get("height", 480))
    fps = float(cond.get("fps", 5.0))
    n = 5
    grid_width = 3
    spacing = 2.0
    altitude = 2.5

    driver_json = EVIDENCE_DIR / f"step3_bench_{label}_driver.json"
    metrics_csv = EVIDENCE_DIR / f"step3_bench_{label}_metrics.csv"
    metrics_summary = EVIDENCE_DIR / f"step3_bench_{label}_metrics.json"
    for p in (driver_json, metrics_csv, metrics_summary):
        p.unlink(missing_ok=True)

    subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)
    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []
    gz_capability: dict | None = None

    try:
        spawn_cmd = (
            f"python3 /px4_config/scripts/drone_spawn.py "
            f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}"
        )
        if mode == "camera":
            spawn_cmd += f" --camera-drone-id 1 --camera-width {width} --camera-height {height} --camera-fps {fps:g}"
        spawn_proc = start_bg("px4_sitl", f"bench_{label}_spawn", spawn_cmd)
        bg_procs.append(("px4_sitl", f"bench_{label}_spawn", spawn_proc))

        boot_deadline = time.monotonic() + 180.0
        while time.monotonic() < boot_deadline:
            if spawn_proc.poll() is not None:
                raise RuntimeError(f"bench_{label}_spawn exited early rc={spawn_proc.returncode}")
            chk = subprocess.run(
                _docker_cmd("px4_sitl", f"cat /tmp/step7_bench_{label}_spawn.log 2>/dev/null || true"),
                capture_output=True,
                text=True,
            )
            if "5 PX4 vehicles started" in chk.stdout:
                print(f"[{label}] {chk.stdout.strip().splitlines()[-1]}", flush=True)
                break
            time.sleep(1.0)
        else:
            raise TimeoutError(f"Timed out waiting for PX4 boot in {label}")

        bg_procs.append((
            "px4_sitl",
            f"bench_{label}_truth",
            start_bg(
                "px4_sitl",
                f"bench_{label}_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))

        if mode == "camera":
            bridge_max_fps = max(15.0, fps)
            bg_procs.append((
                "px4_sitl",
                f"bench_{label}_gzcam",
                start_bg(
                    "px4_sitl",
                    f"bench_{label}_gzcam",
                    "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                    f"exec python3 /px4_config/scripts/gz_camera_bridge.py "
                    f"--host 0.0.0.0 --port 17050 --model-hint x500_mono_cam_0 "
                    f"--max-width {width} --max-height {height} --max-fps {bridge_max_fps:g}",
                ),
            ))

        bg_procs.append((
            "ros2_nodes",
            f"bench_{label}_mavros",
            start_bg(
                "ros2_nodes",
                f"bench_{label}_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/bench_params.yaml --port 17000 --settle 2.0 --timeout 220",
            timeout=240.0,
        )

        grid_prefix = (
            f"{ros_env} && export SWARM_GZ_CAMERA_URL='http://px4_sitl:17050/video' SWARM_GZ_CAMERA_DRONE_ID=1 && "
            if mode == "camera"
            else f"{ros_env} && "
        )
        bg_procs.append((
            "ros2_nodes",
            f"bench_{label}_grid",
            start_bg(
                "ros2_nodes",
                f"bench_{label}_grid",
                f"{grid_prefix}PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"enable_map_ui:=true enable_camera_bridge:={'true' if mode == 'camera' else 'false'} "
                f"map_ui_host:=0.0.0.0 map_ui_port:=8080 follower_params_file:=/tmp/bench_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        docker_rows: list[dict[str, str | float]] = []
        stop_sampler = threading.Event()

        def _sampler_loop() -> None:
            while not stop_sampler.is_set():
                t0 = time.monotonic()
                try:
                    tick = time.time()
                    sampled = sample_docker_stats()
                    for row in sampled:
                        row["timestamp"] = tick
                    docker_rows.extend(sampled)
                except Exception:
                    pass
                stop_sampler.wait(max(0.1, 0.9 - (time.monotonic() - t0)))

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/step3_bench_{label}_metrics.csv "
                f"-p summary_path:=/evidence/step3_bench_{label}_metrics.json",
            )
        )
        sampler_thread = threading.Thread(target=_sampler_loop, daemon=True)
        sampler_thread.start()

        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step3_camera_bench_driver.py "
                f"--mode {mode} --drone-id 1 --map-url http://127.0.0.1:8080 "
                f"--window-s {window_s:.1f} --output /evidence/step3_bench_{label}_driver.json",
                timeout=window_s + 90.0,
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
                collector.kill()
                collector.wait(timeout=10.0)

        if mode == "camera" and probe_gz_services:
            post_h = _fetch_gz_bridge_health()
            gz_capability = _probe_gz_live_rate_capability(str(post_h.get("topic") or ""))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones {n} --timeout 120",
            timeout=140.0,
        )

        drv = json.loads(driver_json.read_text(encoding="utf-8"))
        t0_w = float(drv["window_start_wall_s"])
        t1_w = float(drv["window_end_wall_s"])

        csv_rows = [r for r in _load_csv_rows(metrics_csv) if t0_w <= r.wall_time_s <= t1_w]
        assert len(csv_rows) >= n * 50, f"Too few metric rows in 60s window for {label}: {len(csv_rows)}"
        metric_win = compute_summary(csv_rows)

        sliced_docker = _slice_docker_rows(docker_rows, t0_w, t1_w)
        docker_sum = summarize_docker_rows(sliced_docker)
        res_view = _extract_resource_view(docker_sum)

        mavros_logs = count_mavros_logs(
            log_path=f"/tmp/step7_bench_{label}_mavros.log",
            n_drones=n,
        )
        result = {
            "label": label,
            "mode": mode,
            "width": width if mode == "camera" else None,
            "height": height if mode == "camera" else None,
            "target_sensor_hz": fps if mode == "camera" else None,
            "window_duration_s": drv["window_duration_s"],
            "mean_gz_rtf": round(float(metric_win["mean_gz_rtf"]), 4),
            "wall_rtf": round(float(metric_win["real_time_factor"]), 4),
            "min_separation_m": round(float(metric_win["min_separation_m"]), 4),
            "truth_rms_m": round(float(metric_win["truth_error"]["rms_m"]), 4),
            "stale_samples": int(metric_win["stale_samples"]),
            "cpu_total_mean_pct": round(res_view["total_cpu_mean_pct"], 2),
            "cpu_total_peak_pct": round(res_view["total_cpu_peak_pct"], 2),
            "cpu_px4_mean_pct": round(res_view["px4_cpu_mean_pct"], 2),
            "cpu_ros2_mean_pct": round(res_view["ros2_cpu_mean_pct"], 2),
            "ram_mean_gib": round(res_view["ram_mean_gib"], 3),
            "ram_peak_gib": round(res_view["ram_peak_gib"], 3),
            "mavros_respawns": mavros_logs["mavros_respawns"],
        }
        if mode == "camera":
            sensor_hz = float(drv["gz_sensor_hz"])
            disp_fps = float(drv["displayed_fps"])
            result.update({
                "gz_sensor_hz": sensor_hz,
                "gz_bridge_encoded_fps": drv["gz_bridge_encoded_fps"],
                "ros_topic_fps": drv["ros_topic_fps"],
                "displayed_fps": disp_fps,
                "displayed_vs_sensor_ratio": round(disp_fps / sensor_hz, 3) if sensor_hz > 0 else 0.0,
                "time_to_first_frame_s": drv["time_to_first_frame_s"],
                "stream_timeouts": drv["stream_timeouts"],
                "min_pixel_std": drv["min_pixel_std"],
                "http_resolutions": drv["http_resolutions"],
            })
        return result, gz_capability
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)
        for p in (driver_json, metrics_csv, metrics_summary):
            p.unlink(missing_ok=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--window-s", type=float, default=60.0)
    args = parser.parse_args()

    _assert_no_active_sweeps()
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    out_json = EVIDENCE_DIR / "step3_camera_fps_bench.json"
    out_json.unlink(missing_ok=True)

    # Single clean colcon build up front
    subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)
    run_fg(
        "ros2_nodes",
        "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
        "source /opt/ros/humble/setup.bash && "
        "colcon build --base-paths /ros2_ws/src/swarmnet "
        "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
        timeout=180.0,
    )

    runs: list[dict] = []
    gz_capability: dict | None = None
    for cond in CONDITIONS:
        probe = (cond["label"] == "320x240_5hz")
        row, cap = _run_single_condition(cond, window_s=args.window_s, probe_gz_services=probe)
        if cap is not None:
            gz_capability = cap
        runs.append(row)
        print(f"[step3-bench] COMPLETED {cond['label']}: {json.dumps(row)}", flush=True)
        out_json.write_text(
            json.dumps({"status": "in_progress", "gz_rate_capability": gz_capability, "runs": runs}, indent=2),
            encoding="utf-8",
        )

    b_start = runs[0]
    b_end = runs[-1]
    gz_drift_pct = abs(b_end["mean_gz_rtf"] - b_start["mean_gz_rtf"]) / max(1e-6, b_start["mean_gz_rtf"]) * 100.0
    wall_drift_pct = abs(b_end["wall_rtf"] - b_start["wall_rtf"]) / max(1e-6, b_start["wall_rtf"]) * 100.0
    batch_unreliable = (gz_drift_pct > 3.0) or (wall_drift_pct > 3.0)

    final_doc = {
        "status": "unreliable_baseline_drift" if batch_unreliable else "complete",
        "window_s": args.window_s,
        "n_drones": 5,
        "shadows": False,
        "baseline_check": {
            "start_gz_rtf": b_start["mean_gz_rtf"],
            "end_gz_rtf": b_end["mean_gz_rtf"],
            "gz_rtf_drift_pct": round(gz_drift_pct, 3),
            "start_wall_rtf": b_start["wall_rtf"],
            "end_wall_rtf": b_end["wall_rtf"],
            "wall_rtf_drift_pct": round(wall_drift_pct, 3),
            "threshold_pct": 3.0,
            "batch_unreliable": batch_unreliable,
        },
        "gz_rate_capability": gz_capability,
        "runs": runs,
    }
    out_json.write_text(json.dumps(final_doc, indent=2), encoding="utf-8")
    print("STEP3_CAMERA_FPS_BENCH_FINAL", json.dumps(final_doc, indent=2), flush=True)
    if batch_unreliable:
        raise RuntimeError(
            f"Baseline RTF drifted > 3%: gz={gz_drift_pct:.2f}% wall={wall_drift_pct:.2f}% — batch flagged unreliable"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
