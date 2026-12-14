#!/usr/bin/env python3
"""Host orchestrator for Step 5: N=5 Gazebo gz_x500_mono_cam live verification and cost benchmark."""

from __future__ import annotations

import json
import os
from pathlib import Path
import statistics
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
from step7_scale_run import _docker_cmd, count_mavros_logs, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from swarmnet_metrics.stats import compute_summary  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402

# Step 4 measured N=5 baseline without a Gazebo camera sensor attached (from step4_camera_verify.json)
STEP4_NO_GZ_CAMERA_BASELINE = {
    "source_evidence": "swarmnet_v2/logs/evidence/step4_camera_verify.json",
    "off": {
        "rtf": 1.001,
        "gz_rtf": 0.985,
        "total_cpu_mean_pct": 275.3,
        "px4_cpu_mean_pct": 161.9,
        "ros2_cpu_mean_pct": 113.4,
        "ram_peak_gib": 1.250,
    },
    "on": {
        "rtf": 0.997,
        "gz_rtf": 0.971,
        "total_cpu_mean_pct": 266.4,
        "px4_cpu_mean_pct": 158.6,
        "ros2_cpu_mean_pct": 107.8,
        "ram_peak_gib": 1.268,
    },
}

IN_CONTAINER_SCENE_PROBE = r"""
import io, json, time, urllib.request
import numpy as np
from PIL import Image
from swarmnet_master.camera_bridge_node import extract_jpeg_frames

def _fetch_json(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=5.0) as resp:
        return json.loads(resp.read().decode("utf-8"))

def _pgrep_ffmpeg() -> int:
    import subprocess
    res = subprocess.run(["pgrep", "-fc", "ffmpeg"], capture_output=True, text=True)
    if res.returncode != 0:
        return 0
    return int(res.stdout.strip() or "0")

pre_health = _fetch_json("http://px4_sitl:17050/healthz")

frames_meta = []
during_health = None
buf = b""
req = urllib.request.Request("http://127.0.0.1:18080/api/camera/stream?id=1")
t0 = time.monotonic()
with urllib.request.urlopen(req, timeout=15.0) as resp:
    while len(frames_meta) < 5 and (time.monotonic() - t0) < 12.0:
        chunk = resp.read(4096)
        if not chunk:
            break
        buf += chunk
        extracted, buf = extract_jpeg_frames(buf)
        for jpeg in extracted:
            img = Image.open(io.BytesIO(jpeg)).convert("RGB")
            arr = np.asarray(img, dtype=np.float32)
            frames_meta.append({
                "width": int(img.width),
                "height": int(img.height),
                "bytes": len(jpeg),
                "pixel_min": float(arr.min()),
                "pixel_max": float(arr.max()),
                "pixel_mean": float(arr.mean()),
                "pixel_std": float(arr.std()),
            })
        if len(frames_meta) >= 2 and during_health is None:
            during_health = _fetch_json("http://px4_sitl:17050/healthz")

stop_req = urllib.request.Request("http://127.0.0.1:18080/api/camera/stop", method="POST", data=b"{}")
with urllib.request.urlopen(stop_req, timeout=5.0) as resp:
    stop_resp = json.loads(resp.read().decode("utf-8"))

post_health = None
ffmpeg_after = -1
deadline = time.monotonic() + 8.0
while time.monotonic() < deadline:
    post_health = _fetch_json("http://px4_sitl:17050/healthz")
    ffmpeg_after = _pgrep_ffmpeg()
    if not post_health.get("subscribed") and post_health.get("active_clients", 1) == 0 and ffmpeg_after == 0:
        break
    time.sleep(0.25)

print("SCENE_PROBE_JSON:" + json.dumps({
    "pre_health": pre_health,
    "during_health": during_health,
    "post_health": post_health,
    "stop_resp": stop_resp,
    "ffmpeg_after": ffmpeg_after,
    "frame_count": len(frames_meta),
    "frames": frames_meta,
    "min_pixel_std": min((f["pixel_std"] for f in frames_meta), default=0.0),
    "max_width": max((f["width"] for f in frames_meta), default=0),
    "max_height": max((f["height"] for f in frames_meta), default=0),
}))
"""


def _fetch_gz_bridge_health() -> dict:
    res = run_fg(
        "ros2_nodes",
        "python3 -c \"import urllib.request; print(urllib.request.urlopen('http://px4_sitl:17050/healthz', timeout=5.0).read().decode())\"",
        timeout=15.0,
    )
    return json.loads(res.stdout.strip().splitlines()[-1])


def _run_scene_probe() -> dict:
    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    cmd = f"{ros_env} && python3 - <<'PYEOF'\n{IN_CONTAINER_SCENE_PROBE}\nPYEOF"
    res = subprocess.run(_docker_cmd("ros2_nodes", cmd), capture_output=True, text=True, timeout=30.0)
    if res.returncode != 0:
        raise RuntimeError(f"Scene probe failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")
    for line in res.stdout.splitlines():
        if line.startswith("SCENE_PROBE_JSON:"):
            return json.loads(line.split("SCENE_PROBE_JSON:", 1)[1])
    raise RuntimeError(f"Scene probe did not emit SCENE_PROBE_JSON:\n{res.stdout}\n{res.stderr}")


def _extract_resource_view(summary: dict) -> dict:
    px4 = summary["containers"].get("swarmnet_px4", {})
    ros2 = summary["containers"].get("swarmnet_ros2", {})
    return {
        "ticks": int(summary.get("ticks", 0)),
        "total_cpu_mean_pct": float(summary.get("mean_total_cpu_pct", 0.0)),
        "total_cpu_peak_pct": float(summary.get("peak_total_cpu_pct", 0.0)),
        "px4_cpu_mean_pct": float(px4.get("cpu_mean_pct", 0.0)),
        "px4_cpu_peak_pct": float(px4.get("cpu_peak_pct", 0.0)),
        "ros2_cpu_mean_pct": float(ros2.get("cpu_mean_pct", 0.0)),
        "ros2_cpu_peak_pct": float(ros2.get("cpu_peak_pct", 0.0)),
        "ram_mean_gib": float(summary.get("mean_total_ram_gib", 0.0)),
        "ram_peak_gib": float(summary.get("peak_total_ram_gib", 0.0)),
    }


def _slice_docker_rows(rows: list[dict[str, str | float]], t_start: float, t_end: float) -> list[dict[str, str | float]]:
    # Trim 1.0 s edges inside the 20 s window to avoid transition bleed between OFF and ON
    inner = [r for r in rows if (t_start + 1.0) <= float(r["timestamp"]) <= (t_end - 0.5)]
    if len(inner) >= 6:
        return inner
    return [r for r in rows if t_start <= float(r["timestamp"]) <= t_end]


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    phases_json = EVIDENCE_DIR / "step5_gz_camera_phases.json"
    driver_json = EVIDENCE_DIR / "step5_gz_camera_driver.json"
    metrics_csv = EVIDENCE_DIR / "step5_gz_camera_metrics.csv"
    metrics_json = EVIDENCE_DIR / "step5_gz_camera_metrics.json"
    evidence_json = EVIDENCE_DIR / "step5_gz_camera_verify.json"
    evidence_txt = EVIDENCE_DIR / "step5_gz_camera_verify.txt"
    for p in (phases_json, driver_json, metrics_csv, metrics_json, evidence_json, evidence_txt):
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
        spawn_proc = start_bg(
            "px4_sitl",
            "step5_spawn",
            f"python3 /px4_config/scripts/drone_spawn.py "
            f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} "
            f"--camera-drone-id 1 --camera-width 640 --camera-height 480 --camera-fps 5.0",
        )
        bg_procs.append(("px4_sitl", "step5_spawn", spawn_proc))

        # Wait for all 5 PX4 instances + Gazebo camera world to complete boot before starting MAVROS
        boot_deadline = time.monotonic() + 150.0
        while time.monotonic() < boot_deadline:
            if spawn_proc.poll() is not None:
                raise RuntimeError(f"step5_spawn exited early with rc={spawn_proc.returncode}")
            chk = subprocess.run(
                _docker_cmd("px4_sitl", "cat /tmp/step7_step5_spawn.log 2>/dev/null || true"),
                capture_output=True,
                text=True,
            )
            if "5 PX4 vehicles started" in chk.stdout:
                print(chk.stdout.strip(), flush=True)
                break
            time.sleep(1.0)
        else:
            raise TimeoutError("Timed out waiting for 5 PX4 vehicles to start in step5_spawn")

        bg_procs.append((
            "px4_sitl",
            "step5_truth",
            start_bg(
                "px4_sitl",
                "step5_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "px4_sitl",
            "step5_gzcam",
            start_bg(
                "px4_sitl",
                "step5_gzcam",
                "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                "exec python3 /px4_config/scripts/gz_camera_bridge.py "
                "--host 0.0.0.0 --port 17050 --model-hint x500_mono_cam_0 "
                "--max-width 640 --max-height 480 --max-fps 10.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step5_mavros",
            start_bg(
                "ros2_nodes",
                "step5_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step5_params.yaml --port 17000 --settle 2.0 --timeout 120",
            timeout=140.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "step5_grid",
            start_bg(
                "ros2_nodes",
                "step5_grid",
                f"{ros_env} && export SWARM_PHONE_CAMERA_URL='http://px4_sitl:17050/video' "
                f"SWARM_PHONE_CAMERA_DRONE_ID=1 && "
                f"PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
                f"lead_filter_alpha_pos:=0.70 lead_filter_alpha_vel:=0.65 "
                f"lead_cmd_leash_m:=0.35 lead_follower_brake_start_m:=2.0 lead_follower_brake_stop_m:=1.4 "
                f"enable_camera_bridge:=true map_ui_port:=18080 follower_params_file:=/tmp/step5_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        # Scene sanity check: verify non-blank Gazebo camera frames flow end-to-end and cleanly stop afterward
        scene_probe = _run_scene_probe()
        assert scene_probe["pre_health"]["subscribed"] is False, f"Expected pre-probe gz bridge idle: {scene_probe}"
        assert scene_probe["during_health"] is not None and scene_probe["during_health"]["subscribed"] is True, (
            f"Expected active gz subscription during stream: {scene_probe}"
        )
        assert "x500_mono_cam_0" in str(scene_probe["during_health"].get("topic") or ""), (
            f"Unexpected Gazebo camera topic: {scene_probe['during_health']}"
        )
        assert scene_probe["frame_count"] >= 3, f"Expected >= 3 JPEG frames in scene probe: {scene_probe}"
        assert scene_probe["max_width"] <= 640 and scene_probe["max_height"] <= 480, f"Resolution exceeded 640x480: {scene_probe}"
        assert scene_probe["min_pixel_std"] > 1.0, f"Rendered Gazebo camera frames appear blank: {scene_probe}"
        assert scene_probe["post_health"]["subscribed"] is False and scene_probe["post_health"]["active_clients"] == 0, (
            f"Gazebo bridge failed to unsubscribe after probe stop: {scene_probe}"
        )
        assert scene_probe["ffmpeg_after"] == 0, f"ffmpeg remained running after probe stop: {scene_probe}"

        # Reset counters? No need; check deltas or run clean OFF/ON measurement while metric_collector + docker stats run
        docker_rows: list[dict[str, str | float]] = []
        stop_sampler = threading.Event()
        sampler_errors: list[str] = []

        def _sampler_loop() -> None:
            while not stop_sampler.is_set():
                t_loop = time.monotonic()
                try:
                    docker_rows.extend(sample_docker_stats())
                except Exception as exc:
                    sampler_errors.append(str(exc))
                wait_s = max(0.1, 0.9 - (time.monotonic() - t_loop))
                stop_sampler.wait(wait_s)

        collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && exec /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector "
                f"--ros-args -p n_drones:={n} -p duration_s:=0.0 -p rate_hz:=10.0 "
                f"-p csv_path:=/evidence/step5_gz_camera_metrics.csv "
                f"-p summary_path:=/evidence/step5_gz_camera_metrics.json",
            )
        )
        sampler_thread = threading.Thread(target=_sampler_loop, daemon=True)
        sampler_thread.start()

        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step4_camera_driver.py "
                f"--drone-id 1 --map-url http://127.0.0.1:18080 "
                f"--off-duration-s 20 --on-duration-s 20 "
                f"--phase-file /evidence/step5_gz_camera_phases.json "
                f"--output /evidence/step5_gz_camera_driver.json",
                timeout=90.0,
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

        post_stop_gz_health = _fetch_gz_bridge_health()

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )

        grid_min_sep_log = subprocess.run(
            _docker_cmd("ros2_nodes", "grep -c 'SAFETY_VIOLATION kind=MIN_SEPARATION' /tmp/step7_step5_grid.log || true"),
            capture_output=True,
            text=True,
        )
        grid_min_sep_count = int(grid_min_sep_log.stdout.strip() or "0")
        mavros_info = count_mavros_logs(service="ros2_nodes", log_path="/tmp/step7_step5_mavros.log", n_drones=n)

        driver_report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics_report = json.loads(metrics_json.read_text(encoding="utf-8"))
        rows = _load_csv_rows(metrics_csv)

        off_w = driver_report["off_window"]
        on_w = driver_report["on_window"]
        off_rows = [r for r in rows if float(off_w["start_wall_s"]) <= r.wall_time_s <= float(off_w["end_wall_s"])]
        on_rows = [r for r in rows if float(on_w["start_wall_s"]) <= r.wall_time_s <= float(on_w["end_wall_s"])]
        off_metrics = compute_summary(off_rows)
        on_metrics = compute_summary(on_rows)

        off_docker_rows = _slice_docker_rows(docker_rows, float(off_w["start_wall_s"]), float(off_w["end_wall_s"]))
        on_docker_rows = _slice_docker_rows(docker_rows, float(on_w["start_wall_s"]), float(on_w["end_wall_s"]))
        off_res = _extract_resource_view(summarize_docker_rows(off_docker_rows))
        on_res = _extract_resource_view(summarize_docker_rows(on_docker_rows))

        # Verify assertions cleanly
        assert metrics_report["min_separation_m"] >= 1.2, (
            f"Overall Gazebo min_separation_m={metrics_report['min_separation_m']:.3f}m < 1.2 m"
        )
        assert grid_min_sep_count == 0, f"SafetyMonitor logged {grid_min_sep_count} MIN_SEPARATION violations"
        assert off_w["ffmpeg_max_procs"] == 0, f"Unexpected ffmpeg during stream_off: {off_w}"
        assert off_w["ros_frames_published"] == 0, f"Unexpected ROS frames during stream_off: {off_w}"
        assert on_w["ffmpeg_max_procs"] == 1, f"Expected ffmpeg_max_procs==1 during stream_on: {on_w}"
        assert on_w["http_frames_received"] >= 30, f"Too few Gazebo camera frames streamed: {on_w}"
        assert 1 <= on_w["max_frame_width"] <= 640 and 1 <= on_w["max_frame_height"] <= 480, (
            f"Dimensions out of bounds: {on_w}"
        )
        assert on_w["http_measured_fps"] <= 10.5, f"FPS exceeded 10 Hz cap: {on_w}"
        assert driver_report["post_stop"]["ffmpeg_procs"] == 0, f"ffmpeg did not stop: {driver_report}"
        assert driver_report["post_stop"]["active_streams"] == 0, f"active_streams != 0: {driver_report}"
        assert post_stop_gz_health["subscribed"] is False and post_stop_gz_health["active_clients"] == 0, (
            f"Gazebo camera bridge still subscribed after stop: {post_stop_gz_health}"
        )

        # Compute deltas: (1) Step 5 ON vs OFF streaming cost, (2) Step 5 OFF vs Step 4 baseline (Gazebo camera render cost)
        cost_deltas = {
            "gz_stream_on_minus_off": {
                "rtf_delta": round(on_metrics["real_time_factor"] - off_metrics["real_time_factor"], 4),
                "gz_rtf_delta": round(on_metrics["mean_gz_rtf"] - off_metrics["mean_gz_rtf"], 4),
                "total_cpu_mean_delta_pct": round(on_res["total_cpu_mean_pct"] - off_res["total_cpu_mean_pct"], 2),
                "px4_cpu_mean_delta_pct": round(on_res["px4_cpu_mean_pct"] - off_res["px4_cpu_mean_pct"], 2),
                "ros2_cpu_mean_delta_pct": round(on_res["ros2_cpu_mean_pct"] - off_res["ros2_cpu_mean_pct"], 2),
                "ram_peak_delta_gib": round(on_res["ram_peak_gib"] - off_res["ram_peak_gib"], 4),
            },
            "gz_sensor_idle_minus_step4_no_gz_cam_off": {
                "rtf_delta": round(off_metrics["real_time_factor"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["rtf"], 4),
                "gz_rtf_delta": round(off_metrics["mean_gz_rtf"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["gz_rtf"], 4),
                "total_cpu_mean_delta_pct": round(
                    off_res["total_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["total_cpu_mean_pct"], 2
                ),
                "px4_cpu_mean_delta_pct": round(
                    off_res["px4_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["px4_cpu_mean_pct"], 2
                ),
                "ros2_cpu_mean_delta_pct": round(
                    off_res["ros2_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["ros2_cpu_mean_pct"], 2
                ),
                "ram_peak_delta_gib": round(
                    off_res["ram_peak_gib"] - STEP4_NO_GZ_CAMERA_BASELINE["off"]["ram_peak_gib"], 4
                ),
            },
            "gz_stream_on_minus_step4_no_gz_cam_on": {
                "rtf_delta": round(on_metrics["real_time_factor"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["rtf"], 4),
                "gz_rtf_delta": round(on_metrics["mean_gz_rtf"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["gz_rtf"], 4),
                "total_cpu_mean_delta_pct": round(
                    on_res["total_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["total_cpu_mean_pct"], 2
                ),
                "px4_cpu_mean_delta_pct": round(
                    on_res["px4_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["px4_cpu_mean_pct"], 2
                ),
                "ros2_cpu_mean_delta_pct": round(
                    on_res["ros2_cpu_mean_pct"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["ros2_cpu_mean_pct"], 2
                ),
                "ram_peak_delta_gib": round(
                    on_res["ram_peak_gib"] - STEP4_NO_GZ_CAMERA_BASELINE["on"]["ram_peak_gib"], 4
                ),
            },
        }

        combined = {
            "n_drones": n,
            "camera_drone_id": 1,
            "camera_model": "gz_x500_mono_cam",
            "sensor_config": {
                "width": 640,
                "height": 480,
                "update_rate_hz": 5.0,
                "cast_shadows": False,
                "stock_1280x960_30hz_observed_n5_gz_rtf": 0.0087,
                "note": "Stock 1280x960@30Hz+shadows reduced N=5 Gazebo RTF to ~0.0087 under CPU Ogre2/llvmpipe and broke MAVROS heartbeat; sensor configured at 640x480@5Hz without shadows.",
            },
            "source_url": "http://px4_sitl:17050/video",
            "headless_rendering": "ogre2_default_headless",
            "mavros": mavros_info,
            "safety_monitor_min_sep_violations": grid_min_sep_count,
            "overall_metrics": metrics_report,
            "scene_probe": scene_probe,
            "post_stop_gz_bridge": post_stop_gz_health,
            "driver": driver_report,
            "sampler_errors": sampler_errors,
            "stream_off": {"metrics": off_metrics, "resources": off_res},
            "stream_on": {"metrics": on_metrics, "resources": on_res},
            "step4_baseline": STEP4_NO_GZ_CAMERA_BASELINE,
            "cost_deltas": cost_deltas,
        }
        evidence_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")

        d_st = cost_deltas["gz_stream_on_minus_off"]
        d_sens = cost_deltas["gz_sensor_idle_minus_step4_no_gz_cam_off"]
        d_tot = cost_deltas["gz_stream_on_minus_step4_no_gz_cam_on"]
        summary_lines = [
            "SwarmNet v2 Step 5 Live N=5 Gazebo Camera (gz_x500_mono_cam) Verification",
            f"camera_drone=1 model=gz_x500_mono_cam sensor=640x480@5Hz_noshadow topic={scene_probe['during_health']['topic']}",
            f"scene_probe: frames={scene_probe['frame_count']} max_dim={scene_probe['max_width']}x{scene_probe['max_height']} "
            f"min_pixel_std={scene_probe['min_pixel_std']:.2f} "
            f"(non-blank rendered Ogre2 headless frames confirmed)",
            f"mavros: starts={mavros_info['mavros_starts']} deaths={mavros_info['mavros_deaths']} "
            f"respawns={mavros_info['mavros_respawns']}",
            f"overall_gz_min_sep={metrics_report['min_separation_m']:.3f}m "
            f"safety_min_sep_violations={grid_min_sep_count}",
            f"gz_cam_off (20s): ffmpeg_max={off_w['ffmpeg_max_procs']} ros_frames={off_w['ros_frames_published']} "
            f"rtf={off_metrics['real_time_factor']:.3f} gz_rtf={off_metrics['mean_gz_rtf']:.3f} "
            f"total_cpu_mean={off_res['total_cpu_mean_pct']:.1f}% "
            f"(px4={off_res['px4_cpu_mean_pct']:.1f}%, ros2={off_res['ros2_cpu_mean_pct']:.1f}%) "
            f"ram_peak={off_res['ram_peak_gib']:.3f} GiB",
            f"gz_cam_on  (20s): ffmpeg_max={on_w['ffmpeg_max_procs']} active_streams={on_w['active_streams_max']} "
            f"http_frames={on_w['http_frames_received']} fps={on_w['http_measured_fps']:.2f} "
            f"max_dim={on_w['max_frame_width']}x{on_w['max_frame_height']} "
            f"rtf={on_metrics['real_time_factor']:.3f} gz_rtf={on_metrics['mean_gz_rtf']:.3f} "
            f"total_cpu_mean={on_res['total_cpu_mean_pct']:.1f}% "
            f"(px4={on_res['px4_cpu_mean_pct']:.1f}%, ros2={on_res['ros2_cpu_mean_pct']:.1f}%) "
            f"ram_peak={on_res['ram_peak_gib']:.3f} GiB",
            f"post_stop: ffmpeg_procs={driver_report['post_stop']['ffmpeg_procs']} "
            f"active_streams={driver_report['post_stop']['active_streams']} "
            f"gz_bridge_subscribed={post_stop_gz_health['subscribed']}",
            f"delta (gz_cam_on - gz_cam_off): rtf={d_st['rtf_delta']:+.3f} gz_rtf={d_st['gz_rtf_delta']:+.3f} "
            f"cpu={d_st['total_cpu_mean_delta_pct']:+.1f}% (px4={d_st['px4_cpu_mean_delta_pct']:+.1f}%, "
            f"ros2={d_st['ros2_cpu_mean_delta_pct']:+.1f}%) ram={d_st['ram_peak_delta_gib']:+.3f} GiB",
            f"delta (gz_cam_off - step4_no_cam_off): rtf={d_sens['rtf_delta']:+.3f} gz_rtf={d_sens['gz_rtf_delta']:+.3f} "
            f"cpu={d_sens['total_cpu_mean_delta_pct']:+.1f}% (px4={d_sens['px4_cpu_mean_delta_pct']:+.1f}%, "
            f"ros2={d_sens['ros2_cpu_mean_delta_pct']:+.1f}%) ram={d_sens['ram_peak_delta_gib']:+.3f} GiB",
            f"delta (gz_cam_on - step4_no_cam_on): rtf={d_tot['rtf_delta']:+.3f} gz_rtf={d_tot['gz_rtf_delta']:+.3f} "
            f"cpu={d_tot['total_cpu_mean_delta_pct']:+.1f}% (px4={d_tot['px4_cpu_mean_delta_pct']:+.1f}%, "
            f"ros2={d_tot['ros2_cpu_mean_delta_pct']:+.1f}%) ram={d_tot['ram_peak_delta_gib']:+.3f} GiB",
        ]
        summary_txt = "\n".join(summary_lines)
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 5 GAZEBO CAMERA VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
