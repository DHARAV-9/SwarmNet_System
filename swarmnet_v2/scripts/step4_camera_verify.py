#!/usr/bin/env python3
"""Host orchestrator for Step 4: verify on-demand camera stream and measure OFF vs ON RTF and CPU."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

from PIL import Image, ImageDraw

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
METRICS_ROOT = V2_ROOT / "swarmnet_ros2" / "swarmnet_metrics"
sys.path.insert(0, str(SCRIPTS_DIR))
sys.path.insert(0, str(METRICS_ROOT))

from part1_step1_verify import _load_csv_rows  # noqa: E402
from profile_resources import sample as sample_docker_resources, summarize_rows  # noqa: E402
from step7_scale_run import _docker_cmd, count_mavros_logs, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from swarmnet_metrics.stats import compute_summary  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


class _DualStackHTTPServer(ThreadingHTTPServer):
    address_family = socket.AF_INET6
    allow_reuse_address = True
    daemon_threads = True

    def server_bind(self) -> None:
        self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        super().server_bind()


class _TestPhoneMJPEGHandler(BaseHTTPRequestHandler):
    """High-res (1280x720 @ 20 fps) MJPEG fixture simulating an uncompressed phone camera HTTP stream."""

    def log_message(self, format: str, *args: object) -> None:
        return

    def do_GET(self) -> None:
        if self.path.split("?", 1)[0] != "/video":
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        idx = 0
        try:
            while True:
                t0 = time.monotonic()
                img = Image.new("RGB", (1280, 720), color=(15, 25 + (idx * 7) % 120, 60))
                draw = ImageDraw.Draw(img)
                draw.rectangle([(60 + (idx * 18) % 900, 120), (260 + (idx * 18) % 900, 320)], fill=(34, 211, 238))
                draw.text((40, 40), f"SWARMNET_TEST_CAM 1280x720 frame={idx}", fill=(255, 255, 255))
                buf = io.BytesIO()
                img.save(buf, format="JPEG", quality=75)
                jpg = buf.getvalue()
                part = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                    + jpg
                    + b"\r\n"
                )
                self.wfile.write(part)
                self.wfile.flush()
                idx += 1
                rem = 0.05 - (time.monotonic() - t0)  # 20 fps source to verify 10 fps throttle & 640x480 downscale
                if rem > 0.0:
                    time.sleep(rem)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    driver_json = EVIDENCE_DIR / "step4_camera_driver.json"
    phase_json = EVIDENCE_DIR / ".step4_camera_phase.json"
    metrics_csv = EVIDENCE_DIR / "step4_camera_metrics.csv"
    metrics_json = EVIDENCE_DIR / "step4_camera_metrics.json"
    evidence_json = EVIDENCE_DIR / "step4_camera_verify.json"
    evidence_txt = EVIDENCE_DIR / "step4_camera_verify.txt"
    for p in (driver_json, phase_json, metrics_csv, metrics_json, evidence_json, evidence_txt):
        p.unlink(missing_ok=True)

    env_url = os.environ.get("SWARM_PHONE_CAMERA_URL", "").strip()
    fixture_srv: _DualStackHTTPServer | None = None
    if env_url:
        cam_url = env_url
        source_mode = "env_phone_camera_url"
    else:
        fixture_srv = _DualStackHTTPServer(("::", 19090), _TestPhoneMJPEGHandler)
        threading.Thread(target=fixture_srv.serve_forever, name="test-mjpeg-phone", daemon=True).start()
        cam_url = "http://host.docker.internal:19090/video"
        source_mode = "local_http_mjpeg_fixture_1280x720_20fps"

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
            "step4c_spawn",
            start_bg(
                "px4_sitl",
                "step4c_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step4c_truth",
            start_bg(
                "px4_sitl",
                "step4c_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step4c_mavros",
            start_bg(
                "ros2_nodes",
                "step4c_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step4c_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        # Export SWARM_PHONE_CAMERA_URL ONLY into this launch process env cleanly
        bg_procs.append((
            "ros2_nodes",
            "step4c_grid",
            start_bg(
                "ros2_nodes",
                "step4c_grid",
                f"{ros_env} && SWARM_PHONE_CAMERA_URL='{cam_url}' SWARM_PHONE_CAMERA_DRONE_ID=1 "
                f"PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
                f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
                f"enable_camera_bridge:=true map_ui_port:=18080 follower_params_file:=/tmp/step4c_params.yaml",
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
                f"-p csv_path:=/evidence/step4_camera_metrics.csv "
                f"-p summary_path:=/evidence/step4_camera_metrics.json",
            )
        )
        driver = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/step4_camera_driver.py "
                f"--drone-id 1 --map-url http://127.0.0.1:18080 "
                f"--off-duration-s 20.0 --on-duration-s 20.0 "
                f"--phase-file /evidence/.step4_camera_phase.json "
                f"--output /evidence/step4_camera_driver.json",
            )
        )

        # Sample Docker RAM & CPU while driver runs OFF then ON phases
        res_rows: list[dict[str, str | float]] = []
        try:
            deadline = time.monotonic() + 100.0
            while time.monotonic() < deadline:
                if driver.poll() is not None:
                    break
                t0 = time.monotonic()
                ts = time.time()
                try:
                    for item in sample_docker_resources():
                        res_rows.append({"timestamp": ts, **item})
                except Exception:
                    pass
                rem = 1.0 - (time.monotonic() - t0)
                if rem > 0.0:
                    time.sleep(rem)
            else:
                driver.terminate()
                driver.wait(timeout=10.0)
                raise TimeoutError("Timed out waiting for step4_camera_driver.py")
            if driver.returncode != 0:
                raise RuntimeError(f"step4_camera_driver.py exited with {driver.returncode}")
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

        mavros_info = count_mavros_logs(service="ros2_nodes", log_path="/tmp/step7_step4c_mavros.log", n_drones=n)
        driver_report = json.loads(driver_json.read_text(encoding="utf-8"))
        metrics_report = json.loads(metrics_json.read_text(encoding="utf-8"))

        off_w = driver_report["off_window"]
        on_w = driver_report["on_window"]
        all_rows = _load_csv_rows(metrics_csv)
        off_metrics = compute_summary([r for r in all_rows if off_w["start_wall_s"] <= r.wall_time_s <= off_w["end_wall_s"]])
        on_metrics = compute_summary([r for r in all_rows if on_w["start_wall_s"] <= r.wall_time_s <= on_w["end_wall_s"]])

        off_res = summarize_rows([r for r in res_rows if off_w["start_wall_s"] <= float(r["timestamp"]) <= off_w["end_wall_s"]])
        on_res = summarize_rows([r for r in res_rows if on_w["start_wall_s"] <= float(r["timestamp"]) <= on_w["end_wall_s"]])

        combined = {
            "n_drones": n,
            "source_mode": source_mode,
            "mavros": mavros_info,
            "driver": driver_report,
            "stream_off": {
                "metrics": {
                    "rtf": off_metrics["real_time_factor"],
                    "gz_rtf": off_metrics["mean_gz_rtf"],
                    "truth_rms_m": off_metrics["truth_error"]["rms_m"],
                    "min_separation_m": off_metrics["min_separation_m"],
                },
                "resources": off_res,
            },
            "stream_on": {
                "metrics": {
                    "rtf": on_metrics["real_time_factor"],
                    "gz_rtf": on_metrics["mean_gz_rtf"],
                    "truth_rms_m": on_metrics["truth_error"]["rms_m"],
                    "min_separation_m": on_metrics["min_separation_m"],
                },
                "resources": on_res,
            },
            "overall_metrics": metrics_report,
        }
        evidence_json.write_text(json.dumps(combined, indent=2), encoding="utf-8")

        off_ros_cpu = off_res["containers"].get("swarmnet_ros2", {}).get("cpu_mean_pct", 0.0)
        on_ros_cpu = on_res["containers"].get("swarmnet_ros2", {}).get("cpu_mean_pct", 0.0)
        off_px4_cpu = off_res["containers"].get("swarmnet_px4", {}).get("cpu_mean_pct", 0.0)
        on_px4_cpu = on_res["containers"].get("swarmnet_px4", {}).get("cpu_mean_pct", 0.0)
        summary_txt = "\n".join([
            "SwarmNet v2 Step 4 On-Demand Camera Pipeline Verification",
            f"source_mode={source_mode} n_drones={n}",
            f"mavros: starts={mavros_info['mavros_starts']} deaths={mavros_info['mavros_deaths']} respawns={mavros_info['mavros_respawns']}",
            f"stream_off: ffmpeg_max={off_w['ffmpeg_max_procs']} ros_frames={off_w['ros_frames_published']} "
            f"rtf={off_metrics['real_time_factor']:.3f} gz_rtf={off_metrics['mean_gz_rtf']:.3f} "
            f"total_cpu_mean={off_res['mean_total_cpu_pct']:.1f}% (ros2={off_ros_cpu:.1f}% px4={off_px4_cpu:.1f}%) "
            f"ram_peak={off_res['peak_total_ram_gib']:.3f}GiB",
            f"stream_on: ffmpeg_max={on_w['ffmpeg_max_procs']} active_streams={on_w['active_streams_max']} "
            f"http_frames={on_w['http_frames_received']} fps={on_w['http_measured_fps']:.2f} "
            f"max_dim={on_w['max_frame_width']}x{on_w['max_frame_height']} "
            f"rtf={on_metrics['real_time_factor']:.3f} gz_rtf={on_metrics['mean_gz_rtf']:.3f} "
            f"total_cpu_mean={on_res['mean_total_cpu_pct']:.1f}% (ros2={on_ros_cpu:.1f}% px4={on_px4_cpu:.1f}%) "
            f"ram_peak={on_res['peak_total_ram_gib']:.3f}GiB",
            f"delta_on_minus_off: cpu={on_res['mean_total_cpu_pct'] - off_res['mean_total_cpu_pct']:+.1f}% "
            f"ros2_cpu={on_ros_cpu - off_ros_cpu:+.1f}% rtf={on_metrics['real_time_factor'] - off_metrics['real_time_factor']:+.3f}",
            f"post_stop: ffmpeg_procs={driver_report['post_stop']['ffmpeg_procs']} "
            f"active_streams={driver_report['post_stop']['active_streams']}",
        ])
        evidence_txt.write_text(summary_txt + "\n", encoding="utf-8")
        print("\n" + summary_txt, flush=True)
        print("STEP 4 ON-DEMAND CAMERA VERIFICATION PASSED.", flush=True)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        raise
    finally:
        phase_json.unlink(missing_ok=True)
        stop_bg(bg_procs)
        if fixture_srv is not None:
            fixture_srv.shutdown()
            fixture_srv.server_close()
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
