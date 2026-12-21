#!/usr/bin/env python3
"""In-container ROS2/HTTP driver measuring a clean 60s baseline or Gazebo camera streaming window."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from swarmnet_master.camera_bridge_node import (
    CAMERA_STREAMS_TOPIC,
    camera_compressed_topic,
    capture_mjpeg_stream,
    parse_camera_streams_payload,
)


def _http_json(url: str, payload: dict | None = None, timeout_s: float = 5.0) -> tuple[int, dict]:
    data = None if payload is None else json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        method="POST" if data is not None else "GET",
        headers={"Content-Type": "application/json"} if data is not None else {},
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def _ffmpeg_proc_count() -> int:
    res = subprocess.run(["pgrep", "-xc", "ffmpeg"], capture_output=True, text=True)
    if res.returncode != 0:
        return 0
    return int(res.stdout.strip() or "0")


class CameraBenchDriver(Node):
    """Track ROS2 camera frames, demand state, and mission status during 60s bench windows."""

    def __init__(self, drone_id: int) -> None:
        super().__init__("step3_camera_bench_driver")
        self.drone_id = drone_id
        self.ros_frame_count = 0
        self.latest_demand: list[tuple[int, str]] = []
        self.mission_status: dict | None = None

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(String, CAMERA_STREAMS_TOPIC, self._on_demand, latched)
        self.create_subscription(
            CompressedImage,
            camera_compressed_topic(drone_id, "gz"),
            self._on_img,
            1,
        )

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_demand(self, msg: String) -> None:
        self.latest_demand = parse_camera_streams_payload(msg.data)

    def _on_img(self, _msg: CompressedImage) -> None:
        self.ros_frame_count += 1

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("baseline", "camera"), required=True)
    parser.add_argument("--drone-id", type=int, default=1)
    parser.add_argument("--map-url", default="http://127.0.0.1:8080")
    parser.add_argument("--gz-health-url", default="http://px4_sitl:17050/healthz")
    parser.add_argument("--window-s", type=float, default=60.0)
    parser.add_argument("--first-frame-timeout-s", type=float, default=25.0)
    parser.add_argument("--per-read-timeout-s", type=float, default=4.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = CameraBenchDriver(args.drone_id)
    try:
        node.spin_for(3.0)
        if args.mode == "baseline":
            win_start_wall = time.time()
            node.spin_for(args.window_s)
            win_end_wall = time.time()
            report = {
                "mode": "baseline",
                "window_start_wall_s": win_start_wall,
                "window_end_wall_s": win_end_wall,
                "window_duration_s": round(win_end_wall - win_start_wall, 3),
            }
            Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
            return 0

        # Confirm camera pipeline is genuinely idle before opening HTTP viewer
        c_st, st0 = _http_json(f"{args.map_url}/api/state", None)
        assert c_st == 200 and st0["camera"]["active_streams"] == 0, f"Unexpected pre-stream state: {st0}"
        assert _ffmpeg_proc_count() == 0, "ffmpeg running before camera viewer opened"

        poll_samples: list[dict] = []
        _, gz0 = _http_json(args.gz_health_url, None)
        assert gz0.get("subscribed") is False and gz0.get("active_clients") == 0, f"gz bridge not idle: {gz0}"

        def _poll() -> None:
            mono = time.monotonic()
            wall = time.time()
            try:
                _, gzh = _http_json(args.gz_health_url, None, timeout_s=2.0)
                poll_samples.append({
                    "mono": mono,
                    "wall": wall,
                    "gz_frames_received": int(gzh.get("frames_received") or 0),
                    "gz_frames_encoded": int(gzh.get("frames_encoded") or 0),
                    "ros_frames": int(node.ros_frame_count),
                    "last_src_shape": gzh.get("last_src_shape"),
                    "last_out_shape": gzh.get("last_out_shape"),
                })
            except Exception:
                pass

        # Capture long enough to cover TTFF + 2s settle + full window_s active streaming
        capture_dur_s = args.window_s + args.first_frame_timeout_s + 4.0
        stream_url = f"{args.map_url}/api/camera/stream?id={args.drone_id}&src=gz"
        cap = capture_mjpeg_stream(
            stream_url,
            duration_s=capture_dur_s,
            first_frame_timeout_s=args.first_frame_timeout_s,
            per_read_timeout_s=args.per_read_timeout_s,
            tick_fn=lambda: rclpy.spin_once(node, timeout_sec=0.05),
            poll_fn=_poll,
            poll_interval_s=0.5,
        )
        now_mono = time.monotonic()
        now_wall = time.time()
        _http_json(f"{args.map_url}/api/camera/stop", {})
        node.spin_for(1.5)

        first_mono = cap["first_frame_mono_s"]
        if first_mono is None:
            raise RuntimeError("No decoded camera frames arrived")

        win_start_mono = float(first_mono) + 2.0
        win_end_mono = win_start_mono + float(args.window_s)
        # If capture fell short of win_end_mono, fail honestly rather than quoting a partial window
        if not cap["http_frame_times"] or float(cap["http_frame_times"][-1]) < (win_end_mono - 2.5):
            actual_span = (
                float(cap["http_frame_times"][-1]) - float(first_mono)
                if cap["http_frame_times"]
                else 0.0
            )
            raise RuntimeError(
                f"Active stream window incomplete: {actual_span:.2f}s < {args.window_s:.1f}s"
            )

        wall_offset = now_wall - now_mono
        win_start_wall = win_start_mono + wall_offset
        win_end_wall = win_end_mono + wall_offset

        win_http_times = [t for t in cap["http_frame_times"] if win_start_mono <= t <= win_end_mono]
        if len(win_http_times) >= 2:
            displayed_fps = (len(win_http_times) - 1) / max(1e-3, win_http_times[-1] - win_http_times[0])
        else:
            displayed_fps = len(win_http_times) / max(1e-3, float(args.window_s))

        # Interpolate/pick nearest poll samples bounding [win_start_mono, win_end_mono]
        if len(poll_samples) >= 2:
            s0 = min(poll_samples, key=lambda r: abs(r["mono"] - win_start_mono))
            s1 = min(poll_samples, key=lambda r: abs(r["mono"] - win_end_mono))
            dt_poll = max(1e-3, s1["mono"] - s0["mono"])
            sensor_hz = (s1["gz_frames_received"] - s0["gz_frames_received"]) / dt_poll
            gz_bridge_fps = (s1["gz_frames_encoded"] - s0["gz_frames_encoded"]) / dt_poll
            ros_topic_fps = (s1["ros_frames"] - s0["ros_frames"]) / dt_poll
            src_shape = s1.get("last_src_shape")
            out_shape = s1.get("last_out_shape")
        else:
            sensor_hz = 0.0
            gz_bridge_fps = 0.0
            ros_topic_fps = 0.0
            src_shape = None
            out_shape = None

        dims = cap["received_dims"]
        stds = cap["frame_stds"]
        report = {
            "mode": "camera",
            "window_start_wall_s": win_start_wall,
            "window_end_wall_s": win_end_wall,
            "window_duration_s": round(win_end_wall - win_start_wall, 3),
            "time_to_first_frame_s": round(float(cap["time_to_first_frame_s"]), 3),
            "stream_timeouts": int(cap["stream_timeouts"]),
            "stream_reconnects": int(cap["stream_reconnects"]),
            "http_frames_in_window": len(win_http_times),
            "displayed_fps": round(displayed_fps, 3),
            "gz_sensor_hz": round(sensor_hz, 3),
            "gz_bridge_encoded_fps": round(gz_bridge_fps, 3),
            "ros_topic_fps": round(ros_topic_fps, 3),
            "gz_src_shape": src_shape,
            "gz_out_shape": out_shape,
            "http_resolutions": sorted({f"{w}x{h}" for w, h in dims}),
            "min_pixel_std": round(min(stds), 3) if stds else 0.0,
            "mean_pixel_std": round(sum(stds) / len(stds), 3) if stds else 0.0,
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP3_CAMERA_BENCH_DRIVER", json.dumps(report), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
