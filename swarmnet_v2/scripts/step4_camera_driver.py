#!/usr/bin/env python3
"""In-container ROS2/HTTP verification driver for Step 4 on-demand camera streaming."""

from __future__ import annotations

import argparse
import io
import json
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, String

from swarmnet_master.camera_bridge_node import extract_jpeg_frames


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


class Step4CameraDriver(Node):
    """Verify idle=0 ffmpeg/frames, on-demand MJPEG <=640x480 @ <=10fps, and stop=0 cleanup."""

    def __init__(self, drone_id: int) -> None:
        super().__init__("step4_camera_driver")
        self.drone_id = drone_id
        self.mission_status: dict | None = None
        self.ros_frame_count = 0
        self.latest_demand = 0

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/swarm/mission_status", self._on_status, latched)
        self.create_subscription(Int32, "/swarm/camera_demand", self._on_demand, latched)
        self.create_subscription(
            CompressedImage,
            f"/drone_{drone_id}/camera/image_raw/compressed",
            self._on_img,
            1,
        )

    def _on_status(self, msg: String) -> None:
        self.mission_status = json.loads(msg.data)

    def _on_demand(self, msg: Int32) -> None:
        self.latest_demand = int(msg.data)

    def _on_img(self, _msg: CompressedImage) -> None:
        self.ros_frame_count += 1

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-id", type=int, default=1)
    parser.add_argument("--map-url", default="http://127.0.0.1:18080")
    parser.add_argument("--off-duration-s", type=float, default=20.0)
    parser.add_argument("--on-duration-s", type=float, default=20.0)
    parser.add_argument("--min-pixel-std", type=float, default=0.0)
    parser.add_argument("--phase-file", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Step4CameraDriver(args.drone_id)
    phase_path = Path(args.phase_file)

    try:
        # Select Lead Drone 1 and confirm map UI online
        c_l, r_l = _http_json(f"{args.map_url}/api/lead", {"id": args.drone_id})
        assert c_l == 200 and r_l.get("ok"), f"Failed lead selection: {r_l}"
        node.spin_for(3.0)

        # Phase 1: Stream OFF
        c_st, st_off = _http_json(f"{args.map_url}/api/state", None)
        assert c_st == 200 and st_off["camera"]["active_streams"] == 0
        off_frames_before = node.ros_frame_count
        off_start_wall = time.time()
        phase_path.write_text(json.dumps({"phase": "OFF", "start_wall_s": off_start_wall}), encoding="utf-8")

        ffmpeg_samples_off: list[int] = []
        t_off_end = time.monotonic() + args.off_duration_s
        while time.monotonic() < t_off_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            ffmpeg_samples_off.append(_ffmpeg_proc_count())
            time.sleep(0.2)
        off_end_wall = time.time()
        off_frames_published = node.ros_frame_count - off_frames_before
        assert max(ffmpeg_samples_off) == 0, f"ffmpeg ran while stream OFF: {ffmpeg_samples_off}"
        assert off_frames_published == 0, f"Camera frames published while OFF: {off_frames_published}"
        print(f"[step4] OFF verified ({args.off_duration_s:.1f}s): ffmpeg_max=0 ros_frames=0", flush=True)

        # Phase 2: Stream ON (single HTTP viewer consuming /api/camera/stream?id=1 for on_duration_s)
        on_start_wall = time.time()
        phase_path.write_text(
            json.dumps({
                "phase": "ON",
                "off_start_wall_s": off_start_wall,
                "off_end_wall_s": off_end_wall,
                "on_start_wall_s": on_start_wall,
            }),
            encoding="utf-8",
        )

        ros_frames_before = node.ros_frame_count
        stream_req = urllib.request.Request(f"{args.map_url}/api/camera/stream?id={args.drone_id}", method="GET")
        frame_lock = threading.Lock()
        http_buf = bytearray()
        received_dims: list[tuple[int, int]] = []
        frame_stds: list[float] = []
        frame_means: list[float] = []
        frame_mins: list[float] = []
        frame_maxs: list[float] = []
        http_frame_times: list[float] = []
        ffmpeg_samples_on: list[int] = []
        active_streams_seen: list[int] = []
        reader_error: list[BaseException] = []
        stop_reader = threading.Event()

        stream_resp = urllib.request.urlopen(stream_req, timeout=8.0)
        assert stream_resp.status == 200
        ctype = stream_resp.headers.get("Content-Type", "")
        assert "multipart/x-mixed-replace" in ctype, f"Unexpected stream Content-Type: {ctype}"

        def _read_stream() -> None:
            try:
                while not stop_reader.is_set():
                    chunk = stream_resp.read1(32768)
                    if not chunk:
                        break
                    http_buf.extend(chunk)
                    for jpg in extract_jpeg_frames(http_buf):
                        img = Image.open(io.BytesIO(jpg)).convert("RGB")
                        arr = np.asarray(img, dtype=np.float32)
                        with frame_lock:
                            received_dims.append((int(img.width), int(img.height)))
                            frame_stds.append(float(arr.std()))
                            frame_means.append(float(arr.mean()))
                            frame_mins.append(float(arr.min()))
                            frame_maxs.append(float(arr.max()))
                            http_frame_times.append(time.monotonic())
            except Exception as exc:
                if not stop_reader.is_set():
                    reader_error.append(exc)

        reader_thread = threading.Thread(target=_read_stream, daemon=True)
        reader_thread.start()
        try:
            t_on_end = time.monotonic() + args.on_duration_s
            last_probe = 0.0
            while time.monotonic() < t_on_end:
                if reader_error:
                    raise reader_error[0]
                rclpy.spin_once(node, timeout_sec=0.05)
                now_m = time.monotonic()
                if now_m - last_probe >= 1.0:
                    last_probe = now_m
                    ffmpeg_samples_on.append(_ffmpeg_proc_count())
                    try:
                        _, st_on = _http_json(f"{args.map_url}/api/state", None, timeout_s=2.0)
                        active_streams_seen.append(int(st_on["camera"]["active_streams"]))
                    except Exception:
                        pass
        finally:
            stop_reader.set()
            try:
                stream_resp.close()
            except Exception:
                pass
            reader_thread.join(timeout=2.0)

        if reader_error:
            raise reader_error[0]

        on_end_wall = time.time()
        ros_frames_on = node.ros_frame_count - ros_frames_before
        measured_http_fps = (
            (len(http_frame_times) - 1) / max(1e-3, http_frame_times[-1] - http_frame_times[0])
            if len(http_frame_times) >= 2
            else 0.0
        )

        assert len(http_frame_times) >= 20, f"Too few MJPEG HTTP frames received during {args.on_duration_s}s: {len(http_frame_times)}"
        assert ros_frames_on >= 20, f"Too few ROS2 CompressedImage frames published: {ros_frames_on}"
        assert max(ffmpeg_samples_on) <= 1 and any(x == 1 for x in ffmpeg_samples_on), (
            f"Expected exactly 1 ffmpeg process while streaming ON: {ffmpeg_samples_on}"
        )
        assert max(active_streams_seen) == 1, f"Expected single active stream == 1: {active_streams_seen}"
        assert measured_http_fps <= 10.5, f"HTTP stream FPS exceeded 10 fps ceiling: {measured_http_fps:.2f}"
        max_w = max(w for w, _ in received_dims)
        max_h = max(h for _, h in received_dims)
        assert max_w <= 640 and max_h <= 480, f"Stream resolution exceeded 640x480: {max_w}x{max_h}"
        min_pixel_std = min(frame_stds)
        mean_pixel_std = sum(frame_stds) / len(frame_stds)
        max_pixel_std = max(frame_stds)
        mean_pixel_luma = sum(frame_means) / len(frame_means)
        pixel_min = min(frame_mins)
        pixel_max = max(frame_maxs)
        if args.min_pixel_std > 0.0:
            assert min_pixel_std >= args.min_pixel_std, (
                f"Decoded frames appear blank: min_pixel_std={min_pixel_std:.3f} < {args.min_pixel_std}"
            )

        # Phase 3: Stop stream and verify immediate shutdown back to 0 ffmpeg / 0 active viewers
        _http_json(f"{args.map_url}/api/camera/stop", {})
        node.spin_for(2.0)
        ffmpeg_after_stop = _ffmpeg_proc_count()
        _, st_after = _http_json(f"{args.map_url}/api/state", None)
        assert ffmpeg_after_stop == 0, f"ffmpeg remained running after stream closed: {ffmpeg_after_stop}"
        assert st_after["camera"]["active_streams"] == 0

        report = {
            "drone_id": args.drone_id,
            "off_window": {
                "start_wall_s": off_start_wall,
                "end_wall_s": off_end_wall,
                "duration_s": off_end_wall - off_start_wall,
                "ffmpeg_max_procs": max(ffmpeg_samples_off),
                "ros_frames_published": off_frames_published,
            },
            "on_window": {
                "start_wall_s": on_start_wall,
                "end_wall_s": on_end_wall,
                "duration_s": on_end_wall - on_start_wall,
                "ffmpeg_max_procs": max(ffmpeg_samples_on),
                "active_streams_max": max(active_streams_seen),
                "ros_frames_published": ros_frames_on,
                "http_frames_received": len(http_frame_times),
                "http_measured_fps": measured_http_fps,
                "max_frame_width": max_w,
                "max_frame_height": max_h,
                "min_pixel_std": min_pixel_std,
                "mean_pixel_std": mean_pixel_std,
                "max_pixel_std": max_pixel_std,
                "mean_pixel_luma": mean_pixel_luma,
                "pixel_min": pixel_min,
                "pixel_max": pixel_max,
            },
            "post_stop": {
                "ffmpeg_procs": ffmpeg_after_stop,
                "active_streams": st_after["camera"]["active_streams"],
                "demand_topic": node.latest_demand,
            },
        }
        phase_path.write_text(json.dumps({"phase": "DONE", **report}), encoding="utf-8")
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(
            f"[step4] ON verified ({args.on_duration_s:.1f}s): http_frames={len(http_frame_times)} "
            f"fps={measured_http_fps:.2f} max_dim={max_w}x{max_h} min_pixel_std={min_pixel_std:.2f} "
            f"ffmpeg_after_stop={ffmpeg_after_stop}",
            flush=True,
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
