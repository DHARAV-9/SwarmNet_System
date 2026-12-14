#!/usr/bin/env python3
"""In-container ROS2/HTTP driver measuring 0, 1, and 2 active camera streams (gz + phone)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from swarmnet_master.camera_bridge_node import (
    CAMERA_SOURCES_TOPIC,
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


class DualCameraDriver(Node):
    """Track ROS compressed frames on both /drone_k/camera/gz and /drone_k/camera/phone."""

    def __init__(self, gz_drone_id: int, phone_drone_id: int) -> None:
        super().__init__("step1_dual_camera_driver")
        self.gz_frames = 0
        self.phone_frames = 0
        self.latest_demand: list[tuple[int, str]] = []
        self.configured_sources: list[dict] = []

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, CAMERA_STREAMS_TOPIC, self._on_demand, latched)
        self.create_subscription(String, CAMERA_SOURCES_TOPIC, self._on_sources, latched)
        self.create_subscription(
            CompressedImage,
            camera_compressed_topic(gz_drone_id, "gz"),
            self._on_gz_img,
            1,
        )
        self.create_subscription(
            CompressedImage,
            camera_compressed_topic(phone_drone_id, "phone"),
            self._on_phone_img,
            1,
        )

    def _on_demand(self, msg: String) -> None:
        self.latest_demand = parse_camera_streams_payload(msg.data)

    def _on_sources(self, msg: String) -> None:
        try:
            self.configured_sources = list(json.loads(msg.data).get("sources") or [])
        except Exception:
            pass

    def _on_gz_img(self, _msg: CompressedImage) -> None:
        self.gz_frames += 1

    def _on_phone_img(self, _msg: CompressedImage) -> None:
        self.phone_frames += 1

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def _summarize_capture(cap: dict, ros_frames: int) -> dict:
    times = cap["http_frame_times"]
    dims = cap["received_dims"]
    stds = cap["frame_stds"]
    fps = (len(times) - 1) / max(1e-3, times[-1] - times[0]) if len(times) >= 2 else 0.0
    return {
        "ros_frames_published": ros_frames,
        "http_frames_received": len(times),
        "http_measured_fps": fps,
        "max_frame_width": max((w for w, _ in dims), default=0),
        "max_frame_height": max((h for _, h in dims), default=0),
        "min_pixel_std": min(stds, default=0.0),
        "mean_pixel_std": (sum(stds) / len(stds)) if stds else 0.0,
        "time_to_first_frame_s": cap["time_to_first_frame_s"],
        "stream_timeouts": cap["stream_timeouts"],
        "stream_reconnects": cap["stream_reconnects"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gz-drone-id", type=int, default=1)
    parser.add_argument("--phone-drone-id", type=int, default=1)
    parser.add_argument("--map-url", default="http://127.0.0.1:8080")
    parser.add_argument("--window-s", type=float, default=20.0)
    parser.add_argument("--phase-file", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = DualCameraDriver(args.gz_drone_id, args.phone_drone_id)
    phase_path = Path(args.phase_file)
    phases: dict[str, dict] = {}

    def _write_phases(cur: str) -> None:
        phase_path.write_text(json.dumps({"current": cur, "windows": phases}), encoding="utf-8")

    try:
        node.spin_for(2.0)

        # Window 0: 0 active streams
        c0, st0 = _http_json(f"{args.map_url}/api/state")
        assert c0 == 200 and st0["camera"]["active_streams"] == 0, f"Expected idle camera hub: {st0['camera']}"
        gz0_before, ph0_before = node.gz_frames, node.phone_frames
        t0_start = time.time()
        ff0_samples: list[int] = []
        end0 = time.monotonic() + args.window_s
        while time.monotonic() < end0:
            rclpy.spin_once(node, timeout_sec=0.05)
            ff0_samples.append(_ffmpeg_proc_count())
            time.sleep(0.2)
        t0_end = time.time()
        w0 = {
            "start_wall_s": t0_start,
            "end_wall_s": t0_end,
            "duration_s": t0_end - t0_start,
            "ffmpeg_max_procs": max(ff0_samples),
            "gz_ros_frames": node.gz_frames - gz0_before,
            "phone_ros_frames": node.phone_frames - ph0_before,
        }
        assert w0["ffmpeg_max_procs"] == 0, f"ffmpeg ran during 0-stream window: {w0}"
        assert w0["gz_ros_frames"] == 0 and w0["phone_ros_frames"] == 0, f"ROS frames published during 0-stream window: {w0}"
        phases["streams_0"] = w0
        _write_phases("STREAMS_0_DONE")
        print(f"[step1] 0-stream verified ({w0['duration_s']:.1f}s): ffmpeg=0 gz_ros=0 phone_ros=0", flush=True)

        # Window 1: 1 active stream (gz on Slot 0)
        gz1_before, ph1_before = node.gz_frames, node.phone_frames
        ff1_samples: list[int] = []
        act1_samples: list[int] = []

        def _poll_w1() -> None:
            ff1_samples.append(_ffmpeg_proc_count())
            try:
                _, st = _http_json(f"{args.map_url}/api/state", timeout_s=2.0)
                act1_samples.append(int(st["camera"]["active_streams"]))
            except Exception:
                pass

        t1_start = time.time()
        cap1_gz = capture_mjpeg_stream(
            f"{args.map_url}/api/camera/stream?id={args.gz_drone_id}&src=gz&slot=0",
            duration_s=args.window_s,
            first_frame_timeout_s=15.0,
            per_read_timeout_s=2.0,
            tick_fn=lambda: rclpy.spin_once(node, timeout_sec=0.05),
            poll_fn=_poll_w1,
            poll_interval_s=1.0,
        )
        t1_end = time.time()
        w1_gz = _summarize_capture(cap1_gz, node.gz_frames - gz1_before)
        w1 = {
            "start_wall_s": t1_start,
            "end_wall_s": t1_end,
            "duration_s": t1_end - t1_start,
            "ffmpeg_max_procs": max(ff1_samples, default=0),
            "active_streams_max": max(act1_samples, default=0),
            "phone_ros_frames": node.phone_frames - ph1_before,
            "gz": w1_gz,
        }
        assert w1["ffmpeg_max_procs"] == 1, f"Expected 1 ffmpeg proc for 1-stream gz: {w1}"
        assert w1["active_streams_max"] == 1, f"Expected active_streams==1: {w1}"
        assert w1["phone_ros_frames"] == 0, f"Unexpected phone frames during gz-only 1-stream: {w1}"
        assert w1_gz["http_frames_received"] >= 15 and w1_gz["min_pixel_std"] >= 1.0, f"Bad 1-stream gz frames: {w1_gz}"
        assert w1_gz["max_frame_width"] <= 640 and w1_gz["max_frame_height"] <= 480
        assert w1_gz["http_measured_fps"] <= 10.5

        _http_json(f"{args.map_url}/api/camera/stop", {})
        node.spin_for(2.0)
        assert _ffmpeg_proc_count() == 0, "ffmpeg failed to stop cleanly after 1-stream window"
        phases["streams_1"] = w1
        _write_phases("STREAMS_1_DONE")
        print(
            f"[step1] 1-stream verified ({w1['duration_s']:.1f}s): gz_frames={w1_gz['http_frames_received']} "
            f"fps={w1_gz['http_measured_fps']:.2f} ffmpeg_max={w1['ffmpeg_max_procs']}",
            flush=True,
        )

        # Window 2: 2 concurrent streams (Slot 0 = gz, Slot 1 = phone)
        gz2_before, ph2_before = node.gz_frames, node.phone_frames
        ff2_samples: list[int] = []
        act2_samples: list[int] = []
        stop_bg_poll = threading.Event()

        def _poll_w2_loop() -> None:
            while not stop_bg_poll.is_set():
                ff2_samples.append(_ffmpeg_proc_count())
                try:
                    _, st = _http_json(f"{args.map_url}/api/state", timeout_s=2.0)
                    act2_samples.append(int(st["camera"]["active_streams"]))
                except Exception:
                    pass
                stop_bg_poll.wait(1.0)

        cap2_phone_holder: dict = {}
        cap2_errors: list[BaseException] = []

        def _run_phone_stream() -> None:
            try:
                cap2_phone_holder["res"] = capture_mjpeg_stream(
                    f"{args.map_url}/api/camera/stream?id={args.phone_drone_id}&src=phone&slot=1",
                    duration_s=args.window_s,
                    first_frame_timeout_s=15.0,
                    per_read_timeout_s=2.0,
                )
            except BaseException as exc:
                cap2_errors.append(exc)

        t2_start = time.time()
        poll_thr = threading.Thread(target=_poll_w2_loop, daemon=True)
        phone_thr = threading.Thread(target=_run_phone_stream, daemon=True)
        poll_thr.start()
        phone_thr.start()
        cap2_gz = capture_mjpeg_stream(
            f"{args.map_url}/api/camera/stream?id={args.gz_drone_id}&src=gz&slot=0",
            duration_s=args.window_s,
            first_frame_timeout_s=15.0,
            per_read_timeout_s=2.0,
            tick_fn=lambda: rclpy.spin_once(node, timeout_sec=0.05),
        )
        phone_thr.join(timeout=args.window_s + 20.0)
        stop_bg_poll.set()
        poll_thr.join(timeout=3.0)
        t2_end = time.time()

        assert not cap2_errors, f"Phone capture failed during 2-stream window: {cap2_errors}"
        cap2_phone = cap2_phone_holder["res"]
        w2_gz = _summarize_capture(cap2_gz, node.gz_frames - gz2_before)
        w2_ph = _summarize_capture(cap2_phone, node.phone_frames - ph2_before)
        w2 = {
            "start_wall_s": t2_start,
            "end_wall_s": t2_end,
            "duration_s": t2_end - t2_start,
            "ffmpeg_max_procs": max(ff2_samples, default=0),
            "active_streams_max": max(act2_samples, default=0),
            "gz": w2_gz,
            "phone": w2_ph,
        }
        assert w2["ffmpeg_max_procs"] == 2, f"Expected 2 ffmpeg procs during 2-stream window: {w2}"
        assert w2["active_streams_max"] == 2, f"Expected active_streams==2 during 2-stream window: {w2}"
        assert w2_gz["http_frames_received"] >= 15 and w2_gz["min_pixel_std"] >= 1.0, f"Bad 2-stream gz: {w2_gz}"
        assert w2_ph["http_frames_received"] >= 15 and w2_ph["min_pixel_std"] >= 1.0, f"Bad 2-stream phone: {w2_ph}"
        assert w2_gz["ros_frames_published"] >= 15 and w2_ph["ros_frames_published"] >= 15
        assert w2_gz["max_frame_width"] <= 640 and w2_gz["max_frame_height"] <= 480
        assert w2_ph["max_frame_width"] <= 640 and w2_ph["max_frame_height"] <= 480
        phases["streams_2"] = w2
        _write_phases("STREAMS_2_DONE")
        print(
            f"[step1] 2-stream verified ({w2['duration_s']:.1f}s): "
            f"gz={w2_gz['http_frames_received']} ({w2_gz['http_measured_fps']:.2f}fps) "
            f"phone={w2_ph['http_frames_received']} ({w2_ph['http_measured_fps']:.2f}fps) "
            f"ffmpeg_max={w2['ffmpeg_max_procs']}",
            flush=True,
        )

        # Post-stop & max-2 eviction verification
        _http_json(f"{args.map_url}/api/camera/stop", {})
        node.spin_for(2.0)
        ffmpeg_after_stop = _ffmpeg_proc_count()
        _, st_after = _http_json(f"{args.map_url}/api/state")
        assert ffmpeg_after_stop == 0, f"ffmpeg remained running after stop: {ffmpeg_after_stop}"
        assert st_after["camera"]["active_streams"] == 0
        assert node.latest_demand == []

        # Open 2 streams + a 3rd request; confirm active_streams stays capped at 2 cleanly
        ev_stop = threading.Event()

        def _hold_stream(url: str) -> None:
            try:
                with urllib.request.urlopen(url, timeout=15.0) as resp:
                    while not ev_stop.is_set():
                        chunk = resp.read(2048)
                        if not chunk:
                            break
            except Exception:
                pass

        t_a = threading.Thread(
            target=_hold_stream,
            args=(f"{args.map_url}/api/camera/stream?id={args.gz_drone_id}&src=gz&slot=0",),
            daemon=True,
        )
        t_b = threading.Thread(
            target=_hold_stream,
            args=(f"{args.map_url}/api/camera/stream?id={args.phone_drone_id}&src=phone&slot=1",),
            daemon=True,
        )
        t_c = threading.Thread(
            target=_hold_stream,
            args=(f"{args.map_url}/api/camera/stream?id=2&src=gz",),
            daemon=True,
        )
        t_a.start()
        t_b.start()
        time.sleep(0.5)
        t_c.start()
        time.sleep(0.6)
        _, st_cap = _http_json(f"{args.map_url}/api/state")
        cap_active = int(st_cap["camera"]["active_streams"])
        cap_ffmpeg = _ffmpeg_proc_count()
        ev_stop.set()
        _http_json(f"{args.map_url}/api/camera/stop", {})
        t_a.join(timeout=2.0)
        t_b.join(timeout=2.0)
        t_c.join(timeout=2.0)
        node.spin_for(2.0)
        assert cap_active <= 2 and cap_ffmpeg <= 2, f"Stream cap exceeded: active={cap_active} ffmpeg={cap_ffmpeg}"
        assert _ffmpeg_proc_count() == 0

        report = {
            "gz_drone_id": args.gz_drone_id,
            "phone_drone_id": args.phone_drone_id,
            "configured_sources": node.configured_sources,
            "streams_0": w0,
            "streams_1": w1,
            "streams_2": w2,
            "cap_and_stop": {
                "max_streams_during_3_viewers": cap_active,
                "max_ffmpeg_during_3_viewers": cap_ffmpeg,
                "post_stop_ffmpeg_procs": _ffmpeg_proc_count(),
                "post_stop_active_streams": st_after["camera"]["active_streams"],
                "post_stop_demand": node.latest_demand,
            },
        }
        Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("STEP1_DRIVER_DONE", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
