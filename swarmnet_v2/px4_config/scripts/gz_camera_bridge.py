#!/usr/bin/env python3
"""On-demand HTTP MJPEG bridge for a Gazebo gz.msgs10.Image camera topic."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import re
import signal
import subprocess
import sys
import threading
import time
from typing import Callable, Optional

import numpy as np
from PIL import Image

RESAMPLE_BILINEAR = getattr(getattr(Image, "Resampling", Image), "BILINEAR")

# gz.msgs10.PixelFormatType enum values (image_pb2)
PIXEL_FORMAT_RGB_INT8 = 3
PIXEL_FORMAT_RGBA_INT8 = 4
PIXEL_FORMAT_L_INT8 = 1
PIXEL_FORMAT_BGR_INT8 = 8


def discover_camera_topic(
    model_hint: str = "",
    *,
    topic_lister: Optional[Callable[[], list[str]]] = None,
) -> Optional[str]:
    """Return the first Gazebo image topic (excluding camera_info), optionally filtered by model."""
    if topic_lister is None:
        output = subprocess.check_output(["gz", "topic", "-l"], text=True, timeout=5.0)
        topics = [line.strip() for line in output.splitlines() if line.strip()]
    else:
        topics = [str(line).strip() for line in topic_lister() if str(line).strip()]
    candidates = [
        t
        for t in topics
        if ("/image" in t or "/imager" in t or "camera" in t) and "camera_info" not in t
    ]
    if model_hint:
        pattern = re.compile(rf"/model/{re.escape(model_hint)}(?:/|$)")
        matched = [t for t in candidates if pattern.search(t)]
        if matched:
            return matched[0]
    return candidates[0] if candidates else None


def fit_dimensions(width: int, height: int, max_width: int = 640, max_height: int = 480) -> tuple[int, int]:
    """Scale (width, height) proportionally so both fit within max bounds."""
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid image dimensions: {width}x{height}")
    scale = min(max_width / float(width), max_height / float(height), 1.0)
    out_w = max(2, int(round(width * scale / 2.0)) * 2)
    out_h = max(2, int(round(height * scale / 2.0)) * 2)
    out_w = min(out_w, max_width)
    out_h = min(out_h, max_height)
    return out_w, out_h


def decode_gz_image_to_pil(
    data: bytes,
    width: int,
    height: int,
    step: int,
    pixel_format_type: int,
) -> Image.Image:
    """Convert raw gz.msgs10.Image payload bytes into an RGB PIL Image."""
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid image dimensions: {width}x{height}")
    if pixel_format_type == PIXEL_FORMAT_RGB_INT8:
        channels = 3
        row_stride = step if step >= width * channels else width * channels
        arr = np.frombuffer(data, dtype=np.uint8)
        arr = arr[: height * row_stride].reshape((height, row_stride))[:, : width * channels]
        return Image.fromarray(arr.reshape((height, width, 3)), mode="RGB")
    if pixel_format_type == PIXEL_FORMAT_BGR_INT8:
        channels = 3
        row_stride = step if step >= width * channels else width * channels
        arr = np.frombuffer(data, dtype=np.uint8)
        arr = arr[: height * row_stride].reshape((height, row_stride))[:, : width * channels]
        rgb = arr.reshape((height, width, 3))[:, :, ::-1]
        return Image.fromarray(rgb, mode="RGB")
    if pixel_format_type == PIXEL_FORMAT_RGBA_INT8:
        channels = 4
        row_stride = step if step >= width * channels else width * channels
        arr = np.frombuffer(data, dtype=np.uint8)
        arr = arr[: height * row_stride].reshape((height, row_stride))[:, : width * channels]
        rgba = arr.reshape((height, width, 4))[:, :, :3]
        return Image.fromarray(rgba, mode="RGB")
    if pixel_format_type == PIXEL_FORMAT_L_INT8:
        channels = 1
        row_stride = step if step >= width * channels else width * channels
        arr = np.frombuffer(data, dtype=np.uint8)
        gray = arr[: height * row_stride].reshape((height, row_stride))[:, :width]
        return Image.fromarray(gray, mode="L").convert("RGB")
    raise ValueError(f"Unsupported gz PixelFormatType={pixel_format_type}")


def encode_gz_image_to_jpeg(
    data: bytes,
    width: int,
    height: int,
    step: int,
    pixel_format_type: int,
    *,
    max_width: int = 640,
    max_height: int = 480,
    quality: int = 75,
) -> tuple[bytes, tuple[int, int]]:
    """Decode raw gz Image bytes, downscale within max bounds, and encode JPEG."""
    img = decode_gz_image_to_pil(data, width, height, step, pixel_format_type)
    out_w, out_h = fit_dimensions(img.width, img.height, max_width=max_width, max_height=max_height)
    if (out_w, out_h) != img.size:
        img = img.resize((out_w, out_h), RESAMPLE_BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=int(quality))
    return buf.getvalue(), (out_w, out_h)


class GzCameraHub:
    """Thread-safe on-demand gz.transport13 subscriber and MJPEG frame hub."""

    def __init__(
        self,
        topic: str = "",
        model_hint: str = "",
        *,
        max_width: int = 640,
        max_height: int = 480,
        max_fps: float = 10.0,
        jpeg_quality: int = 75,
    ) -> None:
        if max_fps <= 0:
            raise ValueError("max_fps must be > 0")
        self.configured_topic = topic.strip()
        self.model_hint = model_hint.strip()
        self.max_width = int(max_width)
        self.max_height = int(max_height)
        self.max_fps = float(max_fps)
        self.jpeg_quality = int(jpeg_quality)

        self._cond = threading.Condition()
        self._node = None
        self._image_pb2 = None
        self._active_topic: Optional[str] = self.configured_topic or None
        self._subscribed = False
        self._active_clients = 0
        self._latest_jpeg: Optional[bytes] = None
        self._latest_shape: Optional[tuple[int, int]] = None
        self._latest_src_shape: Optional[tuple[int, int]] = None
        self._frame_seq = 0
        self._frames_received = 0
        self._frames_encoded = 0
        self._last_encoded_mono = 0.0
        self._last_error: Optional[str] = None
        self._stop_event = threading.Event()

    def _load_gz_modules(self):
        import gz.transport13 as gt  # type: ignore
        from gz.msgs10 import image_pb2  # type: ignore

        return gt, image_pb2

    def acquire_viewer(self) -> None:
        with self._cond:
            self._active_clients += 1
            if not self._subscribed:
                self._start_subscription_locked()

    def release_viewer(self) -> None:
        with self._cond:
            self._active_clients = max(0, self._active_clients - 1)
            if self._active_clients == 0:
                self._stop_subscription_locked()
            self._cond.notify_all()

    def _start_subscription_locked(self) -> None:
        topic = self.configured_topic or discover_camera_topic(self.model_hint)
        if not topic:
            self._last_error = "no_gazebo_camera_topic"
            return
        try:
            gt, image_pb2 = self._load_gz_modules()
            node = gt.Node()
            ok = node.subscribe(image_pb2.Image, topic, self._on_gz_image)
        except Exception as exc:
            self._last_error = f"subscribe_failed: {exc}"
            return
        if not ok:
            self._last_error = f"subscribe_returned_false: {topic}"
            return
        self._node = node
        self._image_pb2 = image_pb2
        self._active_topic = topic
        self._subscribed = True
        self._last_error = None
        self._last_encoded_mono = 0.0

    def _stop_subscription_locked(self) -> None:
        node = self._node
        topic = self._active_topic
        self._node = None
        self._subscribed = False
        if node is not None and topic:
            try:
                node.unsubscribe(topic)
            except Exception:
                pass

    def _on_gz_image(self, msg) -> None:
        now = time.monotonic()
        with self._cond:
            if not self._subscribed or self._active_clients <= 0:
                return
            self._frames_received += 1
            if self._last_encoded_mono > 0.0 and (now - self._last_encoded_mono) < (1.0 / self.max_fps):
                return
            self._last_encoded_mono = now
        try:
            jpeg, out_shape = encode_gz_image_to_jpeg(
                msg.data,
                int(msg.width),
                int(msg.height),
                int(msg.step),
                int(msg.pixel_format_type),
                max_width=self.max_width,
                max_height=self.max_height,
                quality=self.jpeg_quality,
            )
        except Exception as exc:
            with self._cond:
                self._last_error = f"encode_failed: {exc}"
            return
        with self._cond:
            self._latest_jpeg = jpeg
            self._latest_shape = out_shape
            self._latest_src_shape = (int(msg.width), int(msg.height))
            self._frame_seq += 1
            self._frames_encoded += 1
            self._last_error = None
            self._cond.notify_all()

    def wait_for_frame(self, last_seq: int, timeout: float = 0.5) -> tuple[int, Optional[bytes]]:
        with self._cond:
            if self._frame_seq == last_seq and not self._stop_event.is_set():
                self._cond.wait(timeout=timeout)
            if self._frame_seq == last_seq or self._latest_jpeg is None:
                return last_seq, None
            return self._frame_seq, self._latest_jpeg

    def status(self) -> dict:
        with self._cond:
            return {
                "ok": not self._stop_event.is_set(),
                "topic": self._active_topic,
                "model_hint": self.model_hint or None,
                "subscribed": self._subscribed,
                "active_clients": self._active_clients,
                "frames_received": self._frames_received,
                "frames_encoded": self._frames_encoded,
                "frame_seq": self._frame_seq,
                "last_src_shape": list(self._latest_src_shape) if self._latest_src_shape else None,
                "last_out_shape": list(self._latest_shape) if self._latest_shape else None,
                "max_width": self.max_width,
                "max_height": self.max_height,
                "max_fps": self.max_fps,
                "last_error": self._last_error,
            }

    def close(self) -> None:
        self._stop_event.set()
        with self._cond:
            self._active_clients = 0
            self._stop_subscription_locked()
            self._cond.notify_all()


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    hub: GzCameraHub

    def log_message(self, format: str, *args) -> None:
        return

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path in ("/healthz", "/api/status", "/"):
            body = json.dumps(self.hub.status()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if path != "/video":
            body = b"Not Found\n"
            self.send_response(404)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(200)
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()

        self.hub.acquire_viewer()
        last_seq = 0
        try:
            while not self.hub._stop_event.is_set():
                seq, jpeg = self.hub.wait_for_frame(last_seq, timeout=0.5)
                if jpeg is None:
                    continue
                last_seq = seq
                part_header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                )
                self.wfile.write(part_header + jpeg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            self.hub.release_viewer()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=17050)
    parser.add_argument("--topic", default="", help="Explicit Gazebo Image topic")
    parser.add_argument("--model-hint", default="x500_mono_cam_0", help="Preferred Gazebo model name")
    parser.add_argument("--max-width", type=int, default=640)
    parser.add_argument("--max-height", type=int, default=480)
    parser.add_argument("--max-fps", type=float, default=10.0)
    parser.add_argument("--jpeg-quality", type=int, default=75)
    args = parser.parse_args()

    hub = GzCameraHub(
        topic=args.topic,
        model_hint=args.model_hint,
        max_width=args.max_width,
        max_height=args.max_height,
        max_fps=args.max_fps,
        jpeg_quality=args.jpeg_quality,
    )

    class BoundHandler(_Handler):
        pass

    BoundHandler.hub = hub
    server = ThreadingHTTPServer((args.host, args.port), BoundHandler)
    server.daemon_threads = True

    def _stop(_sig, _frame):
        hub.close()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    print(
        f"gz_camera_bridge listening on http://{args.host}:{args.port}/video "
        f"(model_hint={args.model_hint}, max={args.max_width}x{args.max_height}@{args.max_fps}fps)",
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        hub.close()
        server.server_close()


if __name__ == "__main__":
    main()
