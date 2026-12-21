#!/usr/bin/env python3
"""On-demand MJPEG/RTSP camera bridge publishing CompressedImage while browser viewers exist."""

from __future__ import annotations

import io
import json
import os
import shlex
import socket
import subprocess
import threading
import time
from typing import Any, Callable, Iterable
import urllib.error
import urllib.parse
import urllib.request

ENV_CAMERA_URL = "SWARM_PHONE_CAMERA_URL"
ENV_CAMERA_DRONE_ID = "SWARM_PHONE_CAMERA_DRONE_ID"
ENV_GZ_CAMERA_URL = "SWARM_GZ_CAMERA_URL"
ENV_GZ_CAMERA_DRONE_ID = "SWARM_GZ_CAMERA_DRONE_ID"
ENV_CAMERA_SOURCES_JSON = "SWARM_CAMERA_SOURCES_JSON"

DEFAULT_MAX_WIDTH = 640
DEFAULT_MAX_HEIGHT = 480
DEFAULT_MAX_FPS = 10.0
DEFAULT_JPEG_QUALITY = 6
MAX_ACTIVE_CAMERA_STREAMS = 2
VALID_CAMERA_SOURCES = ("gz", "phone")
CAMERA_STREAMS_TOPIC = "/swarm/camera_streams"
CAMERA_SOURCES_TOPIC = "/swarm/camera_sources"
_ALLOWED_SCHEMES = {"http", "https", "rtsp", "rtsps"}


def normalize_camera_source(source: str | None, *, default: str = "gz") -> str:
    """Validate and normalize a camera source identifier ('gz' or 'phone')."""
    raw = default if source is None else str(source).strip().lower()
    if not raw:
        raw = default
    if raw not in VALID_CAMERA_SOURCES:
        raise ValueError(f"Unsupported camera source {source!r}; expected one of {VALID_CAMERA_SOURCES}")
    return raw


def camera_compressed_topic(drone_id: int, source: str = "gz") -> str:
    """Return the compressed ROS2 camera topic for (drone_id, source)."""
    if drone_id < 1:
        raise ValueError(f"drone_id must be >= 1, got {drone_id!r}")
    src = normalize_camera_source(source)
    return f"/drone_{drone_id}/camera/{src}/image_raw/compressed"


def parse_camera_streams_payload(
    raw_json: str,
    *,
    max_streams: int = MAX_ACTIVE_CAMERA_STREAMS,
) -> list[tuple[int, str]]:
    """Parse JSON demand payload into an ordered, deduplicated list of (drone_id, source)."""
    try:
        parsed = json.loads(raw_json)
    except Exception:
        return []
    entries = parsed.get("active") if isinstance(parsed, dict) else parsed
    if not isinstance(entries, list):
        return []
    out: list[tuple[int, str]] = []
    seen: set[tuple[int, str]] = set()
    for item in entries:
        if not isinstance(item, dict):
            continue
        try:
            did = int(item.get("drone_id", 0))
            src = normalize_camera_source(item.get("source"))
        except (TypeError, ValueError):
            continue
        if did < 1:
            continue
        key = (did, src)
        if key in seen:
            continue
        seen.add(key)
        out.append(key)
        if len(out) >= max(1, int(max_streams)):
            break
    return out


def format_camera_streams_payload(
    active_streams: Iterable[tuple[int, str]],
    *,
    wall_time_s: float | None = None,
) -> str:
    """Serialize active (drone_id, source) camera demands into /swarm/camera_streams JSON."""
    items: list[dict[str, Any]] = []
    seen: set[tuple[int, str]] = set()
    for did_raw, src_raw in active_streams:
        did = int(did_raw)
        if did < 1:
            continue
        src = normalize_camera_source(src_raw)
        key = (did, src)
        if key in seen:
            continue
        seen.add(key)
        items.append({"drone_id": did, "source": src})
    return json.dumps({
        "active": items,
        "updated_wall_s": time.time() if wall_time_s is None else float(wall_time_s),
    })


def resolve_camera_source_configs(
    *,
    env: dict[str, str] | None = None,
    gz_url: str = "",
    gz_drone_id: int = 1,
    phone_url: str = "",
    phone_drone_id: int = 1,
) -> dict[tuple[int, str], str]:
    """Collect configured (drone_id, source) -> url entries from params and environment variables."""
    env_map = os.environ if env is None else env
    configs: dict[tuple[int, str], str] = {}

    raw_json = str(env_map.get(ENV_CAMERA_SOURCES_JSON, "")).strip()
    if raw_json:
        parsed = json.loads(raw_json)
        items = parsed.items() if isinstance(parsed, dict) else enumerate(parsed)
        for key_or_idx, val in items:
            if isinstance(val, dict):
                did = int(val["drone_id"])
                src = normalize_camera_source(val["source"])
                url = str(val["url"]).strip()
            else:
                did_s, src_s = str(key_or_idx).split(":", 1)
                did = int(did_s)
                src = normalize_camera_source(src_s)
                url = str(val).strip()
            if did >= 1 and url:
                configs[(did, src)] = url

    resolved_gz_url = str(gz_url or env_map.get(ENV_GZ_CAMERA_URL, "")).strip()
    if resolved_gz_url:
        did = int(gz_drone_id if gz_url else (str(env_map.get(ENV_GZ_CAMERA_DRONE_ID, "1")).strip() or "1"))
        if did >= 1:
            configs[(did, "gz")] = resolved_gz_url

    resolved_phone_url = str(phone_url or env_map.get(ENV_CAMERA_URL, "")).strip()
    if resolved_phone_url:
        did = int(phone_drone_id if phone_url else (str(env_map.get(ENV_CAMERA_DRONE_ID, "1")).strip() or "1"))
        if did >= 1:
            configs[(did, "phone")] = resolved_phone_url

    return configs


def redact_url_credentials(url: str) -> str:
    """Redact username/password from a camera URL before logging."""
    raw = str(url).strip()
    if not raw:
        return "<unset>"
    try:
        parts = urllib.parse.urlsplit(raw)
        if not parts.username and not parts.password:
            return raw
        host = parts.hostname or ""
        if ":" in host:
            host = f"[{host}]"
        netloc = f"***:***@{host}" + (f":{parts.port}" if parts.port else "")
        return urllib.parse.urlunsplit((parts.scheme, netloc, parts.path, parts.query, ""))
    except Exception:
        return "<redacted-url>"


def validate_camera_url(url: str) -> str:
    """Validate and return a sanitized MJPEG or RTSP URL from environment config."""
    cleaned = str(url).strip()
    if not cleaned:
        raise ValueError(f"{ENV_CAMERA_URL} is empty")
    parsed = urllib.parse.urlsplit(cleaned)
    scheme = parsed.scheme.lower()
    if scheme not in _ALLOWED_SCHEMES:
        raise ValueError(f"Unsupported camera URL scheme {scheme!r}; expected one of {sorted(_ALLOWED_SCHEMES)}")
    if not parsed.netloc:
        raise ValueError("Camera URL must include host/netloc")
    return cleaned


def parse_jpeg_dimensions(data: bytes) -> tuple[int, int] | None:
    """Return (width, height) from JPEG SOF marker bytes without pixel decoding."""
    if len(data) < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return None
    i = 2
    n = len(data)
    while i + 1 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        while i < n and data[i] == 0xFF:
            i += 1
        if i >= n:
            break
        marker = data[i]
        i += 1
        if marker in (0xD8, 0xD9, 0x01) or (0xD0 <= marker <= 0xD7) or marker == 0x00:
            continue
        if marker == 0xDA:
            break
        if i + 2 > n:
            break
        seg_len = int.from_bytes(data[i : i + 2], "big")
        if seg_len < 2 or i + seg_len > n:
            break
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            if i + 7 <= n:
                height = int.from_bytes(data[i + 3 : i + 5], "big")
                width = int.from_bytes(data[i + 5 : i + 7], "big")
                if width > 0 and height > 0:
                    return width, height
            return None
        i += seg_len
    return None


def ensure_jpeg_bounds(
    data: bytes,
    *,
    max_width: int = DEFAULT_MAX_WIDTH,
    max_height: int = DEFAULT_MAX_HEIGHT,
    quality: int = 80,
) -> tuple[bytes, tuple[int, int] | None]:
    """Ensure a JPEG frame stays within max_width x max_height, downscaling via PIL only if oversized."""
    dims = parse_jpeg_dimensions(data)
    if dims is not None and dims[0] <= max_width and dims[1] <= max_height:
        return data, dims
    try:
        from PIL import Image  # type: ignore[import-not-found]
    except ImportError:
        return data, dims
    with Image.open(io.BytesIO(data)) as img:
        rgb = img.convert("RGB")
        if rgb.width > max_width or rgb.height > max_height:
            rgb.thumbnail((max_width, max_height))
        out = io.BytesIO()
        rgb.save(out, format="JPEG", quality=quality)
        return out.getvalue(), (rgb.width, rgb.height)


def extract_jpeg_frames(buffer: bytearray) -> list[bytes]:
    """Extract all complete SOI..EOI JPEG frames from buffer in place."""
    frames: list[bytes] = []
    while True:
        start = buffer.find(b"\xff\xd8")
        if start < 0:
            # Keep last byte only if it could be leading 0xFF of SOI
            if buffer.endswith(b"\xff"):
                del buffer[:-1]
            else:
                buffer.clear()
            break
        if start > 0:
            del buffer[:start]
        end = buffer.find(b"\xff\xd9", 2)
        if end < 0:
            break
        frames.append(bytes(buffer[: end + 2]))
        del buffer[: end + 2]
    return frames


def decode_jpeg_stats(jpeg_bytes: bytes) -> tuple[int, int, float, float, float, float]:
    """Decode JPEG bytes and return (width, height, std, mean, min, max)."""
    import numpy as np  # type: ignore[import-not-found]
    from PIL import Image  # type: ignore[import-not-found]

    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        rgb = img.convert("RGB")
        arr = np.asarray(rgb, dtype=np.float32)
        return (
            int(rgb.width),
            int(rgb.height),
            float(arr.std()),
            float(arr.mean()),
            float(arr.min()),
            float(arr.max()),
        )


def _response_socket(resp: Any) -> Any | None:
    raw = getattr(getattr(resp, "fp", None), "raw", None)
    return getattr(raw, "_sock", None)


def _close_stream_response(resp: Any) -> None:
    if resp is None:
        return
    sock = _response_socket(resp)
    if sock is not None:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except Exception:
            pass
    try:
        resp.close()
    except Exception:
        pass


def capture_mjpeg_stream(
    url: str,
    *,
    duration_s: float,
    first_frame_timeout_s: float = 15.0,
    per_read_timeout_s: float = 2.0,
    tick_fn: Callable[[], None] | None = None,
    poll_fn: Callable[[], None] | None = None,
    poll_interval_s: float = 1.0,
    urlopen_fn: Callable[..., Any] = urllib.request.urlopen,
    decode_fn: Callable[[bytes], tuple[int, int, float, float, float, float]] = decode_jpeg_stats,
    clock_fn: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Capture MJPEG frames with long first-frame timeout, short per-read timeout, and reconnects."""
    frame_lock = threading.Lock()
    active_resp_lock = threading.Lock()
    active_resp: Any = None
    stop_ev = threading.Event()
    fatal_errors: list[BaseException] = []

    received_dims: list[tuple[int, int]] = []
    frame_stds: list[float] = []
    frame_means: list[float] = []
    frame_mins: list[float] = []
    frame_maxs: list[float] = []
    http_frame_times: list[float] = []

    t_open = clock_fn()
    t_end = t_open + float(duration_s)
    state: dict[str, Any] = {
        "first_frame_mono_s": None,
        "time_to_first_frame_s": None,
        "stream_timeouts": 0,
        "stream_reconnects": 0,
    }

    def _reader_loop() -> None:
        nonlocal active_resp
        attempt = 0
        while not stop_ev.is_set() and clock_fn() < t_end:
            if attempt > 0:
                with frame_lock:
                    state["stream_reconnects"] += 1
            attempt += 1
            with frame_lock:
                has_first = state["first_frame_mono_s"] is not None
            cur_timeout = float(per_read_timeout_s) if has_first else float(first_frame_timeout_s)
            req = urllib.request.Request(url, method="GET")
            resp = None
            http_buf = bytearray()
            try:
                resp = urlopen_fn(req, timeout=cur_timeout)
                status = int(getattr(resp, "status", 200))
                if status != 200:
                    raise RuntimeError(f"Unexpected HTTP status {status}")
                headers = getattr(resp, "headers", None)
                if headers is not None:
                    ctype = headers.get("Content-Type", "")
                    if "multipart/x-mixed-replace" not in ctype:
                        raise RuntimeError(f"Unexpected stream Content-Type: {ctype}")
                with active_resp_lock:
                    active_resp = resp
                while not stop_ev.is_set() and clock_fn() < t_end:
                    read_fn = getattr(resp, "read1", None) or resp.read
                    chunk = read_fn(32768)
                    if not chunk:
                        break
                    http_buf.extend(chunk)
                    for jpg in extract_jpeg_frames(http_buf):
                        now_m = clock_fn()
                        width, height, f_std, f_mean, f_min, f_max = decode_fn(jpg)
                        just_got_first = False
                        with frame_lock:
                            if state["first_frame_mono_s"] is None:
                                state["first_frame_mono_s"] = now_m
                                state["time_to_first_frame_s"] = now_m - t_open
                                just_got_first = True
                            received_dims.append((width, height))
                            frame_stds.append(f_std)
                            frame_means.append(f_mean)
                            frame_mins.append(f_min)
                            frame_maxs.append(f_max)
                            http_frame_times.append(now_m)
                        if just_got_first:
                            sock = _response_socket(resp)
                            if sock is not None:
                                try:
                                    sock.settimeout(float(per_read_timeout_s))
                                except Exception:
                                    pass
            except (TimeoutError, socket.timeout, OSError, urllib.error.URLError) as exc:
                if stop_ev.is_set():
                    break
                if isinstance(exc, (TimeoutError, socket.timeout)) or "timed out" in str(exc).lower():
                    with frame_lock:
                        state["stream_timeouts"] += 1
                if not stop_ev.is_set() and clock_fn() < t_end:
                    sleep_fn(0.05)
            except Exception as exc:
                if not stop_ev.is_set():
                    fatal_errors.append(exc)
                break
            finally:
                with active_resp_lock:
                    if active_resp is resp:
                        active_resp = None
                _close_stream_response(resp)

    reader = threading.Thread(target=_reader_loop, daemon=True)
    reader.start()
    try:
        last_poll = 0.0
        while clock_fn() < t_end:
            if fatal_errors:
                raise fatal_errors[0]
            if tick_fn is not None:
                tick_fn()
            else:
                sleep_fn(0.02)
            now_m = clock_fn()
            if poll_fn is not None and (now_m - last_poll) >= poll_interval_s:
                last_poll = now_m
                poll_fn()
    finally:
        stop_ev.set()
        with active_resp_lock:
            resp_to_close = active_resp
        _close_stream_response(resp_to_close)
        reader.join(timeout=3.0)

    if fatal_errors:
        raise fatal_errors[0]

    with frame_lock:
        return {
            "open_mono_s": t_open,
            "first_frame_mono_s": state["first_frame_mono_s"],
            "time_to_first_frame_s": state["time_to_first_frame_s"],
            "stream_timeouts": state["stream_timeouts"],
            "stream_reconnects": state["stream_reconnects"],
            "received_dims": list(received_dims),
            "frame_stds": list(frame_stds),
            "frame_means": list(frame_means),
            "frame_mins": list(frame_mins),
            "frame_maxs": list(frame_maxs),
            "http_frame_times": list(http_frame_times),
        }


def build_ffmpeg_cmd(
    url: str,
    *,
    max_width: int = DEFAULT_MAX_WIDTH,
    max_height: int = DEFAULT_MAX_HEIGHT,
    max_fps: float = DEFAULT_MAX_FPS,
    quality: int = DEFAULT_JPEG_QUALITY,
) -> list[str]:
    """Build low-latency ffmpeg command converting HTTP MJPEG or RTSP into <= 640x480 @ <= max_fps JPEGs."""
    valid_url = validate_camera_url(url)
    scheme = urllib.parse.urlsplit(valid_url).scheme.lower()
    is_rtsp = scheme.startswith("rtsp")
    cmd = [
        "ffmpeg",
        "-nostdin",
        "-hide_banner",
        "-loglevel",
        "error",
        "-fflags",
        "nobuffer",
        "-flags",
        "low_delay",
    ]
    if is_rtsp:
        cmd.extend(["-rtsp_transport", "tcp", "-stimeout", "5000000"])
        vf = (
            f"fps={max_fps:g},"
            f"scale='min({max_width},iw)':'min({max_height},ih)':force_original_aspect_ratio=decrease"
        )
        sync_args: list[str] = []
    else:
        cmd.extend(["-reconnect", "1", "-reconnect_streamed", "1", "-reconnect_delay_max", "2"])
        # HTTP mpjpeg has no input timestamps (ffmpeg assumes 25 fps, so -vf fps=10 drops 60% of 3 Hz frames);
        # pass every decoded HTTP frame straight through and enforce max_fps via wall-clock gate in _run_loop.
        vf = f"scale='min({max_width},iw)':'min({max_height},ih)':force_original_aspect_ratio=decrease"
        sync_args = ["-vsync", "passthrough"]
    cmd.extend([
        "-i",
        valid_url,
        "-an",
        "-vf",
        vf,
        *sync_args,
        "-q:v",
        str(int(quality)),
        "-f",
        "image2pipe",
        "-vcodec",
        "mjpeg",
        "-",
    ])
    return cmd


class OnDemandFFmpegCameraSource:
    """Manage on-demand ffmpeg capture worker started only when active viewers demand (drone_id, source)."""

    def __init__(
        self,
        *,
        drone_id: int,
        camera_url: str,
        on_frame: Callable[[bytes], None],
        source: str = "phone",
        on_log: Callable[[str], None] | None = None,
        max_width: int = DEFAULT_MAX_WIDTH,
        max_height: int = DEFAULT_MAX_HEIGHT,
        max_fps: float = DEFAULT_MAX_FPS,
        popen_fn: Callable[..., subprocess.Popen] = subprocess.Popen,
    ) -> None:
        self.drone_id = int(drone_id)
        if self.drone_id < 1:
            raise ValueError(f"drone_id must be >= 1, got {drone_id!r}")
        self.source = normalize_camera_source(source)
        self.stream_key: tuple[int, str] = (self.drone_id, self.source)
        self.camera_url = camera_url.strip()
        self._on_frame = on_frame
        self._on_log = on_log or (lambda _m: None)
        self.max_width = int(max_width)
        self.max_height = int(max_height)
        self.max_fps = float(max_fps)
        self._popen_fn = popen_fn

        self._lock = threading.Lock()
        self._want_active = False
        self._shutdown = False
        self._proc: subprocess.Popen | None = None
        self._thread: threading.Thread | None = None
        self.frames_emitted = 0
        self.ffmpeg_starts = 0

    def is_url_valid(self) -> bool:
        try:
            validate_camera_url(self.camera_url)
            return True
        except ValueError:
            return False

    def worker_running(self) -> bool:
        with self._lock:
            return (
                self._want_active
                and self._thread is not None
                and self._thread.is_alive()
            )

    def set_active_streams(self, active_streams: Iterable[tuple[int, str]]) -> None:
        """Start worker iff (self.drone_id, self.source) is in active_streams, else stop immediately."""
        wanted_keys = {(int(did), normalize_camera_source(src)) for did, src in active_streams}
        should_run = self.stream_key in wanted_keys and self.is_url_valid() and not self._shutdown
        with self._lock:
            if should_run == self._want_active and (not should_run or (self._thread and self._thread.is_alive())):
                return
            self._want_active = should_run
            if should_run:
                self._thread = threading.Thread(
                    target=self._run_loop,
                    name=f"cam-bridge-{self.drone_id}-{self.source}",
                    daemon=True,
                )
                self._thread.start()
                self._on_log(
                    f"Camera bridge ACTIVE for drone_{self.drone_id}/{self.source}: "
                    f"{redact_url_credentials(self.camera_url)}"
                )
            else:
                self._terminate_proc_locked()
                self._on_log(
                    f"Camera bridge IDLE for drone_{self.drone_id}/{self.source} "
                    f"(active={sorted(wanted_keys)})"
                )

    def set_demand(self, requested: int | Iterable[tuple[int, str]]) -> None:
        """Compatibility helper accepting either a single drone_id int or iterable of (drone_id, source)."""
        if isinstance(requested, int):
            req_id = int(requested)
            self.set_active_streams([(req_id, self.source)] if req_id > 0 else [])
            return
        self.set_active_streams(requested)

    def shutdown(self) -> None:
        with self._lock:
            self._shutdown = True
            self._want_active = False
            self._terminate_proc_locked()
            t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=2.0)

    def _terminate_proc_locked(self) -> None:
        proc = self._proc
        if proc is None:
            return
        self._proc = None
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _run_loop(self) -> None:
        cmd = build_ffmpeg_cmd(
            self.camera_url,
            max_width=self.max_width,
            max_height=self.max_height,
            max_fps=self.max_fps,
        )
        min_period = 1.0 / max(0.5, self.max_fps)
        last_emit = 0.0
        while True:
            with self._lock:
                if not self._want_active or self._shutdown:
                    self._terminate_proc_locked()
                    return
                proc = self._popen_fn(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                )
                self._proc = proc
                self.ffmpeg_starts += 1

            buf = bytearray()
            try:
                stdout = proc.stdout
                while stdout is not None:
                    with self._lock:
                        if not self._want_active or self._shutdown:
                            self._terminate_proc_locked()
                            return
                    chunk = stdout.read(16384)
                    if not chunk:
                        break
                    buf.extend(chunk)
                    for raw_frame in extract_jpeg_frames(buf):
                        now = time.monotonic()
                        if (now - last_emit) < (min_period * 0.85):
                            continue
                        bounded, _dims = ensure_jpeg_bounds(
                            raw_frame, max_width=self.max_width, max_height=self.max_height
                        )
                        last_emit = now
                        self.frames_emitted += 1
                        self._on_frame(bounded)
            finally:
                with self._lock:
                    if self._proc is proc:
                        self._terminate_proc_locked()
                    still_wanted = self._want_active and not self._shutdown
            if not still_wanted:
                return
            time.sleep(0.75)


class CameraBridgeNode:
    """ROS2 node bridging Gazebo and phone streams on demand to /drone_<k>/camera/<src>/image_raw/compressed."""

    def __init__(self) -> None:
        from functools import partial
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._CompressedImage = CompressedImage
        self.node = Node("camera_bridge")

        env_phone_url = os.environ.get(ENV_CAMERA_URL, "").strip()
        env_phone_did = int(os.environ.get(ENV_CAMERA_DRONE_ID, "1").strip() or "1")
        env_gz_url = os.environ.get(ENV_GZ_CAMERA_URL, "").strip()
        env_gz_did = int(os.environ.get(ENV_GZ_CAMERA_DRONE_ID, "1").strip() or "1")

        self.node.declare_parameter("gz_camera_url", env_gz_url)
        self.node.declare_parameter("gz_drone_id", env_gz_did)
        self.node.declare_parameter("phone_camera_url", env_phone_url)
        self.node.declare_parameter("phone_drone_id", env_phone_did)
        self.node.declare_parameter("max_width", DEFAULT_MAX_WIDTH)
        self.node.declare_parameter("max_height", DEFAULT_MAX_HEIGHT)
        self.node.declare_parameter("max_fps", DEFAULT_MAX_FPS)

        gz_url = str(self.node.get_parameter("gz_camera_url").value).strip()
        gz_did = int(self.node.get_parameter("gz_drone_id").value)
        phone_url = str(self.node.get_parameter("phone_camera_url").value).strip()
        phone_did = int(self.node.get_parameter("phone_drone_id").value)
        max_w = int(self.node.get_parameter("max_width").value)
        max_h = int(self.node.get_parameter("max_height").value)
        max_fps = float(self.node.get_parameter("max_fps").value)

        configs = resolve_camera_source_configs(
            gz_url=gz_url,
            gz_drone_id=gz_did,
            phone_url=phone_url,
            phone_drone_id=phone_did,
        )

        self.pubs: dict[tuple[int, str], Any] = {}
        self.sources: dict[tuple[int, str], OnDemandFFmpegCameraSource] = {}
        self._demand_lock = threading.Lock()
        self._latest_active: list[tuple[int, str]] = []

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sources_pub = self.node.create_publisher(String, CAMERA_SOURCES_TOPIC, latched_qos)

        configured_meta: list[dict[str, Any]] = []
        for (did, src), url in sorted(configs.items()):
            topic = camera_compressed_topic(did, src)
            worker = OnDemandFFmpegCameraSource(
                drone_id=did,
                source=src,
                camera_url=url,
                on_frame=partial(self._publish_jpeg, did, src),
                on_log=lambda m: self.node.get_logger().info(m),
                max_width=max_w,
                max_height=max_h,
                max_fps=max_fps,
            )
            if not worker.is_url_valid():
                self.node.get_logger().warning(
                    f"Skipping invalid camera URL for drone_{did}/{src}: {redact_url_credentials(url)}"
                )
                continue
            self.pubs[(did, src)] = self.node.create_publisher(CompressedImage, topic, 1)
            self.sources[(did, src)] = worker
            configured_meta.append({
                "drone_id": did,
                "source": src,
                "topic": topic,
                "available": True,
            })
            self.node.get_logger().info(
                f"Camera bridge configured for {topic} from {redact_url_credentials(url)} (waiting for viewer)"
            )

        if not self.sources:
            self.node.get_logger().info(
                f"Camera bridge idle: neither {ENV_GZ_CAMERA_URL} nor {ENV_CAMERA_URL} is set "
                f"(cmd={shlex.quote(ENV_CAMERA_URL)})"
            )

        self.sources_pub.publish(String(data=json.dumps({"sources": configured_meta})))
        self.node.create_subscription(String, CAMERA_STREAMS_TOPIC, self._on_streams_demand, latched_qos)

    def _publish_jpeg(self, drone_id: int, source: str, frame_bytes: bytes) -> None:
        if not self._rclpy.ok():
            return
        pub = self.pubs.get((drone_id, source))
        if pub is None:
            return
        msg = self._CompressedImage()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = f"drone_{drone_id}_camera_{source}"
        msg.format = "jpeg"
        msg.data = frame_bytes
        try:
            pub.publish(msg)
        except Exception:
            pass

    def _on_streams_demand(self, msg: object) -> None:
        active = parse_camera_streams_payload(
            str(getattr(msg, "data", "")),
            max_streams=MAX_ACTIVE_CAMERA_STREAMS,
        )
        with self._demand_lock:
            self._latest_active = list(active)
        for worker in self.sources.values():
            worker.set_active_streams(active)

    def spin_and_close(self) -> None:
        try:
            self._rclpy.spin(self.node)
        finally:
            for worker in self.sources.values():
                worker.shutdown()
            self.node.destroy_node()


def main() -> None:
    """Entry point for on-demand Gazebo and phone camera ROS2 bridge."""
    import rclpy

    rclpy.init()
    bridge = CameraBridgeNode()
    try:
        bridge.spin_and_close()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
