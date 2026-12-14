"""Unit tests for camera_bridge_node and single-active-stream CameraStreamHub constraints."""

from __future__ import annotations

import io
from pathlib import Path
import py_compile
import sys
import time

import pytest


MASTER_ROOT = Path(__file__).resolve().parent.parent / "swarmnet_ros2" / "swarmnet_master"
if str(MASTER_ROOT) not in sys.path:
    sys.path.insert(0, str(MASTER_ROOT))

from swarmnet_master.camera_bridge_node import (  # noqa: E402
    DEFAULT_MAX_FPS,
    DEFAULT_MAX_HEIGHT,
    DEFAULT_MAX_WIDTH,
    OnDemandFFmpegCameraSource,
    build_ffmpeg_cmd,
    camera_compressed_topic,
    capture_mjpeg_stream,
    ensure_jpeg_bounds,
    extract_jpeg_frames,
    parse_jpeg_dimensions,
    redact_url_credentials,
    validate_camera_url,
)
from swarmnet_master.map_ui_node import CameraStreamHub  # noqa: E402


def _make_sof0_jpeg(width: int, height: int, payload: bytes = b"px") -> bytes:
    sof0 = (
        b"\xff\xc0\x00\x0b\x08"
        + height.to_bytes(2, "big")
        + width.to_bytes(2, "big")
        + b"\x01\x01\x11\x00"
    )
    return b"\xff\xd8" + sof0 + payload + b"\xff\xd9"


def test_camera_bridge_compiles_cleanly() -> None:
    """Verify camera_bridge_node.py compiles cleanly."""
    py_compile.compile(str(MASTER_ROOT / "swarmnet_master" / "camera_bridge_node.py"), doraise=True)


def test_url_validation_and_redaction() -> None:
    """Reject unsupported URL schemes and redact user:pass credentials cleanly."""
    assert camera_compressed_topic(2) == "/drone_2/camera/image_raw/compressed"
    with pytest.raises(ValueError):
        camera_compressed_topic(0)

    assert validate_camera_url("http://192.168.1.50:8080/video") == "http://192.168.1.50:8080/video"
    assert validate_camera_url("rtsp://user:secret@192.168.1.50:554/live").startswith("rtsp://")
    assert "secret" not in redact_url_credentials("rtsp://user:secret@192.168.1.50:554/live")
    assert "user" not in redact_url_credentials("rtsp://user:secret@192.168.1.50:554/live")

    for bad in ("", "file:///tmp/x", "ftp://1.2.3.4/a", "http:///missing_host"):
        with pytest.raises(ValueError):
            validate_camera_url(bad)


def test_build_ffmpeg_cmd_mjpeg_and_rtsp_bounds() -> None:
    """Verify ffmpeg command enforces <= 640x480 and <= 10 fps for both HTTP MJPEG and RTSP."""
    http_cmd = build_ffmpeg_cmd("http://phone:8080/video")
    assert "-rtsp_transport" not in http_cmd
    vf_http = http_cmd[http_cmd.index("-vf") + 1]
    assert f"fps={DEFAULT_MAX_FPS:g}" in vf_http
    assert f"min({DEFAULT_MAX_WIDTH},iw)" in vf_http
    assert f"min({DEFAULT_MAX_HEIGHT},ih)" in vf_http

    rtsp_cmd = build_ffmpeg_cmd("rtsp://10.0.0.5:554/h264")
    assert "-rtsp_transport" in rtsp_cmd and "tcp" in rtsp_cmd
    assert "-stimeout" in rtsp_cmd
    assert "-f" in rtsp_cmd and "image2pipe" in rtsp_cmd


def test_jpeg_frame_extraction_and_dimension_parser() -> None:
    """Extract concatenated/partial SOI..EOI frames and parse JPEG dimensions accurately."""
    f1 = _make_sof0_jpeg(640, 480, b"AAA")
    f2 = _make_sof0_jpeg(320, 240, b"BBB")
    buf = bytearray(b"junk" + f1 + f2[:10])
    out1 = extract_jpeg_frames(buf)
    assert out1 == [f1]
    assert parse_jpeg_dimensions(out1[0]) == (640, 480)
    buf.extend(f2[10:])
    out2 = extract_jpeg_frames(buf)
    assert out2 == [f2]
    assert parse_jpeg_dimensions(out2[0]) == (320, 240)
    assert len(buf) == 0


def test_ensure_jpeg_bounds_downscales_oversized_frames() -> None:
    """Oversized frames (>640x480) must be scaled cleanly while maintaining aspect ratio."""
    from PIL import Image

    img = Image.new("RGB", (1280, 720), color=(40, 120, 210))
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=85)
    raw = buf.getvalue()
    assert parse_jpeg_dimensions(raw) == (1280, 720)

    bounded, dims = ensure_jpeg_bounds(raw, max_width=640, max_height=480)
    assert dims is not None
    assert dims[0] <= 640 and dims[1] <= 480
    assert dims == (640, 360)
    assert parse_jpeg_dimensions(bounded) == (640, 360)

    # Already compliant frames bypass re-encoding untouched
    same, same_dims = ensure_jpeg_bounds(bounded, max_width=640, max_height=480)
    assert same == bounded
    assert same_dims == (640, 360)


class _FakeProc:
    def __init__(self, stream_bytes: bytes) -> None:
        self.stdout = io.BytesIO(stream_bytes)
        self.terminated = False

    def poll(self) -> int | None:
        return 0 if self.terminated else None

    def terminate(self) -> None:
        self.terminated = True

    def kill(self) -> None:
        self.terminated = True

    def wait(self, timeout: float | None = None) -> int:
        self.terminated = True
        return 0


def test_on_demand_camera_source_encodes_only_when_matching_demand() -> None:
    """ffmpeg worker must NOT start until demand == drone_id, and must stop on demand 0 or mismatch."""
    f1 = _make_sof0_jpeg(640, 480, b"1")
    f2 = _make_sof0_jpeg(640, 480, b"2")
    created: list[_FakeProc] = []

    def fake_popen(_cmd, **_kwargs) -> _FakeProc:
        # Hold open briefly after emitting two frames so worker stays alive until demand drops
        p = _FakeProc(f1 + f2)
        created.append(p)
        return p

    emitted: list[bytes] = []
    src = OnDemandFFmpegCameraSource(
        drone_id=1,
        camera_url="http://phone.local:8080/video",
        on_frame=emitted.append,
        popen_fn=fake_popen,
    )
    assert src.ffmpeg_starts == 0
    assert src.worker_running() is False

    # Demand for another drone (2) leaves drone 1 worker completely idle
    src.set_demand(2)
    time.sleep(0.05)
    assert src.ffmpeg_starts == 0
    assert len(emitted) == 0

    # Demand for drone 1 starts worker and emits frames (throttled to <= 10 fps)
    src.set_demand(1)
    deadline = time.monotonic() + 2.0
    while src.frames_emitted < 1 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert src.ffmpeg_starts >= 1
    assert src.frames_emitted >= 1

    # Dropping demand to 0 terminates worker promptly
    src.set_demand(0)
    time.sleep(0.05)
    assert src.worker_running() is False
    assert all(p.terminated for p in created)
    src.shutdown()


def test_camera_stream_hub_enforces_single_viewer_and_fps_limit() -> None:
    """New viewer preempts prior viewer, 0 viewers drops frames, and delivery is capped <= 10 fps."""
    demands: list[int] = []
    hub = CameraStreamHub(5, on_demand_changed=demands.append, max_fps=10.0)
    jpg = _make_sof0_jpeg(320, 240)

    # Idle -> drops without storing
    assert hub.push_frame(1, jpg) is False
    assert hub.status_snapshot()["active_streams"] == 0

    t1 = hub.acquire_viewer(1)
    assert demands[-1] == 1
    assert hub.push_frame(2, jpg) is False  # only drone 1 has viewer
    assert hub.push_frame(1, jpg) is True

    active, seq1, out1 = hub.wait_next_frame(t1, 0, timeout_s=0.2)
    assert active is True and out1 == jpg

    # Second burst immediately after is paced by min_interval_s (~0.1s for 10 fps)
    t_push = time.monotonic()
    assert hub.push_frame(1, jpg) is True
    active, _seq2, out2 = hub.wait_next_frame(t1, seq1, timeout_s=0.3)
    elapsed = time.monotonic() - t_push
    assert active is True and out2 == jpg and elapsed >= 0.085

    # Opening viewer on drone 3 preempts t1 immediately while keeping active_streams == 1
    t2 = hub.acquire_viewer(3)
    assert demands[-1] == 3
    assert hub.status_snapshot()["active_streams"] == 1
    still_active_1, _, _ = hub.wait_next_frame(t1, seq1, timeout_s=0.2)
    assert still_active_1 is False

    # Releasing old t1 must NOT cancel active t2
    hub.release_viewer(t1)
    assert hub.status_snapshot()["active_drone_id"] == 3
    hub.release_viewer(t2)
    assert demands[-1] == 0
    assert hub.status_snapshot()["active_streams"] == 0


def test_capture_mjpeg_stream_timeouts_reconnect_and_ttff() -> None:
    """First-frame uses 15s timeout, switches socket to 2s after frame 1, and reconnects cleanly."""
    jpg = _make_sof0_jpeg(640, 480)
    mjpeg_chunk = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
    opened_timeouts: list[float] = []
    closed_resps: list[int] = []
    sock_timeouts: list[float] = []

    class FakeSock:
        def settimeout(self, t: float) -> None:
            sock_timeouts.append(t)

        def shutdown(self, _how: int) -> None:
            pass

    class FakeRaw:
        _sock = FakeSock()

    class FakeFp:
        raw = FakeRaw()

    class FakeResp:
        def __init__(self, idx: int, chunks: list[bytes | Exception]) -> None:
            self.idx = idx
            self.status = 200
            self.headers = {"Content-Type": "multipart/x-mixed-replace; boundary=frame"}
            self.fp = FakeFp()
            self._chunks = list(chunks)

        def read1(self, _n: int) -> bytes:
            if not self._chunks:
                time.sleep(0.05)
                return b""
            nxt = self._chunks.pop(0)
            if isinstance(nxt, Exception):
                raise nxt
            return nxt

        def close(self) -> None:
            closed_resps.append(self.idx)

    # Attempt 1: times out waiting for first frame; Attempt 2: yields frame 1 then times out per-read; Attempt 3: yields frame 2
    plans: list[list[bytes | Exception]] = [
        [TimeoutError("first-frame timeout")],
        [mjpeg_chunk, TimeoutError("per-read timeout")],
        [mjpeg_chunk, mjpeg_chunk],
    ]

    def fake_urlopen(req, timeout: float = 0.0):
        opened_timeouts.append(timeout)
        idx = len(opened_timeouts)
        plan = plans[idx - 1] if idx - 1 < len(plans) else [mjpeg_chunk]
        return FakeResp(idx, plan)

    out = capture_mjpeg_stream(
        "http://127.0.0.1:18080/api/camera/stream?id=1",
        duration_s=0.35,
        first_frame_timeout_s=15.0,
        per_read_timeout_s=2.0,
        urlopen_fn=fake_urlopen,
        decode_fn=lambda _b: (640, 480, 18.5, 190.0, 10.0, 250.0),
    )
    assert opened_timeouts[0] == 15.0
    assert opened_timeouts[1] == 15.0
    assert opened_timeouts[2] == 2.0
    assert 2.0 in sock_timeouts
    assert out["stream_timeouts"] >= 2
    assert out["stream_reconnects"] >= 2
    assert out["time_to_first_frame_s"] is not None and out["time_to_first_frame_s"] > 0.0
    assert len(out["http_frame_times"]) >= 3
    assert set(closed_resps) >= {1, 2}
