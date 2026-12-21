"""Unit tests for camera_bridge_node dual-source topics and 2-stream CameraStreamHub constraints."""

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
    format_camera_streams_payload,
    parse_camera_streams_payload,
    parse_jpeg_dimensions,
    redact_url_credentials,
    resolve_camera_source_configs,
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
    """Reject unsupported URL schemes/sources, enforce gz/phone topics, and redact credentials cleanly."""
    assert camera_compressed_topic(2, "gz") == "/drone_2/camera/gz/image_raw/compressed"
    assert camera_compressed_topic(2, "phone") == "/drone_2/camera/phone/image_raw/compressed"
    with pytest.raises(ValueError):
        camera_compressed_topic(0, "gz")
    with pytest.raises(ValueError):
        camera_compressed_topic(1, "thermal")

    assert validate_camera_url("http://192.168.1.50:8080/video") == "http://192.168.1.50:8080/video"
    assert validate_camera_url("rtsp://user:secret@192.168.1.50:554/live").startswith("rtsp://")
    assert "secret" not in redact_url_credentials("rtsp://user:secret@192.168.1.50:554/live")
    assert "user" not in redact_url_credentials("rtsp://user:secret@192.168.1.50:554/live")

    for bad in ("", "file:///tmp/x", "ftp://1.2.3.4/a", "http:///missing_host"):
        with pytest.raises(ValueError):
            validate_camera_url(bad)


def test_camera_streams_payload_and_source_config_resolution() -> None:
    """Serialize/parse active stream lists up to max_streams and resolve gz+phone configs independently."""
    payload = format_camera_streams_payload([(1, "gz"), (1, "phone"), (1, "gz"), (2, "gz")])
    parsed = parse_camera_streams_payload(payload, max_streams=2)
    assert parsed == [(1, "gz"), (1, "phone")]
    assert parse_camera_streams_payload("not-json") == []
    assert parse_camera_streams_payload('{"active": [{"drone_id": 0, "source": "gz"}, {"drone_id": 2, "source": "bad"}]}') == []

    cfg = resolve_camera_source_configs(
        env={
            "SWARM_GZ_CAMERA_URL": "http://px4_sitl:17050/video",
            "SWARM_GZ_CAMERA_DRONE_ID": "1",
            "SWARM_PHONE_CAMERA_URL": "http://127.0.0.1:17060/video",
            "SWARM_PHONE_CAMERA_DRONE_ID": "2",
        }
    )
    assert cfg == {
        (1, "gz"): "http://px4_sitl:17050/video",
        (2, "phone"): "http://127.0.0.1:17060/video",
    }


def test_build_ffmpeg_cmd_mjpeg_and_rtsp_bounds() -> None:
    """Verify ffmpeg command preserves low-rate HTTP MJPEG frames via passthrough while bounding RTSP fps & size."""
    http_cmd = build_ffmpeg_cmd("http://phone:8080/video")
    assert "-rtsp_transport" not in http_cmd
    vf_http = http_cmd[http_cmd.index("-vf") + 1]
    assert "fps=" not in vf_http
    assert "-vsync" in http_cmd and http_cmd[http_cmd.index("-vsync") + 1] == "passthrough"
    assert f"min({DEFAULT_MAX_WIDTH},iw)" in vf_http
    assert f"min({DEFAULT_MAX_HEIGHT},ih)" in vf_http

    rtsp_cmd = build_ffmpeg_cmd("rtsp://10.0.0.5:554/h264")
    vf_rtsp = rtsp_cmd[rtsp_cmd.index("-vf") + 1]
    assert f"fps={DEFAULT_MAX_FPS:g}" in vf_rtsp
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


def test_on_demand_camera_sources_encode_only_when_matching_demand() -> None:
    """gz and phone ffmpeg workers stay idle at 0 streams and activate independently on demand."""
    f1 = _make_sof0_jpeg(640, 480, b"1")
    f2 = _make_sof0_jpeg(640, 480, b"2")
    gz_procs: list[_FakeProc] = []
    phone_procs: list[_FakeProc] = []

    class _BlockingProc(_FakeProc):
        def __init__(self, stream_bytes: bytes) -> None:
            super().__init__(stream_bytes)
            import threading

            self._ev = threading.Event()

        class _SlowStream:
            def __init__(self, initial: bytes, ev) -> None:
                self._buf = initial
                self._ev = ev

            def read(self, n: int) -> bytes:
                if self._buf:
                    chunk, self._buf = self._buf[:n], self._buf[n:]
                    return chunk
                self._ev.wait(timeout=0.5)
                return b""

        def terminate(self) -> None:
            super().terminate()
            self._ev.set()

        def kill(self) -> None:
            super().kill()
            self._ev.set()

    def make_blocking_proc(store: list[_FakeProc]):
        def fake_popen(_cmd, **_kwargs) -> _FakeProc:
            p = _BlockingProc(f1 + f2)
            p.stdout = _BlockingProc._SlowStream(f1 + f2, p._ev)  # type: ignore[assignment]
            store.append(p)
            return p

        return fake_popen

    gz_frames: list[bytes] = []
    phone_frames: list[bytes] = []
    gz_src = OnDemandFFmpegCameraSource(
        drone_id=1,
        source="gz",
        camera_url="http://px4_sitl:17050/video",
        on_frame=gz_frames.append,
        popen_fn=make_blocking_proc(gz_procs),
    )
    phone_src = OnDemandFFmpegCameraSource(
        drone_id=1,
        source="phone",
        camera_url="http://phone.local:8080/video",
        on_frame=phone_frames.append,
        popen_fn=make_blocking_proc(phone_procs),
    )

    assert gz_src.ffmpeg_starts == 0 and phone_src.ffmpeg_starts == 0
    assert gz_src.worker_running() is False and phone_src.worker_running() is False

    # Demand for unrelated drone leaves both workers completely idle
    gz_src.set_active_streams([(2, "gz")])
    phone_src.set_active_streams([(2, "gz")])
    time.sleep(0.05)
    assert gz_src.ffmpeg_starts == 0 and phone_src.ffmpeg_starts == 0

    # Demand ONLY gz -> gz starts, phone remains idle
    gz_src.set_active_streams([(1, "gz")])
    phone_src.set_active_streams([(1, "gz")])
    deadline = time.monotonic() + 2.0
    while gz_src.frames_emitted < 1 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert gz_src.ffmpeg_starts >= 1 and phone_src.ffmpeg_starts == 0

    # Demand BOTH gz and phone -> both run simultaneously
    both = [(1, "gz"), (1, "phone")]
    gz_src.set_active_streams(both)
    phone_src.set_active_streams(both)
    deadline = time.monotonic() + 2.0
    while phone_src.frames_emitted < 1 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert gz_src.worker_running() is True and phone_src.worker_running() is True

    # Drop gz while phone remains wanted
    gz_src.set_active_streams([(1, "phone")])
    phone_src.set_active_streams([(1, "phone")])
    time.sleep(0.05)
    assert gz_src.worker_running() is False and all(p.terminated for p in gz_procs)
    assert phone_src.worker_running() is True

    # Drop all -> phone stops promptly too
    gz_src.set_active_streams([])
    phone_src.set_active_streams([])
    time.sleep(0.05)
    assert phone_src.worker_running() is False and all(p.terminated for p in phone_procs)
    gz_src.shutdown()
    phone_src.shutdown()


def test_camera_stream_hub_enforces_max_two_streams_and_independent_fps() -> None:
    """Hub allows up to 2 simultaneous streams, paces independently <= 10 fps, and drops at 0 viewers."""
    demands: list[list[tuple[int, str]]] = []
    hub = CameraStreamHub(5, on_demand_changed=demands.append, max_fps=10.0, max_streams=2)
    jpg_gz = _make_sof0_jpeg(640, 480, b"gz")
    jpg_phone = _make_sof0_jpeg(320, 240, b"ph")

    # 0 viewers -> drops both sources cleanly
    assert hub.push_frame(1, jpg_gz, source="gz") is False
    assert hub.push_frame(1, jpg_phone, source="phone") is False
    assert hub.status_snapshot()["active_streams"] == 0

    # Acquire Slot 0 (gz) + Slot 1 (phone) concurrently
    t_gz = hub.acquire_viewer(1, source="gz", slot=0)
    assert demands[-1] == [(1, "gz")]
    t_ph = hub.acquire_viewer(1, source="phone", slot=1)
    assert demands[-1] == [(1, "gz"), (1, "phone")]
    assert hub.status_snapshot()["active_streams"] == 2
    assert hub.push_frame(2, jpg_gz, source="gz") is False  # drone 2 unsubscribed

    assert hub.push_frame(1, jpg_gz, source="gz") is True
    assert hub.push_frame(1, jpg_phone, source="phone") is True

    a_gz, seq_gz, out_gz = hub.wait_next_frame(t_gz, 0, timeout_s=0.2)
    a_ph, seq_ph, out_ph = hub.wait_next_frame(t_ph, 0, timeout_s=0.2)
    assert a_gz and out_gz == jpg_gz
    assert a_ph and out_ph == jpg_phone

    # Burst on gz is paced (~0.1 s at 10 fps) without blocking phone
    t_push = time.monotonic()
    assert hub.push_frame(1, jpg_gz, source="gz") is True
    a_gz2, seq_gz2, out_gz2 = hub.wait_next_frame(t_gz, seq_gz, timeout_s=0.3)
    elapsed = time.monotonic() - t_push
    assert a_gz2 and out_gz2 == jpg_gz and elapsed >= 0.085 and seq_gz2 > seq_gz

    # Preempting slot=0 replaces ONLY slot=0 while keeping slot=1 active
    t_gz_d2 = hub.acquire_viewer(2, source="gz", slot=0)
    assert demands[-1] == [(1, "phone"), (2, "gz")]
    still_old_gz, _, _ = hub.wait_next_frame(t_gz, seq_gz2, timeout_s=0.2)
    assert still_old_gz is False
    hub.release_viewer(t_gz)  # old token release must not disturb slot 0 replacement

    # Opening a 3rd auto viewer evicts oldest (slot 1 phone) to enforce <= 2 streams strictly
    t_third = hub.acquire_viewer(3, source="phone")
    assert hub.status_snapshot()["active_streams"] == 2
    still_ph, _, _ = hub.wait_next_frame(t_ph, seq_ph, timeout_s=0.2)
    assert still_ph is False

    # Stop slot 0 leaves only (3, phone), then release all returns demand=[]
    assert hub.stop_slot(0) is True
    assert demands[-1] == [(3, "phone")]
    hub.release_viewer(t_gz_d2)
    hub.release_viewer(t_third)
    assert demands[-1] == []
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
