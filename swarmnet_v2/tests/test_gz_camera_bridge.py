"""Unit tests for the on-demand Gazebo camera MJPEG bridge."""

from __future__ import annotations

import io
from pathlib import Path
import sys

import numpy as np
from PIL import Image

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "px4_config" / "scripts"
MASTER_ROOT = Path(__file__).resolve().parents[1] / "swarmnet_ros2" / "swarmnet_master"
sys.path.insert(0, str(SCRIPTS_DIR))
sys.path.insert(0, str(MASTER_ROOT))

from gz_camera_bridge import (  # noqa: E402
    GzCameraHub,
    PIXEL_FORMAT_BGR_INT8,
    PIXEL_FORMAT_L_INT8,
    PIXEL_FORMAT_RGBA_INT8,
    PIXEL_FORMAT_RGB_INT8,
    discover_camera_topic,
    encode_gz_image_to_jpeg,
    fit_dimensions,
)


def test_discover_camera_topic_prefers_hint_and_skips_camera_info() -> None:
    topics = [
        "/world/default/pose/info",
        "/world/default/model/x500_mono_cam_1/link/camera_link/sensor/imager/camera_info",
        "/world/default/model/x500_mono_cam_1/link/camera_link/sensor/imager/image",
        "/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image",
    ]
    assert discover_camera_topic("x500_mono_cam_0", topic_lister=lambda: topics) == (
        "/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image"
    )
    assert discover_camera_topic("", topic_lister=lambda: topics) == (
        "/world/default/model/x500_mono_cam_1/link/camera_link/sensor/imager/image"
    )


def test_fit_dimensions_bounds_within_640x480() -> None:
    assert fit_dimensions(1280, 960, 640, 480) == (640, 480)
    assert fit_dimensions(1280, 720, 640, 480) == (640, 360)
    assert fit_dimensions(320, 240, 640, 480) == (320, 240)


def test_encode_gz_image_formats_and_padding() -> None:
    # RGB with row padding (step > width*3)
    w, h = 1280, 960
    arr = np.zeros((h, w * 3 + 16), dtype=np.uint8)
    arr[:, : w * 3 : 3] = 40
    arr[:, 1 : w * 3 : 3] = 120
    arr[:, 2 : w * 3 : 3] = 200
    jpeg, shape = encode_gz_image_to_jpeg(arr.tobytes(), w, h, w * 3 + 16, PIXEL_FORMAT_RGB_INT8)
    assert shape == (640, 480)
    decoded = Image.open(io.BytesIO(jpeg))
    assert decoded.size == (640, 480)
    px = np.asarray(decoded)
    assert abs(int(px[:, :, 0].mean()) - 40) <= 5
    assert abs(int(px[:, :, 1].mean()) - 120) <= 5
    assert abs(int(px[:, :, 2].mean()) - 200) <= 5

    # BGR swaps channels into RGB
    bgr = np.zeros((16, 16, 3), dtype=np.uint8)
    bgr[:, :, 0] = 220  # B
    bgr[:, :, 2] = 30   # R
    jpeg_bgr, shape_bgr = encode_gz_image_to_jpeg(bgr.tobytes(), 16, 16, 48, PIXEL_FORMAT_BGR_INT8)
    assert shape_bgr == (16, 16)
    dec_bgr = np.asarray(Image.open(io.BytesIO(jpeg_bgr)))
    assert dec_bgr[:, :, 0].mean() < 50
    assert dec_bgr[:, :, 2].mean() > 190

    # RGBA and grayscale convert cleanly
    rgba = np.full((16, 16, 4), 180, dtype=np.uint8)
    jpeg_rgba, _ = encode_gz_image_to_jpeg(rgba.tobytes(), 16, 16, 64, PIXEL_FORMAT_RGBA_INT8)
    assert Image.open(io.BytesIO(jpeg_rgba)).mode == "RGB"
    gray = np.full((16, 16), 95, dtype=np.uint8)
    jpeg_gray, _ = encode_gz_image_to_jpeg(gray.tobytes(), 16, 16, 16, PIXEL_FORMAT_L_INT8)
    assert Image.open(io.BytesIO(jpeg_gray)).mode == "RGB"


def test_hub_on_demand_subscribe_and_fps_cap(monkeypatch) -> None:
    events: list[str] = []

    class FakeNode:
        def subscribe(self, _msg_cls, topic, cb):
            events.append(f"sub:{topic}")
            self.cb = cb
            return True

        def unsubscribe(self, topic):
            events.append(f"unsub:{topic}")

    class FakeTransport:
        Node = FakeNode

    class FakeImage:
        def __init__(self, val: int) -> None:
            self.width = 640
            self.height = 480
            self.step = 640 * 3
            self.pixel_format_type = PIXEL_FORMAT_RGB_INT8
            self.data = bytes([val]) * (640 * 480 * 3)

    class FakeImagePb:
        Image = FakeImage

    hub = GzCameraHub(topic="/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image", max_fps=10.0)
    monkeypatch.setattr(hub, "_load_gz_modules", lambda: (FakeTransport, FakeImagePb))

    assert hub.status()["subscribed"] is False
    hub.acquire_viewer()
    assert hub.status()["subscribed"] is True
    assert hub.status()["active_clients"] == 1

    # Two back-to-back frames within 100 ms should encode at most once due to 10 fps cap
    hub._on_gz_image(FakeImage(100))
    hub._on_gz_image(FakeImage(150))
    assert hub.status()["frames_received"] == 2
    assert hub.status()["frames_encoded"] == 1

    hub.release_viewer()
    assert hub.status()["subscribed"] is False
    assert hub.status()["active_clients"] == 0
    assert events == [
        "sub:/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image",
        "unsub:/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image",
    ]


def test_drone_spawn_camera_env_and_truth_pattern(monkeypatch) -> None:
    import types
    import drone_spawn  # noqa: E402

    fake_gz = types.ModuleType("gz")
    fake_msgs = types.ModuleType("gz.msgs10")
    fake_msgs.pose_v_pb2 = object()
    fake_msgs.world_stats_pb2 = object()
    fake_transport = types.ModuleType("gz.transport13")
    fake_transport.Node = object
    fake_gz.msgs10 = fake_msgs
    fake_gz.transport13 = fake_transport
    monkeypatch.setitem(sys.modules, "gz", fake_gz)
    monkeypatch.setitem(sys.modules, "gz.msgs10", fake_msgs)
    monkeypatch.setitem(sys.modules, "gz.transport13", fake_transport)
    import gz_truth_streamer  # noqa: E402

    fleet = drone_spawn.build_instances(3, 2, 2.5, 2.0)
    env0, _ = drone_spawn.px4_command(Path("/tmp/runs"), fleet[0], camera_drone_id=1)
    env1, _ = drone_spawn.px4_command(Path("/tmp/runs"), fleet[1], camera_drone_id=1)
    assert env0["PX4_SYS_AUTOSTART"] == "4010"
    assert env0["PX4_SIM_MODEL"] == "gz_x500_mono_cam"
    assert env1["PX4_SYS_AUTOSTART"] == "4001"
    assert env1["PX4_SIM_MODEL"] == "gz_x500"

    assert gz_truth_streamer.MODEL_PATTERN.match("x500_mono_cam_0").group(1) == "0"
    assert gz_truth_streamer.MODEL_PATTERN.match("x500_1").group(1) == "1"

