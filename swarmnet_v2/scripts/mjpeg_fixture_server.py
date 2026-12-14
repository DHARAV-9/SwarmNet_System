#!/usr/bin/env python3
"""On-demand animated MJPEG fixture server simulating a phone stream ONLY when clients connect."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import threading
import time
from typing import Any

from PIL import Image, ImageDraw  # type: ignore[import-not-found]


class FixtureState:
    """Thread-safe counter and on-demand synthetic JPEG generator."""

    def __init__(self, width: int = 640, height: int = 480, fps: float = 8.0) -> None:
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._lock = threading.Lock()
        self.active_clients = 0
        self.frames_encoded = 0

    def next_jpeg(self, seq: int) -> bytes:
        img = Image.new("RGB", (self.width, self.height), color=(14, 38, 64))
        draw = ImageDraw.Draw(img)
        # Animated diagonal color bands + sliding box so each frame has rich texture and motion
        band_x = (seq * 23) % self.width
        box_x = 40 + ((seq * 19) % max(40, self.width - 140))
        box_y = 90 + ((seq * 11) % max(40, self.height - 200))
        draw.rectangle([0, 0, self.width, 52], fill=(22, 78, 99))
        draw.line([(band_x, 52), ((band_x + 120) % self.width, self.height)], fill=(34, 211, 238), width=6)
        draw.rectangle([box_x, box_y, box_x + 88, box_y + 88], fill=(245, 158, 11), outline=(255, 255, 255), width=3)
        draw.text((16, 16), f"PHONE STREAM FIXTURE  frame={seq}  {self.width}x{self.height}", fill=(241, 245, 249))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=80)
        with self._lock:
            self.frames_encoded += 1
        return buf.getvalue()

    def client_enter(self) -> None:
        with self._lock:
            self.active_clients += 1

    def client_exit(self) -> None:
        with self._lock:
            self.active_clients = max(0, self.active_clients - 1)

    def health(self) -> dict[str, Any]:
        with self._lock:
            return {
                "ok": True,
                "mode": "fixture",
                "active_clients": self.active_clients,
                "frames_encoded": self.frames_encoded,
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
            }


def make_handler(state: FixtureState) -> type[BaseHTTPRequestHandler]:
    class _Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def do_GET(self) -> None:
            if self.path.startswith("/healthz"):
                body = json.dumps(state.health()).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if not self.path.startswith("/video"):
                self.send_error(HTTPStatus.NOT_FOUND)
                return

            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()

            state.client_enter()
            seq = 0
            period = 1.0 / max(0.5, state.fps)
            try:
                while True:
                    t0 = time.monotonic()
                    seq += 1
                    jpg = state.next_jpeg(seq)
                    part = (
                        b"--frame\r\nContent-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        + jpg
                        + b"\r\n"
                    )
                    self.wfile.write(part)
                    self.wfile.flush()
                    rem = period - (time.monotonic() - t0)
                    if rem > 0.0:
                        time.sleep(rem)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                state.client_exit()

    return _Handler


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=17060)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=8.0)
    args = parser.parse_args()

    state = FixtureState(width=args.width, height=args.height, fps=args.fps)
    ThreadingHTTPServer.allow_reuse_address = True
    ThreadingHTTPServer.daemon_threads = True
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(
        f"PHONE_FIXTURE_READY http://{args.host}:{args.port}/video ({args.width}x{args.height}@{args.fps}fps)",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
