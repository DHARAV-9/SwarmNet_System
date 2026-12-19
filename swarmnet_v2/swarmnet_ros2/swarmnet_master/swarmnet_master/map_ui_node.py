#!/usr/bin/env python3
"""Leaflet Map UI HTTP server running inside ros2_nodes container."""

from __future__ import annotations

from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from math import isfinite
import os
from pathlib import Path
import queue
import threading
import time
from typing import Any, Callable, Protocol
import urllib.parse
import uuid

from swarmnet_master.camera_bridge_node import (
    CAMERA_SOURCES_TOPIC,
    CAMERA_STREAMS_TOPIC,
    DEFAULT_MAX_FPS,
    DEFAULT_MAX_HEIGHT,
    DEFAULT_MAX_WIDTH,
    MAX_ACTIVE_CAMERA_STREAMS,
    VALID_CAMERA_SOURCES,
    camera_compressed_topic,
    ensure_jpeg_bounds,
    format_camera_streams_payload,
    normalize_camera_source,
)
from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    MIN_SPACING_M,
    WARN_SPACING_BELOW_M,
    preset_slots,
)
from swarmnet_master.geo import WorldGeoReference, format_geodesic_readout, geodesic_distance_and_bearing
from swarmnet_master.mission_guard import (
    GeofenceConfig,
    WORLD_GROUND_HALF_EXTENT_M,
    check_relocation_allowed,
    check_route_geofence,
)
from swarmnet_master.nofly_planner import (
    DEFAULT_NOFLY_MARGIN_M,
    MAX_NOFLY_ZONES,
    NoFlyZone,
    VIRTUAL_NOFLY_NOTE,
    formation_bounding_radius_m,
    plan_around_nofly_zones,
)
from swarmnet_master.offline_tiles import render_offline_grid_tile_png
from swarmnet_master.osm_buildings import (
    DEFAULT_BUILDING_RADIUS_M,
    OSM_ODBL_ATTRIBUTION,
    load_buildings_for_location,
    serialize_buildings_payload,
)
from swarmnet_master.virtual_leader import VirtualLeaderConfig, build_route_plan

DEFAULT_PORT = 8080
DEFAULT_HOST = "0.0.0.0"
DEFAULT_MAP_CENTER = (47.39797106, 8.54616374)
DEFAULT_EVIDENCE_DIR = Path("/evidence")
SIM_HEARTBEAT_FILENAME = ".sim_manager_heartbeat.json"
RELOCATE_REQUEST_FILENAME = ".relocate_request.json"
RELOCATE_STATUS_FILENAME = ".relocate_status.json"
FLAT_GROUND_NOTE = (
    f"Gazebo uses a flat local ground plane (+-{WORLD_GROUND_HALF_EXTENT_M:.0f}m) centered at active home."
)
_STATIC_CONTENT_TYPES = {
    ".css": "text/css; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".png": "image/png",
    "": "text/plain; charset=utf-8",
}


def resolve_static_dir() -> Path:
    """Locate vendored static/ assets from package source or colcon share dir."""
    local = (Path(__file__).resolve().parent / "static").resolve()
    if (local / "leaflet" / "leaflet.js").is_file():
        return local
    try:
        from ament_index_python.packages import get_package_share_directory

        share = (Path(get_package_share_directory("swarmnet_master")) / "static").resolve()
        if (share / "leaflet" / "leaflet.js").is_file():
            return share
    except Exception:
        pass
    return local
PRESET_NAMES = {0: "grid", 1: "v", 2: "circle", 3: "line", 4: "column"}
DOUBLE_PARAM_NAMES = frozenset({
    "spacing_m",
    "altitude_m",
    "min_separation_m",
    "max_speed_mps",
    "target_speed_mps",
    "leader_max_speed_mps",
    "lead_max_speed_mps",
    "recommended_safe_max_speed_mps",
    "geofence_radius_m",
    "geofence_center_lat",
    "geofence_center_lon",
    "nofly_safety_margin_m",
    "mission_goal_x",
    "mission_goal_y",
    "hit_drone_radius_m",
    "hit_collision_distance_m",
    "corridor_min_single_file_m",
    "corridor_squeeze_speed_scale",
})


@dataclass
class _ViewerEntry:
    token: int
    slot: str
    drone_id: int
    source: str
    order: int
    last_sent_mono: float = 0.0


class CameraStreamHub:
    """Up-to-two-stream MJPEG relay (max 640x480, max 10 fps) with demand callbacks."""

    def __init__(
        self,
        n_drones: int,
        *,
        on_demand_changed: Callable[[list[tuple[int, str]]], None] | None = None,
        max_width: int = DEFAULT_MAX_WIDTH,
        max_height: int = DEFAULT_MAX_HEIGHT,
        max_fps: float = DEFAULT_MAX_FPS,
        max_streams: int = MAX_ACTIVE_CAMERA_STREAMS,
    ) -> None:
        self.n_drones = int(n_drones)
        self._on_demand_changed = on_demand_changed
        self.max_width = int(max_width)
        self.max_height = int(max_height)
        self.max_fps = float(max_fps)
        self.max_streams = max(1, int(max_streams))
        self._min_interval_s = 1.0 / max(0.5, self.max_fps)

        self._cond = threading.Condition()
        self._next_token = 0
        self._order_seq = 0
        self._viewers: dict[int, _ViewerEntry] = {}
        self._latest_frames: dict[
            tuple[int, str],
            tuple[int, float, float | None, bytes, tuple[int, int] | None, float],
        ] = {}
        self._seq_counters: dict[tuple[int, str], int] = {}
        self._configured_sources: list[dict[str, Any]] = []
        self._sources_received: bool = False
        self._streamed_frames = 0
        self._closed = False

    def _active_keys_locked(self) -> list[tuple[int, str]]:
        return sorted({(v.drone_id, v.source) for v in self._viewers.values()})

    def set_configured_sources(self, sources: list[dict[str, Any]]) -> None:
        with self._cond:
            self._configured_sources = list(sources)
            self._sources_received = True

    def acquire_viewer(
        self,
        drone_id: int,
        source: str = "gz",
        *,
        slot: str | int | None = None,
    ) -> int:
        did = int(drone_id)
        if not 1 <= did <= self.n_drones:
            raise ValueError(f"camera drone_id must be in [1, {self.n_drones}], got {did}")
        src = normalize_camera_source(source)
        slot_str = "" if slot is None else str(slot).strip()

        with self._cond:
            old_active = self._active_keys_locked()
            self._next_token += 1
            tok = self._next_token
            self._order_seq += 1
            slot_key = f"slot:{slot_str}" if slot_str else f"auto:{tok}"

            if slot_str:
                for old_tok in [t for t, v in self._viewers.items() if v.slot == slot_key]:
                    self._viewers.pop(old_tok, None)

            while len(self._viewers) >= self.max_streams:
                oldest_tok = min(self._viewers, key=lambda t: self._viewers[t].order)
                self._viewers.pop(oldest_tok, None)

            self._viewers[tok] = _ViewerEntry(
                token=tok,
                slot=slot_key,
                drone_id=did,
                source=src,
                order=self._order_seq,
            )
            new_active = self._active_keys_locked()
            cb = self._on_demand_changed
            self._cond.notify_all()
        if cb is not None and new_active != old_active:
            cb(new_active)
        return tok

    def release_viewer(self, token: int) -> None:
        cb: Callable[[list[tuple[int, str]]], None] | None = None
        new_active: list[tuple[int, str]] | None = None
        with self._cond:
            if token not in self._viewers:
                return
            old_active = self._active_keys_locked()
            self._viewers.pop(token, None)
            cand = self._active_keys_locked()
            if cand != old_active:
                cb = self._on_demand_changed
                new_active = cand
            self._cond.notify_all()
        if cb is not None and new_active is not None:
            cb(new_active)

    def stop_slot(self, slot: str | int) -> bool:
        slot_key = f"slot:{str(slot).strip()}"
        cb: Callable[[list[tuple[int, str]]], None] | None = None
        new_active: list[tuple[int, str]] | None = None
        removed = False
        with self._cond:
            old_active = self._active_keys_locked()
            for tok in [t for t, v in self._viewers.items() if v.slot == slot_key]:
                self._viewers.pop(tok, None)
                removed = True
            if removed:
                cand = self._active_keys_locked()
                if cand != old_active:
                    cb = self._on_demand_changed
                    new_active = cand
                self._cond.notify_all()
        if cb is not None and new_active is not None:
            cb(new_active)
        return removed

    def stop_all(self) -> None:
        cb: Callable[[list[tuple[int, str]]], None] | None = None
        cleared = False
        with self._cond:
            old_active = self._active_keys_locked()
            if self._viewers:
                self._viewers.clear()
                cleared = bool(old_active)
                cb = self._on_demand_changed
                self._cond.notify_all()
        if cleared and cb is not None:
            cb([])

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._viewers.clear()
            cb = self._on_demand_changed
            self._cond.notify_all()
        if cb is not None:
            cb([])

    def push_frame(
        self,
        drone_id: int,
        raw_bytes: bytes,
        *,
        source: str = "gz",
        source_stamp_s: float | None = None,
        now_mono: float | None = None,
    ) -> bool:
        """Accept frame only when a browser viewer is actively subscribed to (drone_id, source)."""
        did = int(drone_id)
        src = normalize_camera_source(source)
        key = (did, src)
        with self._cond:
            if self._closed or not any((v.drone_id, v.source) == key for v in self._viewers.values()):
                return False
        bounded, dims = ensure_jpeg_bounds(
            raw_bytes,
            max_width=self.max_width,
            max_height=self.max_height,
        )
        t_now = time.monotonic() if now_mono is None else float(now_mono)
        with self._cond:
            if self._closed or not any((v.drone_id, v.source) == key for v in self._viewers.values()):
                return False
            prev = self._latest_frames.get(key)
            fps_ema = 0.0
            if prev is not None:
                dt = max(1e-3, t_now - prev[1])
                inst_fps = min(60.0, 1.0 / dt)
                fps_ema = inst_fps if prev[5] <= 0.0 else (0.7 * prev[5] + 0.3 * inst_fps)
            seq = self._seq_counters.get(key, 0) + 1
            self._seq_counters[key] = seq
            self._latest_frames[key] = (seq, t_now, source_stamp_s, bounded, dims, fps_ema)
            self._cond.notify_all()
        return True

    def wait_next_frame(self, token: int, last_seq: int, timeout_s: float = 0.25) -> tuple[bool, int, bytes | None]:
        """Block cleanly until next frame for token arrives (paced <= max_fps per viewer) or viewer is preempted."""
        deadline = time.monotonic() + max(0.01, timeout_s)
        with self._cond:
            while True:
                viewer = self._viewers.get(token)
                if self._closed or viewer is None:
                    return False, last_seq, None
                key = (viewer.drone_id, viewer.source)
                entry = self._latest_frames.get(key)
                if entry is not None and entry[0] > last_seq:
                    now = time.monotonic()
                    pace_wait = (viewer.last_sent_mono + self._min_interval_s) - now
                    if pace_wait > 0.0:
                        rem = min(pace_wait, max(0.005, deadline - now))
                        if now >= deadline:
                            return True, last_seq, None
                        self._cond.wait(timeout=rem)
                        continue
                    viewer.last_sent_mono = now
                    self._streamed_frames += 1
                    return True, entry[0], entry[3]
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return True, last_seq, None
                self._cond.wait(timeout=rem)

    def status_snapshot(self, now_mono: float | None = None) -> dict[str, Any]:
        t_now = time.monotonic() if now_mono is None else float(now_mono)
        with self._cond:
            active_keys = self._active_keys_locked()
            active_slots = [
                {
                    "slot": v.slot,
                    "drone_id": v.drone_id,
                    "source": v.source,
                    "topic": camera_compressed_topic(v.drone_id, v.source),
                }
                for v in sorted(self._viewers.values(), key=lambda item: item.order)
            ]
            sources: dict[str, dict[str, Any]] = {}
            for (did, src), (seq, ts, stamp_s, _jpg, dims, fps_ema) in sorted(self._latest_frames.items()):
                sources[f"{did}:{src}"] = {
                    "drone_id": did,
                    "source": src,
                    "topic": camera_compressed_topic(did, src),
                    "seq": seq,
                    "age_s": round(max(0.0, t_now - ts), 3),
                    "fps": round(fps_ema, 2),
                    "width": dims[0] if dims else None,
                    "height": dims[1] if dims else None,
                    "source_stamp_s": stamp_s,
                }
            return {
                "active_drone_id": active_slots[0]["drone_id"] if active_slots else None,
                "active_streams": len(active_keys),
                "max_streams": self.max_streams,
                "active_slots": active_slots,
                "streamed_frames": self._streamed_frames,
                "max_width": self.max_width,
                "max_height": self.max_height,
                "max_fps": self.max_fps,
                "configured_sources": list(self._configured_sources),
                "sources_known": self._sources_received,
                "sources": sources,
            }


class MapBackendProtocol(Protocol):
    """Interface exposed by MapUIBackend/MapUINode to HTTP handlers."""

    @property
    def n_drones(self) -> int: ...
    def get_state(self) -> dict[str, Any]: ...
    def select_lead(self, drone_id: int) -> dict[str, Any]: ...
    def send_teleop(self, vx_mps: float, vy_mps: float) -> dict[str, Any]: ...
    def send_goal(self, lat_deg: float, lon_deg: float) -> dict[str, Any]: ...
    def preview_route(self, waypoints: list[tuple[float, float]]) -> dict[str, Any]: ...
    def send_route(self, waypoints: list[tuple[float, float]]) -> dict[str, Any]: ...
    def compute_geodesic(self, lat_deg: float, lon_deg: float) -> dict[str, Any]: ...
    def request_relocate(self, lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> tuple[int, dict[str, Any]]: ...
    def cancel_mission(self) -> dict[str, Any]: ...
    def set_params(self, params: dict[str, Any]) -> dict[str, Any]: ...
    def set_nofly_zones(self, zones: list[dict[str, Any]]) -> dict[str, Any]: ...
    def trigger_arrival_action(self, action: str) -> dict[str, Any]: ...
    def trigger_corridor_action(self, action: str) -> dict[str, Any]: ...
    def trigger_demo_hit(
        self,
        drone_id: int | None = None,
        target_type: str = "building",
        target_label: str = "Demo Building",
    ) -> dict[str, Any]: ...
    def clear_virtual_hits(self) -> dict[str, Any]: ...
    def load_buildings(
        self,
        radius_m: float = DEFAULT_BUILDING_RADIUS_M,
        force_refresh: bool = False,
    ) -> dict[str, Any]: ...
    def clear_buildings(self) -> dict[str, Any]: ...
    def acquire_camera_viewer(
        self, drone_id: int, source: str = "gz", slot: str | int | None = None
    ) -> int: ...
    def wait_camera_frame(self, token: int, last_seq: int, timeout_s: float = 0.25) -> tuple[bool, int, bytes | None]: ...
    def release_camera_viewer(self, token: int) -> None: ...
    def stop_camera_streams(self, slot: str | int | None = None) -> dict[str, Any]: ...


class MapUIState:
    """Thread-safe telemetry aggregator for the Leaflet Map UI."""

    def __init__(self, n_drones: int) -> None:
        self.n_drones = n_drones
        self._lock = threading.Lock()
        self.mission_status: dict[str, Any] = {
            "state": "IDLE",
            "reason": "waiting for /swarm/mission_status",
            "center_world_enu": [0.0, 0.0],
            "goal_world_enu": None,
            "center_latlon": None,
            "goal_latlon": None,
            "world_geo_origin": None,
            "world_ground_half_extent_m": 250.0,
            "world_ground_bounds_latlon": None,
            "geofence_radius_m": 150.0,
            "geofence_center_enu": [0.0, 0.0],
            "geofence_center_latlon": None,
            "geofence_world_warning": None,
            "nofly_zones": [],
            "nofly_count": 0,
            "nofly_formation_radius_m": 0.0,
            "nofly_safety_margin_m": DEFAULT_NOFLY_MARGIN_M,
            "nofly_inflation_radius_m": DEFAULT_NOFLY_MARGIN_M,
            "nofly_note": VIRTUAL_NOFLY_NOTE,
            "buildings": {
                "enabled": False,
                "source": "off",
                "fallback_reason": "",
                "attribution": OSM_ODBL_ATTRIBUTION,
                "allow_fly_over": False,
                "total_buildings": 0,
                "known_height_count": 0,
                "unknown_height_count": 0,
                "active_blocking_count": 0,
                "fly_over_count": 0,
                "fly_under_count": 0,
                "flight_mode_summary": "Buildings OFF",
                "items": [],
            },
            "formation_preset": "grid",
            "effective_preset": "grid",
            "formation_grid_width": DEFAULT_GRID_WIDTH,
            "formation_spacing_m": DEFAULT_SPACING_M,
            "effective_spacing_m": DEFAULT_SPACING_M,
            "spacing_ramping": False,
            "spacing_speed_scale": 1.0,
            "formation_altitude_m": DEFAULT_ALTITUDE_M,
            "leader_max_speed_mps": 1.5,
            "target_speed_mps": 1.5,
            "speed_hard_cap_mps": 3.0,
            "recommended_safe_max_speed_mps": 1.5,
            "recommended_safe_max_speed_label": "measured 2026-12-19 (N=5, 2.0 m grid, 57.1 m 90+135 deg cornered route)",
            "actual_fleet_speed_mps": 0.0,
            "actual_max_drone_speed_mps": 0.0,
            "leader_max_accel_mps2": 0.75,
            "leader_max_lateral_accel_mps2": 0.5,
            "leader_corner_fillet_m": 3.0,
            "speed_mps": 0.0,
            "dist_remaining_m": 0.0,
            "max_drone_error_m": None,
            "error_pause_elapsed_s": 0.0,
            "mission_active": False,
            "relocate_allowed": True,
            "relocate_blocked_reason": "",
            "flat_ground_note": FLAT_GROUND_NOTE,
        }
        self.health_payload: dict[str, Any] | None = None
        self.safety_payload: dict[str, Any] | None = None
        self.formation_preset: str = "grid"
        self.targets: dict[int, list[float]] = {}
        self.drone_states: dict[int, dict[str, Any]] = {}
        self.mavros_states: dict[int, dict[str, Any]] = {}
        self.last_valid_xyz: dict[int, tuple[float, float, float]] = {}
        self.last_valid_wall_s: dict[int, float] = {}
        self._last_origin_key: str | None = None

    def update_mission_status(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self.mission_status = payload
            origin = payload.get("world_geo_origin")
            if isinstance(origin, dict) and origin.get("lat0_deg") is not None and origin.get("lon0_deg") is not None:
                key = f"{float(origin['lat0_deg']):.6f},{float(origin['lon0_deg']):.6f}"
                if self._last_origin_key is not None and self._last_origin_key != key:
                    self.last_valid_xyz.clear()
                    self.last_valid_wall_s.clear()
                self._last_origin_key = key

    def update_health(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self.health_payload = payload

    def update_safety(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self.safety_payload = payload

    def update_formation(self, preset: str, targets: dict[int, list[float]]) -> None:
        with self._lock:
            self.formation_preset = preset
            self.targets = targets

    def update_drone_state(self, drone_id: int, state: dict[str, Any]) -> None:
        now_wall = time.time()
        clean_state = dict(state)
        clean_state.setdefault("received_wall_s", round(now_wall, 3))
        with self._lock:
            self.drone_states[drone_id] = clean_state
            if (
                clean_state.get("x") is not None
                and clean_state.get("y") is not None
                and clean_state.get("z") is not None
            ):
                self.last_valid_xyz[drone_id] = (
                    float(clean_state["x"]),
                    float(clean_state["y"]),
                    float(clean_state["z"]),
                )
                self.last_valid_wall_s[drone_id] = float(clean_state["received_wall_s"])

    def update_mavros_state(self, drone_id: int, state: dict[str, Any]) -> None:
        with self._lock:
            self.mavros_states[drone_id] = state

    def snapshot(self) -> dict[str, Any]:
        now_wall = time.time()
        with self._lock:
            ms = dict(self.mission_status)
            origin = ms.get("world_geo_origin")
            geo_ref = (
                WorldGeoReference(origin["lat0_deg"], origin["lon0_deg"], origin["alt0_m"])
                if isinstance(origin, dict)
                else None
            )
            health_states = (self.health_payload or {}).get("states") or {}
            vh = ms.get("virtual_hits") or (self.safety_payload or {}).get("virtual_hits") or {}
            crashed_map = vh.get("crashed_drones") if isinstance(vh, dict) and isinstance(vh.get("crashed_drones"), dict) else {}
            drones: dict[str, dict[str, Any]] = {}
            for did in range(1, self.n_drones + 1):
                ds = dict(self.drone_states.get(did, {}))
                mv = dict(self.mavros_states.get(did, {}))
                tgt = self.targets.get(did)
                rx_wall = ds.get("received_wall_s")
                age_s = round(max(0.0, now_wall - float(rx_wall)), 3) if isinstance(rx_wall, (int, float)) else None
                last_valid_wall = self.last_valid_wall_s.get(did)
                last_valid_age_s = (
                    round(max(0.0, now_wall - float(last_valid_wall)), 3)
                    if isinstance(last_valid_wall, (int, float))
                    else None
                )
                pos_xyz: tuple[float, float, float] | None = None
                pos_last_known = False
                if ds.get("x") is not None and ds.get("y") is not None:
                    pos_xyz = (float(ds["x"]), float(ds["y"]), float(ds.get("z") or 0.0))
                elif did in self.last_valid_xyz:
                    pos_xyz = self.last_valid_xyz[did]
                    pos_last_known = True
                elif tgt is not None:
                    pos_xyz = (float(tgt[0]), float(tgt[1]), float(tgt[2]))
                    pos_last_known = True

                latlon = None
                if geo_ref is not None and pos_xyz is not None:
                    lat, lon, alt = geo_ref.world_enu_to_latlon(pos_xyz[0], pos_xyz[1], pos_xyz[2])
                    latlon = [lat, lon, round(alt, 2)]
                err = None
                if tgt and ds.get("x") is not None and ds.get("y") is not None and ds.get("z") is not None:
                    err = round(
                        math.dist((float(ds["x"]), float(ds["y"]), float(ds["z"])), (tgt[0], tgt[1], tgt[2])),
                        4,
                    )
                hstat = str(health_states.get(str(did), "UNKNOWN"))
                is_stale = (
                    not ds
                    or ds.get("alive") is False
                    or ds.get("comms_healthy") is False
                    or hstat == "LOST"
                    or ds.get("x") is None
                    or ds.get("y") is None
                    or (age_s is not None and age_s > 2.5)
                )
                crashed_info = crashed_map.get(str(did))
                drones[str(did)] = {
                    "drone_id": did,
                    "state": ds,
                    "mavros": mv,
                    "latlon": latlon,
                    "target_enu": tgt,
                    "error_m": err,
                    "health_status": hstat,
                    "age_s": age_s,
                    "last_valid_age_s": last_valid_age_s,
                    "stale": is_stale,
                    "position_is_last_known": pos_last_known,
                    "crashed": bool(isinstance(crashed_info, dict) and crashed_info.get("crashed")),
                    "crashed_info": dict(crashed_info) if isinstance(crashed_info, dict) else None,
                }

            return {
                "wall_time_s": time.time(),
                "n_drones": self.n_drones,
                "formation_preset": self.formation_preset,
                "mission": ms,
                "health": self.health_payload,
                "safety": self.safety_payload,
                "drones": drones,
            }


def validate_goal_payload(payload: dict[str, Any]) -> tuple[float, float]:
    """Validate incoming lat/lon goal JSON coordinates."""
    if "lat" not in payload or "lon" not in payload:
        raise ValueError("lat and lon are required")
    lat = float(payload["lat"])
    lon = float(payload["lon"])
    if not (isfinite(lat) and -90.0 <= lat <= 90.0):
        raise ValueError(f"lat out of bounds [-90, 90]: {payload['lat']!r}")
    if not (isfinite(lon) and -180.0 <= lon <= 180.0):
        raise ValueError(f"lon out of bounds [-180, 180]: {payload['lon']!r}")
    return lat, lon


def validate_route_payload(payload: dict[str, Any]) -> list[tuple[float, float]]:
    """Validate POST /api/route and /api/route/preview {waypoints: [{lat, lon}, ...]}."""
    raw = payload.get("waypoints")
    if not isinstance(raw, list) or not raw:
        raise ValueError("waypoints must be a non-empty list")
    if len(raw) > 50:
        raise ValueError(f"route exceeds maximum 50 waypoints (got {len(raw)})")
    pts: list[tuple[float, float]] = []
    for idx, item in enumerate(raw):
        if not isinstance(item, dict):
            raise ValueError(f"waypoint {idx + 1} must be an object with lat and lon")
        try:
            pts.append(validate_goal_payload(item))
        except ValueError as exc:
            raise ValueError(f"waypoint {idx + 1}: {exc}") from exc
    return pts


def compute_route_preview_from_state(
    snap_state: dict[str, Any],
    waypoints_latlon: list[tuple[float, float]],
) -> dict[str, Any]:
    """Build corner-limited polyline preview, ETA, and geofence check from MapUIState snapshot."""
    m = snap_state.get("mission") or {}
    origin = m.get("world_geo_origin")
    if not isinstance(origin, dict):
        raise RuntimeError("PX4 HomePosition not received yet")
    ref = WorldGeoReference(float(origin["lat0_deg"]), float(origin["lon0_deg"]), float(origin["alt0_m"]))
    waypoints_enu = [
        (ref.latlon_to_world_enu(lat, lon, None)[0], ref.latlon_to_world_enu(lat, lon, None)[1])
        for lat, lon in waypoints_latlon
    ]
    cen = m.get("geofence_center_enu") or [0.0, 0.0]
    fence = GeofenceConfig(
        radius_m=float(m.get("geofence_radius_m") or 150.0),
        center_x_m=float(cen[0]),
        center_y_m=float(cen[1]),
    )
    n_drones = int(snap_state.get("n_drones") or 5)
    preset = str(m.get("formation_preset") or snap_state.get("formation_preset") or "grid")
    gw = int(m.get("formation_grid_width") or DEFAULT_GRID_WIDTH)
    sp = float(m.get("formation_spacing_m") or DEFAULT_SPACING_M)
    alt = float(m.get("formation_altitude_m") or DEFAULT_ALTITUDE_M)
    slots = preset_slots(preset, n_drones, spacing_m=sp, altitude_m=alt, grid_width=gw, center_x=0.0, center_y=0.0)
    offsets = [(s.x, s.y) for s in slots]
    fence_ok, fence_reason = check_route_geofence(waypoints_enu, offsets, alt, fence)
    outside_plane = (
        any(max(abs(wx), abs(wy)) > WORLD_GROUND_HALF_EXTENT_M for wx, wy in waypoints_enu)
        or "exceeds Gazebo ground plane" in fence_reason
    )
    if outside_plane:
        bad_idx = 0
        for idx, (wx, wy) in enumerate(waypoints_enu):
            if max(abs(wx), abs(wy)) > WORLD_GROUND_HALF_EXTENT_M or f"waypoint {idx + 1}:" in fence_reason:
                bad_idx = idx
                break
        wlat, wlon = waypoints_latlon[bad_idx]
        readout = format_geodesic_readout(ref.lat0_deg, ref.lon0_deg, wlat, wlon)
        fence_reason = (
            f"waypoint {bad_idx + 1} at {readout} from active home is outside the active "
            f"+-{WORLD_GROUND_HALF_EXTENT_M:.0f}m Gazebo flat ground plane"
        )
        offer = build_far_fence_relocate_offer(
            snap_state,
            {"geofence_center_lat": wlat, "geofence_center_lon": wlon},
        )
        return {
            "ok": False,
            "geofence_ok": False,
            "geofence_reason": fence_reason,
            "waypoints_enu": [],
            "path_enu": [],
            "path_latlon": [],
            "total_distance_m": None,
            "eta_s": None,
            "eta_is_approximate": False,
            "min_corner_radius_m": None,
            "min_corner_speed_mps": None,
            "corners": [],
            "can_relocate": offer is not None,
            "relocate_offer": offer,
        }

    start_raw = m.get("center_world_enu") or [0.0, 0.0]
    start_xy = (float(start_raw[0]), float(start_raw[1]))
    raw_nf = m.get("nofly_zones") or []
    nf_zones: list[NoFlyZone] = []
    for idx, z in enumerate(raw_nf):
        if isinstance(z, dict) and isinstance(z.get("vertices_enu"), list):
            nf_zones.append(
                NoFlyZone(
                    zone_id=str(z.get("id") or f"nfz-{idx + 1}"),
                    vertices_xy=tuple((float(p[0]), float(p[1])) for p in z["vertices_enu"]),
                    label=str(z.get("label") or z.get("id") or f"nfz-{idx + 1}"),
                )
            )
    bldgs_obj = m.get("buildings") or {}
    for idx, b in enumerate(bldgs_obj.get("items") or []):
        if isinstance(b, dict) and b.get("blocks", True) and isinstance(b.get("vertices_enu"), list):
            nf_zones.append(
                NoFlyZone(
                    zone_id=str(b.get("id") or f"bldg-{idx + 1}"),
                    vertices_xy=tuple((float(p[0]), float(p[1])) for p in b["vertices_enu"]),
                    label=str(b.get("label") or b.get("id") or f"bldg-{idx + 1}"),
                )
            )
    nofly_ok = True
    nofly_reason = "no virtual no-fly zones active"
    detoured = False
    nofly_min_clearance = None
    planned_enu = waypoints_enu
    if nf_zones and fence_ok:
        r_form = formation_bounding_radius_m(offsets)
        margin_m = float(m.get("nofly_safety_margin_m") or DEFAULT_NOFLY_MARGIN_M)
        corr_obj = m.get("corridor") or {}
        nf_plan = plan_around_nofly_zones(
            start_xy,
            waypoints_enu,
            nf_zones,
            formation_radius_m=r_form,
            safety_margin_m=margin_m,
            geofence=fence,
            corridor_aware=bool(corr_obj.get("enabled", True)),
            min_single_file_m=float(corr_obj.get("min_single_file_m") or 2.50),
        )
        if not nf_plan.ok:
            return {
                "ok": False,
                "geofence_ok": False,
                "geofence_reason": nf_plan.reason,
                "nofly_ok": False,
                "nofly_reason": nf_plan.reason,
                "waypoints_enu": [],
                "path_enu": [],
                "path_latlon": [],
                "total_distance_m": None,
                "eta_s": None,
                "eta_is_approximate": False,
                "min_corner_radius_m": None,
                "min_corner_speed_mps": None,
                "corners": [],
                "detoured": False,
            }
        planned_enu = list(nf_plan.planned_waypoints_xy)
        detoured = nf_plan.detoured
        nofly_reason = nf_plan.reason
        nofly_min_clearance = round(nf_plan.min_clearance_m, 3) if nf_plan.min_clearance_m is not None else None

    raw_preview_spd = m.get("target_speed_mps")
    if raw_preview_spd is None:
        raw_preview_spd = m.get("leader_max_speed_mps")
    preview_spd_f = float(raw_preview_spd) if raw_preview_spd is not None else 1.5
    vcfg = VirtualLeaderConfig(
        max_speed_mps=preview_spd_f if preview_spd_f > 0.05 else 1.5,
        max_accel_mps2=float(m.get("leader_max_accel_mps2") or 0.75),
        max_lateral_accel_mps2=float(m.get("leader_max_lateral_accel_mps2") or 0.5),
        corner_fillet_m=float(m.get("leader_corner_fillet_m") or 3.0),
    )
    plan = build_route_plan(start_xy, planned_enu, vcfg)
    eta_val = 0.0 if preview_spd_f <= 0.0 else round(plan.eta_s, 2)
    path_latlon = [
        [ref.world_enu_to_latlon(px, py, 0.0)[0], ref.world_enu_to_latlon(px, py, 0.0)[1]]
        for px, py in plan.preview_xy
    ]
    return {
        "ok": fence_ok and nofly_ok,
        "geofence_ok": fence_ok and nofly_ok,
        "geofence_reason": fence_reason,
        "nofly_ok": nofly_ok,
        "nofly_reason": nofly_reason,
        "detoured": detoured,
        "nofly_min_clearance_m": nofly_min_clearance,
        "waypoints_enu": [[round(x, 3), round(y, 3)] for x, y in plan.waypoints_xy],
        "path_enu": [[round(x, 3), round(y, 3)] for x, y in plan.preview_xy],
        "path_latlon": path_latlon,
        "total_distance_m": round(plan.total_length_m, 3),
        "eta_s": eta_val,
        "eta_is_approximate": bool(plan.eta_is_approximate),
        "min_corner_radius_m": round(plan.min_corner_radius_m, 3) if plan.min_corner_radius_m is not None else None,
        "min_corner_speed_mps": round(plan.min_corner_speed_mps, 3),
        "corners": [
            {
                "vertex_index": c.vertex_index,
                "radius_m": round(c.radius_m, 3),
                "speed_limit_mps": round(c.speed_limit_mps, 3),
                "turn_deg": round(math.degrees(c.turn_rad), 1),
            }
            for c in plan.corners
        ],
    }


def validate_lead_payload(payload: dict[str, Any], n_drones: int) -> int:
    """Validate POST /api/lead {id} payload (0 clears lead drone mode, 1..n_drones selects lead)."""
    if "id" not in payload:
        raise ValueError("id is required")
    raw_id = payload["id"]
    if isinstance(raw_id, bool) or not isinstance(raw_id, int):
        raise ValueError(f"id must be an integer, got {raw_id!r}")
    if not 0 <= raw_id <= n_drones:
        raise ValueError(f"lead drone id must be between 0 and {n_drones}, got {raw_id}")
    return raw_id


def validate_teleop_payload(payload: dict[str, Any]) -> tuple[float, float]:
    """Validate POST /api/teleop {vx, vy} ENU velocity command."""
    vx = float(payload.get("vx", 0.0))
    vy = float(payload.get("vy", 0.0))
    if not (isfinite(vx) and isfinite(vy)):
        raise ValueError("teleop velocities vx and vy must be finite")
    if math.hypot(vx, vy) > 5.0:
        raise ValueError("teleop speed magnitude must not exceed 5.0 m/s")
    return vx, vy


def validate_params_payload(payload: dict[str, Any]) -> dict[str, Any]:
    """Validate runtime parameter updates from POST /api/params before forwarding to master."""
    if not payload:
        raise ValueError("params payload must not be empty")
    cleaned = dict(payload)
    if "formation_preset" in cleaned:
        preset = str(cleaned["formation_preset"]).strip().lower()
        if preset not in ("grid", "v", "circle", "line", "column"):
            raise ValueError(f"Unsupported formation_preset: {preset!r}")
        cleaned["formation_preset"] = preset
    if "geofence_radius_m" in cleaned:
        raw_r = cleaned["geofence_radius_m"]
        if isinstance(raw_r, bool):
            raise ValueError("geofence_radius_m must be numeric")
        r = float(raw_r)
        if not isfinite(r) or r <= 0.0:
            raise ValueError(f"geofence_radius_m must be finite and positive, got {raw_r!r}")
        cleaned["geofence_radius_m"] = r
    has_lat = "geofence_center_lat" in cleaned
    has_lon = "geofence_center_lon" in cleaned
    if has_lat or has_lon:
        if has_lat != has_lon:
            raise ValueError("Both geofence_center_lat and geofence_center_lon must be provided together")
        raw_lat = cleaned["geofence_center_lat"]
        raw_lon = cleaned["geofence_center_lon"]
        if raw_lat is None and raw_lon is None:
            cleaned["geofence_center_lat"] = float("nan")
            cleaned["geofence_center_lon"] = float("nan")
        elif raw_lat is None or raw_lon is None or isinstance(raw_lat, bool) or isinstance(raw_lon, bool):
            raise ValueError("geofence_center_lat and geofence_center_lon must both be numeric or both null")
        else:
            lat = float(raw_lat)
            lon = float(raw_lon)
            if not isfinite(lat) and not isfinite(lon):
                cleaned["geofence_center_lat"] = float("nan")
                cleaned["geofence_center_lon"] = float("nan")
            else:
                if not (isfinite(lat) and -90.0 <= lat <= 90.0):
                    raise ValueError(f"geofence_center_lat out of bounds [-90, 90]: {raw_lat!r}")
                if not (isfinite(lon) and -180.0 <= lon <= 180.0):
                    raise ValueError(f"geofence_center_lon out of bounds [-180, 180]: {raw_lon!r}")
                cleaned["geofence_center_lat"] = lat
                cleaned["geofence_center_lon"] = lon
    if "spacing_m" in cleaned:
        raw_sp = cleaned["spacing_m"]
        if isinstance(raw_sp, bool):
            raise ValueError("spacing_m must be numeric")
        sp_val = float(raw_sp)
        if not isfinite(sp_val) or sp_val < MIN_SPACING_M:
            raise ValueError(f"spacing_m must be >= {MIN_SPACING_M:.1f} m, got {raw_sp!r}")
        cleaned["spacing_m"] = sp_val
    for key in ("target_speed_mps", "leader_max_speed_mps", "lead_max_speed_mps"):
        if key in cleaned:
            raw_sp = cleaned[key]
            if isinstance(raw_sp, bool):
                raise ValueError(f"{key} must be numeric")
            v_sp = float(raw_sp)
            if not isfinite(v_sp) or v_sp < 0.0:
                raise ValueError(f"{key} must be >= 0.0 m/s, got {raw_sp!r}")
            cleaned[key] = v_sp
    for key in ("hit_drone_radius_m", "hit_collision_distance_m", "altitude_m", "max_speed_mps", "recommended_safe_max_speed_mps"):
        if key in cleaned:
            raw_v = cleaned[key]
            if isinstance(raw_v, bool):
                raise ValueError(f"{key} must be numeric")
            val = float(raw_v)
            if not isfinite(val) or val <= 0.0:
                raise ValueError(f"{key} must be finite and positive, got {raw_v!r}")
            cleaned[key] = val
    if "allow_building_fly_over" in cleaned:
        raw_b = cleaned["allow_building_fly_over"]
        if not isinstance(raw_b, bool):
            raise ValueError("allow_building_fly_over must be a boolean")
        cleaned["allow_building_fly_over"] = bool(raw_b)
    if "corridor_aware" in cleaned:
        raw_ca = cleaned["corridor_aware"]
        if not isinstance(raw_ca, bool):
            raise ValueError("corridor_aware must be a boolean")
        cleaned["corridor_aware"] = bool(raw_ca)
    if "corridor_min_single_file_m" in cleaned:
        raw_msf = cleaned["corridor_min_single_file_m"]
        if isinstance(raw_msf, bool):
            raise ValueError("corridor_min_single_file_m must be numeric")
        v_msf = float(raw_msf)
        if not isfinite(v_msf) or v_msf <= 0.5:
            raise ValueError(f"corridor_min_single_file_m must be > 0.5 m, got {raw_msf!r}")
        cleaned["corridor_min_single_file_m"] = v_msf
    if "corridor_squeeze_speed_scale" in cleaned:
        raw_ss = cleaned["corridor_squeeze_speed_scale"]
        if isinstance(raw_ss, bool):
            raise ValueError("corridor_squeeze_speed_scale must be numeric")
        v_ss = float(raw_ss)
        if not isfinite(v_ss) or not (0.1 <= v_ss <= 1.0):
            raise ValueError(f"corridor_squeeze_speed_scale must be in [0.1, 1.0], got {raw_ss!r}")
        cleaned["corridor_squeeze_speed_scale"] = v_ss
    return cleaned


def validate_relocate_payload(payload: dict[str, Any]) -> tuple[float, float, float]:
    """Validate POST /api/relocate {lat, lon, alt?} coordinates."""
    if "lat" not in payload or "lon" not in payload:
        raise ValueError("lat and lon are required")
    raw_lat = payload["lat"]
    raw_lon = payload["lon"]
    raw_alt = payload.get("alt", 0.0)
    if isinstance(raw_lat, bool) or isinstance(raw_lon, bool) or isinstance(raw_alt, bool):
        raise ValueError("lat, lon, and alt must be numeric")
    lat = float(raw_lat)
    lon = float(raw_lon)
    alt = float(raw_alt)
    if not (isfinite(lat) and -90.0 <= lat <= 90.0):
        raise ValueError(f"lat out of bounds [-90, 90]: {raw_lat!r}")
    if not (isfinite(lon) and -180.0 <= lon <= 180.0):
        raise ValueError(f"lon out of bounds [-180, 180]: {raw_lon!r}")
    if not (isfinite(alt) and -500.0 <= alt <= 6000.0):
        raise ValueError(f"alt out of bounds [-500, 6000] m: {raw_alt!r}")
    return lat, lon, alt


def validate_nofly_payload(payload: dict[str, Any]) -> list[dict[str, Any]]:
    """Validate POST /api/nofly {zones: [{id?, label?, waypoints: [{lat, lon}, ...]}]}."""
    raw = payload.get("zones")
    if not isinstance(raw, list):
        raise ValueError("zones must be a list of polygon objects")
    if len(raw) > MAX_NOFLY_ZONES:
        raise ValueError(f"too many no-fly zones ({len(raw)} > {MAX_NOFLY_ZONES})")
    cleaned: list[dict[str, Any]] = []
    for idx, z in enumerate(raw):
        if not isinstance(z, dict):
            raise ValueError(f"zone {idx + 1} must be an object")
        zid = str(z.get("id") or f"nfz-{idx + 1}").strip() or f"nfz-{idx + 1}"
        label = str(z.get("label") or zid).strip() or zid
        if "waypoints" in z:
            wps_raw = z.get("waypoints")
            if not isinstance(wps_raw, list) or len(wps_raw) < 3:
                raise ValueError(f"zone '{label}' requires at least 3 lat/lon vertices")
            wps = validate_route_payload({"waypoints": wps_raw})
            cleaned.append({
                "id": zid,
                "label": label,
                "waypoints": [{"lat": float(la), "lon": float(lo)} for la, lo in wps],
            })
        elif "vertices_enu" in z and isinstance(z["vertices_enu"], list) and len(z["vertices_enu"]) >= 3:
            verts = [[float(p[0]), float(p[1])] for p in z["vertices_enu"]]
            cleaned.append({"id": zid, "label": label, "vertices_enu": verts})
        else:
            raise ValueError(f"zone '{label}' must contain at least 3 vertices in 'waypoints'")
    return cleaned


def validate_arrival_action_payload(payload: dict[str, Any]) -> str:
    """Validate POST /api/arrival_action {action: 'add_waypoint' | 'return_home' | 'finish'}."""
    action = str(payload.get("action") or "").strip().lower()
    if action not in ("add_waypoint", "return_home", "finish"):
        raise ValueError(f"Unsupported arrival action {payload.get('action')!r}; expected add_waypoint, return_home, or finish")
    return action


def validate_corridor_action_payload(payload: dict[str, Any]) -> str:
    """Validate POST /api/corridor_action {action: 'cancel' | 'override_continue'}."""
    action = str(payload.get("action") or "").strip().lower()
    if action not in ("cancel", "override_continue"):
        raise ValueError(f"Unsupported corridor action {payload.get('action')!r}; expected cancel or override_continue")
    return action


def validate_demo_hit_payload(payload: dict[str, Any], n_drones: int = 10) -> tuple[int, str, str]:
    """Validate POST /api/demo_hit {drone_id?, target_type?, target_label?}."""
    raw_id = payload.get("drone_id")
    if raw_id is None:
        drone_id = 2 if n_drones >= 2 else 1
    else:
        if isinstance(raw_id, bool):
            raise ValueError("drone_id must be an integer")
        drone_id = int(raw_id)
        if drone_id < 1 or drone_id > n_drones:
            raise ValueError(f"drone_id must be between 1 and {n_drones}")
    target_type = str(payload.get("target_type") or "building").strip().lower()
    if target_type not in ("building", "nofly", "drone_drone"):
        raise ValueError(f"Unsupported target_type {payload.get('target_type')!r}")
    default_label = "D1" if target_type == "drone_drone" else "Building #1"
    target_label = str(payload.get("target_label") or default_label).strip()[:64] or default_label
    return drone_id, target_type, target_label


def validate_load_buildings_payload(payload: dict[str, Any]) -> tuple[float, bool]:
    """Validate POST /api/buildings/load {radius_m?, force_refresh?}."""
    raw_r = payload.get("radius_m", DEFAULT_BUILDING_RADIUS_M)
    if isinstance(raw_r, bool):
        raise ValueError("radius_m must be numeric")
    rad = float(raw_r)
    if not isfinite(rad) or not (20.0 <= rad <= 240.0):
        raise ValueError(f"radius_m must be in [20, 240] m, got {raw_r!r}")
    raw_f = payload.get("force_refresh", False)
    if not isinstance(raw_f, bool):
        raise ValueError("force_refresh must be a boolean")
    return rad, bool(raw_f)


def _check_relocate_gate(snap_state: dict[str, Any]) -> tuple[bool, str]:
    m = snap_state.get("mission") or {}
    if m.get("relocate_allowed") is False and m.get("relocate_blocked_reason"):
        return False, str(m["relocate_blocked_reason"])
    m_state = str(m.get("state") or "IDLE")
    lead_state = str(m.get("lead_drone_state") or "")
    explicit_active = m.get("mission_active")
    if isinstance(explicit_active, bool):
        mission_active = explicit_active
    else:
        mission_active = (
            m_state in ("MOVING", "PAUSED", "PAUSE_TIMEOUT", "LEAD_MOVING_TO_GOAL", "LEAD_TELEOP")
            or lead_state in ("LEAD_MOVING_TO_GOAL", "LEAD_TELEOP")
            or m.get("goal_world_enu") is not None
        )
    detail = lead_state or m_state
    if m.get("lead_drone_id") is not None and lead_state:
        detail = f"lead drone {m['lead_drone_id']} {lead_state}"
    elif mission_active:
        detail = f"virtual leader {m_state}"
    max_speed: float | None = None
    for d in (snap_state.get("drones") or {}).values():
        ds = (d or {}).get("state") or {}
        if ds.get("vx") is not None and ds.get("vy") is not None:
            spd = math.hypot(float(ds["vx"]), float(ds["vy"]))
            max_speed = spd if max_speed is None else max(max_speed, spd)
    return check_relocation_allowed(
        mission_active=mission_active,
        mission_reason=detail,
        max_drone_speed_mps=max_speed,
    )


def compute_geodesic_from_state(snap_state: dict[str, Any], target_lat: float, target_lon: float) -> dict[str, Any]:
    """Return exact WGS-84 distance and bearing from the active PX4 home origin."""
    m = snap_state.get("mission") or {}
    origin = m.get("world_geo_origin")
    if not isinstance(origin, dict):
        raise RuntimeError("PX4 HomePosition not received yet")
    lat0 = float(origin["lat0_deg"])
    lon0 = float(origin["lon0_deg"])
    alt0 = float(origin.get("alt0_m", 0.0))
    dist_m, bearing_deg = geodesic_distance_and_bearing(lat0, lon0, target_lat, target_lon)
    readout = format_geodesic_readout(lat0, lon0, target_lat, target_lon)
    local_enu: list[float] | None = None
    within_plane = False
    if dist_m <= WORLD_GROUND_HALF_EXTENT_M * 1.42 + 1.0:
        ref = WorldGeoReference(lat0, lon0, alt0)
        wx, wy, _ = ref.latlon_to_world_enu(target_lat, target_lon, None)
        within_plane = max(abs(wx), abs(wy)) <= WORLD_GROUND_HALF_EXTENT_M
        local_enu = [round(wx, 2), round(wy, 2)]
    return {
        "ok": True,
        "home_lat": lat0,
        "home_lon": lon0,
        "lat": float(target_lat),
        "lon": float(target_lon),
        "distance_m": round(dist_m, 2),
        "distance_km": round(dist_m / 1000.0, 3),
        "bearing_deg": round(bearing_deg, 1),
        "readout": readout,
        "within_ground_plane": within_plane,
        "local_enu": local_enu,
        "flat_ground_note": FLAT_GROUND_NOTE,
    }


def build_far_fence_relocate_offer(snap_state: dict[str, Any], params: dict[str, Any]) -> dict[str, Any] | None:
    """When a geofence center exceeds +-250 m, return a relocation offer with WGS-84 distance/bearing."""
    clat = params.get("geofence_center_lat")
    clon = params.get("geofence_center_lon")
    if clat is None or clon is None:
        return None
    try:
        lat_f = float(clat)
        lon_f = float(clon)
    except (TypeError, ValueError):
        return None
    if not (isfinite(lat_f) and isfinite(lon_f)):
        return None
    m = snap_state.get("mission") or {}
    if not isinstance(m.get("world_geo_origin"), dict):
        return None
    info = compute_geodesic_from_state(snap_state, lat_f, lon_f)
    if info["within_ground_plane"]:
        return None
    rel_ok, rel_reason = _check_relocate_gate(snap_state)
    return {
        "lat": lat_f,
        "lon": lon_f,
        "alt": float(m["world_geo_origin"].get("alt0_m", 0.0)),
        "distance_m": info["distance_m"],
        "distance_km": info["distance_km"],
        "bearing_deg": info["bearing_deg"],
        "readout": info["readout"],
        "relocate_allowed": rel_ok,
        "relocate_blocked_reason": "" if rel_ok else rel_reason,
        "flat_ground_note": FLAT_GROUND_NOTE,
    }


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(f".tmp.{os.getpid()}.{uuid.uuid4().hex[:6]}")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)


def _read_json_safe(path: Path) -> dict[str, Any] | None:
    try:
        if not path.is_file():
            return None
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, json.JSONDecodeError):
        return None


def read_relocate_status(evidence_dir: Path, now_wall: float | None = None) -> dict[str, Any]:
    """Read host sim_manager heartbeat and active relocation status files."""
    t_now = time.time() if now_wall is None else float(now_wall)
    hb = _read_json_safe(evidence_dir / SIM_HEARTBEAT_FILENAME) or {}
    st = _read_json_safe(evidence_dir / RELOCATE_STATUS_FILENAME) or {}
    hb_wall = hb.get("wall_time_s")
    hb_age = (t_now - float(hb_wall)) if isinstance(hb_wall, (int, float)) else None
    manager_online = hb_age is not None and hb_age <= 15.0
    return {
        "manager_online": manager_online,
        "heartbeat_age_s": round(hb_age, 2) if hb_age is not None else None,
        "estimated_restart_s": hb.get("estimated_restart_s", 110.0),
        "state": str(st.get("state") or "idle"),
        "phase": str(st.get("phase") or ""),
        "request_id": st.get("request_id"),
        "target_lat": st.get("target_lat"),
        "target_lon": st.get("target_lon"),
        "target_alt": st.get("target_alt"),
        "distance_km": st.get("distance_km"),
        "bearing_deg": st.get("bearing_deg"),
        "restart_duration_s": st.get("restart_duration_s"),
        "error": st.get("error"),
        "updated_wall_s": st.get("updated_wall_s"),
        "flat_ground_note": FLAT_GROUND_NOTE,
    }


def submit_relocate_request(
    evidence_dir: Path,
    snap_state: dict[str, Any],
    lat: float,
    lon: float,
    alt: float = 0.0,
    now_wall: float | None = None,
) -> tuple[int, dict[str, Any]]:
    """Validate fleet idle state and queue a clean PX4/Gazebo home relocation for host sim_manager."""
    t_now = time.time() if now_wall is None else float(now_wall)
    allowed, reason = _check_relocate_gate(snap_state)
    if not allowed:
        return int(HTTPStatus.CONFLICT), {
            "ok": False,
            "error": reason,
            "relocate_allowed": False,
        }
    rel_status = read_relocate_status(evidence_dir, now_wall=t_now)
    if rel_status["state"] in ("pending", "restarting"):
        return int(HTTPStatus.CONFLICT), {
            "ok": False,
            "error": f"Simulation relocation already in progress ({rel_status['phase'] or rel_status['state']})",
            "relocate": rel_status,
        }
    if not rel_status["manager_online"]:
        return int(HTTPStatus.CONFLICT), {
            "ok": False,
            "error": (
                "Host sim_manager is offline — start simulation with swarmnet_v2/scripts/sim_manager.py "
                "to enable clean Gazebo/PX4 home relocation."
            ),
            "relocate": rel_status,
        }

    m = snap_state.get("mission") or {}
    origin = m.get("world_geo_origin")
    from_lat = float(origin["lat0_deg"]) if isinstance(origin, dict) else None
    from_lon = float(origin["lon0_deg"]) if isinstance(origin, dict) else None
    dist_km: float | None = None
    brg_deg: float | None = None
    readout = f"({lat:.6f}, {lon:.6f})"
    if from_lat is not None and from_lon is not None:
        dist_m, brg_val = geodesic_distance_and_bearing(from_lat, from_lon, lat, lon)
        dist_km = round(dist_m / 1000.0, 3)
        brg_deg = round(brg_val, 1)
        readout = format_geodesic_readout(from_lat, from_lon, lat, lon)

    req_id = f"reloc-{int(t_now * 1000)}-{uuid.uuid4().hex[:6]}"
    _atomic_write_json(
        evidence_dir / RELOCATE_STATUS_FILENAME,
        {
            "state": "pending",
            "phase": "queued",
            "request_id": req_id,
            "target_lat": lat,
            "target_lon": lon,
            "target_alt": alt,
            "distance_km": dist_km,
            "bearing_deg": brg_deg,
            "restart_duration_s": None,
            "error": None,
            "updated_wall_s": t_now,
        },
    )
    _atomic_write_json(
        evidence_dir / RELOCATE_REQUEST_FILENAME,
        {
            "request_id": req_id,
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "from_lat": from_lat,
            "from_lon": from_lon,
            "distance_km": dist_km,
            "bearing_deg": brg_deg,
            "requested_wall_s": t_now,
        },
    )
    return int(HTTPStatus.ACCEPTED), {
        "ok": True,
        "state": "pending",
        "request_id": req_id,
        "lat": lat,
        "lon": lon,
        "alt": alt,
        "distance_km": dist_km,
        "bearing_deg": brg_deg,
        "readout": readout,
        "estimated_restart_s": rel_status.get("estimated_restart_s", 110.0),
        "flat_ground_note": FLAT_GROUND_NOTE,
        "message": (
            f"Relocating simulation {readout} cleanly "
            f"(~{float(rel_status.get('estimated_restart_s', 110.0)):.0f}s clean restart). {FLAT_GROUND_NOTE}"
        ),
    }


class MapHTTPHandler(BaseHTTPRequestHandler):
    """HTTP server handler serving Leaflet HTML and mission control JSON APIs."""

    backend: MapBackendProtocol

    def log_message(self, format: str, *args: Any) -> None:
        return

    def _send_json(self, code: int, payload: dict[str, Any]) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        parsed = urllib.parse.urlsplit(self.path)
        if parsed.path == "/":
            html = LEAFLET_HTML.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if parsed.path == "/api/state":
            self._send_json(HTTPStatus.OK, self.backend.get_state())
            return
        if parsed.path.startswith("/static/"):
            rel = urllib.parse.unquote(parsed.path[len("/static/"):]).lstrip("/")
            static_root = resolve_static_dir()
            target = (static_root / rel).resolve()
            if not target.is_relative_to(static_root) or not target.is_file():
                self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Static asset not found"})
                return
            ext = target.suffix.lower() if target.name != "LICENSE" else ""
            ctype = _STATIC_CONTENT_TYPES.get(ext)
            if ctype is None:
                self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Unsupported static type"})
                return
            data = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "public, max-age=86400")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if parsed.path.startswith("/tiles/offline/"):
            tail = parsed.path[len("/tiles/offline/"):]
            if not tail.endswith(".png"):
                self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Invalid tile path"})
                return
            parts = tail[:-4].split("/")
            if len(parts) != 3 or not all(p.isdigit() for p in parts):
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "Invalid tile z/x/y"})
                return
            try:
                png = render_offline_grid_tile_png(int(parts[0]), int(parts[1]), int(parts[2]))
            except ValueError as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
                return
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "public, max-age=86400")
            self.send_header("Content-Length", str(len(png)))
            self.end_headers()
            self.wfile.write(png)
            return
        if parsed.path == "/api/camera/stream":
            qs = urllib.parse.parse_qs(parsed.query)
            try:
                raw_id = qs.get("id", [""])[0]
                did = int(raw_id)
                n_drones = int(getattr(self.backend, "n_drones", 10))
                if not 1 <= did <= n_drones:
                    raise ValueError(f"camera id must be between 1 and {n_drones}")
                src = normalize_camera_source(qs.get("src", ["gz"])[0])
                slot_val = qs.get("slot", [None])[0]
                max_frames = int(qs.get("max_frames", ["-1"])[0])
            except ValueError as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
                return

            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()

            token = self.backend.acquire_camera_viewer(did, source=src, slot=slot_val)
            seq = 0
            sent = 0
            try:
                while True:
                    active, seq, jpg = self.backend.wait_camera_frame(token, seq, timeout_s=0.25)
                    if not active:
                        break
                    if jpg is None:
                        continue
                    part = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        + jpg
                        + b"\r\n"
                    )
                    self.wfile.write(part)
                    self.wfile.flush()
                    sent += 1
                    if max_frames > 0 and sent >= max_frames:
                        break
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                self.backend.release_camera_viewer(token)
            return
        self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})

    def do_POST(self) -> None:
        try:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            payload = json.loads(raw.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("JSON body must be an object")
        except (ValueError, json.JSONDecodeError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": f"Invalid JSON: {exc}"})
            return

        try:
            if self.path == "/api/lead":
                n_drones = getattr(self.backend, "n_drones", 10)
                did = validate_lead_payload(payload, int(n_drones))
                self._send_json(HTTPStatus.OK, self.backend.select_lead(did))
                return
            if self.path == "/api/teleop":
                vx, vy = validate_teleop_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.send_teleop(vx, vy))
                return
            if self.path == "/api/goal":
                lat, lon = validate_goal_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.send_goal(lat, lon))
                return
            if self.path == "/api/route/preview":
                wps = validate_route_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.preview_route(wps))
                return
            if self.path == "/api/route":
                wps = validate_route_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.send_route(wps))
                return
            if self.path == "/api/geodesic":
                lat, lon = validate_goal_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.compute_geodesic(lat, lon))
                return
            if self.path == "/api/relocate":
                lat, lon, alt = validate_relocate_payload(payload)
                code, body = self.backend.request_relocate(lat, lon, alt)
                self._send_json(code, body)
                return
            if self.path == "/api/cancel":
                self._send_json(HTTPStatus.OK, self.backend.cancel_mission())
                return
            if self.path == "/api/nofly":
                zones = validate_nofly_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.set_nofly_zones(zones))
                return
            if self.path == "/api/arrival_action":
                action = validate_arrival_action_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.trigger_arrival_action(action))
                return
            if self.path == "/api/corridor_action":
                action = validate_corridor_action_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.trigger_corridor_action(action))
                return
            if self.path == "/api/demo_hit":
                n_drones = getattr(self.backend, "n_drones", 10)
                did, ttype, tlabel = validate_demo_hit_payload(payload, int(n_drones))
                self._send_json(HTTPStatus.OK, self.backend.trigger_demo_hit(did, ttype, tlabel))
                return
            if self.path == "/api/clear_hits":
                self._send_json(HTTPStatus.OK, self.backend.clear_virtual_hits())
                return
            if self.path == "/api/buildings/load":
                rad_m, force_refresh = validate_load_buildings_payload(payload)
                self._send_json(HTTPStatus.OK, self.backend.load_buildings(rad_m, force_refresh))
                return
            if self.path == "/api/buildings/clear":
                self._send_json(HTTPStatus.OK, self.backend.clear_buildings())
                return
            if self.path == "/api/params":
                cleaned_params = validate_params_payload(payload)
                try:
                    self._send_json(HTTPStatus.OK, self.backend.set_params(cleaned_params))
                except ValueError:
                    raise
                except Exception as exc:
                    err_body: dict[str, Any] = {"ok": False, "error": str(exc)}
                    offer = build_far_fence_relocate_offer(self.backend.get_state(), cleaned_params)
                    if offer is not None:
                        err_body["can_relocate"] = True
                        err_body["relocate_offer"] = offer
                    self._send_json(HTTPStatus.CONFLICT, err_body)
                return
            if self.path == "/api/camera/stop":
                slot_val = payload.get("slot") if "slot" in payload else None
                self._send_json(HTTPStatus.OK, self.backend.stop_camera_streams(slot=slot_val))
                return
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
            return
        except Exception as exc:
            self._send_json(HTTPStatus.CONFLICT, {"ok": False, "error": str(exc)})
            return

        self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})


def make_map_http_server(host: str, port: int, backend: MapBackendProtocol) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer bound to host:port serving Leaflet Map UI."""

    class _BoundHandler(MapHTTPHandler):
        pass

    _BoundHandler.backend = backend
    ThreadingHTTPServer.allow_reuse_address = True
    ThreadingHTTPServer.daemon_threads = True
    return ThreadingHTTPServer((host, port), _BoundHandler)


LEAFLET_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SwarmNet v2.0 — Leaflet Fleet Map</title>
<link rel="stylesheet" href="/static/leaflet/leaflet.css">
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --panel-2: #1f2937;
    --border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --cyan: #22d3ee;
    --emerald: #22c55e;
    --amber: #f59e0b;
    --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    display: flex;
    flex-direction: column;
    height: 100vh;
  }
  .mono { font-family: ui-monospace, "SF Mono", Menlo, monospace; }
  header {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    padding: 10px 16px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand h1 { margin: 0; font-size: 1rem; }
  .badge {
    padding: 3px 9px;
    border-radius: 999px;
    font-size: 0.74rem;
    font-weight: 700;
    border: 1px solid var(--border);
    background: var(--panel-2);
  }
  .badge.ok { color: var(--emerald); border-color: rgba(34,197,94,0.5); }
  .badge.warn { color: var(--amber); border-color: rgba(245,158,11,0.5); }
  .badge.err { color: var(--red); border-color: rgba(239,68,68,0.5); }
  .badge.info { color: var(--cyan); border-color: rgba(34,211,238,0.5); }
  .layout {
    flex: 1;
    display: grid;
    grid-template-columns: 1fr 370px;
    min-height: 0;
  }
  @media (max-width: 960px) {
    .layout { grid-template-columns: 1fr; grid-template-rows: 58vh 1fr; }
  }
  .map-stage {
    position: relative;
    min-width: 0;
    min-height: 0;
  }
  #map {
    width: 100%;
    height: 100%;
    background: #070d19;
    cursor: crosshair;
  }
  .relocate-overlay {
    position: absolute;
    inset: 0;
    background: rgba(11, 17, 32, 0.78);
    backdrop-filter: blur(2px);
    display: none;
    align-items: center;
    justify-content: center;
    z-index: 900;
    padding: 24px;
  }
  .relocate-overlay-card {
    max-width: 460px;
    width: 100%;
    background: var(--panel);
    border: 1px solid var(--cyan);
    border-radius: 12px;
    padding: 16px 18px;
    box-shadow: 0 16px 40px rgba(0, 0, 0, 0.65);
  }
  .relocate-progress-track {
    width: 100%;
    height: 8px;
    background: #0f172a;
    border: 1px solid var(--border);
    border-radius: 999px;
    overflow: hidden;
    margin: 10px 0 6px;
  }
  .relocate-progress-fill {
    height: 100%;
    width: 10%;
    background: linear-gradient(90deg, #06b6d4, #22d3ee);
    transition: width 0.25s linear;
  }
  .camera-dock {
    position: absolute;
    right: 12px;
    bottom: 12px;
    width: min(680px, calc(100% - 24px));
    max-width: calc(100% - 24px);
    background: rgba(17, 24, 39, 0.96);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
    z-index: 650;
    box-shadow: 0 12px 32px rgba(0, 0, 0, 0.55);
  }
  .camera-dock-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin-bottom: 8px;
    flex-wrap: wrap;
  }
  .camera-slots {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(230px, 1fr));
    gap: 8px;
  }
  .cam-slot {
    background: #0f172a;
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px;
    display: flex;
    flex-direction: column;
    gap: 6px;
  }
  .cam-slot-bar {
    display: flex;
    gap: 4px;
    align-items: center;
    flex-wrap: wrap;
  }
  .cam-slot-bar select {
    background: #1e293b;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 5px;
    padding: 3px 6px;
    font-size: 0.74rem;
  }
  .cam-viewport {
    position: relative;
    width: 100%;
    aspect-ratio: 4 / 3;
    background: #020617;
    border: 1px solid var(--border);
    border-radius: 6px;
    overflow: hidden;
  }
  .cam-viewport img {
    width: 100%;
    height: 100%;
    object-fit: contain;
    display: block;
  }
  aside {
    background: var(--panel);
    border-left: 1px solid var(--border);
    padding: 12px;
    overflow-y: auto;
    display: flex;
    flex-direction: column;
    gap: 10px;
  }
  .card {
    background: var(--panel-2);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
  }
  .card h2 {
    margin: 0 0 8px;
    font-size: 0.78rem;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    color: var(--muted);
  }
  .kv { display: flex; justify-content: space-between; font-size: 0.8rem; margin: 3px 0; }
  .kv span { color: var(--muted); }
  .field-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px;
    margin-top: 6px;
  }
  .field-label {
    display: flex;
    flex-direction: column;
    gap: 3px;
    font-size: 0.72rem;
    color: var(--muted);
  }
  .field-label input {
    width: 100%;
    background: #0f172a;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 5px 7px;
    font-size: 0.76rem;
    font-family: ui-monospace, "SF Mono", Menlo, monospace;
  }
  .slider-num-row {
    display: flex;
    align-items: center;
    gap: 6px;
  }
  .slider-num-row input[type="range"] {
    flex: 1;
    accent-color: var(--cyan);
    cursor: pointer;
  }
  .slider-num-row input[type="number"] {
    width: 68px;
    background: #0f172a;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 4px 6px;
    font-size: 0.76rem;
    font-family: ui-monospace, "SF Mono", Menlo, monospace;
  }
  .warn-banner {
    margin-top: 6px;
    padding: 6px 8px;
    border-radius: 7px;
    border: 1px solid rgba(245, 158, 11, 0.65);
    background: rgba(245, 158, 11, 0.14);
    color: #fde68a;
    font-size: 0.72rem;
    display: none;
  }
  .fence-drag-icon {
    width: 16px;
    height: 16px;
    border-radius: 999px;
    background: #22d3ee;
    border: 2px solid #0f172a;
    box-shadow: 0 0 0 3px rgba(34, 211, 238, 0.35);
    cursor: grab;
  }
  .btn-row { display: flex; flex-wrap: wrap; gap: 6px; }
  button {
    cursor: pointer;
    padding: 6px 10px;
    border-radius: 7px;
    border: 1px solid var(--border);
    background: #0f172a;
    color: var(--text);
    font-size: 0.8rem;
    font-weight: 600;
  }
  button:hover { border-color: var(--cyan); }
  button.active { background: #0e7490; border-color: var(--cyan); }
  button.danger { background: rgba(239,68,68,0.16); border-color: rgba(239,68,68,0.6); color: #fecaca; }
  .drone-item {
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 7px 9px;
    margin-bottom: 6px;
    font-size: 0.77rem;
    background: #0f172a;
  }
  .drone-item.lost { border-color: rgba(239,68,68,0.65); background: rgba(127,29,29,0.2); }
  #toast {
    position: fixed;
    left: 16px;
    bottom: 16px;
    padding: 8px 12px;
    border-radius: 8px;
    background: #111827;
    border: 1px solid var(--cyan);
    font-size: 0.8rem;
    display: none;
    z-index: 1000;
  }
  .leaflet-tooltip.swarm-label {
    background: rgba(15, 23, 42, 0.9);
    border: 1px solid #334155;
    color: #f8fafc;
    font-family: ui-monospace, monospace;
    font-size: 11px;
    padding: 2px 5px;
  }
  .drone-div-icon {
    background: transparent;
    border: none;
  }
  .drone-pin-wrap {
    position: relative;
    width: 22px;
    height: 22px;
    overflow: visible;
    cursor: pointer;
  }
  .drone-pin {
    width: 22px;
    height: 22px;
    border-radius: 999px;
    display: flex;
    align-items: center;
    justify-content: center;
    font: 800 10px/1 ui-monospace, "SF Mono", Menlo, monospace;
    color: #ffffff;
    border: 2px solid #0f172a;
    box-shadow: 0 1px 5px rgba(0, 0, 0, 0.78);
    text-shadow: 0 1px 2px rgba(0, 0, 0, 0.85);
    user-select: none;
    white-space: nowrap;
  }
  .drone-pin.lead {
    border: 2.5px solid #ffffff;
    box-shadow: 0 0 0 2px #38bdf8, 0 2px 8px rgba(0, 0, 0, 0.85);
  }
  .drone-pin.stale {
    background: #334155 !important;
    border: 2px dashed #ef4444;
    color: #fecaca;
    opacity: 0.95;
  }
  .drone-pin.crashed {
    background: #dc2626 !important;
    border: 2.5px solid #fef08a;
    color: #ffffff;
    box-shadow: 0 0 0 3px rgba(239, 68, 68, 0.72), 0 2px 8px rgba(0, 0, 0, 0.9);
  }
  .drone-crashed-tag {
    position: absolute;
    left: 50%;
    top: -15px;
    transform: translateX(-50%);
    background: #dc2626;
    border: 1px solid #fef08a;
    color: #fef08a;
    border-radius: 4px;
    padding: 1px 4px;
    font: 800 8px/1.1 ui-monospace, "SF Mono", Menlo, monospace;
    white-space: nowrap;
    pointer-events: none;
  }
  #hitFlashOverlay {
    position: fixed;
    inset: 0;
    pointer-events: none;
    z-index: 9999;
    opacity: 0;
    background: radial-gradient(circle at center, rgba(239, 68, 68, 0.20) 0%, rgba(220, 38, 38, 0.62) 100%);
    border: 6px solid rgba(239, 68, 68, 0.85);
  }
  #hitFlashOverlay.active {
    animation: hitFlashAnim 1.1s ease-out forwards;
  }
  @keyframes hitFlashAnim {
    0% { opacity: 0.95; }
    35% { opacity: 0.55; }
    100% { opacity: 0.0; }
  }
  .hit-burst-wrap {
    position: relative;
    width: 72px;
    height: 72px;
    pointer-events: none;
  }
  .hit-burst-ring {
    position: absolute;
    inset: 0;
    border-radius: 999px;
    border: 3px solid #ef4444;
    background: rgba(239, 68, 68, 0.22);
    animation: hitBurstAnim 1.5s ease-out forwards;
  }
  .hit-burst-ring.r2 {
    border-color: #f97316;
    animation-delay: 0.18s;
  }
  @keyframes hitBurstAnim {
    0% { transform: scale(0.2); opacity: 0.98; }
    100% { transform: scale(2.4); opacity: 0.0; }
  }
  .hit-log-list {
    margin-top: 8px;
    max-height: 118px;
    overflow-y: auto;
    display: flex;
    flex-direction: column;
    gap: 4px;
  }
  .hit-log-item {
    background: rgba(127, 29, 29, 0.35);
    border: 1px solid rgba(239, 68, 68, 0.5);
    border-radius: 5px;
    padding: 4px 7px;
    font: 600 0.71rem/1.3 ui-monospace, "SF Mono", Menlo, monospace;
    color: #fecaca;
  }
  .drone-stale-tag {
    position: absolute;
    left: 50%;
    top: 23px;
    transform: translateX(-50%);
    background: rgba(127, 29, 29, 0.96);
    border: 1px solid #ef4444;
    color: #fecaca;
    border-radius: 4px;
    padding: 1px 4px;
    font: 700 8px/1.1 ui-monospace, "SF Mono", Menlo, monospace;
    white-space: nowrap;
    pointer-events: none;
  }
  .drone-color-swatch {
    display: inline-block;
    width: 9px;
    height: 9px;
    border-radius: 999px;
    margin-right: 5px;
    border: 1px solid rgba(255, 255, 255, 0.45);
    vertical-align: middle;
  }
  .arrival-prompt {
    position: absolute;
    left: 14px;
    top: 86px;
    max-width: 380px;
    background: rgba(15, 23, 42, 0.96);
    border: 1.5px solid var(--green);
    border-radius: 10px;
    padding: 10px 12px;
    z-index: 660;
    box-shadow: 0 10px 28px rgba(0, 0, 0, 0.6);
    display: none;
  }
</style>
</head>
<body>
<div id="hitFlashOverlay"></div>
<header>
  <div class="brand">
    <h1>SwarmNet v2.0 — Leaflet Click-to-Go Map</h1>
    <span id="missionBadge" class="badge info mono">IDLE</span>
    <span id="presetBadge" class="badge mono">GRID</span>
  </div>
  <div id="cursorReadout" class="mono" style="font-size:0.78rem;color:var(--cyan);">
    Click inside the geofence ring to fly | Move cursor for geodesic distance from home
  </div>
</header>

<div class="layout">
  <div class="map-stage">
    <div id="map"></div>
    <div id="arrivalPromptFloat" class="arrival-prompt">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:4px;">
        <strong class="mono" style="color:var(--green);font-size:0.80rem;">ARRIVED — HOLDING POSITION</strong>
        <span id="arrivalSeqBadge" class="badge ok mono">LEG 1</span>
      </div>
      <div id="arrivalPromptMsg" class="mono" style="font-size:0.73rem;color:var(--text);margin-bottom:8px;">
        Fleet holding at destination. Choose next step (unanswered stays hovering):
      </div>
      <div class="btn-row">
        <button id="arrivalAddWpBtn" class="active" onclick="sendArrivalAction('add_waypoint')">Add Waypoint</button>
        <button id="arrivalReturnHomeBtn" onclick="sendArrivalAction('return_home')">Return Home</button>
        <button id="arrivalFinishBtn" onclick="sendArrivalAction('finish')">Finish</button>
      </div>
    </div>
    <div id="corridorPromptFloat" class="arrival-prompt" style="border-color:var(--amber);">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:4px;">
        <strong class="mono" style="color:var(--amber);font-size:0.80rem;">CORRIDOR TOO NARROW &mdash; STOPPED</strong>
        <span class="badge warn mono">STOP &amp; ASK</span>
      </div>
      <div id="corridorPromptMsg" class="mono" style="font-size:0.73rem;color:var(--text);margin-bottom:8px;">
        Single-file does not fit with safety margins. Choose action:
      </div>
      <div class="btn-row">
        <button id="corridorCancelBtn" class="danger" onclick="sendCorridorAction('cancel')">Cancel Mission</button>
        <button id="corridorOverrideBtn" onclick="sendCorridorAction('override_continue')">Override &amp; Continue</button>
      </div>
    </div>
    <div id="relocateOverlay" class="relocate-overlay">
      <div class="relocate-overlay-card">
        <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;">
          <strong class="mono" style="color:var(--cyan);font-size:0.86rem;">RELOCATING SIMULATION</strong>
          <span id="relocateOverlayElapsed" class="badge info mono">0s / ~110s</span>
        </div>
        <div class="relocate-progress-track">
          <div id="relocateProgressFill" class="relocate-progress-fill"></div>
        </div>
        <div id="relocateOverlayMsg" class="mono" style="font-size:0.76rem;color:var(--text);">
          Restarting Gazebo + PX4 + ROS2 at new home... Map and route controls disabled until fleet is ready.
        </div>
        <div class="mono" style="font-size:0.70rem;color:var(--muted);margin-top:6px;">
          Gazebo's ground is flat (&plusmn;250 m) around active home.
        </div>
      </div>
    </div>
    <div id="cameraDock" class="camera-dock" style="display:none;">
      <div class="camera-dock-hdr">
        <div style="display:flex;align-items:center;gap:8px;">
          <strong style="font-size:0.8rem;text-transform:uppercase;letter-spacing:0.05em;color:var(--muted);">Camera Dock</strong>
          <span id="camDockBadge" class="badge mono">0/2 STREAMS</span>
        </div>
        <div class="btn-row">
          <button id="toggleSlot2Btn" onclick="toggleSlot2()">+ Slot 2</button>
          <button class="danger" onclick="closeCameraDock()">Stop All</button>
        </div>
      </div>
      <div class="camera-slots">
        <div class="cam-slot" id="camSlot0">
          <div class="cam-slot-bar">
            <span class="mono" style="font-size:0.74rem;color:var(--cyan);">S1</span>
            <select id="camDroneSel0" onchange="onSlotConfigChanged(0)"></select>
            <select id="camSrcSel0" onchange="onSlotConfigChanged(0)">
              <option value="gz">Gazebo (gz)</option>
              <option value="phone">Phone (phone)</option>
            </select>
            <span id="camBadge0" class="badge mono">IDLE</span>
            <button style="padding:3px 7px;font-size:0.72rem;" onclick="connectCameraSlot(0)">Start</button>
            <button style="padding:3px 7px;font-size:0.72rem;" onclick="stopCameraSlot(0)">Stop</button>
          </div>
          <div class="cam-viewport">
            <img id="camImg0" alt="Drone camera stream 1" style="display:none;">
          </div>
          <div id="camStatus0" class="mono" style="font-size:0.72rem;color:var(--muted);">Slot 1 idle</div>
        </div>
        <div class="cam-slot" id="camSlot1" style="display:none;">
          <div class="cam-slot-bar">
            <span class="mono" style="font-size:0.74rem;color:var(--cyan);">S2</span>
            <select id="camDroneSel1" onchange="onSlotConfigChanged(1)"></select>
            <select id="camSrcSel1" onchange="onSlotConfigChanged(1)">
              <option value="phone" selected>Phone (phone)</option>
              <option value="gz">Gazebo (gz)</option>
            </select>
            <span id="camBadge1" class="badge mono">IDLE</span>
            <button style="padding:3px 7px;font-size:0.72rem;" onclick="connectCameraSlot(1)">Start</button>
            <button style="padding:3px 7px;font-size:0.72rem;" onclick="stopCameraSlot(1)">Stop</button>
          </div>
          <div class="cam-viewport">
            <img id="camImg1" alt="Drone camera stream 2" style="display:none;">
          </div>
          <div id="camStatus1" class="mono" style="font-size:0.72rem;color:var(--muted);">Slot 2 idle</div>
        </div>
      </div>
    </div>
  </div>
  <aside>
    <div class="card">
      <h2>Mission Control</h2>
      <div class="kv"><span>Lead Drone</span><b id="leadBadge" class="mono">NONE (Waypoint)</b></div>
      <div class="kv"><span>Status Reason</span><b id="reasonText" style="text-align:right;max-width:210px;">-</b></div>
      <div class="kv"><span>Center ENU</span><b id="centerEnu" class="mono">-</b></div>
      <div class="kv"><span>Remaining</span><b id="distRem" class="mono">-</b></div>
      <div class="kv"><span>Target / Hard Cap</span><b id="targetSpeedLabel" class="mono">1.50 / 3.00 m/s</b></div>
      <div class="kv"><span>Actual Speed (Cmd / Fleet)</span><b id="centerSpd" class="mono">-</b></div>
      <div class="kv"><span>Safe Max (Measured)</span><b id="safeMaxSpeedLabel" class="mono">1.50 m/s</b></div>
      <div id="safeMaxConditionsLabel" class="mono" style="font-size:0.68rem;color:var(--muted);margin-bottom:4px;"></div>
      <div style="margin-top:4px;padding-top:6px;border-top:1px solid var(--border);">
        <div class="slider-num-row">
          <input id="speedSlider" type="range" min="0.0" max="3.0" step="0.1" value="1.5" oninput="onSpeedSliderInput(this.value)" onchange="commitSpeedValue(this.value)">
          <input id="speedInput" type="number" min="0.0" max="3.0" step="0.1" value="1.5" oninput="onSpeedNumberInput(this.value)" onkeydown="if(event.key==='Enter'){applySpeedInput();}">
          <button id="applySpeedBtn" onclick="applySpeedInput()">Set</button>
        </div>
        <div id="speedWarnBanner" class="warn-banner mono"></div>
      </div>
      <div class="kv"><span>Max Track Err</span><b id="maxErr" class="mono">-</b></div>
      <div class="kv"><span>Min Separation</span><b id="minSep" class="mono">-</b></div>
      <div class="kv"><span>Violations</span><b id="violCount" class="mono">0</b></div>
      <div class="btn-row" style="margin-top:8px;">
        <button class="danger" style="flex:1;" onclick="cancelMission()">Cancel</button>
        <button onclick="setLeadDrone(0)">Clear Lead</button>
        <button onclick="centerOnFleet()">Center</button>
        <button id="fitAllDronesBtn" onclick="fitAllDrones()">Fit All Drones</button>
        <button onclick="openCameraDock()">Cameras</button>
      </div>
      <div id="arrivalMissionBanner" class="warn-banner mono" style="border-color:rgba(34,197,94,0.75);background:rgba(21,128,61,0.18);color:#dcfce7;">
        <div id="arrivalMissionText">Arrived and holding. Choose next action:</div>
        <div class="btn-row" style="margin-top:6px;">
          <button id="arrivalPanelAddWpBtn" class="active" onclick="sendArrivalAction('add_waypoint')">Add Waypoint</button>
          <button id="arrivalPanelReturnHomeBtn" onclick="sendArrivalAction('return_home')">Return Home</button>
          <button id="arrivalPanelFinishBtn" onclick="sendArrivalAction('finish')">Finish</button>
        </div>
      </div>
    </div>

    <div class="card">
      <h2>Lead Drone Teleop (WASD / Arrows)</h2>
      <div class="kv"><span>Vector ENU</span><b id="teleopVec" class="mono">(0.00, 0.00) m/s</b></div>
      <div class="kv"><span>Deadman (0.5s)</span><b id="teleopState" class="mono">IDLE</b></div>
      <div class="btn-row" style="margin-top:6px;">
        <button onpointerdown="startBtnTeleopDir(0, 1)" onpointerup="stopBtnTeleop()" onpointerleave="stopBtnTeleop()">W / &uarr; N</button>
        <button onpointerdown="startBtnTeleopDir(-1, 0)" onpointerup="stopBtnTeleop()" onpointerleave="stopBtnTeleop()">A / &larr; W</button>
        <button onpointerdown="startBtnTeleopDir(0, -1)" onpointerup="stopBtnTeleop()" onpointerleave="stopBtnTeleop()">S / &darr; S</button>
        <button onpointerdown="startBtnTeleopDir(1, 0)" onpointerup="stopBtnTeleop()" onpointerleave="stopBtnTeleop()">D / &rarr; E</button>
        <button class="danger" onclick="stopAllTeleop()">Stop</button>
      </div>
    </div>

    <div class="card">
      <h2>Map Base Layer <span id="tileStatusBadge" class="badge ok mono">ONLINE</span></h2>
      <div class="btn-row" id="layerBtns">
        <button data-layer="osm" onclick="setBaseLayer('osm')">OSM</button>
        <button data-layer="esri" onclick="setBaseLayer('esri')">Satellite (Esri)</button>
        <button data-layer="swisstopo" onclick="setBaseLayer('swisstopo')">swisstopo</button>
        <button data-layer="offline" onclick="setBaseLayer('offline')">Offline Grid</button>
      </div>
      <div class="btn-row" id="tileRetryRow" style="margin-top:6px;display:none;">
        <button onclick="retryOnlineBaseLayer()">Retry Online Tiles</button>
      </div>
      <div style="font-size:0.70rem;color:var(--muted);margin-top:5px;">
        Esri World Imagery (default satellite) &amp; swisstopo SWISSIMAGE: verify provider terms before public use. Automatic grid fallback when offline.
      </div>
    </div>

    <div class="card">
      <h2>Waypoint Route (v &le; &radic;(a<sub>lat</sub>&middot;R))</h2>
      <div class="btn-row" id="clickModeBtns">
        <button id="modeGoalBtn" class="active" onclick="setClickMode('goal')">Click-to-Go</button>
        <button id="modeRouteBtn" onclick="setClickMode('route')">Route Mode</button>
      </div>
      <div class="kv" style="margin-top:6px;"><span>Planned Waypoints</span><b id="routeWpCount" class="mono">0</b></div>
      <div class="kv"><span>Route Distance</span><b id="routeDistLabel" class="mono">-</b></div>
      <div class="kv"><span>Estimated Time</span><b id="routeEtaLabel" class="mono">-</b></div>
      <div class="kv"><span>Min Corner Limit</span><b id="routeCornerLabel" class="mono">-</b></div>
      <div id="routeWarnBanner" class="warn-banner mono"></div>
      <div class="btn-row" style="margin-top:8px;">
        <button id="startRouteBtn" onclick="startPlannedRoute()">Start Route</button>
        <button id="undoRouteBtn" onclick="undoPlannedWaypoint()">Undo</button>
        <button id="clearRouteBtn" onclick="clearPlannedRoute()">Clear</button>
      </div>
    </div>

    <div class="card">
      <h2>Formation Preset (Hungarian Kept)</h2>
      <div class="btn-row" id="presetBtns">
        <button data-preset="grid" onclick="setPreset('grid')">Grid</button>
        <button data-preset="v" onclick="setPreset('v')">V-Shape</button>
        <button data-preset="circle" onclick="setPreset('circle')">Circle</button>
        <button data-preset="line" onclick="setPreset('line')">Line</button>
      </div>
      <div style="margin-top:8px;padding-top:7px;border-top:1px solid var(--border);">
        <div style="display:flex;justify-content:space-between;align-items:center;gap:6px;margin-bottom:4px;">
          <span style="font-size:0.74rem;color:var(--muted);">Spacing (&ge;1.5 m)</span>
          <span id="spacingStatusNote" class="badge mono" style="display:none;"></span>
        </div>
        <div class="slider-num-row">
          <input id="spacingSlider" type="range" min="1.5" max="5.0" step="0.1" value="2.0" oninput="onSpacingSliderInput(this.value)" onchange="commitSpacingValue(this.value)">
          <input id="spacingInput" type="number" min="1.5" max="20.0" step="0.1" value="2.0" oninput="onSpacingNumberInput(this.value)" onkeydown="if(event.key==='Enter'){applySpacingInput();}">
          <button id="applySpacingBtn" onclick="applySpacingInput()">Set</button>
        </div>
        <div id="spacingWarnBanner" class="warn-banner mono"></div>
      </div>
      <div class="kv" style="margin-top:6px;"><span>Corridor Mode</span><b id="corridorModeLabel" class="mono">normal (grid)</b></div>
      <div class="kv"><span>Free Width / Min 1-File</span><b id="corridorWidthLabel" class="mono">- / 2.50 m</b></div>
      <div class="kv"><span>Squeeze Lat Err / Sep</span><b id="corridorMetricsLabel" class="mono">-</b></div>
    </div>

    <div class="card">
      <h2>Geofence (Runtime, Ground &plusmn;250m)</h2>
      <div class="kv"><span>Center ENU</span><b id="fenceCenterEnu" class="mono">(0.00, 0.00) m</b></div>
      <div class="kv"><span>Active Radius</span><b id="fenceRadiusLabel" class="mono">150.0 m</b></div>
      <div class="field-grid">
        <label class="field-label">Center Lat
          <input id="fenceLatInput" type="number" step="0.000001" placeholder="47.397971" oninput="markFenceInputsDirty()">
        </label>
        <label class="field-label">Center Lon
          <input id="fenceLonInput" type="number" step="0.000001" placeholder="8.546164" oninput="markFenceInputsDirty()">
        </label>
      </div>
      <div class="field-grid">
        <label class="field-label" style="grid-column: span 2;">Radius (m)
          <input id="fenceRadiusInput" type="number" min="1" step="5" value="150" oninput="markFenceInputsDirty()">
        </label>
      </div>
      <div id="fenceWarnBanner" class="warn-banner mono"></div>
      <div id="relocatePromptBanner" class="warn-banner mono" style="display:none;border-color:rgba(34,211,238,0.75);background:rgba(14,116,144,0.22);color:#e0f2fe;">
        <div id="relocatePromptText"></div>
        <div class="btn-row" style="margin-top:6px;">
          <button id="confirmRelocateOfferBtn" class="active" onclick="confirmPendingRelocate()">Relocate Simulation Here</button>
          <button id="dismissRelocateOfferBtn" onclick="dismissRelocateOffer()">Dismiss</button>
        </div>
      </div>
      <div class="btn-row" style="margin-top:8px;">
        <button id="applyFenceBtn" onclick="applyGeofenceInputs()">Apply</button>
        <button id="dragFenceBtn" onclick="toggleDragFence()">Drag Center</button>
        <button id="resetFenceBtn" onclick="resetGeofenceOrigin()">Origin</button>
      </div>
    </div>

    <div class="card">
      <h2>No-Fly Zones (Virtual Only)</h2>
      <div style="font-size:0.70rem;color:var(--muted);margin-bottom:6px;">
        Virtual no-fly zones only (no physical Gazebo obstacles). Inflated by formation radius + margin for visibility-graph detours.
      </div>
      <div class="kv"><span>Active Zones</span><b id="noflyCountLabel" class="mono">0</b></div>
      <div class="kv"><span>Inflation Margin</span><b id="noflyInflationLabel" class="mono">-</b></div>
      <div id="noflyWarnBanner" class="warn-banner mono"></div>
      <div class="btn-row" style="margin-top:8px;">
        <button id="modeNoflyBtn" onclick="setClickMode('nofly')">Draw Polygon</button>
        <button id="finishNoflyBtn" onclick="finishDraftNoflyZone()">Finish Zone</button>
        <button id="undoNoflyBtn" onclick="undoDraftNoflyVertex()">Undo Vtx</button>
        <button id="clearNoflyBtn" class="danger" onclick="clearAllNoflyZones()">Clear</button>
      </div>
      <div id="noflyList" style="margin-top:6px;"></div>
    </div>

    <div class="card">
      <h2>Virtual Hits (Virtual Only)</h2>
      <div id="virtualHitDisclaimer" class="warn-banner mono" style="display:block;border-color:rgba(245,158,11,0.65);color:#fde68a;background:rgba(120,53,15,0.28);margin-top:0;margin-bottom:6px;">
        Virtual hit only &mdash; nothing physical happens in Gazebo. Drones keep flying normally.
      </div>
      <div class="kv"><span>Recorded Hits</span><b id="hitCountLabel" class="mono">0</b></div>
      <div class="field-grid">
        <label class="field-label">Drone Radius (m)
          <input id="hitDroneRadiusInput" type="number" step="0.05" min="0.05" value="0.35" oninput="hitLimitsDirty = true;">
        </label>
        <label class="field-label">Collision Dist (m)
          <input id="hitCollisionDistInput" type="number" step="0.05" min="0.05" value="0.70" oninput="hitLimitsDirty = true;">
        </label>
      </div>
      <div class="btn-row" style="margin-top:6px;">
        <button id="applyHitLimitsBtn" onclick="applyHitLimits()">Apply Limits</button>
        <button id="demoHitBtn" class="danger" onclick="triggerDemoHit()">Demo Hit</button>
        <button id="clearHitsBtn" onclick="clearVirtualHits()">Reset Hits</button>
      </div>
      <div id="hitAlertBanner" class="warn-banner mono"></div>
      <div id="hitLogList" class="hit-log-list"></div>
    </div>

    <div class="card">
      <h2>Building Obstacles <span id="buildingsSourceBadge" class="badge mono">OFF</span></h2>
      <div style="font-size:0.70rem;color:var(--muted);margin-bottom:6px;">
        <span id="buildingsAttribution">Building footprints &copy; OpenStreetMap contributors (ODbL)</span> &mdash; cached per location, virtual no-fly obstacles.
      </div>
      <div class="kv"><span>Loaded / Blocking</span><b id="buildingsCountLabel" class="mono">0 / 0</b></div>
      <div class="kv"><span>Unknown Heights (Block)</span><b id="buildingsUnknownLabel" class="mono">0</b></div>
      <div class="kv"><span>Over / Under / Policy</span><b id="buildingsPolicyLabel" class="mono">OFF</b></div>
      <label style="display:flex;align-items:center;gap:6px;margin-top:6px;font-size:0.74rem;color:var(--text);cursor:pointer;">
        <input id="buildingFlyOverChk" type="checkbox" onchange="toggleBuildingFlyOver(this.checked)">
        Allow fly-over (known heights only; unknown blocks)
      </label>
      <div id="buildingsModeSummary" class="mono" style="font-size:0.70rem;color:var(--cyan);margin-top:4px;">
        Buildings OFF (fly-over OFF by default)
      </div>
      <div id="buildingsFallbackBanner" class="warn-banner mono"></div>
      <div class="btn-row" style="margin-top:8px;">
        <button id="loadBuildingsBtn" onclick="loadBuildings(false)">Load Buildings</button>
        <button id="refreshBuildingsBtn" onclick="loadBuildings(true)">Refresh</button>
        <button id="clearBuildingsBtn" class="danger" onclick="clearBuildings()">Clear</button>
      </div>
      <div id="buildingsList" class="hit-log-list"></div>
    </div>

    <div class="card">
      <h2>Sim Home &amp; Relocate</h2>
      <div class="kv"><span>Active Home</span><b id="homeOriginLabel" class="mono">-</b></div>
      <div style="font-size:0.70rem;color:var(--muted);margin:4px 0 6px;">
        Gazebo's ground is flat (&plusmn;250 m) centered at active home. Moving farther requires a clean PX4/Gazebo restart (~110 s) while fleet is idle or landed.
      </div>
      <div class="field-grid">
        <label class="field-label">New Home Lat
          <input id="relocateLatInput" type="number" step="0.000001" placeholder="28.613939">
        </label>
        <label class="field-label">New Home Lon
          <input id="relocateLonInput" type="number" step="0.000001" placeholder="77.209021">
        </label>
      </div>
      <div class="field-grid">
        <label class="field-label" style="grid-column: span 2;">New Home Alt (m AMSL)
          <input id="relocateAltInput" type="number" step="1" value="0.0">
        </label>
      </div>
      <div id="relocateStatusBanner" class="warn-banner mono"></div>
      <div class="btn-row" style="margin-top:8px;">
        <button id="relocateHomeBtn" onclick="applyRelocateInputs()">Relocate Simulation Here</button>
        <button onclick="copyFenceToRelocate()">Use Fence Lat/Lon</button>
      </div>
    </div>

    <div class="card">
      <h2>Live Vehicles</h2>
      <div id="droneList"></div>
    </div>
  </aside>
</div>

<div id="toast" class="mono"></div>

<script src="/static/leaflet/leaflet.js"></script>
<script>
const DEFAULT_CENTER_LAT = 47.39797106;
const DEFAULT_CENTER_LON = 8.54616374;
let map = null;
let mapCentered = false;
let baseLayers = null;
let layerControl = null;
let currentTileLayer = null;
let activeBaseKey = "esri";
let preferredOnlineKey = "esri";
let layerTileErrors = 0;
let layerTileLoads = 0;
let suppressLayerChangeEvent = false;
let geofenceCircle = null;
let gazeboBoundsRect = null;
let fenceDragMarker = null;
let dragFenceMode = false;
let draggingFence = false;
let fenceInputsDirty = false;
let lastAuthoritativeFence = null;
let lastHomeOriginKey = null;
let activeHomeLatLonAlt = null;
let pendingRelocateOffer = null;
let clientRelocateStartedMs = null;
let relocateEstRestartS = 110.0;
let relocateControlsLocked = false;
let lastCompletedRelocateId = null;
let homeMarker = null;
let centerMarker = null;
let goalMarker = null;
let routeLine = null;
let clickMode = "goal";
let plannedWaypoints = [];
let plannedPreviewLine = null;
let plannedWpMarkers = [];
let activeRouteMarkers = [];
let draftNoflyPts = [];
let draftNoflyMarkers = [];
let draftNoflyPoly = null;
let authoritativeNoflyZones = [];
let activeNoflyLayers = [];
let activeBuildingLayers = [];
let selectedCameraDroneId = null;
let activeLeadDroneId = null;
const heldKeys = new Set();
let btnTeleopDir = null;
let teleopTimer = null;
let lastTeleopSent = [0, 0];
let currentTargetSpeedMps = 1.5;
let currentHardCapMps = 3.0;
let currentSafeMaxSpeedMps = 1.5;
const TELEOP_KEEPALIVE_MS = 150;
const DRONE_COLORS = [
  "#06b6d4", // D1 Cyan
  "#22c55e", // D2 Green
  "#f59e0b", // D3 Amber
  "#ec4899", // D4 Pink
  "#a855f7", // D5 Purple
  "#3b82f6", // D6 Blue
  "#84cc16", // D7 Lime
  "#f97316", // D8 Orange
  "#14b8a6", // D9 Teal
  "#eab308", // D10 Gold
];
const MIN_MARKER_SEP_PX = 32.0;
const droneMarkers = {};
const droneTrueDots = {};
const droneLeaderLines = {};
const droneIconKeys = {};
const droneTrails = {};
const droneTrailCoords = {};
let latestDronesSnapshot = {};
let latestLeadIdSnapshot = null;
let lastSeenHitSeq = null;
let hitLimitsDirty = false;
let spacingInputsDirty = false;
let lastAuthoritativeSpacing = 2.0;
let spacingCommitTimer = null;
let spacingRejectError = "";
let speedInputsDirty = false;
let lastAuthoritativeSpeed = 1.5;
let speedCommitTimer = null;
let speedRejectError = "";
const MIN_SPACING_UI_M = 1.5;
const WARN_SPACING_UI_M = 2.0;
const activeHitBurstMarkers = [];

function triggerHitFlash() {
  const el = document.getElementById("hitFlashOverlay");
  if (!el) return;
  el.classList.remove("active");
  void el.offsetWidth;
  el.classList.add("active");
}

function spawnHitBurst(lat, lon, message) {
  if (!map || !Number.isFinite(lat) || !Number.isFinite(lon)) return;
  const icon = L.divIcon({
    className: "drone-div-icon",
    iconSize: [72, 72],
    iconAnchor: [36, 36],
    html: '<div class="hit-burst-wrap"><div class="hit-burst-ring"></div><div class="hit-burst-ring r2"></div></div>',
  });
  const mk = L.marker([lat, lon], { icon, interactive: false, zIndexOffset: 950 }).addTo(map);
  if (message) {
    mk.bindTooltip(`${message} (VIRTUAL)`, { permanent: true, direction: "top", offset: [0, -18], className: "swarm-label" }).openTooltip();
  }
  activeHitBurstMarkers.push(mk);
  setTimeout(() => {
    if (map && map.hasLayer(mk)) map.removeLayer(mk);
    const idx = activeHitBurstMarkers.indexOf(mk);
    if (idx >= 0) activeHitBurstMarkers.splice(idx, 1);
  }, 1900);
}

async function applyHitLimits() {
  const radiusM = Number(document.getElementById("hitDroneRadiusInput").value);
  const collM = Number(document.getElementById("hitCollisionDistInput").value);
  if (!Number.isFinite(radiusM) || radiusM <= 0 || !Number.isFinite(collM) || collM <= 0) {
    showToast("Enter positive finite drone radius and collision distance", true);
    return;
  }
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ hit_drone_radius_m: radiusM, hit_collision_distance_m: collM }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Hit threshold update failed", true);
      return;
    }
    hitLimitsDirty = false;
    showToast(`Virtual hit limits set: R=${radiusM.toFixed(2)}m, D=${collM.toFixed(2)}m`, false);
    refreshState();
  } catch (err) {
    showToast("Hit threshold update failed: " + err, true);
  }
}

async function triggerDemoHit() {
  let droneId = latestDronesSnapshot["2"] ? 2 : 1;
  if (latestDronesSnapshot["2"] && latestDronesSnapshot["2"].crashed) {
    const nextHealthy = Object.keys(latestDronesSnapshot)
      .map((k) => Number(k))
      .sort((a, b) => a - b)
      .find((id) => !latestDronesSnapshot[String(id)].crashed);
    if (nextHealthy) droneId = nextHealthy;
  }
  try {
    const res = await fetch("/api/demo_hit", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ drone_id: droneId, target_type: "building", target_label: "Demo Building" }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Demo hit failed", true);
      return;
    }
    showToast(`Demo virtual hit triggered on D${droneId} (nothing physical happens)`, true);
    refreshState();
  } catch (err) {
    showToast("Demo hit failed: " + err, true);
  }
}

async function clearVirtualHits() {
  try {
    const res = await fetch("/api/clear_hits", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{}",
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Reset hits failed", true);
      return;
    }
    showToast("Virtual hit states cleared", false);
    refreshState();
  } catch (err) {
    showToast("Reset hits failed: " + err, true);
  }
}

async function loadBuildings(forceRefresh = false) {
  const btn = document.getElementById("loadBuildingsBtn");
  if (btn) btn.disabled = true;
  try {
    const res = await fetch("/api/buildings/load", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ radius_m: 180.0, force_refresh: Boolean(forceRefresh) }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Failed to load OSM buildings", true);
      return;
    }
    const srcTxt = data.source === "fixture" ? "cached fixture (Overpass unreachable)" : String(data.source || "loaded");
    showToast(`Buildings loaded from ${srcTxt}: ${data.count} total (${data.unknown_height_count} unknown height block)`, false);
    refreshState();
  } catch (err) {
    showToast("Load buildings failed: " + err, true);
  } finally {
    if (btn && !relocateControlsLocked) btn.disabled = false;
  }
}

async function clearBuildings() {
  try {
    const res = await fetch("/api/buildings/clear", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{}",
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Clear buildings failed", true);
      return;
    }
    showToast("OSM building obstacles cleared", false);
    refreshState();
  } catch (err) {
    showToast("Clear buildings failed: " + err, true);
  }
}

async function toggleBuildingFlyOver(enabled) {
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ allow_building_fly_over: Boolean(enabled) }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Cannot change fly-over setting", true);
      refreshState();
      return;
    }
    showToast(`Building fly-over ${enabled ? "ON (known heights only)" : "OFF (all buildings block)"}`, false);
    refreshState();
  } catch (err) {
    showToast("Fly-over update failed: " + err, true);
  }
}

function droneColor(did) {
  const idx = Math.max(1, Number(did) || 1) - 1;
  return DRONE_COLORS[idx % DRONE_COLORS.length];
}

function showToast(msg, isErr = false) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.style.borderColor = isErr ? "#ef4444" : "#22d3ee";
  el.style.display = "block";
  clearTimeout(window._t);
  window._t = setTimeout(() => { el.style.display = "none"; }, 3500);
}

function updateLayerUI(statusText, badgeClass) {
  document.querySelectorAll("#layerBtns button").forEach((b) => {
    b.classList.toggle("active", b.dataset.layer === activeBaseKey);
  });
  const badge = document.getElementById("tileStatusBadge");
  if (badge && statusText) {
    badge.textContent = statusText;
    badge.className = "badge mono " + (badgeClass || "ok");
  }
  const retryRow = document.getElementById("tileRetryRow");
  if (retryRow) {
    retryRow.style.display = activeBaseKey === "offline" ? "flex" : "none";
  }
}

function setBaseLayer(key, opts = {}) {
  if (!map || !baseLayers || !baseLayers[key]) return;
  const target = baseLayers[key];
  if (key !== "offline") {
    preferredOnlineKey = key;
  }
  layerTileErrors = 0;
  layerTileLoads = 0;
  if (currentTileLayer !== target) {
    suppressLayerChangeEvent = true;
    try {
      if (currentTileLayer && map.hasLayer(currentTileLayer)) {
        map.removeLayer(currentTileLayer);
      }
      target.addTo(map);
      currentTileLayer = target;
    } finally {
      suppressLayerChangeEvent = false;
    }
  }
  activeBaseKey = key;
  if (key === "offline") {
    updateLayerUI(opts.fallback ? "OFFLINE FALLBACK" : "OFFLINE GRID", opts.fallback ? "warn" : "info");
  } else {
    updateLayerUI(`ONLINE (${key.toUpperCase()})`, "ok");
  }
}

function retryOnlineBaseLayer() {
  const retryKey = preferredOnlineKey || "osm";
  setBaseLayer(retryKey);
}

function initMapIfReady(lat, lon) {
  if (map) return;
  if (typeof L === "undefined") {
    showToast("Leaflet library failed to load", true);
    return;
  }
  map = L.map("map", { zoomControl: true }).setView([lat, lon], 18);
  map.attributionControl.setPrefix('<a href="https://leafletjs.com">Leaflet</a> | Building footprints &copy; OpenStreetMap contributors (ODbL)');

  baseLayers = {
    osm: L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
      maxZoom: 21,
      maxNativeZoom: 19,
      attribution: "&copy; OpenStreetMap contributors",
    }),
    esri: L.tileLayer("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}", {
      maxZoom: 21,
      maxNativeZoom: 19,
      attribution: "Tiles &copy; Esri &mdash; Source: Esri, Maxar, Earthstar Geographics, USDA FSA, USGS, Aerogrid, IGN, IGP, and the GIS User Community",
    }),
    swisstopo: L.tileLayer("https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/{z}/{x}/{y}.jpeg", {
      maxZoom: 21,
      maxNativeZoom: 20,
      attribution: "&copy; swisstopo (SWISSIMAGE)",
    }),
    offline: L.tileLayer("/tiles/offline/{z}/{x}/{y}.png", {
      maxZoom: 21,
      attribution: "Offline Grid (SwarmNet v2 local tiles)",
    }),
  };

  Object.entries(baseLayers).forEach(([key, layer]) => {
    if (key === "offline") return;
    layer.on("tileload", () => {
      if (activeBaseKey !== key) return;
      layerTileLoads += 1;
      layerTileErrors = 0;
      updateLayerUI(`ONLINE (${key.toUpperCase()})`, "ok");
    });
    layer.on("tileerror", () => {
      if (activeBaseKey !== key) return;
      layerTileErrors += 1;
      if (navigator.onLine === false || (layerTileErrors >= 2 && layerTileLoads === 0) || layerTileErrors >= 4) {
        setBaseLayer("offline", { fallback: true });
        showToast("Tile provider unreachable — switched to Offline Grid fallback", true);
      }
    });
  });

  const controlLayers = {
    "OSM Streets": baseLayers.osm,
    "Satellite (Esri)": baseLayers.esri,
    "Satellite CH (swisstopo)": baseLayers.swisstopo,
    "Offline Grid": baseLayers.offline,
  };
  layerControl = L.control.layers(controlLayers, null, { collapsed: false }).addTo(map);
  map.on("baselayerchange", (ev) => {
    if (suppressLayerChangeEvent) return;
    const found = Object.entries(baseLayers).find(([, lyr]) => lyr === ev.layer);
    if (found) {
      const [key] = found;
      currentTileLayer = ev.layer;
      if (key !== "offline") preferredOnlineKey = key;
      activeBaseKey = key;
      layerTileErrors = 0;
      layerTileLoads = 0;
      updateLayerUI(key === "offline" ? "OFFLINE GRID" : `ONLINE (${key.toUpperCase()})`, key === "offline" ? "info" : "ok");
    }
  });

  if (navigator.onLine === false) {
    setBaseLayer("offline", { fallback: true });
  } else {
    setBaseLayer("esri");
  }

  map.on("zoomend", () => {
    relayoutDroneMarkers();
  });

  map.on("mousemove", (ev) => {
    const el = document.getElementById("cursorReadout");
    if (!el || !activeHomeLatLonAlt) return;
    const g = wgs84Geodesic(activeHomeLatLonAlt[0], activeHomeLatLonAlt[1], ev.latlng.lat, ev.latlng.lng);
    const txt = formatGeodesicText(g.distance_m, g.bearing_deg);
    if (g.distance_m <= 250.0) {
      const rad = g.bearing_deg * Math.PI / 180.0;
      const east = g.distance_m * Math.sin(rad);
      const north = g.distance_m * Math.cos(rad);
      el.textContent = `Cursor: ${txt} | ENU (${east.toFixed(1)}, ${north.toFixed(1)}) m`;
    } else {
      el.textContent = `Cursor: ${txt} from active home (outside ±250m Gazebo flat plane)`;
    }
  });

  map.on("click", async (ev) => {
    if (relocateControlsLocked) {
      showToast("Relocation in progress (~110 s) — controls disabled until fleet is ready", true);
      return;
    }
    const pt = { lat: ev.latlng.lat, lon: ev.latlng.lng };
    if (clickMode === "nofly") {
      draftNoflyPts.push(pt);
      renderDraftNoflyPolygon();
      return;
    }
    if (clickMode === "route") {
      plannedWaypoints.push(pt);
      await refreshPlannedRoutePreview();
      return;
    }
    try {
      const res = await fetch("/api/goal", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(pt),
      });
      const data = await res.json();
      if (!res.ok || !data.ok) {
        showToast(data.error || "Goal rejected", true);
      } else {
        showToast(`Goal sent: (${pt.lat.toFixed(6)}, ${pt.lon.toFixed(6)})`, false);
      }
      refreshState();
    } catch (err) {
      showToast("Failed to send goal: " + err, true);
    }
  });
}

function setClickMode(mode) {
  if (relocateControlsLocked) return;
  clickMode = (mode === "route" || mode === "nofly") ? mode : "goal";
  document.getElementById("modeGoalBtn").classList.toggle("active", clickMode === "goal");
  document.getElementById("modeRouteBtn").classList.toggle("active", clickMode === "route");
  const nBtn = document.getElementById("modeNoflyBtn");
  if (nBtn) nBtn.classList.toggle("active", clickMode === "nofly");
  showToast(
    clickMode === "nofly"
      ? "Draw Polygon: click 3+ points inside +-250m ground plane, then Finish Zone"
      : (clickMode === "route" ? "Route Mode: click map points, then press Start Route" : "Click-to-Go Mode active"),
    false
  );
}

function renderDraftNoflyPolygon() {
  if (!map) return;
  draftNoflyMarkers.forEach((mk) => map.removeLayer(mk));
  draftNoflyMarkers = draftNoflyPts.map((p, idx) =>
    L.circleMarker([p.lat, p.lon], {
      radius: 5,
      color: "#a855f7",
      fillColor: "#c084fc",
      fillOpacity: 0.95,
    }).bindTooltip(`NF${idx + 1}`, { permanent: true, direction: "top", offset: [0, -5], className: "swarm-label" }).addTo(map)
  );
  if (draftNoflyPoly) { map.removeLayer(draftNoflyPoly); draftNoflyPoly = null; }
  if (draftNoflyPts.length >= 2) {
    const coords = draftNoflyPts.map((p) => [p.lat, p.lon]);
    draftNoflyPoly = L.polygon(coords, {
      color: "#a855f7",
      weight: 2,
      dashArray: "5,5",
      fillColor: "#a855f7",
      fillOpacity: 0.14,
    }).addTo(map);
  }
}

function undoDraftNoflyVertex() {
  if (draftNoflyPts.length === 0) return;
  draftNoflyPts.pop();
  renderDraftNoflyPolygon();
}

function clearDraftNoflyPolygon() {
  draftNoflyPts = [];
  if (map) {
    draftNoflyMarkers.forEach((mk) => map.removeLayer(mk));
    if (draftNoflyPoly) map.removeLayer(draftNoflyPoly);
  }
  draftNoflyMarkers = [];
  draftNoflyPoly = null;
}

async function submitNoflyZones(zonesPayload) {
  const warnEl = document.getElementById("noflyWarnBanner");
  try {
    const res = await fetch("/api/nofly", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ zones: zonesPayload }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      if (warnEl) {
        warnEl.textContent = data.error || "No-fly zone rejected";
        warnEl.style.display = "block";
      }
      showToast(data.error || "No-fly zone rejected", true);
      return false;
    }
    if (warnEl) warnEl.style.display = "none";
    showToast(`Virtual no-fly zones updated (${zonesPayload.length})`, false);
    refreshState();
    return true;
  } catch (err) {
    showToast("No-fly zone update failed: " + err, true);
    return false;
  }
}

async function finishDraftNoflyZone() {
  if (draftNoflyPts.length < 3) {
    showToast("Click at least 3 vertices to define a virtual no-fly polygon", true);
    return;
  }
  const existing = authoritativeNoflyZones.map((z) => ({
    id: z.id,
    label: z.label,
    waypoints: (z.polygon_latlon || []).map((ll) => ({ lat: ll[0], lon: ll[1] })),
  }));
  const nextId = `nfz-${existing.length + 1}`;
  existing.push({ id: nextId, label: nextId, waypoints: draftNoflyPts });
  if (await submitNoflyZones(existing)) {
    clearDraftNoflyPolygon();
    setClickMode("goal");
  }
}

async function deleteNoflyZone(idx) {
  const kept = authoritativeNoflyZones
    .filter((_, i) => i !== idx)
    .map((z) => ({
      id: z.id,
      label: z.label,
      waypoints: (z.polygon_latlon || []).map((ll) => ({ lat: ll[0], lon: ll[1] })),
    }));
  await submitNoflyZones(kept);
}

async function clearAllNoflyZones() {
  clearDraftNoflyPolygon();
  await submitNoflyZones([]);
}

function clearPlannedPreviewLayers() {
  if (plannedPreviewLine && map) { map.removeLayer(plannedPreviewLine); plannedPreviewLine = null; }
  plannedWpMarkers.forEach((m) => { if (map) map.removeLayer(m); });
  plannedWpMarkers = [];
}

function renderPlannedMarkers(isValid) {
  if (!map) return;
  plannedWpMarkers.forEach((m) => map.removeLayer(m));
  plannedWpMarkers = plannedWaypoints.map((pt, idx) =>
    L.circleMarker([pt.lat, pt.lon], {
      radius: 6,
      color: isValid ? "#0f172a" : "#7f1d1d",
      weight: 2,
      fillColor: isValid ? "#22d3ee" : "#ef4444",
      fillOpacity: 0.95,
    }).bindTooltip(`W${idx + 1}`, { permanent: true, direction: "top", offset: [0, -6], className: "swarm-label" }).addTo(map)
  );
}

async function refreshPlannedRoutePreview() {
  document.getElementById("routeWpCount").textContent = String(plannedWaypoints.length);
  const warnEl = document.getElementById("routeWarnBanner");
  if (plannedWaypoints.length === 0) {
    clearPlannedPreviewLayers();
    document.getElementById("routeDistLabel").textContent = "-";
    document.getElementById("routeEtaLabel").textContent = "-";
    document.getElementById("routeCornerLabel").textContent = "-";
    warnEl.style.display = "none";
    return;
  }
  try {
    const res = await fetch("/api/route/preview", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ waypoints: plannedWaypoints }),
    });
    const data = await res.json();
    if (!res.ok) {
      renderPlannedMarkers(false);
      warnEl.textContent = data.error || "Route preview unavailable";
      warnEl.style.display = "block";
      return;
    }
    const valid = Boolean(data.geofence_ok);
    document.getElementById("routeDistLabel").textContent = data.total_distance_m != null ? `${Number(data.total_distance_m).toFixed(1)} m` : "-";
    const etaPrefix = data.eta_is_approximate ? "~" : "";
    document.getElementById("routeEtaLabel").textContent = data.eta_s != null ? `${etaPrefix}${Number(data.eta_s).toFixed(1)} s` : "-";
    document.getElementById("routeCornerLabel").textContent = data.min_corner_speed_mps != null ? `${Number(data.min_corner_speed_mps).toFixed(2)} m/s` : "-";
    if (!valid) {
      warnEl.textContent = data.geofence_reason || "Route rejected by geofence";
      warnEl.style.display = "block";
      if (data.can_relocate && data.relocate_offer) {
        showRelocateOffer(data.relocate_offer);
      }
    } else {
      warnEl.style.display = "none";
    }
    renderPlannedMarkers(valid);
    const pts = Array.isArray(data.path_latlon) ? data.path_latlon : [];
    if (map) {
      if (pts.length >= 2) {
        if (!plannedPreviewLine) {
          plannedPreviewLine = L.polyline(pts, {
            color: valid ? "#22d3ee" : "#ef4444",
            weight: 3,
            dashArray: "6,6",
          }).addTo(map);
        } else {
          plannedPreviewLine.setLatLngs(pts).setStyle({ color: valid ? "#22d3ee" : "#ef4444" });
        }
      } else if (plannedPreviewLine) {
        map.removeLayer(plannedPreviewLine);
        plannedPreviewLine = null;
      }
    }
  } catch (err) {
    renderPlannedMarkers(false);
    warnEl.textContent = "Preview failed: " + err;
    warnEl.style.display = "block";
  }
}

function undoPlannedWaypoint() {
  if (plannedWaypoints.length === 0) return;
  plannedWaypoints.pop();
  refreshPlannedRoutePreview();
}

function clearPlannedRoute() {
  plannedWaypoints = [];
  refreshPlannedRoutePreview();
}

async function startPlannedRoute() {
  if (plannedWaypoints.length === 0) {
    showToast("Add waypoints in Route Mode first", true);
    return;
  }
  try {
    const res = await fetch("/api/route", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ waypoints: plannedWaypoints }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Route rejected", true);
      return;
    }
    showToast(`Route started (${plannedWaypoints.length} waypoints, ETA ${data.eta_s ?? "-"}s)`, false);
    clearPlannedRoute();
    refreshState();
  } catch (err) {
    showToast("Start route failed: " + err, true);
  }
}

window.addEventListener("offline", () => {
  if (activeBaseKey !== "offline") {
    setBaseLayer("offline", { fallback: true });
    showToast("Network offline — switched to Offline Grid fallback", true);
  }
});
window.addEventListener("online", () => {
  updateLayerUI(activeBaseKey === "offline" ? "OFFLINE GRID (ONLINE READY)" : `ONLINE (${activeBaseKey.toUpperCase()})`, "info");
});

async function setLeadDrone(did) {
  try {
    const res = await fetch("/api/lead", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ id: did }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Lead selection failed", true);
    } else {
      showToast(did === 0 ? "Returned to waypoint mode" : `Lead drone -> Drone ${did}`, false);
    }
    refreshState();
  } catch (err) {
    showToast("Lead selection failed: " + err, true);
  }
}

const cameraSlots = [
  { droneId: 1, source: "gz", streaming: false },
  { droneId: 1, source: "phone", streaming: false },
];
let slot2Visible = false;
let knownNDrones = 0;

function ensureCameraDroneSelectors(nDrones) {
  const n = Math.max(1, Number(nDrones) || 5);
  if (n === knownNDrones) return;
  knownNDrones = n;
  for (let idx = 0; idx < 2; idx++) {
    const sel = document.getElementById(`camDroneSel${idx}`);
    if (!sel) continue;
    const prev = Number(sel.value) || cameraSlots[idx].droneId || 1;
    let opts = "";
    for (let d = 1; d <= n; d++) {
      opts += `<option value="${d}">Drone ${d}</option>`;
    }
    sel.innerHTML = opts;
    const chosen = Math.min(n, Math.max(1, prev));
    sel.value = String(chosen);
    cameraSlots[idx].droneId = chosen;
  }
}

function openCameraDock() {
  document.getElementById("cameraDock").style.display = "block";
  if (knownNDrones === 0) ensureCameraDroneSelectors(5);
}

function toggleSlot2() {
  slot2Visible = !slot2Visible;
  document.getElementById("camSlot1").style.display = slot2Visible ? "flex" : "none";
  document.getElementById("toggleSlot2Btn").textContent = slot2Visible ? "Hide Slot 2" : "+ Slot 2";
  if (!slot2Visible) {
    stopCameraSlot(1);
  } else {
    openCameraDock();
    connectCameraSlot(1);
  }
}

function connectCameraSlot(idx, overrideDid = null, overrideSrc = null) {
  openCameraDock();
  if (idx === 1 && !slot2Visible) {
    slot2Visible = true;
    document.getElementById("camSlot1").style.display = "flex";
    document.getElementById("toggleSlot2Btn").textContent = "Hide Slot 2";
  }
  const dSel = document.getElementById(`camDroneSel${idx}`);
  const sSel = document.getElementById(`camSrcSel${idx}`);
  const did = overrideDid != null ? Number(overrideDid) : (Number(dSel.value) || cameraSlots[idx].droneId || 1);
  const src = overrideSrc || (sSel ? sSel.value : cameraSlots[idx].source) || (idx === 0 ? "gz" : "phone");
  cameraSlots[idx].droneId = did;
  cameraSlots[idx].source = src;
  cameraSlots[idx].streaming = true;
  if (dSel && dSel.options.length > 0) dSel.value = String(did);
  if (sSel) sSel.value = src;

  const img = document.getElementById(`camImg${idx}`);
  img.style.display = "block";
  img.src = `/api/camera/stream?id=${encodeURIComponent(did)}&src=${encodeURIComponent(src)}&slot=${idx}&t=${Date.now()}`;
  const badge = document.getElementById(`camBadge${idx}`);
  badge.textContent = "CONNECTING";
  badge.className = "badge mono info";
  document.getElementById(`camStatus${idx}`).textContent = `Requesting /drone_${did}/camera/${src}/image_raw/compressed...`;
}

function onSlotConfigChanged(idx) {
  const dSel = document.getElementById(`camDroneSel${idx}`);
  const sSel = document.getElementById(`camSrcSel${idx}`);
  cameraSlots[idx].droneId = Number(dSel.value) || 1;
  cameraSlots[idx].source = sSel.value || "gz";
  if (cameraSlots[idx].streaming) {
    connectCameraSlot(idx);
  }
}

function stopCameraSlot(idx) {
  cameraSlots[idx].streaming = false;
  const img = document.getElementById(`camImg${idx}`);
  if (img) {
    img.removeAttribute("src");
    img.style.display = "none";
  }
  const badge = document.getElementById(`camBadge${idx}`);
  if (badge) {
    badge.textContent = "IDLE";
    badge.className = "badge mono";
  }
  const st = document.getElementById(`camStatus${idx}`);
  if (st) st.textContent = `Slot ${idx + 1} idle`;
  try {
    fetch("/api/camera/stop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ slot: idx }),
      keepalive: true,
    });
  } catch (_err) {}
}

function closeCameraDock() {
  for (let idx = 0; idx < 2; idx++) {
    cameraSlots[idx].streaming = false;
    const img = document.getElementById(`camImg${idx}`);
    if (img) {
      img.removeAttribute("src");
      img.style.display = "none";
    }
    const badge = document.getElementById(`camBadge${idx}`);
    if (badge) {
      badge.textContent = "IDLE";
      badge.className = "badge mono";
    }
    const st = document.getElementById(`camStatus${idx}`);
    if (st) st.textContent = `Slot ${idx + 1} idle`;
  }
  document.getElementById("cameraDock").style.display = "none";
  try {
    fetch("/api/camera/stop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{}",
      keepalive: true,
    });
  } catch (_err) {}
}
window.addEventListener("beforeunload", closeCameraDock);

async function onDroneClicked(did) {
  connectCameraSlot(0, did, cameraSlots[0].source || "gz");
  await setLeadDrone(did);
}

function computeTeleopVector() {
  if (btnTeleopDir) {
    const bmag = Math.hypot(btnTeleopDir[0], btnTeleopDir[1]);
    if (bmag === 0) return [0, 0];
    return [(btnTeleopDir[0] / bmag) * currentTargetSpeedMps, (btnTeleopDir[1] / bmag) * currentTargetSpeedMps];
  }
  let dx = 0;
  let dy = 0;
  if (heldKeys.has("w") || heldKeys.has("arrowup")) dy += 1;
  if (heldKeys.has("s") || heldKeys.has("arrowdown")) dy -= 1;
  if (heldKeys.has("d") || heldKeys.has("arrowright")) dx += 1;
  if (heldKeys.has("a") || heldKeys.has("arrowleft")) dx -= 1;
  const mag = Math.hypot(dx, dy);
  if (mag === 0) return [0, 0];
  return [(dx / mag) * currentTargetSpeedMps, (dy / mag) * currentTargetSpeedMps];
}

async function postTeleop(vx, vy) {
  document.getElementById("teleopVec").textContent = `(${vx.toFixed(2)}, ${vy.toFixed(2)}) m/s`;
  try {
    await fetch("/api/teleop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ vx, vy }),
    });
  } catch (_err) {}
}

function syncTeleopLoop() {
  const [vx, vy] = computeTeleopVector();
  const active = vx !== 0 || vy !== 0;
  if (active && !activeLeadDroneId) {
    showToast("Select a lead drone first before teleop", true);
    stopAllTeleop();
    return;
  }
  const changed = vx !== lastTeleopSent[0] || vy !== lastTeleopSent[1];
  lastTeleopSent = [vx, vy];
  if (active) {
    if (changed || !teleopTimer) postTeleop(vx, vy);
    if (!teleopTimer) {
      teleopTimer = setInterval(() => {
        const [kx, ky] = computeTeleopVector();
        if (kx === 0 && ky === 0) {
          stopAllTeleop();
        } else {
          postTeleop(kx, ky);
        }
      }, TELEOP_KEEPALIVE_MS);
    }
  } else {
    if (teleopTimer) {
      clearInterval(teleopTimer);
      teleopTimer = null;
    }
    if (changed) postTeleop(0, 0);
  }
}

function startBtnTeleopDir(dx, dy) {
  btnTeleopDir = [dx, dy];
  syncTeleopLoop();
}

function stopBtnTeleop() {
  if (!btnTeleopDir) return;
  btnTeleopDir = null;
  syncTeleopLoop();
}

function stopAllTeleop() {
  heldKeys.clear();
  btnTeleopDir = null;
  if (teleopTimer) {
    clearInterval(teleopTimer);
    teleopTimer = null;
  }
  if (lastTeleopSent[0] !== 0 || lastTeleopSent[1] !== 0) {
    lastTeleopSent = [0, 0];
    postTeleop(0, 0);
  }
  document.getElementById("teleopVec").textContent = "(0.00, 0.00) m/s";
}

const TELEOP_KEYS = new Set(["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"]);
window.addEventListener("keydown", (ev) => {
  const tag = (ev.target && ev.target.tagName) ? ev.target.tagName.toLowerCase() : "";
  if (tag === "input" || tag === "textarea" || tag === "select") return;
  const k = ev.key.toLowerCase();
  if (k === " " || k === "x") {
    if (activeLeadDroneId) ev.preventDefault();
    stopAllTeleop();
    return;
  }
  if (!TELEOP_KEYS.has(k)) return;
  if (activeLeadDroneId) ev.preventDefault();
  if (ev.repeat) return;
  heldKeys.add(k);
  syncTeleopLoop();
});
window.addEventListener("keyup", (ev) => {
  const k = ev.key.toLowerCase();
  if (!heldKeys.delete(k)) return;
  syncTeleopLoop();
});
window.addEventListener("blur", stopAllTeleop);

async function cancelMission() {
  try {
    const res = await fetch("/api/cancel", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" });
    const data = await res.json();
    showToast(data.message || "Cancel sent", !res.ok);
    refreshState();
  } catch (err) {
    showToast("Cancel failed: " + err, true);
  }
}

async function sendCorridorAction(action) {
  try {
    const res = await fetch("/api/corridor_action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || `Corridor action ${action} failed`, true);
      return;
    }
    showToast(`Corridor response applied: ${action}`, false);
    refreshState();
  } catch (err) {
    showToast("Corridor action failed: " + err, true);
  }
}

async function sendArrivalAction(action) {
  try {
    const res = await fetch("/api/arrival_action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || `Arrival action '${action}' failed`, true);
      refreshState();
      return;
    }
    if (action === "add_waypoint") {
      clearPlannedRoute();
      setClickMode("route");
      showToast("Chained from hold: click new waypoint(s) and press Start Route (or Click-to-Go)", false);
    } else if (action === "return_home") {
      clearPlannedRoute();
      showToast("Returning fleet to mission home", false);
    } else {
      clearPlannedRoute();
      setClickMode("goal");
      showToast("Mission finished; fleet holding position", false);
    }
    refreshState();
  } catch (err) {
    showToast("Arrival action failed: " + err, true);
  }
}

async function setPreset(preset) {
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ formation_preset: preset }),
    });
    const data = await res.json();
    showToast(res.ok ? `Preset -> ${preset.toUpperCase()}` : (data.error || "Failed"), !res.ok);
    refreshState();
  } catch (err) {
    showToast("Preset update failed: " + err, true);
  }
}

function updateSpacingWarningUI(val, errMsg = "") {
  const banner = document.getElementById("spacingWarnBanner");
  if (!banner) return;
  if (errMsg) {
    banner.textContent = errMsg;
    banner.style.borderColor = "rgba(239, 68, 68, 0.7)";
    banner.style.background = "rgba(127, 29, 29, 0.28)";
    banner.style.color = "#fecaca";
    banner.style.display = "block";
    return;
  }
  if (Number.isFinite(val) && val >= MIN_SPACING_UI_M && val < WARN_SPACING_UI_M) {
    banner.textContent = "Warning: spacing < 2.0 m reduces inter-drone margin (min 1.5 m).";
    banner.style.borderColor = "rgba(245, 158, 11, 0.65)";
    banner.style.background = "rgba(245, 158, 11, 0.14)";
    banner.style.color = "#fde68a";
    banner.style.display = "block";
    return;
  }
  banner.style.display = "none";
}

function syncSpacingControlDOM(val) {
  const sliderEl = document.getElementById("spacingSlider");
  const numEl = document.getElementById("spacingInput");
  if (sliderEl) sliderEl.value = String(Math.max(MIN_SPACING_UI_M, Math.min(5.0, val)).toFixed(2));
  if (numEl) numEl.value = String(Number(val).toFixed(2));
}

function onSpacingSliderInput(raw) {
  const v = Number(raw);
  if (!Number.isFinite(v)) return;
  const clamped = Math.max(MIN_SPACING_UI_M, v);
  spacingInputsDirty = true;
  spacingRejectError = "";
  const numEl = document.getElementById("spacingInput");
  if (numEl) numEl.value = clamped.toFixed(2);
  updateSpacingWarningUI(clamped, "");
  if (spacingCommitTimer) clearTimeout(spacingCommitTimer);
  spacingCommitTimer = setTimeout(() => {
    commitSpacingValue(clamped);
  }, 150);
}

function onSpacingNumberInput(raw) {
  spacingInputsDirty = true;
  spacingRejectError = "";
  const v = Number(raw);
  if (!Number.isFinite(v)) return;
  if (v < MIN_SPACING_UI_M) {
    updateSpacingWarningUI(v, `Spacing below ${MIN_SPACING_UI_M.toFixed(1)} m is not allowed.`);
    return;
  }
  const sliderEl = document.getElementById("spacingSlider");
  if (sliderEl) sliderEl.value = String(Math.max(MIN_SPACING_UI_M, Math.min(5.0, v)).toFixed(2));
  updateSpacingWarningUI(v, "");
}

function applySpacingInput() {
  const numEl = document.getElementById("spacingInput");
  if (!numEl) return;
  commitSpacingValue(numEl.value);
}

async function commitSpacingValue(raw) {
  if (spacingCommitTimer) {
    clearTimeout(spacingCommitTimer);
    spacingCommitTimer = null;
  }
  const val = Number(raw);
  if (!Number.isFinite(val) || val < MIN_SPACING_UI_M) {
    const msg = `Formation spacing minimum is ${MIN_SPACING_UI_M.toFixed(1)} m`;
    spacingRejectError = msg;
    spacingInputsDirty = false;
    syncSpacingControlDOM(lastAuthoritativeSpacing);
    updateSpacingWarningUI(lastAuthoritativeSpacing, msg);
    showToast(msg, true);
    return;
  }
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ spacing_m: val }),
    });
    const data = await res.json();
    if (!res.ok || data.error) {
      const errMsg = data.error || "Spacing change rejected";
      spacingRejectError = errMsg;
      spacingInputsDirty = false;
      syncSpacingControlDOM(lastAuthoritativeSpacing);
      updateSpacingWarningUI(lastAuthoritativeSpacing, errMsg);
      showToast(errMsg, true);
    } else {
      spacingRejectError = "";
      spacingInputsDirty = false;
      lastAuthoritativeSpacing = val;
      updateSpacingWarningUI(val, "");
      showToast(`Spacing -> ${val.toFixed(2)} m (ramping smoothly)`, false);
    }
    refreshState();
  } catch (err) {
    spacingRejectError = "Spacing update failed: " + err;
    spacingInputsDirty = false;
    updateSpacingWarningUI(lastAuthoritativeSpacing, spacingRejectError);
    showToast(spacingRejectError, true);
  }
}

function updateSpeedWarningUI(val, errMsg = "") {
  const banner = document.getElementById("speedWarnBanner");
  if (!banner) return;
  if (errMsg) {
    banner.textContent = errMsg;
    banner.style.borderColor = "rgba(239, 68, 68, 0.7)";
    banner.style.background = "rgba(127, 29, 29, 0.28)";
    banner.style.color = "#fecaca";
    banner.style.display = "block";
    return;
  }
  if (Number.isFinite(val) && val <= 1e-6) {
    banner.textContent = "0.00 m/s: fleet held in place smoothly (raise slider to resume).";
    banner.style.borderColor = "rgba(34, 211, 238, 0.65)";
    banner.style.background = "rgba(14, 116, 144, 0.22)";
    banner.style.color = "#e0f2fe";
    banner.style.display = "block";
    return;
  }
  if (Number.isFinite(val) && val > currentSafeMaxSpeedMps + 1e-6) {
    banner.textContent = `Warning: ${val.toFixed(2)} m/s exceeds measured safe max (${currentSafeMaxSpeedMps.toFixed(2)} m/s).`;
    banner.style.borderColor = "rgba(245, 158, 11, 0.65)";
    banner.style.background = "rgba(245, 158, 11, 0.14)";
    banner.style.color = "#fde68a";
    banner.style.display = "block";
    return;
  }
  banner.style.display = "none";
}

function syncSpeedControlDOM(val, hardCap = currentHardCapMps) {
  const sliderEl = document.getElementById("speedSlider");
  const numEl = document.getElementById("speedInput");
  if (sliderEl) {
    sliderEl.max = String(Number(hardCap).toFixed(2));
    sliderEl.value = String(Math.max(0.0, Math.min(hardCap, val)).toFixed(2));
  }
  if (numEl) {
    numEl.max = String(Number(hardCap).toFixed(2));
    numEl.value = String(Number(val).toFixed(2));
  }
}

function onSpeedSliderInput(raw) {
  const v = Number(raw);
  if (!Number.isFinite(v)) return;
  const clamped = Math.max(0.0, Math.min(currentHardCapMps, v));
  speedInputsDirty = true;
  speedRejectError = "";
  const numEl = document.getElementById("speedInput");
  if (numEl) numEl.value = clamped.toFixed(2);
  updateSpeedWarningUI(clamped, "");
  if (speedCommitTimer) clearTimeout(speedCommitTimer);
  speedCommitTimer = setTimeout(() => {
    commitSpeedValue(clamped);
  }, 120);
}

function onSpeedNumberInput(raw) {
  speedInputsDirty = true;
  speedRejectError = "";
  const v = Number(raw);
  if (!Number.isFinite(v)) return;
  if (v < 0.0 || v > currentHardCapMps) {
    updateSpeedWarningUI(v, `Speed must be in [0.0, ${currentHardCapMps.toFixed(2)}] m/s.`);
    return;
  }
  const sliderEl = document.getElementById("speedSlider");
  if (sliderEl) sliderEl.value = String(v.toFixed(2));
  updateSpeedWarningUI(v, "");
}

function applySpeedInput() {
  const numEl = document.getElementById("speedInput");
  if (!numEl) return;
  commitSpeedValue(numEl.value);
}

async function commitSpeedValue(raw) {
  if (speedCommitTimer) {
    clearTimeout(speedCommitTimer);
    speedCommitTimer = null;
  }
  const val = Number(raw);
  if (!Number.isFinite(val) || val < 0.0 || val > currentHardCapMps) {
    const msg = `Speed must be within [0.0, ${currentHardCapMps.toFixed(2)}] m/s`;
    speedRejectError = msg;
    speedInputsDirty = false;
    syncSpeedControlDOM(lastAuthoritativeSpeed, currentHardCapMps);
    updateSpeedWarningUI(lastAuthoritativeSpeed, msg);
    showToast(msg, true);
    return;
  }
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ target_speed_mps: val }),
    });
    const data = await res.json();
    if (!res.ok || data.error) {
      const errMsg = data.error || "Speed update rejected";
      speedRejectError = errMsg;
      speedInputsDirty = false;
      syncSpeedControlDOM(lastAuthoritativeSpeed, currentHardCapMps);
      updateSpeedWarningUI(lastAuthoritativeSpeed, errMsg);
      showToast(errMsg, true);
    } else {
      speedRejectError = "";
      speedInputsDirty = false;
      lastAuthoritativeSpeed = val;
      currentTargetSpeedMps = val;
      updateSpeedWarningUI(val, "");
      showToast(val <= 1e-6 ? "Target speed -> 0.00 m/s (hold)" : `Target speed -> ${val.toFixed(2)} m/s`, false);
    }
    refreshState();
  } catch (err) {
    speedRejectError = "Speed update failed: " + err;
    speedInputsDirty = false;
    updateSpeedWarningUI(lastAuthoritativeSpeed, speedRejectError);
    showToast(speedRejectError, true);
  }
}

function centerOnFleet() {
  if (!map || !window._lastCenterLatLon) return;
  map.setView(window._lastCenterLatLon, Math.max(map.getZoom(), 18));
}

function fitAllDrones() {
  if (!map) return;
  const pts = [];
  for (const did of Object.keys(latestDronesSnapshot || {}).sort((a, b) => Number(a) - Number(b))) {
    const d = latestDronesSnapshot[did];
    if (d && Array.isArray(d.latlon) && Number.isFinite(d.latlon[0]) && Number.isFinite(d.latlon[1])) {
      pts.push([d.latlon[0], d.latlon[1]]);
    }
  }
  if (pts.length === 0) {
    if (window._lastCenterLatLon) {
      map.setView(window._lastCenterLatLon, 18);
    } else {
      showToast("No drone positions available yet", true);
    }
    return;
  }
  if (pts.length === 1) {
    map.setView(pts[0], 19);
  } else {
    map.fitBounds(L.latLngBounds(pts), { padding: [80, 80], maxZoom: 20 });
  }
  relayoutDroneMarkers();
  showToast(`Fitted map to ${pts.length} drone(s)`, false);
}

function markFenceInputsDirty() {
  fenceInputsDirty = true;
}

function ensureFenceDragMarker(lat, lon) {
  if (!map) return;
  if (!dragFenceMode) {
    if (fenceDragMarker) {
      map.removeLayer(fenceDragMarker);
      fenceDragMarker = null;
    }
    return;
  }
  if (!fenceDragMarker) {
    const icon = L.divIcon({ className: "fence-drag-icon", iconSize: [16, 16], iconAnchor: [8, 8] });
    fenceDragMarker = L.marker([lat, lon], { draggable: true, icon })
      .bindTooltip("Drag geofence center", { className: "swarm-label" })
      .addTo(map);
    fenceDragMarker.on("click", (ev) => L.DomEvent.stopPropagation(ev));
    fenceDragMarker.on("dragstart", () => {
      draggingFence = true;
    });
    fenceDragMarker.on("drag", (ev) => {
      const ll = ev.target.getLatLng();
      document.getElementById("fenceLatInput").value = ll.lat.toFixed(7);
      document.getElementById("fenceLonInput").value = ll.lng.toFixed(7);
      if (geofenceCircle) {
        const rad = Number(document.getElementById("fenceRadiusInput").value) || (lastAuthoritativeFence ? lastAuthoritativeFence.radius_m : 150.0);
        geofenceCircle.setLatLng([ll.lat, ll.lng]);
        geofenceCircle.setRadius(rad);
      }
    });
    fenceDragMarker.on("dragend", async (ev) => {
      draggingFence = false;
      const ll = ev.target.getLatLng();
      const rad = Number(document.getElementById("fenceRadiusInput").value) || (lastAuthoritativeFence ? lastAuthoritativeFence.radius_m : 150.0);
      await submitGeofenceParams({
        geofence_center_lat: ll.lat,
        geofence_center_lon: ll.lng,
        geofence_radius_m: rad,
      });
    });
  } else if (!draggingFence) {
    fenceDragMarker.setLatLng([lat, lon]);
  }
}

function toggleDragFence() {
  dragFenceMode = !dragFenceMode;
  document.getElementById("dragFenceBtn").classList.toggle("active", dragFenceMode);
  if (lastAuthoritativeFence) {
    ensureFenceDragMarker(lastAuthoritativeFence.lat, lastAuthoritativeFence.lon);
  }
  showToast(dragFenceMode ? "Drag the cyan handle to move geofence center" : "Geofence drag handle hidden", false);
}

async function submitGeofenceParams(payload) {
  try {
    const res = await fetch("/api/params", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      fenceInputsDirty = false;
      if (lastAuthoritativeFence) {
        if (geofenceCircle) {
          geofenceCircle.setLatLng([lastAuthoritativeFence.lat, lastAuthoritativeFence.lon]);
          geofenceCircle.setRadius(lastAuthoritativeFence.radius_m);
        }
        ensureFenceDragMarker(lastAuthoritativeFence.lat, lastAuthoritativeFence.lon);
      }
      if (data.can_relocate && data.relocate_offer) {
        showRelocateOffer(data.relocate_offer);
        showToast(`${data.relocate_offer.readout} is outside ±250m plane — relocate simulation to move there`, true);
      } else {
        showToast(data.error || "Geofence update rejected", true);
      }
    } else {
      fenceInputsDirty = false;
      dismissRelocateOffer();
      showToast("Geofence updated", false);
    }
    refreshState();
  } catch (err) {
    fenceInputsDirty = false;
    showToast("Geofence update failed: " + err, true);
  }
}

function wgs84Geodesic(lat1Deg, lon1Deg, lat2Deg, lon2Deg) {
  const a = 6378137.0;
  const f = 1.0 / 298.257223563;
  const b = (1.0 - f) * a;
  const toRad = Math.PI / 180.0;
  const phi1 = lat1Deg * toRad;
  const phi2 = lat2Deg * toRad;
  const U1 = Math.atan((1 - f) * Math.tan(phi1));
  const U2 = Math.atan((1 - f) * Math.tan(phi2));
  const L = (lon2Deg - lon1Deg) * toRad;
  const sinU1 = Math.sin(U1), cosU1 = Math.cos(U1);
  const sinU2 = Math.sin(U2), cosU2 = Math.cos(U2);
  let lam = L;
  let lamPrev = 0;
  let sinSigma = 0, cosSigma = 0, sigma = 0, sinAlpha = 0, cos2Alpha = 0, cos2SigmaM = 0;
  let iters = 100;
  do {
    const sinLam = Math.sin(lam), cosLam = Math.cos(lam);
    const t1 = cosU2 * sinLam;
    const t2 = cosU1 * sinU2 - sinU1 * cosU2 * cosLam;
    sinSigma = Math.sqrt(t1 * t1 + t2 * t2);
    if (sinSigma === 0) return { distance_m: 0.0, bearing_deg: 0.0 };
    cosSigma = sinU1 * sinU2 + cosU1 * cosU2 * cosLam;
    sigma = Math.atan2(sinSigma, cosSigma);
    sinAlpha = (cosU1 * cosU2 * sinLam) / sinSigma;
    cos2Alpha = 1 - sinAlpha * sinAlpha;
    cos2SigmaM = cos2Alpha !== 0 ? (cosSigma - (2 * sinU1 * sinU2) / cos2Alpha) : 0;
    const C = (f / 16) * cos2Alpha * (4 + f * (4 - 3 * cos2Alpha));
    lamPrev = lam;
    lam = L + (1 - C) * f * sinAlpha * (sigma + C * sinSigma * (cos2SigmaM + C * cosSigma * (-1 + 2 * cos2SigmaM * cos2SigmaM)));
  } while (Math.abs(lam - lamPrev) > 1e-11 && --iters > 0);
  if (iters === 0) {
    const dPhi = phi2 - phi1;
    const dLam = L;
    const q = Math.sin(dPhi / 2) ** 2 + Math.cos(phi1) * Math.cos(phi2) * Math.sin(dLam / 2) ** 2;
    const dist = 2 * 6371000.0 * Math.asin(Math.min(1, Math.sqrt(q)));
    const y = Math.sin(dLam) * Math.cos(phi2);
    const x = Math.cos(phi1) * Math.sin(phi2) - Math.sin(phi1) * Math.cos(phi2) * Math.cos(dLam);
    const brg = ((Math.atan2(y, x) * 180 / Math.PI) + 360) % 360;
    return { distance_m: dist, bearing_deg: brg };
  }
  const uSq = cos2Alpha * (a * a - b * b) / (b * b);
  const A = 1 + (uSq / 16384) * (4096 + uSq * (-768 + uSq * (320 - 175 * uSq)));
  const B = (uSq / 1024) * (256 + uSq * (-128 + uSq * (74 - 47 * uSq)));
  const dSigma = B * sinSigma * (cos2SigmaM + (B / 4) * (cosSigma * (-1 + 2 * cos2SigmaM * cos2SigmaM) - (B / 6) * cos2SigmaM * (-3 + 4 * sinSigma * sinSigma) * (-3 + 4 * cos2SigmaM * cos2SigmaM)));
  const s = b * A * (sigma - dSigma);
  const fwdAz = Math.atan2(cosU2 * Math.sin(lam), cosU1 * sinU2 - sinU1 * cosU2 * Math.cos(lam));
  const brgDeg = ((fwdAz * 180.0 / Math.PI) + 360.0) % 360.0;
  return { distance_m: s, bearing_deg: brgDeg };
}

function formatGeodesicText(distM, brgDeg) {
  const distTxt = distM >= 1000.0 ? `${(distM / 1000.0).toFixed(2)} km` : `${distM.toFixed(1)} m`;
  return `${distTxt} @ ${String(brgDeg.toFixed(1)).padStart(5, "0")} deg True`;
}

function showRelocateOffer(offer) {
  pendingRelocateOffer = offer;
  const banner = document.getElementById("relocatePromptBanner");
  const txt = document.getElementById("relocatePromptText");
  const btn = document.getElementById("confirmRelocateOfferBtn");
  document.getElementById("relocateLatInput").value = Number(offer.lat).toFixed(7);
  document.getElementById("relocateLonInput").value = Number(offer.lon).toFixed(7);
  document.getElementById("relocateAltInput").value = Number(offer.alt || 0.0).toFixed(1);
  if (!banner || !txt || !btn) return;
  const blockNote = offer.relocate_allowed ? "" : ` [Blocked: ${offer.relocate_blocked_reason}]`;
  txt.textContent =
    `Target ${offer.readout} (${Number(offer.lat).toFixed(5)}, ${Number(offer.lon).toFixed(5)}) is beyond active ±250m Gazebo flat plane. ` +
    `Relocate simulation cleanly here (~${Math.round(relocateEstRestartS)}s restart; Gazebo's ground is flat ±250m)?${blockNote}`;
  btn.disabled = !offer.relocate_allowed || relocateControlsLocked;
  banner.style.display = "block";
}

function setRelocationControlsLocked(locked, msg = "", elapsedS = 0.0, estS = 110.0) {
  relocateControlsLocked = Boolean(locked);
  const overlay = document.getElementById("relocateOverlay");
  const fill = document.getElementById("relocateProgressFill");
  const elapsedEl = document.getElementById("relocateOverlayElapsed");
  const msgEl = document.getElementById("relocateOverlayMsg");
  if (overlay) overlay.style.display = locked ? "flex" : "none";
  if (locked) {
    if (elapsedEl) elapsedEl.textContent = `${elapsedS.toFixed(0)}s / ~${Math.round(estS)}s`;
    if (fill) fill.style.width = `${Math.min(96, Math.max(5, (elapsedS / Math.max(estS, 10)) * 100)).toFixed(1)}%`;
    if (msgEl && msg) msgEl.textContent = msg;
  }
  const lockIds = [
    "modeGoalBtn", "modeRouteBtn", "startRouteBtn", "undoRouteBtn", "clearRouteBtn",
    "applyFenceBtn", "dragFenceBtn", "resetFenceBtn",
    "spacingSlider", "spacingInput", "applySpacingBtn",
    "speedSlider", "speedInput", "applySpeedBtn",
    "fenceLatInput", "fenceLonInput", "fenceRadiusInput",
    "relocateHomeBtn", "relocateLatInput", "relocateLonInput", "relocateAltInput",
    "confirmRelocateOfferBtn",
    "modeNoflyBtn", "finishNoflyBtn", "undoNoflyBtn", "clearNoflyBtn",
    "arrivalAddWpBtn", "arrivalReturnHomeBtn", "arrivalFinishBtn",
    "arrivalPanelAddWpBtn", "arrivalPanelReturnHomeBtn", "arrivalPanelFinishBtn",
    "applyHitLimitsBtn", "demoHitBtn", "clearHitsBtn",
    "hitDroneRadiusInput", "hitCollisionDistInput",
    "loadBuildingsBtn", "refreshBuildingsBtn", "clearBuildingsBtn", "buildingFlyOverChk",
  ];
  lockIds.forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.disabled = locked;
  });
  document.querySelectorAll("#presetBtns button, aside button[onclick*='cancelMission']").forEach((b) => {
    b.disabled = locked;
  });
  const mapEl = document.getElementById("map");
  if (mapEl) mapEl.style.pointerEvents = locked ? "none" : "auto";
}

function dismissRelocateOffer() {
  pendingRelocateOffer = null;
  const banner = document.getElementById("relocatePromptBanner");
  if (banner) banner.style.display = "none";
}

async function confirmPendingRelocate() {
  if (!pendingRelocateOffer) return;
  await submitRelocation(pendingRelocateOffer.lat, pendingRelocateOffer.lon, pendingRelocateOffer.alt || 0.0);
}

function copyFenceToRelocate() {
  document.getElementById("relocateLatInput").value = document.getElementById("fenceLatInput").value;
  document.getElementById("relocateLonInput").value = document.getElementById("fenceLonInput").value;
}

async function applyRelocateInputs() {
  const lat = Number(document.getElementById("relocateLatInput").value);
  const lon = Number(document.getElementById("relocateLonInput").value);
  const alt = Number(document.getElementById("relocateAltInput").value || 0.0);
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || !Number.isFinite(alt)) {
    showToast("Enter finite relocation lat, lon, and alt", true);
    return;
  }
  await submitRelocation(lat, lon, alt);
}

async function submitRelocation(lat, lon, alt = 0.0) {
  try {
    const res = await fetch("/api/relocate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ lat, lon, alt }),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Relocation rejected", true);
      refreshState();
      return;
    }
    dismissRelocateOffer();
    clientRelocateStartedMs = Date.now();
    relocateEstRestartS = Number(data.estimated_restart_s || 110.0);
    setRelocationControlsLocked(
      true,
      data.message || `Relocating Gazebo + PX4 + ROS2 (~${Math.round(relocateEstRestartS)}s)...`,
      0.0,
      relocateEstRestartS
    );
    showToast(data.message || "Relocating Gazebo & PX4 home...", false);
    refreshState();
  } catch (err) {
    showToast("Relocate request failed: " + err, true);
  }
}

async function applyGeofenceInputs() {
  const lat = Number(document.getElementById("fenceLatInput").value);
  const lon = Number(document.getElementById("fenceLonInput").value);
  const radius = Number(document.getElementById("fenceRadiusInput").value);
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || !Number.isFinite(radius) || radius <= 0) {
    showToast("Enter finite geofence lat, lon, and positive radius", true);
    return;
  }
  await submitGeofenceParams({
    geofence_center_lat: lat,
    geofence_center_lon: lon,
    geofence_radius_m: radius,
  });
}

async function resetGeofenceOrigin() {
  const radius = Number(document.getElementById("fenceRadiusInput").value) || 150.0;
  await submitGeofenceParams({
    geofence_center_lat: null,
    geofence_center_lon: null,
    geofence_radius_m: radius > 0 ? radius : 150.0,
  });
}

function updateUI(st) {
  const m = st.mission || {};
  const leadId = m.lead_drone_id || null;
  const mstate = m.state || "IDLE";
  const badge = document.getElementById("missionBadge");
  badge.textContent = mstate;
  badge.className = "badge mono " + (
    mstate === "ARRIVED" ? "ok" :
    mstate === "MOVING" ? "info" :
    (mstate.includes("REJECT") || mstate.includes("STALE") || mstate.includes("TIMEOUT")) ? "err" : "warn"
  );
  const effPreset = (m.effective_preset || st.formation_preset || "grid").toUpperCase();
  const basePreset = (st.formation_preset || "grid").toUpperCase();
  document.getElementById("presetBadge").textContent = effPreset !== basePreset ? `${basePreset}->${effPreset}` : basePreset;
  document.querySelectorAll("#presetBtns button").forEach((b) => {
    b.classList.toggle("active", b.dataset.preset === st.formation_preset);
  });

  const userSpacing = Number(m.formation_spacing_m ?? 2.0);
  const effSpacing = Number(m.effective_spacing_m ?? userSpacing);
  lastAuthoritativeSpacing = userSpacing;
  const spSliderEl = document.getElementById("spacingSlider");
  const spNumEl = document.getElementById("spacingInput");
  const editingSpacing = (document.activeElement === spSliderEl || document.activeElement === spNumEl || spacingInputsDirty);
  if (!editingSpacing && Number.isFinite(userSpacing)) {
    syncSpacingControlDOM(userSpacing);
    updateSpacingWarningUI(userSpacing, spacingRejectError);
  }

  const corr = m.corridor || {};
  const spNoteEl = document.getElementById("spacingStatusNote");
  if (spNoteEl) {
    const corrMode = String(corr.active_mode || "normal");
    const corrSpacing = Number(corr.active_spacing_m ?? effSpacing);
    const isSqueezed = corrMode !== "normal" && Number.isFinite(corrSpacing) && Math.abs(corrSpacing - userSpacing) > 0.01;
    if (isSqueezed) {
      spNoteEl.textContent = `squeezed to ${corrSpacing.toFixed(2)} m`;
      spNoteEl.className = "badge warn mono";
      spNoteEl.style.display = "inline-block";
    } else if (Boolean(m.spacing_ramping) || Math.abs(effSpacing - userSpacing) > 0.02) {
      spNoteEl.textContent = `ramping ${effSpacing.toFixed(2)} m`;
      spNoteEl.className = "badge info mono";
      spNoteEl.style.display = "inline-block";
    } else {
      spNoteEl.style.display = "none";
    }
  }
  const corrModeEl = document.getElementById("corridorModeLabel");
  const corrWidthEl = document.getElementById("corridorWidthLabel");
  const corrMetEl = document.getElementById("corridorMetricsLabel");
  if (corrModeEl) {
    corrModeEl.textContent = `${corr.active_mode || "normal"} (${corr.active_preset || basePreset}, ${(corr.active_spacing_m ?? 2.0).toFixed(2)}m)`;
  }
  if (corrWidthEl) {
    const fw = corr.free_width_m != null ? `${Number(corr.free_width_m).toFixed(2)} m` : "open";
    corrWidthEl.textContent = `${fw} / ${Number(corr.min_single_file_m ?? 2.5).toFixed(2)} m`;
  }
  if (corrMetEl && corr.squeeze_metrics) {
    const sm = corr.squeeze_metrics;
    corrMetEl.textContent = sm.sample_count > 0
      ? `rms=${Number(sm.lateral_rms_m || 0).toFixed(2)}m max=${Number(sm.lateral_max_m || 0).toFixed(2)}m sep=${Number(sm.min_separation_m || 0).toFixed(2)}m`
      : "-";
  }
  const corrFloat = document.getElementById("corridorPromptFloat");
  if (corrFloat) {
    const showCorr = (mstate === "PAUSED_CORRIDOR" || Boolean(corr.prompt_pending)) && !leadId && !relocateControlsLocked;
    corrFloat.style.display = showCorr ? "block" : "none";
    if (showCorr) {
      const cmsg = document.getElementById("corridorPromptMsg");
      if (cmsg) cmsg.textContent = corr.prompt_reason || m.reason || "Corridor too narrow for single-file passage.";
    }
  }

  activeLeadDroneId = leadId;
  document.getElementById("leadBadge").textContent = leadId ? `DRONE ${leadId} (${m.lead_drone_state || ""})` : "NONE (Waypoint)";
  const lstate = m.lead_drone_state || "IDLE";
  document.getElementById("teleopState").textContent = lstate;
  document.getElementById("reasonText").textContent = m.reason || "-";
  const cen = m.center_world_enu || [0, 0];
  document.getElementById("centerEnu").textContent = `(${cen[0].toFixed(2)}, ${cen[1].toFixed(2)}) m`;
  const remStr = m.dist_remaining_m != null ? `${m.dist_remaining_m.toFixed(2)} m` : "-";
  const etaStr = (m.route_total_waypoints > 0 && m.route_eta_remaining_s > 0) ? ` (${m.route_eta_remaining_s.toFixed(1)}s ETA)` : "";
  document.getElementById("distRem").textContent = remStr + etaStr;
  const tgtSpd = Number(m.target_speed_mps ?? m.leader_max_speed_mps ?? 1.5);
  const hardCap = Number(m.speed_hard_cap_mps ?? 3.0);
  const safeMax = Number(m.recommended_safe_max_speed_mps ?? 1.5);
  const safeLabel = String(m.recommended_safe_max_speed_label || "");
  currentTargetSpeedMps = Number.isFinite(tgtSpd) ? tgtSpd : 1.5;
  currentHardCapMps = Number.isFinite(hardCap) && hardCap > 0 ? hardCap : 3.0;
  currentSafeMaxSpeedMps = Number.isFinite(safeMax) && safeMax > 0 ? safeMax : 1.5;
  lastAuthoritativeSpeed = currentTargetSpeedMps;
  const tgtSpdLbl = document.getElementById("targetSpeedLabel");
  if (tgtSpdLbl) tgtSpdLbl.textContent = `${currentTargetSpeedMps.toFixed(2)} / ${currentHardCapMps.toFixed(2)} m/s`;
  const safeMaxLbl = document.getElementById("safeMaxSpeedLabel");
  if (safeMaxLbl) safeMaxLbl.textContent = `${currentSafeMaxSpeedMps.toFixed(2)} m/s`;
  const safeCondLbl = document.getElementById("safeMaxConditionsLabel");
  if (safeCondLbl) safeCondLbl.textContent = safeLabel ? `Measured: ${safeLabel}` : "";
  const spSliderEl2 = document.getElementById("speedSlider");
  const spNumEl2 = document.getElementById("speedInput");
  const editingSpeed = (document.activeElement === spSliderEl2 || document.activeElement === spNumEl2 || speedInputsDirty);
  if (!editingSpeed) {
    syncSpeedControlDOM(currentTargetSpeedMps, currentHardCapMps);
    updateSpeedWarningUI(currentTargetSpeedMps, speedRejectError);
  }
  const cmdSpdTxt = m.speed_mps != null ? `${Number(m.speed_mps).toFixed(2)}` : "-";
  const actSpdTxt = m.actual_fleet_speed_mps != null ? `${Number(m.actual_fleet_speed_mps).toFixed(2)}` : "-";
  const maxActTxt = m.actual_max_drone_speed_mps != null ? `${Number(m.actual_max_drone_speed_mps).toFixed(2)}` : "-";
  document.getElementById("centerSpd").textContent = `${cmdSpdTxt} | ${actSpdTxt} m/s (max ${maxActTxt})`;
  document.getElementById("maxErr").textContent = m.max_drone_error_m != null ? `${m.max_drone_error_m.toFixed(3)} m` : "-";

  const safety = st.safety || {};
  const tick = safety.tick || {};
  const cum = safety.cumulative || {};
  document.getElementById("minSep").textContent = tick.min_separation_m != null ? `${tick.min_separation_m.toFixed(2)} m` : "-";
  document.getElementById("violCount").textContent = String(cum.total_violations ?? 0);

  const vh = m.virtual_hits || safety.virtual_hits || {};
  const vhCountEl = document.getElementById("hitCountLabel");
  if (vhCountEl) vhCountEl.textContent = String(vh.total_hits ?? 0);
  const hitRadIn = document.getElementById("hitDroneRadiusInput");
  const hitColIn = document.getElementById("hitCollisionDistInput");
  const hitFocused = document.activeElement === hitRadIn || document.activeElement === hitColIn || hitLimitsDirty;
  if (!hitFocused) {
    if (hitRadIn && vh.drone_radius_m != null) hitRadIn.value = Number(vh.drone_radius_m).toFixed(2);
    if (hitColIn && vh.collision_distance_m != null) hitColIn.value = Number(vh.collision_distance_m).toFixed(2);
  }
  const hitEvents = Array.isArray(vh.recent_hits) ? vh.recent_hits : [];
  const hitBannerEl = document.getElementById("hitAlertBanner");
  const hitLogEl = document.getElementById("hitLogList");
  if (hitEvents.length > 0) {
    if (hitBannerEl) {
      hitBannerEl.textContent = `${hitEvents[0].message} (virtual only — Gazebo unaffected)`;
      hitBannerEl.style.display = "block";
    }
    if (hitLogEl) {
      hitLogEl.innerHTML = hitEvents
        .slice(0, 8)
        .map((ev) => `<div class="hit-log-item">${ev.message}${ev.demo ? " [DEMO]" : ""} &mdash; virtual</div>`)
        .join("");
    }
  } else {
    if (hitBannerEl) hitBannerEl.style.display = "none";
    if (hitLogEl) hitLogEl.innerHTML = `<div style="font-size:0.71rem;color:var(--muted);">No virtual hits recorded.</div>`;
  }
  const curHitSeq = Number(vh.hit_seq || 0);
  if (lastSeenHitSeq === null) {
    const newest = hitEvents[0];
    const isFresh = Boolean(newest && st.wall_time_s && (Number(st.wall_time_s) - Number(newest.wall_time_s || 0) <= 5.0));
    lastSeenHitSeq = isFresh ? Math.max(0, curHitSeq - 1) : curHitSeq;
  }
  if (curHitSeq > lastSeenHitSeq) {
    const unseen = hitEvents.filter((ev) => Number(ev.hit_seq || 0) > lastSeenHitSeq);
    if (unseen.length > 0) {
      triggerHitFlash();
      unseen.forEach((ev) => {
        let ll = ev.latlon;
        if (!Array.isArray(ll)) {
          const dObj = (st.drones || {})[String(ev.drone_id)];
          if (dObj && Array.isArray(dObj.latlon)) ll = dObj.latlon;
        }
        if (Array.isArray(ll) && ll.length >= 2) {
          spawnHitBurst(Number(ll[0]), Number(ll[1]), ev.message);
        }
      });
    }
    lastSeenHitSeq = curHitSeq;
  }

  const arrFloat = document.getElementById("arrivalPromptFloat");
  const arrPanel = document.getElementById("arrivalMissionBanner");
  const showArrival = Boolean(m.arrival_prompt_pending) && mstate === "ARRIVED" && !leadId && !relocateControlsLocked;
  if (arrFloat && arrPanel) {
    arrFloat.style.display = showArrival ? "block" : "none";
    arrPanel.style.display = showArrival ? "block" : "none";
    if (showArrival) {
      const mhome = Array.isArray(m.mission_home_enu) ? m.mission_home_enu : [0, 0];
      const legNum = (Number(m.arrival_chained_count || 0) + 1);
      const seqEl = document.getElementById("arrivalSeqBadge");
      if (seqEl) seqEl.textContent = m.arrival_at_home ? "AT HOME" : `LEG ${legNum}`;
      const txt = m.arrival_at_home
        ? `Arrived back at home (${mhome[0].toFixed(1)}, ${mhome[1].toFixed(1)}) m. Add waypoint or Finish:`
        : `Holding at (${cen[0].toFixed(1)}, ${cen[1].toFixed(1)}) m. Home: (${mhome[0].toFixed(1)}, ${mhome[1].toFixed(1)}) m.`;
      const mEl = document.getElementById("arrivalPromptMsg");
      const pEl = document.getElementById("arrivalMissionText");
      if (mEl) mEl.textContent = txt;
      if (pEl) pEl.textContent = txt;
    }
  }

  ensureCameraDroneSelectors(st.n_drones);
  if (st.camera) {
    const cam = st.camera;
    const activeN = Number(cam.active_streams || 0);
    const maxN = Number(cam.max_streams || 2);
    const dockBadge = document.getElementById("camDockBadge");
    if (dockBadge) {
      dockBadge.textContent = `${activeN}/${maxN} STREAMS`;
      dockBadge.className = "badge mono " + (activeN > 0 ? "ok" : "");
    }
    const configured = cam.configured_sources || [];
    for (let idx = 0; idx < 2; idx++) {
      const sl = cameraSlots[idx];
      const badge = document.getElementById(`camBadge${idx}`);
      const statusEl = document.getElementById(`camStatus${idx}`);
      if (!badge || !statusEl) continue;
      if (!sl.streaming) continue;
      const key = `${sl.droneId}:${sl.source}`;
      const info = (cam.sources || {})[key];
      const isConfigured = (!cam.sources_known && configured.length === 0) || configured.some((c) => Number(c.drone_id) === sl.droneId && c.source === sl.source);
      if (info && info.age_s <= 2.0) {
        badge.textContent = "LIVE";
        badge.className = "badge mono ok";
        const dim = info.width && info.height ? `${info.width}x${info.height}` : "<=640x480";
        const fps = info.fps != null ? ` @ ${info.fps.toFixed(1)}fps` : "";
        statusEl.textContent = `/drone_${sl.droneId}/camera/${sl.source} (${dim}${fps})`;
      } else if (!isConfigured) {
        badge.textContent = "UNSET";
        badge.className = "badge mono warn";
        statusEl.textContent = `No ${sl.source} URL configured for Drone ${sl.droneId}`;
      } else {
        badge.textContent = "WAITING";
        badge.className = "badge mono warn";
        statusEl.textContent = `Waiting for /drone_${sl.droneId}/camera/${sl.source}/image_raw/compressed`;
      }
    }
  }

  const fenceEnu = m.geofence_center_enu || [0, 0];
  const fenceR = m.geofence_radius_m || 150.0;
  document.getElementById("fenceCenterEnu").textContent = `(${fenceEnu[0].toFixed(2)}, ${fenceEnu[1].toFixed(2)}) m`;
  document.getElementById("fenceRadiusLabel").textContent = `${fenceR.toFixed(1)} m`;
  const warnBanner = document.getElementById("fenceWarnBanner");
  if (m.geofence_world_warning) {
    warnBanner.textContent = m.geofence_world_warning;
    warnBanner.style.display = "block";
  } else {
    warnBanner.style.display = "none";
  }

  const origin = m.world_geo_origin;
  const rel = st.relocate || {};
  relocateEstRestartS = Number(rel.estimated_restart_s || relocateEstRestartS || 110.0);
  const homeLbl = document.getElementById("homeOriginLabel");
  if (homeLbl) {
    homeLbl.textContent = origin
      ? `${origin.lat0_deg.toFixed(6)}, ${origin.lon0_deg.toFixed(6)} (${origin.alt0_m.toFixed(1)}m)`
      : "-";
  }
  const relBtn = document.getElementById("relocateHomeBtn");
  const relBanner = document.getElementById("relocateStatusBanner");
  const relServerBusy = rel.state === "pending" || rel.state === "restarting";
  const fleetReadyAfterReloc = Boolean(origin) && (rel.state === "completed" || rel.state === "failed" || !clientRelocateStartedMs);
  const relInProgress = relServerBusy || (Boolean(clientRelocateStartedMs) && !fleetReadyAfterReloc);
  const relElapsedS = clientRelocateStartedMs ? (Date.now() - clientRelocateStartedMs) / 1000.0 : 0.0;
  if (relInProgress) {
    if (!clientRelocateStartedMs) clientRelocateStartedMs = Date.now();
    const msg = `Relocating to (${Number(rel.target_lat || 0).toFixed(5)}, ${Number(rel.target_lon || 0).toFixed(5)}) — ${rel.phase || rel.state} — waiting until fleet is ready.`;
    setRelocationControlsLocked(true, msg, relElapsedS, relocateEstRestartS);
    document.getElementById("missionBadge").textContent = "RELOCATING";
    document.getElementById("missionBadge").className = "badge mono warn";
  } else {
    setRelocationControlsLocked(false);
  }
  if (relBtn) {
    relBtn.disabled = relInProgress || m.relocate_allowed === false || rel.manager_online === false;
  }
  if (relBanner) {
    if (relInProgress) {
      relBanner.textContent = `Relocating (~${Math.round(relocateEstRestartS)}s): ${rel.phase || rel.state} (${relElapsedS.toFixed(1)}s elapsed). Gazebo's ground is flat (±250 m).`;
      relBanner.style.display = "block";
    } else if (rel.state === "failed" && rel.error) {
      clientRelocateStartedMs = null;
      relBanner.textContent = `Relocation failed: ${rel.error}`;
      relBanner.style.display = "block";
    } else if (rel.state === "completed" && rel.restart_duration_s != null) {
      relBanner.textContent = `Relocated in ${Number(rel.restart_duration_s).toFixed(1)}s. Gazebo's ground is flat (±250 m) around active home.`;
      relBanner.style.display = "block";
      if (rel.request_id && rel.request_id !== lastCompletedRelocateId) {
        lastCompletedRelocateId = rel.request_id;
        clientRelocateStartedMs = null;
        showToast(`Simulation relocated in ${Number(rel.restart_duration_s).toFixed(1)}s! Gazebo ground is flat (±250 m).`, false);
      }
    } else if (m.relocate_allowed === false && m.relocate_blocked_reason) {
      relBanner.textContent = m.relocate_blocked_reason;
      relBanner.style.display = "block";
    } else if (rel.manager_online === false) {
      relBanner.textContent = "sim_manager offline — start via sim_manager.py to enable live web relocation";
      relBanner.style.display = "block";
    } else {
      relBanner.style.display = "none";
    }
  }

  if (origin) {
    activeHomeLatLonAlt = [origin.lat0_deg, origin.lon0_deg, origin.alt0_m];
    const originKey = `${origin.lat0_deg.toFixed(7)},${origin.lon0_deg.toFixed(7)}`;
    const originChanged = lastHomeOriginKey !== null && lastHomeOriginKey !== originKey;
    if (originChanged) {
      lastHomeOriginKey = originKey;
      mapCentered = false;
      fenceInputsDirty = false;
      clearPlannedRoute();
      clearDraftNoflyPolygon();
      activeNoflyLayers.forEach((lyr) => { if (map) map.removeLayer(lyr); });
      activeNoflyLayers = [];
      activeBuildingLayers.forEach((lyr) => { if (map) map.removeLayer(lyr); });
      activeBuildingLayers = [];
      if (gazeboBoundsRect && map) { map.removeLayer(gazeboBoundsRect); gazeboBoundsRect = null; }
      if (homeMarker) { homeMarker.setLatLng([origin.lat0_deg, origin.lon0_deg]); }
      Object.keys(droneTrails).forEach((k) => {
        if (map) map.removeLayer(droneTrails[k]);
        delete droneTrails[k];
        delete droneTrailCoords[k];
      });
      Object.keys(droneMarkers).forEach((k) => {
        if (map) map.removeLayer(droneMarkers[k]);
        delete droneMarkers[k];
        delete droneIconKeys[k];
      });
      Object.keys(droneTrueDots).forEach((k) => {
        if (map) map.removeLayer(droneTrueDots[k]);
        delete droneTrueDots[k];
      });
      Object.keys(droneLeaderLines).forEach((k) => {
        if (map) map.removeLayer(droneLeaderLines[k]);
        delete droneLeaderLines[k];
      });
      if (goalMarker && map) { map.removeLayer(goalMarker); goalMarker = null; }
      if (routeLine && map) { map.removeLayer(routeLine); routeLine = null; }
    } else if (lastHomeOriginKey === null) {
      lastHomeOriginKey = originKey;
    }

    const fenceLL = m.geofence_center_latlon || [origin.lat0_deg, origin.lon0_deg];
    lastAuthoritativeFence = { lat: fenceLL[0], lon: fenceLL[1], radius_m: fenceR };
    const latEl = document.getElementById("fenceLatInput");
    const lonEl = document.getElementById("fenceLonInput");
    const radEl = document.getElementById("fenceRadiusInput");
    const focused = document.activeElement;
    const editingFence = focused === latEl || focused === lonEl || focused === radEl || fenceInputsDirty || draggingFence;
    if (!editingFence) {
      latEl.value = fenceLL[0].toFixed(7);
      lonEl.value = fenceLL[1].toFixed(7);
      radEl.value = fenceR.toFixed(1);
    }

    initMapIfReady(origin.lat0_deg, origin.lon0_deg);
    if (map) {
      if (!mapCentered) {
        map.setView([origin.lat0_deg, origin.lon0_deg], 18);
        mapCentered = true;
      }
      if (m.world_ground_bounds_latlon && !gazeboBoundsRect) {
        gazeboBoundsRect = L.rectangle(m.world_ground_bounds_latlon, {
          color: "#64748b",
          weight: 1.5,
          dashArray: "4,6",
          fill: false,
          interactive: false,
        }).bindTooltip("Gazebo ground plane (±250 m)", { className: "swarm-label" }).addTo(map);
      }
      if (!geofenceCircle) {
        geofenceCircle = L.circle(fenceLL, {
          radius: fenceR,
          color: "#38bdf8",
          weight: 2,
          dashArray: "6,6",
          fillOpacity: 0.04,
        }).addTo(map);
        homeMarker = L.circleMarker([origin.lat0_deg, origin.lon0_deg], {
          radius: 5,
          color: "#94a3b8",
          fillColor: "#cbd5e1",
          fillOpacity: 0.9,
        }).bindTooltip("Home Origin (0,0)", { className: "swarm-label" }).addTo(map);
      } else if (!draggingFence) {
        geofenceCircle.setLatLng(fenceLL);
        geofenceCircle.setRadius(fenceR);
        if (homeMarker) {
          homeMarker.setLatLng([origin.lat0_deg, origin.lon0_deg]);
        }
      }
      ensureFenceDragMarker(fenceLL[0], fenceLL[1]);
      if (m.center_latlon) {
        window._lastCenterLatLon = m.center_latlon;
        if (!centerMarker) {
          centerMarker = L.circleMarker(m.center_latlon, {
            radius: 6,
            color: "#22d3ee",
            fillColor: "#06b6d4",
            fillOpacity: 0.9,
          }).bindTooltip("Formation Center", { className: "swarm-label" }).addTo(map);
        } else {
          centerMarker.setLatLng(m.center_latlon);
        }
      }
      const activePath = Array.isArray(m.route_path_latlon) && m.route_path_latlon.length >= 2 ? m.route_path_latlon : null;
      const activeWps = Array.isArray(m.route_waypoints_latlon) ? m.route_waypoints_latlon : [];
      activeRouteMarkers.forEach((mk) => map.removeLayer(mk));
      activeRouteMarkers = activeWps.map((ll, idx) =>
        L.circleMarker(ll, {
          radius: 5,
          color: "#f59e0b",
          fillColor: "#fbbf24",
          fillOpacity: 0.9,
        }).bindTooltip(`R${idx + 1}`, { className: "swarm-label" }).addTo(map)
      );
      if (m.goal_latlon && m.center_latlon) {
        if (!goalMarker) {
          goalMarker = L.circleMarker(m.goal_latlon, {
            radius: 7,
            color: "#f59e0b",
            fillColor: "#fbbf24",
            fillOpacity: 0.95,
          }).bindTooltip("Goal Target", { className: "swarm-label" }).addTo(map);
        } else {
          goalMarker.setLatLng(m.goal_latlon);
        }
        const linePts = activePath || [m.center_latlon, m.goal_latlon];
        if (!routeLine) {
          routeLine = L.polyline(linePts, {
            color: "#fbbf24",
            weight: 2.5,
            dashArray: "5,5",
          }).addTo(map);
        } else {
          routeLine.setLatLngs(linePts);
        }
      } else {
        if (goalMarker) { map.removeLayer(goalMarker); goalMarker = null; }
        if (routeLine) { map.removeLayer(routeLine); routeLine = null; }
      }
      const nfzList = Array.isArray(m.nofly_zones) ? m.nofly_zones : [];
      authoritativeNoflyZones = nfzList;
      document.getElementById("noflyCountLabel").textContent = String(nfzList.length);
      document.getElementById("noflyInflationLabel").textContent =
        m.nofly_inflation_radius_m != null
          ? `${Number(m.nofly_inflation_radius_m).toFixed(2)} m (R=${Number(m.nofly_formation_radius_m || 0).toFixed(2)} + ${Number(m.nofly_safety_margin_m || 1).toFixed(1)})`
          : "-";
      activeNoflyLayers.forEach((lyr) => map.removeLayer(lyr));
      activeNoflyLayers = [];
      let nfHtml = "";
      nfzList.forEach((z, idx) => {
        if (Array.isArray(z.inflated_latlon) && z.inflated_latlon.length >= 3) {
          activeNoflyLayers.push(
            L.polygon(z.inflated_latlon, {
              color: "#f59e0b",
              weight: 1.5,
              dashArray: "4,4",
              fill: false,
              interactive: false,
            }).addTo(map)
          );
        }
        if (Array.isArray(z.polygon_latlon) && z.polygon_latlon.length >= 3) {
          activeNoflyLayers.push(
            L.polygon(z.polygon_latlon, {
              color: "#ef4444",
              weight: 2,
              fillColor: "#ef4444",
              fillOpacity: 0.24,
            }).bindTooltip(`VIRTUAL NO-FLY: ${z.label || z.id}`, { className: "swarm-label" }).addTo(map)
          );
        }
        nfHtml += `<div class="kv"><span>${z.label || z.id} (virtual)</span><button style="padding:2px 7px;font-size:0.70rem;" onclick="deleteNoflyZone(${idx})">Del</button></div>`;
      });
      document.getElementById("noflyList").innerHTML = nfHtml;

      const bldg = m.buildings || {};
      const bSrcBadge = document.getElementById("buildingsSourceBadge");
      const bFallback = document.getElementById("buildingsFallbackBanner");
      const bFlyChk = document.getElementById("buildingFlyOverChk");
      const bListEl = document.getElementById("buildingsList");
      const bItems = Array.isArray(bldg.items) ? bldg.items : [];
      if (bSrcBadge) {
        const src = String(bldg.source || "off").toUpperCase();
        bSrcBadge.textContent = src === "FIXTURE_UNAVAILABLE" ? "NO DATA" : src;
        bSrcBadge.className = "badge mono " + (src === "OFF" ? "" : (src.includes("FIXTURE") ? "warn" : "ok"));
      }
      if (bldg.attribution) {
        const attrEl = document.getElementById("buildingsAttribution");
        if (attrEl) attrEl.textContent = bldg.attribution;
      }
      if (bFlyChk && document.activeElement !== bFlyChk) {
        bFlyChk.checked = Boolean(bldg.allow_fly_over);
      }
      document.getElementById("buildingsCountLabel").textContent = `${bldg.total_buildings ?? 0} / ${bldg.active_blocking_count ?? 0}`;
      document.getElementById("buildingsUnknownLabel").textContent = `${bldg.unknown_height_count ?? 0} (${bldg.known_height_count ?? 0} known)`;
      document.getElementById("buildingsPolicyLabel").textContent =
        `${bldg.fly_over_count ?? 0} / ${bldg.fly_under_count ?? 0} / ${bldg.allow_fly_over ? "OVER ON" : "FLY-OVER OFF"}`;
      document.getElementById("buildingsModeSummary").textContent = bldg.flight_mode_summary || "-";
      if (bFallback) {
        if (bldg.fallback_reason) {
          bFallback.textContent = bldg.fallback_reason;
          bFallback.style.display = "block";
        } else {
          bFallback.style.display = "none";
        }
      }
      activeBuildingLayers.forEach((lyr) => map.removeLayer(lyr));
      activeBuildingLayers = [];
      let bHtml = "";
      bItems.forEach((b) => {
        const isBlk = b.blocks !== false;
        if (isBlk && Array.isArray(b.inflated_latlon) && b.inflated_latlon.length >= 3) {
          activeBuildingLayers.push(
            L.polygon(b.inflated_latlon, {
              color: "#fb923c",
              weight: 1.2,
              dashArray: "3,4",
              fill: false,
              interactive: false,
            }).addTo(map)
          );
        }
        if (Array.isArray(b.polygon_latlon) && b.polygon_latlon.length >= 3) {
          const hTxt = b.height_m != null
            ? `${Number(b.height_m).toFixed(1)}m (${b.height_source})`
            : "UNKNOWN height (blocks)";
          const relTxt = String(b.flight_relation || (isBlk ? "blocked" : "over")).toUpperCase();
          const col = isBlk ? "#f97316" : "#22c55e";
          activeBuildingLayers.push(
            L.polygon(b.polygon_latlon, {
              color: col,
              weight: 2,
              fillColor: col,
              fillOpacity: isBlk ? 0.28 : 0.14,
              dashArray: isBlk ? null : "4,3",
            }).bindTooltip(
              `BUILDING (OSM): ${b.label || b.id} | ${hTxt} | ${relTxt}: ${b.status_reason || ""}`,
              { className: "swarm-label" }
            ).addTo(map)
          );
        }
        const hPill = b.height_m != null ? `${Number(b.height_m).toFixed(1)}m` : "UNKNOWN";
        const stPill = String(b.flight_relation || (isBlk ? "blocked" : "over")).toUpperCase();
        bHtml += `<div class="kv"><span>${b.label || b.id} (${hPill})</span><span class="badge ${isBlk ? "warn" : "ok"} mono">${stPill}</span></div>`;
      });
      if (bListEl) {
        bListEl.innerHTML = bHtml || `<div style="font-size:0.71rem;color:var(--muted);">No OSM buildings active.</div>`;
      }
    }
  }

  function computeDeoverlappedPoints(entries) {
    const n = entries.length;
    if (n === 0) return {};
    const origPts = entries.map((e) => {
      const lp = map.latLngToLayerPoint(e.latlon);
      return { x: lp.x, y: lp.y };
    });
    const curPts = origPts.map((p) => ({ x: p.x, y: p.y }));
    // Deterministic radial micro-seed only when two drones project onto virtually identical pixels
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        if (Math.hypot(curPts[j].x - curPts[i].x, curPts[j].y - curPts[i].y) < 0.75) {
          const ang = (2 * Math.PI * j) / Math.max(1, n);
          curPts[j].x += Math.cos(ang) * 2.0;
          curPts[j].y += Math.sin(ang) * 2.0;
        }
      }
    }
    const minSepFor = (a, b) => ((a.isStale || b.isStale || a.isCrashed || b.isCrashed) ? 38.0 : MIN_MARKER_SEP_PX);
    // Phase 1: repulsion + light tether back to true point so formation geometry stays oriented
    for (let iter = 0; iter < 45; iter++) {
      for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
          const need = minSepFor(entries[i], entries[j]);
          let dx = curPts[j].x - curPts[i].x;
          let dy = curPts[j].y - curPts[i].y;
          let d = Math.hypot(dx, dy);
          if (d < 1e-4) {
            const ang = (2 * Math.PI * (i + 1)) / Math.max(1, n);
            dx = Math.cos(ang);
            dy = Math.sin(ang);
            d = 1.0;
          }
          if (d < need) {
            const push = ((need - d) * 0.52) / d;
            curPts[i].x -= dx * push;
            curPts[i].y -= dy * push;
            curPts[j].x += dx * push;
            curPts[j].y += dy * push;
          }
        }
      }
      for (let i = 0; i < n; i++) {
        curPts[i].x += (origPts[i].x - curPts[i].x) * 0.10;
        curPts[i].y += (origPts[i].y - curPts[i].y) * 0.10;
      }
    }
    // Phase 2: strict minimum separation pass with no spring-back
    for (let iter = 0; iter < 40; iter++) {
      let moved = false;
      for (let i = 0; i < n; i++) {
        for (let j = i + 1; j < n; j++) {
          const need = minSepFor(entries[i], entries[j]);
          let dx = curPts[j].x - curPts[i].x;
          let dy = curPts[j].y - curPts[i].y;
          let d = Math.hypot(dx, dy);
          if (d < 1e-4) {
            const ang = (2 * Math.PI * (j + 1)) / Math.max(1, n);
            dx = Math.cos(ang);
            dy = Math.sin(ang);
            d = 1.0;
          }
          if (d < need) {
            const push = ((need - d) * 0.55) / d;
            curPts[i].x -= dx * push;
            curPts[i].y -= dy * push;
            curPts[j].x += dx * push;
            curPts[j].y += dy * push;
            moved = true;
          }
        }
      }
      if (!moved) break;
    }
    const out = {};
    for (let i = 0; i < n; i++) {
      const dispLL = map.layerPointToLatLng(L.point(curPts[i].x, curPts[i].y));
      const offsetPx = Math.hypot(curPts[i].x - origPts[i].x, curPts[i].y - origPts[i].y);
      out[entries[i].did] = { dispLL, offsetPx };
    }
    return out;
  }

  window.relayoutDroneMarkers = function relayoutDroneMarkers() {
    if (!map) return;
    const dronesObj = latestDronesSnapshot || {};
    const orderedIds = Object.keys(dronesObj).sort((a, b) => Number(a) - Number(b));
    const entries = [];
    for (const did of orderedIds) {
      const d = dronesObj[did];
      if (!d || !Array.isArray(d.latlon)) continue;
      const ds = d.state || {};
      const isStale = Boolean(d.stale || d.health_status === "LOST" || ds.alive === false || ds.comms_healthy === false);
      const isCrashed = Boolean(d.crashed || (d.crashed_info && d.crashed_info.crashed));
      entries.push({ did, latlon: [d.latlon[0], d.latlon[1]], isStale, isCrashed, d });
    }
    const placed = computeDeoverlappedPoints(entries);
    for (const entry of entries) {
      const { did, latlon, isStale, isCrashed, d } = entry;
      const ds = d.state || {};
      const mv = d.mavros || {};
      const isLead = Number(did) === Number(latestLeadIdSnapshot);
      const baseColor = droneColor(did);
      const lineColor = isCrashed ? "#dc2626" : (isStale ? "#ef4444" : baseColor);
      const posInfo = placed[did] || { dispLL: L.latLng(latlon[0], latlon[1]), offsetPx: 0.0 };

      if (!droneTrueDots[did]) {
        droneTrueDots[did] = L.circleMarker(latlon, {
          radius: 3.5,
          color: (isStale || isCrashed) ? "#ef4444" : (isLead ? "#ffffff" : "#0f172a"),
          weight: 1.5,
          fillColor: isCrashed ? "#dc2626" : (isStale ? "#64748b" : baseColor),
          fillOpacity: 0.95,
          interactive: false,
        }).addTo(map);
      } else {
        droneTrueDots[did].setLatLng(latlon).setStyle({
          color: (isStale || isCrashed) ? "#ef4444" : (isLead ? "#ffffff" : "#0f172a"),
          fillColor: isCrashed ? "#dc2626" : (isStale ? "#64748b" : baseColor),
        });
      }

      if (posInfo.offsetPx > 3.5) {
        const seg = [latlon, [posInfo.dispLL.lat, posInfo.dispLL.lng]];
        if (!droneLeaderLines[did]) {
          droneLeaderLines[did] = L.polyline(seg, {
            color: lineColor,
            weight: 1.6,
            opacity: 0.85,
            dashArray: "3,3",
            interactive: false,
          }).addTo(map);
        } else {
          droneLeaderLines[did].setLatLngs(seg).setStyle({ color: lineColor, opacity: 0.85 });
        }
      } else if (droneLeaderLines[did]) {
        droneLeaderLines[did].setLatLngs([]);
      }

      const crashMsg = (d.crashed_info && d.crashed_info.message) ? d.crashed_info.message : `D${did} HIT`;
      const iconKey = `${baseColor}|${isLead}|${isStale}|${isCrashed}`;
      const label = isCrashed
        ? `${crashMsg} [CRASHED - VIRTUAL ONLY]`
        : (isStale
          ? `D${did} STALE / NOT REPORTING${d.last_valid_age_s != null ? ` (last seen ${Number(d.last_valid_age_s).toFixed(1)}s ago)` : ""}`
          : `${isLead ? "LEAD " : ""}D${did} ${mv.mode || ""} z=${ds.z != null ? ds.z.toFixed(2) : "-"}m err=${d.error_m != null ? d.error_m.toFixed(2) : "-"}m`);
      const makeIcon = () => L.divIcon({
        className: "drone-div-icon",
        iconSize: [22, 22],
        iconAnchor: [11, 11],
        html: `<div class="drone-pin-wrap">`
          + (isCrashed ? `<div class="drone-crashed-tag">CRASHED</div>` : "")
          + `<div class="drone-pin${isLead ? " lead" : ""}${isStale ? " stale" : ""}${isCrashed ? " crashed" : ""}" style="background:${isCrashed ? "#dc2626" : (isStale ? "#334155" : baseColor)};">D${did}</div>`
          + (isStale ? `<div class="drone-stale-tag">STALE</div>` : "")
          + `</div>`,
      });
      const zOff = isLead ? 600 : (isCrashed ? 500 : (isStale ? 400 : 200 + Number(did)));
      if (!droneMarkers[did]) {
        droneMarkers[did] = L.marker(posInfo.dispLL, {
          icon: makeIcon(),
          zIndexOffset: zOff,
        }).bindTooltip(label, { direction: "top", offset: [0, -12], className: "swarm-label" }).addTo(map);
        droneMarkers[did].on("click", (ev) => {
          L.DomEvent.stopPropagation(ev);
          onDroneClicked(Number(did));
        });
        droneIconKeys[did] = iconKey;
      } else {
        droneMarkers[did].setLatLng(posInfo.dispLL);
        droneMarkers[did].setZIndexOffset(zOff);
        if (droneIconKeys[did] !== iconKey) {
          droneMarkers[did].setIcon(makeIcon());
          droneIconKeys[did] = iconKey;
        }
        droneMarkers[did].setTooltipContent(label);
      }
    }
  };

  let html = "";
  const drones = st.drones || {};
  latestDronesSnapshot = drones;
  latestLeadIdSnapshot = leadId;
  for (const did of Object.keys(drones).sort((a, b) => Number(a) - Number(b))) {
    const d = drones[did];
    const ds = d.state || {};
    const mv = d.mavros || {};
    const isLead = Number(did) === Number(leadId);
    const isStale = Boolean(d.stale || d.health_status === "LOST" || ds.alive === false || ds.comms_healthy === false);
    const isCrashed = Boolean(d.crashed || (d.crashed_info && d.crashed_info.crashed));
    const baseColor = droneColor(did);
    const statusColor = isCrashed ? "#ef4444" : (isStale ? "#ef4444" : (mv.mode === "OFFBOARD" ? "#22c55e" : "#f59e0b"));
    if (map && d.latlon) {
      const ll = [d.latlon[0], d.latlon[1]];
      if (!droneTrails[did]) {
        droneTrailCoords[did] = [ll];
        droneTrails[did] = L.polyline(droneTrailCoords[did], { color: baseColor, weight: 2, opacity: 0.45 }).addTo(map);
      } else if (!isStale) {
        const pts = droneTrailCoords[did];
        const prev = pts[pts.length - 1];
        if (!prev || Math.hypot(prev[0] - ll[0], prev[1] - ll[1]) > 1e-6) {
          pts.push(ll);
          if (pts.length > 80) pts.shift();
          droneTrails[did].setLatLngs(pts);
        }
      }
    }
    const statusText = isCrashed
      ? `CRASHED (virtual${isStale ? ", STALE" : ""})`
      : (isStale
        ? `STALE / NOT REPORTING${d.last_valid_age_s != null ? ` (${Number(d.last_valid_age_s).toFixed(1)}s)` : ""}`
        : (mv.mode || d.health_status));
    html += `<div class="drone-item ${(isStale || isCrashed) ? "lost" : ""}" data-drone="${did}">
      <div style="display:flex;justify-content:space-between;align-items:center;font-weight:700;">
        <span><span class="drone-color-swatch" style="background:${baseColor};"></span>Drone ${did} ${isLead ? '<span class="badge info">LEAD</span>' : ""} ${isCrashed ? '<span class="badge err">CRASHED</span>' : ""}</span>
        <span style="color:${statusColor}">${statusText}</span>
      </div>
      <div class="mono" style="color:var(--muted);margin-top:2px;">
        ENU: ${ds.x != null ? `(${ds.x.toFixed(2)}, ${ds.y.toFixed(2)}, ${ds.z.toFixed(2)})` : "- (stale)"} | err=${d.error_m != null ? d.error_m.toFixed(3) + "m" : "-"}
      </div>
      <div class="mono" style="color:var(--muted);">
        GPS: ${d.latlon ? `${d.latlon[0].toFixed(6)}, ${d.latlon[1].toFixed(6)}${d.position_is_last_known ? " (last known)" : ""}` : "waiting..."}
      </div>
      <div class="btn-row" style="margin-top:4px;">
        <button style="padding:3px 8px;font-size:0.72rem;" onclick="onDroneClicked(${did})">Set Lead &amp; Cam</button>
      </div>
    </div>`;
  }
  document.getElementById("droneList").innerHTML = html;
  relayoutDroneMarkers();
}

async function refreshState() {
  try {
    const res = await fetch("/api/state", { cache: "no-store" });
    if (res.ok) updateUI(await res.json());
  } catch (err) {
    if (clientRelocateStartedMs) {
      const elapsedS = (Date.now() - clientRelocateStartedMs) / 1000.0;
      setRelocationControlsLocked(
        true,
        `Restarting Gazebo + PX4 + ROS2 containers... waiting for fleet ready (${elapsedS.toFixed(0)}s elapsed).`,
        elapsedS,
        relocateEstRestartS
      );
    } else if (err && !(err instanceof TypeError)) {
      console.error("SwarmNet UI refresh error:", err);
    }
  }
}

initMapIfReady(DEFAULT_CENTER_LAT, DEFAULT_CENTER_LON);
refreshState();
setInterval(refreshState, 250);
</script>
</body>
</html>
"""


class MapUINode:
    """ROS2 node bridging /swarm/* topics & services with the container Leaflet HTTP server."""

    def __init__(self) -> None:
        from functools import partial
        from geometry_msgs.msg import Twist
        from mavros_msgs.msg import State as MavrosState
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParametersAtomically
        import rclpy
        from rclpy.clock import Clock, ClockType
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, NavSatFix
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from swarmnet_msgs.msg import DesiredFormation, DroneState

        self._rclpy = rclpy
        self._Twist = Twist
        self._String = String
        self._Parameter = Parameter
        self._ParameterType = ParameterType
        self._ParameterValue = ParameterValue
        self._SetParametersAtomically = SetParametersAtomically
        self._NavSatFix = NavSatFix
        self._Trigger = Trigger

        class _RosNode(Node):
            pass

        self.node = _RosNode("swarmnet_map_ui")
        self.node.declare_parameter("n_drones", 5)
        self.node.declare_parameter("bind_host", DEFAULT_HOST)
        self.node.declare_parameter("port", DEFAULT_PORT)

        self.n_drones = int(self.node.get_parameter("n_drones").value)
        n_drones = self.n_drones
        self.bind_host = str(self.node.get_parameter("bind_host").value)
        self.port = int(self.node.get_parameter("port").value)
        self.evidence_dir = Path(os.environ.get("SWARM_EVIDENCE_DIR", str(DEFAULT_EVIDENCE_DIR)))
        self.store = MapUIState(n_drones)
        self._cmd_queue: queue.SimpleQueue[tuple[str, Any, threading.Event, dict[str, Any]]] = queue.SimpleQueue()
        self._camera_demand_queue: queue.SimpleQueue[list[tuple[int, str]]] = queue.SimpleQueue()
        self.camera_hub = CameraStreamHub(n_drones, on_demand_changed=self._queue_camera_demand)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(String, "/swarm/mission_status", self._on_mission, latched)
        self.node.create_subscription(String, "/swarm/fleet_health", self._on_health, latched)
        self.node.create_subscription(String, "/swarm/safety_status", self._on_safety, latched)
        self.node.create_subscription(String, CAMERA_SOURCES_TOPIC, self._on_camera_sources, latched)
        self.node.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched)
        for did in range(1, n_drones + 1):
            self.node.create_subscription(DroneState, f"/swarm/drone_{did}/state", partial(self._on_drone, did), 10)
            self.node.create_subscription(
                MavrosState, f"/drone_{did}/mavros/bridge/state", partial(self._on_mavros, did), qos_profile_sensor_data
            )
            for src in VALID_CAMERA_SOURCES:
                self.node.create_subscription(
                    CompressedImage,
                    camera_compressed_topic(did, src),
                    partial(self._on_compressed_image, did, src),
                    1,
                )

        self.goal_pub = self.node.create_publisher(NavSatFix, "/swarm/goal", 10)
        self.route_pub = self.node.create_publisher(String, "/swarm/route", 10)
        self.teleop_pub = self.node.create_publisher(Twist, "/swarm/lead_teleop", 10)
        self.camera_streams_pub = self.node.create_publisher(String, CAMERA_STREAMS_TOPIC, latched)
        self.camera_streams_pub.publish(String(data=format_camera_streams_payload([])))
        self.cancel_client = self.node.create_client(Trigger, "/swarm/cancel")
        self.param_client = self.node.create_client(SetParametersAtomically, "/master/set_parameters_atomically")
        self.node.create_timer(0.05, self._drain_commands, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.server = make_map_http_server(self.bind_host, self.port, self)
        threading.Thread(target=self.server.serve_forever, name="map-ui-http", daemon=True).start()
        self.node.get_logger().info(f"Leaflet Map UI listening on http://{self.bind_host}:{self.port}/")

    def _on_mission(self, msg: Any) -> None:
        try:
            self.store.update_mission_status(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_health(self, msg: Any) -> None:
        try:
            self.store.update_health(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_safety(self, msg: Any) -> None:
        try:
            self.store.update_safety(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_formation(self, msg: Any) -> None:
        preset = PRESET_NAMES.get(int(msg.formation_type), str(msg.formation_type))
        targets = {int(t.drone_id): [float(t.x), float(t.y), float(t.z), float(t.yaw)] for t in msg.targets}
        self.store.update_formation(preset, targets)

    def _on_drone(self, did: int, msg: Any) -> None:
        clean = lambda v: round(float(v), 4) if isfinite(v) else None
        self.store.update_drone_state(
            did,
            {
                "x": clean(msg.x),
                "y": clean(msg.y),
                "z": clean(msg.z),
                "vx": clean(msg.vx),
                "vy": clean(msg.vy),
                "vz": clean(msg.vz),
                "alive": bool(msg.alive),
                "comms_healthy": bool(msg.comms_healthy),
                "timestamp": round(float(msg.timestamp), 3) if isfinite(msg.timestamp) else None,
                "received_wall_s": round(time.time(), 3),
            },
        )

    def _on_mavros(self, did: int, msg: Any) -> None:
        self.store.update_mavros_state(did, {"connected": bool(msg.connected), "armed": bool(msg.armed), "mode": str(msg.mode)})

    def _on_camera_sources(self, msg: Any) -> None:
        try:
            payload = json.loads(msg.data)
            self.camera_hub.set_configured_sources(list(payload.get("sources") or []))
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_compressed_image(self, did: int, source: str, msg: Any) -> None:
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        stamp_s = None
        if stamp is not None:
            stamp_s = float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9
        self.camera_hub.push_frame(did, bytes(msg.data), source=source, source_stamp_s=stamp_s)

    def _queue_camera_demand(self, active_streams: list[tuple[int, str]]) -> None:
        self._camera_demand_queue.put(list(active_streams))

    def acquire_camera_viewer(
        self, drone_id: int, source: str = "gz", slot: str | int | None = None
    ) -> int:
        return self.camera_hub.acquire_viewer(drone_id, source=source, slot=slot)

    def wait_camera_frame(self, token: int, last_seq: int, timeout_s: float = 0.25) -> tuple[bool, int, bytes | None]:
        return self.camera_hub.wait_next_frame(token, last_seq, timeout_s=timeout_s)

    def release_camera_viewer(self, token: int) -> None:
        self.camera_hub.release_viewer(token)

    def stop_camera_streams(self, slot: str | int | None = None) -> dict[str, Any]:
        if slot is not None and str(slot).strip() != "":
            self.camera_hub.stop_slot(slot)
        else:
            self.camera_hub.stop_all()
        return {"ok": True}

    def get_state(self) -> dict[str, Any]:
        snap = self.store.snapshot()
        snap["camera"] = self.camera_hub.status_snapshot()
        snap["relocate"] = read_relocate_status(self.evidence_dir)
        return snap

    def compute_geodesic(self, lat_deg: float, lon_deg: float) -> dict[str, Any]:
        return compute_geodesic_from_state(self.get_state(), lat_deg, lon_deg)

    def request_relocate(self, lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> tuple[int, dict[str, Any]]:
        return submit_relocate_request(self.evidence_dir, self.get_state(), lat_deg, lon_deg, alt_m)

    def _enqueue_and_wait(self, kind: str, payload: Any, timeout_s: float = 4.0) -> dict[str, Any]:
        done = threading.Event()
        holder: dict[str, Any] = {}
        self._cmd_queue.put((kind, payload, done, holder))
        if not done.wait(timeout=timeout_s):
            raise TimeoutError(f"Timed out waiting for ROS2 thread ({kind})")
        if "error" in holder:
            raise RuntimeError(holder["error"])
        return holder["result"]

    def select_lead(self, drone_id: int) -> dict[str, Any]:
        res = self._enqueue_and_wait("params", {"lead_drone_id": int(drone_id)})
        return {**res, "lead_drone_id": int(drone_id)}

    def send_teleop(self, vx_mps: float, vy_mps: float) -> dict[str, Any]:
        return self._enqueue_and_wait("teleop", (vx_mps, vy_mps))

    def send_goal(self, lat_deg: float, lon_deg: float) -> dict[str, Any]:
        return self._enqueue_and_wait("goal", (lat_deg, lon_deg))

    def preview_route(self, waypoints: list[tuple[float, float]]) -> dict[str, Any]:
        return compute_route_preview_from_state(self.get_state(), waypoints)

    def send_route(self, waypoints: list[tuple[float, float]]) -> dict[str, Any]:
        snap = self.get_state()
        m = snap.get("mission") or {}
        if m.get("lead_drone_id") is not None:
            raise RuntimeError("Cannot run fleet waypoint route while Lead Drone mode is active (Clear Lead first)")
        preview = compute_route_preview_from_state(snap, waypoints)
        if not preview["geofence_ok"]:
            raise RuntimeError(preview["geofence_reason"])
        res = self._enqueue_and_wait("route", waypoints)
        return {**res, "eta_s": preview["eta_s"], "total_distance_m": preview["total_distance_m"]}

    def cancel_mission(self) -> dict[str, Any]:
        return self._enqueue_and_wait("cancel", None)

    def set_params(self, params: dict[str, Any]) -> dict[str, Any]:
        cleaned = validate_params_payload(params)
        return self._enqueue_and_wait("params", cleaned)

    def set_nofly_zones(self, zones: list[dict[str, Any]]) -> dict[str, Any]:
        return self._enqueue_and_wait("params", {"nofly_zones_json": json.dumps({"zones": zones})})

    def trigger_arrival_action(self, action: str) -> dict[str, Any]:
        act = validate_arrival_action_payload({"action": action})
        res = self._enqueue_and_wait(
            "params",
            {"arrival_action_json": json.dumps({"action": act, "nonce": round(time.monotonic(), 6)})},
        )
        return {**res, "action": act}

    def trigger_corridor_action(self, action: str) -> dict[str, Any]:
        act = validate_corridor_action_payload({"action": action})
        res = self._enqueue_and_wait(
            "params",
            {"corridor_action_json": json.dumps({"action": act, "nonce": round(time.monotonic(), 6)})},
        )
        return {**res, "action": act}

    def trigger_demo_hit(
        self,
        drone_id: int | None = None,
        target_type: str = "building",
        target_label: str = "Demo Building",
    ) -> dict[str, Any]:
        did, ttype, tlabel = validate_demo_hit_payload(
            {"drone_id": drone_id, "target_type": target_type, "target_label": target_label},
            n_drones=self.n_drones,
        )
        payload = {
            "action": "demo_hit",
            "drone_id": did,
            "target_type": ttype,
            "target_label": tlabel,
            "nonce": round(time.monotonic(), 6),
        }
        res = self._enqueue_and_wait("params", {"virtual_hit_action_json": json.dumps(payload)})
        return {**res, "action": "demo_hit", "drone_id": did, "target_type": ttype, "target_label": tlabel}

    def clear_virtual_hits(self) -> dict[str, Any]:
        payload = {"action": "clear_hits", "nonce": round(time.monotonic(), 6)}
        res = self._enqueue_and_wait("params", {"virtual_hit_action_json": json.dumps(payload)})
        return {**res, "action": "clear_hits"}

    def load_buildings(
        self,
        radius_m: float = DEFAULT_BUILDING_RADIUS_M,
        force_refresh: bool = False,
    ) -> dict[str, Any]:
        snap = self.get_state()
        origin = (snap.get("mission") or {}).get("world_geo_origin")
        if not isinstance(origin, dict):
            raise RuntimeError("PX4 HomePosition not received yet")
        load_res = load_buildings_for_location(
            float(origin["lat0_deg"]),
            float(origin["lon0_deg"]),
            float(origin.get("alt0_m") or 0.0),
            radius_m=float(radius_m),
            cache_dir=self.evidence_dir / ".osm_cache",
            timeout_s=4.0,
            force_refresh=bool(force_refresh),
        )
        res = self._enqueue_and_wait(
            "params",
            {
                "osm_buildings_json": serialize_buildings_payload(load_res),
                "osm_buildings_enabled": True,
            },
            timeout_s=6.0,
        )
        unknown_cnt = sum(1 for b in load_res.buildings if b.height_m is None)
        return {
            **res,
            "source": load_res.source,
            "fallback_reason": load_res.fallback_reason,
            "attribution": load_res.attribution,
            "cache_path": load_res.cache_path,
            "count": len(load_res.buildings),
            "unknown_height_count": unknown_cnt,
        }

    def clear_buildings(self) -> dict[str, Any]:
        res = self._enqueue_and_wait(
            "params",
            {"osm_buildings_json": "", "osm_buildings_enabled": False},
        )
        return {**res, "cleared": True}

    def _drain_commands(self) -> None:
        latest_demand: list[tuple[int, str]] | None = None
        while True:
            try:
                latest_demand = self._camera_demand_queue.get_nowait()
            except queue.Empty:
                break
        if latest_demand is not None:
            self.camera_streams_pub.publish(self._String(data=format_camera_streams_payload(latest_demand)))

        while True:
            try:
                kind, payload, done, holder = self._cmd_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "goal":
                lat_deg, lon_deg = payload
                msg = self._NavSatFix()
                msg.latitude = float(lat_deg)
                msg.longitude = float(lon_deg)
                msg.altitude = float("nan")
                self.goal_pub.publish(msg)
                holder["result"] = {"ok": True, "lat": lat_deg, "lon": lon_deg}
                done.set()
            elif kind == "route":
                route_payload = {
                    "waypoints": [{"lat": float(lat), "lon": float(lon)} for lat, lon in payload],
                }
                self.route_pub.publish(self._String(data=json.dumps(route_payload)))
                holder["result"] = {"ok": True, "count": len(payload)}
                done.set()
            elif kind == "teleop":
                vx_mps, vy_mps = payload
                tmsg = self._Twist()
                tmsg.linear.x = float(vx_mps)
                tmsg.linear.y = float(vy_mps)
                self.teleop_pub.publish(tmsg)
                holder["result"] = {"ok": True, "vx": vx_mps, "vy": vy_mps}
                done.set()
            elif kind == "cancel":
                if not self.cancel_client.service_is_ready():
                    holder["error"] = "/swarm/cancel service unavailable"
                    done.set()
                    continue
                fut = self.cancel_client.call_async(self._Trigger.Request())

                def _on_cancel(f, d=done, h=holder) -> None:
                    exc = f.exception()
                    if exc is not None:
                        h["error"] = str(exc)
                    else:
                        r = f.result()
                        h["result"] = {"ok": bool(r.success), "message": r.message}
                    d.set()

                fut.add_done_callback(_on_cancel)
            elif kind == "params":
                if not self.param_client.service_is_ready():
                    holder["error"] = "/master/set_parameters_atomically unavailable"
                    done.set()
                    continue
                plist = []
                for k, v in payload.items():
                    name = str(k)
                    p = self._Parameter(name=name)
                    if name in DOUBLE_PARAM_NAMES:
                        fval = float("nan") if v is None else float(v)
                        p.value = self._ParameterValue(type=self._ParameterType.PARAMETER_DOUBLE, double_value=fval)
                    elif isinstance(v, bool):
                        p.value = self._ParameterValue(type=self._ParameterType.PARAMETER_BOOL, bool_value=v)
                    elif isinstance(v, int):
                        p.value = self._ParameterValue(type=self._ParameterType.PARAMETER_INTEGER, integer_value=v)
                    elif isinstance(v, float):
                        p.value = self._ParameterValue(type=self._ParameterType.PARAMETER_DOUBLE, double_value=v)
                    else:
                        p.value = self._ParameterValue(type=self._ParameterType.PARAMETER_STRING, string_value=str(v))
                    plist.append(p)
                fut = self.param_client.call_async(self._SetParametersAtomically.Request(parameters=plist))

                def _on_params(f, d=done, h=holder) -> None:
                    exc = f.exception()
                    if exc is not None:
                        h["error"] = str(exc)
                    else:
                        res = f.result().result
                        if not res.successful:
                            h["error"] = res.reason
                        else:
                            h["result"] = {"ok": True}
                    d.set()

                fut.add_done_callback(_on_params)

    def spin_and_close(self) -> None:
        try:
            self._rclpy.spin(self.node)
        finally:
            self.camera_hub.close()
            self.server.shutdown()
            self.server.server_close()
            self.node.destroy_node()


def main() -> None:
    """Entry point for the ROS2 container Leaflet Map UI."""
    import rclpy

    rclpy.init()
    ui_node = MapUINode()
    try:
        ui_node.spin_and_close()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
