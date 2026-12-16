#!/usr/bin/env python3
"""Host simulation lifecycle manager supporting clean Gazebo/PX4 home relocation."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import COMPOSE_FILE, _docker_cmd, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402

HEARTBEAT_FILE = EVIDENCE_DIR / ".sim_manager_heartbeat.json"
REQUEST_FILE = EVIDENCE_DIR / ".relocate_request.json"
STATUS_FILE = EVIDENCE_DIR / ".relocate_status.json"
DEFAULT_ESTIMATED_RESTART_S = 110.0


def _atomic_write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(f".tmp.{os.getpid()}.{uuid.uuid4().hex[:6]}")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)


def _read_json(path: Path) -> dict | None:
    try:
        if not path.is_file():
            return None
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, json.JSONDecodeError):
        return None


class SimManager:
    """Own live px4_sitl + ros2_nodes processes and orchestrate clean world relocations."""

    def __init__(
        self,
        *,
        n_drones: int = 5,
        grid_width: int = 3,
        spacing_m: float = 2.0,
        altitude_m: float = 2.5,
        home_lat: float | None = None,
        home_lon: float | None = None,
        home_alt: float = 0.0,
        camera_drone_id: int = 1,
        camera_width: int = 640,
        camera_height: int = 480,
        camera_fps: float = 5.0,
        geofence_radius_m: float = 150.0,
        build_ros: bool = True,
        takeoff_after_start: bool = True,
        ui_port: int = 8080,
    ) -> None:
        self.n_drones = int(n_drones)
        self.grid_width = int(grid_width)
        self.spacing_m = float(spacing_m)
        self.altitude_m = float(altitude_m)
        self.home_lat = home_lat
        self.home_lon = home_lon
        self.home_alt = float(home_alt)
        self.camera_drone_id = int(camera_drone_id)
        self.camera_width = int(camera_width)
        self.camera_height = int(camera_height)
        self.camera_fps = float(camera_fps)
        self.geofence_radius_m = float(geofence_radius_m)
        self.build_ros = bool(build_ros)
        self.takeoff_after_start = bool(takeoff_after_start)
        self.ui_port = int(ui_port)

        self.bg_procs: list[tuple[str, str, subprocess.Popen]] = []
        self._stop_hb = threading.Event()
        self._hb_thread: threading.Thread | None = None
        self._built_once = False
        self._estimated_restart_s = DEFAULT_ESTIMATED_RESTART_S

    def _start_heartbeat(self) -> None:
        if self._hb_thread is not None:
            return
        self._stop_hb.clear()

        def _loop() -> None:
            while not self._stop_hb.is_set():
                try:
                    _atomic_write_json(
                        HEARTBEAT_FILE,
                        {
                            "wall_time_s": time.time(),
                            "pid": os.getpid(),
                            "n_drones": self.n_drones,
                            "camera_drone_id": self.camera_drone_id,
                            "home_lat": self.home_lat,
                            "home_lon": self.home_lon,
                            "home_alt": self.home_alt,
                            "estimated_restart_s": self._estimated_restart_s,
                        },
                    )
                except OSError:
                    pass
                self._stop_hb.wait(2.0)

        self._hb_thread = threading.Thread(target=_loop, name="sim-manager-hb", daemon=True)
        self._hb_thread.start()

    def _stop_heartbeat(self) -> None:
        self._stop_hb.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=3.0)
            self._hb_thread = None
        HEARTBEAT_FILE.unlink(missing_ok=True)

    def _run_colcon_build(self) -> None:
        run_fg(
            "ros2_nodes",
            "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
            "source /opt/ros/humble/setup.bash && "
            "colcon build --base-paths /ros2_ws/src/swarmnet "
            "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
            timeout=180.0,
        )
        self._built_once = True

    def _bring_up_stack(self, home_lat: float | None, home_lon: float | None, home_alt: float) -> dict:
        t0 = time.monotonic()
        ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
        cam_flags = (
            f"--camera-drone-id {self.camera_drone_id} "
            f"--camera-width {self.camera_width} "
            f"--camera-height {self.camera_height} "
            f"--camera-fps {self.camera_fps}"
            if self.camera_drone_id > 0
            else ""
        )
        home_flags = (
            f"--home-lat {float(home_lat):.8f} --home-lon {float(home_lon):.8f} --home-alt {float(home_alt):.3f}"
            if home_lat is not None and home_lon is not None
            else ""
        )
        spawn_cmd = (
            f"python3 /px4_config/scripts/drone_spawn.py "
            f"--n {self.n_drones} --grid-width {self.grid_width} "
            f"--spacing {self.spacing_m} --altitude {self.altitude_m} "
            f"--keep-alive-on-loss {cam_flags} {home_flags}"
        ).strip()
        spawn_proc = start_bg("px4_sitl", "mgr_spawn", spawn_cmd)
        self.bg_procs.append(("px4_sitl", "mgr_spawn", spawn_proc))

        expected_marker = f"{self.n_drones} PX4 vehicles started"
        boot_deadline = time.monotonic() + 150.0
        while time.monotonic() < boot_deadline:
            if spawn_proc.poll() is not None:
                raise RuntimeError(f"mgr_spawn exited early rc={spawn_proc.returncode}")
            chk = subprocess.run(
                _docker_cmd("px4_sitl", "cat /tmp/step7_mgr_spawn.log 2>/dev/null || true"),
                capture_output=True,
                text=True,
            )
            if expected_marker in chk.stdout:
                break
            time.sleep(1.0)
        else:
            raise TimeoutError(f"Timed out waiting for '{expected_marker}'")

        self.bg_procs.append((
            "px4_sitl",
            "mgr_truth",
            start_bg(
                "px4_sitl",
                "mgr_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))

        if self.camera_drone_id > 0:
            cam_inst = self.camera_drone_id - 1
            self.bg_procs.append((
                "px4_sitl",
                "mgr_gzcam",
                start_bg(
                    "px4_sitl",
                    "mgr_gzcam",
                    "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                    f"exec python3 /px4_config/scripts/gz_camera_bridge.py "
                    f"--host 0.0.0.0 --port 17050 --model-hint x500_mono_cam_{cam_inst} "
                    f"--max-width {self.camera_width} --max-height {self.camera_height} --max-fps 10.0",
                ),
            ))

        self.bg_procs.append((
            "ros2_nodes",
            "mgr_mavros",
            start_bg(
                "ros2_nodes",
                "mgr_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py "
                f"n_drones:={self.n_drones} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {self.n_drones} --output /tmp/mgr_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )

        phone_url = os.environ.get("SWARM_PHONE_CAMERA_URL", "").strip()
        phone_drone = os.environ.get("SWARM_PHONE_CAMERA_DRONE_ID", "").strip() or "1"
        env_parts: list[str] = []
        if self.camera_drone_id > 0:
            env_parts.append(
                f"SWARM_GZ_CAMERA_URL='http://px4_sitl:17050/video' SWARM_GZ_CAMERA_DRONE_ID={self.camera_drone_id}"
            )
        if phone_url:
            env_parts.append(f"SWARM_PHONE_CAMERA_URL='{phone_url}' SWARM_PHONE_CAMERA_DRONE_ID={phone_drone}")
        cam_env = ("export " + " ".join(env_parts) + " && ") if env_parts else ""

        self.bg_procs.append((
            "ros2_nodes",
            "mgr_grid",
            start_bg(
                "ros2_nodes",
                "mgr_grid",
                f"{ros_env} && {cam_env}PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={self.n_drones} grid_width:={self.grid_width} spacing_m:={self.spacing_m} "
                f"altitude_m:={self.altitude_m} formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
                f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:={self.geofence_radius_m} "
                f"leader_max_speed_mps:=1.5 leader_max_accel_mps2:=0.75 "
                f"leader_max_lateral_accel_mps2:=0.5 leader_corner_fillet_m:=3.0 "
                f"goal_tolerance_m:=0.30 follower_params_file:=/tmp/mgr_params.yaml "
                f"enable_map_ui:=true enable_camera_bridge:=true map_ui_host:=0.0.0.0 map_ui_port:={self.ui_port}",
            ),
        ))

        if self.takeoff_after_start:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
                f"--n-drones {self.n_drones} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
                timeout=260.0,
            )

        origin_ready = None
        ui_deadline = time.monotonic() + 30.0
        while time.monotonic() < ui_deadline:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{self.ui_port}/api/state", timeout=2.0) as resp:
                    st = json.loads(resp.read().decode("utf-8"))
                    orig = (st.get("mission") or {}).get("world_geo_origin")
                    if isinstance(orig, dict):
                        origin_ready = orig
                        break
            except Exception:
                pass
            time.sleep(0.5)
        if origin_ready is None:
            raise TimeoutError("Timed out waiting for Map UI world_geo_origin")
        if home_lat is not None and home_lon is not None:
            dlat = abs(float(origin_ready["lat0_deg"]) - float(home_lat))
            dlon = abs(float(origin_ready["lon0_deg"]) - float(home_lon))
            if dlat > 0.005 or dlon > 0.005:
                raise RuntimeError(
                    f"Relocated world_geo_origin mismatch: got ({origin_ready['lat0_deg']}, {origin_ready['lon0_deg']}), "
                    f"expected ({home_lat}, {home_lon})"
                )

        self.home_lat = float(origin_ready["lat0_deg"])
        self.home_lon = float(origin_ready["lon0_deg"])
        self.home_alt = float(origin_ready["alt0_m"])
        bringup_s = round(time.monotonic() - t0, 2)
        return {"world_geo_origin": origin_ready, "bringup_duration_s": bringup_s}

    def start_initial(self) -> dict:
        os.environ.update(load_env_lock())
        EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
        REQUEST_FILE.unlink(missing_ok=True)
        _atomic_write_json(
            STATUS_FILE,
            {
                "state": "idle",
                "phase": "starting",
                "request_id": None,
                "restart_duration_s": None,
                "error": None,
                "updated_wall_s": time.time(),
            },
        )
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)
        if self.build_ros and not self._built_once:
            self._run_colcon_build()
        info = self._bring_up_stack(self.home_lat, self.home_lon, self.home_alt)
        self._start_heartbeat()
        _atomic_write_json(
            STATUS_FILE,
            {
                "state": "idle",
                "phase": "ready",
                "request_id": None,
                "target_lat": self.home_lat,
                "target_lon": self.home_lon,
                "target_alt": self.home_alt,
                "restart_duration_s": None,
                "error": None,
                "updated_wall_s": time.time(),
            },
        )
        return info

    def _write_status(
        self,
        *,
        state: str,
        phase: str,
        req: dict,
        restart_duration_s: float | None = None,
        error: str | None = None,
    ) -> None:
        _atomic_write_json(
            STATUS_FILE,
            {
                "state": state,
                "phase": phase,
                "request_id": req.get("request_id"),
                "target_lat": req.get("lat"),
                "target_lon": req.get("lon"),
                "target_alt": req.get("alt", 0.0),
                "distance_km": req.get("distance_km"),
                "bearing_deg": req.get("bearing_deg"),
                "restart_duration_s": restart_duration_s,
                "error": error,
                "updated_wall_s": time.time(),
            },
        )

    def process_pending_relocate_once(self) -> dict | None:
        req = _read_json(REQUEST_FILE)
        if req is None:
            return None
        REQUEST_FILE.unlink(missing_ok=True)

        t_start = time.monotonic()
        lat = float(req["lat"])
        lon = float(req["lon"])
        alt = float(req.get("alt", 0.0))
        print(
            f"[sim_manager] Relocating simulation to ({lat:.7f}, {lon:.7f}, alt={alt:.1f}m) req={req.get('request_id')}",
            flush=True,
        )
        try:
            self._write_status(state="restarting", phase="stopping_previous_sim", req=req)
            stop_bg(self.bg_procs)
            self.bg_procs.clear()
            subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)

            self._write_status(state="restarting", phase="spawning_relocated_px4_gz", req=req)
            info = self._bring_up_stack(lat, lon, alt)
            dur_s = round(time.monotonic() - t_start, 2)
            self._estimated_restart_s = dur_s
            self._write_status(state="completed", phase="ready", req=req, restart_duration_s=dur_s)
            print(f"[sim_manager] Relocated cleanly in {dur_s:.2f}s -> origin={info['world_geo_origin']}", flush=True)
            return {
                "request_id": req.get("request_id"),
                "target": {"lat": lat, "lon": lon, "alt": alt},
                "distance_km": req.get("distance_km"),
                "bearing_deg": req.get("bearing_deg"),
                "restart_duration_s": dur_s,
                "world_geo_origin": info["world_geo_origin"],
            }
        except Exception as exc:
            dump_logs([(s, n_) for s, n_, _ in self.bg_procs])
            dur_s = round(time.monotonic() - t_start, 2)
            self._write_status(state="failed", phase="error", req=req, restart_duration_s=dur_s, error=str(exc))
            raise

    def shutdown(self) -> None:
        self._stop_heartbeat()
        stop_bg(self.bg_procs)
        self.bg_procs.clear()
        REQUEST_FILE.unlink(missing_ok=True)
        subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    parser.add_argument("--home-lat", type=float, default=None)
    parser.add_argument("--home-lon", type=float, default=None)
    parser.add_argument("--home-alt", type=float, default=0.0)
    parser.add_argument("--camera-drone-id", type=int, default=1)
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-fps", type=float, default=5.0)
    parser.add_argument("--no-build", action="store_true")
    parser.add_argument("--no-takeoff", action="store_true")
    args = parser.parse_args()

    mgr = SimManager(
        n_drones=args.n_drones,
        home_lat=args.home_lat,
        home_lon=args.home_lon,
        home_alt=args.home_alt,
        camera_drone_id=args.camera_drone_id,
        camera_width=args.camera_width,
        camera_height=args.camera_height,
        camera_fps=args.camera_fps,
        build_ros=not args.no_build,
        takeoff_after_start=not args.no_takeoff,
    )
    stop = False

    def _sig(_s, _f) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        info = mgr.start_initial()
        print(f"SIM_MANAGER_READY http://127.0.0.1:8080/ origin={json.dumps(info['world_geo_origin'])}", flush=True)
        while not stop:
            mgr.process_pending_relocate_once()
            time.sleep(0.5)
        return 0
    finally:
        mgr.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
