#!/usr/bin/env python3
"""Launch PX4 SITL fleet instances with the same routing and grid as ROS2."""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationTarget,
    grid_targets,
)
from swarmnet_master.routing import QGC_PORT, VehicleRoute

SPAWN_HEIGHT_M = 0.15
DEFAULT_RUNS_DIR = Path("/var/log/swarmnet/px4/fleet_runs")
DEFAULT_PX4_GZ_MODELS = Path("/opt/PX4-Autopilot/Tools/simulation/gz/models")
DEFAULT_PX4_GZ_WORLDS = Path("/opt/PX4-Autopilot/Tools/simulation/gz/worlds")
DEFAULT_GZ_ENV_SH = Path("/opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh")

_SPHERICAL_RE = re.compile(r"<spherical_coordinates>.*?</spherical_coordinates>", re.DOTALL)


def patch_world_spherical_coordinates(
    world_sdf_text: str,
    *,
    home_lat: float,
    home_lon: float,
    home_alt: float = 0.0,
) -> str:
    """Replace <spherical_coordinates> inside a Gazebo world SDF with WGS-84 ENU origin."""
    if not (-90.0 <= float(home_lat) <= 90.0):
        raise ValueError(f"home_lat out of bounds [-90, 90]: {home_lat!r}")
    if not (-180.0 <= float(home_lon) <= 180.0):
        raise ValueError(f"home_lon out of bounds [-180, 180]: {home_lon!r}")
    replacement = (
        "<spherical_coordinates>\n"
        "      <surface_model>EARTH_WGS84</surface_model>\n"
        "      <world_frame_orientation>ENU</world_frame_orientation>\n"
        f"      <latitude_deg>{float(home_lat):.8f}</latitude_deg>\n"
        f"      <longitude_deg>{float(home_lon):.8f}</longitude_deg>\n"
        f"      <elevation>{float(home_alt):.3f}</elevation>\n"
        "    </spherical_coordinates>"
    )
    if _SPHERICAL_RE.search(world_sdf_text):
        return _SPHERICAL_RE.sub(replacement, world_sdf_text, count=1)
    if "</world>" in world_sdf_text:
        return world_sdf_text.replace("</world>", f"    {replacement}\n  </world>", 1)
    raise ValueError("Gazebo SDF missing <spherical_coordinates> and </world>")


def prepare_world_sdf(
    directory: Path,
    *,
    home_lat: float | None = None,
    home_lon: float | None = None,
    home_alt: float = 0.0,
    shadows: bool = True,
    px4_worlds_dir: Path = DEFAULT_PX4_GZ_WORLDS,
) -> Path:
    """Write run-local swarm_world.sdf with optional relocated <spherical_coordinates> and shadow setting."""
    world_text = (px4_worlds_dir / "default.sdf").read_text(encoding="utf-8")
    if not shadows:
        world_text = world_text.replace("<shadows>true</shadows>", "<shadows>false</shadows>")
        world_text = world_text.replace("<cast_shadows>true</cast_shadows>", "<cast_shadows>false</cast_shadows>")
    if home_lat is not None and home_lon is not None:
        world_text = patch_world_spherical_coordinates(
            world_text,
            home_lat=float(home_lat),
            home_lon=float(home_lon),
            home_alt=float(home_alt),
        )
    world_sdf = directory / "swarm_world.sdf"
    world_sdf.write_text(world_text, encoding="utf-8")
    return world_sdf


def prepare_camera_sdf_assets(
    directory: Path,
    *,
    width: int = 640,
    height: int = 480,
    fps: float = 5.0,
    shadows: bool = False,
    home_lat: float | None = None,
    home_lon: float | None = None,
    home_alt: float = 0.0,
    px4_models_dir: Path = DEFAULT_PX4_GZ_MODELS,
    px4_worlds_dir: Path = DEFAULT_PX4_GZ_WORLDS,
) -> tuple[Path, Path]:
    """Create run-local world and x500_mono_cam SDF files with bounded resolution, rate, and optional home."""
    if width <= 0 or height <= 0 or fps <= 0:
        raise ValueError(f"Invalid camera geometry/rate: {width}x{height}@{fps}")

    world_sdf = prepare_world_sdf(
        directory,
        home_lat=home_lat,
        home_lon=home_lon,
        home_alt=home_alt,
        shadows=shadows,
        px4_worlds_dir=px4_worlds_dir,
    )

    fps_str = str(int(fps)) if float(fps).is_integer() else f"{fps:g}"
    mono_text = (px4_models_dir / "mono_cam" / "model.sdf").read_text(encoding="utf-8")
    mono_text = (
        mono_text.replace("<width>1280</width>", f"<width>{int(width)}</width>")
        .replace("<height>960</height>", f"<height>{int(height)}</height>")
        .replace("<update_rate>30</update_rate>", f"<update_rate>{fps_str}</update_rate>")
        .replace("<visualize>true</visualize>", "<visualize>false</visualize>")
    )
    mono_sdf = directory / "swarm_mono_cam.sdf"
    mono_sdf.write_text(mono_text, encoding="utf-8")

    x500_base_sdf = px4_models_dir / "x500" / "model.sdf"
    xm_text = (px4_models_dir / "x500_mono_cam" / "model.sdf").read_text(encoding="utf-8")
    xm_text = xm_text.replace("model://mono_cam", f"file://{mono_sdf}")
    xm_text = xm_text.replace("<uri>x500</uri>", f"<uri>file://{x500_base_sdf}</uri>")
    xm_sdf = directory / "swarm_x500_mono_cam.sdf"
    xm_sdf.write_text(xm_text, encoding="utf-8")
    return world_sdf, xm_sdf


def _start_gazebo_world(
    directory: Path,
    world_sdf: Path,
    *,
    model_sdf: Path | None = None,
    model_name: str = "",
    spawn_xyz: tuple[float, float, float] | None = None,
) -> subprocess.Popen:
    """Start headless Gazebo with world_sdf and optionally pre-spawn camera-equipped drone model."""
    gz_log = directory / "gz_world.log"
    gz_handle = gz_log.open("wb")
    gz_proc = subprocess.Popen(
        [
            "bash",
            "-lc",
            f"source {DEFAULT_GZ_ENV_SH} && exec gz sim --verbose=1 -r -s {world_sdf}",
        ],
        stdout=gz_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    gz_handle.close()

    deadline = time.monotonic() + 30.0
    ready = False
    while time.monotonic() < deadline:
        if gz_proc.poll() is not None:
            raise RuntimeError(f"Gazebo world exited early ({gz_proc.returncode}); see {gz_log}")
        probe = subprocess.run(
            [
                "bash",
                "-lc",
                f"source {DEFAULT_GZ_ENV_SH} && gz service -i --service /world/default/scene/info 2>/dev/null",
            ],
            capture_output=True,
            text=True,
        )
        if "Service providers" in probe.stdout:
            ready = True
            break
        time.sleep(0.5)
    if not ready:
        raise RuntimeError(f"Timed out waiting for /world/default/scene/info; see {gz_log}")

    if model_sdf is not None and model_name and spawn_xyz is not None:
        east, north, up = spawn_xyz
        create_cmd = (
            f"source {DEFAULT_GZ_ENV_SH} && "
            "gz service -s /world/default/create --reqtype gz.msgs.EntityFactory "
            "--reptype gz.msgs.Boolean --timeout 5000 "
            f"--req 'sdf_filename: \"{model_sdf}\", name: \"{model_name}\", "
            f"allow_renaming: false, pose: {{position: {{x: {east}, y: {north}, z: {up}}}}}'"
        )
        subprocess.run(["bash", "-lc", create_cmd], check=True)
    return gz_proc


@dataclass(frozen=True)
class DroneInstance:
    route: VehicleRoute
    target: FormationTarget

    @property
    def spawn_xyz(self) -> tuple[float, float, float]:
        return self.target.x, self.target.y, SPAWN_HEIGHT_M


def build_instances(n_drones: int, grid_width: int = DEFAULT_GRID_WIDTH,
                    spacing_m: float = DEFAULT_SPACING_M,
                    altitude_m: float = DEFAULT_ALTITUDE_M) -> list[DroneInstance]:
    return [DroneInstance(VehicleRoute(target.drone_id), target)
            for target in grid_targets(n_drones, grid_width, spacing_m, altitude_m)]


def px4_command(
    directory: Path,
    drone: DroneInstance,
    *,
    camera_drone_id: int = 0,
    camera_model_name: str = "",
    home_lat: float | None = None,
    home_lon: float | None = None,
    home_alt: float = 0.0,
) -> tuple[dict[str, str], list[str]]:
    route = drone.route
    east, north, up = drone.spawn_xyz
    use_camera = camera_drone_id > 0 and route.drone_id == camera_drone_id
    environment = {
        **os.environ,
        "PX4_INSTANCE": str(route.instance),
        "PX4_SYS_AUTOSTART": "4010" if use_camera else "4001",
        "PX4_SIM_MODEL": "gz_x500_mono_cam" if use_camera else "gz_x500",
        "PX4_GZ_MODEL_POSE": f"{east},{north},{up},0,0,0",
        "SWARM_STATE_DIR": str(directory / route.state_dir),
        "SWARM_OFFBOARD_PORT": str(route.offboard_port),
        "SWARM_MAVROS_PORT": str(route.mavros_port),
        "SWARM_GCS_SOURCE_PORT": str(route.gcs_source_port),
        "QGC_PORT": str(QGC_PORT),
    }
    if home_lat is not None and home_lon is not None:
        environment["PX4_HOME_LAT"] = f"{float(home_lat):.8f}"
        environment["PX4_HOME_LON"] = f"{float(home_lon):.8f}"
        environment["PX4_HOME_ALT"] = f"{float(home_alt):.3f}"
    if use_camera and camera_model_name:
        environment["PX4_GZ_MODEL_NAME"] = camera_model_name
    return environment, ["bash", str(Path(__file__).with_name("spawn_one_drone.sh"))]


def manifest(fleet: list[DroneInstance]) -> list[dict]:
    return [
        {
            "drone_id": drone.route.drone_id,
            "px4_instance": drone.route.instance,
            "px4_offboard_port": drone.route.offboard_port,
            "mavros_port": drone.route.mavros_port,
            "px4_gcs_source_port": drone.route.gcs_source_port,
            "qgc_port": QGC_PORT,
            "mavros_namespace": drone.route.namespace,
            "state_dir": drone.route.state_dir,
            "spawn_world_enu": drone.spawn_xyz,
            "desired_world_enu": (drone.target.x, drone.target.y, drone.target.z),
        }
        for drone in fleet
    ]


def check_running(processes: dict[int, subprocess.Popen], *, keep_alive_on_loss: bool = False) -> None:
    exited: list[tuple[int, int]] = []
    for drone_id, process in list(processes.items()):
        if (status := process.poll()) is not None:
            if not keep_alive_on_loss:
                raise RuntimeError(f"PX4 vehicle {drone_id} exited with code {status}")
            exited.append((drone_id, status))
    for drone_id, status in exited:
        processes.pop(drone_id, None)
        print(
            f"PX4 vehicle {drone_id} exited with code {status}; keeping remaining {len(processes)} vehicles alive",
            flush=True,
        )
        if not processes:
            raise RuntimeError("All PX4 vehicles exited")


def spawn(
    fleet: list[DroneInstance],
    directory: Path,
    *,
    keep_alive_on_loss: bool = False,
    camera_drone_id: int = 0,
    camera_width: int = 640,
    camera_height: int = 480,
    camera_fps: float = 5.0,
    camera_shadows: bool = False,
    home_lat: float | None = None,
    home_lon: float | None = None,
    home_alt: float = 0.0,
) -> None:
    processes: dict[int, subprocess.Popen] = {}
    gz_proc: subprocess.Popen | None = None
    cam_model_name = ""
    try:
        if camera_drone_id > 0:
            cam_drones = [d for d in fleet if d.route.drone_id == camera_drone_id]
            if not cam_drones:
                raise ValueError(f"--camera-drone-id {camera_drone_id} outside fleet 1..{len(fleet)}")
            cam_drone = cam_drones[0]
            cam_model_name = f"x500_mono_cam_{cam_drone.route.instance}"
            world_sdf, cam_sdf = prepare_camera_sdf_assets(
                directory,
                width=camera_width,
                height=camera_height,
                fps=camera_fps,
                shadows=camera_shadows,
                home_lat=home_lat,
                home_lon=home_lon,
                home_alt=home_alt,
            )
            gz_proc = _start_gazebo_world(
                directory,
                world_sdf,
                model_sdf=cam_sdf,
                model_name=cam_model_name,
                spawn_xyz=cam_drone.spawn_xyz,
            )
        elif home_lat is not None and home_lon is not None:
            world_sdf = prepare_world_sdf(
                directory,
                home_lat=home_lat,
                home_lon=home_lon,
                home_alt=home_alt,
                shadows=True,
            )
            gz_proc = _start_gazebo_world(directory, world_sdf)
        for drone in fleet:
            route = drone.route
            env, command = px4_command(
                directory,
                drone,
                camera_drone_id=camera_drone_id,
                camera_model_name=cam_model_name,
                home_lat=home_lat,
                home_lon=home_lon,
                home_alt=home_alt,
            )
            path = directory / f"vehicle_{route.drone_id}.log"
            with path.open("xb") as output:
                processes[route.drone_id] = subprocess.Popen(
                    command, env=env, stdout=output, stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            marker = f"SwarmNet PX4 instance {route.instance} ready"
            deadline = time.monotonic() + 90
            while marker not in path.read_text(errors="replace"):
                check_running(processes)
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"PX4 vehicle {route.drone_id} startup timed out; see {path}")
                time.sleep(0.2)
            print(f"Vehicle {route.drone_id} completed PX4 startup; log: {path}", flush=True)
        print(f"{len(processes)} PX4 vehicles started; flight not yet verified", flush=True)
        while True:
            check_running(processes, keep_alive_on_loss=keep_alive_on_loss)
            time.sleep(0.5)
    finally:
        targets = list(processes.values())
        if gz_proc is not None:
            targets.append(gz_proc)
        for process in targets:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for process in targets:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def stop_on_signal(signum, frame) -> None:
    raise KeyboardInterrupt


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n", type=int, default=2)
    parser.add_argument("--grid-width", type=int, default=DEFAULT_GRID_WIDTH)
    parser.add_argument("--spacing", type=float, default=DEFAULT_SPACING_M)
    parser.add_argument("--altitude", type=float, default=DEFAULT_ALTITUDE_M)
    parser.add_argument("--log-dir", type=Path, help="New directory for this run")
    parser.add_argument("--dry-run", action="store_true", help="Print the plan without starting PX4")
    parser.add_argument(
        "--keep-alive-on-loss",
        action="store_true",
        help="Keep remaining PX4 instances alive if one instance exits after boot",
    )
    parser.add_argument(
        "--camera-drone-id",
        type=int,
        default=0,
        help="1-based drone ID to spawn with gz_x500_mono_cam (0 disables camera model)",
    )
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-fps", type=float, default=5.0)
    parser.add_argument(
        "--camera-shadows",
        action="store_true",
        help="Keep Gazebo cast shadows enabled when spawning camera world (slower in software Ogre2)",
    )
    parser.add_argument("--home-lat", type=float, default=None, help="Relocated Gazebo spherical_coordinates latitude (deg)")
    parser.add_argument("--home-lon", type=float, default=None, help="Relocated Gazebo spherical_coordinates longitude (deg)")
    parser.add_argument("--home-alt", type=float, default=0.0, help="Relocated Gazebo spherical_coordinates elevation (m)")
    args = parser.parse_args()
    if (args.home_lat is None) != (args.home_lon is None):
        parser.error("--home-lat and --home-lon must be specified together")
    try:
        fleet = build_instances(args.n, args.grid_width, args.spacing, args.altitude)
    except ValueError as error:
        parser.error(str(error))
    plan = json.dumps(manifest(fleet), indent=2)
    if args.dry_run:
        print(plan)
        return
    if args.log_dir is None:
        DEFAULT_RUNS_DIR.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="run_", dir=DEFAULT_RUNS_DIR))
    else:
        directory = args.log_dir.resolve()
        directory.mkdir(parents=True)
    (directory / "swarm_manifest.json").write_text(plan + "\n", encoding="utf-8")
    print(f"Planned fleet: {directory / 'swarm_manifest.json'}", flush=True)
    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        spawn(
            fleet,
            directory,
            keep_alive_on_loss=args.keep_alive_on_loss,
            camera_drone_id=args.camera_drone_id,
            camera_width=args.camera_width,
            camera_height=args.camera_height,
            camera_fps=args.camera_fps,
            camera_shadows=args.camera_shadows,
            home_lat=args.home_lat,
            home_lon=args.home_lon,
            home_alt=args.home_alt,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
