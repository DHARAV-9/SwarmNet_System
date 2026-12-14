#!/usr/bin/env python3
"""Start live N=5 SwarmNet v2 with Leaflet Map UI bound on ros2_nodes 0.0.0.0:8080 -> 127.0.0.1:8080."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import COMPOSE_FILE, _docker_cmd, dump_logs, run_fg, start_bg, stop_bg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def _start_detached(service: str, name: str, inner_cmd: str) -> None:
    log_path = f"/tmp/step7_{name}.log"
    cmd = f"rm -f {log_path} && ({inner_cmd}) > {log_path} 2>&1"
    subprocess.run(
        ["docker", "compose", "-f", str(COMPOSE_FILE), "exec", "-d", "-T", service, "bash", "-lc", cmd],
        check=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-drone-id", type=int, default=1, help="1-based drone ID for Gazebo camera (0 disables)")
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-fps", type=float, default=5.0)
    parser.add_argument(
        "--phone-fixture",
        action="store_true",
        help="Start local MJPEG fixture server on 127.0.0.1:17060/video if SWARM_PHONE_CAMERA_URL is unset",
    )
    parser.add_argument(
        "--setup-only",
        action="store_true",
        help="Leave detached container stack live after takeoff and MAP_UI_READY (stop later via clean_sim.sh)",
    )
    args = parser.parse_args()

    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    evidence_json = EVIDENCE_DIR / "step4_map_ui_verify.json"

    stop_ev = False

    def _on_sig(_s, _f) -> None:
        nonlocal stop_ev
        stop_ev = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    run_fg(
        "ros2_nodes",
        "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
        "source /opt/ros/humble/setup.bash && "
        "colcon build --base-paths /ros2_ws/src/swarmnet "
        "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
        timeout=180.0,
    )

    n = 5
    grid_width = 3
    spacing = 2.0
    altitude = 2.5
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    def _launch_bg(service: str, name: str, cmd: str) -> subprocess.Popen | None:
        if args.setup_only:
            _start_detached(service, name, cmd)
            return None
        proc = start_bg(service, name, cmd)
        bg_procs.append((service, name, proc))
        return proc

    try:
        cam_flags = (
            f"--camera-drone-id {args.camera_drone_id} --camera-width {args.camera_width} "
            f"--camera-height {args.camera_height} --camera-fps {args.camera_fps}"
            if args.camera_drone_id > 0
            else ""
        )
        spawn_proc = _launch_bg(
            "px4_sitl",
            "step4_spawn",
            f"python3 /px4_config/scripts/drone_spawn.py "
            f"--n {n} --grid-width {grid_width} --spacing {spacing} --altitude {altitude} "
            f"--keep-alive-on-loss {cam_flags}".strip(),
        )

        boot_deadline = time.monotonic() + 150.0
        while time.monotonic() < boot_deadline and not stop_ev:
            if spawn_proc is not None and spawn_proc.poll() is not None:
                raise RuntimeError(f"step4_spawn exited early with rc={spawn_proc.returncode}")
            chk = subprocess.run(
                _docker_cmd("px4_sitl", "cat /tmp/step7_step4_spawn.log 2>/dev/null || true"),
                capture_output=True,
                text=True,
            )
            if "5 PX4 vehicles started" in chk.stdout:
                print(chk.stdout.strip(), flush=True)
                break
            time.sleep(1.0)
        else:
            if not stop_ev:
                raise TimeoutError("Timed out waiting for 5 PX4 vehicles to start")

        _launch_bg(
            "px4_sitl",
            "step4_truth",
            "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
        )
        if args.camera_drone_id > 0:
            cam_inst = args.camera_drone_id - 1
            _launch_bg(
                "px4_sitl",
                "step4_gzcam",
                "source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null || true; "
                f"exec python3 /px4_config/scripts/gz_camera_bridge.py "
                f"--host 0.0.0.0 --port 17050 --model-hint x500_mono_cam_{cam_inst} "
                f"--max-width 640 --max-height 480 --max-fps 10.0",
            )

        phone_url = os.environ.get("SWARM_PHONE_CAMERA_URL", "").strip()
        phone_source_mode = "phone" if phone_url else ("fixture" if args.phone_fixture else "none")
        if not phone_url and args.phone_fixture:
            phone_url = "http://127.0.0.1:17060/video"
            _launch_bg(
                "ros2_nodes",
                "step4_phone_fixture",
                "exec python3 /swarmnet/scripts/mjpeg_fixture_server.py "
                "--host 127.0.0.1 --port 17060 --width 640 --height 480 --fps 8.0",
            )
            time.sleep(1.0)

        _launch_bg(
            "ros2_nodes",
            "step4_mavros",
            f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
        )

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step4_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )

        phone_drone = os.environ.get("SWARM_PHONE_CAMERA_DRONE_ID", "").strip() or "1"
        gz_url = "http://px4_sitl:17050/video" if args.camera_drone_id > 0 else ""
        gz_drone = str(args.camera_drone_id) if args.camera_drone_id > 0 else "1"
        env_parts: list[str] = []
        if gz_url:
            env_parts.append(f"SWARM_GZ_CAMERA_URL='{gz_url}' SWARM_GZ_CAMERA_DRONE_ID={gz_drone}")
        if phone_url:
            env_parts.append(f"SWARM_PHONE_CAMERA_URL='{phone_url}' SWARM_PHONE_CAMERA_DRONE_ID={phone_drone}")
        cam_env = ("export " + " ".join(env_parts) + " && ") if env_parts else ""

        _launch_bg(
            "ros2_nodes",
            "step4_grid",
            f"{ros_env} && {cam_env}PYTHONUNBUFFERED=1 ros2 launch swarmnet_master swarm_grid.launch.py "
            f"n_drones:={n} grid_width:={grid_width} spacing_m:={spacing} altitude_m:={altitude} "
            f"formation_preset:=grid use_hungarian:=true rebalance_on_loss:=true "
            f"stale_timeout_s:=2.5 mission_stale_timeout_s:=1.5 geofence_radius_m:=150.0 "
            f"lead_max_speed_mps:=1.5 lead_max_accel_mps2:=0.4 "
            f"lead_filter_alpha_pos:=0.70 lead_filter_alpha_vel:=0.65 "
            f"lead_cmd_leash_m:=0.35 lead_follower_brake_start_m:=2.0 lead_follower_brake_stop_m:=1.4 "
            f"goal_tolerance_m:=0.30 follower_params_file:=/tmp/step4_params.yaml "
            f"enable_map_ui:=true enable_camera_bridge:=true map_ui_host:=0.0.0.0 map_ui_port:=8080",
        )

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )

        port_map = subprocess.check_output(
            ["docker", "compose", "-f", str(V2_ROOT / "docker-compose.yml"), "port", "ros2_nodes", "8080"],
            text=True,
        ).strip()
        in_container_check = subprocess.check_output(
            _docker_cmd(
                "ros2_nodes",
                "python3 -c \"import urllib.request, json; "
                "html = urllib.request.urlopen('http://127.0.0.1:8080/').read().decode(); "
                "st = json.loads(urllib.request.urlopen('http://127.0.0.1:8080/api/state').read().decode()); "
                "print(json.dumps({'html_has_leaflet': 'L.map' in html, 'n_drones': st['n_drones'], "
                "'mission_state': st['mission'].get('state'), 'has_origin': bool(st['mission'].get('world_geo_origin'))}))\"",
            ),
            text=True,
        ).strip()

        info = {
            "url": "http://127.0.0.1:8080/",
            "phone_source_mode": phone_source_mode,
            "docker_port_mapping": port_map,
            "container_self_check": json.loads(in_container_check),
        }
        evidence_json.write_text(json.dumps(info, indent=2), encoding="utf-8")
        print(f"MAP_UI_READY {json.dumps(info)}", flush=True)

        if args.setup_only:
            return 0
        while not stop_ev:
            time.sleep(0.5)
        return 0
    except Exception:
        dump_logs([(s, n_) for s, n_, _ in bg_procs])
        if args.setup_only:
            subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)
        raise
    finally:
        if not args.setup_only:
            stop_bg(bg_procs)
            subprocess.run(["bash", str(SCRIPTS_DIR / "clean_sim.sh")], cwd=str(REPO_ROOT), check=False)


if __name__ == "__main__":
    raise SystemExit(main())
