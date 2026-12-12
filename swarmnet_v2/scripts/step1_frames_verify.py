#!/usr/bin/env python3
"""Live Step 1 verification: PX4 HomePosition <-> Gazebo World ENU <-> Vehicle Local ENU & world bounds."""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = V2_ROOT.parent
EVIDENCE_DIR = V2_ROOT / "logs" / "evidence"
sys.path.insert(0, str(SCRIPTS_DIR))

from step7_scale_run import _docker_cmd, run_fg, start_bg, stop_bg  # noqa: E402
from v2_web_ui import load_env_lock  # noqa: E402


def _inspect_gazebo_world_bounds() -> dict:
    """Inspect default.sdf in px4_sitl and confirm visual/terrain extends beyond 150 m."""
    out = subprocess.check_output(
        _docker_cmd(
            "px4_sitl",
            "cat /opt/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf",
        ),
        text=True,
    )
    visual_match = re.search(
        r'<visual\b[^>]*>.*?<size>\s*([0-9.]+)\s+([0-9.]+)\s*</size>',
        out,
        re.S,
    )
    plane_w = float(visual_match.group(1)) if visual_match else 0.0
    plane_h = float(visual_match.group(2)) if visual_match else 0.0
    has_infinite_plane = "<plane>" in out and "<normal>0 0 1</normal>" in out
    sph_match = re.search(
        r"<spherical_coordinates>.*?<latitude_deg>([^<]+)</latitude_deg>.*?<longitude_deg>([^<]+)</longitude_deg>.*?<elevation>([^<]+)</elevation>.*?</spherical_coordinates>",
        out,
        re.S,
    )
    return {
        "has_collision_plane": has_infinite_plane,
        "visual_ground_size_m": [plane_w, plane_h],
        "half_extent_m": min(plane_w, plane_h) / 2.0,
        "exceeds_150m_geofence": min(plane_w, plane_h) / 2.0 >= 150.0,
        "sdf_spherical_coords": [float(sph_match.group(i)) for i in (1, 2, 3)] if sph_match else None,
    }


def _ensure_ros2_built() -> None:
    check_cmd = (
        "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && "
        "python3 -c 'import swarmnet_master.geo' && "
        "ros2 pkg prefix swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics >/dev/null"
    )
    probe = subprocess.run(
        _docker_cmd("ros2_nodes", check_cmd),
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
    )
    if probe.returncode == 0:
        return
    run_fg(
        "ros2_nodes",
        "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
        "source /opt/ros/humble/setup.bash && "
        "colcon build --base-paths /ros2_ws/src/swarmnet "
        "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
        timeout=180.0,
    )


def main() -> int:
    os.environ.update(load_env_lock())
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    probe_json_host = EVIDENCE_DIR / "step1_frames_verify.json"
    probe_json_host.unlink(missing_ok=True)

    subprocess.run(
        ["bash", str(SCRIPTS_DIR / "clean_sim.sh")],
        cwd=str(REPO_ROOT),
        check=True,
    )

    world_bounds = _inspect_gazebo_world_bounds()
    print("GAZEBO_WORLD_BOUNDS", json.dumps(world_bounds), flush=True)
    if not world_bounds["exceeds_150m_geofence"]:
        raise RuntimeError(f"Gazebo world ground plane does not extend past 150 m: {world_bounds}")

    _ensure_ros2_built()

    n = 2
    spacing = 4.0
    altitude = 2.5
    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "step1_spawn",
            start_bg(
                "px4_sitl",
                "step1_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py --n {n} --grid-width 2 --spacing {spacing} --altitude {altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "step1_truth",
            start_bg(
                "px4_sitl",
                "step1_truth",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "step1_mavros",
            start_bg(
                "ros2_nodes",
                "step1_mavros",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step1_params.yaml --port 17000 --settle 2.0 --timeout 180",
            timeout=200.0,
        )
        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/step1_probe_frames.py "
            f"--n-drones {n} --params-yaml /tmp/step1_params.yaml --truth-port 17000 "
            f"--timeout 60 --output /evidence/step1_frames_verify.json",
            timeout=90.0,
        )

        report = json.loads(probe_json_host.read_text(encoding="utf-8"))
        report["gazebo_world_bounds"] = world_bounds
        probe_json_host.write_text(json.dumps(report, indent=2), encoding="utf-8")

        assert report["known_point_roundtrip_error_m"] < 0.5
        for did, v in report["vehicles"].items():
            assert v["horiz_navsat_vs_gt_m"] < 0.5, f"Drone {did} NavSat vs GT exceeded 0.5m: {v}"
            assert v["local_roundtrip_vs_gt_m"] < 0.5, f"Drone {did} local vs GT exceeded 0.5m: {v}"
        print("STEP 1 LIVE FRAME VERIFICATION PASSED.", flush=True)
        return 0
    finally:
        stop_bg(bg_procs)
        subprocess.run(
            ["bash", str(SCRIPTS_DIR / "clean_sim.sh")],
            cwd=str(REPO_ROOT),
            check=False,
        )


if __name__ == "__main__":
    raise SystemExit(main())
