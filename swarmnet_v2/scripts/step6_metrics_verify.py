#!/usr/bin/env python3
"""Verify Step 6: 60 s N=2 calm hover metrics vs lateral wrench perturbation."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
COMPOSE_FILE = REPO_ROOT / "docker-compose.yml"
EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"

HOVER_CSV = EVIDENCE_DIR / "step6_n2_hover.csv"
HOVER_SUMMARY = EVIDENCE_DIR / "step6_n2_hover_summary.json"
PERTURB_CSV = EVIDENCE_DIR / "step6_n2_perturbed.csv"
PERTURB_SUMMARY = EVIDENCE_DIR / "step6_n2_perturbed_summary.json"


def _docker_cmd(service: str, inner_cmd: str) -> list[str]:
    return [
        "docker",
        "compose",
        "-f",
        str(COMPOSE_FILE),
        "exec",
        "-T",
        service,
        "bash",
        "-lc",
        inner_cmd,
    ]


def start_bg(service: str, name: str, inner_cmd: str) -> subprocess.Popen:
    log_path = f"/tmp/step6_{name}.log"
    pid_file = f"/tmp/step6_{name}.pid"
    wrapped = (
        f"rm -f {pid_file} {log_path} && "
        f"( {inner_cmd} ) > {log_path} 2>&1 & "
        f"pid=$!; echo $pid > {pid_file}; wait $pid"
    )
    return subprocess.Popen(_docker_cmd(service, wrapped))


def run_fg(service: str, inner_cmd: str, timeout: float = 180.0) -> None:
    print(f"\n>>> [{service}] {inner_cmd}", flush=True)
    proc = subprocess.run(_docker_cmd(service, inner_cmd), timeout=timeout)
    if proc.returncode != 0:
        raise RuntimeError(f"Command in {service} failed with exit code {proc.returncode}: {inner_cmd}")


def dump_logs(services_and_names: list[tuple[str, str]]) -> None:
    for service, name in services_and_names:
        out = subprocess.run(
            _docker_cmd(service, f"tail -n 40 /tmp/step6_{name}.log 2>/dev/null || true"),
            capture_output=True,
            text=True,
        )
        if out.stdout.strip():
            print(f"--- tail {service}:/tmp/step6_{name}.log ---\n{out.stdout.strip()}", flush=True)


def stop_bg(procs: list[tuple[str, str, subprocess.Popen]]) -> None:
    for service, name, _ in reversed(procs):
        subprocess.run(
            _docker_cmd(
                service,
                f"if [ -f /tmp/step6_{name}.pid ]; then "
                f"pid=$(cat /tmp/step6_{name}.pid); kill -TERM $pid 2>/dev/null || true; "
                f"sleep 0.5; kill -KILL $pid 2>/dev/null || true; fi",
            ),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    for _, _, proc in procs:
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def _assert_finite(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise AssertionError(f"Expected finite number for {label}, got {value!r}")
    return float(value)


def verify_summaries(calm: dict, perturbed: dict) -> None:
    if calm["n_drones"] != 2:
        raise AssertionError(f"Expected calm n_drones=2, got {calm['n_drones']}")
    if calm["duration_wall_s"] < 55.0:
        raise AssertionError(f"Calm hover duration_wall_s too short: {calm['duration_wall_s']}")
    _assert_finite(calm["duration_sim_s"], "calm.duration_sim_s")
    rtf = _assert_finite(calm["real_time_factor"], "calm.real_time_factor")
    if rtf <= 0.0:
        raise AssertionError(f"Calm RTF must be > 0, got {rtf}")
    if calm["stale_samples"] != 0:
        raise AssertionError(f"Expected 0 stale_samples in calm N=2 hover, got {calm['stale_samples']}")

    calm_rms = _assert_finite(calm["truth_error"]["rms_m"], "calm.truth_error.rms_m")
    calm_p95 = _assert_finite(calm["truth_error"]["p95_m"], "calm.truth_error.p95_m")
    calm_max = _assert_finite(calm["truth_error"]["max_m"], "calm.truth_error.max_m")
    calm_sep = _assert_finite(calm["min_separation_m"], "calm.min_separation_m")
    if calm_rms > 0.45:
        raise AssertionError(f"Calm truth_error RMS unexpectedly large: {calm_rms:.3f} m")
    if calm_sep < 1.2:
        raise AssertionError(f"Calm min_separation_m unexpectedly small: {calm_sep:.3f} m")

    pert_rms = _assert_finite(perturbed["truth_error"]["rms_m"], "perturbed.truth_error.rms_m")
    pert_p95 = _assert_finite(perturbed["truth_error"]["p95_m"], "perturbed.truth_error.p95_m")
    pert_max = _assert_finite(perturbed["truth_error"]["max_m"], "perturbed.truth_error.max_m")
    pert_sep = _assert_finite(perturbed["min_separation_m"], "perturbed.min_separation_m")
    if perturbed["stale_samples"] != 0:
        raise AssertionError(f"Expected 0 stale_samples in perturbed hover, got {perturbed['stale_samples']}")

    if not (pert_max > calm_max + 0.25):
        raise AssertionError(f"Perturbation did not raise max_m enough: calm={calm_max:.3f}, pert={pert_max:.3f}")
    if not (pert_rms > calm_rms * 1.5):
        raise AssertionError(f"Perturbation did not raise rms_m enough: calm={calm_rms:.3f}, pert={pert_rms:.3f}")
    if not (pert_p95 > calm_p95 * 1.5):
        raise AssertionError(f"Perturbation did not raise p95_m enough: calm={calm_p95:.3f}, pert={pert_p95:.3f}")
    if not (pert_sep < calm_sep - 0.2):
        raise AssertionError(f"Perturbation did not reduce min_separation_m: calm={calm_sep:.3f}, pert={pert_sep:.3f}")

    d1_pert_max = _assert_finite(perturbed["per_drone"]["1"]["truth_error"]["max_m"], "pert.d1.max_m")
    d2_pert_max = _assert_finite(perturbed["per_drone"]["2"]["truth_error"]["max_m"], "pert.d2.max_m")
    if d1_pert_max <= d2_pert_max + 0.2:
        raise AssertionError(
            f"Expected perturbed drone 1 max error ({d1_pert_max:.3f}m) > drone 2 ({d2_pert_max:.3f}m)"
        )


def main() -> int:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    for artifact in (HOVER_CSV, HOVER_SUMMARY, PERTURB_CSV, PERTURB_SUMMARY):
        artifact.unlink(missing_ok=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            "drone_spawn",
            start_bg(
                "px4_sitl",
                "drone_spawn",
                "python3 /px4_config/scripts/drone_spawn.py --n 2 --grid-width 10 --spacing 2.0 --altitude 2.5",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            "truth_streamer",
            start_bg(
                "px4_sitl",
                "truth_streamer",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            "mavros_fleet",
            start_bg(
                "ros2_nodes",
                "mavros_fleet",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:=2 px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            "--n-drones 2 --output /tmp/step6_follower_params.yaml --port 17000 --settle 2.0 --timeout 120",
            timeout=140.0,
        )

        bg_procs.append((
            "ros2_nodes",
            "swarm_grid",
            start_bg(
                "ros2_nodes",
                "swarm_grid",
                f"{ros_env} && ros2 launch swarmnet_master swarm_grid.launch.py "
                "n_drones:=2 grid_width:=10 spacing_m:=2.0 altitude_m:=2.5 "
                "follower_params_file:=/tmp/step6_follower_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            "--n-drones 2 --tolerance 0.45 --hold-stable-s 2.5 --timeout 120",
            timeout=140.0,
        )

        run_fg(
            "ros2_nodes",
            f"{ros_env} && /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector --ros-args "
            "-p n_drones:=2 -p duration_s:=60.0 -p rate_hz:=10.0 "
            "-p csv_path:=/evidence/step6_n2_hover.csv "
            "-p summary_path:=/evidence/step6_n2_hover_summary.json",
            timeout=120.0,
        )

        perturb_collector = subprocess.Popen(
            _docker_cmd(
                "ros2_nodes",
                f"{ros_env} && /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector --ros-args "
                "-p n_drones:=2 -p duration_s:=25.0 -p rate_hz:=10.0 "
                "-p csv_path:=/evidence/step6_n2_perturbed.csv "
                "-p summary_path:=/evidence/step6_n2_perturbed_summary.json",
            )
        )
        time.sleep(4.0)
        run_fg(
            "px4_sitl",
            "python3 /px4_config/scripts/gz_wrench_perturb.py --entity x500_0 --fx 8.0 --duration 3.0",
            timeout=30.0,
        )
        rc = perturb_collector.wait(timeout=60.0)
        if rc != 0:
            raise RuntimeError(f"Perturbed metric_collector failed with exit code {rc}")

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones 2 --timeout 90",
            timeout=100.0,
        )

        calm = json.loads(HOVER_SUMMARY.read_text(encoding="utf-8"))
        perturbed = json.loads(PERTURB_SUMMARY.read_text(encoding="utf-8"))
        verify_summaries(calm, perturbed)

        print("\n=== STEP 6 COMPARISON (CALM 60s vs PERTURBED 25s) ===", flush=True)
        print(json.dumps({"calm_60s": calm, "perturbed_25s": perturbed}, indent=2), flush=True)
        print("STEP6_METRICS_VERIFY_PASS", flush=True)
        return 0
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)


if __name__ == "__main__":
    sys.exit(main())
