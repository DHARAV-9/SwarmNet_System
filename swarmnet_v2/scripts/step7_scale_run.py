#!/usr/bin/env python3
"""Run an N-drone 60 s hover while profiling telemetry metrics and Docker RAM/CPU."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
COMPOSE_FILE = REPO_ROOT / "docker-compose.yml"
EVIDENCE_DIR = REPO_ROOT / "logs" / "evidence"
PROFILE_SCRIPT = REPO_ROOT / "scripts" / "profile_resources.py"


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
    log_path = f"/tmp/step7_{name}.log"
    pid_file = f"/tmp/step7_{name}.pid"
    py_wrapper = (
        "import os, pathlib, signal, subprocess, sys; "
        "pidfile = pathlib.Path(sys.argv[1]); "
        "proc = subprocess.Popen(['bash', '-lc', sys.argv[2]], start_new_session=True); "
        "pidfile.write_text(str(proc.pid)); "
        "signal.signal(signal.SIGTERM, lambda s, f: os.killpg(proc.pid, signal.SIGTERM)); "
        "sys.exit(proc.wait())"
    )
    cmd = (
        f"rm -f {pid_file} {log_path} && "
        f"python3 -u -c {shlex.quote(py_wrapper)} {pid_file} {shlex.quote(inner_cmd)} > {log_path} 2>&1"
    )
    return subprocess.Popen(_docker_cmd(service, cmd))


def run_fg(service: str, inner_cmd: str, timeout: float = 240.0) -> None:
    print(f"\n>>> [{service}] {inner_cmd}", flush=True)
    proc = subprocess.run(_docker_cmd(service, inner_cmd), timeout=timeout)
    if proc.returncode != 0:
        raise RuntimeError(f"Command in {service} failed with exit code {proc.returncode}: {inner_cmd}")


def dump_logs(services_and_names: list[tuple[str, str]]) -> None:
    for service, name in services_and_names:
        out = subprocess.run(
            _docker_cmd(service, f"tail -n 30 /tmp/step7_{name}.log 2>/dev/null || true"),
            capture_output=True,
            text=True,
        )
        if out.stdout.strip():
            print(f"--- tail {service}:/tmp/step7_{name}.log ---\n{out.stdout.strip()}", flush=True)


def stop_bg(procs: list[tuple[str, str, subprocess.Popen]]) -> None:
    for service, name, _ in reversed(procs):
        subprocess.run(
            _docker_cmd(
                service,
                f"if [ -f /tmp/step7_{name}.pid ]; then "
                f"pid=$(cat /tmp/step7_{name}.pid); "
                f"kill -TERM -$pid 2>/dev/null || kill -TERM $pid 2>/dev/null || true; "
                f"sleep 0.5; "
                f"kill -KILL -$pid 2>/dev/null || kill -KILL $pid 2>/dev/null || true; fi",
            ),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    for _, _, proc in procs:
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def _require_finite(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise AssertionError(f"Expected finite number for {label}, got {value!r}")
    return float(value)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n", type=int, required=True)
    parser.add_argument("--grid-width", type=int, default=5)
    parser.add_argument("--spacing", type=float, default=2.0)
    parser.add_argument("--altitude", type=float, default=2.5)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--budget-gb", type=float, default=7.65)
    parser.add_argument("--startup-timeout", type=float, default=240.0)
    parser.add_argument("--takeoff-timeout", type=float, default=180.0)
    args = parser.parse_args()

    n = args.n
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)
    metrics_csv_container = f"/evidence/step7_n{n}_metrics.csv"
    metrics_summary_container = f"/evidence/step7_n{n}_summary.json"
    metrics_csv_host = EVIDENCE_DIR / f"step7_n{n}_metrics.csv"
    metrics_summary_host = EVIDENCE_DIR / f"step7_n{n}_summary.json"
    res_csv_host = EVIDENCE_DIR / f"step7_n{n}_resources.csv"
    res_summary_host = EVIDENCE_DIR / f"step7_n{n}_resources_summary.json"

    for path in (metrics_csv_host, metrics_summary_host, res_csv_host, res_summary_host):
        path.unlink(missing_ok=True)

    ros_env = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
    bg_procs: list[tuple[str, str, subprocess.Popen]] = []

    try:
        bg_procs.append((
            "px4_sitl",
            f"n{n}_drone_spawn",
            start_bg(
                "px4_sitl",
                f"n{n}_drone_spawn",
                f"python3 /px4_config/scripts/drone_spawn.py "
                f"--n {n} --grid-width {args.grid_width} --spacing {args.spacing} --altitude {args.altitude}",
            ),
        ))
        time.sleep(2.0)
        bg_procs.append((
            "px4_sitl",
            f"n{n}_truth_streamer",
            start_bg(
                "px4_sitl",
                f"n{n}_truth_streamer",
                "python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
            ),
        ))
        bg_procs.append((
            "ros2_nodes",
            f"n{n}_mavros_fleet",
            start_bg(
                "ros2_nodes",
                f"n{n}_mavros_fleet",
                f"{ros_env} && ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/step7_n{n}_params.yaml --port 17000 --settle 2.0 --timeout {args.startup_timeout}",
            timeout=args.startup_timeout + 30.0,
        )

        bg_procs.append((
            "ros2_nodes",
            f"n{n}_swarm_grid",
            start_bg(
                "ros2_nodes",
                f"n{n}_swarm_grid",
                f"{ros_env} && ros2 launch swarmnet_master swarm_grid.launch.py "
                f"n_drones:={n} grid_width:={args.grid_width} spacing_m:={args.spacing} "
                f"altitude_m:={args.altitude} follower_params_file:=/tmp/step7_n{n}_params.yaml",
            ),
        ))

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.55 --hold-stable-s 2.0 --timeout {args.takeoff_timeout}",
            timeout=args.takeoff_timeout + 30.0,
        )

        print(f"\n>>> Starting {args.duration:.0f}s simultaneous metric_collector + profile_resources for N={n}", flush=True)
        profiler = subprocess.Popen(
            [
                sys.executable,
                str(PROFILE_SCRIPT),
                "--duration",
                str(int(args.duration)),
                "--interval",
                "1.0",
                "--budget-gb",
                str(args.budget_gb),
                "--output",
                str(res_csv_host),
                "--summary-output",
                str(res_summary_host),
            ]
        )
        try:
            run_fg(
                "ros2_nodes",
                f"{ros_env} && /ros2_ws/install/swarmnet_metrics/lib/swarmnet_metrics/metric_collector --ros-args "
                f"-p n_drones:={n} -p duration_s:={args.duration} -p rate_hz:=10.0 "
                f"-p csv_path:={metrics_csv_container} "
                f"-p summary_path:={metrics_summary_container}",
                timeout=args.duration + 90.0,
            )
            prof_rc = profiler.wait(timeout=45.0)
        except Exception:
            profiler.terminate()
            profiler.wait(timeout=10.0)
            raise
        if prof_rc != 0:
            raise RuntimeError(f"profile_resources.py exited with code {prof_rc}")

        run_fg(
            "ros2_nodes",
            f"{ros_env} && python3 /swarmnet/scripts/fleet_hover_control.py land --n-drones {n} --timeout 120",
            timeout=140.0,
        )

        flight = json.loads(metrics_summary_host.read_text(encoding="utf-8"))
        resources = json.loads(res_summary_host.read_text(encoding="utf-8"))

        if flight["n_drones"] != n:
            raise AssertionError(f"Expected n_drones={n}, got {flight['n_drones']}")
        if flight["duration_wall_s"] < args.duration - 5.0:
            raise AssertionError(f"Hover window shorter than expected: {flight['duration_wall_s']}")
        _require_finite(flight["real_time_factor"], "real_time_factor")
        _require_finite(flight["min_separation_m"], "min_separation_m")
        _require_finite(flight["truth_error"]["rms_m"], "truth_error.rms_m")

        combined = {"n": n, "flight": flight, "resources": resources}
        print(f"\n=== STEP 7 SUMMARY (N={n}) ===", flush=True)
        print(json.dumps(combined, indent=2), flush=True)
        print(f"STEP7_N{n}_PASS", flush=True)
        return 0
    except Exception:
        dump_logs([(svc, name) for svc, name, _ in bg_procs])
        raise
    finally:
        stop_bg(bg_procs)


if __name__ == "__main__":
    sys.exit(main())
