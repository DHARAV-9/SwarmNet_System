#!/usr/bin/env python3
"""Host web dashboard and interactive controller for SwarmNet v2.0."""

from __future__ import annotations

import argparse
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
from typing import Any, Protocol


SCRIPT_DIR = Path(__file__).resolve().parent
V2_ROOT = SCRIPT_DIR.parent
REPO_ROOT = V2_ROOT.parent
COMPOSE_FILE = V2_ROOT / "docker-compose.yml"
ENV_LOCK_FILE = V2_ROOT / ".env.lock"
CLEAN_SIM_SCRIPT = SCRIPT_DIR / "clean_sim.sh"
ROS_ENV = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"


def load_env_lock(lock_path: Path = ENV_LOCK_FILE, base_env: dict[str, str] | None = None) -> dict[str, str]:
    """Read pinned local image IDs from .env.lock if present without overwriting explicit env vars."""
    env = dict(os.environ if base_env is None else base_env)
    if not lock_path.is_file():
        return env
    for line in lock_path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in stripped:
            continue
        key, val = stripped.split("=", 1)
        env.setdefault(key.strip(), val.strip())
    return env

ALLOWED_PRESETS = ("grid", "v", "circle", "line")
ALLOWED_BEHAVIORS = ("degraded_safe_loiter", "hold_last_command")
ALLOWED_LINKS = ("coordination", "offboard", "both")


def validate_config(raw: dict[str, Any], base: dict[str, Any] | None = None) -> dict[str, Any]:
    """Validate simulation configuration parameters against safe operational ranges."""
    cfg = dict(base or {})
    if "n_drones" in raw:
        n_drones = int(raw["n_drones"])
        if not 1 <= n_drones <= 10:
            raise ValueError("n_drones must be between 1 and 10")
        cfg["n_drones"] = n_drones
    if "grid_width" in raw:
        grid_width = int(raw["grid_width"])
        if not 1 <= grid_width <= 20:
            raise ValueError("grid_width must be between 1 and 20")
        cfg["grid_width"] = grid_width
    if "spacing_m" in raw:
        spacing_m = float(raw["spacing_m"])
        if not (math.isfinite(spacing_m) and 0.8 <= spacing_m <= 10.0):
            raise ValueError("spacing_m must be between 0.8 and 10.0")
        cfg["spacing_m"] = spacing_m
    if "altitude_m" in raw:
        altitude_m = float(raw["altitude_m"])
        if not (math.isfinite(altitude_m) and 1.0 <= altitude_m <= 20.0):
            raise ValueError("altitude_m must be between 1.0 and 20.0")
        cfg["altitude_m"] = altitude_m
    if "formation_preset" in raw:
        preset = str(raw["formation_preset"]).strip().lower()
        if preset not in ALLOWED_PRESETS:
            raise ValueError(f"formation_preset must be one of {ALLOWED_PRESETS}")
        cfg["formation_preset"] = preset
    if "behavior_mode" in raw:
        mode = str(raw["behavior_mode"]).strip()
        if mode not in ALLOWED_BEHAVIORS:
            raise ValueError(f"behavior_mode must be one of {ALLOWED_BEHAVIORS}")
        cfg["behavior_mode"] = mode
    if "min_separation_m" in raw:
        min_sep = float(raw["min_separation_m"])
        if not (math.isfinite(min_sep) and 0.4 <= min_sep <= 5.0):
            raise ValueError("min_separation_m must be between 0.4 and 5.0")
        cfg["min_separation_m"] = min_sep
    if "max_speed_mps" in raw:
        max_spd = float(raw["max_speed_mps"])
        if not (math.isfinite(max_spd) and 0.5 <= max_spd <= 10.0):
            raise ValueError("max_speed_mps must be between 0.5 and 10.0")
        cfg["max_speed_mps"] = max_spd
    if "use_hungarian" in raw:
        cfg["use_hungarian"] = _parse_bool(raw["use_hungarian"], "use_hungarian")
    if "rebalance_on_loss" in raw:
        cfg["rebalance_on_loss"] = _parse_bool(raw["rebalance_on_loss"], "rebalance_on_loss")
    if "stale_timeout_s" in raw:
        stale = float(raw["stale_timeout_s"])
        if not (math.isfinite(stale) and 0.5 <= stale <= 15.0):
            raise ValueError("stale_timeout_s must be between 0.5 and 15.0")
        cfg["stale_timeout_s"] = stale
    return cfg


def validate_live_params(raw: dict[str, Any]) -> dict[str, Any]:
    """Validate parameters that can be hot-updated via /master/set_parameters."""
    live_keys = (
        "formation_preset",
        "grid_width",
        "spacing_m",
        "altitude_m",
        "use_hungarian",
        "rebalance_on_loss",
        "min_separation_m",
        "max_speed_mps",
    )
    filtered = {k: raw[k] for k in live_keys if k in raw}
    if not filtered:
        raise ValueError("No valid master parameters provided")
    return validate_config(filtered)


def validate_inject_fault(raw: dict[str, Any], n_drones: int) -> dict[str, Any]:
    """Validate fault-injection payload parameters."""
    link = str(raw.get("link", "coordination")).strip().lower()
    if link not in ALLOWED_LINKS:
        raise ValueError(f"link must be one of {ALLOWED_LINKS}")
    n_faulted = int(raw.get("n_faulted", min(2, n_drones)))
    if not 1 <= n_faulted <= max(1, n_drones):
        raise ValueError(f"n_faulted must be between 1 and {max(1, n_drones)}")
    drop_rate = float(raw.get("drop_rate", 1.0))
    if not (math.isfinite(drop_rate) and 0.0 <= drop_rate <= 1.0):
        raise ValueError("drop_rate must be between 0.0 and 1.0")
    outage_s = float(raw.get("outage_s", 8.0))
    if not (math.isfinite(outage_s) and 1.0 <= outage_s <= 60.0):
        raise ValueError("outage_s must be between 1.0 and 60.0")
    seed = int(raw.get("seed", 101))
    return {
        "link": link,
        "n_faulted": n_faulted,
        "drop_rate": drop_rate,
        "outage_s": outage_s,
        "seed": seed,
    }


def validate_kill_drone(raw: dict[str, Any], n_drones: int) -> int:
    """Validate drone_id targeted for simulated PX4 instance loss."""
    if "drone_id" not in raw:
        raise ValueError("drone_id is required")
    drone_id = int(raw["drone_id"])
    if not 1 <= drone_id <= n_drones:
        raise ValueError(f"drone_id must be between 1 and {n_drones}")
    return drone_id


def _parse_bool(value: Any, field: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        low = value.strip().lower()
        if low in ("true", "1", "yes"):
            return True
        if low in ("false", "0", "no"):
            return False
    raise ValueError(f"{field} must be a boolean")


def compute_summary(
    telemetry: dict[str, Any] | None,
    config: dict[str, Any],
    killed_drones: list[int],
) -> dict[str, Any]:
    """Compute concise fleet KPIs from the latest telemetry snapshot."""
    n_drones = int(config.get("n_drones", 5))
    drones = (telemetry or {}).get("drones") or {}
    errors: list[float] = []
    alive_count = 0
    offboard_count = 0
    armed_count = 0
    degraded_count = 0

    for did in range(1, n_drones + 1):
        entry = drones.get(str(did), {})
        state = entry.get("state") or {}
        mavros = entry.get("mavros") or {}
        if state.get("alive"):
            alive_count += 1
        if mavros.get("mode") == "OFFBOARD":
            offboard_count += 1
        if mavros.get("armed"):
            armed_count += 1
        bstate = str(entry.get("behavior_state", "NORMAL"))
        if bstate not in ("NORMAL", "", "None"):
            degraded_count += 1
        err = entry.get("error_m")
        if err is not None and state.get("alive"):
            errors.append(float(err))

    rms_error = round(math.sqrt(sum(e * e for e in errors) / len(errors)), 4) if errors else None
    max_error = round(max(errors), 4) if errors else None

    safety = (telemetry or {}).get("safety") or {}
    tick = safety.get("tick") or {}
    cumulative = safety.get("cumulative") or {}
    return {
        "n_drones": n_drones,
        "alive_count": alive_count,
        "offboard_count": offboard_count,
        "armed_count": armed_count,
        "degraded_count": degraded_count,
        "rms_error_m": rms_error,
        "max_error_m": max_error,
        "min_separation_m": tick.get("min_separation_m"),
        "closest_pair": tick.get("closest_pair"),
        "max_speed_mps": tick.get("max_speed_mps"),
        "safety_violations": int(cumulative.get("total_violations", 0)),
        "killed_drones": sorted(killed_drones),
    }


class ControllerProtocol(Protocol):
    """Interface exposed by SwarmController to HTTP handlers (also enables unit tests)."""

    def get_state(self) -> dict[str, Any]: ...
    def handle_action(self, payload: dict[str, Any]) -> dict[str, Any]: ...


class SwarmController:
    """Lifecycle and ROS2 telemetry bridge controller for SwarmNet v2.0."""

    def __init__(self, initial_config: dict[str, Any] | None = None) -> None:
        self.config: dict[str, Any] = {
            "n_drones": 5,
            "grid_width": 3,
            "spacing_m": 2.0,
            "altitude_m": 2.5,
            "formation_preset": "grid",
            "behavior_mode": "degraded_safe_loiter",
            "min_separation_m": 1.2,
            "max_speed_mps": 3.0,
            "use_hungarian": True,
            "rebalance_on_loss": True,
            "stale_timeout_s": 2.5,
        }
        if initial_config:
            self.config = validate_config(initial_config, self.config)

        self._state_lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._bridge_lock = threading.Lock()

        self.phase: str = "stopped"
        self.status_message: str = "Simulation idle"
        self.last_error: str | None = None
        self.telemetry: dict[str, Any] | None = None
        self.last_telemetry_mono: float | None = None
        self.killed_drones: set[int] = set()
        self.events: deque[dict[str, Any]] = deque(maxlen=120)

        self._bg_procs: list[tuple[str, str, subprocess.Popen[str]]] = []
        self._bridge_proc: subprocess.Popen[str] | None = None
        self._ack_waiters: dict[str, queue.Queue[dict[str, Any]]] = {}
        self._cmd_seq = 0
        self._stop_epoch = 0

        self.add_event("INFO", "Web controller initialized")

    def add_event(self, level: str, msg: str) -> None:
        entry = {
            "ts": time.strftime("%H:%M:%S"),
            "wall_s": round(time.time(), 2),
            "level": level,
            "msg": msg,
        }
        with self._state_lock:
            self.events.appendleft(entry)
        print(f"[{entry['ts']}] [{level}] {msg}", flush=True)

    def _set_phase(self, phase: str, msg: str, error: str | None = None) -> None:
        with self._state_lock:
            self.phase = phase
            self.status_message = msg
            self.last_error = error
        self.add_event("ERROR" if error else "INFO", f"{phase}: {msg}")

    def get_state(self) -> dict[str, Any]:
        with self._state_lock:
            now_m = time.monotonic()
            age = round(now_m - self.last_telemetry_mono, 2) if self.last_telemetry_mono is not None else None
            bridge_up = (
                self._bridge_proc is not None
                and self._bridge_proc.poll() is None
                and age is not None
                and age < 2.0
            )
            tel = self.telemetry
            cfg = dict(self.config)
            killed = list(self.killed_drones)
            return {
                "phase": self.phase,
                "status_message": self.status_message,
                "last_error": self.last_error,
                "config": cfg,
                "bridge_connected": bridge_up,
                "telemetry_age_s": age,
                "summary": compute_summary(tel, cfg, killed),
                "telemetry": tel,
                "events": list(self.events),
            }

    def handle_action(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = str(payload.get("action", "")).strip()
        if action == "set_params":
            params = validate_live_params(payload.get("params", payload))
            resp = self._send_bridge_cmd({"action": "set_params", "params": params})
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error") or "Failed to update /master/set_parameters")
            with self._state_lock:
                self.config.update(params)
            self.add_event("INFO", f"Updated params: {params}")
            return {"ok": True, "params": params}

        if action == "inject_fault":
            with self._state_lock:
                n_drones = int(self.config["n_drones"])
            spec = validate_inject_fault(payload, n_drones)
            resp = self._send_bridge_cmd({"action": "inject_fault", **spec})
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error") or "Failed to inject fault")
            faulted = (resp.get("detail") or {}).get("faulted_drones", [])
            self.add_event(
                "WARN",
                f"Injected fault: link={spec['link']} drop={spec['drop_rate']} "
                f"outage={spec['outage_s']}s drones={faulted}",
            )
            return {"ok": True, "faulted_drones": faulted}

        if action == "clear_fault":
            resp = self._send_bridge_cmd({"action": "clear_fault"})
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error") or "Failed to clear fault")
            self.add_event("INFO", "Cleared fault injector")
            return {"ok": True}

        if action == "kill_drone":
            with self._state_lock:
                n_drones = int(self.config["n_drones"])
            drone_id = validate_kill_drone(payload, n_drones)
            instance = drone_id - 1
            cmd = (
                f"pkill -KILL -f '[b]in/px4.* -i {instance} -w' && "
                f"! pgrep -f '[b]in/px4.* -i {instance} -w'"
            )
            proc = subprocess.run(
                self._docker_cmd("px4_sitl", cmd),
                env=load_env_lock(),
                capture_output=True,
                text=True,
                timeout=8.0,
            )
            if proc.returncode != 0:
                raise RuntimeError(f"Failed to kill PX4 instance {instance} (drone {drone_id}): {proc.stderr.strip()}")
            with self._state_lock:
                self.killed_drones.add(drone_id)
            self.add_event("WARN", f"Killed PX4 instance {instance} (Drone {drone_id}); awaiting rebalance")
            return {"ok": True, "drone_id": drone_id}

        if action == "takeoff":
            return self._spawn_lifecycle("taking_off", self._do_takeoff)

        if action == "land":
            return self._spawn_lifecycle("landing", self._do_land)

        if action == "restart":
            with self._state_lock:
                new_cfg = validate_config(payload.get("config", {}), self.config)
            auto_takeoff = bool(payload.get("auto_takeoff", True))
            return self._spawn_lifecycle("starting", lambda: self.start_sim(new_cfg, auto_takeoff=auto_takeoff))

        if action == "stop":
            return self._spawn_lifecycle("stopping", lambda: self.stop_sim(run_clean=True))

        raise ValueError(f"Unsupported action: {action!r}")

    def _spawn_lifecycle(self, label: str, fn: Any) -> dict[str, Any]:
        if not self._lifecycle_lock.acquire(blocking=False):
            raise RuntimeError("Another lifecycle operation is already in progress")

        def _runner() -> None:
            try:
                fn()
            except Exception as exc:
                self._set_phase("error", str(exc), error=str(exc))
            finally:
                self._lifecycle_lock.release()

        t = threading.Thread(target=_runner, name=f"swarm-lifecycle-{label}", daemon=True)
        t.start()
        return {"ok": True, "started": label}

    def start_sim_sync(self, config_overrides: dict[str, Any] | None = None, auto_takeoff: bool = True) -> None:
        """Blocking launch wrapper used by --auto-start at server boot."""
        with self._lifecycle_lock:
            self.start_sim(config_overrides, auto_takeoff=auto_takeoff)

    def start_sim(self, config_overrides: dict[str, Any] | None = None, auto_takeoff: bool = True) -> None:
        """Run clean_sim, start PX4+Gazebo+MAVROS+ROS2+bridge, calibrate, and optionally take off."""
        self.stop_sim(run_clean=False)
        with self._state_lock:
            if config_overrides:
                self.config = validate_config(config_overrides, self.config)
            cfg = dict(self.config)
            self.killed_drones.clear()
            self.telemetry = None
            self.last_telemetry_mono = None
            epoch = self._stop_epoch

        self._set_phase("starting", f"Resetting Docker simulation (N={cfg['n_drones']})...")
        clean = subprocess.run(
            ["bash", str(CLEAN_SIM_SCRIPT)],
            cwd=str(REPO_ROOT),
            env=load_env_lock(),
            capture_output=True,
            text=True,
            timeout=180.0,
        )
        if clean.returncode != 0:
            raise RuntimeError(f"clean_sim.sh failed ({clean.returncode}): {clean.stderr or clean.stdout}")

        self._check_not_aborted(epoch)
        self._ensure_ros2_packages()
        self._check_not_aborted(epoch)
        n = int(cfg["n_drones"])
        gw = int(cfg["grid_width"])
        sp = float(cfg["spacing_m"])
        alt = float(cfg["altitude_m"])
        preset = str(cfg["formation_preset"])
        bmode = str(cfg["behavior_mode"])

        self._set_phase("starting", f"Spawning {n} PX4 SITL drones in Gazebo...")
        spawn_proc = self._start_bg(
            "px4_sitl",
            "drone_spawn",
            f"exec python3 /px4_config/scripts/drone_spawn.py "
            f"--n {n} --grid-width {gw} --spacing {sp} --altitude {alt} --keep-alive-on-loss",
        )
        time.sleep(2.0)
        self._check_not_aborted(epoch)
        if spawn_proc.poll() is not None:
            raise RuntimeError(f"drone_spawn exited early (rc={spawn_proc.returncode})")

        self._start_bg(
            "px4_sitl",
            "gz_truth",
            "exec python3 /px4_config/scripts/gz_truth_streamer.py --target-host ros2_nodes --port 17000 --rate-hz 20.0",
        )
        mavros_proc = self._start_bg(
            "ros2_nodes",
            "mavros_fleet",
            f"{ROS_ENV} && exec ros2 launch swarmnet_master mavros_fleet.launch.py n_drones:={n} px4_host:=px4_sitl",
        )
        time.sleep(1.5)
        self._check_not_aborted(epoch)
        if mavros_proc.poll() is not None:
            raise RuntimeError(f"mavros_fleet exited early (rc={mavros_proc.returncode})")

        self._set_phase("calibrating", f"Calibrating Gazebo-to-PX4 frame offsets for N={n}...")
        self._run_fg(
            "ros2_nodes",
            f"{ROS_ENV} && python3 /swarmnet/scripts/fleet_hover_control.py calibrate "
            f"--n-drones {n} --output /tmp/webui_params.yaml --port 17000 --settle 2.0 --timeout 240",
            timeout=260.0,
        )
        self._check_not_aborted(epoch)

        self._set_phase("starting", f"Launching master + {n} followers ({bmode})...")
        launch_cmd = (
            f"export PYTHONUNBUFFERED=1 && {ROS_ENV} && exec ros2 launch swarmnet_master swarm_grid.launch.py "
            f"n_drones:={n} grid_width:={gw} spacing_m:={sp} altitude_m:={alt} "
            f"formation_preset:={preset} use_hungarian:={'true' if cfg['use_hungarian'] else 'false'} "
            f"rebalance_on_loss:={'true' if cfg['rebalance_on_loss'] else 'false'} "
            f"stale_timeout_s:={cfg['stale_timeout_s']} min_separation_m:={cfg['min_separation_m']} "
            f"max_speed_mps:={cfg['max_speed_mps']} behavior_mode:={bmode} "
            f"follower_params_file:=/tmp/webui_params.yaml"
        )
        self._start_bg("ros2_nodes", "swarm_grid", launch_cmd)

        self._start_bridge(n)
        self._wait_for_telemetry(timeout_s=25.0)
        self._check_not_aborted(epoch)

        if auto_takeoff:
            self._do_takeoff()
        else:
            self._set_phase("ready", "Telemetry live; ready for takeoff")

    def _do_takeoff(self) -> None:
        with self._state_lock:
            n = int(self.config["n_drones"])
        self._set_phase("taking_off", f"Arming & taking off N={n} staggered to formation altitude...")
        self._run_fg(
            "ros2_nodes",
            f"{ROS_ENV} && python3 /swarmnet/scripts/fleet_hover_control.py takeoff "
            f"--n-drones {n} --tolerance 0.50 --hold-stable-s 2.0 --timeout 240 --stagger-altitude 1.5",
            timeout=260.0,
        )
        self._set_phase("airborne", f"N={n} fleet airborne in OFFBOARD control")

    def _do_land(self) -> None:
        with self._state_lock:
            n = int(self.config["n_drones"])
        self._set_phase("landing", "Commanding fleet AUTO.LAND...")
        self._run_fg(
            "ros2_nodes",
            f"{ROS_ENV} && python3 /swarmnet/scripts/fleet_hover_control.py land "
            f"--n-drones {n} --ignore-disconnected --timeout 120",
            timeout=140.0,
        )
        self._set_phase("ready", "Fleet landed; telemetry active")

    def stop_sim(self, run_clean: bool = True) -> None:
        with self._state_lock:
            self._stop_epoch += 1
        self._stop_bridge()
        self._stop_bg()
        if run_clean:
            subprocess.run(
                ["bash", str(CLEAN_SIM_SCRIPT)],
                cwd=str(REPO_ROOT),
                env=load_env_lock(),
                capture_output=True,
                text=True,
                timeout=120.0,
            )
            with self._state_lock:
                self.telemetry = None
                self.last_telemetry_mono = None
                self.killed_drones.clear()
            self._set_phase("stopped", "Simulation stopped cleanly")

    def _check_not_aborted(self, start_epoch: int) -> None:
        with self._state_lock:
            if self._stop_epoch != start_epoch:
                raise RuntimeError("Operation cancelled by stop/restart")

    @staticmethod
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

    def _ensure_ros2_packages(self) -> None:
        """Build SwarmNet ROS2 workspace packages cleanly inside ros2_nodes if missing."""
        check_cmd = (
            "source /opt/ros/humble/setup.bash && "
            "source /ros2_ws/install/setup.bash && "
            "ros2 pkg prefix swarmnet_msgs >/dev/null && "
            "ros2 pkg prefix swarmnet_master >/dev/null && "
            "ros2 pkg prefix swarmnet_follower >/dev/null && "
            "ros2 pkg prefix swarmnet_metrics >/dev/null"
        )
        probe = subprocess.run(
            self._docker_cmd("ros2_nodes", check_cmd),
            env=load_env_lock(),
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=20.0,
        )
        if probe.returncode == 0:
            return
        self._set_phase("starting", "Building SwarmNet ROS2 packages in ros2_nodes...")
        self._run_fg(
            "ros2_nodes",
            "rm -rf /ros2_ws/build/px4_msgs && cd /ros2_ws && "
            "source /opt/ros/humble/setup.bash && "
            "colcon build --base-paths /ros2_ws/src/swarmnet "
            "--packages-select swarmnet_msgs swarmnet_master swarmnet_follower swarmnet_metrics",
            timeout=180.0,
        )

    def _start_bg(self, service: str, name: str, inner_cmd: str) -> subprocess.Popen[str]:
        proc = subprocess.Popen(
            self._docker_cmd(service, inner_cmd),
            env=load_env_lock(),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

        def _drain_stderr() -> None:
            assert proc.stderr is not None
            for line in proc.stderr:
                txt = line.strip()
                if txt and ("error" in txt.lower() or "not found" in txt.lower() or "traceback" in txt.lower()):
                    self.add_event("WARN", f"{name} stderr: {txt}")

        threading.Thread(target=_drain_stderr, name=f"stderr-{name}", daemon=True).start()
        self._bg_procs.append((service, name, proc))
        return proc

    def _run_fg(self, service: str, inner_cmd: str, timeout: float) -> None:
        proc = subprocess.run(
            self._docker_cmd(service, inner_cmd),
            env=load_env_lock(),
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        if proc.returncode != 0:
            tail = (proc.stderr or proc.stdout or "").strip()[-400:]
            raise RuntimeError(f"Command failed in {service} (rc={proc.returncode}): {tail}")

    def _stop_bg(self) -> None:
        for _service, _name, proc in reversed(self._bg_procs):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
        self._bg_procs.clear()

    def _start_bridge(self, n_drones: int) -> None:
        self._stop_bridge()
        cmd = self._docker_cmd(
            "ros2_nodes",
            f"{ROS_ENV} && exec python3 -u /swarmnet/scripts/v2_telemetry_bridge.py --n-drones {n_drones}",
        )
        proc = subprocess.Popen(
            cmd,
            env=load_env_lock(),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._bridge_proc = proc

        def _read_stdout() -> None:
            assert proc.stdout is not None
            for line in proc.stdout:
                text = line.strip()
                if not text:
                    continue
                try:
                    msg = json.loads(text)
                except json.JSONDecodeError:
                    continue
                mtype = msg.get("type")
                if mtype == "telemetry":
                    with self._state_lock:
                        self.telemetry = msg
                        self.last_telemetry_mono = time.monotonic()
                        preset = msg.get("formation_preset")
                        if preset in ALLOWED_PRESETS:
                            self.config["formation_preset"] = preset
                elif mtype == "ack":
                    cid = str(msg.get("id", ""))
                    with self._bridge_lock:
                        waiter = self._ack_waiters.get(cid)
                    if waiter is not None:
                        waiter.put(msg)

        def _read_stderr() -> None:
            assert proc.stderr is not None
            for line in proc.stderr:
                txt = line.strip()
                if txt:
                    self.add_event("WARN", f"bridge stderr: {txt}")

        threading.Thread(target=_read_stdout, name="bridge-stdout", daemon=True).start()
        threading.Thread(target=_read_stderr, name="bridge-stderr", daemon=True).start()

    def _stop_bridge(self) -> None:
        proc = self._bridge_proc
        self._bridge_proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    def _wait_for_telemetry(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._state_lock:
                if self.telemetry is not None:
                    drones = self.telemetry.get("drones") or {}
                    alive = sum(1 for d in drones.values() if (d.get("state") or {}).get("alive"))
                    if alive >= 1:
                        return
            time.sleep(0.2)
        raise TimeoutError("Timed out waiting for live ROS2 telemetry bridge snapshot")

    def _send_bridge_cmd(self, cmd: dict[str, Any], timeout_s: float = 4.0) -> dict[str, Any]:
        proc = self._bridge_proc
        if proc is None or proc.poll() is not None or proc.stdin is None:
            raise RuntimeError("ROS2 telemetry bridge is not connected")
        with self._bridge_lock:
            self._cmd_seq += 1
            cid = f"cmd-{self._cmd_seq}"
            waiter: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1)
            self._ack_waiters[cid] = waiter
            payload = dict(cmd)
            payload["id"] = cid
            proc.stdin.write(json.dumps(payload) + "\n")
            proc.stdin.flush()
        try:
            return waiter.get(timeout=timeout_s)
        except queue.Empty as exc:
            raise TimeoutError(f"Timed out waiting for ROS2 bridge ack ({cmd.get('action')})") from exc
        finally:
            with self._bridge_lock:
                self._ack_waiters.pop(cid, None)


class SwarmHTTPHandler(BaseHTTPRequestHandler):
    """HTTP handler serving the web UI and JSON control/telemetry endpoints."""

    controller: ControllerProtocol

    def log_message(self, format: str, *args: Any) -> None:
        # Suppress noisy per-poll GET /api/state stdout logs.
        return

    def _send_json(self, code: int, data: dict[str, Any]) -> None:
        body = json.dumps(data).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if self.path == "/" or self.path.startswith("/?"):
            html = DASHBOARD_HTML.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if self.path == "/api/state":
            self._send_json(HTTPStatus.OK, self.controller.get_state())
            return
        self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})

    def do_POST(self) -> None:
        if self.path != "/api/action":
            self._send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})
            return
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
            result = self.controller.handle_action(payload)
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
            return
        except Exception as exc:
            self._send_json(HTTPStatus.CONFLICT, {"ok": False, "error": str(exc)})
            return
        self._send_json(HTTPStatus.OK, result)


def make_http_server(
    host: str,
    port: int,
    controller: ControllerProtocol,
) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer bound to the given controller."""

    class _BoundHandler(SwarmHTTPHandler):
        pass

    _BoundHandler.controller = controller
    return ThreadingHTTPServer((host, port), _BoundHandler)


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SwarmNet v2.0 — Live Telemetry &amp; Control</title>
<style>
  :root {
    --bg: #090e1a;
    --panel: #11192b;
    --panel-2: #172238;
    --border: #253453;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --cyan: #22d3ee;
    --emerald: #22c55e;
    --amber: #f59e0b;
    --red: #ef4444;
    --blue: #3b82f6;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    line-height: 1.4;
  }
  .mono { font-family: ui-monospace, "SF Mono", Menlo, monospace; }
  header {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 12px 20px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
  }
  .brand { display: flex; align-items: center; gap: 12px; }
  .brand h1 { margin: 0; font-size: 1.05rem; letter-spacing: 0.02em; }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 3px 10px;
    border-radius: 999px;
    font-size: 0.75rem;
    font-weight: 700;
    letter-spacing: 0.04em;
    border: 1px solid var(--border);
    background: var(--panel-2);
  }
  .badge.ok { color: var(--emerald); border-color: rgba(34,197,94,0.45); background: rgba(34,197,94,0.12); }
  .badge.warn { color: var(--amber); border-color: rgba(245,158,11,0.45); background: rgba(245,158,11,0.12); }
  .badge.err { color: var(--red); border-color: rgba(239,68,68,0.45); background: rgba(239,68,68,0.12); }
  .badge.info { color: var(--cyan); border-color: rgba(34,211,238,0.45); background: rgba(34,211,238,0.12); }
  .kpis {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
  }
  .kpi {
    background: var(--panel-2);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 5px 10px;
    font-size: 0.78rem;
  }
  .kpi span { color: var(--muted); margin-right: 4px; }
  main {
    max-width: 1520px;
    margin: 0 auto;
    padding: 14px 18px 28px;
    display: grid;
    gap: 14px;
  }
  .top-grid {
    display: grid;
    grid-template-columns: minmax(420px, 1.45fr) minmax(330px, 1fr);
    gap: 14px;
  }
  @media (max-width: 1020px) {
    .top-grid { grid-template-columns: 1fr; }
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 14px;
  }
  .card h2 {
    margin: 0 0 10px;
    font-size: 0.88rem;
    text-transform: uppercase;
    letter-spacing: 0.06em;
    color: var(--muted);
    display: flex;
    align-items: center;
    justify-content: space-between;
  }
  .arena-wrap { position: relative; }
  canvas#arena {
    width: 100%;
    height: 490px;
    display: block;
    background: #070b14;
    border: 1px solid var(--border);
    border-radius: 10px;
  }
  .fault-banner {
    display: none;
    margin-top: 8px;
    padding: 8px 12px;
    border-radius: 8px;
    border: 1px solid rgba(239,68,68,0.6);
    background: rgba(239,68,68,0.14);
    color: #fecaca;
    font-size: 0.82rem;
    font-weight: 600;
  }
  .fault-banner.active { display: block; }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 12px;
    margin-top: 8px;
    font-size: 0.76rem;
    color: var(--muted);
  }
  .legend i {
    display: inline-block;
    width: 9px;
    height: 9px;
    border-radius: 50%;
    margin-right: 5px;
    vertical-align: middle;
  }
  .controls-col { display: flex; flex-direction: column; gap: 12px; }
  .btn-row { display: flex; flex-wrap: wrap; gap: 8px; }
  button {
    cursor: pointer;
    border: 1px solid var(--border);
    background: var(--panel-2);
    color: var(--text);
    padding: 7px 12px;
    border-radius: 8px;
    font-size: 0.82rem;
    font-weight: 600;
    transition: background 0.12s, border-color 0.12s;
  }
  button:hover:not(:disabled) { background: #1e2d4a; border-color: #3b5383; }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  button.primary { background: #1d4ed8; border-color: #2563eb; color: #fff; }
  button.primary:hover:not(:disabled) { background: #2563eb; }
  button.good { background: #15803d; border-color: #16a34a; color: #fff; }
  button.good:hover:not(:disabled) { background: #16a34a; }
  button.warn { background: #b45309; border-color: #d97706; color: #fff; }
  button.danger { background: rgba(239,68,68,0.14); border-color: rgba(239,68,68,0.55); color: #fca5a5; }
  button.danger:hover:not(:disabled) { background: rgba(239,68,68,0.28); }
  button.active-preset { background: #0e7490; border-color: var(--cyan); color: #fff; }
  .form-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(120px, 1fr));
    gap: 8px 12px;
    margin-top: 8px;
  }
  label.field {
    display: flex;
    flex-direction: column;
    gap: 3px;
    font-size: 0.76rem;
    color: var(--muted);
  }
  input[type="number"], input[type="range"], select {
    width: 100%;
    background: #0b1220;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 5px 8px;
    font-size: 0.82rem;
  }
  .check-row {
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    margin-top: 8px;
    font-size: 0.8rem;
  }
  .check-row label { display: flex; align-items: center; gap: 6px; cursor: pointer; }
  .drone-grid {
    display: grid;
    grid-template-columns: repeat(auto-fill, minmax(245px, 1fr));
    gap: 10px;
  }
  .drone-card {
    background: var(--panel-2);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
    display: flex;
    flex-direction: column;
    gap: 6px;
    font-size: 0.8rem;
  }
  .drone-card.lost { border-color: rgba(239,68,68,0.55); background: rgba(127,29,29,0.18); }
  .drone-card.degraded { border-color: rgba(245,158,11,0.55); }
  .drone-top { display: flex; justify-content: space-between; align-items: center; font-weight: 700; }
  .kv { display: flex; justify-content: space-between; color: var(--muted); }
  .kv b { color: var(--text); font-weight: 600; }
  .bottom-grid {
    display: grid;
    grid-template-columns: 1.5fr 1fr;
    gap: 14px;
  }
  @media (max-width: 1020px) {
    .bottom-grid { grid-template-columns: 1fr; }
  }
  .log-box {
    max-height: 220px;
    overflow-y: auto;
    background: #070b14;
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 10px;
    font-size: 0.76rem;
  }
  .log-line { padding: 2px 0; border-bottom: 1px solid rgba(37,52,83,0.4); }
  .log-line.WARN { color: #fcd34d; }
  .log-line.ERROR { color: #fca5a5; }
  #toast {
    position: fixed;
    right: 18px;
    bottom: 18px;
    max-width: 420px;
    padding: 10px 14px;
    border-radius: 8px;
    background: #172238;
    border: 1px solid var(--cyan);
    color: var(--text);
    font-size: 0.82rem;
    display: none;
    z-index: 99;
    box-shadow: 0 8px 24px rgba(0,0,0,0.45);
  }
</style>
</head>
<body>
<header>
  <div class="brand">
    <h1>SwarmNet v2.0 Mission Control</h1>
    <span id="phaseBadge" class="badge info mono">INIT</span>
    <span id="bridgeBadge" class="badge warn mono">BRIDGE WAITING</span>
  </div>
  <div class="kpis mono">
    <div class="kpi"><span>Healthy</span><b id="kpiAlive">-</b></div>
    <div class="kpi"><span>Offboard</span><b id="kpiOffboard">-</b></div>
    <div class="kpi"><span>Preset</span><b id="kpiPreset">-</b></div>
    <div class="kpi"><span>RMS Err</span><b id="kpiRms">-</b></div>
    <div class="kpi"><span>Min Sep</span><b id="kpiMinSep">-</b></div>
    <div class="kpi"><span>Max Spd</span><b id="kpiMaxSpd">-</b></div>
    <div class="kpi"><span>Violations</span><b id="kpiViolations">0</b></div>
    <div class="kpi"><span>QGC UDP</span><b>14550</b></div>
  </div>
</header>

<main>
  <section class="top-grid">
    <div class="card arena-wrap">
      <h2>
        <span>ENU Top-Down Fleet Arena (Live 10 Hz)</span>
        <span id="statusText" class="mono" style="font-size:0.76rem;color:var(--cyan);text-transform:none;">Connecting...</span>
      </h2>
      <canvas id="arena" width="840" height="490"></canvas>
      <div id="faultBanner" class="fault-banner mono"></div>
      <div class="legend">
        <span><i style="background:#22c55e"></i>Healthy OFFBOARD</span>
        <span><i style="background:#f59e0b"></i>Hold / Degraded Loiter / Standby</span>
        <span><i style="background:#ef4444"></i>Lost / Stale / Killed</span>
        <span><i style="background:#22d3ee"></i>Hungarian Target &amp; Velocity Vector</span>
      </div>
    </div>

    <div class="controls-col">
      <div class="card">
        <h2><span>Flight Lifecycle</span><span id="modeNote" class="mono" style="font-size:0.74rem;text-transform:none;"></span></h2>
        <div class="btn-row">
          <button id="btnTakeoff" class="good" onclick="sendAction({action:'takeoff'})">Takeoff &amp; Hover</button>
          <button id="btnLand" class="warn" onclick="sendAction({action:'land'})">Land Fleet</button>
          <button id="btnRestart" class="primary" onclick="restartWithLaunchConfig()">Restart Sim</button>
          <button id="btnStop" class="danger" onclick="sendAction({action:'stop'})">Stop Sim</button>
        </div>
        <div class="form-grid">
          <label class="field">Behavior Mode (applied on Restart)
            <select id="cfgBehavior">
              <option value="degraded_safe_loiter">degraded_safe_loiter</option>
              <option value="hold_last_command">hold_last_command</option>
            </select>
          </label>
          <label class="field">Fleet Size N (applied on Restart)
            <input id="cfgN" type="number" min="1" max="10" step="1" value="5">
          </label>
        </div>
      </div>

      <div class="card">
        <h2><span>Formation &amp; Safety (Live)</span></h2>
        <div class="btn-row" id="presetButtons">
          <button data-preset="grid" onclick="setPreset('grid')">Grid</button>
          <button data-preset="v" onclick="setPreset('v')">V-Shape</button>
          <button data-preset="circle" onclick="setPreset('circle')">Circle</button>
          <button data-preset="line" onclick="setPreset('line')">Line</button>
        </div>
        <div class="form-grid">
          <label class="field">Spacing (m): <span id="valSpacing" class="mono">2.0</span>
            <input id="inSpacing" type="range" min="1.0" max="5.0" step="0.25" value="2.0" oninput="syncSliders()">
          </label>
          <label class="field">Altitude (m): <span id="valAlt" class="mono">2.5</span>
            <input id="inAlt" type="range" min="1.5" max="8.0" step="0.25" value="2.5" oninput="syncSliders()">
          </label>
          <label class="field">Grid Width
            <input id="inGridW" type="number" min="1" max="10" step="1" value="3">
          </label>
          <label class="field">Min Separation Limit (m)
            <input id="inMinSep" type="number" min="0.4" max="5.0" step="0.1" value="1.2">
          </label>
          <label class="field">Max Speed Limit (m/s)
            <input id="inMaxSpd" type="number" min="0.5" max="10.0" step="0.5" value="3.0">
          </label>
          <div style="display:flex;align-items:flex-end;">
            <button class="primary" style="width:100%;" onclick="applyLiveParams()">Apply Formation &amp; Safety</button>
          </div>
        </div>
        <div class="check-row">
          <label><input id="chkHungarian" type="checkbox" checked onchange="applyLiveParams()"> Hungarian Assignment</label>
          <label><input id="chkRebalance" type="checkbox" checked onchange="applyLiveParams()"> Rebalance on Loss</label>
        </div>
      </div>

      <div class="card">
        <h2><span>Fault Injector (Step C / Loss Testing)</span></h2>
        <div class="form-grid">
          <label class="field">Fault Link
            <select id="fltLink">
              <option value="coordination">coordination</option>
              <option value="offboard">offboard</option>
              <option value="both">both</option>
            </select>
          </label>
          <label class="field">Faulted Drones
            <input id="fltNum" type="number" min="1" max="10" step="1" value="2">
          </label>
          <label class="field">Drop Rate (0-1)
            <input id="fltDrop" type="number" min="0" max="1" step="0.1" value="1.0">
          </label>
          <label class="field">Outage Duration (s)
            <input id="fltDur" type="number" min="1" max="60" step="1" value="8">
          </label>
        </div>
        <div class="btn-row" style="margin-top:10px;">
          <button class="danger" onclick="injectFault()">Inject Fault</button>
          <button onclick="sendAction({action:'clear_fault'})">Clear Fault</button>
        </div>
      </div>
    </div>
  </section>

  <section class="bottom-grid">
    <div class="card">
      <h2><span>Per-Drone Telemetry &amp; Health</span></h2>
      <div id="droneGrid" class="drone-grid"></div>
    </div>
    <div class="card">
      <h2><span>Events &amp; Safety Violations</span></h2>
      <div id="eventLog" class="log-box mono"></div>
    </div>
  </section>
</main>

<div id="toast" class="mono"></div>

<script>
let lastState = null;
let syncedInitialInputs = false;
const trails = {};

function showToast(msg, isErr = false) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.style.borderColor = isErr ? "#ef4444" : "#22d3ee";
  el.style.display = "block";
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => { el.style.display = "none"; }, 3500);
}

function syncSliders() {
  document.getElementById("valSpacing").textContent = Number(document.getElementById("inSpacing").value).toFixed(2);
  document.getElementById("valAlt").textContent = Number(document.getElementById("inAlt").value).toFixed(2);
}

async function sendAction(body) {
  try {
    const res = await fetch("/api/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await res.json();
    if (!res.ok || !data.ok) {
      showToast(data.error || "Action failed", true);
    } else {
      const label = body.action === "set_params" ? "Updated parameters" : `Action ${body.action} accepted`;
      showToast(label, false);
    }
    refreshState();
  } catch (err) {
    showToast("Request failed: " + err, true);
  }
}

function setPreset(preset) {
  sendAction({ action: "set_params", params: { formation_preset: preset } });
}

function applyLiveParams() {
  sendAction({
    action: "set_params",
    params: {
      spacing_m: parseFloat(document.getElementById("inSpacing").value),
      altitude_m: parseFloat(document.getElementById("inAlt").value),
      grid_width: parseInt(document.getElementById("inGridW").value, 10),
      min_separation_m: parseFloat(document.getElementById("inMinSep").value),
      max_speed_mps: parseFloat(document.getElementById("inMaxSpd").value),
      use_hungarian: document.getElementById("chkHungarian").checked,
      rebalance_on_loss: document.getElementById("chkRebalance").checked,
    },
  });
}

function injectFault() {
  sendAction({
    action: "inject_fault",
    link: document.getElementById("fltLink").value,
    n_faulted: parseInt(document.getElementById("fltNum").value, 10),
    drop_rate: parseFloat(document.getElementById("fltDrop").value),
    outage_s: parseFloat(document.getElementById("fltDur").value),
  });
}

function restartWithLaunchConfig() {
  sendAction({
    action: "restart",
    auto_takeoff: true,
    config: {
      behavior_mode: document.getElementById("cfgBehavior").value,
      n_drones: parseInt(document.getElementById("cfgN").value, 10),
    },
  });
}

function killDrone(did) {
  sendAction({ action: "kill_drone", drone_id: did });
}

function updateUI(st) {
  lastState = st;
  const cfg = st.config || {};
  const sum = st.summary || {};
  const tel = st.telemetry || {};

  if (!syncedInitialInputs && cfg.spacing_m !== undefined) {
    document.getElementById("cfgBehavior").value = cfg.behavior_mode || "degraded_safe_loiter";
    document.getElementById("cfgN").value = cfg.n_drones || 5;
    document.getElementById("inSpacing").value = cfg.spacing_m;
    document.getElementById("inAlt").value = cfg.altitude_m;
    document.getElementById("inGridW").value = cfg.grid_width;
    document.getElementById("inMinSep").value = cfg.min_separation_m;
    document.getElementById("inMaxSpd").value = cfg.max_speed_mps;
    document.getElementById("chkHungarian").checked = !!cfg.use_hungarian;
    document.getElementById("chkRebalance").checked = !!cfg.rebalance_on_loss;
    syncSliders();
    syncedInitialInputs = true;
  }

  const phaseEl = document.getElementById("phaseBadge");
  phaseEl.textContent = (st.phase || "unknown").toUpperCase();
  phaseEl.className = "badge mono " + (
    st.phase === "airborne" ? "ok" :
    st.phase === "error" ? "err" :
    st.phase === "stopped" ? "warn" : "info"
  );

  const brEl = document.getElementById("bridgeBadge");
  brEl.textContent = st.bridge_connected ? `ROS2 LIVE (${st.telemetry_age_s ?? 0}s)` : "ROS2 DISCONNECTED";
  brEl.className = "badge mono " + (st.bridge_connected ? "ok" : "warn");

  const statusEl = document.getElementById("statusText");
  statusEl.textContent = st.status_message || "";
  statusEl.style.color = st.phase === "error" ? "#fca5a5" : "var(--cyan)";
  document.getElementById("modeNote").textContent = `Active: ${cfg.behavior_mode || "-"}`;

  const busy = ["starting", "calibrating", "taking_off", "landing", "stopping"].includes(st.phase);
  document.getElementById("btnTakeoff").disabled = busy || !st.bridge_connected;
  document.getElementById("btnLand").disabled = busy || !st.bridge_connected;
  document.getElementById("btnRestart").disabled = busy;
  document.getElementById("btnStop").disabled = busy || st.phase === "stopped";

  const nTotal = sum.n_drones || cfg.n_drones || 0;
  document.getElementById("kpiAlive").textContent = `${sum.alive_count ?? 0}/${nTotal}`;
  document.getElementById("kpiOffboard").textContent = `${sum.offboard_count ?? 0}/${nTotal}`;
  const activePreset = (tel.formation_preset || cfg.formation_preset || "-").toUpperCase();
  document.getElementById("kpiPreset").textContent = activePreset;
  document.getElementById("kpiRms").textContent = sum.rms_error_m != null ? `${sum.rms_error_m.toFixed(3)}m` : "-";
  document.getElementById("kpiMinSep").textContent = sum.min_separation_m != null ? `${sum.min_separation_m.toFixed(2)}m` : "-";
  document.getElementById("kpiMaxSpd").textContent = sum.max_speed_mps != null ? `${sum.max_speed_mps.toFixed(2)}m/s` : "-";
  document.getElementById("kpiViolations").textContent = String(sum.safety_violations ?? 0);

  document.querySelectorAll("#presetButtons button").forEach((btn) => {
    btn.classList.toggle("active-preset", btn.dataset.preset === (tel.formation_preset || cfg.formation_preset));
  });

  const fault = tel.fault || {};
  const fb = document.getElementById("faultBanner");
  if (fault.active_now && fault.spec) {
    fb.className = "fault-banner mono active";
    fb.textContent = `ACTIVE FAULT: link=${fault.spec.link} drop=${fault.spec.drop_rate} drones=${JSON.stringify(fault.spec.faulted_drones)} (${fault.remaining_s}s remaining)`;
  } else {
    fb.className = "fault-banner mono";
  }

  renderDroneCards(st);
  renderEventLog(st);
  drawArena(st);
}

function renderDroneCards(st) {
  const grid = document.getElementById("droneGrid");
  const drones = ((st.telemetry || {}).drones) || {};
  const n = st.config.n_drones || 5;
  const killedSet = new Set((st.summary || {}).killed_drones || []);
  let html = "";
  for (let id = 1; id <= n; id++) {
    const d = drones[String(id)] || {};
    const s = d.state || {};
    const m = d.mavros || {};
    const tgt = d.target;
    const isLost = d.health_status === "LOST" || s.alive === false || killedSet.has(id);
    const bstate = d.behavior_state || "NORMAL";
    const isDeg = !isLost && bstate !== "NORMAL";
    const cls = isLost ? "drone-card lost" : (isDeg ? "drone-card degraded" : "drone-card");
    const spd = (s.vx != null && s.vy != null && s.vz != null)
      ? Math.hypot(s.vx, s.vy, s.vz).toFixed(2)
      : "-";
    const pos = s.x != null ? `(${s.x.toFixed(2)}, ${s.y.toFixed(2)}, ${s.z.toFixed(2)})` : "-";
    const tgtStr = tgt ? `(${tgt.x.toFixed(2)}, ${tgt.y.toFixed(2)}, ${tgt.z.toFixed(2)})` : "-";
    const batWarn = s.battery_valid === false ? " (PX4 FREEZE)" : "";
    const statusBadge = isLost
      ? `<span class="badge err">LOST</span>`
      : `<span class="badge ${m.mode === 'OFFBOARD' ? 'ok' : 'warn'}">${m.mode || 'WAIT'}</span>`;
    html += `<div class="${cls}" data-drone-id="${id}">
      <div class="drone-top">
        <span>Drone ${id} ${m.armed ? "• ARMED" : ""}</span>
        ${statusBadge}
      </div>
      <div class="kv"><span>Pos (ENU)</span><b class="mono">${pos}</b></div>
      <div class="kv"><span>Target</span><b class="mono">${tgtStr}</b></div>
      <div class="kv"><span>Err / Speed</span><b class="mono">${d.error_m != null ? d.error_m.toFixed(3) + 'm' : '-'} / ${spd} m/s</b></div>
      <div class="kv"><span>Health / Mode</span><b class="mono">${d.health_status || 'UNKNOWN'} / ${bstate}</b></div>
      <div class="kv"><span>Battery</span><b class="mono">${s.battery != null ? s.battery.toFixed(1) + '%' : '-'}${batWarn}</b></div>
      <button class="danger" style="margin-top:4px;padding:4px 8px;font-size:0.74rem;" ${isLost || !st.bridge_connected ? 'disabled' : ''} onclick="killDrone(${id})">Kill PX4 Instance ${id - 1}</button>
    </div>`;

    if (s.x != null && s.y != null && s.alive) {
      if (!trails[id]) trails[id] = [];
      const tr = trails[id];
      const last = tr[tr.length - 1];
      if (!last || Math.hypot(last.x - s.x, last.y - s.y) > 0.04) {
        tr.push({ x: s.x, y: s.y });
        if (tr.length > 35) tr.shift();
      }
    }
  }
  grid.innerHTML = html;
}

function renderEventLog(st) {
  const box = document.getElementById("eventLog");
  const lines = [];
  const safety = (st.telemetry || {}).safety || {};
  const violations = safety.recent_violations || [];
  for (const v of violations.slice(-8).reverse()) {
    lines.push(`<div class="log-line WARN">[SAFETY] ${JSON.stringify(v)}</div>`);
  }
  for (const ev of (st.events || []).slice(0, 30)) {
    lines.push(`<div class="log-line ${ev.level}">[${ev.ts}] [${ev.level}] ${ev.msg}</div>`);
  }
  box.innerHTML = lines.join("") || `<div class="log-line">No events yet</div>`;
}

function drawArena(st) {
  const canvas = document.getElementById("arena");
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  const tel = st.telemetry || {};
  const drones = tel.drones || {};
  const pts = [{ x: 0, y: 0 }];
  for (const entry of Object.values(drones)) {
    const s = entry.state || {};
    const t = entry.target || {};
    if (s.x != null && s.y != null) pts.push({ x: s.x, y: s.y });
    if (t.x != null && t.y != null) pts.push({ x: t.x, y: t.y });
  }
  let maxExtent = 5.5;
  for (const p of pts) {
    maxExtent = Math.max(maxExtent, Math.abs(p.x) + 1.8, Math.abs(p.y) + 1.8);
  }
  const scale = Math.min(w, h) / (2.0 * maxExtent);
  const toPx = (x, y) => [w / 2 + x * scale, h / 2 - y * scale];

  // Metric grid (1 m lines)
  ctx.strokeStyle = "#162136";
  ctx.lineWidth = 1;
  const stepMax = Math.ceil(maxExtent);
  for (let m = -stepMax; m <= stepMax; m++) {
    const [gx, _] = toPx(m, 0);
    const [__, gy] = toPx(0, m);
    ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
  }
  // Origin axes
  const [ox, oy] = toPx(0, 0);
  ctx.strokeStyle = "#2b4066";
  ctx.lineWidth = 1.4;
  ctx.beginPath(); ctx.moveTo(ox, 0); ctx.lineTo(ox, h); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(w, oy); ctx.stroke();

  ctx.fillStyle = "#64748b";
  ctx.font = "11px ui-monospace, monospace";
  ctx.fillText("+X East", w - 58, oy - 6);
  ctx.fillText("+Y North", ox + 6, 16);

  // Closest pair highlight
  const safety = tel.safety || {};
  const tick = safety.tick || {};
  if (tick.closest_pair && tick.closest_pair.length === 2) {
    const dA = (drones[String(tick.closest_pair[0])] || {}).state || {};
    const dB = (drones[String(tick.closest_pair[1])] || {}).state || {};
    if (dA.x != null && dB.x != null) {
      const [ax, ay] = toPx(dA.x, dA.y);
      const [bx, by] = toPx(dB.x, dB.y);
      const minLim = (safety.limits || {}).min_separation_m ?? 1.2;
      ctx.save();
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = (tick.min_separation_m != null && tick.min_separation_m < minLim) ? "#ef4444" : "rgba(34,197,94,0.4)";
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
      ctx.restore();
      ctx.fillStyle = "#94a3b8";
      ctx.fillText(`${tick.min_separation_m?.toFixed(2) ?? '-'}m`, (ax + bx) / 2 + 4, (ay + by) / 2 - 4);
    }
  }

  for (const [did, entry] of Object.entries(drones)) {
    const s = entry.state || {};
    const t = entry.target;
    const m = entry.mavros || {};
    const tr = trails[did] || [];
    if (tr.length > 1) {
      ctx.strokeStyle = "rgba(56,189,248,0.28)";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      tr.forEach((p, idx) => {
        const [px, py] = toPx(p.x, p.y);
        if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    if (t && t.x != null && t.y != null) {
      const [tx, ty] = toPx(t.x, t.y);
      if (s.x != null && s.y != null) {
        const [dx, dy] = toPx(s.x, s.y);
        ctx.save();
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = "rgba(34,211,238,0.45)";
        ctx.beginPath(); ctx.moveTo(dx, dy); ctx.lineTo(tx, ty); ctx.stroke();
        ctx.restore();
      }
      ctx.strokeStyle = "#22d3ee";
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(tx, ty - 7); ctx.lineTo(tx + 7, ty); ctx.lineTo(tx, ty + 7); ctx.lineTo(tx - 7, ty); ctx.closePath();
      ctx.stroke();
      ctx.fillStyle = "#22d3ee";
      ctx.fillText(`T${did}`, tx + 9, ty + 4);
    }

    if (s.x != null && s.y != null) {
      const [px, py] = toPx(s.x, s.y);
      const isLost = entry.health_status === "LOST" || s.alive === false;
      const isHealthyOffboard = !isLost && m.mode === "OFFBOARD" && entry.behavior_state === "NORMAL";
      const color = isLost ? "#ef4444" : (isHealthyOffboard ? "#22c55e" : "#f59e0b");

      if (s.vx != null && s.vy != null) {
        ctx.strokeStyle = "#e2e8f0";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(px, py);
        ctx.lineTo(px + s.vx * scale * 0.65, py - s.vy * scale * 0.65);
        ctx.stroke();
      }

      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(px, py, 9, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#090e1a";
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.fillStyle = "#f8fafc";
      ctx.font = "bold 12px ui-monospace, monospace";
      ctx.fillText(`D${did} z=${s.z != null ? s.z.toFixed(2) : '-'}m`, px + 12, py - 6);
    }
  }
}

async function refreshState() {
  try {
    const res = await fetch("/api/state", { cache: "no-store" });
    if (res.ok) {
      const st = await res.json();
      updateUI(st);
    }
  } catch (_err) {}
}

syncSliders();
refreshState();
setInterval(refreshState, 200);
</script>
</body>
</html>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--n", type=int, default=5)
    parser.add_argument("--grid-width", type=int, default=3)
    parser.add_argument("--spacing", type=float, default=2.0)
    parser.add_argument("--altitude", type=float, default=2.5)
    parser.add_argument("--preset", default="grid", choices=ALLOWED_PRESETS)
    parser.add_argument("--behavior-mode", default="degraded_safe_loiter", choices=ALLOWED_BEHAVIORS)
    parser.add_argument("--auto-start", action="store_true", help="Immediately launch simulation & take off on boot")
    parser.add_argument("--no-takeoff", action="store_true", help="With --auto-start, calibrate & hold ready on ground")
    args = parser.parse_args()

    controller = SwarmController(
        {
            "n_drones": args.n,
            "grid_width": args.grid_width,
            "spacing_m": args.spacing,
            "altitude_m": args.altitude,
            "formation_preset": args.preset,
            "behavior_mode": args.behavior_mode,
        }
    )
    server = make_http_server(args.host, args.port, controller)
    print(f"[v2_web_ui] Listening on http://{args.host}:{args.port}", flush=True)

    shutdown_once = threading.Event()

    def _shutdown(_signum: int, _frame: Any) -> None:
        if shutdown_once.is_set():
            return
        shutdown_once.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    if args.auto_start:
        controller._spawn_lifecycle(
            "autostart",
            lambda: controller.start_sim(auto_takeoff=not args.no_takeoff),
        )

    try:
        server.serve_forever()
    finally:
        controller.stop_sim(run_clean=False)
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
