#!/usr/bin/env python3
"""In-container ROS2 bridge streaming fleet telemetry as NDJSON and applying control commands."""

from __future__ import annotations

import argparse
import json
from math import isfinite
import queue
import sys
import threading
import time

from mavros_msgs.msg import State
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from swarmnet_follower.fault_injector import FaultSpec
from swarmnet_msgs.msg import DesiredFormation, DroneState

PRESET_NAMES = {0: "grid", 1: "v", 2: "circle", 3: "line"}


class TelemetryBridgeNode(Node):
    """Bridge ROS2 swarm topics/services to newline-delimited JSON over stdio."""

    def __init__(self, n_drones: int) -> None:
        super().__init__("swarmnet_web_telemetry_bridge")
        self.n_drones = n_drones
        self.lock = threading.Lock()
        self._stdout_lock = threading.Lock()
        self._cmd_queue: queue.SimpleQueue[dict] = queue.SimpleQueue()
        self.formation_preset: str = "grid"
        self.targets: dict[int, dict[str, float]] = {}
        self.drone_states: dict[int, dict] = {}
        self.mavros_states: dict[int, dict] = {}
        self.follower_faults: dict[int, dict] = {}
        self.health_payload: dict | None = None
        self.safety_payload: dict | None = None
        self.master_fault_stats: dict | None = None
        self.active_fault_spec: dict | None = None
        self._trigger_seq = 100

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.fault_pub = self.create_publisher(String, "/swarm/fault_config", latched_qos)
        self.param_client = self.create_client(SetParameters, "/master/set_parameters")

        self.create_subscription(DesiredFormation, "/swarm/desired_formation", self._on_formation, latched_qos)
        self.create_subscription(String, "/swarm/fleet_health", self._on_health, latched_qos)
        self.create_subscription(String, "/swarm/safety_status", self._on_safety, latched_qos)
        self.create_subscription(String, "/swarm/fault_config", self._on_fault_config, latched_qos)
        self.create_subscription(String, "/swarm/master_fault_stats", self._on_master_fault, 10)

        for did in range(1, n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{did}/state",
                lambda msg, d=did: self._on_drone_state(d, msg),
                10,
            )
            self.create_subscription(
                State,
                f"/drone_{did}/mavros/bridge/state",
                lambda msg, d=did: self._on_mavros_state(d, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                String,
                f"/swarm/drone_{did}/fault_status",
                lambda msg, d=did: self._on_follower_fault(d, msg),
                10,
            )

        self.create_timer(0.1, self._emit_snapshot, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.05, self._drain_commands, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_formation(self, msg: DesiredFormation) -> None:
        updated: dict[int, dict[str, float]] = {}
        for t in msg.targets:
            updated[int(t.drone_id)] = {
                "x": round(float(t.x), 4),
                "y": round(float(t.y), 4),
                "z": round(float(t.z), 4),
                "yaw": round(float(t.yaw), 4),
            }
        with self.lock:
            self.formation_preset = PRESET_NAMES.get(int(msg.formation_type), str(msg.formation_type))
            self.targets = updated

    def _on_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.health_payload = payload

    def _on_safety(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.safety_payload = payload

    def _on_fault_config(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.active_fault_spec = payload

    def _on_master_fault(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.master_fault_stats = payload

    def _on_drone_state(self, drone_id: int, msg: DroneState) -> None:
        def _clean(val: float) -> float | None:
            return round(float(val), 4) if isfinite(val) else None

        with self.lock:
            self.drone_states[drone_id] = {
                "x": _clean(msg.x),
                "y": _clean(msg.y),
                "z": _clean(msg.z),
                "vx": _clean(msg.vx),
                "vy": _clean(msg.vy),
                "vz": _clean(msg.vz),
                "battery": _clean(msg.battery),
                "battery_valid": bool(msg.battery_valid),
                "alive": bool(msg.alive),
                "comms_healthy": bool(msg.comms_healthy),
                "timestamp": float(msg.timestamp),
            }

    def _on_mavros_state(self, drone_id: int, msg: State) -> None:
        with self.lock:
            self.mavros_states[drone_id] = {
                "connected": bool(msg.connected),
                "armed": bool(msg.armed),
                "mode": str(msg.mode),
            }

    def _on_follower_fault(self, drone_id: int, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.follower_faults[drone_id] = payload

    def _emit_snapshot(self) -> None:
        now_mono = time.monotonic()
        with self.lock:
            health_states = (self.health_payload or {}).get("states", {})
            drones = {}
            for did in range(1, self.n_drones + 1):
                ds = self.drone_states.get(did, {})
                mv = self.mavros_states.get(did, {})
                ff = self.follower_faults.get(did, {})
                tgt = self.targets.get(did)
                err = None
                if tgt and ds.get("x") is not None and ds.get("y") is not None and ds.get("z") is not None:
                    dx = ds["x"] - tgt["x"]
                    dy = ds["y"] - tgt["y"]
                    dz = ds["z"] - tgt["z"]
                    err = round((dx * dx + dy * dy + dz * dz) ** 0.5, 4)
                drones[str(did)] = {
                    "drone_id": did,
                    "state": ds,
                    "mavros": mv,
                    "target": tgt,
                    "error_m": err,
                    "health_status": health_states.get(str(did), "UNKNOWN"),
                    "behavior_mode": ff.get("behavior_mode"),
                    "behavior_state": ff.get("behavior_state", "NORMAL"),
                    "desired_age_s": ff.get("desired_age_s"),
                    "degraded_entries": ff.get("degraded_entries", 0),
                    "offboard_dropped": ff.get("fault_stats", {}).get("offboard_dropped", 0),
                    "coord_dn_dropped": ff.get("fault_stats", {}).get("coord_dn_dropped", 0),
                }
            fault_active = False
            fault_remaining_s = 0.0
            if self.active_fault_spec and self.active_fault_spec.get("active"):
                start_m = self.active_fault_spec.get("start_mono_s")
                end_m = self.active_fault_spec.get("end_mono_s")
                if start_m is not None and end_m is not None and start_m <= now_mono < end_m:
                    fault_active = True
                    fault_remaining_s = round(end_m - now_mono, 2)

            snapshot = {
                "type": "telemetry",
                "wall_time_s": time.time(),
                "mono_s": now_mono,
                "n_drones": self.n_drones,
                "formation_preset": self.formation_preset,
                "drones": drones,
                "health": self.health_payload,
                "safety": self.safety_payload,
                "fault": {
                    "active_now": fault_active,
                    "remaining_s": fault_remaining_s,
                    "spec": self.active_fault_spec,
                    "master_stats": self.master_fault_stats,
                },
            }
        self._emit_line(snapshot)

    def enqueue_command(self, cmd: dict) -> None:
        self._cmd_queue.put(cmd)

    def _drain_commands(self) -> None:
        while True:
            try:
                cmd = self._cmd_queue.get_nowait()
            except queue.Empty:
                break
            try:
                self.handle_command(cmd)
            except Exception as exc:
                self._emit_ack(cmd, ok=False, error=str(exc))

    def handle_command(self, cmd: dict) -> None:
        action = cmd.get("action")
        if action == "set_params":
            if not self.param_client.wait_for_service(timeout_sec=0.1):
                self._emit_ack(cmd, ok=False, error="/master/set_parameters unavailable")
                return
            params = []
            for key, val in cmd.get("params", {}).items():
                p = Parameter(name=str(key))
                if isinstance(val, bool):
                    p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=val)
                elif isinstance(val, int):
                    p.value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=val)
                elif isinstance(val, float):
                    p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=val)
                else:
                    p.value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(val))
                params.append(p)
            fut = self.param_client.call_async(SetParameters.Request(parameters=params))

            def _on_done(f) -> None:
                exc = f.exception()
                if exc is not None:
                    self._emit_ack(cmd, ok=False, error=str(exc))
                    return
                resp = f.result()
                failed = [r.reason for r in resp.results if not r.successful]
                if failed:
                    self._emit_ack(cmd, ok=False, error="; ".join(failed))
                else:
                    self._emit_ack(cmd, ok=True)

            fut.add_done_callback(_on_done)
        elif action == "inject_fault":
            self._trigger_seq += 1
            now_mono = time.monotonic()
            duration_s = float(cmd.get("outage_s", 8.0))
            spec = FaultSpec.create(
                active=True,
                seed=int(cmd.get("seed", 101)),
                link=str(cmd.get("link", "coordination")),
                n_drones=self.n_drones,
                n_faulted=int(cmd.get("n_faulted", min(2, self.n_drones))),
                drop_rate=float(cmd.get("drop_rate", 1.0)),
                start_mono_s=now_mono,
                duration_s=duration_s,
                trigger_seq=self._trigger_seq,
            )
            self.fault_pub.publish(String(data=spec.to_json()))
            self._emit_ack(cmd, ok=True, detail={"faulted_drones": list(spec.faulted_drones)})
        elif action == "clear_fault":
            self._trigger_seq += 1
            spec = FaultSpec.create(
                active=False,
                seed=101,
                link="none",
                n_drones=self.n_drones,
                n_faulted=0,
                trigger_seq=self._trigger_seq,
            )
            self.fault_pub.publish(String(data=spec.to_json()))
            self._emit_ack(cmd, ok=True)
        else:
            self._emit_ack(cmd, ok=False, error=f"unknown action: {action}")

    def _emit_line(self, payload: dict) -> None:
        line = json.dumps(payload) + "\n"
        with self._stdout_lock:
            sys.stdout.write(line)
            sys.stdout.flush()

    def _emit_ack(self, cmd: dict, *, ok: bool, error: str = "", detail: dict | None = None) -> None:
        self._emit_line({"type": "ack", "id": cmd.get("id"), "ok": ok, "error": error, "detail": detail or {}})


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--n-drones", type=int, default=5)
    args = parser.parse_args()

    rclpy.init()
    node = TelemetryBridgeNode(args.n_drones)

    def _stdin_loop() -> None:
        for line in sys.stdin:
            text = line.strip()
            if not text:
                continue
            try:
                cmd = json.loads(text)
            except json.JSONDecodeError:
                continue
            node.enqueue_command(cmd)

    reader = threading.Thread(target=_stdin_loop, daemon=True)
    reader.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
