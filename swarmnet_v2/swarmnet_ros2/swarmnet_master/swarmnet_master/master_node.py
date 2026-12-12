"""Master formation node with Hungarian presets and telemetry-staleness rebalance."""

from __future__ import annotations

import json
import math
from math import isfinite
from pathlib import Path
import time

from mavros_msgs.msg import HomePosition
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from swarmnet_msgs.msg import DesiredDronePose, DesiredFormation, DroneState
import yaml

from swarmnet_follower.fault_injector import FaultInjector, FaultSpec
from swarmnet_master.assignment import assign_hungarian
from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationSlot,
    FormationTarget,
    formation_type_code,
    normalize_preset,
    preset_slots,
)
from swarmnet_master.geo import WorldGeoReference
from swarmnet_master.health_monitor import HealthMonitor, HealthSnapshot
from swarmnet_master.mission_guard import GeofenceConfig, check_geofence
from swarmnet_master.routing import validate_fleet_size
from swarmnet_master.safety import SafetyMonitor, SafetyTickReport
from swarmnet_master.virtual_leader import LeaderStep, VirtualLeader, VirtualLeaderConfig


class MasterNode(Node):
    """Latched formation master supporting presets, Hungarian assignment, health rebalance, and safety checks."""

    def __init__(self) -> None:
        super().__init__("swarmnet_master")
        self.declare_parameter("n_drones", 2)
        self.declare_parameter("formation_preset", "grid")
        self.declare_parameter("grid_width", DEFAULT_GRID_WIDTH)
        self.declare_parameter("spacing_m", DEFAULT_SPACING_M)
        self.declare_parameter("altitude_m", DEFAULT_ALTITUDE_M)
        self.declare_parameter("use_hungarian", True)
        self.declare_parameter("rebalance_on_loss", True)
        self.declare_parameter("stale_timeout_s", 2.5)
        self.declare_parameter("recovery_hold_s", 0.5)
        self.declare_parameter("min_separation_m", 1.2)
        self.declare_parameter("max_speed_mps", 3.0)
        self.declare_parameter("leader_max_speed_mps", 1.5)
        self.declare_parameter("leader_max_accel_mps2", 0.75)
        self.declare_parameter("goal_tolerance_m", 0.30)
        self.declare_parameter("error_slowdown_m", 1.0)
        self.declare_parameter("error_pause_m", 2.5)
        self.declare_parameter("pause_timeout_s", 10.0)
        self.declare_parameter("geofence_radius_m", 150.0)
        self.declare_parameter("geofence_min_altitude_m", 1.0)
        self.declare_parameter("geofence_max_altitude_m", 30.0)
        self.declare_parameter("mission_stale_timeout_s", 1.5)
        self.declare_parameter("geo_ref_drone_id", 1)
        self.declare_parameter("geo_ref_origin_world_enu", [0.0, 0.0, 0.0])
        self.declare_parameter("follower_params_file", "")
        self.declare_parameter("mission_goal_x", 0.0)
        self.declare_parameter("mission_goal_y", 0.0)
        self.declare_parameter("mission_goal_seq", 0)

        self.n_drones = int(self.get_parameter("n_drones").value)
        validate_fleet_size(self.n_drones)
        self.health_monitor = HealthMonitor(
            n_drones=self.n_drones,
            stale_timeout_s=float(self.get_parameter("stale_timeout_s").value),
            recovery_hold_s=float(self.get_parameter("recovery_hold_s").value),
        )
        self.safety_monitor = SafetyMonitor(
            min_separation_m=float(self.get_parameter("min_separation_m").value),
            max_speed_mps=float(self.get_parameter("max_speed_mps").value),
        )
        self.virtual_leader = VirtualLeader(
            VirtualLeaderConfig(
                max_speed_mps=float(self.get_parameter("leader_max_speed_mps").value),
                max_accel_mps2=float(self.get_parameter("leader_max_accel_mps2").value),
                goal_tolerance_m=float(self.get_parameter("goal_tolerance_m").value),
                error_slowdown_m=float(self.get_parameter("error_slowdown_m").value),
                error_pause_m=float(self.get_parameter("error_pause_m").value),
                pause_timeout_s=float(self.get_parameter("pause_timeout_s").value),
            )
        )
        self.geofence = GeofenceConfig(
            radius_m=float(self.get_parameter("geofence_radius_m").value),
            min_altitude_m=float(self.get_parameter("geofence_min_altitude_m").value),
            max_altitude_m=float(self.get_parameter("geofence_max_altitude_m").value),
        )
        self.mission_stale_timeout_s = float(self.get_parameter("mission_stale_timeout_s").value)
        self.geo_ref_drone_id = int(self.get_parameter("geo_ref_drone_id").value)
        self.geo_ref_origin_world_enu = self._load_geo_ref_origin()
        self.geo_ref: WorldGeoReference | None = None

        self._targets: tuple[FormationTarget, ...] = ()
        self._slot_indices: dict[int, int] = {}
        self._assigned_signature: tuple | None = None
        self._mission_assign_epoch: int = 0
        self._last_goal_seq: int = int(self.get_parameter("mission_goal_seq").value)
        self._last_published_center: tuple[float, float] = (0.0, 0.0)
        self._last_tick_mono: float = time.monotonic()
        self._last_health_signature: tuple | None = None
        self._last_safety_report = SafetyTickReport((), None, None, None, None)
        self._last_leader_step: LeaderStep | None = None
        self._last_max_drone_error_m: float | None = None
        self._last_health_snapshot: HealthSnapshot | None = None
        self._dirty = True
        self._recent_events: list[dict] = []
        self.fault_injector = FaultInjector()

        for drone_id in range(1, self.n_drones + 1):
            self.create_subscription(
                DroneState,
                f"/swarm/drone_{drone_id}/state",
                lambda msg, did=drone_id: self._on_state(did, msg),
                10,
            )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.create_publisher(DesiredFormation, "/swarm/desired_formation", qos)
        self.health_publisher = self.create_publisher(String, "/swarm/fleet_health", qos)
        self.safety_publisher = self.create_publisher(String, "/swarm/safety_status", qos)
        self.mission_status_publisher = self.create_publisher(String, "/swarm/mission_status", qos)
        self.fault_stats_publisher = self.create_publisher(String, "/swarm/master_fault_stats", 10)
        self.create_subscription(String, "/swarm/fault_config", self._on_fault_config, qos)
        self.create_subscription(
            HomePosition,
            f"/drone_{self.geo_ref_drone_id}/mavros/bridge/home_position/home",
            self._on_home_position,
            qos_profile_sensor_data,
        )
        self.create_subscription(NavSatFix, "/swarm/goal", self._on_geo_goal, 10)
        self.create_subscription(Empty, "/swarm/goal/cancel", self._on_cancel_msg, 10)
        self.create_service(Trigger, "/swarm/cancel", self._on_cancel_srv)
        self.add_on_set_parameters_callback(self._on_parameters_set)

        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._on_tick()
        self.create_timer(0.1, self._on_tick, clock=steady)
        self.create_timer(1.0, self._publish_periodic, clock=steady)

    def _load_geo_ref_origin(self) -> tuple[float, float, float]:
        params_path_str = str(self.get_parameter("follower_params_file").value).strip()
        if params_path_str:
            p = Path(params_path_str)
            if p.is_file():
                data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
                key = f"follower_{self.geo_ref_drone_id}"
                origin = ((data.get(key) or {}).get("ros__parameters") or {}).get("local_origin_world_enu")
                if isinstance(origin, list) and len(origin) == 3 and all(map(isfinite, origin)):
                    return float(origin[0]), float(origin[1]), float(origin[2])
        raw = list(self.get_parameter("geo_ref_origin_world_enu").value)
        return float(raw[0]), float(raw[1]), float(raw[2])

    def _on_home_position(self, msg: HomePosition) -> None:
        if self.geo_ref is not None:
            return
        geo = (float(msg.geo.latitude), float(msg.geo.longitude), float(msg.geo.altitude))
        local = (float(msg.position.x), float(msg.position.y), float(msg.position.z))
        if not (all(map(isfinite, geo)) and all(map(isfinite, local))):
            return
        if abs(geo[0]) < 1e-6 and abs(geo[1]) < 1e-6:
            return
        self.geo_ref = WorldGeoReference.from_px4_home(
            home_lat_deg=geo[0],
            home_lon_deg=geo[1],
            home_alt_m=geo[2],
            home_local_enu=local,
            origin_world_enu=self.geo_ref_origin_world_enu,
        )
        self.get_logger().info(
            f"GEO_ORIGIN_READY lat0={self.geo_ref.lat0_deg:.8f} lon0={self.geo_ref.lon0_deg:.8f} "
            f"alt0={self.geo_ref.alt0_m:.3f}"
        )
        if self._last_leader_step is not None:
            self._publish_mission_status(self._last_leader_step, time.time())

    def _on_geo_goal(self, msg: NavSatFix) -> None:
        if self.geo_ref is None:
            self.virtual_leader.reject_goal("PX4 HomePosition not received yet")
            step = self.virtual_leader.step(dt_s=0.0, now_mono=time.monotonic(), max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            return
        if not (isfinite(msg.latitude) and isfinite(msg.longitude)):
            self.virtual_leader.reject_goal("Non-finite /swarm/goal latitude/longitude")
            step = self.virtual_leader.step(dt_s=0.0, now_mono=time.monotonic(), max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            return
        gx, gy, _ = self.geo_ref.latlon_to_world_enu(msg.latitude, msg.longitude, None)
        self.get_logger().info(
            f"MISSION_GOAL_GEO lat={msg.latitude:.7f} lon={msg.longitude:.7f} -> world=({gx:.2f}, {gy:.2f})"
        )
        self._start_world_goal(gx, gy)

    def _handle_cancel(self, reason: str) -> str:
        self.virtual_leader.cancel(reason)
        step = self.virtual_leader.step(dt_s=0.0, now_mono=time.monotonic(), max_drone_error_m=self._last_max_drone_error_m)
        self._last_leader_step = step
        self._publish_mission_status(step, time.time())
        self.get_logger().info(f"MISSION_CANCEL state={step.state} reason={reason}")
        return step.state

    def _on_cancel_msg(self, _msg: Empty) -> None:
        self._handle_cancel("mission cancelled via /swarm/goal/cancel")

    def _on_cancel_srv(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        state = self._handle_cancel("mission cancelled via /swarm/cancel")
        resp.success = True
        resp.message = f"leader state={state}"
        return resp

    def _on_fault_config(self, msg: String) -> None:
        try:
            spec = FaultSpec.from_json(msg.data)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Ignoring invalid /swarm/fault_config: {exc}")
            return
        self.fault_injector.configure(spec)

    def _on_state(self, drone_id: int, msg: DroneState) -> None:
        now_mono = time.monotonic()
        if self.fault_injector.should_drop_coordination_upstream(drone_id, now_mono):
            return
        self.health_monitor.record_state(
            drone_id,
            received_at_mono=now_mono,
            alive=bool(msg.alive),
            comms_healthy=bool(msg.comms_healthy),
            position=(float(msg.x), float(msg.y), float(msg.z)),
            velocity=(float(msg.vx), float(msg.vy), float(msg.vz)),
        )

    def _config(self) -> tuple[str, int, float, float, bool, bool]:
        preset = normalize_preset(str(self.get_parameter("formation_preset").value))
        grid_width = int(self.get_parameter("grid_width").value)
        spacing_m = float(self.get_parameter("spacing_m").value)
        altitude_m = float(self.get_parameter("altitude_m").value)
        use_hungarian = bool(self.get_parameter("use_hungarian").value)
        rebalance_on_loss = bool(self.get_parameter("rebalance_on_loss").value)
        return preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss

    def _on_parameters_set(self, params) -> SetParametersResult:
        values = {
            "formation_preset": str(self.get_parameter("formation_preset").value),
            "grid_width": int(self.get_parameter("grid_width").value),
            "spacing_m": float(self.get_parameter("spacing_m").value),
            "altitude_m": float(self.get_parameter("altitude_m").value),
            "use_hungarian": bool(self.get_parameter("use_hungarian").value),
            "rebalance_on_loss": bool(self.get_parameter("rebalance_on_loss").value),
            "min_separation_m": float(self.get_parameter("min_separation_m").value),
            "max_speed_mps": float(self.get_parameter("max_speed_mps").value),
            "mission_goal_x": float(self.get_parameter("mission_goal_x").value),
            "mission_goal_y": float(self.get_parameter("mission_goal_y").value),
            "mission_goal_seq": int(self.get_parameter("mission_goal_seq").value),
        }
        formation_keys = {"formation_preset", "grid_width", "spacing_m", "altitude_m", "use_hungarian", "rebalance_on_loss"}
        formation_changed = False
        for p in params:
            if p.name in values:
                values[p.name] = p.value
            if p.name in formation_keys:
                formation_changed = True
        try:
            normalize_preset(str(values["formation_preset"]))
            gw = int(values["grid_width"])
            sp = float(values["spacing_m"])
            alt = float(values["altitude_m"])
            gx = float(values["mission_goal_x"])
            gy = float(values["mission_goal_y"])
            gseq = int(values["mission_goal_seq"])
            if gw < 1 or not isfinite(sp) or sp <= 0 or not isfinite(alt) or alt <= 0:
                raise ValueError("grid_width, spacing_m, and altitude_m must be finite and positive")
            if not (isfinite(gx) and isfinite(gy)):
                raise ValueError("mission_goal_x and mission_goal_y must be finite")
            self.safety_monitor.update_limits(
                min_separation_m=float(values["min_separation_m"]),
                max_speed_mps=float(values["max_speed_mps"]),
            )
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        if gseq != self._last_goal_seq:
            self._last_goal_seq = gseq
            self._start_world_goal(float(values["mission_goal_x"]), float(values["mission_goal_y"]))
        if formation_changed:
            self._dirty = True
        return SetParametersResult(successful=True)

    def _start_world_goal(self, goal_x: float, goal_y: float) -> bool:
        now_mono = time.monotonic()
        preset, grid_width, spacing_m, altitude_m, _use_h, _reb = self._config()
        slots = preset_slots(
            preset,
            self.n_drones,
            spacing_m=spacing_m,
            altitude_m=altitude_m,
            grid_width=grid_width,
            center_x=0.0,
            center_y=0.0,
        )
        fence_ok, fence_reason = check_geofence(
            (goal_x, goal_y),
            [(s.x, s.y) for s in slots],
            altitude_m,
            self.geofence,
        )
        if not fence_ok:
            self.virtual_leader.reject_goal(fence_reason)
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"MISSION_REJECTED_GEOFENCE ({goal_x:.2f}, {goal_y:.2f}): {fence_reason}")
            return False

        stale = self.health_monitor.first_stale_drone(now_mono, self.mission_stale_timeout_s)
        if stale is not None:
            reason = f"cannot start mission: {stale[1]}"
            self.virtual_leader.halt_stale(reason)
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"MISSION_BLOCKED_STALE {reason}")
            return False

        self.virtual_leader.set_goal(goal_x, goal_y, now_mono=now_mono)
        self._mission_assign_epoch += 1
        self._dirty = True
        step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
        self._last_leader_step = step
        self._publish_mission_status(step, time.time())
        self.get_logger().info(f"MISSION_GOAL_WORLD target=({goal_x:.2f}, {goal_y:.2f})")
        return True

    def _max_tracking_error_m(self, live_positions: dict[int, tuple[float, float, float]]) -> float | None:
        errors = [
            math.dist(live_positions[t.drone_id], t.xyz)
            for t in self._targets
            if t.drone_id in live_positions
        ]
        return max(errors) if errors else None

    def _on_tick(self) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        dt_s = max(0.0, min(0.25, now_mono - self._last_tick_mono))
        self._last_tick_mono = now_mono
        snapshot = self.health_monitor.evaluate(now_mono, now_wall)
        self._last_health_snapshot = snapshot

        for ev in snapshot.newly_lost:
            self._recent_events.append({
                "drone_id": ev.drone_id,
                "event": ev.event,
                "wall_time_s": ev.at_wall,
                "reason": ev.reason,
                "elapsed_since_last_healthy_s": ev.elapsed_since_last_healthy_s,
            })
            self.get_logger().warning(
                f"HEALTH_LOSS drone={ev.drone_id} reason={ev.reason} "
                f"elapsed_since_healthy={ev.elapsed_since_last_healthy_s:.3f}s "
                f"active={list(snapshot.active_for_assignment_ids)} lost={list(snapshot.lost_ids)}"
            )
            self._dirty = True

        for ev in snapshot.newly_recovered:
            self._recent_events.append({
                "drone_id": ev.drone_id,
                "event": ev.event,
                "wall_time_s": ev.at_wall,
                "reason": ev.reason,
                "elapsed_since_last_healthy_s": ev.elapsed_since_last_healthy_s,
            })
            self.get_logger().info(
                f"HEALTH_RECOVERED drone={ev.drone_id} active={list(snapshot.active_for_assignment_ids)} lost={list(snapshot.lost_ids)}"
            )
            self._dirty = True

        health_sig = (tuple(sorted(snapshot.states.items())), snapshot.lost_ids)
        if health_sig != self._last_health_signature:
            self._last_health_signature = health_sig
            self._publish_health(snapshot, now_wall)

        safety_report = self.safety_monitor.check(
            snapshot.healthy_positions,
            snapshot.healthy_velocities,
            now_wall,
        )
        self._last_safety_report = safety_report
        for v in safety_report.violations:
            self.get_logger().warning(
                f"SAFETY_VIOLATION kind={v.kind} drones={list(v.drone_ids)} "
                f"measured={v.measured:.3f} limit={v.limit:.3f} total={self.safety_monitor.total_violations}"
            )
        if safety_report.violations:
            self._publish_safety(safety_report, now_wall)

        max_err = self._max_tracking_error_m(snapshot.healthy_positions)
        self._last_max_drone_error_m = max_err
        was_active = self.virtual_leader.active
        if was_active:
            stale = self.health_monitor.first_stale_drone(now_mono, self.mission_stale_timeout_s)
            if stale is not None:
                self.virtual_leader.halt_stale(stale[1])
                self.get_logger().warning(f"MISSION_HALT_STALE {stale[1]}")
        leader_step = self.virtual_leader.step(dt_s=dt_s, now_mono=now_mono, max_drone_error_m=max_err)
        self._last_leader_step = leader_step
        if leader_step.changed_state:
            self.get_logger().info(
                f"MISSION_STATE state={leader_step.state} center=({leader_step.center_xy[0]:.2f}, {leader_step.center_xy[1]:.2f}) "
                f"reason={leader_step.reason}"
            )
            self._publish_mission_status(leader_step, now_wall)
        elif was_active:
            self._publish_mission_status(leader_step, now_wall)

        self._recompute_and_publish(snapshot, leader_step)

    def _recompute_and_publish(self, snapshot: HealthSnapshot, leader_step: LeaderStep) -> None:
        preset, grid_width, spacing_m, altitude_m, use_hungarian, rebalance_on_loss = self._config()
        live_positions = snapshot.healthy_positions
        cx, cy = leader_step.center_xy

        if rebalance_on_loss:
            active_ids = snapshot.active_for_assignment_ids
            all_active_online = all(did in live_positions for did in active_ids) and len(active_ids) > 0
            fleet_key: tuple = ("active", active_ids, all_active_online)
        else:
            active_ids = tuple(range(1, self.n_drones + 1))
            fleet_key = ("all", len(live_positions) == self.n_drones)

        sig = (
            preset,
            grid_width,
            spacing_m,
            altitude_m,
            use_hungarian,
            rebalance_on_loss,
            fleet_key,
            self._mission_assign_epoch,
        )
        need_reassign = self._dirty or sig != self._assigned_signature
        center_moved = math.hypot(cx - self._last_published_center[0], cy - self._last_published_center[1]) > 1e-4
        if not need_reassign and not center_moved:
            return

        if not active_ids:
            self._targets = ()
            self._slot_indices = {}
            total_cost = 0.0
        else:
            zero_slots = preset_slots(
                preset,
                len(active_ids),
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
                center_x=0.0,
                center_y=0.0,
            )
            shifted_slots = [
                FormationSlot(x=cx + s.x, y=cy + s.y, z=s.z, yaw=s.yaw)
                for s in zero_slots
            ]
            if need_reassign:
                if use_hungarian and live_positions:
                    fallback_by_id = {did: slot.xyz for did, slot in zip(active_ids, shifted_slots)}
                    previous_xyz = {t.drone_id: t.xyz for t in self._targets}
                    pos_map = {
                        did: live_positions.get(did, previous_xyz.get(did, fallback_by_id[did]))
                        for did in active_ids
                    }
                    res = assign_hungarian(pos_map, shifted_slots)
                    used: set[int] = set()
                    new_indices: dict[int, int] = {}
                    for tgt in res.targets:
                        best_idx = min(
                            (i for i in range(len(shifted_slots)) if i not in used),
                            key=lambda i: math.dist(tgt.xyz, shifted_slots[i].xyz),
                        )
                        used.add(best_idx)
                        new_indices[tgt.drone_id] = best_idx
                    self._slot_indices = new_indices
                    self._targets = res.targets
                    total_cost = res.total_cost_m
                else:
                    self._slot_indices = {did: idx for idx, did in enumerate(active_ids)}
                    self._targets = tuple(
                        FormationTarget(drone_id=did, x=s.x, y=s.y, z=s.z, yaw=s.yaw)
                        for did, s in zip(active_ids, shifted_slots)
                    )
                    total_cost = 0.0
            else:
                self._targets = tuple(
                    FormationTarget(
                        drone_id=did,
                        x=cx + zero_slots[self._slot_indices[did]].x,
                        y=cy + zero_slots[self._slot_indices[did]].y,
                        z=zero_slots[self._slot_indices[did]].z,
                        yaw=zero_slots[self._slot_indices[did]].yaw,
                    )
                    for did in active_ids
                    if did in self._slot_indices and self._slot_indices[did] < len(zero_slots)
                )
                total_cost = 0.0

        self._assigned_signature = sig
        self._dirty = False
        self._last_published_center = (cx, cy)
        if need_reassign:
            self.get_logger().info(
                f"ASSIGNMENT preset={preset} hungarian={use_hungarian} "
                f"center=({cx:.2f}, {cy:.2f}) assigned={len(self._targets)}/{self.n_drones} "
                f"live={len(live_positions)} lost={list(snapshot.lost_ids)} cost={total_cost:.3f}m "
                f"targets={[(t.drone_id, round(t.x, 2), round(t.y, 2)) for t in self._targets]}"
            )
        self._publish_formation(preset)

    def _publish_periodic(self) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        snapshot = self.health_monitor.evaluate(now_mono, now_wall)
        self._last_health_snapshot = snapshot
        preset, *_ = self._config()
        self._publish_formation(preset)
        self._publish_health(snapshot, now_wall)
        self._publish_safety(self._last_safety_report, now_wall)
        if self._last_leader_step is not None:
            self._publish_mission_status(self._last_leader_step, now_wall)
        self.fault_stats_publisher.publish(String(data=json.dumps(self.fault_injector.stats_dict())))

    def _publish_mission_status(self, step: LeaderStep, now_wall: float) -> None:
        center_latlon = None
        goal_latlon = None
        world_origin_dict = None
        drone_latlons: dict[str, list[float]] = {}
        if self.geo_ref is not None:
            world_origin_dict = {
                "lat0_deg": self.geo_ref.lat0_deg,
                "lon0_deg": self.geo_ref.lon0_deg,
                "alt0_m": self.geo_ref.alt0_m,
            }
            clat, clon, _ = self.geo_ref.world_enu_to_latlon(step.center_xy[0], step.center_xy[1], 0.0)
            center_latlon = [clat, clon]
            if step.goal_xy is not None:
                glat, glon, _ = self.geo_ref.world_enu_to_latlon(step.goal_xy[0], step.goal_xy[1], 0.0)
                goal_latlon = [glat, glon]
            if self._last_health_snapshot is not None:
                for did, pos in sorted(self._last_health_snapshot.healthy_positions.items()):
                    dlat, dlon, dalt = self.geo_ref.world_enu_to_latlon(*pos)
                    drone_latlons[str(did)] = [dlat, dlon, round(dalt, 3)]

        payload = {
            "wall_time_s": now_wall,
            "state": step.state,
            "reason": step.reason,
            "center_world_enu": [round(step.center_xy[0], 4), round(step.center_xy[1], 4)],
            "goal_world_enu": [round(step.goal_xy[0], 4), round(step.goal_xy[1], 4)] if step.goal_xy else None,
            "center_latlon": center_latlon,
            "goal_latlon": goal_latlon,
            "world_geo_origin": world_origin_dict,
            "drone_latlons": drone_latlons,
            "geofence_radius_m": self.geofence.radius_m,
            "stale_timeout_s": self.mission_stale_timeout_s,
            "speed_mps": round(step.speed_mps, 4),
            "dist_remaining_m": round(step.dist_remaining_m, 4),
            "speed_scale": round(step.speed_scale, 4),
            "max_drone_error_m": round(self._last_max_drone_error_m, 4) if self._last_max_drone_error_m is not None else None,
            "error_pause_elapsed_s": round(step.error_pause_elapsed_s, 3),
        }
        self.mission_status_publisher.publish(String(data=json.dumps(payload)))

    def _publish_safety(self, report: SafetyTickReport, now_wall: float) -> None:
        payload = self.safety_monitor.to_payload(report, now_wall)
        self.safety_publisher.publish(String(data=json.dumps(payload)))

    def _publish_health(self, snapshot: HealthSnapshot, now_wall: float) -> None:
        payload = {
            "wall_time_s": now_wall,
            "stale_timeout_s": self.health_monitor.stale_timeout_s,
            "healthy_ids": list(snapshot.healthy_ids),
            "lost_ids": list(snapshot.lost_ids),
            "active_for_assignment_ids": list(snapshot.active_for_assignment_ids),
            "states": {str(k): v for k, v in snapshot.states.items()},
            "recent_events": self._recent_events[-10:],
        }
        self.health_publisher.publish(String(data=json.dumps(payload)))

    def _publish_formation(self, preset: str) -> None:
        message = DesiredFormation()
        message.formation_type = formation_type_code(preset)
        message.targets = [
            DesiredDronePose(
                drone_id=target.drone_id,
                x=target.x,
                y=target.y,
                z=target.z,
                yaw=target.yaw,
            )
            for target in self._targets
        ]
        self.publisher.publish(message)


def main() -> None:
    """Start the master formation publisher."""
    rclpy.init()
    node = MasterNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
