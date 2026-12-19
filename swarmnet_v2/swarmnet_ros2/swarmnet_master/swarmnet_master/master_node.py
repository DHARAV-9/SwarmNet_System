"""Master formation node with Hungarian presets and telemetry-staleness rebalance."""

from __future__ import annotations

import json
import math
from math import isfinite
from pathlib import Path
import time

from geometry_msgs.msg import Twist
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
from swarmnet_master.corridor import (
    CorridorConfig,
    CorridorController,
    DEFAULT_CORRIDOR_HYSTERESIS_M,
    DEFAULT_CORRIDOR_LOOKAHEAD_M,
    DEFAULT_MIN_SINGLE_FILE_M,
    DEFAULT_SQUEEZE_SPEED_SCALE,
)
from swarmnet_master.formation import (
    DEFAULT_ALTITUDE_M,
    DEFAULT_GRID_WIDTH,
    DEFAULT_SPACING_M,
    FormationSlot,
    FormationTarget,
    MIN_SPACING_M,
    SPACING_CHANGE_SPEED_SCALE,
    formation_type_code,
    lead_follower_slots,
    normalize_preset,
    preset_slots,
    step_spacing_ramp,
)
from swarmnet_master.geo import WorldGeoReference, format_geodesic_readout
from swarmnet_master.health_monitor import HealthMonitor, HealthSnapshot
from swarmnet_master.lead_drone import (
    DroneCommandPose,
    LEAD_STATE_GOAL,
    LEAD_STATE_STALE,
    LEAD_STATE_TELEOP,
    LeadDroneConfig,
    LeadDroneController,
    LeadTickOutput,
)
from swarmnet_master.mission_guard import (
    WORLD_GROUND_HALF_EXTENT_M,
    GeofenceConfig,
    check_geofence,
    check_geofence_change,
    check_relocation_allowed,
    check_route_geofence,
    world_ground_warning_for_circle,
)
from swarmnet_master.nofly_planner import (
    DEFAULT_NOFLY_MARGIN_M,
    InflatedNoFlyZone,
    MAX_TOTAL_OBSTACLES,
    NoFlyZone,
    VIRTUAL_NOFLY_NOTE,
    check_nofly_zones_definition,
    check_spacing_change,
    formation_bounding_radius_m,
    inflate_zones,
    parse_nofly_zones_json,
    plan_around_nofly_zones,
)
from swarmnet_master.osm_buildings import (
    BuildingLoadResult,
    OSM_ODBL_ATTRIBUTION,
    deserialize_buildings_payload,
    evaluate_building_policy,
)
from swarmnet_master.routing import validate_fleet_size
from swarmnet_master.safety import (
    DEFAULT_HIT_COLLISION_DIST_M,
    DEFAULT_HIT_DRONE_RADIUS_M,
    HitObstacle,
    SafetyMonitor,
    SafetyTickReport,
    VIRTUAL_HIT_NOTE,
    VirtualHitDetector,
)
from swarmnet_master.virtual_leader import (
    LeaderStep,
    STATE_PAUSED_CORRIDOR,
    VirtualLeader,
    VirtualLeaderConfig,
)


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
        self.declare_parameter("target_speed_mps", -1.0)
        self.declare_parameter("leader_max_speed_mps", 1.5)
        self.declare_parameter("recommended_safe_max_speed_mps", 1.5)
        self.declare_parameter(
            "recommended_safe_max_speed_label",
            "measured 2026-12-19 (N=5, 2.0 m grid, 57.1 m 90+135 deg cornered route)",
        )
        self.declare_parameter("leader_max_accel_mps2", 0.75)
        self.declare_parameter("leader_max_lateral_accel_mps2", 0.5)
        self.declare_parameter("leader_corner_fillet_m", 3.0)
        self.declare_parameter("goal_tolerance_m", 0.30)
        self.declare_parameter("error_slowdown_m", 1.0)
        self.declare_parameter("error_pause_m", 2.5)
        self.declare_parameter("pause_timeout_s", 10.0)
        self.declare_parameter("geofence_radius_m", 150.0)
        self.declare_parameter("geofence_min_altitude_m", 1.0)
        self.declare_parameter("geofence_max_altitude_m", 30.0)
        self.declare_parameter("geofence_center_lat", float("nan"))
        self.declare_parameter("geofence_center_lon", float("nan"))
        self.declare_parameter("nofly_zones_json", "[]")
        self.declare_parameter("nofly_safety_margin_m", DEFAULT_NOFLY_MARGIN_M)
        self.declare_parameter("allow_building_fly_over", False)
        self.declare_parameter("osm_buildings_json", "")
        self.declare_parameter("osm_buildings_enabled", False)
        self.declare_parameter("corridor_aware", True)
        self.declare_parameter("corridor_min_single_file_m", DEFAULT_MIN_SINGLE_FILE_M)
        self.declare_parameter("corridor_squeeze_speed_scale", DEFAULT_SQUEEZE_SPEED_SCALE)
        self.declare_parameter("corridor_action_json", "")
        self.declare_parameter("hit_drone_radius_m", DEFAULT_HIT_DRONE_RADIUS_M)
        self.declare_parameter("hit_collision_distance_m", DEFAULT_HIT_COLLISION_DIST_M)
        self.declare_parameter("virtual_hit_action_json", "")
        self.declare_parameter("arrival_action_json", "")
        self.declare_parameter("mission_stale_timeout_s", 1.5)
        self.declare_parameter("geo_ref_drone_id", 1)
        self.declare_parameter("geo_ref_origin_world_enu", [0.0, 0.0, 0.0])
        self.declare_parameter("follower_params_file", "")
        self.declare_parameter("lead_drone_id", 0)
        self.declare_parameter("lead_max_speed_mps", 1.5)
        self.declare_parameter("lead_max_accel_mps2", 0.4)
        self.declare_parameter("lead_deadman_timeout_s", 0.50)
        self.declare_parameter("lead_filter_alpha_pos", 0.70)
        self.declare_parameter("lead_filter_alpha_vel", 0.65)
        self.declare_parameter("lead_cmd_leash_m", 0.35)
        self.declare_parameter("lead_follower_brake_start_m", 2.0)
        self.declare_parameter("lead_follower_brake_stop_m", 1.4)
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
        self.hit_detector = VirtualHitDetector(
            drone_radius_m=float(self.get_parameter("hit_drone_radius_m").value),
            collision_distance_m=float(self.get_parameter("hit_collision_distance_m").value),
        )
        self.corridor_controller = CorridorController(
            CorridorConfig(
                enabled=bool(self.get_parameter("corridor_aware").value),
                min_single_file_m=float(self.get_parameter("corridor_min_single_file_m").value),
                squeeze_speed_scale=float(self.get_parameter("corridor_squeeze_speed_scale").value),
            ),
            active_preset=str(self.get_parameter("formation_preset").value),
            active_spacing_m=float(self.get_parameter("spacing_m").value),
        )
        hard_cap_spd = float(self.get_parameter("max_speed_mps").value)
        raw_tgt_spd = float(self.get_parameter("target_speed_mps").value)
        init_leader_spd = float(self.get_parameter("leader_max_speed_mps").value)
        init_tgt_spd = init_leader_spd if raw_tgt_spd < 0.0 else raw_tgt_spd
        init_tgt_spd = min(hard_cap_spd, max(0.0, init_tgt_spd))
        self.virtual_leader = VirtualLeader(
            VirtualLeaderConfig(
                max_speed_mps=hard_cap_spd,
                max_accel_mps2=float(self.get_parameter("leader_max_accel_mps2").value),
                max_lateral_accel_mps2=float(self.get_parameter("leader_max_lateral_accel_mps2").value),
                corner_fillet_m=float(self.get_parameter("leader_corner_fillet_m").value),
                goal_tolerance_m=float(self.get_parameter("goal_tolerance_m").value),
                error_slowdown_m=float(self.get_parameter("error_slowdown_m").value),
                error_pause_m=float(self.get_parameter("error_pause_m").value),
                pause_timeout_s=float(self.get_parameter("pause_timeout_s").value),
            )
        )
        self.virtual_leader.set_target_speed(init_tgt_spd, hard_cap_mps=hard_cap_spd)
        self.geofence = GeofenceConfig(
            radius_m=float(self.get_parameter("geofence_radius_m").value),
            min_altitude_m=float(self.get_parameter("geofence_min_altitude_m").value),
            max_altitude_m=float(self.get_parameter("geofence_max_altitude_m").value),
        )
        init_fence_lat = float(self.get_parameter("geofence_center_lat").value)
        init_fence_lon = float(self.get_parameter("geofence_center_lon").value)
        self._pending_geofence_latlon: tuple[float, float] | None = (
            (init_fence_lat, init_fence_lon)
            if isfinite(init_fence_lat) and isfinite(init_fence_lon)
            else None
        )
        self._geofence_world_warning: str | None = world_ground_warning_for_circle(
            self.geofence.center_x_m, self.geofence.center_y_m, self.geofence.radius_m
        )
        self.nofly_safety_margin_m = float(self.get_parameter("nofly_safety_margin_m").value)
        self.nofly_zones: tuple[NoFlyZone, ...] = ()
        self.inflated_nofly_zones: tuple[InflatedNoFlyZone, ...] = ()
        self._pending_nofly_json: str | None = None
        init_nf = str(self.get_parameter("nofly_zones_json").value or "").strip()
        if init_nf and init_nf != "[]":
            self._pending_nofly_json = init_nf
        self.allow_building_fly_over = bool(self.get_parameter("allow_building_fly_over").value)
        self._building_load_result: BuildingLoadResult | None = None
        self._building_policy: dict | None = None
        init_bldg = str(self.get_parameter("osm_buildings_json").value or "").strip()
        if init_bldg:
            res_b = deserialize_buildings_payload(init_bldg)
            self._building_load_result = res_b
            self._building_policy = self._compute_building_policy(
                res_b,
                altitude_m=float(self.get_parameter("altitude_m").value),
                allow_fly_over=self.allow_building_fly_over,
                margin_m=self.nofly_safety_margin_m,
            )
        self.mission_stale_timeout_s = float(self.get_parameter("mission_stale_timeout_s").value)
        init_lead_tgt = (
            min(hard_cap_spd, max(0.0, float(self.get_parameter("lead_max_speed_mps").value)))
            if raw_tgt_spd < 0.0
            else init_tgt_spd
        )
        self.lead_drone = LeadDroneController(
            LeadDroneConfig(
                max_speed_mps=hard_cap_spd,
                max_accel_mps2=float(self.get_parameter("lead_max_accel_mps2").value),
                goal_tolerance_m=float(self.get_parameter("goal_tolerance_m").value),
                deadman_timeout_s=float(self.get_parameter("lead_deadman_timeout_s").value),
                geofence_radius_m=self.geofence.radius_m,
                geofence_center_x_m=self.geofence.center_x_m,
                geofence_center_y_m=self.geofence.center_y_m,
                filter_alpha_pos=float(self.get_parameter("lead_filter_alpha_pos").value),
                filter_alpha_vel=float(self.get_parameter("lead_filter_alpha_vel").value),
                cmd_leash_m=float(self.get_parameter("lead_cmd_leash_m").value),
                follower_brake_start_m=float(self.get_parameter("lead_follower_brake_start_m").value),
                follower_brake_stop_m=float(self.get_parameter("lead_follower_brake_stop_m").value),
            )
        )
        self.lead_drone.set_target_speed(init_lead_tgt, hard_cap_mps=hard_cap_spd)
        self._target_speed_mps: float = init_tgt_spd
        self.geo_ref_drone_id = int(self.get_parameter("geo_ref_drone_id").value)
        self.geo_ref_origin_world_enu = self._load_geo_ref_origin()
        self.geo_ref: WorldGeoReference | None = None

        self._targets: tuple[FormationTarget, ...] = ()
        self._lead_commands: tuple[DroneCommandPose, ...] = ()
        self._slot_indices: dict[int, int] = {}
        self._assigned_signature: tuple | None = None
        self._mission_assign_epoch: int = 0
        self._last_goal_seq: int = int(self.get_parameter("mission_goal_seq").value)
        self._last_published_center: tuple[float, float] = (0.0, 0.0)
        self._last_published_heading: float = 0.0
        self._last_published_spacing: float = float(self.get_parameter("spacing_m").value)
        self._active_mission_polyline_xy: tuple[tuple[float, float], ...] = ()
        self._effective_preset: str = str(self.get_parameter("formation_preset").value)
        self._effective_spacing_m: float = float(self.get_parameter("spacing_m").value)
        self._ramped_spacing_m: float = float(self.get_parameter("spacing_m").value)
        self._spacing_changing: bool = False
        self._effective_heading_rad: float = 0.0
        self._last_tick_mono: float = time.monotonic()
        self._last_health_signature: tuple | None = None
        self._last_safety_report = SafetyTickReport((), None, None, None, None)
        self._last_leader_step: LeaderStep | None = None
        self._last_lead_tick: LeadTickOutput | None = None
        self._last_max_drone_error_m: float | None = None
        self._last_health_snapshot: HealthSnapshot | None = None
        self._lead_reject_reason: str | None = None
        self._arrival_home_xy: tuple[float, float] = (0.0, 0.0)
        self._arrival_prompt_pending: bool = False
        self._arrival_seq: int = 0
        self._arrival_chained_count: int = 0
        self._arrival_return_in_progress: bool = False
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
        self.create_subscription(String, "/swarm/route", self._on_geo_route, 10)
        self.create_subscription(String, "/swarm/nofly", self._on_nofly_msg, qos)
        self.create_subscription(String, "/swarm/arrival_action", self._on_arrival_action_msg, 10)
        self.create_subscription(String, "/swarm/virtual_hit_action", self._on_virtual_hit_action_msg, 10)
        self.create_subscription(Twist, "/swarm/lead_teleop", self._on_lead_teleop, 10)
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
        if self._pending_geofence_latlon is not None:
            plat, plon = self._pending_geofence_latlon
            self._pending_geofence_latlon = None
            cx, cy, _ = self.geo_ref.latlon_to_world_enu(plat, plon, None)
            cand = GeofenceConfig(
                radius_m=self.geofence.radius_m,
                min_altitude_m=self.geofence.min_altitude_m,
                max_altitude_m=self.geofence.max_altitude_m,
                center_x_m=cx,
                center_y_m=cy,
            )
            snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
            ok, reason, warn = check_geofence_change(
                cand,
                {did: (p[0], p[1]) for did, p in snap.healthy_positions.items()},
                self._current_slot_targets_xy(),
                mission_active=False,
            )
            if ok:
                self.geofence = cand
                self._geofence_world_warning = warn
                self.lead_drone.update_geofence(center_x_m=cx, center_y_m=cy, radius_m=cand.radius_m)
            else:
                self.get_logger().warning(f"Ignoring startup geofence_center_lat/lon: {reason}")
        if self._pending_nofly_json is not None:
            raw_nf = self._pending_nofly_json
            self._pending_nofly_json = None
            try:
                cand_nf, cand_inf = self._validate_candidate_nofly(raw_nf, margin_m=self.nofly_safety_margin_m)
                self.nofly_zones = cand_nf
                self.inflated_nofly_zones = cand_inf
            except (RuntimeError, ValueError) as exc:
                self.get_logger().warning(f"Ignoring startup nofly_zones_json: {exc}")
        if self._last_leader_step is not None or self._last_lead_tick is not None:
            self._emit_status_now()

    def _on_geo_goal(self, msg: NavSatFix) -> None:
        if self.geo_ref is None:
            if self.lead_drone.lead_drone_id is not None:
                self._lead_reject_reason = "PX4 HomePosition not received yet"
            else:
                self.virtual_leader.reject_goal("PX4 HomePosition not received yet")
            self._emit_status_now()
            return
        if not (isfinite(msg.latitude) and isfinite(msg.longitude)):
            if self.lead_drone.lead_drone_id is not None:
                self._lead_reject_reason = "Non-finite /swarm/goal latitude/longitude"
            else:
                self.virtual_leader.reject_goal("Non-finite /swarm/goal latitude/longitude")
            self._emit_status_now()
            return
        gx, gy, _ = self.geo_ref.latlon_to_world_enu(msg.latitude, msg.longitude, None)
        self.get_logger().info(
            f"MISSION_GOAL_GEO lat={msg.latitude:.7f} lon={msg.longitude:.7f} -> world=({gx:.2f}, {gy:.2f})"
        )
        self._start_world_goal(gx, gy, goal_latlon=(float(msg.latitude), float(msg.longitude)))

    def _on_geo_route(self, msg: String) -> None:
        if self.geo_ref is None:
            if self.lead_drone.lead_drone_id is not None:
                self._lead_reject_reason = "PX4 HomePosition not received yet"
            else:
                self.virtual_leader.reject_goal("PX4 HomePosition not received yet")
            self._emit_status_now()
            return
        try:
            payload = json.loads(msg.data)
            raw_wps = payload.get("waypoints") if isinstance(payload, dict) else None
            if not isinstance(raw_wps, list) or not raw_wps:
                raise ValueError("waypoints must be a non-empty list")
            waypoints_xy: list[tuple[float, float]] = []
            waypoints_latlon: list[tuple[float, float]] = []
            for idx, wp in enumerate(raw_wps):
                if not isinstance(wp, dict) or "lat" not in wp or "lon" not in wp:
                    raise ValueError(f"waypoint {idx + 1} requires lat and lon")
                lat = float(wp["lat"])
                lon = float(wp["lon"])
                if not (isfinite(lat) and -90.0 <= lat <= 90.0 and isfinite(lon) and -180.0 <= lon <= 180.0):
                    raise ValueError(f"waypoint {idx + 1} lat/lon out of bounds")
                wx, wy, _ = self.geo_ref.latlon_to_world_enu(lat, lon, None)
                waypoints_xy.append((wx, wy))
                waypoints_latlon.append((lat, lon))
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.virtual_leader.reject_goal(f"Invalid /swarm/route: {exc}")
            self._emit_status_now()
            return

        self.get_logger().info(
            f"MISSION_ROUTE_GEO count={len(waypoints_xy)} first=({waypoints_xy[0][0]:.2f}, {waypoints_xy[0][1]:.2f})"
        )
        self._start_world_route(waypoints_xy, waypoints_latlon=waypoints_latlon)

    def _on_lead_teleop(self, msg: Twist) -> None:
        if self.lead_drone.lead_drone_id is None:
            self.get_logger().warning("Ignoring /swarm/lead_teleop: no lead drone selected")
            return
        now_mono = time.monotonic()
        stale_reason = self.health_monitor.drone_stale_reason(
            self.lead_drone.lead_drone_id,
            now_mono,
            self.mission_stale_timeout_s,
        )
        if stale_reason is not None:
            self.lead_drone.freeze_stale(stale_reason)
            self._emit_status_now()
            return
        self._lead_reject_reason = None
        ok, reason = self.lead_drone.set_teleop(
            float(msg.linear.x),
            float(msg.linear.y),
            now_mono=now_mono,
        )
        if not ok:
            self.get_logger().warning(f"LEAD_TELEOP_REJECTED {reason}")

    def _handle_cancel(self, reason: str) -> str:
        if self.lead_drone.lead_drone_id is not None:
            self._lead_reject_reason = None
            self.lead_drone.cancel(reason)
            self._emit_status_now()
            self.get_logger().info(f"LEAD_DRONE_CANCEL state={self.lead_drone.state} reason={reason}")
            return self.lead_drone.state
        self._arrival_prompt_pending = False
        self._arrival_return_in_progress = False
        self._active_mission_polyline_xy = ()
        preset_u, _gw, spacing_u, *_ = self._config()
        self.corridor_controller.reset_for_new_mission(preset_u, spacing_u)
        self._effective_preset = preset_u
        self._dirty = True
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

    def _current_mission_active(self) -> tuple[bool, str]:
        if self.lead_drone.lead_drone_id is not None:
            if self.lead_drone.state in (LEAD_STATE_GOAL, LEAD_STATE_TELEOP) or self.lead_drone.goal_xy is not None:
                return True, f"lead drone {self.lead_drone.lead_drone_id} {self.lead_drone.state}"
            return False, ""
        if self.virtual_leader.active:
            return True, f"virtual leader {self.virtual_leader.state}"
        return False, ""

    def _current_slot_targets_xy(self) -> dict[int, tuple[float, float]]:
        if self._targets:
            return {t.drone_id: (float(t.x), float(t.y)) for t in self._targets}
        preset, grid_width, spacing_m, altitude_m, _use_h, _reb = self._config()
        cx, cy = (
            (self.lead_drone.filtered_pos[0], self.lead_drone.filtered_pos[1])
            if self.lead_drone.lead_drone_id is not None
            else (self.virtual_leader.center_x, self.virtual_leader.center_y)
        )
        slots = preset_slots(
            preset,
            self.n_drones,
            spacing_m=spacing_m,
            altitude_m=altitude_m,
            grid_width=grid_width,
            center_x=cx,
            center_y=cy,
        )
        return {idx + 1: (float(s.x), float(s.y)) for idx, s in enumerate(slots)}

    def _validate_candidate_spacing(
        self,
        *,
        spacing_m: float,
        preset: str,
        grid_width: int,
        altitude_m: float,
        margin_m: float,
        rebalance_on_loss: bool,
    ) -> None:
        """Ensure candidate spacing >= MIN_SPACING_M and all slots fit within geofence and no-fly zones."""
        if not isfinite(spacing_m) or spacing_m < MIN_SPACING_M:
            raise ValueError(f"spacing_m must be >= {MIN_SPACING_M:.1f} m, got {spacing_m!r}")
        snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
        if self.lead_drone.lead_drone_id is not None:
            lead_id = self.lead_drone.lead_drone_id
            active_count = (
                len(set(snap.active_for_assignment_ids) | {lead_id})
                if rebalance_on_loss and snap.active_for_assignment_ids
                else self.n_drones
            )
            l_slot, f_slots = lead_follower_slots(
                preset,
                max(0, active_count - 1),
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(l_slot.x, l_slot.y), *((s.x, s.y) for s in f_slots)]
            center_xy = (self.lead_drone.filtered_pos[0], self.lead_drone.filtered_pos[1])
        else:
            active_count = (
                len(snap.active_for_assignment_ids)
                if rebalance_on_loss and snap.active_for_assignment_ids
                else self.n_drones
            )
            slots = preset_slots(
                preset,
                max(1, active_count),
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
                center_x=0.0,
                center_y=0.0,
                heading_rad=self._effective_heading_rad,
            )
            offsets = [(s.x, s.y) for s in slots]
            center_xy = self.virtual_leader.center_xy

        ok, reason = check_spacing_change(
            spacing_m=spacing_m,
            slot_offsets_xy=offsets,
            altitude_m=altitude_m,
            center_xy=center_xy,
            geofence=self.geofence,
            planning_zones=self._combined_planning_zones(),
            safety_margin_m=margin_m,
            active_goal_xy=self.virtual_leader.goal_xy if self.virtual_leader.active else None,
            route_polyline_xy=self._active_mission_polyline_xy if self.virtual_leader.active else (),
        )
        if not ok:
            raise ValueError(reason)

    def _format_outside_plane_reason(
        self,
        wx: float,
        wy: float,
        *,
        kind: str,
        latlon: tuple[float, float] | None = None,
        base_reason: str = "",
    ) -> str:
        """Replace large flat-plane ENU coordinates with WGS-84 geodesic distance and bearing."""
        half = WORLD_GROUND_HALF_EXTENT_M
        if self.geo_ref is None:
            return base_reason or f"{kind} ({wx:.1f}, {wy:.1f})m is outside active +-{half:.0f}m Gazebo flat ground plane"
        if latlon is None:
            lat, lon, _ = self.geo_ref.world_enu_to_latlon(wx, wy, 0.0)
        else:
            lat, lon = latlon
        readout = format_geodesic_readout(self.geo_ref.lat0_deg, self.geo_ref.lon0_deg, lat, lon)
        if kind == "geofence":
            return (
                f"{readout} from active home is outside the active +-{half:.0f}m Gazebo flat ground plane "
                f"— relocate simulation to move here"
            )
        return f"{kind} at {readout} from active home is outside the active +-{half:.0f}m Gazebo flat ground plane"

    def _validate_candidate_geofence(
        self,
        *,
        values: dict[str, object],
        lat_changed: bool,
        lon_changed: bool,
    ) -> tuple[GeofenceConfig, str | None]:
        cand_r = float(values["geofence_radius_m"])
        center_latlon: tuple[float, float] | None = None
        if lat_changed or lon_changed:
            clat = float(values["geofence_center_lat"])
            clon = float(values["geofence_center_lon"])
            if not isfinite(clat) and not isfinite(clon):
                cand_cx, cand_cy = 0.0, 0.0
            elif not (isfinite(clat) and isfinite(clon)):
                raise ValueError(
                    "Both geofence_center_lat and geofence_center_lon must be finite (or both NaN to reset origin)"
                )
            else:
                if not (-90.0 <= clat <= 90.0 and -180.0 <= clon <= 180.0):
                    raise ValueError(f"geofence center lat/lon out of bounds: ({clat!r}, {clon!r})")
                if self.geo_ref is None:
                    raise ValueError("Cannot set geofence center lat/lon before PX4 HomePosition is received")
                cand_cx, cand_cy, _ = self.geo_ref.latlon_to_world_enu(clat, clon, None)
                center_latlon = (clat, clon)
        else:
            cand_cx = self.geofence.center_x_m
            cand_cy = self.geofence.center_y_m

        cand_fence = GeofenceConfig(
            radius_m=cand_r,
            min_altitude_m=self.geofence.min_altitude_m,
            max_altitude_m=self.geofence.max_altitude_m,
            center_x_m=cand_cx,
            center_y_m=cand_cy,
        )
        snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
        drone_pos_xy = {did: (float(p[0]), float(p[1])) for did, p in snap.healthy_positions.items()}
        mission_active, mission_reason = self._current_mission_active()
        ok, reason, warn = check_geofence_change(
            cand_fence,
            drone_pos_xy,
            self._current_slot_targets_xy(),
            mission_active=mission_active,
            mission_reason=mission_reason,
        )
        if not ok:
            if "exceeds Gazebo ground plane" in reason:
                raise ValueError(
                    self._format_outside_plane_reason(
                        cand_cx,
                        cand_cy,
                        kind="geofence",
                        latlon=center_latlon,
                        base_reason=reason,
                    )
                )
            raise ValueError(reason)
        return cand_fence, warn

    def _current_formation_radius_m(self) -> float:
        preset, grid_width, spacing_m, altitude_m, _uh, _reb = self._config()
        if self.lead_drone.lead_drone_id is not None:
            lead_slot, follower_slots = lead_follower_slots(
                preset,
                self.n_drones - 1,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(lead_slot.x, lead_slot.y), *((s.x, s.y) for s in follower_slots)]
        else:
            slots = preset_slots(
                preset,
                self.n_drones,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(s.x, s.y) for s in slots]
        return formation_bounding_radius_m(offsets)

    def _validate_candidate_nofly(
        self,
        raw_json: str,
        *,
        margin_m: float,
    ) -> tuple[tuple[NoFlyZone, ...], tuple[InflatedNoFlyZone, ...]]:
        if not isfinite(margin_m) or margin_m < 0.0:
            raise ValueError(f"nofly_safety_margin_m must be finite and >= 0, got {margin_m!r}")
        zones = parse_nofly_zones_json(raw_json, geo_ref=self.geo_ref)
        r_form = self._current_formation_radius_m()
        inflation_m = r_form + float(margin_m)
        snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
        drone_pos_xy = {did: (float(p[0]), float(p[1])) for did, p in snap.healthy_positions.items()}
        mission_active, mission_reason = self._current_mission_active()
        ok, reason, inflated = check_nofly_zones_definition(
            zones,
            drone_positions_xy=drone_pos_xy,
            slot_targets_xy=self._current_slot_targets_xy(),
            inflation_m=inflation_m,
            safety_margin_m=float(margin_m),
            mission_active=mission_active,
            mission_reason=mission_reason,
            world_half_extent_m=WORLD_GROUND_HALF_EXTENT_M,
        )
        if not ok:
            raise ValueError(reason)
        return zones, inflated

    def _compute_building_policy(
        self,
        res: BuildingLoadResult | None,
        *,
        altitude_m: float,
        allow_fly_over: bool,
        margin_m: float,
    ) -> dict | None:
        if res is None or res.source == "off":
            return None
        r_form = self._current_formation_radius_m()
        return evaluate_building_policy(
            res.buildings,
            drone_altitude_m=float(altitude_m),
            allow_fly_over=bool(allow_fly_over),
            inflation_m=r_form + float(margin_m),
            geo_ref=self.geo_ref,
        )

    def _validate_candidate_buildings(
        self,
        raw_json: str,
        *,
        altitude_m: float,
        allow_fly_over: bool,
        margin_m: float,
        res_override: BuildingLoadResult | None = None,
    ) -> tuple[BuildingLoadResult | None, dict | None]:
        if res_override is None:
            txt = str(raw_json or "").strip()
            if not txt:
                return None, None
            res = deserialize_buildings_payload(txt)
        else:
            res = res_override
        if res.source == "off":
            return None, None
        pol = evaluate_building_policy(
            res.buildings,
            drone_altitude_m=float(altitude_m),
            allow_fly_over=bool(allow_fly_over),
            inflation_m=self._current_formation_radius_m() + float(margin_m),
            geo_ref=self.geo_ref,
        )
        blocking = pol["blocking_zones"]
        if blocking:
            snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
            drone_pos_xy = {did: (float(p[0]), float(p[1])) for did, p in snap.healthy_positions.items()}
            mission_active, mission_reason = self._current_mission_active()
            ok, reason, _ = check_nofly_zones_definition(
                blocking,
                drone_positions_xy=drone_pos_xy,
                slot_targets_xy=self._current_slot_targets_xy(),
                inflation_m=self._current_formation_radius_m() + float(margin_m),
                safety_margin_m=float(margin_m),
                mission_active=mission_active,
                mission_reason=mission_reason,
                world_half_extent_m=WORLD_GROUND_HALF_EXTENT_M,
                max_zones=MAX_TOTAL_OBSTACLES,
            )
            if not ok:
                raise ValueError(reason.replace("no-fly zone", "building obstacle"))
        return res, pol

    def _combined_planning_zones(self) -> tuple[NoFlyZone, ...]:
        b_zones = tuple((self._building_policy or {}).get("blocking_zones") or ())
        return self.nofly_zones + b_zones

    def _on_nofly_msg(self, msg: String) -> None:
        try:
            zones, inflated = self._validate_candidate_nofly(msg.data, margin_m=self.nofly_safety_margin_m)
        except (RuntimeError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"NOFLY_TOPIC_REJECTED: {exc}")
            return
        self.nofly_zones = zones
        self.inflated_nofly_zones = inflated
        self.get_logger().info(
            f"NOFLY_ZONES_UPDATED count={len(zones)} r_form={self._current_formation_radius_m():.2f}m margin={self.nofly_safety_margin_m:.2f}m"
        )
        self._emit_status_now()

    def _parse_and_validate_arrival_action(self, raw_json: str) -> str:
        txt = str(raw_json or "").strip()
        if not txt:
            raise ValueError("arrival_action_json must not be empty")
        data = json.loads(txt)
        if not isinstance(data, dict):
            raise ValueError("arrival action payload must be a JSON object")
        action = str(data.get("action") or "").strip().lower()
        if action not in ("add_waypoint", "return_home", "finish"):
            raise ValueError(f"Unsupported arrival action {action!r}; expected add_waypoint, return_home, or finish")
        if self.lead_drone.lead_drone_id is not None:
            raise ValueError("Arrival actions apply only in waypoint mode (Clear Lead first)")
        if self.virtual_leader.active:
            raise ValueError(f"Cannot run arrival action '{action}' while virtual leader is {self.virtual_leader.state}")
        if action == "return_home":
            hx, hy = self._arrival_home_xy
            preset, grid_width, spacing_m, altitude_m, _uh, _reb = self._config()
            slots = preset_slots(
                preset,
                self.n_drones,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(s.x, s.y) for s in slots]
            ok_fence, reason_fence = check_geofence((hx, hy), offsets, altitude_m, self.geofence)
            if not ok_fence:
                raise ValueError(f"Return home blocked by geofence: {reason_fence}")
            planning_zones = self._combined_planning_zones()
            if planning_zones:
                r_form = formation_bounding_radius_m(offsets)
                nf_plan = plan_around_nofly_zones(
                    (self.virtual_leader.center_x, self.virtual_leader.center_y),
                    [(hx, hy)],
                    planning_zones,
                    formation_radius_m=r_form,
                    safety_margin_m=self.nofly_safety_margin_m,
                    geofence=self.geofence,
                    corridor_aware=self.corridor_controller.config.enabled,
                    min_single_file_m=self.corridor_controller.config.min_single_file_m,
                )
                if not nf_plan.ok:
                    raise ValueError(f"Return home blocked by virtual no-fly zone: {nf_plan.reason}")
            stale = self.health_monitor.first_stale_drone(time.monotonic(), self.mission_stale_timeout_s)
            if stale is not None:
                raise ValueError(f"Cannot return home: {stale[1]}")
        return action

    def _execute_arrival_action(self, action: str) -> None:
        now_mono = time.monotonic()
        now_wall = time.time()
        if action == "add_waypoint":
            self._arrival_prompt_pending = False
            self.virtual_leader.prepare_chain("holding at arrived point — add chained waypoint(s) to continue")
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, now_wall)
            self.get_logger().info(f"ARRIVAL_ACTION action=add_waypoint center=({self.virtual_leader.center_x:.2f}, {self.virtual_leader.center_y:.2f})")
            return
        if action == "return_home":
            hx, hy = self._arrival_home_xy
            self.get_logger().info(f"ARRIVAL_ACTION action=return_home target=({hx:.2f}, {hy:.2f})")
            self._start_world_goal(hx, hy, is_return_home=True)
            return
        if action == "finish":
            self._arrival_prompt_pending = False
            self._arrival_return_in_progress = False
            self._arrival_chained_count = 0
            self.virtual_leader.finish("mission finished; holding position")
            self._arrival_home_xy = self.virtual_leader.center_xy
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, now_wall)
            self.get_logger().info(f"ARRIVAL_ACTION action=finish center=({self.virtual_leader.center_x:.2f}, {self.virtual_leader.center_y:.2f})")

    def _on_arrival_action_msg(self, msg: String) -> None:
        try:
            action = self._parse_and_validate_arrival_action(msg.data)
            self._execute_arrival_action(action)
        except (ValueError, TypeError, RuntimeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"ARRIVAL_ACTION_REJECTED: {exc}")

    def _parse_virtual_hit_action(self, raw_json: str) -> dict:
        txt = str(raw_json or "").strip()
        if not txt:
            raise ValueError("virtual_hit_action_json must not be empty")
        data = json.loads(txt)
        if not isinstance(data, dict):
            raise ValueError("virtual_hit_action payload must be a JSON object")
        action = str(data.get("action") or "").strip().lower()
        if action not in ("demo_hit", "clear_hits"):
            raise ValueError(f"Unsupported virtual hit action {action!r}; expected demo_hit or clear_hits")
        did = int(data.get("drone_id", 2 if self.n_drones >= 2 else 1))
        if not (1 <= did <= self.n_drones):
            raise ValueError(f"drone_id must be in [1, {self.n_drones}], got {did}")
        return {
            "action": action,
            "drone_id": did,
            "target_type": str(data.get("target_type") or "building"),
            "target_label": str(data.get("target_label") or "Demo Building"),
        }

    def _execute_virtual_hit_action(self, parsed: dict) -> None:
        now_wall = time.time()
        action = parsed["action"]
        if action == "clear_hits":
            self.hit_detector.clear_hits()
            self.get_logger().info("VIRTUAL_HITS_CLEARED (virtual only — nothing physical happens in Gazebo)")
        elif action == "demo_hit":
            did = int(parsed["drone_id"])
            snap = self._last_health_snapshot
            pos = (snap.healthy_positions.get(did) if snap is not None else None) or (
                self.virtual_leader.center_x,
                self.virtual_leader.center_y,
                2.5,
            )
            ev = self.hit_detector.trigger_demo_hit(
                drone_id=did,
                target_type=parsed["target_type"],
                target_label=parsed["target_label"],
                position_xy=(pos[0], pos[1]),
                wall_time_s=now_wall,
            )
            self.get_logger().warning(f"VIRTUAL_HIT_DEMO seq={ev.hit_seq} {ev.message} ({VIRTUAL_HIT_NOTE})")
        self._publish_safety(self._last_safety_report, now_wall)
        self._emit_status_now()

    def _on_virtual_hit_action_msg(self, msg: String) -> None:
        try:
            parsed = self._parse_virtual_hit_action(msg.data)
            self._execute_virtual_hit_action(parsed)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"VIRTUAL_HIT_ACTION_REJECTED: {exc}")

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
            "target_speed_mps": self._target_speed_mps,
            "leader_max_speed_mps": float(self.get_parameter("leader_max_speed_mps").value),
            "lead_max_speed_mps": float(self.get_parameter("lead_max_speed_mps").value),
            "recommended_safe_max_speed_mps": float(self.get_parameter("recommended_safe_max_speed_mps").value),
            "recommended_safe_max_speed_label": str(self.get_parameter("recommended_safe_max_speed_label").value),
            "hit_drone_radius_m": float(self.get_parameter("hit_drone_radius_m").value),
            "hit_collision_distance_m": float(self.get_parameter("hit_collision_distance_m").value),
            "virtual_hit_action_json": str(self.get_parameter("virtual_hit_action_json").value),
            "geofence_radius_m": float(self.get_parameter("geofence_radius_m").value),
            "geofence_center_lat": float(self.get_parameter("geofence_center_lat").value),
            "geofence_center_lon": float(self.get_parameter("geofence_center_lon").value),
            "nofly_zones_json": str(self.get_parameter("nofly_zones_json").value),
            "nofly_safety_margin_m": float(self.get_parameter("nofly_safety_margin_m").value),
            "allow_building_fly_over": bool(self.get_parameter("allow_building_fly_over").value),
            "osm_buildings_json": str(self.get_parameter("osm_buildings_json").value),
            "corridor_aware": bool(self.get_parameter("corridor_aware").value),
            "corridor_min_single_file_m": float(self.get_parameter("corridor_min_single_file_m").value),
            "corridor_squeeze_speed_scale": float(self.get_parameter("corridor_squeeze_speed_scale").value),
            "corridor_action_json": str(self.get_parameter("corridor_action_json").value),
            "arrival_action_json": str(self.get_parameter("arrival_action_json").value),
            "mission_goal_x": float(self.get_parameter("mission_goal_x").value),
            "mission_goal_y": float(self.get_parameter("mission_goal_y").value),
            "mission_goal_seq": int(self.get_parameter("mission_goal_seq").value),
            "lead_drone_id": int(self.get_parameter("lead_drone_id").value),
        }
        topology_keys = {"formation_preset", "grid_width", "altitude_m", "use_hungarian", "rebalance_on_loss"}
        formation_keys = topology_keys | {"spacing_m"}
        geofence_keys = {"geofence_radius_m", "geofence_center_lat", "geofence_center_lon"}
        nofly_keys = {"nofly_zones_json", "nofly_safety_margin_m"}
        building_keys = {"osm_buildings_json", "allow_building_fly_over", "altitude_m"}
        corridor_keys = {"corridor_aware", "corridor_min_single_file_m", "corridor_squeeze_speed_scale"}
        formation_changed = False
        topology_changed = False
        spacing_param_seen = False
        geofence_changed = False
        nofly_changed = False
        buildings_changed = False
        osm_json_seen = False
        corridor_changed = False
        corridor_action_seen = False
        arrival_action_seen = False
        hit_action_seen = False
        hit_limits_seen = False
        lat_changed = False
        lon_changed = False
        lead_param_seen = False
        speed_param_seen = False
        hard_cap_seen = False
        rec_safe_seen = False
        seen_speed_value: float | None = None
        for p in params:
            if p.name in values:
                values[p.name] = p.value
            if p.name in ("target_speed_mps", "leader_max_speed_mps", "lead_max_speed_mps"):
                speed_param_seen = True
                seen_speed_value = float(p.value)
            if p.name == "max_speed_mps":
                hard_cap_seen = True
            if p.name in ("recommended_safe_max_speed_mps", "recommended_safe_max_speed_label"):
                rec_safe_seen = True
            if p.name in topology_keys:
                topology_changed = True
            if p.name == "spacing_m":
                spacing_param_seen = True
            if p.name in formation_keys:
                formation_changed = True
            if p.name in geofence_keys:
                geofence_changed = True
            if p.name in nofly_keys:
                nofly_changed = True
            if p.name in building_keys or p.name == "nofly_safety_margin_m":
                buildings_changed = True
            if p.name == "osm_buildings_json":
                osm_json_seen = True
            if p.name in corridor_keys:
                corridor_changed = True
            if p.name == "corridor_action_json":
                corridor_action_seen = True
            if p.name == "arrival_action_json":
                arrival_action_seen = True
            if p.name == "virtual_hit_action_json":
                hit_action_seen = True
            if p.name in ("hit_drone_radius_m", "hit_collision_distance_m"):
                hit_limits_seen = True
            if p.name == "geofence_center_lat":
                lat_changed = True
            if p.name == "geofence_center_lon":
                lon_changed = True
            if p.name == "lead_drone_id":
                lead_param_seen = True
        cand_fence: GeofenceConfig | None = None
        cand_fence_warn: str | None = None
        cand_nofly: tuple[tuple[NoFlyZone, ...], tuple[InflatedNoFlyZone, ...]] | None = None
        cand_buildings_set = False
        cand_building_res: BuildingLoadResult | None = None
        cand_building_pol: dict | None = None
        cand_arrival_action: str | None = None
        cand_hit_action: dict | None = None
        cand_corridor_cfg: CorridorConfig | None = None
        cand_corridor_action: str | None = None
        try:
            normalize_preset(str(values["formation_preset"]))
            gw = int(values["grid_width"])
            sp = float(values["spacing_m"])
            alt = float(values["altitude_m"])
            gx = float(values["mission_goal_x"])
            gy = float(values["mission_goal_y"])
            gseq = int(values["mission_goal_seq"])
            new_lead_id = int(values["lead_drone_id"])
            if gw < 1 or not isfinite(sp) or sp <= 0 or not isfinite(alt) or alt <= 0:
                raise ValueError("grid_width, spacing_m, and altitude_m must be finite and positive")
            if spacing_param_seen:
                self._validate_candidate_spacing(
                    spacing_m=sp,
                    preset=normalize_preset(str(values["formation_preset"])),
                    grid_width=gw,
                    altitude_m=alt,
                    margin_m=float(values["nofly_safety_margin_m"]),
                    rebalance_on_loss=bool(values["rebalance_on_loss"]),
                )
            if not (isfinite(gx) and isfinite(gy)):
                raise ValueError("mission_goal_x and mission_goal_y must be finite")
            if not (0 <= new_lead_id <= self.n_drones):
                raise ValueError(f"lead_drone_id must be in [0, {self.n_drones}], got {new_lead_id}")
            if lead_param_seen and new_lead_id > 0:
                snap = self._last_health_snapshot or self.health_monitor.evaluate(time.monotonic(), time.time())
                stale_reason = self.health_monitor.drone_stale_reason(
                    new_lead_id, time.monotonic(), self.mission_stale_timeout_s
                )
                if stale_reason is not None or new_lead_id not in snap.healthy_positions:
                    raise ValueError(f"Cannot select lead drone {new_lead_id}: {stale_reason or 'no healthy pose'}")
            if geofence_changed:
                cand_fence, cand_fence_warn = self._validate_candidate_geofence(
                    values=values, lat_changed=lat_changed, lon_changed=lon_changed
                )
            if nofly_changed:
                cand_nofly = self._validate_candidate_nofly(
                    str(values["nofly_zones_json"]),
                    margin_m=float(values["nofly_safety_margin_m"]),
                )
            if osm_json_seen:
                cand_building_res, cand_building_pol = self._validate_candidate_buildings(
                    str(values["osm_buildings_json"]),
                    altitude_m=alt,
                    allow_fly_over=bool(values["allow_building_fly_over"]),
                    margin_m=float(values["nofly_safety_margin_m"]),
                )
                cand_buildings_set = True
            elif buildings_changed and self._building_load_result is not None:
                cand_building_res, cand_building_pol = self._validate_candidate_buildings(
                    "",
                    altitude_m=alt,
                    allow_fly_over=bool(values["allow_building_fly_over"]),
                    margin_m=float(values["nofly_safety_margin_m"]),
                    res_override=self._building_load_result,
                )
                cand_buildings_set = True
            if arrival_action_seen:
                cand_arrival_action = self._parse_and_validate_arrival_action(str(values["arrival_action_json"]))
            if hit_action_seen:
                cand_hit_action = self._parse_virtual_hit_action(str(values["virtual_hit_action_json"]))
            if corridor_changed:
                cand_corridor_cfg = CorridorConfig(
                    enabled=bool(values["corridor_aware"]),
                    min_single_file_m=float(values["corridor_min_single_file_m"]),
                    squeeze_speed_scale=float(values["corridor_squeeze_speed_scale"]),
                )
            if corridor_action_seen:
                c_data = json.loads(str(values["corridor_action_json"]) or "{}")
                c_act = str(c_data.get("action") or "").strip().lower()
                if c_act not in ("cancel", "override_continue"):
                    raise ValueError(f"Unsupported corridor_action {c_act!r}; expected cancel or override_continue")
                cand_corridor_action = c_act
            hard_cap_cand = float(values["max_speed_mps"])
            if not isfinite(hard_cap_cand) or hard_cap_cand <= 0.0:
                raise ValueError(f"max_speed_mps hard cap must be finite and positive, got {values['max_speed_mps']!r}")
            cand_target_spd = self._target_speed_mps
            if speed_param_seen and seen_speed_value is not None:
                if not isfinite(seen_speed_value) or seen_speed_value < 0.0 or seen_speed_value > hard_cap_cand + 1e-9:
                    raise ValueError(
                        f"target_speed_mps must be within [0.0, {hard_cap_cand:.2f}] m/s, got {seen_speed_value!r}"
                    )
                cand_target_spd = min(hard_cap_cand, max(0.0, float(seen_speed_value)))
            elif hard_cap_seen:
                cand_target_spd = min(hard_cap_cand, self._target_speed_mps)
            self.safety_monitor.update_limits(
                min_separation_m=float(values["min_separation_m"]),
                max_speed_mps=hard_cap_cand,
            )
            self.hit_detector.update_limits(
                drone_radius_m=float(values["hit_drone_radius_m"]),
                collision_distance_m=float(values["hit_collision_distance_m"]),
            )
        except (TypeError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
            if spacing_param_seen:
                self.get_logger().warning(f"SPACING_UPDATE_REJECTED: {exc}")
            if geofence_changed:
                self.get_logger().warning(f"GEOFENCE_UPDATE_REJECTED: {exc}")
            if nofly_changed:
                self.get_logger().warning(f"NOFLY_UPDATE_REJECTED: {exc}")
            return SetParametersResult(successful=False, reason=str(exc))

        if cand_nofly is not None:
            self.nofly_zones, self.inflated_nofly_zones = cand_nofly
            self.nofly_safety_margin_m = float(values["nofly_safety_margin_m"])
            self.get_logger().info(
                f"NOFLY_ZONES_UPDATED count={len(self.nofly_zones)} margin={self.nofly_safety_margin_m:.2f}m"
            )
            self._emit_status_now()
        self.allow_building_fly_over = bool(values["allow_building_fly_over"])
        if cand_corridor_cfg is not None:
            self.corridor_controller.config = cand_corridor_cfg
            self._emit_status_now()
        if cand_corridor_action is not None:
            if cand_corridor_action == "cancel":
                self._handle_cancel("corridor passage aborted by operator")
            elif cand_corridor_action == "override_continue":
                self.corridor_controller.override_allow_narrow = True
                self.corridor_controller.prompt_pending = False
                self.corridor_controller.prompt_reason = ""
                self._emit_status_now()
        if cand_buildings_set:
            self._building_load_result = cand_building_res
            self._building_policy = cand_building_pol
            self.get_logger().info(
                f"OSM_BUILDINGS_UPDATED enabled={cand_building_pol is not None} "
                f"blocking={cand_building_pol['active_blocking_count'] if cand_building_pol else 0} "
                f"unknown_h={cand_building_pol['unknown_height_count'] if cand_building_pol else 0}"
            )
            self._emit_status_now()
        if cand_fence is not None:
            self.geofence = cand_fence
            self._geofence_world_warning = cand_fence_warn
            self._pending_geofence_latlon = None
            self.lead_drone.update_geofence(
                center_x_m=cand_fence.center_x_m,
                center_y_m=cand_fence.center_y_m,
                radius_m=cand_fence.radius_m,
            )
            self.get_logger().info(
                f"GEOFENCE_UPDATED center=({cand_fence.center_x_m:.2f}, {cand_fence.center_y_m:.2f})m "
                f"radius={cand_fence.radius_m:.2f}m"
            )
            if cand_fence_warn:
                self.get_logger().warning(f"GEOFENCE_WORLD_WARNING: {cand_fence_warn}")
            self._emit_status_now()
        if lead_param_seen:
            self._apply_lead_selection(new_lead_id, float(values["altitude_m"]))
        if cand_arrival_action is not None:
            self._execute_arrival_action(cand_arrival_action)
        if cand_hit_action is not None:
            self._execute_virtual_hit_action(cand_hit_action)
        elif hit_limits_seen:
            self._publish_safety(self._last_safety_report, time.time())
            self._emit_status_now()
        if gseq != self._last_goal_seq:
            self._last_goal_seq = gseq
            self._start_world_goal(float(values["mission_goal_x"]), float(values["mission_goal_y"]))
        if speed_param_seen or hard_cap_seen or rec_safe_seen:
            self._target_speed_mps = cand_target_spd
            self.virtual_leader.set_target_speed(cand_target_spd, hard_cap_mps=hard_cap_cand)
            self.lead_drone.set_target_speed(cand_target_spd, hard_cap_mps=hard_cap_cand)
            self.get_logger().info(
                f"SPEED_LIMIT_UPDATED target={cand_target_spd:.2f}m/s hard_cap={hard_cap_cand:.2f}m/s"
            )
            self._emit_status_now()
        if formation_changed:
            if topology_changed:
                self._dirty = True
            if self.nofly_zones or self._building_load_result is not None:
                new_r = formation_bounding_radius_m([
                    (s.x, s.y)
                    for s in preset_slots(
                        normalize_preset(str(values["formation_preset"])),
                        self.n_drones,
                        spacing_m=float(values["spacing_m"]),
                        altitude_m=float(values["altitude_m"]),
                        grid_width=int(values["grid_width"]),
                        center_x=0.0,
                        center_y=0.0,
                    )
                ])
                if self.nofly_zones:
                    self.inflated_nofly_zones = inflate_zones(self.nofly_zones, new_r + self.nofly_safety_margin_m)
                if self._building_load_result is not None:
                    self._building_policy = self._compute_building_policy(
                        self._building_load_result,
                        altitude_m=float(values["altitude_m"]),
                        allow_fly_over=self.allow_building_fly_over,
                        margin_m=self.nofly_safety_margin_m,
                    )
            self._emit_status_now()
        return SetParametersResult(successful=True)

    def _apply_lead_selection(self, new_lead_id: int, altitude_m: float) -> None:
        self._lead_reject_reason = None
        if new_lead_id == 0:
            if self.lead_drone.lead_drone_id is not None:
                cx, cy = self.lead_drone.filtered_pos[0], self.lead_drone.filtered_pos[1]
                self.lead_drone.clear_lead()
                self._lead_commands = ()
                self._last_lead_tick = None
                self.virtual_leader.center_x = cx
                self.virtual_leader.center_y = cy
                self.virtual_leader.goal_xy = None
                self.virtual_leader.speed_mps = 0.0
                self.virtual_leader.state = "IDLE"
                self.virtual_leader.reason = "returned to waypoint mission mode"
                self._dirty = True
                self._emit_status_now()
                self.get_logger().info("LEAD_DRONE_CLEARED -> waypoint mode")
            return

        now_mono = time.monotonic()
        snap = self._last_health_snapshot or self.health_monitor.evaluate(now_mono, time.time())
        pos = snap.healthy_positions[new_lead_id]
        vel = snap.healthy_velocities.get(new_lead_id, (0.0, 0.0, 0.0))
        if self.virtual_leader.active:
            self.virtual_leader.cancel("switched to lead-drone mode")
        self.lead_drone.select_lead(new_lead_id, measured_pos=pos, measured_vel=vel, altitude_m=altitude_m)
        self._dirty = True
        self.get_logger().info(
            f"LEAD_DRONE_SELECTED lead_drone_id={new_lead_id} at=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})"
        )
        self._on_tick()

    def _record_mission_launch(self, *, is_return_home: bool) -> None:
        preset_u, _gw, spacing_u, *_ = self._config()
        self.corridor_controller.reset_for_new_mission(preset_u, spacing_u)
        self._effective_preset = preset_u
        if is_return_home:
            self._arrival_return_in_progress = True
            self._arrival_prompt_pending = False
            return
        if self.virtual_leader.state == "ARRIVED":
            self._arrival_chained_count += 1
        else:
            self._arrival_home_xy = (self.virtual_leader.center_x, self.virtual_leader.center_y)
            self._arrival_chained_count = 0
        self._arrival_return_in_progress = False
        self._arrival_prompt_pending = False

    def _start_world_goal(
        self,
        goal_x: float,
        goal_y: float,
        *,
        goal_latlon: tuple[float, float] | None = None,
        is_return_home: bool = False,
    ) -> bool:
        now_mono = time.monotonic()
        preset, grid_width, spacing_m, altitude_m, _use_h, _reb = self._config()
        if self.lead_drone.lead_drone_id is not None:
            lead_slot, follower_slots = lead_follower_slots(
                preset,
                self.n_drones - 1,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(lead_slot.x, lead_slot.y), *((s.x, s.y) for s in follower_slots)]
        else:
            slots = preset_slots(
                preset,
                self.n_drones,
                spacing_m=spacing_m,
                altitude_m=altitude_m,
                grid_width=grid_width,
                center_x=0.0,
                center_y=0.0,
            )
            offsets = [(s.x, s.y) for s in slots]

        fence_ok, fence_reason = check_geofence(
            (goal_x, goal_y),
            offsets,
            altitude_m,
            self.geofence,
        )
        if not fence_ok:
            if "exceeds Gazebo ground plane" in fence_reason:
                fence_reason = self._format_outside_plane_reason(
                    goal_x,
                    goal_y,
                    kind="goal",
                    latlon=goal_latlon,
                    base_reason=fence_reason,
                )
            if self.lead_drone.lead_drone_id is not None:
                self._lead_reject_reason = fence_reason
                self._emit_status_now()
            else:
                self.virtual_leader.reject_goal(fence_reason)
                step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
                self._last_leader_step = step
                self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"MISSION_REJECTED_GEOFENCE ({goal_x:.2f}, {goal_y:.2f}): {fence_reason}")
            return False

        nf_detour_wps: tuple[tuple[float, float], ...] | None = None
        planning_zones = self._combined_planning_zones()
        if planning_zones:
            r_form = formation_bounding_radius_m(offsets)
            start_nf = (
                (self.lead_drone.filtered_pos[0], self.lead_drone.filtered_pos[1])
                if self.lead_drone.lead_drone_id is not None
                else (self.virtual_leader.center_x, self.virtual_leader.center_y)
            )
            nf_plan = plan_around_nofly_zones(
                start_nf,
                [(goal_x, goal_y)],
                planning_zones,
                formation_radius_m=r_form,
                safety_margin_m=self.nofly_safety_margin_m,
                geofence=self.geofence,
                corridor_aware=self.corridor_controller.config.enabled,
                min_single_file_m=self.corridor_controller.config.min_single_file_m,
            )
            if not nf_plan.ok:
                if self.lead_drone.lead_drone_id is not None:
                    self._lead_reject_reason = nf_plan.reason
                    self._emit_status_now()
                else:
                    self.virtual_leader.reject_goal(nf_plan.reason)
                    step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
                    self._last_leader_step = step
                    self._publish_mission_status(step, time.time())
                self.get_logger().warning(f"MISSION_REJECTED_NOFLY ({goal_x:.2f}, {goal_y:.2f}): {nf_plan.reason}")
                return False
            if nf_plan.detoured and len(nf_plan.planned_waypoints_xy) > 1:
                if self.lead_drone.lead_drone_id is not None:
                    reason = (
                        f"lead drone single-goal path crosses a virtual no-fly zone; clear lead or use Route Mode "
                        f"({nf_plan.reason})"
                    )
                    self._lead_reject_reason = reason
                    self._emit_status_now()
                    self.get_logger().warning(f"LEAD_REJECTED_NOFLY ({goal_x:.2f}, {goal_y:.2f}): {reason}")
                    return False
                nf_detour_wps = nf_plan.planned_waypoints_xy

        if self.lead_drone.lead_drone_id is not None:
            lead_stale = self.health_monitor.drone_stale_reason(
                self.lead_drone.lead_drone_id,
                now_mono,
                self.mission_stale_timeout_s,
            )
            if lead_stale is not None:
                self.lead_drone.freeze_stale(lead_stale)
                self._emit_status_now()
                self.get_logger().warning(f"LEAD_BLOCKED_STALE {lead_stale}")
                return False
            self._lead_reject_reason = None
            ok, reason = self.lead_drone.set_goal(goal_x, goal_y)
            self._emit_status_now()
            self.get_logger().info(f"LEAD_DRONE_GOAL ({goal_x:.2f}, {goal_y:.2f}) ok={ok} {reason}")
            return ok

        stale = self.health_monitor.first_stale_drone(now_mono, self.mission_stale_timeout_s)
        if stale is not None:
            reason = f"cannot start mission: {stale[1]}"
            self.virtual_leader.halt_stale(reason)
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"MISSION_BLOCKED_STALE {reason}")
            return False

        if nf_detour_wps is not None:
            self._record_mission_launch(is_return_home=is_return_home)
            plan = self.virtual_leader.set_route(list(nf_detour_wps), now_mono=now_mono)
            self._active_mission_polyline_xy = plan.preview_xy
            self._mission_assign_epoch += 1
            self._dirty = True
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            if step.state == "ARRIVED":
                self._arrival_prompt_pending = True
                self._arrival_seq += 1
                self._arrival_return_in_progress = False
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().info(
                f"MISSION_GOAL_NOFLY_DETOUR target=({goal_x:.2f}, {goal_y:.2f}) "
                f"detour_wps={len(plan.waypoints_xy)} dist={plan.total_length_m:.2f}m"
            )
            return True

        self._record_mission_launch(is_return_home=is_return_home)
        start_cxy = self.virtual_leader.center_xy
        self.virtual_leader.set_goal(goal_x, goal_y, now_mono=now_mono)
        self._active_mission_polyline_xy = (start_cxy, (float(goal_x), float(goal_y)))
        self._mission_assign_epoch += 1
        self._dirty = True
        step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
        if step.state == "ARRIVED":
            self._arrival_prompt_pending = True
            self._arrival_seq += 1
            self._arrival_return_in_progress = False
        self._last_leader_step = step
        self._publish_mission_status(step, time.time())
        self.get_logger().info(f"MISSION_GOAL_WORLD target=({goal_x:.2f}, {goal_y:.2f})")
        return True

    def _start_world_route(
        self,
        waypoints_xy: list[tuple[float, float]],
        *,
        waypoints_latlon: list[tuple[float, float]] | None = None,
    ) -> bool:
        now_mono = time.monotonic()
        if self.lead_drone.lead_drone_id is not None:
            reason = "Cannot run fleet waypoint route while Lead Drone mode is active (Clear Lead first)"
            self._lead_reject_reason = reason
            self._emit_status_now()
            self.get_logger().warning(f"ROUTE_REJECTED_LEAD_ACTIVE: {reason}")
            return False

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
        offsets = [(s.x, s.y) for s in slots]
        fence_ok, fence_reason = check_route_geofence(waypoints_xy, offsets, altitude_m, self.geofence)
        if not fence_ok:
            if "exceeds Gazebo ground plane" in fence_reason:
                bad_idx = 0
                for idx, (wx, wy) in enumerate(waypoints_xy):
                    if max(abs(wx), abs(wy)) > WORLD_GROUND_HALF_EXTENT_M or f"waypoint {idx + 1}:" in fence_reason:
                        bad_idx = idx
                        break
                bad_wx, bad_wy = waypoints_xy[bad_idx]
                bad_ll = waypoints_latlon[bad_idx] if waypoints_latlon and bad_idx < len(waypoints_latlon) else None
                fence_reason = self._format_outside_plane_reason(
                    bad_wx,
                    bad_wy,
                    kind=f"waypoint {bad_idx + 1}",
                    latlon=bad_ll,
                    base_reason=fence_reason,
                )
            self.virtual_leader.reject_goal(fence_reason)
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"ROUTE_REJECTED_GEOFENCE: {fence_reason}")
            return False

        planned_wps_xy = list(waypoints_xy)
        planning_zones = self._combined_planning_zones()
        if planning_zones:
            r_form = formation_bounding_radius_m(offsets)
            nf_plan = plan_around_nofly_zones(
                (self.virtual_leader.center_x, self.virtual_leader.center_y),
                waypoints_xy,
                planning_zones,
                formation_radius_m=r_form,
                safety_margin_m=self.nofly_safety_margin_m,
                geofence=self.geofence,
                corridor_aware=self.corridor_controller.config.enabled,
                min_single_file_m=self.corridor_controller.config.min_single_file_m,
            )
            if not nf_plan.ok:
                self.virtual_leader.reject_goal(nf_plan.reason)
                step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
                self._last_leader_step = step
                self._publish_mission_status(step, time.time())
                self.get_logger().warning(f"ROUTE_REJECTED_NOFLY: {nf_plan.reason}")
                return False
            planned_wps_xy = list(nf_plan.planned_waypoints_xy)
            if nf_plan.detoured:
                self.get_logger().info(f"ROUTE_NOFLY_DETOUR: {nf_plan.reason}")

        stale = self.health_monitor.first_stale_drone(now_mono, self.mission_stale_timeout_s)
        if stale is not None:
            reason = f"cannot start route: {stale[1]}"
            self.virtual_leader.halt_stale(reason)
            step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
            self._last_leader_step = step
            self._publish_mission_status(step, time.time())
            self.get_logger().warning(f"ROUTE_BLOCKED_STALE {reason}")
            return False

        self._record_mission_launch(is_return_home=False)
        plan = self.virtual_leader.set_route(planned_wps_xy, now_mono=now_mono)
        self._active_mission_polyline_xy = plan.preview_xy
        self._mission_assign_epoch += 1
        self._dirty = True
        step = self.virtual_leader.step(dt_s=0.0, now_mono=now_mono, max_drone_error_m=self._last_max_drone_error_m)
        if step.state == "ARRIVED":
            self._arrival_prompt_pending = True
            self._arrival_seq += 1
        self._last_leader_step = step
        self._publish_mission_status(step, time.time())
        self.get_logger().info(
            f"MISSION_ROUTE_WORLD points={len(plan.waypoints_xy)} dist={plan.total_length_m:.2f}m "
            f"eta={plan.eta_s:.2f}s min_corner_v={plan.min_corner_speed_mps:.2f}m/s"
        )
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
        hit_obstacles = [
            HitObstacle(
                zone_id=z.zone_id,
                label=z.label or z.zone_id,
                vertices_xy=z.vertices_xy,
                category=(
                    "building"
                    if "building" in (z.zone_id + " " + (z.label or "")).lower()
                    or "osm" in z.zone_id.lower()
                    else "nofly"
                ),
            )
            for z in self.nofly_zones
        ] + list((self._building_policy or {}).get("hit_obstacles") or ())
        new_hits = self.hit_detector.check(snapshot.healthy_positions, hit_obstacles, now_wall)
        for ev in new_hits:
            self.get_logger().warning(f"VIRTUAL_HIT seq={ev.hit_seq} {ev.message} ({VIRTUAL_HIT_NOTE})")
        if safety_report.violations or new_hits:
            self._publish_safety(safety_report, now_wall)
        if new_hits:
            self._emit_status_now()

        max_err = self._max_tracking_error_m(snapshot.healthy_positions)
        self._last_max_drone_error_m = max_err

        if self.lead_drone.lead_drone_id is not None:
            preset, _gw, spacing_m, altitude_m, use_hungarian, rebalance_on_loss = self._config()
            lead_id = self.lead_drone.lead_drone_id
            stale_reason = self.health_monitor.drone_stale_reason(lead_id, now_mono, self.mission_stale_timeout_s)
            if stale_reason is not None and self.lead_drone.state != LEAD_STATE_STALE:
                self.lead_drone.freeze_stale(stale_reason)
                self.get_logger().warning(f"LEAD_DRONE_STALE_FROZEN {stale_reason}")
            if rebalance_on_loss:
                active_ids = tuple(sorted(set(snapshot.active_for_assignment_ids) | {lead_id}))
            else:
                active_ids = tuple(range(1, self.n_drones + 1))

            next_spacing, spacing_changing = step_spacing_ramp(self._ramped_spacing_m, spacing_m, dt_s)
            self._ramped_spacing_m = next_spacing
            self._effective_spacing_m = next_spacing
            self._spacing_changing = spacing_changing
            spacing_spd_scale = SPACING_CHANGE_SPEED_SCALE if spacing_changing else 1.0

            lead_out = self.lead_drone.step(
                dt_s=dt_s,
                now_mono=now_mono,
                preset=preset,
                spacing_m=next_spacing,
                altitude_m=altitude_m,
                active_ids=active_ids,
                live_positions=snapshot.healthy_positions,
                live_velocities=snapshot.healthy_velocities,
                use_hungarian=use_hungarian,
                external_speed_scale=spacing_spd_scale,
            )
            self._last_lead_tick = lead_out
            self._lead_commands = lead_out.targets
            self._targets = tuple(
                FormationTarget(drone_id=c.drone_id, x=c.x, y=c.y, z=c.z, yaw=c.yaw)
                for c in lead_out.targets
            )
            self._publish_formation(preset)
            if lead_out.changed_state or spacing_changing or self.lead_drone.state != LEAD_STATE_STALE:
                self._publish_mission_status(self._last_leader_step, now_wall)
            return

        was_active = self.virtual_leader.active
        if was_active:
            stale = self.health_monitor.first_stale_drone(now_mono, self.mission_stale_timeout_s)
            if stale is not None:
                self.virtual_leader.halt_stale(stale[1])
                self.get_logger().warning(f"MISSION_HALT_STALE {stale[1]}")

        u_preset, u_gw, u_spacing, _u_alt, _u_h, _u_reb = self._config()
        poly_xy = (
            self.virtual_leader._route_plan.preview_xy
            if self.virtual_leader._route_plan is not None
            else self._active_mission_polyline_xy
        )
        eff_preset, target_eff_spacing, corr_heading, corr_spd_scale, corr_pause_reason = self.corridor_controller.evaluate(
            user_preset=u_preset,
            user_spacing_m=u_spacing,
            n_drones=self.n_drones,
            grid_width=u_gw,
            center_xy=self.virtual_leader.center_xy,
            polyline_xy=poly_xy,
            zones=self._combined_planning_zones(),
            positions_xy={did: (p[0], p[1]) for did, p in snapshot.healthy_positions.items()},
            now_mono=now_mono,
            mission_active=self.virtual_leader.active,
        )
        next_spacing, spacing_changing = step_spacing_ramp(self._ramped_spacing_m, target_eff_spacing, dt_s)
        self._spacing_changing = spacing_changing
        if eff_preset != self._effective_preset or abs(next_spacing - self._effective_spacing_m) > 1e-4:
            if eff_preset != self._effective_preset:
                self._dirty = True
                self.get_logger().info(
                    f"CORRIDOR_FORMATION mode={self.corridor_controller.active_mode} "
                    f"preset={self._effective_preset}->{eff_preset} spacing={next_spacing:.2f}m "
                    f"width={self.corridor_controller.last_measured_width_m} spd_scale={corr_spd_scale:.2f}"
                )
        self._effective_preset = eff_preset
        self._effective_spacing_m = next_spacing
        self._ramped_spacing_m = next_spacing
        self._effective_heading_rad = corr_heading

        spacing_spd_scale = SPACING_CHANGE_SPEED_SCALE if spacing_changing else 1.0
        leader_step = self.virtual_leader.step(
            dt_s=dt_s,
            now_mono=now_mono,
            max_drone_error_m=max_err,
            external_speed_scale=min(corr_spd_scale, spacing_spd_scale),
            corridor_pause_reason=corr_pause_reason,
        )
        self._last_leader_step = leader_step
        if leader_step.changed_state:
            if leader_step.state == "ARRIVED":
                self._arrival_prompt_pending = True
                self._arrival_seq += 1
                self._arrival_return_in_progress = False
            elif leader_step.state in ("CANCELLED", "PAUSED_STALE", "HALTED_ERROR_TIMEOUT"):
                self._arrival_prompt_pending = False
                self._arrival_return_in_progress = False
            self.get_logger().info(
                f"MISSION_STATE state={leader_step.state} center=({leader_step.center_xy[0]:.2f}, {leader_step.center_xy[1]:.2f}) "
                f"reason={leader_step.reason}"
            )
            self._publish_mission_status(leader_step, now_wall)
        elif was_active or spacing_changing:
            self._publish_mission_status(leader_step, now_wall)

        self._lead_commands = ()
        self._recompute_and_publish(snapshot, leader_step)

    def _recompute_and_publish(self, snapshot: HealthSnapshot, leader_step: LeaderStep) -> None:
        user_preset, grid_width, _user_spacing_m, altitude_m, use_hungarian, rebalance_on_loss = self._config()
        preset = self._effective_preset if self.virtual_leader.active else user_preset
        spacing_m = self._ramped_spacing_m
        heading_rad = self._effective_heading_rad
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
            altitude_m,
            use_hungarian,
            rebalance_on_loss,
            fleet_key,
            self._mission_assign_epoch,
        )
        need_reassign = self._dirty or sig != self._assigned_signature
        center_moved = math.hypot(cx - self._last_published_center[0], cy - self._last_published_center[1]) > 1e-4
        heading_moved = preset == "column" and abs(heading_rad - self._last_published_heading) > 0.03
        spacing_moved = abs(spacing_m - self._last_published_spacing) > 1e-4
        if not need_reassign and not center_moved and not heading_moved and not spacing_moved:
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
                heading_rad=heading_rad,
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
        self._last_published_heading = heading_rad
        self._last_published_spacing = spacing_m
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
        eff_p = self._effective_preset if self.virtual_leader.active else preset
        self._publish_formation(eff_p)
        self._publish_health(snapshot, now_wall)
        self._publish_safety(self._last_safety_report, now_wall)
        if self._last_leader_step is not None or self._last_lead_tick is not None:
            self._publish_mission_status(self._last_leader_step, now_wall)
        self.fault_stats_publisher.publish(String(data=json.dumps(self.fault_injector.stats_dict())))

    def _emit_status_now(self) -> None:
        self._publish_mission_status(self._last_leader_step, time.time())

    def _publish_mission_status(self, step: LeaderStep | None, now_wall: float) -> None:
        in_lead_mode = self.lead_drone.lead_drone_id is not None
        lt = self._last_lead_tick
        if in_lead_mode:
            active_state = (
                "REJECTED_GEOFENCE"
                if self._lead_reject_reason is not None and self.lead_drone.state != LEAD_STATE_STALE
                else self.lead_drone.state
            )
            active_reason = self._lead_reject_reason or self.lead_drone.reason
            center_xy = (self.lead_drone.filtered_pos[0], self.lead_drone.filtered_pos[1])
            goal_xy = self.lead_drone.goal_xy
            speed_mps = lt.speed_mps if lt is not None else 0.0
            dist_rem = lt.dist_remaining_m if lt is not None else 0.0
            speed_scale = 1.0
            pause_elapsed = 0.0
        else:
            if step is None:
                return
            active_state = step.state
            active_reason = step.reason
            center_xy = step.center_xy
            goal_xy = step.goal_xy
            speed_mps = step.speed_mps
            dist_rem = step.dist_remaining_m
            speed_scale = step.speed_scale
            pause_elapsed = step.error_pause_elapsed_s

        center_latlon = None
        goal_latlon = None
        route_waypoints_latlon: list[list[float]] = []
        route_path_latlon: list[list[float]] = []
        geofence_center_latlon = None
        world_origin_dict = None
        world_ground_bounds_latlon = None
        drone_latlons: dict[str, list[float]] = {}
        route_wps_xy = () if in_lead_mode or step is None else step.route_waypoints_xy
        route_path_xy = () if in_lead_mode or step is None else step.route_path_xy
        route_wp_idx = 0 if in_lead_mode or step is None else step.route_waypoint_index
        route_eta_rem = 0.0 if in_lead_mode or step is None else step.route_eta_remaining_s
        route_corner_v = None if in_lead_mode or step is None else step.route_corner_speed_limit_mps

        if self.geo_ref is not None:
            world_origin_dict = {
                "lat0_deg": self.geo_ref.lat0_deg,
                "lon0_deg": self.geo_ref.lon0_deg,
                "alt0_m": self.geo_ref.alt0_m,
            }
            clat, clon, _ = self.geo_ref.world_enu_to_latlon(center_xy[0], center_xy[1], 0.0)
            center_latlon = [clat, clon]
            fclat, fclon, _ = self.geo_ref.world_enu_to_latlon(
                self.geofence.center_x_m, self.geofence.center_y_m, 0.0
            )
            geofence_center_latlon = [fclat, fclon]
            sw_lat, sw_lon, _ = self.geo_ref.world_enu_to_latlon(
                -WORLD_GROUND_HALF_EXTENT_M, -WORLD_GROUND_HALF_EXTENT_M, 0.0
            )
            ne_lat, ne_lon, _ = self.geo_ref.world_enu_to_latlon(
                WORLD_GROUND_HALF_EXTENT_M, WORLD_GROUND_HALF_EXTENT_M, 0.0
            )
            world_ground_bounds_latlon = [[sw_lat, sw_lon], [ne_lat, ne_lon]]
            if goal_xy is not None:
                glat, glon, _ = self.geo_ref.world_enu_to_latlon(goal_xy[0], goal_xy[1], 0.0)
                goal_latlon = [glat, glon]
            for wx, wy in route_wps_xy:
                wlat, wlon, _ = self.geo_ref.world_enu_to_latlon(wx, wy, 0.0)
                route_waypoints_latlon.append([wlat, wlon])
            for px, py in route_path_xy:
                plat, plon, _ = self.geo_ref.world_enu_to_latlon(px, py, 0.0)
                route_path_latlon.append([plat, plon])
            if self._last_health_snapshot is not None:
                for did, pos in sorted(self._last_health_snapshot.healthy_positions.items()):
                    dlat, dlon, dalt = self.geo_ref.world_enu_to_latlon(*pos)
                    drone_latlons[str(did)] = [dlat, dlon, round(dalt, 3)]

        nofly_payload_list: list[dict] = []
        r_form_nf = self._current_formation_radius_m()
        inf_nf = r_form_nf + self.nofly_safety_margin_m
        active_inf = self.inflated_nofly_zones or inflate_zones(self.nofly_zones, inf_nf)
        for iz in active_inf:
            entry = {
                "id": iz.zone.zone_id,
                "label": iz.zone.label or iz.zone.zone_id,
                "vertices_enu": [[round(x, 3), round(y, 3)] for x, y in iz.zone.vertices_xy],
                "inflated_enu": [[round(x, 3), round(y, 3)] for x, y in iz.inflated_xy],
                "inflation_m": round(iz.inflation_m, 3),
                "polygon_latlon": [],
                "inflated_latlon": [],
            }
            if self.geo_ref is not None:
                entry["polygon_latlon"] = [
                    [round(self.geo_ref.world_enu_to_latlon(vx, vy, 0.0)[0], 8), round(self.geo_ref.world_enu_to_latlon(vx, vy, 0.0)[1], 8)]
                    for vx, vy in iz.zone.vertices_xy
                ]
                entry["inflated_latlon"] = [
                    [round(self.geo_ref.world_enu_to_latlon(vx, vy, 0.0)[0], 8), round(self.geo_ref.world_enu_to_latlon(vx, vy, 0.0)[1], 8)]
                    for vx, vy in iz.inflated_xy
                ]
            nofly_payload_list.append(entry)

        preset_name, gw_val, spacing_val, alt_val, _uh, _reb = self._config()
        vcfg = self.virtual_leader.config
        mission_active, mission_reason = self._current_mission_active()
        max_speed = (
            self._last_safety_report.max_observed_speed_mps
            if self._last_safety_report is not None
            else None
        )
        relocate_ok, relocate_reason = check_relocation_allowed(
            mission_active=mission_active,
            mission_reason=mission_reason,
            max_drone_speed_mps=max_speed,
        )
        mission_home_latlon = None
        if self.geo_ref is not None:
            mhlat, mhlon, _ = self.geo_ref.world_enu_to_latlon(self._arrival_home_xy[0], self._arrival_home_xy[1], 0.0)
            mission_home_latlon = [mhlat, mhlon]
        snap_h = self._last_health_snapshot
        actual_speeds = (
            [math.hypot(float(v[0]), float(v[1])) for v in snap_h.healthy_velocities.values()]
            if snap_h is not None and snap_h.healthy_velocities
            else []
        )
        actual_fleet_speed = (sum(actual_speeds) / len(actual_speeds)) if actual_speeds else 0.0
        actual_max_speed = max(actual_speeds) if actual_speeds else 0.0
        rec_safe_speed = float(self.get_parameter("recommended_safe_max_speed_mps").value)
        rec_safe_label = str(self.get_parameter("recommended_safe_max_speed_label").value)
        payload = {
            "wall_time_s": now_wall,
            "mission_active": bool(mission_active),
            "arrival_prompt_pending": bool(self._arrival_prompt_pending and not in_lead_mode and active_state == "ARRIVED"),
            "arrival_seq": int(self._arrival_seq),
            "arrival_chained_count": int(self._arrival_chained_count),
            "arrival_at_home": bool(
                math.hypot(center_xy[0] - self._arrival_home_xy[0], center_xy[1] - self._arrival_home_xy[1]) <= 0.6
            ),
            "mission_home_enu": [round(self._arrival_home_xy[0], 4), round(self._arrival_home_xy[1], 4)],
            "mission_home_latlon": mission_home_latlon,
            "relocate_allowed": bool(relocate_ok),
            "relocate_blocked_reason": "" if relocate_ok else relocate_reason,
            "flat_ground_note": (
                f"Gazebo uses a flat local ground plane (+-{WORLD_GROUND_HALF_EXTENT_M:.0f}m) centered at active home."
            ),
            "control_mode": "lead_drone" if in_lead_mode else "waypoint",
            "lead_drone_id": self.lead_drone.lead_drone_id,
            "lead_drone_state": self.lead_drone.state if in_lead_mode else None,
            "lead_commanded_enu": [round(self.lead_drone.cmd_x, 4), round(self.lead_drone.cmd_y, 4)] if in_lead_mode else None,
            "lead_filtered_pos": [round(v, 4) for v in self.lead_drone.filtered_pos] if in_lead_mode else None,
            "lead_filtered_vel": [round(v, 4) for v in self.lead_drone.filtered_vel] if in_lead_mode else None,
            "state": active_state,
            "reason": active_reason,
            "center_world_enu": [round(center_xy[0], 4), round(center_xy[1], 4)],
            "goal_world_enu": [round(goal_xy[0], 4), round(goal_xy[1], 4)] if goal_xy else None,
            "center_latlon": center_latlon,
            "goal_latlon": goal_latlon,
            "world_geo_origin": world_origin_dict,
            "world_ground_half_extent_m": WORLD_GROUND_HALF_EXTENT_M,
            "world_ground_bounds_latlon": world_ground_bounds_latlon,
            "drone_latlons": drone_latlons,
            "geofence_radius_m": self.geofence.radius_m,
            "geofence_center_enu": [round(self.geofence.center_x_m, 4), round(self.geofence.center_y_m, 4)],
            "geofence_center_latlon": geofence_center_latlon,
            "geofence_world_warning": self._geofence_world_warning,
            "nofly_zones": nofly_payload_list,
            "nofly_count": len(nofly_payload_list),
            "nofly_formation_radius_m": round(r_form_nf, 3),
            "nofly_safety_margin_m": round(self.nofly_safety_margin_m, 3),
            "nofly_inflation_radius_m": round(inf_nf, 3),
            "nofly_note": VIRTUAL_NOFLY_NOTE,
            "buildings": self._buildings_status_dict(alt_val),
            "corridor": self.corridor_controller.to_payload(),
            "formation_preset": preset_name,
            "effective_preset": self._effective_preset if self.virtual_leader.active else preset_name,
            "effective_spacing_m": round(self._ramped_spacing_m, 3),
            "spacing_ramping": bool(self._spacing_changing),
            "spacing_speed_scale": SPACING_CHANGE_SPEED_SCALE if self._spacing_changing else 1.0,
            "formation_grid_width": gw_val,
            "formation_spacing_m": round(spacing_val, 3),
            "formation_altitude_m": alt_val,
            "leader_max_speed_mps": round(self._target_speed_mps, 3),
            "target_speed_mps": round(self._target_speed_mps, 3),
            "speed_hard_cap_mps": round(float(self.safety_monitor.max_speed_mps), 3),
            "recommended_safe_max_speed_mps": round(rec_safe_speed, 3),
            "recommended_safe_max_speed_label": rec_safe_label,
            "actual_fleet_speed_mps": round(actual_fleet_speed, 4),
            "actual_max_drone_speed_mps": round(actual_max_speed, 4),
            "leader_max_accel_mps2": vcfg.max_accel_mps2,
            "leader_max_lateral_accel_mps2": vcfg.max_lateral_accel_mps2,
            "leader_corner_fillet_m": vcfg.corner_fillet_m,
            "route_waypoints_latlon": route_waypoints_latlon,
            "route_path_latlon": route_path_latlon,
            "route_waypoint_index": route_wp_idx,
            "route_total_waypoints": len(route_wps_xy),
            "route_eta_remaining_s": round(route_eta_rem, 2),
            "route_corner_speed_limit_mps": round(route_corner_v, 3) if route_corner_v is not None else None,
            "stale_timeout_s": self.mission_stale_timeout_s,
            "speed_mps": round(speed_mps, 4),
            "dist_remaining_m": round(dist_rem, 4),
            "speed_scale": round(speed_scale, 4),
            "max_drone_error_m": round(self._last_max_drone_error_m, 4) if self._last_max_drone_error_m is not None else None,
            "error_pause_elapsed_s": round(pause_elapsed, 3),
            "virtual_hits": self._enrich_virtual_hits_latlon(self.hit_detector.to_payload()),
        }
        self.mission_status_publisher.publish(String(data=json.dumps(payload)))

    def _buildings_status_dict(self, altitude_m: float) -> dict:
        res = self._building_load_result
        pol = self._building_policy
        if res is not None and pol is not None:
            return {
                "enabled": True,
                "source": res.source,
                "fallback_reason": res.fallback_reason,
                "attribution": res.attribution,
                "cache_path": res.cache_path,
                "allow_fly_over": bool(pol["allow_fly_over"]),
                "drone_altitude_m": float(pol["drone_altitude_m"]),
                "total_buildings": int(pol["total_buildings"]),
                "known_height_count": int(pol["known_height_count"]),
                "unknown_height_count": int(pol["unknown_height_count"]),
                "active_blocking_count": int(pol["active_blocking_count"]),
                "fly_over_count": int(pol["fly_over_count"]),
                "fly_under_count": int(pol["fly_under_count"]),
                "flight_mode_summary": str(pol["flight_mode_summary"]),
                "items": list(pol["ui_items"]),
            }
        return {
            "enabled": False,
            "source": "off",
            "fallback_reason": "",
            "attribution": OSM_ODBL_ATTRIBUTION,
            "cache_path": None,
            "allow_fly_over": bool(self.allow_building_fly_over),
            "drone_altitude_m": round(float(altitude_m), 2),
            "total_buildings": 0,
            "known_height_count": 0,
            "unknown_height_count": 0,
            "active_blocking_count": 0,
            "fly_over_count": 0,
            "fly_under_count": 0,
            "flight_mode_summary": "Buildings OFF (click Load Buildings to query OSM / cache)",
            "items": [],
        }

    def _enrich_virtual_hits_latlon(self, hits_payload: dict) -> dict:
        if self.geo_ref is None:
            return hits_payload
        out = dict(hits_payload)
        crashed_out: dict[str, dict] = {}
        for k, item in (hits_payload.get("crashed_drones") or {}).items():
            c = dict(item)
            pxy = c.get("position_xy")
            if isinstance(pxy, list) and len(pxy) == 2:
                la, lo, _ = self.geo_ref.world_enu_to_latlon(float(pxy[0]), float(pxy[1]), 0.0)
                c["latlon"] = [round(la, 8), round(lo, 8)]
            crashed_out[k] = c
        recent_out: list[dict] = []
        for item in (hits_payload.get("recent_hits") or []):
            r = dict(item)
            pxy = r.get("position_xy")
            if isinstance(pxy, list) and len(pxy) == 2:
                la, lo, _ = self.geo_ref.world_enu_to_latlon(float(pxy[0]), float(pxy[1]), 0.0)
                r["latlon"] = [round(la, 8), round(lo, 8)]
            recent_out.append(r)
        out["crashed_drones"] = crashed_out
        out["recent_hits"] = recent_out
        return out

    def _publish_safety(self, report: SafetyTickReport, now_wall: float) -> None:
        payload = self.safety_monitor.to_payload(report, now_wall)
        payload["virtual_hits"] = self._enrich_virtual_hits_latlon(self.hit_detector.to_payload())
        self.safety_publisher.publish(String(data=json.dumps(payload)))

    def _publish_health(self, snapshot: HealthSnapshot, now_wall: float) -> None:
        snap_h = self._last_health_snapshot
        actual_speeds = (
            [math.hypot(float(v[0]), float(v[1])) for v in snap_h.healthy_velocities.values()]
            if snap_h is not None and snap_h.healthy_velocities
            else []
        )
        actual_fleet_speed = (sum(actual_speeds) / len(actual_speeds)) if actual_speeds else 0.0
        actual_max_speed = max(actual_speeds) if actual_speeds else 0.0
        rec_safe_speed = float(self.get_parameter("recommended_safe_max_speed_mps").value)
        rec_safe_label = str(self.get_parameter("recommended_safe_max_speed_label").value)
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
        if self._lead_commands:
            message.targets = [
                DesiredDronePose(
                    drone_id=c.drone_id,
                    x=c.x,
                    y=c.y,
                    z=c.z,
                    yaw=c.yaw,
                    vx=c.vx,
                    vy=c.vy,
                    vz=c.vz,
                    velocity_ff=c.velocity_ff,
                )
                for c in self._lead_commands
            ]
        else:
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
