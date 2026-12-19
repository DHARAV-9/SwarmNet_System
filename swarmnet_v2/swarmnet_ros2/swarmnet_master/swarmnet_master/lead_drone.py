"""Pure-Python lead-drone filtering, click-to-go/teleop kinematics, and role-swap safety."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
from math import hypot, isfinite, sqrt

from swarmnet_master.assignment import assign_hungarian
from swarmnet_master.formation import FormationSlot, lead_follower_slots

Vector3 = tuple[float, float, float]

LEAD_STATE_IDLE = "IDLE"
LEAD_STATE_HOLD = "LEAD_HOLD"
LEAD_STATE_GOAL = "LEAD_MOVING_TO_GOAL"
LEAD_STATE_TELEOP = "LEAD_TELEOP"
LEAD_STATE_TELEOP_DEADMAN = "LEAD_DEADMAN_STOPPED"
LEAD_STATE_STALE = "LEAD_STALE_FROZEN"
LEAD_STATE_REJECTED_GEOFENCE = "LEAD_REJECTED_GEOFENCE"


@dataclass(frozen=True)
class LeadDroneConfig:
    """Kinematic limits, filtering gains, and safety thresholds for lead-drone control."""

    max_speed_mps: float = 1.5
    max_accel_mps2: float = 0.4
    goal_tolerance_m: float = 0.30
    deadman_timeout_s: float = 0.50
    geofence_radius_m: float = 150.0
    geofence_center_x_m: float = 0.0
    geofence_center_y_m: float = 0.0
    filter_alpha_pos: float = 0.70
    filter_alpha_vel: float = 0.65
    ff_deadband_mps: float = 0.03
    max_ff_speed_mps: float = 2.0
    cmd_leash_m: float | None = 0.35
    follower_brake_start_m: float = 2.0
    follower_brake_stop_m: float = 1.4
    transit_clearance_m: float = 1.6
    transit_altitude_lift_m: float = 1.6
    transit_climb_gate_m: float = 1.15
    transit_stagger_m: float = 0.50
    transit_settle_xy_m: float = 0.55

    def __post_init__(self) -> None:
        if not isfinite(self.max_speed_mps) or self.max_speed_mps <= 0.0:
            raise ValueError("max_speed_mps must be finite and positive")
        if not isfinite(self.max_accel_mps2) or self.max_accel_mps2 <= 0.0:
            raise ValueError("max_accel_mps2 must be finite and positive")
        if not isfinite(self.deadman_timeout_s) or self.deadman_timeout_s <= 0.0:
            raise ValueError("deadman_timeout_s must be finite and positive")
        if not isfinite(self.geofence_radius_m) or self.geofence_radius_m <= 0.0:
            raise ValueError("geofence_radius_m must be finite and positive")
        if not (isfinite(self.geofence_center_x_m) and isfinite(self.geofence_center_y_m)):
            raise ValueError("geofence_center_x_m and geofence_center_y_m must be finite")
        if not (0.0 < self.filter_alpha_pos <= 1.0 and 0.0 < self.filter_alpha_vel <= 1.0):
            raise ValueError("filter alphas must be in (0, 1]")
        if self.cmd_leash_m is not None and (not isfinite(self.cmd_leash_m) or self.cmd_leash_m <= 0.0):
            raise ValueError("cmd_leash_m must be None or finite positive")


@dataclass(frozen=True)
class DroneCommandPose:
    """Single target command (position + velocity feed-forward) for one vehicle."""

    drone_id: int
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    vz: float
    velocity_ff: bool


@dataclass(frozen=True)
class LeadTickOutput:
    """Snapshot computed at one tick when lead-drone mode is active."""

    lead_drone_id: int
    state: str
    reason: str
    commanded_xy: tuple[float, float]
    goal_xy: tuple[float, float] | None
    filtered_pos: Vector3
    filtered_vel: Vector3
    speed_mps: float
    dist_remaining_m: float
    targets: tuple[DroneCommandPose, ...]
    changed_state: bool


def _segment_point_distance_2d(
    ax: float, ay: float, bx: float, by: float, px: float, py: float
) -> float:
    dx, dy = bx - ax, by - ay
    seg_len2 = dx * dx + dy * dy
    if seg_len2 <= 1e-9:
        return hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg_len2))
    return hypot(px - (ax + t * dx), py - (ay + t * dy))


class LeadDroneController:
    """Manage lead drone selection, filtered follower assignment, click-to-go, teleop deadman, and stale freeze."""

    def __init__(self, config: LeadDroneConfig | None = None) -> None:
        self.config = config or LeadDroneConfig()
        self.target_speed_mps: float = float(self.config.max_speed_mps)
        self.lead_drone_id: int | None = None
        self.state: str = LEAD_STATE_IDLE
        self.reason: str = "no lead drone selected"

        self.cmd_x: float = 0.0
        self.cmd_y: float = 0.0
        self.cmd_z: float = 2.5
        self.cmd_vx: float = 0.0
        self.cmd_vy: float = 0.0

        self.goal_xy: tuple[float, float] | None = None
        self.teleop_target_vxy: tuple[float, float] = (0.0, 0.0)
        self.teleop_received_mono: float | None = None

        self.filtered_pos: Vector3 = (0.0, 0.0, 2.5)
        self.filtered_vel: Vector3 = (0.0, 0.0, 0.0)
        self._has_filtered_sample: bool = False

        # Preserve follower slot assignment across steady/moving lead frames unless lead/preset/health changes
        self._follower_slot_indices: dict[int, int] = {}
        self._assignment_sig: tuple | None = None
        self._topology_sig: tuple | None = None
        self._lifted_followers: dict[int, tuple[float, float, float]] = {}
        self._role_epoch: int = 0

    def set_target_speed(self, speed_mps: float, *, hard_cap_mps: float | None = None) -> float:
        """Set commanded lead speed in [0.0, hard_cap] for click-to-go and teleop."""
        cap = self.config.max_speed_mps if hard_cap_mps is None else float(hard_cap_mps)
        if not isfinite(cap) or cap <= 0.0:
            raise ValueError(f"hard_cap_mps must be finite and positive, got {cap!r}")
        spd = float(speed_mps)
        if not isfinite(spd) or spd < 0.0 or spd > cap + 1e-9:
            raise ValueError(f"lead target_speed_mps must be in [0.0, {cap:.2f}], got {speed_mps!r}")
        if abs(cap - self.config.max_speed_mps) > 1e-9:
            self.config = replace(self.config, max_speed_mps=cap)
        self.target_speed_mps = min(cap, max(0.0, spd))
        # Clamp any live teleop vector smoothly down if slider dropped below current teleop magnitude
        cur_tspd = hypot(self.teleop_target_vxy[0], self.teleop_target_vxy[1])
        if cur_tspd > self.target_speed_mps and cur_tspd > 1e-9:
            scale = self.target_speed_mps / cur_tspd
            self.teleop_target_vxy = (self.teleop_target_vxy[0] * scale, self.teleop_target_vxy[1] * scale)
        return self.target_speed_mps

    def update_geofence(self, *, center_x_m: float, center_y_m: float, radius_m: float) -> None:
        """Update the runtime cylindrical geofence used for lead teleop and click-to-go clamping."""
        self.config = replace(
            self.config,
            geofence_center_x_m=float(center_x_m),
            geofence_center_y_m=float(center_y_m),
            geofence_radius_m=float(radius_m),
        )

    def clear_lead(self) -> None:
        """Disable lead-drone mode cleanly."""
        self.lead_drone_id = None
        self.goal_xy = None
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.teleop_target_vxy = (0.0, 0.0)
        self.teleop_received_mono = None
        self._has_filtered_sample = False
        self._follower_slot_indices = {}
        self._assignment_sig = None
        self._topology_sig = None
        self._lifted_followers.clear()
        self.state = LEAD_STATE_IDLE
        self.reason = "lead-drone mode inactive"

    def select_lead(
        self,
        drone_id: int,
        *,
        measured_pos: Vector3,
        measured_vel: Vector3 = (0.0, 0.0, 0.0),
        altitude_m: float,
    ) -> None:
        """Reserve formation center for drone_id and hold smoothly at its measured spot."""
        if drone_id < 1:
            raise ValueError(f"lead drone_id must be >= 1, got {drone_id!r}")
        if not all(map(isfinite, measured_pos)):
            raise ValueError(f"lead drone {drone_id} has non-finite position")
        self.lead_drone_id = int(drone_id)
        self.cmd_x = float(measured_pos[0])
        self.cmd_y = float(measured_pos[1])
        self.cmd_z = float(altitude_m)
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.goal_xy = None
        self.teleop_target_vxy = (0.0, 0.0)
        self.teleop_received_mono = None
        self.filtered_pos = (float(measured_pos[0]), float(measured_pos[1]), float(measured_pos[2]))
        vx = float(measured_vel[0]) if all(map(isfinite, measured_vel)) else 0.0
        vy = float(measured_vel[1]) if all(map(isfinite, measured_vel)) else 0.0
        vz = float(measured_vel[2]) if all(map(isfinite, measured_vel)) else 0.0
        self.filtered_vel = (vx, vy, vz)
        self._has_filtered_sample = True
        self._assignment_sig = None
        self._lifted_followers.clear()
        self._role_epoch += 1
        self.state = LEAD_STATE_HOLD
        self.reason = f"lead drone {drone_id} selected at ({self.cmd_x:.2f}, {self.cmd_y:.2f})"

    def set_goal(self, goal_x: float, goal_y: float) -> tuple[bool, str]:
        """Set a click-to-go world-ENU target for the lead drone only (geofence validated upstream)."""
        if self.lead_drone_id is None:
            return False, "no lead drone selected"
        if self.state == LEAD_STATE_STALE:
            return False, f"lead drone {self.lead_drone_id} telemetry is stale; auto-promotion disabled"
        if not (isfinite(goal_x) and isfinite(goal_y)):
            return False, "goal coordinates must be finite"
        self.goal_xy = (float(goal_x), float(goal_y))
        self.teleop_target_vxy = (0.0, 0.0)
        self.teleop_received_mono = None
        self.state = LEAD_STATE_GOAL
        self.reason = f"lead drone {self.lead_drone_id} moving to ({goal_x:.2f}, {goal_y:.2f})"
        return True, self.reason

    def set_teleop(self, vx_mps: float, vy_mps: float, *, now_mono: float) -> tuple[bool, str]:
        """Set manual ENU velocity command for lead drone; expires after deadman_timeout_s."""
        if self.lead_drone_id is None:
            return False, "no lead drone selected"
        if self.state == LEAD_STATE_STALE:
            return False, f"lead drone {self.lead_drone_id} telemetry is stale; teleop blocked"
        if not (isfinite(vx_mps) and isfinite(vy_mps)):
            return False, "teleop velocity must be finite"
        vx, vy = float(vx_mps), float(vy_mps)
        spd = hypot(vx, vy)
        cap_spd = min(self.config.max_speed_mps, self.target_speed_mps)
        if spd > cap_spd:
            scale = (cap_spd / spd) if spd > 1e-9 else 0.0
            vx *= scale
            vy *= scale
        self.goal_xy = None
        self.teleop_target_vxy = (vx, vy)
        self.teleop_received_mono = float(now_mono)
        self.state = LEAD_STATE_TELEOP
        self.reason = f"lead drone {self.lead_drone_id} teleop ({vx:.2f}, {vy:.2f}) m/s"
        return True, self.reason

    def cancel(self, reason: str = "lead drone command cancelled") -> None:
        """Stop active lead goal or teleop while remaining in LEAD_HOLD."""
        if self.lead_drone_id is None:
            return
        self.goal_xy = None
        self.teleop_target_vxy = (0.0, 0.0)
        self.teleop_received_mono = None
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        if self.state != LEAD_STATE_STALE:
            self.state = LEAD_STATE_HOLD
            self.reason = reason

    def freeze_stale(self, reason: str) -> None:
        """Immediately freeze lead drone & formation center with NO auto-promotion."""
        self.goal_xy = None
        self.teleop_target_vxy = (0.0, 0.0)
        self.teleop_received_mono = None
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.filtered_vel = (0.0, 0.0, 0.0)
        self.state = LEAD_STATE_STALE
        self.reason = reason

    def _update_lead_filter(self, measured_pos: Vector3 | None, measured_vel: Vector3 | None) -> None:
        if measured_pos is not None and all(map(isfinite, measured_pos)):
            ap = self.config.filter_alpha_pos
            if not self._has_filtered_sample:
                self.filtered_pos = (float(measured_pos[0]), float(measured_pos[1]), float(measured_pos[2]))
                self._has_filtered_sample = True
            else:
                self.filtered_pos = tuple(
                    (1.0 - ap) * self.filtered_pos[i] + ap * float(measured_pos[i]) for i in range(3)
                )  # type: ignore[assignment]
        if measured_vel is not None and all(map(isfinite, measured_vel)):
            av = self.config.filter_alpha_vel
            raw_v = tuple((1.0 - av) * self.filtered_vel[i] + av * float(measured_vel[i]) for i in range(3))
            spd = hypot(raw_v[0], raw_v[1])
            if spd < self.config.ff_deadband_mps and abs(raw_v[2]) < self.config.ff_deadband_mps:
                self.filtered_vel = (0.0, 0.0, 0.0)
            elif spd > self.config.max_ff_speed_mps:
                s = self.config.max_ff_speed_mps / spd
                self.filtered_vel = (raw_v[0] * s, raw_v[1] * s, 0.0)
            else:
                self.filtered_vel = (raw_v[0], raw_v[1], float(raw_v[2]))

    def _compute_follower_clearance_scale(
        self,
        lead_id: int,
        follower_ids: tuple[int, ...],
        live_positions: Mapping[int, Vector3],
        des_dir_xy: tuple[float, float],
    ) -> float:
        """Slow lead drone smoothly when approaching inside clearance envelope of an active follower."""
        lead_pos = live_positions.get(lead_id)
        dir_norm = hypot(*des_dir_xy)
        if lead_pos is None or dir_norm <= 1e-6:
            return 1.0
        ux, uy = des_dir_xy[0] / dir_norm, des_dir_xy[1] / dir_norm
        scale = 1.0
        soft_m = self.config.follower_brake_start_m
        hard_m = self.config.follower_brake_stop_m
        for fid in follower_ids:
            fpos = live_positions.get(fid)
            if fpos is None:
                continue
            rx = fpos[0] - lead_pos[0]
            ry = fpos[1] - lead_pos[1]
            d_xy = hypot(rx, ry)
            if d_xy >= soft_m:
                continue
            closing = (rx * ux + ry * uy) / max(d_xy, 1e-6)
            if closing > 0.25:
                s = max(0.0, min(1.0, (d_xy - hard_m) / max(soft_m - hard_m, 1e-3)))
                scale = min(scale, s)
        return scale

    def _step_lead_kinematics(
        self,
        dt_s: float,
        now_mono: float,
        max_follower_radius_m: float,
        lead_speed_scale: float = 1.0,
    ) -> None:
        cfg = self.config
        if self.state == LEAD_STATE_STALE:
            self.cmd_vx = 0.0
            self.cmd_vy = 0.0
            return

        des_vx, des_vy = 0.0, 0.0
        if self.state == LEAD_STATE_GOAL and self.goal_xy is not None:
            dx = self.goal_xy[0] - self.cmd_x
            dy = self.goal_xy[1] - self.cmd_y
            dist = hypot(dx, dy)
            if dist <= 0.02 and hypot(self.cmd_vx, self.cmd_vy) <= 0.02:
                self.cmd_x, self.cmd_y = self.goal_xy
                self.cmd_vx, self.cmd_vy = 0.0, 0.0
                self.goal_xy = None
                self.state = LEAD_STATE_HOLD
                self.reason = f"lead drone {self.lead_drone_id} arrived at ({self.cmd_x:.2f}, {self.cmd_y:.2f})"
                return
            if dist > 1e-9:
                half_step = 0.5 * cfg.max_accel_mps2 * dt_s
                v_brake = max(0.0, -half_step + sqrt(half_step * half_step + 2.0 * cfg.max_accel_mps2 * dist))
                target_spd = min(self.target_speed_mps * lead_speed_scale, v_brake)
                des_vx = (dx / dist) * target_spd
                des_vy = (dy / dist) * target_spd
        elif self.state == LEAD_STATE_TELEOP:
            if self.teleop_received_mono is None or (now_mono - self.teleop_received_mono) > cfg.deadman_timeout_s:
                self.teleop_target_vxy = (0.0, 0.0)
                des_vx, des_vy = 0.0, 0.0
                if hypot(self.cmd_vx, self.cmd_vy) <= 1e-4:
                    self.cmd_vx, self.cmd_vy = 0.0, 0.0
                    self.state = LEAD_STATE_TELEOP_DEADMAN
                    self.reason = f"lead drone {self.lead_drone_id} deadman stop (>{cfg.deadman_timeout_s:.2f}s idle)"
                    return
            else:
                des_vx = self.teleop_target_vxy[0] * lead_speed_scale
                des_vy = self.teleop_target_vxy[1] * lead_speed_scale
        else:
            des_vx, des_vy = 0.0, 0.0

        # Ramp velocity within max_accel_mps2
        dvx = des_vx - self.cmd_vx
        dvy = des_vy - self.cmd_vy
        dv = hypot(dvx, dvy)
        max_dv = cfg.max_accel_mps2 * dt_s
        if dv > max_dv and dv > 1e-9:
            scale = max_dv / dv
            self.cmd_vx += dvx * scale
            self.cmd_vy += dvy * scale
        else:
            self.cmd_vx, self.cmd_vy = des_vx, des_vy

        next_x = self.cmd_x + self.cmd_vx * dt_s
        next_y = self.cmd_y + self.cmd_vy * dt_s
        if cfg.cmd_leash_m is not None and self._has_filtered_sample:
            lx = next_x - self.filtered_pos[0]
            ly = next_y - self.filtered_pos[1]
            ld = hypot(lx, ly)
            if ld > cfg.cmd_leash_m and ld > 1e-9:
                leash_scale = cfg.cmd_leash_m / ld
                next_x = self.filtered_pos[0] + lx * leash_scale
                next_y = self.filtered_pos[1] + ly * leash_scale
        safe_fence_r = max(1.0, cfg.geofence_radius_m - max_follower_radius_m)
        fence_dx = next_x - cfg.geofence_center_x_m
        fence_dy = next_y - cfg.geofence_center_y_m
        next_r = hypot(fence_dx, fence_dy)
        if next_r > safe_fence_r and next_r > 1e-9:
            # Clamp smoothly onto geofence boundary around dynamic center and halt outward velocity
            scale = safe_fence_r / next_r
            self.cmd_x = cfg.geofence_center_x_m + fence_dx * scale
            self.cmd_y = cfg.geofence_center_y_m + fence_dy * scale
            self.cmd_vx = 0.0
            self.cmd_vy = 0.0
            if self.state == LEAD_STATE_TELEOP:
                self.teleop_target_vxy = (0.0, 0.0)
                self.reason = (
                    f"lead drone {self.lead_drone_id} held at geofence boundary "
                    f"({safe_fence_r:.1f}m around ({cfg.geofence_center_x_m:.1f}, {cfg.geofence_center_y_m:.1f}))"
                )
        else:
            self.cmd_x = next_x
            self.cmd_y = next_y

    def step(
        self,
        *,
        dt_s: float,
        now_mono: float,
        preset: str,
        spacing_m: float,
        altitude_m: float,
        active_ids: tuple[int, ...],
        live_positions: Mapping[int, Vector3],
        live_velocities: Mapping[int, Vector3],
        use_hungarian: bool = True,
        external_speed_scale: float = 1.0,
    ) -> LeadTickOutput:
        """Advance lead-drone kinematics and compute one command pose for every active vehicle."""
        if self.lead_drone_id is None:
            raise RuntimeError("LeadDroneController.step() called with no lead drone selected")
        prev_state = self.state
        lead_id = self.lead_drone_id

        self.cmd_z = float(altitude_m)
        self._update_lead_filter(live_positions.get(lead_id), live_velocities.get(lead_id))

        follower_ids = tuple(did for did in active_ids if did != lead_id)
        zero_lead_slot, zero_follower_slots = lead_follower_slots(
            preset,
            len(follower_ids),
            spacing_m=spacing_m,
            altitude_m=altitude_m,
            center_x=0.0,
            center_y=0.0,
        )
        max_follower_r = max((hypot(s.x, s.y) for s in zero_follower_slots), default=0.0)
        if self.state == LEAD_STATE_GOAL and self.goal_xy is not None:
            des_dir = (self.goal_xy[0] - self.cmd_x, self.goal_xy[1] - self.cmd_y)
        elif self.state == LEAD_STATE_TELEOP:
            des_dir = self.teleop_target_vxy
        else:
            des_dir = (0.0, 0.0)
        follower_scale = self._compute_follower_clearance_scale(lead_id, follower_ids, live_positions, des_dir)
        ext_scale = max(0.0, min(1.0, float(external_speed_scale)))
        lead_speed_scale = min(follower_scale, ext_scale)
        self._step_lead_kinematics(dt_s, now_mono, max_follower_r, lead_speed_scale=lead_speed_scale)

        anchor_x, anchor_y, _ = self.filtered_pos
        follower_slots_world = [
            FormationSlot(x=anchor_x + s.x, y=anchor_y + s.y, z=s.z, yaw=s.yaw)
            for s in zero_follower_slots
        ]

        topo_sig = (lead_id, preset, use_hungarian, follower_ids, self._role_epoch)
        if topo_sig != self._topology_sig and follower_ids:
            if use_hungarian:
                fallback = {did: slot.xyz for did, slot in zip(follower_ids, follower_slots_world)}
                pos_map = {did: live_positions.get(did, fallback[did]) for did in follower_ids}
                res = assign_hungarian(pos_map, follower_slots_world)
                used: set[int] = set()
                assigned: dict[int, int] = {}
                for tgt in res.targets:
                    best = min(
                        (i for i in range(len(follower_slots_world)) if i not in used),
                        key=lambda i: hypot(tgt.x - follower_slots_world[i].x, tgt.y - follower_slots_world[i].y),
                    )
                    used.add(best)
                    assigned[tgt.drone_id] = best
                self._follower_slot_indices = assigned
            else:
                self._follower_slot_indices = {did: idx for idx, did in enumerate(follower_ids)}
            self._topology_sig = topo_sig

            # Check role-switch/preset 2D chord conflicts against peers; avoid triggering during spacing ramps
            self._lifted_followers.clear()
            lift_rank = 0
            for did, slot_idx in self._follower_slot_indices.items():
                cur = live_positions.get(did)
                if cur is None:
                    continue
                tgt_s = follower_slots_world[slot_idx]
                if hypot(tgt_s.x - cur[0], tgt_s.y - cur[1]) <= self.config.transit_settle_xy_m:
                    continue
                for other_id, other_pos in live_positions.items():
                    if other_id == did:
                        continue
                    if (
                        abs(cur[2] - other_pos[2]) < 1.0
                        and _segment_point_distance_2d(cur[0], cur[1], tgt_s.x, tgt_s.y, other_pos[0], other_pos[1])
                        < self.config.transit_clearance_m
                    ):
                        lift_m = self.config.transit_altitude_lift_m + lift_rank * self.config.transit_stagger_m
                        self._lifted_followers[did] = (float(cur[0]), float(cur[1]), lift_m)
                        lift_rank += 1
                        break
        self._assignment_sig = (lead_id, preset, spacing_m, altitude_m, use_hungarian, follower_ids, self._role_epoch)

        ff_vx = self.filtered_vel[0] if self.state != LEAD_STATE_STALE else 0.0
        ff_vy = self.filtered_vel[1] if self.state != LEAD_STATE_STALE else 0.0
        ff_enabled = hypot(ff_vx, ff_vy) > 0.0 and self.state != LEAD_STATE_STALE

        commands: list[DroneCommandPose] = []
        if lead_id in active_ids:
            commands.append(
                DroneCommandPose(
                    drone_id=lead_id,
                    x=self.cmd_x + zero_lead_slot.x,
                    y=self.cmd_y + zero_lead_slot.y,
                    z=self.cmd_z,
                    yaw=0.0,
                    vx=self.cmd_vx,
                    vy=self.cmd_vy,
                    vz=0.0,
                    velocity_ff=(hypot(self.cmd_vx, self.cmd_vy) > 0.0 and self.state != LEAD_STATE_STALE),
                )
            )

        for did in follower_ids:
            slot_idx = self._follower_slot_indices.get(did)
            if slot_idx is None or slot_idx >= len(follower_slots_world):
                continue
            slot = follower_slots_world[slot_idx]
            x_cmd = slot.x
            y_cmd = slot.y
            z_cmd = slot.z
            d_ff_vx = ff_vx
            d_ff_vy = ff_vy
            d_ff_en = ff_enabled
            if did in self._lifted_followers:
                hold_x, hold_y, lift_m = self._lifted_followers[did]
                cur = live_positions.get(did)
                if cur is None:
                    z_cmd = slot.z + lift_m
                elif cur[2] < slot.z + self.config.transit_climb_gate_m and hypot(slot.x - cur[0], slot.y - cur[1]) > self.config.transit_settle_xy_m:
                    # Phase 1: climb straight up above peer altitude before crossing horizontally
                    x_cmd = hold_x
                    y_cmd = hold_y
                    z_cmd = slot.z + lift_m
                    d_ff_vx, d_ff_vy, d_ff_en = 0.0, 0.0, False
                elif hypot(slot.x - cur[0], slot.y - cur[1]) > self.config.transit_settle_xy_m:
                    # Phase 2: translate horizontally while maintaining safe overhead clearance
                    z_cmd = slot.z + lift_m
                else:
                    # Phase 3: above target slot; descend cleanly to formation altitude
                    self._lifted_followers.pop(did, None)
            commands.append(
                DroneCommandPose(
                    drone_id=did,
                    x=x_cmd,
                    y=y_cmd,
                    z=z_cmd,
                    yaw=slot.yaw,
                    vx=d_ff_vx,
                    vy=d_ff_vy,
                    vz=0.0,
                    velocity_ff=d_ff_en,
                )
            )

        commands.sort(key=lambda c: c.drone_id)
        dist_rem = hypot(self.goal_xy[0] - self.cmd_x, self.goal_xy[1] - self.cmd_y) if self.goal_xy else 0.0
        return LeadTickOutput(
            lead_drone_id=lead_id,
            state=self.state,
            reason=self.reason,
            commanded_xy=(self.cmd_x, self.cmd_y),
            goal_xy=self.goal_xy,
            filtered_pos=self.filtered_pos,
            filtered_vel=self.filtered_vel,
            speed_mps=hypot(self.cmd_vx, self.cmd_vy),
            dist_remaining_m=dist_rem,
            targets=tuple(commands),
            changed_state=(self.state != prev_state),
        )
