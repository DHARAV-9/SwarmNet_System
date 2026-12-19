"""Launch one master plus N static formation-hold follower nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from swarmnet_master.formation import DEFAULT_ALTITUDE_M, DEFAULT_GRID_WIDTH, DEFAULT_SPACING_M
from swarmnet_master.routing import validate_fleet_size


def _followers(context):
    n_drones = int(LaunchConfiguration("n_drones").perform(context))
    validate_fleet_size(n_drones)
    params_file = LaunchConfiguration("follower_params_file").perform(context)
    behavior_mode = LaunchConfiguration("behavior_mode").perform(context)
    t_degrade_s = float(LaunchConfiguration("t_degrade_s").perform(context))
    safe_altitude_offset_m = float(LaunchConfiguration("safe_altitude_offset_m").perform(context))
    restore_hold_s = float(LaunchConfiguration("restore_hold_s").perform(context))
    descent_rate_mps = float(LaunchConfiguration("descent_rate_mps").perform(context))
    return [
        Node(
            package="swarmnet_follower",
            executable="follower_node",
            name=f"follower_{drone_id}",
            parameters=([params_file] if params_file else []) + [{
                "drone_id": drone_id,
                "behavior_mode": behavior_mode,
                "t_degrade_s": t_degrade_s,
                "safe_altitude_offset_m": safe_altitude_offset_m,
                "restore_hold_s": restore_hold_s,
                "descent_rate_mps": descent_rate_mps,
            }],
            output="screen",
        )
        for drone_id in range(1, n_drones + 1)
    ]


def generate_launch_description() -> LaunchDescription:
    """Generate a master and the requested number of formation followers."""
    n_drones = LaunchConfiguration("n_drones")
    return LaunchDescription(
        [
            DeclareLaunchArgument("n_drones", default_value="2"),
            DeclareLaunchArgument("formation_preset", default_value="grid"),
            DeclareLaunchArgument("grid_width", default_value=str(DEFAULT_GRID_WIDTH)),
            DeclareLaunchArgument("spacing_m", default_value=str(DEFAULT_SPACING_M)),
            DeclareLaunchArgument("altitude_m", default_value=str(DEFAULT_ALTITUDE_M)),
            DeclareLaunchArgument("use_hungarian", default_value="true"),
            DeclareLaunchArgument("rebalance_on_loss", default_value="true"),
            DeclareLaunchArgument("stale_timeout_s", default_value="2.5"),
            DeclareLaunchArgument("min_separation_m", default_value="1.2"),
            DeclareLaunchArgument("max_speed_mps", default_value="3.0"),
            DeclareLaunchArgument("target_speed_mps", default_value="-1.0"),
            DeclareLaunchArgument("leader_max_speed_mps", default_value="1.5"),
            DeclareLaunchArgument("recommended_safe_max_speed_mps", default_value="1.5"),
            DeclareLaunchArgument("recommended_safe_max_speed_label", default_value="measured 2026-12-19 (N=5, 2.0 m grid, 57.1 m 90+135 deg cornered route)"),
            DeclareLaunchArgument("leader_max_accel_mps2", default_value="0.75"),
            DeclareLaunchArgument("leader_max_lateral_accel_mps2", default_value="0.5"),
            DeclareLaunchArgument("leader_corner_fillet_m", default_value="3.0"),
            DeclareLaunchArgument("goal_tolerance_m", default_value="0.30"),
            DeclareLaunchArgument("error_slowdown_m", default_value="1.0"),
            DeclareLaunchArgument("error_pause_m", default_value="2.5"),
            DeclareLaunchArgument("pause_timeout_s", default_value="10.0"),
            DeclareLaunchArgument("geofence_radius_m", default_value="150.0"),
            DeclareLaunchArgument("geofence_center_lat", default_value="nan"),
            DeclareLaunchArgument("geofence_center_lon", default_value="nan"),
            DeclareLaunchArgument("nofly_zones_json", default_value="[]"),
            DeclareLaunchArgument("nofly_safety_margin_m", default_value="1.0"),
            DeclareLaunchArgument("allow_building_fly_over", default_value="false"),
            DeclareLaunchArgument("osm_buildings_enabled", default_value="false"),
            DeclareLaunchArgument("corridor_aware", default_value="true"),
            DeclareLaunchArgument("corridor_min_single_file_m", default_value="2.5"),
            DeclareLaunchArgument("corridor_squeeze_speed_scale", default_value="0.45"),
            DeclareLaunchArgument("hit_drone_radius_m", default_value="0.35"),
            DeclareLaunchArgument("hit_collision_distance_m", default_value="0.70"),
            DeclareLaunchArgument("mission_stale_timeout_s", default_value="1.5"),
            DeclareLaunchArgument("geo_ref_drone_id", default_value="1"),
            DeclareLaunchArgument("lead_drone_id", default_value="0"),
            DeclareLaunchArgument("lead_max_speed_mps", default_value="1.5"),
            DeclareLaunchArgument("lead_max_accel_mps2", default_value="0.4"),
            DeclareLaunchArgument("lead_deadman_timeout_s", default_value="0.50"),
            DeclareLaunchArgument("lead_filter_alpha_pos", default_value="0.70"),
            DeclareLaunchArgument("lead_filter_alpha_vel", default_value="0.65"),
            DeclareLaunchArgument("lead_cmd_leash_m", default_value="0.35"),
            DeclareLaunchArgument("lead_follower_brake_start_m", default_value="2.0"),
            DeclareLaunchArgument("lead_follower_brake_stop_m", default_value="1.4"),
            DeclareLaunchArgument("behavior_mode", default_value="hold_last_command"),
            DeclareLaunchArgument("t_degrade_s", default_value="1.5"),
            DeclareLaunchArgument("safe_altitude_offset_m", default_value="1.5"),
            DeclareLaunchArgument("restore_hold_s", default_value="0.5"),
            DeclareLaunchArgument("descent_rate_mps", default_value="0.75"),
            DeclareLaunchArgument("follower_params_file", default_value=""),
            DeclareLaunchArgument("enable_map_ui", default_value="true"),
            DeclareLaunchArgument("map_ui_host", default_value="0.0.0.0"),
            DeclareLaunchArgument("map_ui_port", default_value="8080"),
            DeclareLaunchArgument("enable_camera_bridge", default_value="true"),
        Node(
            package="swarmnet_master",
            executable="master_node",
            name="master",
                parameters=[{
                    "n_drones": ParameterValue(n_drones, value_type=int),
                    "formation_preset": ParameterValue(LaunchConfiguration("formation_preset"), value_type=str),
                    "grid_width": ParameterValue(LaunchConfiguration("grid_width"), value_type=int),
                    "spacing_m": ParameterValue(LaunchConfiguration("spacing_m"), value_type=float),
                    "altitude_m": ParameterValue(LaunchConfiguration("altitude_m"), value_type=float),
                    "use_hungarian": ParameterValue(LaunchConfiguration("use_hungarian"), value_type=bool),
                    "rebalance_on_loss": ParameterValue(LaunchConfiguration("rebalance_on_loss"), value_type=bool),
                    "stale_timeout_s": ParameterValue(LaunchConfiguration("stale_timeout_s"), value_type=float),
                    "min_separation_m": ParameterValue(LaunchConfiguration("min_separation_m"), value_type=float),
                    "max_speed_mps": ParameterValue(LaunchConfiguration("max_speed_mps"), value_type=float),
                    "target_speed_mps": ParameterValue(LaunchConfiguration("target_speed_mps"), value_type=float),
                    "leader_max_speed_mps": ParameterValue(LaunchConfiguration("leader_max_speed_mps"), value_type=float),
                    "recommended_safe_max_speed_mps": ParameterValue(LaunchConfiguration("recommended_safe_max_speed_mps"), value_type=float),
                    "recommended_safe_max_speed_label": ParameterValue(LaunchConfiguration("recommended_safe_max_speed_label"), value_type=str),
                    "leader_max_accel_mps2": ParameterValue(LaunchConfiguration("leader_max_accel_mps2"), value_type=float),
                    "leader_max_lateral_accel_mps2": ParameterValue(LaunchConfiguration("leader_max_lateral_accel_mps2"), value_type=float),
                    "leader_corner_fillet_m": ParameterValue(LaunchConfiguration("leader_corner_fillet_m"), value_type=float),
                    "goal_tolerance_m": ParameterValue(LaunchConfiguration("goal_tolerance_m"), value_type=float),
                    "error_slowdown_m": ParameterValue(LaunchConfiguration("error_slowdown_m"), value_type=float),
                    "error_pause_m": ParameterValue(LaunchConfiguration("error_pause_m"), value_type=float),
                    "pause_timeout_s": ParameterValue(LaunchConfiguration("pause_timeout_s"), value_type=float),
                    "geofence_radius_m": ParameterValue(LaunchConfiguration("geofence_radius_m"), value_type=float),
                    "geofence_center_lat": ParameterValue(LaunchConfiguration("geofence_center_lat"), value_type=float),
                    "geofence_center_lon": ParameterValue(LaunchConfiguration("geofence_center_lon"), value_type=float),
                    "nofly_zones_json": ParameterValue(LaunchConfiguration("nofly_zones_json"), value_type=str),
                    "nofly_safety_margin_m": ParameterValue(LaunchConfiguration("nofly_safety_margin_m"), value_type=float),
                    "allow_building_fly_over": ParameterValue(LaunchConfiguration("allow_building_fly_over"), value_type=bool),
                    "osm_buildings_enabled": ParameterValue(LaunchConfiguration("osm_buildings_enabled"), value_type=bool),
                    "corridor_aware": ParameterValue(LaunchConfiguration("corridor_aware"), value_type=bool),
                    "corridor_min_single_file_m": ParameterValue(LaunchConfiguration("corridor_min_single_file_m"), value_type=float),
                    "corridor_squeeze_speed_scale": ParameterValue(LaunchConfiguration("corridor_squeeze_speed_scale"), value_type=float),
                    "hit_drone_radius_m": ParameterValue(LaunchConfiguration("hit_drone_radius_m"), value_type=float),
                    "hit_collision_distance_m": ParameterValue(LaunchConfiguration("hit_collision_distance_m"), value_type=float),
                    "mission_stale_timeout_s": ParameterValue(LaunchConfiguration("mission_stale_timeout_s"), value_type=float),
                    "geo_ref_drone_id": ParameterValue(LaunchConfiguration("geo_ref_drone_id"), value_type=int),
                    "follower_params_file": ParameterValue(LaunchConfiguration("follower_params_file"), value_type=str),
                    "lead_drone_id": ParameterValue(LaunchConfiguration("lead_drone_id"), value_type=int),
                    "lead_max_speed_mps": ParameterValue(LaunchConfiguration("lead_max_speed_mps"), value_type=float),
                    "lead_max_accel_mps2": ParameterValue(LaunchConfiguration("lead_max_accel_mps2"), value_type=float),
                    "lead_deadman_timeout_s": ParameterValue(LaunchConfiguration("lead_deadman_timeout_s"), value_type=float),
                    "lead_filter_alpha_pos": ParameterValue(LaunchConfiguration("lead_filter_alpha_pos"), value_type=float),
                    "lead_filter_alpha_vel": ParameterValue(LaunchConfiguration("lead_filter_alpha_vel"), value_type=float),
                    "lead_cmd_leash_m": ParameterValue(LaunchConfiguration("lead_cmd_leash_m"), value_type=float),
                    "lead_follower_brake_start_m": ParameterValue(LaunchConfiguration("lead_follower_brake_start_m"), value_type=float),
                    "lead_follower_brake_stop_m": ParameterValue(LaunchConfiguration("lead_follower_brake_stop_m"), value_type=float),
                }],
            output="screen",
        ),
        Node(
            package="swarmnet_master",
            executable="map_ui_node",
            name="map_ui",
            condition=IfCondition(LaunchConfiguration("enable_map_ui")),
            parameters=[{
                "n_drones": ParameterValue(n_drones, value_type=int),
                "bind_host": ParameterValue(LaunchConfiguration("map_ui_host"), value_type=str),
                "port": ParameterValue(LaunchConfiguration("map_ui_port"), value_type=int),
            }],
            output="screen",
        ),
        Node(
            package="swarmnet_master",
            executable="camera_bridge_node",
            name="camera_bridge",
            condition=IfCondition(LaunchConfiguration("enable_camera_bridge")),
            output="screen",
        ),
            OpaqueFunction(function=_followers),
        ]
    )
