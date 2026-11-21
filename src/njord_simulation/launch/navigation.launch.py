"""Nav2 run using the unchanged Task 1 geodetic waypoint YAML."""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _task1_gps_origin(waypoint_share):
    # Load the origin from the competition route itself so there is one source
    # of truth and the route YAML remains byte-for-byte unchanged.
    route_path = os.path.join(waypoint_share, "config", "task1_waypoints.yaml")
    with open(route_path, "r", encoding="utf-8") as stream:
        route = yaml.safe_load(stream)
    first = route["task1_config"]["waypoints"][0]
    return float(first["latitude"]), float(first["longitude"])


def _nav2_params_with_truth_odom(task1_share):
    source = os.path.join(task1_share, "config", "task1_nav2_params_humble.yaml")
    with open(source, "r", encoding="utf-8") as stream:
        params = yaml.safe_load(stream)
    # This Step 6 harness uses the dynamics node truth odometry directly.
    # Nav2 still uses the repository's planner, controller, smoother and BT.
    params["bt_navigator"]["ros__parameters"]["odom_topic"] = "/odom"
    # The Task 1 YAML defines fixed free-space bounds that contain the full
    # GPS route. Keep that map extent so waypoint bounds do not move with odom.
    params["global_costmap"]["global_costmap"]["ros__parameters"]["rolling_window"] = False
    # The first moving waypoint is about 6 m from WP1. A 10 m local window
    # clips it at startup, so this harness uses a 20 m square rolling window.
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    local["width"] = 20
    local["height"] = 20
    with tempfile.NamedTemporaryFile(
        mode="w", prefix="njord_step6_nav2_", suffix=".yaml", delete=False
    ) as stream:
        yaml.safe_dump(params, stream, sort_keys=False)
        return stream.name


def generate_launch_description():
    share = get_package_share_directory("njord_simulation")
    task1_share = get_package_share_directory("task1_sim")
    robot_share = get_package_share_directory("robot")
    waypoint_share = get_package_share_directory("waypoint_publisher")
    gps_origin_lat, gps_origin_lon = _task1_gps_origin(waypoint_share)

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "simulation.launch.py")
        ),
        launch_arguments={
            "gps_origin_lat": str(gps_origin_lat),
            "gps_origin_lon": str(gps_origin_lon),
        }.items(),
    )

    # navsat_transform serves robot_localization's /fromLL service for the
    # waypoint_publisher. The datum and simulated fix origin are both GPS 1,
    # so every YAML waypoint retains its existing relative ENU location.
    navsat_transform = Node(
        package="robot_localization",
        executable="navsat_transform_node",
        name="sim_navsat_transform",
        output="screen",
        parameters=[{
            "world_frame": "map",
            "use_sim_time": False,
            "frequency": 10.0,
            "magnetic_declination_radians": 0.0,
            "yaw_offset": 0.0,
            "zero_altitude": True,
            "broadcast_utm_transform": False,
            "publish_filtered_gps": False,
            "use_odometry_yaw": True,
            "wait_for_datum": True,
            "datum": [gps_origin_lat, gps_origin_lon, 0.0],
        }],
        remappings=[
            ("gps/fix", "/sensor/vehicle_gnss/fix/raw"),
            ("odometry/filtered", "/odom"),
            ("odometry/gps", "/simulation/geodetic_odometry"),
        ],
    )

    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[os.path.join(robot_share, "config", "twist_mux.yaml")],
        remappings=[("cmd_vel_out", "/cmd_vel")],
    )

    nav2_params = _nav2_params_with_truth_odom(task1_share)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(task1_share, "launch", "task1_navigation.launch.py")
        ),
        launch_arguments={
            "params_file": nav2_params,
            "nav_to_pose_bt_xml": os.path.join(
                robot_share, "config", "navigate_to_pose_w_replanning_and_recovery.xml"
            ),
            "nav_through_poses_bt_xml": os.path.join(
                task1_share,
                "behavior_trees",
                "navigate_through_poses_w_replanning_and_recovery.xml",
            ),
            "use_sim_time": "false",
            "autostart": "true",
            "start_lifecycle_manager": "false",
        }.items(),
    )

    # Let each lifecycle node finish constructing plugins/costmaps before
    # sending configure transitions; under WSL the controller's get_state
    # service appears while its constructor is still initializing.
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": [
                "controller_server",
                "smoother_server",
                "planner_server",
                "behavior_server",
                "velocity_smoother",
                "collision_monitor",
                "bt_navigator",
                "waypoint_follower",
            ],
            "use_sim_time": False,
        }],
    )

    waypoint_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(waypoint_share, "launch", "waypoint_publisher.launch.py")
        ),
        launch_arguments={
            "task_type": "task1",
            "frame_id": "map",
            "publish_rate_hz": "2.0",
            "waypoint_marker_topic": "/sim/task1_gps_waypoint_markers",
            "nav2_goal_tolerance_m": "2.0",
            "show_waypoint_route_line": "true",
            # The simulated hull starts at GPS WP1, so start action execution
            # at WP2 rather than asking Nav2 to navigate to its current pose.
            "start_competition_waypoint": "2",
        }.items(),
    )

    return LaunchDescription([
        sim_launch,
        navsat_transform,
        twist_mux,
        TimerAction(period=5.0, actions=[nav2_launch]),
        TimerAction(period=18.0, actions=[lifecycle_manager]),
        TimerAction(period=23.0, actions=[waypoint_launch]),
    ])
