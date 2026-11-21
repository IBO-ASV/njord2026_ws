import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def task1_origin():
    share = get_package_share_directory("waypoint_publisher")
    path = os.path.join(share, "config", "task1_waypoints.yaml")
    with open(path, "r", encoding="utf-8") as f:
        route = yaml.safe_load(f)
    first = route["task1_config"]["waypoints"][0]
    return float(first["latitude"]), float(first["longitude"])

def generate_launch_description():
    vrx_share = get_package_share_directory("vrx_gz")
    launch_path = os.path.join(vrx_share, "launch", "competition.launch.py")
    lat, lon = task1_origin()
    vrx = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "headless": LaunchConfiguration("headless"),
            "paused": LaunchConfiguration("paused"),
        }.items(),
    )
    adapter = Node(
        package="njord_simulation", executable="vrx_sensor_adapter",
        name="vrx_sensor_adapter", output="screen",
        parameters=[{"use_sim_time": True, "gps_origin_lat": lat, "gps_origin_lon": lon}],
    )
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="sydney_regatta"),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("paused", default_value="False"),
        vrx, adapter,
    ])
