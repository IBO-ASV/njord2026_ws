from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("njord_pool_mr"), "config"])
    defaults = {
        "pool": PathJoinSubstitution([config, "pool.yaml"]),
        "scenario": PathJoinSubstitution([config, "task1.yaml"]),
        "preview": "true",
        "use_sim_time": "false",
        "log_path": "",
        "base_frame": "base_link",
        "margin": "1.5",
        "radius": "1.0",
    }
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
            Node(
                package="njord_pool_mr",
                executable="pool_mr",
                output="screen",
                parameters=[{k: LaunchConfiguration(k) for k in defaults}],
            ),
        ]
    )
