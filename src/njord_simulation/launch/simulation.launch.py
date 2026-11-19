import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    dynamics_share = get_package_share_directory("dutyed_tf_pub_with_disturbance")
    sensor_share = get_package_share_directory("sensor_sim_with_noise")
    thruster_share = get_package_share_directory("thruster_driver")
    robot_share = get_package_share_directory("robot")

    robot_description_file = os.path.join(
        robot_share, "urdf", "robot.urdf_modified.urdf"
    )
    with open(robot_description_file, "r", encoding="utf-8") as description:
        robot_description = description.read()

    sensor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sensor_share, "launch", "sensor_noise.launch.py")
        ),
        launch_arguments={
            "fix_topic": "/sensor/vehicle_gnss/fix/raw",
            "true_north_yaw_rad": LaunchConfiguration("sim_true_north_yaw_rad"),
        }.items(),
    )

    hull_dynamics = Node(
        package="dutyed_tf_pub_with_disturbance",
        executable="dutyed_tf_pub_with_disturbance_node",
        name="dutyed_tf_pub_with_disturbance_node",
        output="screen",
        parameters=[
            os.path.join(dynamics_share, "config", "node_config.yaml"),
            {
                "publish_tf": True,
                "use_sim_time": False,
                "initial_pose_xyyaw": [0.0, 0.0, 0.0],
                "thruster_force_sign": [1.0, 1.0, 1.0, 1.0],
            },
        ],
    )

    thruster_controller = Node(
        package="thruster_driver",
        executable="thruster_driver_node",
        name="thruster_driver_node",
        output="screen",
        parameters=[
            os.path.join(thruster_share, "config", "config.yaml"),
            {
                "robot_description": robot_description,
                "control.dob.enable": False,
                "allocation.wrench_sign": [1.0, -1.0, -1.0],
                "thrusters.reverse": [False, False, False, False],
                "topics.feedback_odometry": "/odom",
                "use_sim_time": False,
            },
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": False,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gps_origin_lat",
                default_value="34.5456883",
                description="Latitude at the simulated map origin, matching Task 1 YAML GPS point 1.",
            ),
            DeclareLaunchArgument(
                "gps_origin_lon",
                default_value="135.5071568",
                description="Longitude at the simulated map origin, matching Task 1 YAML GPS point 1.",
            ),
            DeclareLaunchArgument(
                "sim_true_north_yaw_rad",
                default_value="1.0471975511965976",
                description="True-north angle in the simulator map frame, in radians.",
            ),
            hull_dynamics,
            sensor_launch,
            thruster_controller,
            robot_state_publisher,
        ]
    )
