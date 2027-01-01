"""One isolated hardware-free mission; starts MANUAL/IDLE."""

import tempfile
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
from njord_sim.configuration import configurations
from njord_sim.scenario import scenario, TASKS


def launch(context):
    task = LaunchConfiguration("task").perform(context)
    with_task2 = task == "harbor" and LaunchConfiguration("with_task2").perform(context) == "true"
    if task == "task2" or with_task2:
        from njord_sim.dependencies import require_task2_python
        require_task2_python()
    model = LaunchConfiguration("model").perform(context)
    seed = int(LaunchConfiguration("seed").perform(context))
    noise = LaunchConfiguration("noise").perform(context) == "true"
    disturbance = LaunchConfiguration("disturbance").perform(context) == "true"
    directory = LaunchConfiguration("config_dir").perform(context) or tempfile.mkdtemp(
        prefix="njord_sim_"
    )
    nav, policy, registry = configurations(task, directory, with_task2)
    s = scenario(task)

    def include(package, file, args={}):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(share(package)) / "launch" / file)),
            launch_arguments=args.items(),
        )

    nodes = [
        Node(
            package="njord_sim",
            executable="environment",
            parameters=[
                {
                    "task": task,
                    "with_task2": with_task2,
                    "model": model,
                    "noise": noise,
                    "seed": seed,
                    "disturbance": disturbance,
                    "encounter": LaunchConfiguration("encounter"),
                    "opponent_variable_speed": LaunchConfiguration("opponent_variable_speed").perform(context) == "true",
                    **{name: float(LaunchConfiguration(name).perform(context)) for name in (
                        "initial_x_offset", "initial_y_offset", "initial_yaw_offset",
                        "detection_loss_period", "detection_loss_duration",
                    )},
                    "dropout_after": float(
                        LaunchConfiguration("dropout_after").perform(context)
                    ),
                }
            ],
            output="screen",
        ),
        include("motion_supervisor", "control.launch.py", {"policy_file": policy}),
        Node(
            package="mission_manager",
            executable="mission_manager_node",
            parameters=[
                {"active_nav2_profile": "task3" if task == "harbor" else s.task.nav2_profile, "registry_file": registry}
            ],
            output="screen",
        ),
        include(
            "task1_sim",
            "task1_navigation.launch.py",
            {
                "params_file": nav,
                "nav_to_pose_bt_xml": str(
                    Path(share("robot"))
                    / "config/navigate_to_pose_w_replanning_and_recovery.xml"
                ),
                "nav_through_poses_bt_xml": str(
                    Path(share("task1_sim"))
                    / "behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"
                ),
            },
        ),
        include("status_lights", "status_lights.launch.py"),
    ]
    if task != "harbor":
        nodes.append(Node(package="mission_manager", executable="course_editor_node",
                          parameters=[{"sim_task": task}], output="screen"))
    for wall_task in (("task1", "task4") if task == "harbor" else (task,)):
        if not (wall_task.startswith("task1") or wall_task == "task4"):
            continue
        nodes.append(
            Node(
                package="buoy_obstacle_publisher",
                executable="cardinal_wall_publisher",
                name=wall_task + "_cardinal_wall" if task == "harbor" else None,
                parameters=[
                    {
                        "map_frame": "odom",
                        "course_bounds": [-150.0, 150.0, -150.0, 150.0],
                        "max_wall_length_m": 13.0,
                        "wall_width_m": 0.2,
                        "point_spacing_m": 0.1,
                        "confirmations_required": 2,
                        "true_north_heading_topic": "/sensor/vehicle_gnss/compass/raw",
                        "true_north_confirmations_required": 3,
                        "wall_enable_topic": "/task4/buoy_wall_enable"
                        if wall_task == "task4"
                        else "/task1/cardinal_wall_enable",
                        "retirement_heading_topic": "/task4/gps14_to_gps16_heading"
                        if wall_task == "task4"
                        else "/task1/gps3_to_gps4_heading",
                        "retire_passed_cardinal_walls_from_base_pose": True,
                        "retirement_margin_m": 1.0,
                        "retirement_confirmations_required": 5,
                    }
                ],
                output="screen",
            )
        )
    if LaunchConfiguration("foxglove").perform(context) == "true":
        nodes.append(
            include(
                "robot",
                "foxglove_bridge.launch.py",
                {
                    "foxglove_address": LaunchConfiguration("foxglove_address"),
                    "foxglove_port": LaunchConfiguration("foxglove_port"),
                },
            )
        )
    if task == "task2" or with_task2:
        from njord_sim.task2 import nodes as task2_nodes

        nodes.extend(task2_nodes(directory, seed, "Task2MPPI" if with_task2 else "FollowPath"))
    if model == "mmg":
        import shutil
        plant_config = LaunchConfiguration("mmg_config").perform(context) or str(Path(share("dutyed_tf_pub_with_disturbance"))/"config/node_config.yaml")
        controller_config = LaunchConfiguration("velocity_control_config").perform(context)
        shutil.copyfile(plant_config, Path(directory)/"mmg.yaml")
        shutil.copyfile(controller_config, Path(directory)/"velocity_control.yaml")
        description = (
            Path(share("robot")) / "urdf/robot.urdf_modified.urdf"
        ).read_text()
        nodes.extend(
            [
                Node(
                    package="dutyed_tf_pub_with_disturbance",
                    executable="dutyed_tf_pub_with_disturbance_node",
                    parameters=[
                        plant_config,
                        {
                            "publish_tf": False,
                            "topic_odom": "/sim/physics/odom",
                            "initial_pose_xyyaw": [
                                value + float(LaunchConfiguration(name).perform(context))
                                for value, name in zip(s.initial, (
                                    "initial_x_offset", "initial_y_offset", "initial_yaw_offset",
                                ))
                            ],
                            "thruster_force_sign": [1.0, 1.0, 1.0, 1.0],
                            **{key: float(LaunchConfiguration(key).perform(context)) for key in WEATHER},
                            "disturbance.seed": seed,
                            "disturbance.sigma_u": 0.12 if disturbance else 0.0,
                            "disturbance.sigma_v": 0.12 if disturbance else 0.0,
                            "disturbance.sigma_r": 0.04 if disturbance else 0.0,
                        },
                    ],
                    output="screen",
                ),
                Node(
                    package="thruster_controller",
                    executable="thruster_controller_node",
                    parameters=[
                        str(Path(share("thruster_controller")) / "config/config.yaml"),
                        controller_config,
                        {
                            "robot_description": description,
                            "control.dob.enable": False,
                            "allocation.wrench_sign": [1.0, 1.0, 1.0],
                            "thrusters.reverse": [False] * 4,
                        },
                    ],
                    output="screen",
                ),
            ]
        )
    return nodes


WEATHER = {"wind_speed_mps": "0.0", "wind_direction_rad": "0.0", "wave_force_n": "0.0",
           "wave_period_s": "3.0", "wave_direction_rad": "1.57"}


def generate_launch_description():
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(key, default_value=value) for key, value in WEATHER.items()],
            DeclareLaunchArgument("task", default_value="task1", choices=[*TASKS, "harbor"]),
            DeclareLaunchArgument(
                "model", default_value="mmg", choices=["kinematic", "mmg"]
            ),
            DeclareLaunchArgument(
                "noise", default_value="false", choices=["false", "true"]
            ),
            DeclareLaunchArgument("with_task2", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("seed", default_value="2026"),
            DeclareLaunchArgument("disturbance", default_value="false"),
            DeclareLaunchArgument("encounter", default_value="head_on"),
            DeclareLaunchArgument("config_dir", default_value=""),
            DeclareLaunchArgument("mmg_config", default_value=""),
            DeclareLaunchArgument("velocity_control_config", default_value=str(Path(share("njord_sim"))/"config/velocity_control.yaml")),
            DeclareLaunchArgument(
                "foxglove", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument("foxglove_port", default_value="8767"),
            DeclareLaunchArgument("foxglove_address", default_value="0.0.0.0"),
            DeclareLaunchArgument("dropout_after", default_value="0.0"),
            DeclareLaunchArgument("opponent_variable_speed", default_value="false", choices=["true", "false"]),
            *[DeclareLaunchArgument(name, default_value="0.0") for name in (
                "initial_x_offset", "initial_y_offset", "initial_yaw_offset",
                "detection_loss_period", "detection_loss_duration",
            )],
            OpaqueFunction(function=launch),
        ]
    )
