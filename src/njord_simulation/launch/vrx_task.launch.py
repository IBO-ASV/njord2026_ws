import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    vrx = get_package_share_directory("njord_simulation")
    robot = get_package_share_directory("robot")
    task = LaunchConfiguration("task")
    task2_condition = IfCondition(PythonExpression([chr(39), task, chr(39) + " == " + chr(39) + "task2" + chr(39)]))
    task2_dynamics_condition = IfCondition(PythonExpression([chr(39), task, chr(39) + " == " + chr(39) + "task2" + chr(39) + " and " + chr(39), LaunchConfiguration("use_dutyed_task2_odom"), chr(39) + " == " + chr(39) + "true" + chr(39)]))
    scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(vrx, "launch", "vrx_sensors.launch.py")),
        launch_arguments={"task": task, "headless": LaunchConfiguration("headless"),
                         "enable_vrx_sensors": LaunchConfiguration("enable_vrx_sensors"),
                         "sensor_profile": LaunchConfiguration("sensor_profile"),
                         "task2_perception_backend": LaunchConfiguration("task2_perception_backend"),
                         "force_scale": LaunchConfiguration("force_scale")}.items())
    # The real task1 waypoint publisher uses /fromLL exactly as the vessel does.
    waypoint_share = get_package_share_directory("waypoint_publisher")
    import yaml
    with open(os.path.join(waypoint_share, "config", "task1_waypoints.yaml"), encoding="utf-8") as stream:
        route = yaml.safe_load(stream)
    gps0 = route["task1_config"]["waypoints"][0]
    gps_datum = [float(gps0["latitude"]), float(gps0["longitude"]), 0.0]
    from_ll = Node(
        package="robot_localization", executable="navsat_transform_node",
        name="vrx_task1_navsat_transform", output="screen",
        parameters=[{"world_frame": "map", "use_sim_time": True, "frequency": 10.0,
                     "magnetic_declination_radians": 0.0, "yaw_offset": 0.0,
                     "zero_altitude": True, "broadcast_utm_transform": False,
                     "publish_filtered_gps": False, "use_odometry_yaw": True,
                     "wait_for_datum": True, "datum": gps_datum}],
        remappings=[("gps/fix", "/sensor/vehicle_gnss/fix/raw"),
                    ("odometry/filtered", "/odom"),
                    ("odometry/gps", "/simulation/geodetic_odometry")],
        condition=IfCondition(PythonExpression(["'", task, "' == 'task1'"])))
    # Select the competition task through the same run_agx_pair task argument.
    task1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("task1_sim"), "launch", "task1_sim.launch.py")),
        launch_arguments={"use_dynamics": "false", "use_sensor_noise": "true",
                          "use_validator": "false", "use_foxglove_bridge": "false", "use_sim_time": "true",
                          "sim_true_north_yaw_rad": "1.5707963267948966",
                          "allocation_wrench_sway_sign": "1.0", "allocation_wrench_yaw_sign": "1.0",
                          "sim_gps_origin_lat": str(gps_datum[0]),
                          "sim_gps_origin_lon": str(gps_datum[1]),
                          # VRX publishes map->odom truth directly; avoid
                          # running the hardware GNSS EKF as a second TF authority.
                          "use_global_ekf": "false",
                          "nav2_delay": LaunchConfiguration("nav2_delay"),
                          "goal_delay": LaunchConfiguration("goal_delay")}.items(),
        condition=IfCondition(PythonExpression(["'", task, "' == 'task1'"])))
    task2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("task2_sim"), "launch", "task2_sim.launch.py")),
        launch_arguments={"use_cmd_vel_kinematics": "false", "use_sensor_noise": "false",
                          "use_sim_time": "true", "enable_opponent_vessel": "true", "enable_opponent_twist_from_tf": "false",
                          "opponent_frame_id": "sim_opponent_vessel_truth"}.items(),
        condition=task2_condition)
    task2_dynamics = Node(
        package="dutyed_tf_pub_with_disturbance",
        executable="dutyed_tf_pub_with_disturbance_node",
        name="vrx_task2_hull_odometry", output="screen",
        parameters=[os.path.join(get_package_share_directory("dutyed_tf_pub_with_disturbance"), "config", "node_config.yaml"),
                    {"publish_tf": True, "initial_pose_xyyaw": [0.0, 0.0, 0.0],
                     "thruster_force_sign": [1.0, -1.0, 1.0, -1.0]}],
        condition=task2_dynamics_condition)
    task3_waypoint_file = os.path.join(
        get_package_share_directory("waypoint_publisher"), "config", "task3_waypoints.yaml")
    with open(task3_waypoint_file, encoding="utf-8") as stream:
        task3_routes = yaml.safe_load(stream)
    gps7 = next(wp for wp in task3_routes["task3_1_config"]["waypoints"] if str(wp["id"]) == "7")
    gps10 = next(wp for wp in task3_routes["task3_2_config"]["waypoints"] if str(wp["id"]) == "10")
    task3_from_ll_1 = Node(
        package="robot_localization", executable="navsat_transform_node",
        name="vrx_task3_1_navsat_transform", output="screen",
        parameters=[{"world_frame": "map", "use_sim_time": True, "frequency": 10.0,
                     "magnetic_declination_radians": 0.0, "yaw_offset": -0.1,
                     "zero_altitude": True, "broadcast_utm_transform": False,
                     "publish_filtered_gps": False, "use_odometry_yaw": True,
                     "wait_for_datum": True,
                     "datum": [float(gps7["latitude"]), float(gps7["longitude"]), 0.0]}],
        remappings=[("gps/fix", "/sensor/vehicle_gnss/fix/raw"),
                    ("odometry/filtered", "/odom"),
                    ("odometry/gps", "/simulation/task3_1_geodetic_odometry")],
        condition=IfCondition(PythonExpression([chr(39), task, chr(39) + " == " + chr(39) + "task3_1" + chr(39)])))
    task3_from_ll_2 = Node(
        package="robot_localization", executable="navsat_transform_node",
        name="vrx_task3_2_navsat_transform", output="screen",
        parameters=[{"world_frame": "map", "use_sim_time": True, "frequency": 10.0,
                     "magnetic_declination_radians": 0.0, "yaw_offset": 0.6,
                     "zero_altitude": True, "broadcast_utm_transform": False,
                     "publish_filtered_gps": False, "use_odometry_yaw": True,
                     "wait_for_datum": True,
                     "datum": [float(gps10["latitude"]), float(gps10["longitude"]), 0.0]}],
        remappings=[("gps/fix", "/sensor/vehicle_gnss/fix/raw"),
                    ("odometry/filtered", "/odom"),
                    ("odometry/gps", "/simulation/task3_2_geodetic_odometry")],
        condition=IfCondition(PythonExpression([chr(39), task, chr(39) + " == " + chr(39) + "task3_2" + chr(39)])))
    task3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("task3_sim"), "launch", "task3_sim.launch.py")),
        launch_arguments={"use_dynamics": "false", "task_type": task,
                          "use_sim_time": "true",
                          "nav2_delay": LaunchConfiguration("nav2_delay"),
                          "goal_delay": LaunchConfiguration("goal_delay"),
                          "run_full_sequence": "false"}.items(),
        condition=IfCondition(PythonExpression(["'", task, "' in ['task3_1', 'task3_2']"])))
    # Task 2's MPPI output is routed through the shared four-thruster driver.
    with open(os.path.join(robot, "urdf", "robot.urdf_modified.urdf"), encoding="utf-8") as stream:
        robot_description = stream.read()
    thruster = Node(package="thruster_driver", executable="thruster_driver_node", name="thruster_driver_node",
                    output="screen", parameters=[os.path.join(get_package_share_directory("thruster_driver"), "config", "config.yaml"),
                    {"robot_description": robot_description, "control.dob.enable": False,
                     "control.use_velocity_feedback": False,
                     "allocation.wrench_sign": [1.0, 1.0, 1.0],
                     "topics.feedback_odometry": "/odom"}],
                    condition=task2_condition)
    mux = Node(package="twist_mux", executable="twist_mux", name="twist_mux",
               parameters=[os.path.join(robot, "config", "twist_mux.yaml")],
               remappings=[("cmd_vel_out", "/cmd_vel")], output="screen", condition=task2_condition)
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="task1",
                              choices=["task1", "task2", "task3_1", "task3_2"]),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("enable_vrx_sensors", default_value="true"),
        DeclareLaunchArgument("sensor_profile", default_value="wsl_light"),
        DeclareLaunchArgument("task2_perception_backend", default_value="pcl"),
        DeclareLaunchArgument("force_scale", default_value="5.0"),
        DeclareLaunchArgument("use_dutyed_task2_odom", default_value="false",
                              description="Use the legacy Task 2 dynamics node instead of VRX truth odometry"),
        DeclareLaunchArgument("nav2_delay", default_value="30.0",
                              description="Wait for VRX odometry/TF before bringing up Nav2 in Task 1"),
        DeclareLaunchArgument("goal_delay", default_value="35.0",
                              description="Wait until Nav2 is active before sending Task 1 waypoints"),
        scene,
        from_ll,
        task1, task2, task2_dynamics, task3_from_ll_1, task3_from_ll_2, task3, thruster, mux])

