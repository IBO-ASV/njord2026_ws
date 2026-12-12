import html
import math
import os
import re
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def task1_origin():
    share = get_package_share_directory("waypoint_publisher")
    with open(os.path.join(share, "config", "task1_waypoints.yaml"), encoding="utf-8") as stream:
        route = yaml.safe_load(stream)
    first = route["task1_config"]["waypoints"][0]
    return float(first["latitude"]), float(first["longitude"])


def task1_initial_heading():
    share = get_package_share_directory("waypoint_publisher")
    with open(os.path.join(share, "config", "task1_waypoints.yaml"), encoding="utf-8") as stream:
        route = yaml.safe_load(stream)
    first, second = route["task1_config"]["waypoints"][:2]
    lat0 = math.radians(float(first["latitude"]))
    east = math.radians(float(second["longitude"]) - float(first["longitude"])) * 6378137.0 * math.cos(lat0)
    north = math.radians(float(second["latitude"]) - float(first["latitude"])) * 6378137.0
    return math.atan2(north, east)


def _name(value, label):
    name = str(value)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name):
        raise ValueError(f"{label} must use letters, digits, and underscores: {name}")
    return name


def _pose(item, label, origin_xy=(0.0, 0.0)):
    xyz = item.get("xyz", [0.0, 0.0, 0.0])
    if not isinstance(xyz, list) or len(xyz) != 3:
        raise ValueError(f"{label}.xyz must contain [x, y, z]")
    x, y, z = [float(v) for v in xyz]
    return [x + origin_xy[0], y + origin_xy[1], z, float(item.get("yaw", 0.0))]


def _color(item, name):
    rgb = item.get("color", [1.0, 0.2, 0.05])
    if not isinstance(rgb, list) or len(rgb) != 3:
        raise ValueError(f"{name}.color must contain RGB values")
    return [min(1.0, max(0.0, float(v))) for v in rgb]


def _object_sdf(item, kind, origin_xy):
    name = _name(item.get("name", ""), kind)
    x, y, z, yaw = _pose(item, name, origin_xy)
    r, g, b = _color(item, name)
    if kind == "buoy":
        z = z or 0.45
        geometry = f"""
          <visual name="body"><geometry><cylinder><radius>0.24</radius><length>0.9</length></cylinder></geometry>
            <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
          </visual>
          <collision name="body_collision"><geometry><cylinder><radius>0.3</radius><length>0.9</length></cylinder></geometry></collision>
          <visual name="top"><pose>0 0 0.52 0 0 0</pose><geometry><sphere><radius>0.16</radius></sphere></geometry>
            <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>"""
    else:
        size = item.get("size", [12.0, 3.0, 1.0])
        if not isinstance(size, list) or len(size) != 3:
            raise ValueError(f"{name}.size must contain [length, width, height]")
        sx, sy, sz = [float(v) for v in size]
        if min(sx, sy, sz) <= 0:
            raise ValueError(f"{name}.size values must be positive")
        z = z or sz / 2.0
        geometry = f"""
          <visual name="dock"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
            <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
          <collision name="dock_collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"""
    return f"""<sdf version="1.9"><model name="{name}"><static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose><link name="link">{geometry}</link>
    </model></sdf>"""


def _traffic_sdf(item, scenario_file):
    collision = item.get("collision_size", [5.0, 2.0, 1.0])
    if not isinstance(collision, list) or len(collision) != 3:
        raise ValueError("collision_size must contain [length, width, height]")
    cx, cy, cz = [float(value) for value in collision]
    if min(cx, cy, cz) <= 0:
        raise ValueError("collision_size values must be positive")

    mesh = item.get("mesh", "")
    if mesh:
        mesh_path = Path(mesh)
        if not mesh_path.is_absolute():
            mesh_path = Path(scenario_file).resolve().parent / mesh_path
        if not mesh_path.is_file():
            raise FileNotFoundError(f"Traffic vessel mesh not found: {mesh_path}")
        mesh_uri = html.escape(mesh_path.resolve().as_uri(), quote=True)
        scale = item.get("mesh_scale", [1.0, 1.0, 1.0])
        if not isinstance(scale, list) or len(scale) != 3:
            raise ValueError("mesh_scale must contain [x, y, z]")
        sx, sy, sz = [float(value) for value in scale]
        visual = f"<mesh><uri>{mesh_uri}</uri><scale>{sx} {sy} {sz}</scale></mesh>"
        visual_material = ""
    else:
        visual = f"<box><size>{cx} {cy} {cz}</size></box>"
        visual_material = (
            "<material><ambient>0.12 0.18 0.22 1</ambient>"
            "<diffuse>0.12 0.18 0.22 1</diffuse></material>"
        )
    return f"""<sdf version='1.9'><model name='{_name(item.get('name', ''), 'traffic_vessels.name')}'>
      <static>false</static><link name='base_link'>
        <kinematic>true</kinematic><gravity>false</gravity>
        <inertial><mass>100</mass><inertia><ixx>100</ixx><iyy>100</iyy><izz>100</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <visual name='hull_visual'><geometry>{visual}</geometry>{visual_material}</visual>
        <collision name='hull_collision'><geometry><box><size>{cx} {cy} {cz}</size></box></geometry></collision>
      </link></model></sdf>"""

def setup_vrx(context):
    # VRX Humble hard-codes the two-thruster H layout in Model.xacro_cmd().
    # Override only the primary WAM-V model to use the upstream four-thruster X layout.
    import vrx_gz.model
    import vrx_gz.bridges
    import vrx_gz.payload_bridges
    # VRX Humble's bridge tables use the pre-Garden ignition.msgs names.
    # Garden publishers use gz.msgs names, so adapt only the bridge type
    # spelling while retaining VRX's topics and ROS message types.
    original_bridge = vrx_gz.bridges.Bridge
    def garden_bridge(*args, **kwargs):
        args = list(args)
        if len(args) > 2:
            args[2] = str(args[2]).replace("ignition.msgs.", "gz.msgs.")
        elif "gz_type" in kwargs:
            kwargs["gz_type"] = str(kwargs["gz_type"]).replace("ignition.msgs.", "gz.msgs.")
        return original_bridge(*args, **kwargs)
    vrx_gz.bridges.Bridge = garden_bridge
    vrx_gz.payload_bridges.Bridge = garden_bridge
    original_xacro_cmd = vrx_gz.model.Model.xacro_cmd
    original_popen = vrx_gz.model.subprocess.Popen
    sensor_profile = LaunchConfiguration("sensor_profile").perform(context).lower()
    if sensor_profile not in ("full", "wsl_light", "pcl_light"):
        raise ValueError("sensor_profile must be full, wsl_light, or pcl_light")
    def xacro_cmd_with_four_thrusters(model):
        def select_x_layout(command, *args, **kwargs):
            if model.model_name == "wamv" and command and command[0] == "xacro":
                command = [arg.replace("thruster_config:=H", "thruster_config:=X")
                               .replace("vrx_sensors_enabled:=true",
                                        f"vrx_sensors_enabled:={str(sensors_enabled and sensor_profile in ('full', '')).lower()}")
                           for arg in command]
                command.append("ground_truth_enabled:=true")
                if sensors_enabled and sensor_profile in ("wsl_light", "pcl_light"):
                    # Disable cameras for WSL. pcl_light retains the actual Gazebo
                    # LiDAR; wsl_light uses the scenario point-cloud adapter.
                    lidar_enabled = "true" if sensor_profile == "pcl_light" else "false"
                    command.extend([
                        "camera_enabled:=false", "gps_enabled:=true",
                        "imu_enabled:=true", f"lidar_enabled:={lidar_enabled}",
                    ])
            return original_popen(command, *args, **kwargs)
        vrx_gz.model.subprocess.Popen = select_x_layout
        try:
            command = original_xacro_cmd(model)
            if sensor_profile == "wsl_light":
                # Keep the simulated sensors, but lower camera rendering cost
                # so Nav2 and collision_monitor can keep up under WSL.
                model_dir = os.path.join(
                    get_package_share_directory("vrx_gazebo"), "models", model.model_name
                )
                model_urdf = os.path.join(model_dir, "tmp", "model.urdf")
                with open(model_urdf, encoding="utf-8") as stream:
                    urdf = stream.read()
                # Retain VRX's GPU LiDAR (required by Garden), but reduce its
                # samples and rate for headless WSL runs.
                urdf = urdf.replace("<update_rate>10</update_rate>", "<update_rate>1.0</update_rate>")
                urdf = urdf.replace("<samples>1875.0</samples>", "<samples>128.0</samples>")
                with open(model_urdf, "w", encoding="utf-8") as stream:
                    stream.write(urdf)
            return command
        finally:
            vrx_gz.model.subprocess.Popen = original_popen
    vrx_gz.model.Model.xacro_cmd = xacro_cmd_with_four_thrusters
    task = LaunchConfiguration("task").perform(context)
    sensors_enabled = LaunchConfiguration("enable_vrx_sensors").perform(context).lower() == "true"
    task2_backend = LaunchConfiguration("task2_perception_backend").perform(context).lower()
    if task2_backend not in ("pcl", "lite"):
        raise ValueError("task2_perception_backend must be pcl or lite")
    scenario_file = LaunchConfiguration("scenario").perform(context)
    use_builtin_scenario = not scenario_file
    if not scenario_file:
        scenario_files = {
            "training": "njord_training.yaml",
            "task1": "task1.yaml",
            "task2": "task2.yaml",
            "task3": "task3.yaml",
            "task3_1": "task3.yaml",
            "task3_2": "task3.yaml",
        }
        if task not in scenario_files:
            raise ValueError(f"Unknown VRX task {task!r}; choose training, task1, task2, task3, task3_1, or task3_2")
        scenario_file = os.path.join(
            get_package_share_directory("njord_simulation"), "config", "vrx_scenarios", scenario_files[task]
        )
    with open(scenario_file, encoding="utf-8") as stream:
        scenario = yaml.safe_load(stream) or {}
    if not isinstance(scenario, dict):
        raise ValueError("Scenario YAML root must be a mapping")
    if task == "task1":
        # Keep sensor GPS and the unchanged Task 1 waypoint YAML on one datum.
        # The scenario file's previous Trondheim datum was left over from Task 2.
        scenario["gps_origin"] = list(task1_origin())
    if task == "task3_2" and LaunchConfiguration("scenario").perform(context) == "":
        scenario["primary_vessel"]["yaw"] = math.pi
        scenario["gps_origin"] = [63.4411333333, 10.4242305556]
    raw_origin = scenario.get("origin_xy", [0.0, 0.0])
    if not isinstance(raw_origin, list) or len(raw_origin) != 2:
        raise ValueError("origin_xy must contain [x, y] in Gazebo world coordinates")
    origin_xy = [float(value) for value in raw_origin]
    world = str(scenario.get("world", "sydney_regatta"))
    if not re.fullmatch(r"[A-Za-z0-9_/-]+", world) or world.endswith(".sdf"):
        raise ValueError("world must be a VRX world name without the .sdf suffix")

    primary = scenario.get("primary_vessel", {})
    if task == "task1" and use_builtin_scenario:
        # Align the WAM-V's initial bow with the first surveyed GPS leg.
        primary["yaw"] = task1_initial_heading()
    # Task route GPS7 / GPS10 are the geographic origin, so spawn the boat 2 m
    # before that start checkpoint. This keeps the surveyed YAML coordinates
    # intact while giving Nav2 a real first leg instead of a zero-length goal.
    if task == "task3_1":
        primary["xyz"] = [-2.0, 0.0, 0.0]
        primary["yaw"] = 0.0
    elif task == "task3_2":
        primary["xyz"] = [2.0, 0.0, 0.0]
        primary["yaw"] = math.pi
    name = _name(primary.get("name", "wamv"), "primary_vessel.name")
    pose = _pose(primary, "primary_vessel", origin_xy)
    models = [{
        "model_name": name, "model_type": "wam-v",
        "position": {"xyz": pose[:3], "rpy": [0.0, 0.0, pose[3]]},
    }]
    for vessel in scenario.get("other_vessels", []):
        vessel_name = _name(vessel.get("name", ""), "other_vessels.name")
        vessel_pose = _pose(vessel, vessel_name, origin_xy)
        models.append({
            "model_name": vessel_name, "model_type": "wam-v",
            "position": {"xyz": vessel_pose[:3], "rpy": [0.0, 0.0, vessel_pose[3]]},
        })
    with tempfile.NamedTemporaryFile(mode="w", prefix="njord_vrx_", suffix="_models.yaml",
                                     delete=False) as config:
        yaml.safe_dump(models, config, sort_keys=False)
        model_config = config.name

    vrx_share = get_package_share_directory("vrx_gz")
    competition = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(vrx_share, "launch", "competition.launch.py")),
        launch_arguments={
            "world": world, "headless": LaunchConfiguration("headless"),
            "paused": LaunchConfiguration("paused"), "config_file": model_config,
        }.items(),
    )

    # VRX Humble does not reliably expose Garden PointCloudPacked through
    # its generated model bridge, so add an explicit Garden -> ROS bridge.
    lidar_topic = f"/world/{world}/model/wamv/link/wamv/base_link/sensor/lidar_wamv_sensor/scan/points"
    pointcloud_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        name="vrx_lidar_pointcloud_bridge", output="screen",
        arguments=[f"{lidar_topic}@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"],
        remappings=[(lidar_topic, "/wamv/sensors/lidars/lidar_wamv_sensor/points")],
        condition=IfCondition(LaunchConfiguration("enable_vrx_sensors")),
    )
    ground_truth_topic = "/model/wamv/odometry"
    ground_truth_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        name="vrx_ground_truth_odometry_bridge", output="screen",
        arguments=[f"{ground_truth_topic}@nav_msgs/msg/Odometry[gz.msgs.Odometry"],
        remappings=[(ground_truth_topic, "/wamv/sensors/position/ground_truth_odometry")],
    )
    scene_pointcloud = Node(
        package="njord_simulation", executable="vrx_scene_pointcloud",
        name="vrx_scene_pointcloud", output="screen",
        parameters=[{
            "use_sim_time": True, "scenario_file": scenario_file,
            "origin_x": origin_xy[0], "origin_y": origin_xy[1],
            "primary_world_x": pose[0], "primary_world_y": pose[1],
            "primary_yaw": 0.0 if task == "task1" else pose[3],
            "topic": ("/livox/lidar" if task == "task2" and sensor_profile == "wsl_light" else f"/{name}/sensors/lidars/lidar_wamv_sensor/points"),
            "update_rate_hz": 5.0, "max_range_m": 80.0,
            "horizontal_samples": 360, "vertical_samples": 8,
            "sensor_x": 0.5, "sensor_z": 0.8,
            "motion_start_offset_s": 14.0 if task == "task2" else 0.0,
        }],
    )
    spawns = []
    for kind in ("buoy", "dock"):
        for item in scenario.get(f"{kind}s", []):
            obj_name = _name(item.get("name", ""), kind)
            spawns.append(Node(
                package="ros_gz_sim", executable="create", output="screen",
                arguments=["-world", world, "-string", _object_sdf(item, kind, origin_xy),
                           "-name", obj_name, "-allow_renaming", "false"],
            ))
    gps_origin = scenario.get("gps_origin")
    if gps_origin is None:
        lat, lon = task1_origin()
    elif not isinstance(gps_origin, list) or len(gps_origin) != 2:
        raise ValueError("gps_origin must contain [latitude, longitude]")
    else:
        lat, lon = [float(value) for value in gps_origin]
    task_sensor_aliases = task in ("task1", "task3", "task3_1", "task3_2")
    adapter = Node(
        package="njord_simulation", executable="vrx_sensor_adapter",
        name="vrx_sensor_adapter", output="screen",
        parameters=[{"use_sim_time": True, "gps_origin_lat": lat, "gps_origin_lon": lon,
                     "gps_input_topic": f"/{name}/sensors/gps/gps/fix",
                     "imu_input_topic": f"/{name}/sensors/imu/imu/data",
                     "pointcloud_input_topic": f"/{name}/sensors/lidars/lidar_wamv_sensor/points",
                     "gps_output_topic": "/vrx/sensor/vehicle_gnss/fix/raw" if task_sensor_aliases else "/sensor/vehicle_gnss/fix/raw",
                     "gps_alias_topic": "/vrx/gps/fix" if task_sensor_aliases else "/gps/fix",
                     "imu_output_topic": "/vrx/wit/imu" if task_sensor_aliases else "/wit/imu",
                     "imu_alias_topic": "/vrx/livox/imu" if task_sensor_aliases else "/livox/imu"}],
    )
    control_adapter = Node(
        package="njord_simulation", executable="vrx_control_adapter",
        name="vrx_control_adapter", output="screen",
        parameters=[{"use_sim_time": True, "world_x": pose[0], "world_y": pose[1], "world_yaw": 0.0 if task == "task1" else pose[3], "publish_odom": True,
                     "odometry_topic": f"/{name}/sensors/position/ground_truth_odometry", "force_scale": float(LaunchConfiguration("force_scale").perform(context))}],
    )
    traffic = scenario.get("traffic_vessels", [])
    traffic_spawns = []
    motion_nodes = []
    if traffic:
        for vessel in traffic:
            vessel_name = _name(vessel.get("name", ""), "traffic_vessels.name")
            x, y, z, yaw = _pose(vessel, vessel_name, origin_xy)
            motion = vessel.get("motion", {})
            traffic_spawns.append(Node(
                package="ros_gz_sim", executable="create", output="screen",
                arguments=["-world", world, "-string", _traffic_sdf(vessel, scenario_file),
                           "-name", vessel_name, "-allow_renaming", "false",
                           "-x", str(x), "-y", str(y), "-z", str(z), "-Y", str(yaw)],
            ))
            motion_nodes.append(Node(
                package="njord_simulation", executable="straight_line_vessel",
                name=f"straight_line_{vessel_name}", output="screen",
                parameters=[{
                    "world": world, "entity_name": vessel_name,
                    "x": x, "y": y, "z": z, "yaw": yaw,
                    "start_delay_s": float(motion.get("start_delay_s", 0.0)),
                    "speed_mps": float(motion.get("speed_mps", 1.0)),
                    "duration_s": float(motion.get("duration_s", 30.0)),
                }],
            ))

    actions = [competition]
    if spawns or traffic_spawns:
        actions.append(TimerAction(period=12.0, actions=spawns + traffic_spawns))
    if motion_nodes:
        actions.append(TimerAction(period=14.0, actions=motion_nodes))
    actions.extend([adapter, control_adapter, ground_truth_bridge])
    if task == "task2" and sensors_enabled:
        if task2_backend == "lite":
            # Lightweight LiDAR-only recognizer retained as an optional fallback.
            actions.append(Node(
                package="njord_simulation", executable="task2_vessel_recognition",
                name="task2_vessel_recognition", output="screen",
                parameters=[{
                    "use_sim_time": True, "input_topic": "/livox/lidar",
                    "map_frame": "map", "opponent_frame": "opponent_vessel",
                    "twist_topic": "/other_ship/twist",
                    "status_topic": "/task2/opponent_detected",
                    "marker_topic": "/task2/opponent_recognition_markers",
                    "cluster_tolerance_m": 0.9, "min_points": 6,
                    "min_horizontal_span_m": 0.9, "max_horizontal_span_m": 8.0,
                    "min_speed_mps": 0.35, "max_speed_mps": 3.0,
                    "confirm_hits": 3, "association_distance_m": 4.0,
                    "track_timeout_s": 2.0,
                    "size_prior_length_m": 2.0, "size_prior_width_m": 1.2,
                }],
            ))
        else:
            task2_perception_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory("task2_perception"),
                    "launch", "task2_perception.launch.py")),
                launch_arguments={
                    "params_file": os.path.join(get_package_share_directory("njord_simulation"), "config", "task2_pcl_sim_perception.yaml"),
                    "enable_cloud_filter": "true",
                    "enable_opponent_selector": "true",
                    "enable_buoy_selector": "false",
                    "use_sim_time": "true",
                    "ego_odom_topic": "/odom",
                    "map_frame": "map",
                    "base_frame": "base_link",
                    "motion_filter_mode": "straight_line",
                }.items(),
            )
            pcl_pipeline_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory("ship_perception_bringup"),
                    "launch", "classical_pipeline.launch.py")),
                launch_arguments={
                    "preprocessing_config_file": os.path.join(get_package_share_directory("njord_simulation"), "config", "task2_pcl_sim_preprocessing.yaml"),
                    "tracker_config_file": os.path.join(get_package_share_directory("njord_simulation"), "config", "task2_pcl_sim_tracker.yaml"),
                    "segmentation_config_file": os.path.join(get_package_share_directory("njord_simulation"), "config", "task2_pcl_sim_segmentation.yaml"),
                    "lidar_topic": "/task2/points_filtered",
                    "ego_odom_topic": "/odom",
                    "motion_mode": "straight_line",
                    "cluster_min_horizontal_size": "0.6",
                }.items(),
            )
            # Reuse the real PCL tracker and Task2 selector with simulation time.
            actions.append(GroupAction(scoped=True, actions=[
                SetParameter(name="use_sim_time", value=True),
                task2_perception_launch,
                pcl_pipeline_launch,
            ]))
    if sensors_enabled:
        if sensor_profile == "full":
            actions.append(pointcloud_bridge)
        else:
            actions.append(scene_pointcloud)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "task", default_value="training",
            description="Built-in VRX scenario: training, task1, task2, task3, task3_1, or task3_2",
        ),
        DeclareLaunchArgument("scenario", default_value="", description="Optional custom scenario YAML override"),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("force_scale", default_value="5.0", description="Scale Njord thruster forces for VRX hull dynamics"),
        DeclareLaunchArgument("enable_vrx_sensors", default_value="true",
                              description="Enable VRX camera/GNSS/IMU/LiDAR sensors"),
        DeclareLaunchArgument("sensor_profile", default_value="wsl_light",
                              description="full enables all VRX sensors; pcl_light enables actual LiDAR/GNSS/IMU without cameras; wsl_light uses low-load scene clouds"),
        DeclareLaunchArgument("task2_perception_backend", default_value="pcl",
                              description="Task2 recognition backend: pcl (real pipeline) or lite (lightweight simulator node)"),
        DeclareLaunchArgument("paused", default_value="False"),
        OpaqueFunction(function=setup_vrx),
    ])



