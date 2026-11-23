import html
import math
import os
import re
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def task1_origin():
    share = get_package_share_directory("waypoint_publisher")
    with open(os.path.join(share, "config", "task1_waypoints.yaml"), encoding="utf-8") as stream:
        route = yaml.safe_load(stream)
    first = route["task1_config"]["waypoints"][0]
    return float(first["latitude"]), float(first["longitude"])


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
        visual = "<box><size>5.0 2.0 0.8</size></box>"
        visual_material = (
            "<material><ambient>0.12 0.18 0.22 1</ambient>"
            "<diffuse>0.12 0.18 0.22 1</diffuse></material>"
        )
    collision = item.get("collision_size", [5.0, 2.0, 1.0])
    if not isinstance(collision, list) or len(collision) != 3:
        raise ValueError("collision_size must contain [length, width, height]")
    cx, cy, cz = [float(value) for value in collision]
    if min(cx, cy, cz) <= 0:
        raise ValueError("collision_size values must be positive")
    return f"""<sdf version='1.9'><model name='{_name(item.get('name', ''), 'traffic_vessels.name')}'>
      <static>false</static><link name='base_link'>
        <kinematic>true</kinematic><gravity>false</gravity>
        <inertial><mass>100</mass><inertia><ixx>100</ixx><iyy>100</iyy><izz>100</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <visual name='hull_visual'><geometry>{visual}</geometry>{visual_material}</visual>
        <collision name='hull_collision'><geometry><box><size>{cx} {cy} {cz}</size></box></geometry></collision>
      </link></model></sdf>"""


def setup_vrx(context):
    task = LaunchConfiguration("task").perform(context)
    scenario_file = LaunchConfiguration("scenario").perform(context)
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
    adapter = Node(
        package="njord_simulation", executable="vrx_sensor_adapter",
        name="vrx_sensor_adapter", output="screen",
        parameters=[{"use_sim_time": True, "gps_origin_lat": lat, "gps_origin_lon": lon}],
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
    actions.append(adapter)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "task", default_value="training",
            description="Built-in VRX scenario: training, task1, task2, task3, task3_1, or task3_2",
        ),
        DeclareLaunchArgument("scenario", default_value="", description="Optional custom scenario YAML override"),
        DeclareLaunchArgument("headless", default_value="True"),
        DeclareLaunchArgument("paused", default_value="False"),
        OpaqueFunction(function=setup_vrx),
    ])
