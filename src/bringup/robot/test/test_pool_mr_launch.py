"""Exercise the actual launch substitutions without starting hardware."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[1]


def load_launch(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / "launch" / f"{name}.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("enabled", [False, True])
def test_pool_inputs(enabled):
    context = LaunchContext()
    context.launch_configurations.update(
        ego_odom_source="external",
        own_odom_topic="/odometry/filtered/local",
        perception_world_frame="odom",
        corridor_enabled="false",
        profile="task3",
        params_file="",
        enable_collision_monitor="true",
        nav_to_pose_bt_xml=str(
            ROOT / "config/navigate_to_pose_w_replanning_and_recovery.xml"
        ),
        nav_through_poses_bt_xml=str(
            ROOT / "config/navigate_through_poses_w_replanning_and_recovery.xml"
        ),
    )
    if enabled:
        context.launch_configurations.update(pool_mr="true")
    for action in load_launch("task2_jetson_autonomy")._task2_parameters(context):
        action.execute(context)
    path = Path(context.launch_configurations["task2_params_file"])
    params = yaml.safe_load(path.read_text())
    assert params["task2_cloud_filter"]["ros__parameters"]["input_topic"] == (
        "/mr/merged_points" if enabled else "/livox/lidar"
    )
    navigation, _ = load_launch("nav2")._launch_nav2(context, str(ROOT))
    source = dict(navigation.launch_arguments)["params_file"]
    path = Path(source.perform(context))
    params = yaml.safe_load(path.read_text())
    for name in ["local_costmap", "global_costmap"]:
        layer = params[name][name]["ros__parameters"]["obstacle_layer"]
        assert ("pool_objects" in layer["observation_sources"]) == enabled
        assert layer["pointcloud"]["topic"] == "/pointcloud"
        if enabled:
            assert layer["pool_objects"]["topic"] == "/mr/points"
