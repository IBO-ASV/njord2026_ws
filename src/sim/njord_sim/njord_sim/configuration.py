"""Generate sim-only overrides without touching deployed vehicle configuration."""

import json
import math
from dataclasses import asdict
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share

from .scenario import HARBOR_TASKS, scenario


def configurations(task_id, directory, with_task2=False):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    s = scenario(task_id)
    (directory / "scenario.json").write_text(json.dumps(asdict(s), indent=2))
    docking = task_id in ("harbor", "task3_1", "task3_2", "task4")
    base = (
        Path(share("robot")) / "config/nav2_params_task3_jazzy.yaml"
        if docking
        else Path(share("task1_sim")) / "config/task1_nav2_params_jazzy.yaml"
    )
    nav = yaml.safe_load(base.read_text())
    nav["bt_navigator"]["ros__parameters"].update(
        global_frame="odom",
        odom_topic="/odometry/filtered/local",
        default_server_timeout=1000,
        default_cancel_timeout=250,  # Allow the 15 Hz controller to acknowledge cancellation.
        wait_for_service_timeout=2000,
    )
    controller = nav["controller_server"]["ros__parameters"]
    controller["enable_stamped_cmd_vel"] = False
    controller["controller_frequency"] = 15.0
    controller["progress_checker_plugins"] = ["progress_checker"]
    controller["progress_checker"] = {
        "plugin": "nav2_controller::SimpleProgressChecker",
        "required_movement_radius": 0.15,
        "movement_time_allowance": 45.0,
    }
    if task_id == "task2" or with_task2:
        params = Path(share("robot")) / "config/nav2_params_task2_jazzy.yaml"
        plugin = "Task2MPPI" if with_task2 else "FollowPath"
        if with_task2:
            controller["controller_plugins"].append(plugin)
        controller[plugin] = yaml.safe_load(params.read_text())["controller_server"][
            "ros__parameters"
        ]["FollowPath"]
        tracker = controller[plugin]
        tracker["CostCritic"]["consider_footprint"] = True  # Polygon footprint below.
        dt = 1.0 / controller["controller_frequency"]
        tracker["time_steps"] = round(tracker["time_steps"] * tracker["model_dt"] / dt)
        tracker["model_dt"] = dt
    controller["odom_topic"] = "/odometry/filtered/local"
    if docking:
        controller["general_goal_checker"]["xy_goal_tolerance"] = 0.15
        controller["general_goal_checker"]["yaw_goal_tolerance"] = math.radians(5)
        strict = [
            w for w in s.route.waypoints if w.waypoint_type in ("dock", "dock_approach")
        ]
        controller["general_goal_checker"]["heading_required_goal_xs"] = [
            w.x for w in strict
        ]
        controller["general_goal_checker"]["heading_required_goal_ys"] = [
            w.y for w in strict
        ]
    else:
        controller["general_goal_checker"] = {
            "plugin": "nav2_controller::SimpleGoalChecker",
            "xy_goal_tolerance": 0.7,
            "yaw_goal_tolerance": 6.28,
            "stateful": True,
        }
    nav["planner_server"]["ros__parameters"]["GridBased"][
        "use_final_approach_orientation"
    ] = False
    xs = [w.x for w in s.route.waypoints] + [x for x, y, _ in s.buoys]
    ys = [w.y for w in s.route.waypoints] + [y for x, y, _ in s.buoys]
    for name in ("local_costmap", "global_costmap"):
        p = nav[name][name]["ros__parameters"]
        p.update(
            global_frame="odom",
            update_frequency=5.0,
            publish_frequency=2.0,
            resolution=0.1,
            footprint="[[0.75,0.5],[0.75,-0.5],[-0.75,-0.5],[-0.75,0.5]]",
            footprint_padding=0.1,
            plugins=["obstacle_layer", "inflation_layer"],
        )
        if name == "global_costmap":
            p.update(
                width=int(max(xs) - min(xs) + 30),
                height=int(max(ys) - min(ys) + 30),
                origin_x=float(min(xs) - 15),
                origin_y=float(min(ys) - 15),
            )
        else:
            p.update(width=16, height=16)
        p["obstacle_layer"] = {
            "plugin": "nav2_costmap_2d::ObstacleLayer",
            "observation_sources": "physical walls",
            "physical": {
                "topic": "/sim_obstacles",
                "data_type": "PointCloud2",
                "sensor_frame": "base_link",
                "marking": True,
                "clearing": True,
                "obstacle_max_range": 100.0,
                "raytrace_max_range": 100.0,
                "max_obstacle_height": 2.0,
                "min_obstacle_height": 0.2,
            },
            "walls": {
                "topic": "/virtual_obstacles",
                "data_type": "PointCloud2",
                "sensor_frame": "base_link",
                "marking": True,
                "clearing": True,
                "obstacle_max_range": 100.0,
                "raytrace_max_range": 100.0,
                "max_obstacle_height": 2.0,
                "min_obstacle_height": -0.1,
            },
        }
        if task_id == "task2":
            # Jazzy checks publication deadlines inside the 5 Hz update loop.
            # Request faster than that loop so every update is published (~5 Hz),
            # without changing controller/update timing or forcing full grids.
            p["publish_frequency"] = 10.0
            p["always_send_full_costmap"] = False
            p["obstacle_layer"]["observation_sources"] += " free_space"
            p["obstacle_layer"]["free_space"] = {
                "topic": "/sim/costmap_clearing_scan",
                "data_type": "LaserScan",
                "sensor_frame": "base_link",
                "marking": False,
                "clearing": True,
                "raytrace_min_range": 0.0,
                "raytrace_max_range": 100.0,
                "min_obstacle_height": -0.1,
                "max_obstacle_height": 0.1,
                "observation_persistence": 0.0,
            }
        p["inflation_layer"] = {
            "plugin": "nav2_costmap_2d::InflationLayer",
            "inflation_radius": 1.2,
            "cost_scaling_factor": 3.0,
        }
    # Route every command through canonical arbitration, using unstamped Twist.
    for n in (
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "bt_navigator",
    ):
        nav.setdefault(n, {}).setdefault("ros__parameters", {})[
            "enable_stamped_cmd_vel"
        ] = False
    nav["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[1.1, 0.5, 0.65],
        min_velocity=[-0.5, -0.5, -0.65],
        max_accel=[0.5, 0.5, 0.7],
        max_decel=[-0.5, -0.5, -0.7],
    )
    collision = nav["collision_monitor"]["ros__parameters"]
    collision.update(
        observation_sources=["physical"],
        polygons=["FootprintApproach"],
        source_timeout=1.0,
        base_shift_correction=False,
    )
    collision["physical"] = {
        "type": "pointcloud",
        "topic": "/sim_obstacles",
        "min_height": -0.5,
        "max_height": 2.0,
        "enabled": True,
    }
    collision["FootprintApproach"] = {
        "type": "polygon",
        "action_type": "approach",
        "footprint_topic": "/local_costmap/published_footprint",
        "time_before_collision": 0.6,
        "simulation_time_step": 0.1,
        "min_points": 3,
        "max_points": 3,
        "visualize": False,
        "enabled": True,
    }
    if docking:
        nav["smoother_server"]["ros__parameters"]["natural_cubic_spline"][
            "path_point_spacing"
        ] = 0.1
    navfile = directory / "nav2.yaml"
    navfile.write_text(yaml.safe_dump(nav))
    policy = yaml.safe_load(
        (Path(share("motion_supervisor")) / "config/control_policy.yaml").read_text()
    )
    common = policy["control_policy"]["common"]
    if task_id == "harbor":
        policy["control_policy"]["health_signals"].append("driver_heartbeat")
        common["require_driver_heartbeat"] = True
    common.update(
        require_nav2_ready=True,
        require_task_ready=True,
        require_localization_heartbeat=True,
    )
    policyfile = directory / "control.yaml"
    policyfile.write_text(yaml.safe_dump(policy))
    registry = yaml.safe_load(
        (Path(share("mission_manager")) / "config/task_registry.yaml").read_text()
    )
    keys = HARBOR_TASKS if task_id == "harbor" else (task_id,)
    if with_task2:
        keys += ("task2",)
    for key in keys:
        entry = registry["tasks"][key]
        if task_id == "harbor":
            entry["nav2_profile"] = "task3"
            if key == "task2_bak":
                continue  # Registry already points to the geodetic fallback route.
            s = scenario(key)
        filename = f"{key}.yaml" if task_id == "harbor" else "route.yaml"
        if key == "task2":
            entry.setdefault("features", {})["buoy_perception"] = True
        # Store a fully geodetic sim route next to its private registry.
        entry.update(
            route_package="",
            route=filename,
            route_key="sim_route",
            frame_id=s.route.frame_id,
        )
        raw = {
            "frame_id": s.route.frame_id,
            "waypoints": [
                {
                    "id": w.waypoint_id,
                    "competition_id": w.competition_id,
                    "latitude": w.latitude,
                    "longitude": w.longitude,
                    "yaw": w.yaw,
                    "type": w.waypoint_type,
                    "name": w.name,
                }
                for w in s.route.waypoints
            ],
            "stages": dict(s.route.stages),
            "full_sequence_stages": dict(s.route.full_sequence_stages),
            "constraints": dict(s.route.constraints),
        }
        (directory / filename).write_text(yaml.safe_dump({"sim_route": raw}))
    registry["tasks"] = {key: registry["tasks"][key] for key in keys}
    registryfile = directory / "registry.yaml"
    registryfile.write_text(yaml.safe_dump(registry))
    return str(navfile), str(policyfile), str(registryfile)
