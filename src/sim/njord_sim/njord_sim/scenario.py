"""Survey-derived geometry shared by simulation, mission projection and scoring."""

import json
from dataclasses import dataclass, replace
from math import atan2, cos, hypot, sin
from pathlib import Path

import yaml
from mission_manager.geodesy import HomeDatum, wgs84_to_enu
from mission_manager.task_registry import TaskRegistry
from mission_manager.waypoint_config import Route, Waypoint, WaypointConfigLoader

TASKS = ("task1", "task1_2", "task2", "task3_1", "task3_2", "task4")


@dataclass
class Scenario:
    task: object
    route: object
    datum: object
    buoys: list
    docks: list
    initial: tuple


HARBOR_TASKS = ("task1", "task1_2", "task2_bak", "task3_1", "task3_2", "task4")


def harbor():
    """Project the courses into one fixed ENU frame without resetting the vessel."""
    world = scenario("task1")
    for key in ("task2", "task3_1", "task3_2", "task4"):
        course = scenario(key)

        def project(x, y):
            return wgs84_to_enu(*inverse_enu(x, y, course.datum), world.datum)

        world.buoys.extend((*project(x, y), mark) for x, y, mark in course.buoys)
        for x, y, *shape in course.docks:
            a, b = project(x, y)
            if not any(hypot(a-i, b-j) < 0.1 for i, j, *_ in world.docks):
                world.docks.append((a, b, *shape))
        extra = tuple(replace(w, x=x, y=y) for w in course.route.waypoints
                      for x, y in [project(w.x, w.y)])
        world.route = replace(world.route, waypoints=world.route.waypoints + extra)
    return world


def scenario(task_id):
    if task_id == "harbor":
        return harbor()
    from ament_index_python.packages import get_package_share_directory

    registry = TaskRegistry.from_file(
        Path(get_package_share_directory("mission_manager"))
        / "config/task_registry.yaml"
    )
    task = registry.get(task_id)
    if task_id not in TASKS:
        raise ValueError(f"unsupported scenario: {task_id}")
    loader = WaypointConfigLoader()
    path = Path(get_package_share_directory(task.route_package)) / task.route
    original = loader.load(path, task.route_key)
    first = original.waypoints[0]
    datum = HomeDatum(first.latitude, first.longitude, 0.0)
    route = WaypointConfigLoader(datum).load(path, task.route_key)
    if task_id == "task1_2":
        start = next(
            i for i, w in enumerate(route.waypoints) if w.competition_id == "3"
        )
        route = replace(route, waypoints=route.waypoints[start:])
    buoys = []
    if task_id.startswith("task1"):
        # The live YAML currently holds a short Japanese field-test route.
        # Competition simulation retains the surveyed course already in task1_sim.
        params = yaml.safe_load(
            (
                Path(get_package_share_directory("task1_sim"))
                / "config/task1_params.yaml"
            ).read_text()
        )["task1_orchestrator"]["ros__parameters"]
        gps = json.loads(params["gps_checkpoint_xy"])
        mid = json.loads(params["waypoint1_xy"])
        cardinal = json.loads(params["waypoint2_xy"])
        positions = [gps[0], *mid, gps[1], gps[2], *cardinal, gps[3]]
        ids = [
            "1",
            *[f"1.{i + 1}" for i in range(len(mid))],
            "2",
            "3",
            *[f"3.{i + 1}" for i in range(len(cardinal))],
            "4",
        ]
        datum = HomeDatum(63.4408000000, 10.4233194444, 0.0)
        waypoints = []
        for i, ((x, y), checkpoint) in enumerate(zip(positions, ids)):
            lat, lon = inverse_enu(x, y, datum)
            target = positions[min(i + 1, len(positions) - 1)]
            angle = (
                atan2(target[1] - y, target[0] - x)
                if i + 1 < len(positions)
                else waypoints[-1].yaw
            )
            waypoints.append(
                Waypoint(
                    checkpoint,
                    x,
                    y,
                    angle,
                    "GPS " + checkpoint,
                    "goal" if checkpoint == "4" else "waypoint",
                    competition_id=checkpoint,
                    latitude=lat,
                    longitude=lon,
                )
            )
        if task_id == "task1_2":
            waypoints = waypoints[ids.index("3") :]
        route = Route(
            "odom", tuple(waypoints), {}, {}, {"cardinal_marker_detection": True}
        )
        buoys = [
            (*position, mark)
            for position, mark in zip(
                json.loads(params["buoy_position_xy"]), json.loads(params["buoy_marks"])
            )
        ]
    first = route.waypoints[0]
    second = route.waypoints[1]
    yaw = atan2(second.y - first.y, second.x - first.x)
    if task_id in ("task2", "task4"):
        a = (
            route.waypoints[0]
            if task_id == "task2"
            else next(w for w in route.waypoints if w.waypoint_id == "15")
        )
        b = (
            route.waypoints[-1]
            if task_id == "task2"
            else next(w for w in route.waypoints if w.waypoint_id == "16")
        )
        angle = atan2(b.y - a.y, b.x - a.x)
        offsets = (0.15, 0.85) if task_id == "task2" else (0.5,)
        separation = 2.5 if task_id == "task2" else 3.5
        for fraction in offsets:
            cx, cy = a.x + fraction * (b.x - a.x), a.y + fraction * (b.y - a.y)
            for sign, mark in ((1, "RED"), (-1, "GREEN")):
                buoys.append(
                    (
                        cx - sign * separation * sin(angle),
                        cy + sign * separation * cos(angle),
                        mark,
                    )
                )
    docks = []
    for w in route.waypoints:
        if w.waypoint_type == "dock":
            # Dock mouth is at the previous approach. Axis points into the berth.
            index = route.waypoints.index(w)
            a = route.waypoints[index - 1]
            parallel = "berth2" in w.waypoint_id
            axis = w.yaw if parallel else atan2(w.y - a.y, w.x - a.x)
            if not parallel:
                # Dock orientation is not surveyed. For the normal-berth sim
                # fixture, align the mouth and target with its approach line.
                # Never rewrite the deployed geographic route.
                updated = tuple(
                    replace(item, yaw=axis)
                    if item.waypoint_id == w.waypoint_id
                    or (
                        abs(item.x - a.x) < 1e-5
                        and abs(item.y - a.y) < 1e-5
                        and "turn" not in item.waypoint_id
                    )
                    else item
                    for item in route.waypoints
                )
                route = replace(route, waypoints=updated)
            length = 4.0 if parallel else 2.0
            width = 2.0
            dx, dy = a.x - w.x, a.y - w.y
            u = dx * cos(axis) + dy * sin(axis)
            v = -dx * sin(axis) + dy * cos(axis)
            if abs(u) / (length / 2) >= abs(v) / (width / 2):
                opening = 3 if u < 0 else 1
            else:
                opening = 0 if v < 0 else 2
            docks.append((w.x, w.y, axis, length, width, opening))
    result = Scenario(task, route, datum, buoys, docks, (first.x, first.y, yaw))
    override_path = Path(get_package_share_directory("njord_sim")) / "config/course_overrides.yaml"
    if override_path.exists():
        saved = yaml.safe_load(override_path.read_text()).get("tasks", {}).get(task_id)
        if saved:
            from mission_manager.course_editing import validate_edit
            original = {"waypoints": [{"id": w.waypoint_id} for w in route.waypoints]}
            validate_edit(original, saved)
            updated = []
            for waypoint, point in zip(route.waypoints, saved["waypoints"]):
                x, y = wgs84_to_enu(point["latitude"], point["longitude"], datum)
                updated.append(replace(waypoint, x=x, y=y, latitude=point["latitude"], longitude=point["longitude"]))
            # Preserve docking orientation and route metadata; only position is edited.
            result.route = replace(route, waypoints=tuple(updated))
            result.buoys = [(*wgs84_to_enu(b["latitude"], b["longitude"], datum), b["type"]) for b in saved["buoys"]]
            # Translate each synthetic dock with its edited target.
            targets = [(before, after) for before, after in zip(route.waypoints, updated) if before.waypoint_type == "dock"]
            result.docks = [(dock[0]+after.x-before.x, dock[1]+after.y-before.y, *dock[2:]) for dock, (before, after) in zip(docks, targets)]
            a, b = updated[:2]
            result.initial = (a.x, a.y, atan2(b.y-a.y, b.x-a.x))
    return result


def dock_segments(dock):
    """Open-mouth rectangular berth, never a closed obstacle over its goal."""
    x, y, yaw, length, width = dock[:5]
    opening = dock[5] if len(dock) > 5 else 3

    def world(u, v):
        return (x + u * cos(yaw) - v * sin(yaw), y + u * sin(yaw) + v * cos(yaw))

    corners = [
        world(-length / 2, -width / 2),
        world(length / 2, -width / 2),
        world(length / 2, width / 2),
        world(-length / 2, width / 2),
    ]
    return [
        (a, b)
        for i, (a, b) in enumerate(zip(corners, corners[1:] + corners[:1]))
        if i != opening
    ]


def segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(
        0.0,
        min(
            1.0,
            ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / max(dx * dx + dy * dy, 1e-12),
        ),
    )
    return hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def inverse_enu(x, y, datum):
    """Invert the existing ECEF projection numerically, including ellipsoid scale."""
    lat, lon = datum.latitude, datum.longitude
    for _ in range(5):
        ex, ny = wgs84_to_enu(lat, lon, datum)
        dx = wgs84_to_enu(lat, lon + 1e-6, datum)[0] - ex
        dy = wgs84_to_enu(lat + 1e-6, lon, datum)[1] - ny
        lon += (x - ex) / dx * 1e-6
        lat += (y - ny) / dy * 1e-6
    return lat, lon


def rectangle(x, y, yaw, length=1.5, width=1.0):
    return [
        (x + u * cos(yaw) - v * sin(yaw), y + u * sin(yaw) + v * cos(yaw))
        for u, v in (
            (length / 2, width / 2),
            (length / 2, -width / 2),
            (-length / 2, -width / 2),
            (-length / 2, width / 2),
        )
    ]


def segment_hits_polygon(a, b, polygon):
    """Separating-axis test for a segment against a convex hull footprint."""
    axes = [(-(b[1] - a[1]), b[0] - a[0])]
    axes += [
        (-(q[1] - p[1]), q[0] - p[0])
        for p, q in zip(polygon, polygon[1:] + polygon[:1])
    ]
    for ax, ay in axes:
        if ax * ax + ay * ay < 1e-12:
            continue
        hull = [x * ax + y * ay for x, y in polygon]
        edge = [x * ax + y * ay for x, y in (a, b)]
        if max(hull) < min(edge) or max(edge) < min(hull):
            return False
    return True


def point_rectangle_clearance(px, py, x, y, yaw, radius=0.175):
    dx, dy = px - x, py - y
    u = abs(dx * cos(yaw) + dy * sin(yaw)) - 0.75
    v = abs(-dx * sin(yaw) + dy * cos(yaw)) - 0.5
    return hypot(max(u, 0.0), max(v, 0.0)) + min(max(u, v), 0.0) - radius
