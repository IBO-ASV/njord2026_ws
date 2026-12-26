"""Planar pool geometry. Angles internally in radians, distances in metres."""

from math import atan2, cos, radians, sin
from pathlib import Path

import numpy as np
import yaml

COLORS = {
    "red": "red",
    "green": "limegreen",
    "north": "gold",
    "east": "orange",
    "south": "khaki",
    "west": "yellow",
    "vessel": "royalblue",
    "dock": "gray",
}
BUOYS = ("green", "red", "north", "east", "south", "west")


def read(path):
    return yaml.safe_load(Path(path).read_text())


def vector(values, n):
    a = np.asarray(values, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f"Expected {n} finite coordinates: {values}")
    return a


def rotation(yaw):
    return np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])


def pose(obj, seconds):
    xy = vector(obj["xy"], 2)
    if obj["type"] == "vessel":
        delta = vector(obj["end"], 2) - xy
        length = np.linalg.norm(delta)
        speed = vector([obj["speed"]], 1)[0]
        if length == 0 or speed <= 0:
            raise ValueError("Vessel needs distinct endpoints and positive speed")
        return xy + delta * np.clip(seconds * speed / length, 0, 1), atan2(*delta[::-1])
    return xy, radians(vector([obj.get("yaw_deg", 0)], 1)[0])


def shape(obj, seconds):
    center, yaw = pose(obj, seconds)
    if obj["type"] in BUOYS:
        a = np.arange(16) * np.pi / 8
        vertices = np.stack((np.cos(a), np.sin(a)), axis=1)
    else:
        vertices = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    size = vector(obj.get("size", [0.45, 0.45]), 2)
    if min(size) <= 0:
        raise ValueError("Invalid object size")
    return center + (vertices * size / 2) @ rotation(yaw).T


def validate(pool, scene):
    size = vector(pool["size"], 2)
    vector(pool["origin"], 3)
    vector([pool["yaw_deg"]], 1)
    if min(size) <= 0 or pool["parent"] not in ("map", "odom", "mr_preview"):
        raise ValueError("Invalid pool size or parent")
    if "goal" in scene:
        goal = vector(scene["goal"], 3)[:2]
        if np.any(goal < 0) or np.any(goal > size):
            raise ValueError("Goal outside pool")
    for obj in scene["objects"]:
        if obj["type"] not in COLORS:
            raise ValueError(obj["type"])
        for t in (0, np.inf):
            points = shape(obj, t)
            if np.any(points < 0) or np.any(points > size):
                raise ValueError(f"Object outside pool: {obj}")


def clearance(vertices, xy):
    """Distance from a point to a convex CCW footprint, zero inside."""
    ab = np.roll(vertices, -1, axis=0) - vertices
    ap = xy - vertices
    if np.all(ab[:, 0] * ap[:, 1] >= ab[:, 1] * ap[:, 0]):
        return 0.0
    u = np.clip((ap * ab).sum(1) / (ab * ab).sum(1), 0, 1)
    return np.linalg.norm(ap - ab * u[:, None], axis=1).min()


def scan(polygons, origin, limit=30.0):
    """First intersection per horizontal ray, extruded to three water-relative heights."""
    angles = np.arange(1800) * np.pi / 900
    x, y = np.cos(angles), np.sin(angles)
    depth = np.full(len(x), np.inf)
    for poly in polygons:
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            sx, sy = b - a
            px, py = a - origin
            denom = x * sy - y * sx
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (px * sy - py * sx) / denom
                u = (px * y - py * x) / denom
            hit = (u >= 0) & (u <= 1) & (t > 0.1) & (t < depth)
            depth[hit] = t[hit]
    ok = depth <= limit
    xy = origin + np.stack((x[ok], y[ok]), axis=1) * depth[ok, None]
    return np.column_stack(
        (np.repeat(xy, 3, axis=0), np.tile([0.1, 0.3, 0.5], len(xy)))
    )
