"""Fit a right-handed pool to A,B,C,D ordered corners."""

import argparse
from math import atan2, degrees
from pathlib import Path

import numpy as np
import yaml


def fit(corners, parent, tolerance):
    pts = np.asarray(corners, float)
    if pts.shape != (4, 2) or not np.isfinite(pts).all() or not 0 < tolerance:
        raise ValueError("Need four finite XY corners and positive tolerance")
    a, b, c, d = pts
    u = (b - a + c - d) / 2
    length = np.linalg.norm(u)
    if length < 1:
        raise ValueError("Invalid long edge")
    u /= length
    v = np.array([-u[1], u[0]])
    width = (d - a + c - b) @ v / 2
    if width < 1:
        raise ValueError("Expected A,B,C,D counterclockwise")
    basis = np.stack((u, v))
    size = [float(length), float(width)]
    local = np.array([[0, 0], [1, 0], [1, 1], [0, 1]]) * size
    origin = (pts - local @ basis).mean(0)
    error = np.linalg.norm(pts - origin - local @ basis, axis=1).max()
    if error > tolerance:
        raise ValueError(f"Corner residual {error:.3f} m exceeds tolerance")
    return {
        "parent": parent,
        "origin": [*origin.tolist(), 0.0],
        "size": size,
        "yaw_deg": degrees(atan2(u[1], u[0])),
        "residual_m": float(error),
    }


def project(corners, service):
    import rclpy
    from robot_localization.srv import FromLL

    rclpy.init(args=[])
    node = rclpy.create_node("pool_survey")
    try:
        client = node.create_client(FromLL, service)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"{service} unavailable")
        result = []
        for latitude, longitude in corners:
            req = FromLL.Request()
            req.ll_point.latitude, req.ll_point.longitude = (
                float(latitude),
                float(longitude),
            )
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done():
                raise TimeoutError(service)
            p = future.result().map_point
            result.append([p.x, p.y])
        return result
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def select_corners(path):
    import matplotlib.pyplot as plt

    from .editor import background

    xy, rgb = background(path, {"origin": [0.0, 0.0, 0.0], "yaw_deg": 0.0})
    fig, ax = plt.subplots(figsize=(14, 8))
    ax.scatter(*xy.T, c=rgb, s=0.8)
    ax.set_aspect("equal")
    ax.set_title("Select A, B, C, D counterclockwise, starting along the long side")
    corners = plt.ginput(4, timeout=0)
    plt.close(fig)
    return corners


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "source", help="A,B,C,D CSV of x,y or latitude,longitude, or colored.ply"
    )
    parser.add_argument("output")
    parser.add_argument("--parent", choices=["map", "odom"], required=True)
    parser.add_argument(
        "--from-ll", help="Project GPS coordinates via this FromLL service"
    )
    parser.add_argument("--water-z", type=float, default=0.0)
    parser.add_argument("--tolerance", type=float, default=0.2)
    args = parser.parse_args()
    if args.source.lower().endswith(".ply"):
        if args.from_ll:
            parser.error("PLY coordinates are local XY")
        corners = select_corners(args.source)
    else:
        corners = np.loadtxt(args.source, delimiter=",")
    if args.from_ll:
        corners = project(corners, args.from_ll)
    pool = fit(corners, args.parent, args.tolerance)
    pool["origin"][2] = args.water_z
    with Path(args.output).open("x") as f:
        yaml.safe_dump(pool, f)
