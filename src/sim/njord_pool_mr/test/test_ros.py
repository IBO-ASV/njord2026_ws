"""Run in an isolated domain. Use private TF buffers, never publish vehicle poses."""

import json
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from sensor_msgs_py import point_cloud2 as pc
from std_msgs.msg import Header

from njord_pool_mr.node import Pool

CFG = Path(__file__).resolve().parents[1] / "config"


def test_live(tmp_path, monkeypatch):
    pool = tmp_path / "map.yaml"
    pool.write_text(
        yaml.safe_dump(
            {"parent": "odom", "origin": [2, 0, 0], "yaw_deg": 0, "size": [25, 12.5]}
        )
    )
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"pool:={pool}",
            "-p",
            f"scenario:={CFG}/task1.yaml",
            "-p",
            "preview:=false",
        ],
        domain_id=109,
    )
    node = Pool()
    try:
        received = {}
        for key in ["dets", "cloud", "merged", "status", "markers"]:
            monkeypatch.setattr(
                getattr(node, key),
                "publish",
                lambda msg, k=key: received.update({k: msg}),
            )
        node.tick()
        assert not json.loads(received["status"].data)["valid"]
        tf = TransformStamped()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "pool"
        tf.transform.rotation.w = 1.0
        tf.transform.translation.x = 2.0
        node.buffer.set_transform_static(tf, "test")
        tf.child_frame_id = "base_link"
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.transform.translation.x = 4.0
        tf.transform.translation.y = 6.0
        node.buffer.set_transform(tf, "test")
        node.tick()
        assert len(received["dets"].detections) == 5
        assert received["cloud"].width > 0
        assert json.loads(received["status"].data)["xy"] == [2, 6]
        tf.header.stamp = node.get_clock().now().to_msg()
        node.buffer.set_transform(tf, "test")
        cloud = pc.create_cloud_xyz32(
            Header(frame_id="base_link", stamp=tf.header.stamp), [[1.0, 2.0, 3.0]]
        )
        node.merge(cloud)
        pts = pc.read_points_numpy(received["merged"])
        assert np.allclose(pts[0], [1, 2, 3])
        assert len(pts) > 1 and pts[1:, 0].min() > 3
    finally:
        node.destroy_node()
        rclpy.shutdown()
