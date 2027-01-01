#!/usr/bin/env python3
"""Resample a ROS 2 bag into CSV for identify_body_dynamics.py. Never commands motors."""
import argparse
import csv
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output_csv')
    parser.add_argument('--odom-topic', default='/odometry/filtered/local')
    parser.add_argument('--input-topic', default='/micon/applied_duty')
    parser.add_argument('--input-count', type=int, choices=(3, 4), default=3)
    parser.add_argument('--sample-hz', type=float, default=20.0)
    parser.add_argument('--max-gap-sec', type=float, default=0.2)
    parser.add_argument('--storage-id', default='', help='empty auto-detects from bag metadata')
    args = parser.parse_args()
    if args.sample_hz <= 0 or args.max_gap_sec <= 0:
        parser.error('sample rate and max gap must be positive')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id=args.storage_id),
                rosbag2_py.ConverterOptions('', ''))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    expected = {args.odom_topic: 'nav_msgs/msg/Odometry',
                args.input_topic: 'std_msgs/msg/Float32MultiArray'}
    for topic, expected_type in expected.items():
        if types.get(topic) != expected_type:
            raise ValueError(f'{topic}: expected {expected_type}, got {types.get(topic)}')
    samples = {topic: [] for topic in expected}
    message_types = {topic: get_message(kind) for topic, kind in expected.items()}
    first_ns = None
    while reader.has_next():
        topic, encoded, timestamp = reader.read_next()
        if topic not in samples:
            continue
        if first_ns is None:
            first_ns = timestamp
        msg = deserialize_message(encoded, message_types[topic])
        if topic == args.odom_topic:
            if msg.child_frame_id != 'base_link':
                raise ValueError(f'Odometry twist must be in base_link, got {msg.child_frame_id!r}')
            values = [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z]
        else:
            if len(msg.data) != args.input_count:
                raise ValueError(f'{topic} must contain exactly {args.input_count} values')
            values = list(msg.data)
        if not np.isfinite(values).all():
            raise ValueError(f'{topic} contains non-finite values')
        samples[topic].append([(timestamp - first_ns) * 1e-9, *values])
    if any(len(items) < 2 for items in samples.values()):
        raise ValueError('not enough odometry or input messages')
    odom, inputs = (np.asarray(samples[topic], dtype=float) for topic in expected)
    if np.any(np.diff(odom[:, 0]) <= 0) or np.any(np.diff(inputs[:, 0]) <= 0):
        raise ValueError('duplicate or unordered bag timestamps; preprocess before resampling')
    start = max(odom[0, 0], inputs[0, 0])
    end = min(odom[-1, 0], inputs[-1, 0])
    grid = np.arange(start, end, 1.0 / args.sample_hz)
    if len(grid) < 100:
        raise ValueError('overlap must contain at least 100 samples')
    prev_odom = np.searchsorted(odom[:, 0], grid, side='right') - 1
    next_odom = prev_odom + 1
    prev_input = np.searchsorted(inputs[:, 0], grid, side='right') - 1
    if (np.any(next_odom >= len(odom)) or np.any(prev_odom < 0) or np.any(prev_input < 0) or
        np.any(odom[next_odom, 0] - odom[prev_odom, 0] > args.max_gap_sec) or
        np.any(grid - inputs[prev_input, 0] > args.max_gap_sec)):
        raise ValueError('bag contains a telemetry/odometry gap; select a continuous interval')
    vel = np.column_stack([np.interp(grid, odom[:, 0], odom[:, i]) for i in range(1, 4)])
    duty = inputs[prev_input, 1:]
    with open(args.output_csv, 'w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'vx', 'vy', 'wz'] +
                        [f'duty_{i + 1}' for i in range(args.input_count)])
        writer.writerows(np.column_stack((grid, vel, duty)))
    print(f'Wrote {len(grid)} synchronized samples to {args.output_csv}; timestamps are bag receipt time')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError) as exc:
        print(f'bag conversion failed: {exc}', file=sys.stderr)
        sys.exit(1)
