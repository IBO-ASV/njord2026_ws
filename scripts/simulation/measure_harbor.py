"""Read-only rates and host utilization for the isolated harbor simulation."""
import argparse
import json
import math
import os
from pathlib import Path
from statistics import mean
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


def cpu_ticks():
    # Linux guest time is already included in user/nice.
    ticks = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
    return sum(ticks), ticks[3] + ticks[4]


def rates(times):
    intervals = sorted(b-a for a, b in zip(times, times[1:]))
    if not intervals:
        return {'messages': len(times)}
    return dict(messages=len(times), hz=round(1/mean(intervals), 2),
                p95_ms=round(1000*intervals[math.ceil(.95*len(intervals))-1], 2),
                max_ms=round(1000*intervals[-1], 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=20)
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('positive duration required')
    os.environ.update(ROS_DOMAIN_ID='116', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
    for key in ('ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER'):
        os.environ.pop(key, None)
    rclpy.init(args=[])
    node = rclpy.create_node('harbor_measure')
    samples = {}
    for topic, kind in [('/sim/physics/odom', Odometry), ('/cmd_vel_nav_raw', Twist),
                        ('/cmd_vel', Twist)]:
        samples[topic] = []
        node.create_subscription(kind, topic, lambda _, t=topic: samples[t].append(time.monotonic()),
                                 qos_profile_sensor_data)
    try:
        until = time.monotonic()+5
        while not samples['/sim/physics/odom']:
            if time.monotonic() > until:
                raise SystemExit('No simulated physics on domain 116')
            rclpy.spin_once(node, timeout_sec=.2)
        for events in samples.values():
            events.clear()
        total, idle = cpu_ticks()
        until = time.monotonic()+args.seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        total_end, idle_end = cpu_ticks()
        print(json.dumps(dict(cpu_busy_pct=round(100*(1-(idle_end-idle)/(total_end-total)), 2),
                              seconds=args.seconds, topics={k: rates(v) for k,v in samples.items()})))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
