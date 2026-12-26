"""Limits apply both at the operator entry point and at the arbiter."""
import math

LIMITS = {'x': .30, 'y': .20, 'yaw': .25}


def validate(axis, value, seconds):
    if axis not in LIMITS or not 0 < abs(value) <= LIMITS[axis] or not .2 <= seconds <= 3:
        raise ValueError('x ±0.30 m/s, y ±0.20 m/s, yaw ±0.25 rad/s, 0.2–3 s (nonzero)')


def fresh_step(message, now_ns):
    if message is None or message.header.frame_id != 'base_link':
        return False
    stamp = message.header.stamp
    age = now_ns - (stamp.sec * 10**9 + stamp.nanosec)
    twist = message.twist
    values = (twist.linear.x, twist.linear.y, twist.angular.z)
    return (0 <= age < 150_000_000 and twist.linear.z == twist.angular.x == twist.angular.y == 0
            and sum(v != 0 for v in values) <= 1
            and all(math.isfinite(v) and abs(v) <= cap for v, cap in zip(values, LIMITS.values())))
