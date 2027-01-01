"""Ground terminal for selecting the next transit tracker without starting a task."""
import curses
import time

import rclpy
from mission_interfaces.msg import MissionStatus
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


def run(screen, node):
    client = node.create_client(SetBool, '/mission/set_holonomic_pp')
    state = {}

    def record(name, value):
        state[name] = (time.monotonic(), value)

    def fresh(name):
        stamp, value = state.get(name, (0, None))
        return value if time.monotonic() - stamp < 2 else None

    node.create_subscription(MissionStatus, '/mission/status', lambda m: record('state', m.state), 1)
    node.create_subscription(Bool, '/mission/holonomic_pp', lambda m: record('pp', m.data), 1)
    screen.timeout(40)
    feedback = ''
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        pp = fresh('pp')
        selected = 'waiting' if pp is None else ('Holonomic PP' if pp else 'SE2 FF+P')
        ready = fresh('state') == MissionStatus.STATE_IDLE and pp is not None and client.service_is_ready()
        screen.erase()
        rows = ['Transit   1 SE2 FF+P   2 Holonomic PP   q Quit',
                'Selected: ' + selected, 'IDLE' if ready else 'Locked / waiting', feedback]
        height, width = screen.getmaxyx()
        for i, line in enumerate(rows[:height-1]):
            screen.addnstr(i, 0, line, max(0, width-1))
        key = screen.getch()
        if key == ord('q'):
            break
        if ready and key in (ord('1'), ord('2')):
            future = client.call_async(SetBool.Request(data=key == ord('2')))
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            if future.done():
                feedback = future.result().message
            else:
                future.cancel()
                feedback = 'Timeout. Check selection.'
            curses.flushinp()


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('ground_tracker_keys')
    try:
        curses.wrapper(run, node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
