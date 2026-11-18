"""Drive to floor marks of the enclosure, one after the other (config/marks.yaml).

    ros2 run imdl_nav drive B          # to mark B
    ros2 run imdl_nav drive B C D A    # a round trip

Ctrl-C cancels the drive.
"""

import sys

import rclpy
from rclpy.signals import SignalHandlerOptions

from imdl_nav import marks
from imdl_nav.nav_client import NavClient


def main():
    names = sys.argv[1:]
    if not names:
        print(__doc__)
        sys.exit(1)
    try:
        config = marks.load()
        goals = [(name.upper(), marks.goal_pose(name, config)) for name in names]
    except ValueError as error:
        print(error)
        sys.exit(1)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NavClient()
    success = True
    try:
        for name, (x, y, yaw) in goals:
            node.get_logger().info(f'Mark {name}')
            success = node.drive_to(x, y, yaw)
            if not success:
                node.get_logger().error(f'Mark {name} not reached, stopping.')
                break
    except KeyboardInterrupt:
        node.cancel()
        success = False
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if success else 1)
