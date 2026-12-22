# Serves pick_box or navigate_to_pose, whichever is its argument, but never ends a goal
# Prints 'started' for each goal it accepts

import sys

from inspector_interfaces.action import PickBox
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException

ACTIONS = {'pick_box': PickBox, 'navigate_to_pose': NavigateToPose}


def main():
    name = sys.argv[1]
    action = ACTIONS[name]
    rclpy.init()
    node = rclpy.create_node('action_server_stub')
    server = ActionServer(
        node, action, name, lambda _: action.Result(),
        handle_accepted_callback=lambda _: print('started', flush=True))
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        server.destroy()


if __name__ == '__main__':
    main()
