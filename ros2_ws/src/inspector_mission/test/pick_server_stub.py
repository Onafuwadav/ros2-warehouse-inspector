# Serves pick_box but never ends a goal, prints 'started' for each one it accepts

from inspector_interfaces.action import PickBox
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException


def main():
    rclpy.init()
    node = rclpy.create_node('pick_server_stub')
    server = ActionServer(
        node, PickBox, 'pick_box', lambda _: PickBox.Result(),
        handle_accepted_callback=lambda _: print('started', flush=True))
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        server.destroy()


if __name__ == '__main__':
    main()
