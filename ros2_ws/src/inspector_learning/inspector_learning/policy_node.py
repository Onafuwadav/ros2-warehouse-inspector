# ROS 2 node: drives along Nav2's path with a trained network, in place of Nav2's own controller

# Subscribes: cmd_vel_smoothed (Nav2's command) and the topics in nav_inputs.py
# Publishes: cmd_vel_policy

# Nav2 still plans the path, and still decides when a goal is reached and when to recover

import pathlib

from geometry_msgs.msg import Twist
from inspector_learning.nav_inputs import NavInputs
from inspector_learning.observation import observe
from inspector_learning.policy import limit_change, Policy
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class PolicyNode(Node):

    def __init__(self, **kwargs):
        super().__init__('policy_node', **kwargs)
        self._policy = Policy(pathlib.Path(self.declare_parameter('model', '').value))
        self._max_accel = np.array(self.declare_parameter('max_accel', [2.5, 3.2]).value)
        rate_hz = self.declare_parameter('rate_hz', 20.0).value
        max_age_s = self.declare_parameter('max_input_age_s', 0.5).value
        if not (rate_hz > 0.0 and max_age_s > 0.0 and self._max_accel.shape == (2,)
                and (self._max_accel > 0.0).all()):
            raise ValueError('rate_hz, max_input_age_s and both max_accel must be above 0')
        self._inputs = NavInputs(self, max_age_s)
        self._last = np.zeros(2)
        self._last_time = self.get_clock().now()
        self._pub = self.create_publisher(Twist, 'cmd_vel_policy', 10)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._on_nav2_command, 10)
        self.create_timer(1.0 / rate_hz, self._drive)
        self.get_logger().info('Policy ready to drive')

    # Recoveries such as backing up still come from Nav2
    def _on_nav2_command(self, msg: Twist):
        if not self._inputs.following:
            self._send(np.array([msg.linear.x, msg.angular.z]))

    def _drive(self):
        if not self._inputs.following:
            return
        inputs = self._inputs.read()
        if isinstance(inputs, str):
            self._stop(inputs)
            return
        try:
            wanted = self._policy.act(observe(*inputs))
        except ValueError as e:
            self._stop(str(e))
            return
        elapsed_s = (self.get_clock().now() - self._last_time).nanoseconds * 1e-9
        self._send(limit_change(wanted, self._last, self._max_accel, elapsed_s))

    def _stop(self, why: str):
        self.get_logger().warn(f'Stopping: {why}', throttle_duration_sec=5.0)
        self._send(np.zeros(2))

    def _send(self, speed: np.ndarray):
        self._last, self._last_time = speed, self.get_clock().now()
        msg = Twist()
        msg.linear.x, msg.angular.z = float(speed[0]), float(speed[1])
        self._pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(PolicyNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
