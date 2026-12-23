# ROS 2 node: drives along Nav2's path with a trained network, in place of Nav2's own controller

# Subscribes: cmd_vel_nav and cmd_vel_smoothed (Nav2's command before and after its smoother),
# and the topics in nav_inputs.py
# Publishes: cmd_vel_policy

# Nav2 still plans the path, and still decides when a goal is reached and when to recover
# Commands of the network that leave too little room are changed first, see keep_clear.py

import pathlib
import signal

from geometry_msgs.msg import Twist
from inspector_learning.keep_clear import keep_clear
from inspector_learning.nav_inputs import NavInputs
from inspector_learning.observation import observe
from inspector_learning.policy import limit_change, Policy
import numpy as np
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

# Longest wait for a message (s), Ctrl+C only shows between two waits
WAIT_STEP_S = 0.5


class PolicyNode(Node):

    def __init__(self, **kwargs):
        super().__init__('policy_node', **kwargs)
        model = self.declare_parameter('model', '').value
        if not model:
            raise ValueError('the parameter model must name an ONNX file')
        self._policy = Policy(pathlib.Path(model))
        self._max_accel = np.array(self.declare_parameter('max_accel', [2.5, 3.2]).value)
        rate_hz = self.declare_parameter('rate_hz', 20.0).value
        max_age_s = self.declare_parameter('max_input_age_s', 0.5).value
        self._max_silence_s = self.declare_parameter('max_nav2_silence_s', 1.0).value
        if not (rate_hz > 0.0 and max_age_s > 0.0 and self._max_silence_s > 0.0
                and self._max_accel.shape == (2,) and (self._max_accel > 0.0).all()):
            raise ValueError('rate_hz, max_input_age_s, max_nav2_silence_s and both max_accel '
                             'must be above 0')
        self._inputs = NavInputs(self, max_age_s)
        # The speed changes by two periods' worth at most, however long ago the last command was
        self._max_step_s = 2.0 / rate_hz
        self._last = np.zeros(2)
        self._last_time = self._nav2_time = self.get_clock().now()
        self._pub = self.create_publisher(Twist, 'cmd_vel_policy', 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self._on_controller_command, 10)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._on_nav2_command, 10)
        self.create_timer(1.0 / rate_hz, self._drive)
        self.get_logger().info('Policy ready to drive')

    # time from the node's clock -> how long ago that was (s)
    def _since(self, time) -> float:
        return (self.get_clock().now() - time).nanoseconds * 1e-9

    # The smoother goes on for a while without the controller, so only this shows that it is alive
    def _on_controller_command(self, _msg: Twist):
        self._nav2_time = self.get_clock().now()

    # Recoveries such as backing up still come from Nav2
    def _on_nav2_command(self, msg: Twist):
        if not self._inputs.following:
            self._steer(np.array([msg.linear.x, msg.angular.z]))

    def _drive(self):
        if not self._inputs.following:
            # Nav2 may be silent between two paths
            self._nav2_time = self.get_clock().now()
            return
        # If Nav2's controller dies, its last status still says that it follows the path
        if self._since(self._nav2_time) > self._max_silence_s:
            self._halt("Nav2's controller is silent")
            return
        try:
            inputs, points = self._inputs.read(), self._inputs.points()
            for missing in (inputs, points):
                if isinstance(missing, str):
                    self._halt(missing)
                    return
            wanted = keep_clear(
                points, self._policy.act(observe(*inputs)), self._last, self._max_accel)
        except ValueError as e:
            self._halt(str(e))
            return
        self._steer(wanted)

    # Moves on from the last speed towards the wanted one (m/s, rad/s)
    def _steer(self, wanted: np.ndarray):
        if not np.isfinite(wanted).all():
            self._halt('a command is not finite')
            return
        elapsed_s = min(self._since(self._last_time), self._max_step_s)
        self._send(limit_change(wanted, self._last, self._max_accel, elapsed_s))

    def _halt(self, why: str):
        self.get_logger().warn(f'Stopping: {why}', throttle_duration_sec=5.0)
        self.stop()

    # Stops the robot at once
    def stop(self):
        self._send(np.zeros(2))

    def _send(self, speed: np.ndarray):
        self._last, self._last_time = speed, self.get_clock().now()
        msg = Twist()
        msg.linear.x, msg.angular.z = float(speed[0]), float(speed[1])
        self._pub.publish(msg)


def main(args=None):
    # Ctrl+C must not close the connection that the last stop goes out over
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Being told to end is the same as Ctrl+C
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = None
    try:
        node = PolicyNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok():
            executor.spin_once(timeout_sec=WAIT_STEP_S)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError, ParameterException) as e:
        # Only start-up may fail like this, once it drives an error must show where it is
        if node is not None:
            raise
        get_logger('policy_node').fatal(str(e))
        raise SystemExit(1) from None
    finally:
        # The wheels keep their last speed when no more commands come
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
