# ROS 2 node: camera image in, FocusScore (Tenengrad sharpness and in_focus flag) out

# Subscribes: image
# Publishes: focus_score
# Serves: ~/set_threshold

import math
import time

from cv_bridge import CvBridge
from inspector_focus import tenengrad as tg
from inspector_interfaces.msg import FocusScore
from inspector_interfaces.srv import SetFocusThreshold
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

ROI_PARAMS = ('roi_x', 'roi_y', 'roi_width', 'roi_height')


# parameter name and value -> reason it cannot be used, or an empty string if it can
def param_error(name: str, value) -> str:
    if name == 'ksize' and value not in tg.SOBEL_SIZES:
        return f'ksize must be one of {tg.SOBEL_SIZES}, got {value}'
    if name == 'threshold' and not (math.isfinite(value) and value >= 0.0):
        return f'threshold must be a number >= 0, got {value}'
    if name in ROI_PARAMS and value < 0:
        return f'{name} must be >= 0 px, got {value}'
    return ''


class FocusNode(Node):

    def __init__(self, **kwargs):
        super().__init__('focus_node', **kwargs)
        # Registered before declaring so a bad launch value stops the node at startup
        self.add_on_set_parameters_callback(self._check_params)
        # 0 accepts any sharpness; inspection.launch.py passes the calibrated value
        self.declare_parameter('threshold', 0.0)
        self.declare_parameter('ksize', 3)
        # Region to score (px), where a width or height of 0 means the whole image
        for name in ROI_PARAMS:
            self.declare_parameter(name, 0)

        self._bridge = CvBridge()
        self._pub = self.create_publisher(FocusScore, 'focus_score', 10)
        # Reliable QoS, since best effort lost most of these large images on a busy machine
        self._sub = self.create_subscription(Image, 'image', self.on_image, 5)
        self._srv = self.create_service(
            SetFocusThreshold, '~/set_threshold', self.on_set_threshold)
        self.get_logger().info(f"Focus node ready (threshold {self._param('threshold')})")

    def _check_params(self, params):
        for p in params:
            reason = param_error(p.name, p.value)
            if reason:
                return SetParametersResult(successful=False, reason=reason)
        return SetParametersResult(successful=True)

    def _param(self, name):
        return self.get_parameter(name).value

    def on_image(self, msg: Image):
        try:
            image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except TypeError as e:
            # CvBridgeError is a TypeError, and so is what numpy raises for too little data
            self.get_logger().warn(f'cv_bridge: {e}', throttle_duration_sec=5.0)
            return
        if image is None or image.size == 0:
            self.get_logger().warn('Dropped an empty image', throttle_duration_sec=5.0)
            return
        # Started after the conversion, like detect_time_ms in the ArUco detector
        start = time.perf_counter()
        gray = tg.to_gray(image)
        x, y, width, height = (self._param(name) for name in ROI_PARAMS)
        try:
            region = tg.crop_roi(gray, x, y, width, height)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return

        out = FocusScore()
        out.header = msg.header
        out.tenengrad = tg.tenengrad(region, self._param('ksize'))
        out.threshold = self._param('threshold')
        out.in_focus = out.tenengrad >= out.threshold
        if region.shape != gray.shape:
            # Report the part inside the image, which can be smaller than the one asked for
            out.roi_x, out.roi_y = x, y
            out.roi_height, out.roi_width = region.shape
        out.score_time_ms = (time.perf_counter() - start) * 1000.0
        self._pub.publish(out)

    def on_set_threshold(self, request, response):
        response.previous_threshold = self._param('threshold')
        result = self.set_parameters(
            [Parameter('threshold', Parameter.Type.DOUBLE, request.threshold)])[0]
        response.success = result.successful
        response.message = result.reason or f'threshold set to {request.threshold}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FocusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
