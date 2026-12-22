# Unit tests for focus_node parameter checks, scoring region and threshold service

from cv_bridge import CvBridge
from inspector_focus.focus_node import FocusNode, param_error
from inspector_interfaces.srv import SetFocusThreshold
import numpy as np
import pytest
import rclpy
from rclpy.exceptions import InvalidParameterValueException
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image


# function: parameter overrides -> node that keeps its scores in a list instead of publishing them
@pytest.fixture
def make_node():
    rclpy.init()
    nodes = []

    def make(**params):
        node = FocusNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
        nodes.append(node)
        node.sent = []
        node._pub.publish = node.sent.append
        return node

    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


# 64x64 image, black on the left and white on the right
def edge_image():
    image = np.zeros((64, 64, 3), dtype=np.uint8)
    image[:, 32:] = 255
    return CvBridge().cv2_to_imgmsg(image, encoding='bgr8')


@pytest.mark.parametrize('name, value, ok', [
    ('ksize', 3, True), ('ksize', 4, False),
    ('threshold', 0.0, True), ('threshold', -1.0, False),
    ('threshold', float('nan'), False), ('threshold', float('inf'), False),
    ('roi_x', 0, True), ('roi_width', -1, False), ('use_sim_time', True, True)])
def test_param_error(name, value, ok):
    assert (param_error(name, value) == '') == ok


def test_bad_startup_value_stops_the_node(make_node):
    with pytest.raises(InvalidParameterValueException):
        make_node(threshold=-5.0)


def test_bad_live_value_is_rejected(make_node):
    node = make_node(threshold=10.0)
    assert not node.set_parameters([Parameter('ksize', value=2)])[0].successful
    assert node.get_parameter('ksize').value == 3


def test_whole_image_scored_by_default(make_node):
    node = make_node(threshold=10.0)
    node.on_image(edge_image())
    score = node.sent[0]
    # Gradient is 4 * 255 in the 2 columns beside the edge and 0 in the other 62
    assert score.tenengrad == pytest.approx((4 * 255) ** 2 * 2 / 64)
    assert score.in_focus
    assert score.roi_width == 0


def test_region_without_the_edge_is_not_in_focus(make_node):
    node = make_node(threshold=10.0, roi_x=40, roi_y=0, roi_width=100, roi_height=20)
    node.on_image(edge_image())
    score = node.sent[0]
    assert score.tenengrad == 0.0
    assert not score.in_focus
    # Width is cut at the image border, 24 px right of x = 40
    assert (score.roi_x, score.roi_y, score.roi_width, score.roi_height) == (40, 0, 24, 20)


def test_region_outside_the_image_gives_no_score(make_node):
    node = make_node(roi_x=100, roi_y=0, roi_width=10, roi_height=10)
    node.on_image(edge_image())
    assert node.sent == []


# Too little data for the stated size, and an encoding that does not exist
@pytest.mark.parametrize('field, value', [('data', b'123'), ('encoding', 'nonsense')])
def test_malformed_image_is_dropped(make_node, field, value):
    node = make_node()
    image = edge_image()
    setattr(image, field, value)
    node.on_image(image)
    assert node.sent == []


def test_empty_image_is_dropped(make_node):
    node = make_node()
    node.on_image(Image(encoding='bgr8'))
    assert node.sent == []


def test_set_threshold_service(make_node):
    node = make_node(threshold=10.0)
    response = node.on_set_threshold(
        SetFocusThreshold.Request(threshold=20.0), SetFocusThreshold.Response())
    assert response.success
    assert response.previous_threshold == 10.0
    assert node.get_parameter('threshold').value == 20.0

    response = node.on_set_threshold(
        SetFocusThreshold.Request(threshold=-1.0), SetFocusThreshold.Response())
    assert not response.success
    assert node.get_parameter('threshold').value == 20.0
