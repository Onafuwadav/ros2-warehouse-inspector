# Camera topics -> small JPEGs for the backend, only of the cameras that somebody watches

import base64
import functools
import time

import cv2
from cv_bridge import CvBridge
from inspector_bridge.link import Link
from inspector_bridge.outbox import Outbox
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

TOPICS = {'front': '/inspection_camera/image_raw', 'wrist': '/wrist_camera/image'}
# Longest side of a picture (px)
SIDE_PX = 480
# Tried in this order, until the picture is small enough
QUALITIES = (80, 50, 20, 10)
# In base64 it has to fit into the backend's largest message, 64 KiB
# Half of that also leaves a slow connection time for the other messages
MAX_JPEG_BYTES = 24000


class Cameras:

    # rate_hz is how many pictures of each camera are sent at most
    def __init__(self, node: Node, link: Link, outbox: Outbox, rate_hz: float):
        self._node = node
        self._link = link
        self._outbox = outbox
        self._period_s = 1.0 / rate_hz
        self._bridge = CvBridge()
        self._subscriptions = {}
        # When the next picture of each camera is due
        self._due = dict.fromkeys(TOPICS, 0.0)
        # Newest picture of each camera whose turn has not come, the first in line first
        self._waiting: dict[str, Image] = {}
        # seq of the last picture that was sent
        self._sent = 0

    # Sends pictures of these cameras from now on, and of no others
    # Raises KeyError if there is no such camera
    def watch(self, names: list[str]):
        topics = {name: TOPICS[name] for name in names}
        for name in self._subscriptions.keys() - topics.keys():
            self._node.destroy_subscription(self._subscriptions.pop(name))
            self._waiting.pop(name, None)
        for name in topics.keys() - self._subscriptions.keys():
            self._subscriptions[name] = self._node.create_subscription(
                Image, topics[name], functools.partial(self._on_image, name),
                qos_profile_sensor_data)

    def _on_image(self, name: str, msg: Image):
        if not self._link.connected:
            # They would be old by the time of the next connection
            self._waiting.clear()
            return
        now = time.monotonic()
        if now < self._due[name]:
            return
        # A camera that waits already keeps its place
        self._waiting[name] = msg
        # One on its way at a time, or they would hold up everything else on a slow connection
        if self._outbox.has(self._sent):
            return
        name = next(iter(self._waiting))
        msg = self._waiting.pop(name)
        self._due[name] = max(self._due[name] + self._period_s, now)
        try:
            jpeg = encode(self._bridge.imgmsg_to_cv2(msg, 'bgr8'))
        except (TypeError, ValueError) as e:
            # TypeError if there is too little data, CvBridgeError is one too
            self._node.get_logger().error(
                f'Cannot send this picture of the {name} camera: {e}',
                throttle_duration_sec=30.0)
            return
        self._sent = self._outbox.add(
            'picture', is_brief=True, camera=name, jpeg=base64.b64encode(jpeg).decode())


# colour picture, None from cv_bridge if it is empty -> JPEG, smaller if it was over SIDE_PX
# Raises ValueError if it is empty or stays too large
def encode(picture: np.ndarray | None) -> bytes:
    if picture is None or picture.size == 0:
        raise ValueError('it is empty')
    height, width = picture.shape[:2]
    scale = min(1.0, SIDE_PX / max(height, width))
    size = (max(1, round(width * scale)), max(1, round(height * scale)))
    picture = cv2.resize(picture, size, interpolation=cv2.INTER_AREA)
    for quality in QUALITIES:
        jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()
        if len(jpeg) <= MAX_JPEG_BYTES:
            return jpeg
    raise ValueError(f'it is too large, {len(jpeg)} bytes')
