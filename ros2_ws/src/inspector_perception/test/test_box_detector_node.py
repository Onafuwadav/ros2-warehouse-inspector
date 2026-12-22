# Runs the real box_detector_node on drawn frames from a camera that looks straight down

import os
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from inspector_interfaces.srv import DetectBoxes
import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

# Only reached when something is broken
TIMEOUT_S = 20.0
# How long the node waits for a frame: long enough for a busy machine, or not to hold up a test
PATIENT_S, IMPATIENT_S = 15.0, 2.0

FOCAL_PX = 155.0
WIDTH, HEIGHT = 320, 240
CAMERA_X_M, CAMERA_Z_M = 0.35, 1.0
SURFACE_Z_M, BOX_M = 0.4, [0.04, 0.04, 0.07]


# x, y of a red box (m) -> BGR image and depth (m) from the camera
def draw(x: float, y: float) -> tuple:
    image = np.full((HEIGHT, WIDTH, 3), (153, 89, 64), np.uint8)
    depth = np.full((HEIGHT, WIDTH), CAMERA_Z_M - SURFACE_Z_M, np.float32)
    top = CAMERA_Z_M - SURFACE_Z_M - BOX_M[2]
    v, u = np.mgrid[:HEIGHT, :WIDTH]
    on_top = ((np.abs((u - WIDTH / 2) * top / FOCAL_PX - (x - CAMERA_X_M)) < BOX_M[0] / 2)
              & (np.abs((v - HEIGHT / 2) * top / FOCAL_PX + y) < BOX_M[1] / 2))
    image[on_top] = (26, 26, 204)
    depth[on_top] = top
    return image, depth


# Camera and operator around the node under test
class Camera:

    def __init__(self, frame_timeout_s: float):
        self.process = subprocess.Popen([
            os.environ['BOX_DETECTOR_NODE'], '--ros-args', '-p', 'colours:=[red]',
            '-p', 'colours_rgb:=[0.8, 0.1, 0.1]', '-p', f'box_size_m:={BOX_M}',
            '-p', f'surface_z_m:={SURFACE_Z_M}', '-p', f'frame_timeout_s:={frame_timeout_s}'])
        rclpy.init()
        self.node = rclpy.create_node('box_detector_test')
        self.image = self.node.create_publisher(Image, 'image', 5)
        self.depth = self.node.create_publisher(Image, 'depth_image', 5)
        self.info = self.node.create_publisher(CameraInfo, 'camera_info', 5)
        self.client = self.node.create_client(DetectBoxes, 'detect_boxes')
        self.tf = StaticTransformBroadcaster(self.node)
        pose = TransformStamped()
        pose.header.frame_id, pose.child_frame_id = 'base_footprint', 'camera'
        pose.transform.translation.x = CAMERA_X_M
        pose.transform.translation.z = CAMERA_Z_M
        # Half a turn around x, so that the optical axis points down
        pose.transform.rotation.x, pose.transform.rotation.w = 1.0, 0.0
        self.tf.sendTransform(pose)

    def spin_until(self, condition, what: str):
        deadline = time.monotonic() + TIMEOUT_S
        while not condition():
            assert time.monotonic() < deadline, f'timed out waiting for {what}'
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def listeners(self) -> int:
        return sum(p.get_subscription_count() for p in (self.image, self.depth, self.info))

    # Sends a request -> its future, once the node listens to the camera
    def ask(self):
        assert self.client.wait_for_service(TIMEOUT_S)
        future = self.client.call_async(DetectBoxes.Request())
        self.spin_until(lambda: self.listeners() == 3, 'the node to listen')
        return future

    # Shows the same frame again and again like a real camera, or none -> the answer
    def answer(self, future, frame: tuple | None = None):
        def answered():
            if frame:
                self.show(*frame)
            return future.done()

        self.spin_until(answered, 'the answer')
        return future.result()

    # age_s moves the stamp back, depth is sent as it is
    def show(self, image, depth, age_s: float = 0.0):
        stamp = (self.node.get_clock().now() - Duration(seconds=age_s)).to_msg()
        info = CameraInfo(k=[FOCAL_PX, 0.0, WIDTH / 2, 0.0, FOCAL_PX, HEIGHT / 2, 0.0, 0.0, 1.0])
        frames = [(self.info, info)]
        for publisher, array, encoding in (
                (self.image, image, 'bgr8'),
                (self.depth, depth, '32FC1' if depth.dtype == np.float32 else '16UC1')):
            frames.append((publisher, Image(
                height=array.shape[0], width=array.shape[1], encoding=encoding,
                step=array.strides[0], data=array.tobytes())))
        for publisher, message in frames:
            message.header.stamp = stamp
            message.header.frame_id = 'camera'
            publisher.publish(message)

    # Raises AssertionError if the node crashed or did not stop when asked to
    def close(self):
        self.process.terminate()
        try:
            assert self.process.wait(TIMEOUT_S) == 0, 'the node did not exit cleanly'
        finally:
            # Does nothing to a process that has ended
            self.process.kill()
            self.node.destroy_node()
            rclpy.shutdown()


@pytest.fixture
def camera(request):
    camera = Camera(getattr(request, 'param', PATIENT_S))
    yield camera
    camera.close()


def test_answers_from_the_second_frame_and_stops_listening(camera):
    future = camera.ask()
    # The first frame of a camera that has just started is not used
    camera.show(*draw(0.30, -0.10))
    answer = camera.answer(future, draw(0.37, 0.12))
    assert answer.success, answer.message
    assert answer.header.frame_id == 'base_footprint'
    assert [box.colour for box in answer.boxes] == ['red']
    position = answer.boxes[0].position
    assert (position.x, position.y, position.z) == pytest.approx((0.37, 0.12, 0.435), abs=0.003)
    camera.spin_until(lambda: camera.listeners() == 0, 'the node to stop listening')


def test_frames_from_before_the_request_do_not_count(camera):
    future = camera.ask()
    camera.show(*draw(0.30, -0.10), age_s=60.0)
    camera.show(*draw(0.30, -0.10), age_s=30.0)
    answer = camera.answer(future, draw(0.37, 0.12))
    assert answer.success, answer.message
    assert answer.boxes[0].position.y == pytest.approx(0.12, abs=0.003)


def test_every_caller_that_waits_gets_an_answer(camera):
    for future in [camera.ask(), camera.ask()]:
        assert camera.answer(future, draw(0.37, 0.12)).success


@pytest.mark.parametrize('camera', [IMPATIENT_S], indirect=True)
def test_a_silent_camera_is_an_error_and_the_next_request_works(camera):
    answer = camera.answer(camera.ask())
    assert not answer.success
    assert answer.message == 'no camera frame arrived in time'
    camera.spin_until(lambda: camera.listeners() == 0, 'the node to stop listening')
    assert camera.answer(camera.ask(), draw(0.37, 0.12)).success


@pytest.mark.parametrize('spoil', [
    lambda depth: (depth * 1000).astype(np.uint16), lambda depth: depth[:100].copy()],
    ids=['millimetres', 'another size'])
def test_depth_that_cannot_be_used_is_an_error(camera, spoil):
    image, depth = draw(0.37, 0.12)
    answer = camera.answer(camera.ask(), (image, spoil(depth)))
    assert not answer.success
    assert 'depth' in answer.message
