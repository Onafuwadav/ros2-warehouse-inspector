#!/usr/bin/env python3
# Saves pictures of a camera topic while a run goes on, for the demo of the dashboard

# Each picture is a JPEG named by the time it arrived (ms since 1970), see backend/export_demo.py
# Usage, until Ctrl+C, with inspection.launch.py debug_image:=true for the drawn markers:
#   python3 eval/record_frames.py /aruco_detector/debug_image eval/runs/frames/robot
#   python3 eval/record_frames.py /wrist_camera/image eval/runs/frames/arm

import argparse
import pathlib
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

WIDTH_PX = 480
JPEG_QUALITY = 90


class FrameRecorder(Node):

    def __init__(self, topic: str, folder: pathlib.Path, rate_hz: float):
        super().__init__('frame_recorder')
        self._folder = folder
        self._gap_ms = 1000.0 / rate_hz
        self._next_ms = 0.0
        self._bridge = CvBridge()
        self.count = 0
        self.create_subscription(Image, topic, self._save, 1)

    # Raises OSError if the picture cannot be written
    def _save(self, msg: Image):
        now_ms = time.time() * 1000.0
        if now_ms < self._next_ms:
            return
        # Counted from when it was due, so that a late picture does not make all others later
        self._next_ms += self._gap_ms
        if self._next_ms <= now_ms:
            self._next_ms = now_ms + self._gap_ms
        picture = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        height = round(picture.shape[0] * WIDTH_PX / picture.shape[1])
        picture = cv2.resize(picture, (WIDTH_PX, height), interpolation=cv2.INTER_AREA)
        file = self._folder / f'{now_ms:.0f}.jpg'
        if not cv2.imwrite(str(file), picture, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]):
            raise OSError(f'cannot write {file.name}')
        self.count += 1


def main():
    parser = argparse.ArgumentParser(description='Save the pictures of a camera topic')
    parser.add_argument('topic')
    parser.add_argument('folder', type=pathlib.Path)
    parser.add_argument('--rate', type=float, default=5.0, help='pictures per second')
    args = parser.parse_args()
    if args.rate <= 0:
        parser.error('--rate must be more than 0')
    args.folder.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = FrameRecorder(args.topic, args.folder, args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f'Saved {node.count} pictures')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
