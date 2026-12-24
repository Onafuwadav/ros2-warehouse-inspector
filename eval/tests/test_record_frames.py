# Tests which pictures of a camera are saved, and under which names

import cv2
from cv_bridge import CvBridge
import numpy as np
import pytest
import rclpy
import record_frames


@pytest.fixture
def recorder(tmp_path):
    rclpy.init()
    node = record_frames.FrameRecorder('/camera', tmp_path, 5.0)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_pictures_are_named_by_time_and_kept_to_the_rate(recorder, tmp_path, monkeypatch):
    msg = CvBridge().cv2_to_imgmsg(np.zeros((480, 640, 3), np.uint8), 'bgr8')
    # Seconds; the one at 1000.45 is 50 ms late, and the next one still comes on time
    for stamp in (1000.0, 1000.1, 1000.2, 1000.3, 1000.45, 1000.6, 1005.0, 1005.1):
        monkeypatch.setattr(record_frames.time, 'time', lambda now=stamp: now)
        recorder._save(msg)
    names = sorted(int(file.stem) for file in tmp_path.glob('*.jpg'))
    assert names == [1000000, 1000200, 1000450, 1000600, 1005000]
    assert recorder.count == 5
    # Made smaller without changing its shape
    assert cv2.imread(str(tmp_path / '1000000.jpg')).shape == (360, 480, 3)


def test_a_picture_that_cannot_be_saved_is_told(recorder, tmp_path, monkeypatch):
    msg = CvBridge().cv2_to_imgmsg(np.zeros((48, 64, 3), np.uint8), 'bgr8')
    monkeypatch.setattr(record_frames.cv2, 'imwrite', lambda *_: False)
    with pytest.raises(OSError, match='cannot write'):
        recorder._save(msg)
