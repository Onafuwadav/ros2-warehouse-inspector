# Unit tests for cameras.py

import base64
import json
import types

import cv2
from inspector_bridge import cameras as cameras_module
from inspector_bridge.cameras import Cameras, encode, MAX_JPEG_BYTES
from inspector_bridge.outbox import Outbox
import numpy as np
import pytest
from sensor_msgs.msg import Image

PERIOD_S = 0.25


def decode(jpeg: bytes) -> np.ndarray:
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


# (height, width) before and after
@pytest.mark.parametrize('before, after', [
    ((960, 1280), (360, 480)), ((1000, 500), (480, 240)), ((240, 320), (240, 320)),
    ((1, 5000), (1, 480))])
def test_only_large_pictures_are_made_smaller(before, after):
    picture = np.zeros((*before, 3), np.uint8)
    picture[:] = (0, 0, 200)
    small = decode(encode(picture))
    assert small.shape[:2] == after
    # Still red, in the order blue, green, red
    assert np.abs(small.reshape(-1, 3).mean(axis=0) - (0, 0, 200)).max() < 5


# Noise is the hardest to compress
def test_picture_with_a_lot_in_it_still_fits_into_a_message():
    noise = np.random.default_rng(1).integers(0, 256, (360, 480, 3), np.uint8)
    good = cv2.imencode('.jpg', noise, [cv2.IMWRITE_JPEG_QUALITY, 80])[1]
    assert len(good) > MAX_JPEG_BYTES
    jpeg = encode(noise)
    assert len(jpeg) <= MAX_JPEG_BYTES
    assert decode(jpeg).shape == noise.shape
    # Half of the backend's largest message, with room for the other fields
    assert 4 * (MAX_JPEG_BYTES + 2) // 3 + 200 < 2**15


def test_picture_that_cannot_be_sent_is_refused(monkeypatch):
    with pytest.raises(ValueError, match='empty'):
        encode(np.zeros((0, 0, 3), np.uint8))
    monkeypatch.setattr('inspector_bridge.cameras.MAX_JPEG_BYTES', 100)
    with pytest.raises(ValueError, match='too large'):
        encode(np.zeros((360, 480, 3), np.uint8))


# Cameras without ROS or a backend, where the test sets the time
class Setup:

    def __init__(self, monkeypatch):
        self.time = 100.0
        monkeypatch.setattr(cameras_module.time, 'monotonic', lambda: self.time)
        self.link = types.SimpleNamespace(connected=True)
        self.outbox = Outbox(10)
        node = types.SimpleNamespace(
            create_subscription=lambda _, topic, *rest: topic, destroy_subscription=lambda _: None)
        self.cameras = Cameras(node, self.link, self.outbox, 1.0 / PERIOD_S)
        self.cameras.watch(['front', 'wrist'])

    # Lets a camera publish a grey picture of this brightness
    def show(self, name: str, brightness: int = 0):
        self.cameras._on_image(name, Image(
            height=2, width=2, encoding='rgb8', step=6, data=bytes([brightness] * 12)))

    # Answers what waits -> the messages
    def take(self) -> list[dict]:
        waiting = self.outbox.after(0)
        for seq, _ in waiting:
            self.outbox.remove(seq)
        return [json.loads(text) for _, text in waiting]

    # -> the cameras whose pictures were sent
    def answer(self) -> list[str]:
        return [message['camera'] for message in self.take()]


@pytest.fixture
def setup(monkeypatch):
    return Setup(monkeypatch)


def test_no_camera_is_sent_more_often_than_allowed(setup):
    sent = 0
    # 10 s of a camera with 32 pictures per second, all answered at once
    for _ in range(320):
        setup.show('front')
        sent += len(setup.answer())
        setup.time += 1 / 32
    # The first two may follow each other at once
    assert sent in (40, 41)


# So that a slow connection still has room for the other messages
def test_one_picture_at_a_time_and_the_cameras_take_turns(setup):
    sent = []
    for _ in range(4):
        # The front camera is always the first to have a new picture
        for _ in range(3):
            setup.show('front')
            setup.show('wrist')
        sent.append(setup.answer())
        setup.time += 2 * PERIOD_S
    assert sent == [['front'], ['wrist'], ['front'], ['wrist']]


def test_newest_picture_is_sent_when_the_turn_comes(setup):
    setup.show('front')
    for brightness in (50, 100, 200):
        setup.show('wrist', brightness)
    setup.answer()
    # Its turn comes with the next picture of any camera
    setup.time += 2 * PERIOD_S
    setup.show('front')
    (message,) = setup.take()
    assert message['camera'] == 'wrist'
    assert abs(decode(base64.b64decode(message['jpeg'])).mean() - 200) < 5


def test_camera_that_nobody_watches_any_more_is_not_in_line(setup):
    setup.show('front')
    setup.show('wrist')
    setup.answer()
    setup.cameras.watch(['front'])
    setup.time += 2 * PERIOD_S
    setup.show('front')
    assert setup.answer() == ['front']


def test_nothing_is_kept_for_a_later_connection(setup):
    setup.show('front')
    setup.show('wrist')
    setup.answer()
    setup.link.connected = False
    setup.show('front')
    assert len(setup.outbox) == 0
    setup.link.connected = True
    setup.time += 2 * PERIOD_S
    setup.show('front')
    # Not the one of the other camera from before
    assert [json.loads(text)['camera'] for _, text in setup.outbox.after(0)] == ['front']
    setup.outbox.forget_brief()
    assert len(setup.outbox) == 0
