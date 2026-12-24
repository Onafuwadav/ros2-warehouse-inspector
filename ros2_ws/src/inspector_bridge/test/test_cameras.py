# Unit tests for encode() of cameras.py, the rest is tested with the node

import cv2
from inspector_bridge.cameras import encode, MAX_JPEG_BYTES
import numpy as np
import pytest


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


def test_picture_that_cannot_be_sent_is_refused(monkeypatch):
    with pytest.raises(ValueError, match='empty'):
        encode(np.zeros((0, 0, 3), np.uint8))
    monkeypatch.setattr('inspector_bridge.cameras.MAX_JPEG_BYTES', 100)
    with pytest.raises(ValueError, match='too large'):
        encode(np.zeros((360, 480, 3), np.uint8))
