# Unit tests for the Tenengrad score on hand-built images with known gradients

import cv2
from inspector_focus import tenengrad as tg
import numpy as np
import pytest


def step_edge(size=64, low=0, high=200):
    image = np.full((size, size), low, dtype=np.uint8)
    image[:, size // 2:] = high
    return image


def test_flat_image_scores_zero():
    assert tg.tenengrad(np.full((32, 32), 128.0)) == 0.0


def test_empty_image_scores_zero():
    assert tg.tenengrad(np.zeros((0, 0))) == 0.0


def test_ramp_matches_sobel_by_hand():
    # Ramp rising 1 per column: 3x3 Sobel gives gx = 8 inside, 0 on the two reflected edge columns
    size = 32
    ramp = np.tile(np.arange(size, dtype=np.float64), (size, 1))
    assert tg.tenengrad(ramp) == pytest.approx(64.0 * (size - 2) / size)


def test_blur_lowers_score_monotonically():
    gray = tg.to_gray(step_edge())
    scores = [tg.tenengrad(cv2.GaussianBlur(gray, (0, 0), s) if s else gray)
              for s in (0, 1, 2, 4, 8)]
    assert all(a > b for a, b in zip(scores, scores[1:]))


def test_stronger_edge_scores_higher():
    weak = tg.tenengrad(tg.to_gray(step_edge(high=50)))
    strong = tg.tenengrad(tg.to_gray(step_edge(high=200)))
    # Gradient scales with contrast, so the squared score scales with its square
    assert strong == pytest.approx(weak * (200 / 50) ** 2)


def test_to_gray_accepts_bgr_and_gray():
    bgr = np.zeros((4, 4, 3), dtype=np.uint8)
    bgr[..., 2] = 255
    assert tg.to_gray(bgr)[0, 0] == pytest.approx(76.0)
    assert tg.to_gray(np.full((4, 4), 9, dtype=np.uint8))[0, 0] == 9.0


def test_to_gray_rejects_other_shapes():
    with pytest.raises(ValueError):
        tg.to_gray(np.zeros((4, 4, 4)))


def test_bad_inputs_raise():
    with pytest.raises(ValueError):
        tg.tenengrad(np.zeros((4, 4, 3)))
    with pytest.raises(ValueError):
        tg.tenengrad(np.zeros((4, 4)), ksize=2)


def test_crop_roi():
    image = np.arange(100).reshape(10, 10)
    assert tg.crop_roi(image, 0, 0, 0, 0) is image
    assert tg.crop_roi(image, 2, 3, 4, 5).shape == (5, 4)
    assert tg.crop_roi(image, 8, 8, 5, 5).shape == (2, 2)
    with pytest.raises(ValueError):
        tg.crop_roi(image, 20, 20, 5, 5)
    with pytest.raises(ValueError):
        tg.crop_roi(image, -1, 0, 5, 5)
