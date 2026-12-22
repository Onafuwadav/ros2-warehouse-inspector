# Unit tests for choosing where to drive while recording

# Start from root with the workspace sourced:
#   python3 -m pytest learning/tests/test_record_demos.py

import math

from common import MAP_FILE
import cv2
import numpy as np
import pytest
import record_demos
import yaml


# 2 x 2 m map with 0.1 m cells and a wall across it at x = 1.0 to 1.2 m, start at x0, y0 = -0.5
@pytest.fixture
def walled_map(tmp_path):
    image = np.full((20, 20), 254, dtype=np.uint8)
    image[:, 10:12] = 0
    cv2.imwrite(str(tmp_path / 'map.pgm'), image)
    path = tmp_path / 'map.yaml'
    path.write_text(yaml.safe_dump({
        'image': 'map.pgm', 'resolution': 0.1, 'origin': [-0.5, -0.5, 0], 'free_thresh': 0.25}))
    return path


def test_free_places_are_clear_of_the_wall_and_on_the_robots_side(walled_map):
    places = record_demos.free_places(walled_map, 0.3)
    # The wall starts 0.5 m right of the map's origin, and the robot cannot get past it
    assert places[:, 0].min() == pytest.approx(-0.45)
    assert 0.1 < places[:, 0].max() <= 0.25
    assert places[:, 1].min() == pytest.approx(-0.45)
    assert places[:, 1].max() == pytest.approx(1.45)


def test_map_problems_are_reported(walled_map):
    with pytest.raises(ValueError, match='start'):
        record_demos.free_places(walled_map, 5.0)
    (walled_map.parent / 'map.pgm').unlink()
    with pytest.raises(FileNotFoundError, match='map.pgm'):
        record_demos.free_places(walled_map, 0.3)


def test_goals_repeat_with_the_seed_and_have_room():
    goals = record_demos.draw_goals(40, 3)
    assert goals == record_demos.draw_goals(40, 3)
    assert goals != record_demos.draw_goals(40, 4)
    places = record_demos.free_places(MAP_FILE, 0.22)
    for x, y, yaw in goals:
        assert np.hypot(places[:, 0] - x, places[:, 1] - y).min() < 0.05
        assert -math.pi <= yaw <= math.pi
