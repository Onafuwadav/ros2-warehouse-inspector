# The saved map, and that the robot's own places in it are free

import base64
import pathlib

import pytest

from app.config import BACKEND_DIR
from app.warehouse import Warehouse, load_warehouse, read_pgm

BRINGUP = BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup'


# Room of 5 x 4 pixels of 1 m with its lower left corner at (10, 20), and one wall pixel at the
# upper right, from (14, 23) to (15, 24)
def make_room(robot_radius):
    pixels = bytearray(b'\xfe' * 20)
    pixels[4] = 0
    return Warehouse(bytes(pixels), 5, 4, 1.0, (10.0, 20.0), robot_radius, [], {}, [], 0.0)


@pytest.mark.parametrize(
    'x, y, fits',
    [
        (12.5, 22.0, True),
        # Right next to the walls of the room, and just too close
        (10.5, 20.5, True),
        (10.4, 20.5, False),
        (10.5, 20.4, False),
        (14.5, 20.5, True),
        (14.6, 20.5, False),
        (12.0, 23.5, True),
        (12.0, 23.6, False),
        # Below and left of the wall pixel, and diagonally past its corner
        (14.5, 22.5, True),
        (14.5, 22.6, False),
        (13.5, 23.5, True),
        (13.6, 23.5, False),
        (13.7, 22.7, False),
        (13.6, 22.6, True),
        # Outside
        (9.0, 22.0, False),
        (12.0, 30.0, False),
        (1e300, 22.0, False),
        (12.0, -1e300, False),
    ],
)
def test_robot_fits_only_where_all_of_it_is_on_free_pixels(x, y, fits):
    assert make_room(0.5).fits(x, y) is fits


def test_robot_can_reach_every_place_it_has_to():
    warehouse = load_warehouse(BRINGUP)
    assert len(warehouse.waypoints) == 16
    assert len(warehouse.shelves) == 8
    assert set(warehouse.shelves) < set(warehouse.stations)
    assert all(warehouse.fits(place['x'], place['y']) for place in warehouse.waypoints)
    assert all(warehouse.fits(x, y) for x, y, _ in warehouse.stations.values())


# Each marker is about 0.8 m in front of its waypoint, so the shelf is 1 m ahead
def test_shelves_and_walls_are_not_free():
    warehouse = load_warehouse(BRINGUP)
    for place in warehouse.waypoints:
        ahead = 1.0 if place['yaw'] > 0 else -1.0
        assert not warehouse.fits(place['x'], place['y'] + ahead)
    assert not warehouse.fits(-5.0, 0.0)


@pytest.mark.parametrize(
    'content',
    [b'P2\n2 1\n255\n\xfe\xfe', b'P5\n2 1\n65535\n\xfe\xfe', b'P5\n2 1\n255\n\xfe', b'P5'],
)
def test_other_images_are_refused(tmp_path: pathlib.Path, content):
    (tmp_path / 'map.pgm').write_bytes(content)
    with pytest.raises(ValueError):
        read_pgm(tmp_path / 'map.pgm')


@pytest.mark.parametrize(
    'old, new', [('trinary', 'scale'), ('negate: 0', 'negate: 1'), ('-4.586, 0]', '-4.586, 1]')]
)
def test_other_kinds_of_map_are_refused(tmp_path: pathlib.Path, old, new):
    about = (BRINGUP / 'maps' / 'warehouse.yaml').read_text()
    assert old in about
    (tmp_path / 'maps').mkdir()
    (tmp_path / 'maps' / 'warehouse.yaml').write_text(about.replace(old, new))
    with pytest.raises(ValueError, match='trinary'):
        load_warehouse(tmp_path)


# Pixels may hold the byte that also ends a line
def test_pixels_that_look_like_line_ends_are_kept(tmp_path: pathlib.Path):
    (tmp_path / 'map.pgm').write_bytes(b'P5\n3 1\n255\n\n\xfe\n')
    assert read_pgm(tmp_path / 'map.pgm') == (3, 1, b'\n\xfe\n')


def test_warehouse_of_the_api_is_the_one_of_the_robot(client):
    described = client.get('/warehouse').json()
    warehouse = load_warehouse(BRINGUP)
    assert base64.b64decode(described['map'].pop('pixels')) == warehouse.pixels
    assert described['map'] == {
        'width': 282,
        'height': 183,
        'resolution': 0.05,
        'x': -1.047,
        'y': -4.586,
    }
    assert described['shelves'][0] == 'shelf_A1'
    assert len(described['waypoints']) == 16
    assert {'loading_bay', 'offloading_bay'} < {place['name'] for place in described['stations']}
    assert 'red' in described['colours']
