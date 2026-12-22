# Checks that the wrist camera's lens and the look pose fit the reach of the arm

import math
import pathlib

from ament_index_python.packages import get_package_share_directory
import yaml

BRINGUP = pathlib.Path(get_package_share_directory('inspector_bringup'), 'config')
SETTINGS = pathlib.Path(__file__).parents[1] / 'config' / 'manipulation.yaml'

# From link5, which carries the camera, to the point between the fingertips (m)
HAND_M = 0.126
# Box centre furthest to the side within reach, at the front of a shelf (m)
BOX_X_M, BOX_Y_M = 0.34, 0.24


def load(path: pathlib.Path) -> dict:
    return yaml.safe_load(path.read_text())


def test_look_pose_shows_boxes_as_far_to_the_side_as_the_arm_reaches():
    camera = load(BRINGUP / 'arm.yaml')['wrist_camera']
    width, _, height = load(BRINGUP / 'stock.yaml')['size_m']
    surface_z = load(BRINGUP / 'cabinet.yaml')['height_m']
    x, _, z, pitch = load(SETTINGS)['pick_place_node']['ros__parameters']['look_pose']
    c, s = math.cos(pitch), math.sin(pitch)
    camera_x = x + (camera['x'] - HAND_M) * c + camera['z'] * s
    camera_z = z - (camera['x'] - HAND_M) * s + camera['z'] * c

    # Far edge of the box's top, along the direction the camera looks in
    tilt = pitch + camera['pitch']
    depth = ((BOX_X_M + width / 2 - camera_x) * math.cos(tilt)
             + (camera_z - surface_z - height) * math.sin(tilt))
    # The detector takes a top for a box if at least 0.8 of that edge is in the picture
    assert depth * math.tan(camera['hfov_rad'] / 2) > BOX_Y_M + (0.8 - 0.5) * width
