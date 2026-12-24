# Draw where the robot drove in each lap onto the saved map, for eval/judge_scenario.py

# Input is the folder of each lap from eval/record_run.py, output is a png

import math
import pathlib

from common import CONFIG_DIR, map_to_world, read_csv
from compare_controllers import TOUCHING_M
import cv2
from nav_success import NAV_FAILED
import numpy as np
import yaml

MAP = CONFIG_DIR.parent / 'maps' / 'warehouse.yaml'
# Pixels of the picture per pixel of the map
SCALE = 4
# Blue, orange and green for the first laps, then again from the start, as (blue, green, red)
COLOURS = ((180, 90, 20), (30, 130, 230), (90, 150, 40))
BAD = (40, 40, 210)
GOOD = (110, 110, 110)


# The saved map as a picture that can be drawn on, raises OSError if it cannot be read
class Floor:

    def __init__(self, spawn: dict):
        with open(MAP) as f:
            info = yaml.safe_load(f)
        grid = cv2.imread(str(MAP.parent / info['image']), cv2.IMREAD_GRAYSCALE)
        if grid is None:
            raise OSError(f"cannot read {info['image']}")
        self.picture = cv2.cvtColor(
            cv2.resize(grid, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST),
            cv2.COLOR_GRAY2BGR)
        self._spawn, self._origin = spawn, info['origin']
        self._pixels_per_m = SCALE / info['resolution']

    # places in the world as rows of x and y (m) -> their pixels as rows of column and row
    def pixels(self, places) -> np.ndarray:
        x, y = (np.asarray(places, dtype=float) - [self._spawn['x'], self._spawn['y']]).T
        # The map starts at the spawn pose
        c, s = math.cos(self._spawn['yaw']), math.sin(self._spawn['yaw'])
        columns = (c * x + s * y - self._origin[0]) * self._pixels_per_m
        rows = (c * y - s * x - self._origin[1]) * self._pixels_per_m
        # y points up, and rows are counted from the top
        return np.round([columns, len(self.picture) - rows]).T.astype(np.int32)

    # Draws a line through the places, in the order they come
    def path(self, places, colour: tuple):
        cv2.polylines(self.picture, [self.pixels(places)], False, colour, 2, cv2.LINE_AA)

    # Draws a circle around each place, radius and thickness in pixels, where -1 fills it
    def circles(self, places, colour: tuple, radius: int, thickness: int):
        for centre in self.pixels(places).tolist() if len(places) else ():
            cv2.circle(self.picture, centre, radius, colour, thickness, cv2.LINE_AA)


# rows of room.csv and ground_truth.csv -> places in the world where the robot touched something
def touches(room: list, truth: np.ndarray) -> np.ndarray:
    stamps = [float(row['stamp']) for row in room if float(row['room_m']) < TOUCHING_M]
    return np.stack([np.interp(stamps, truth[:, 0], truth[:, axis]) for axis in (1, 2)], axis=1)


# lap folders, waypoints in the map frame, spawn pose and path of the png -> writes the png
# Raises OSError if the map cannot be read or the png not written
def draw_laps(laps: list, waypoints: list, spawn: dict, out: pathlib.Path):
    floor = Floor(spawn)
    stops = {waypoint['marker_id']: map_to_world(waypoint['x'], waypoint['y'], 0.0, spawn)[:2]
             for waypoint in waypoints}
    missed, touched = set(), []
    for i, lap in enumerate(laps):
        truth = np.array([[float(row[key]) for key in ('stamp', 'x', 'y')]
                          for row in read_csv(lap / 'ground_truth.csv')])
        floor.path(truth[:, 1:], COLOURS[i % len(COLOURS)])
        touched.append(touches(read_csv(lap / 'room.csv'), truth))
        missed |= stops.keys() - {
            int(row['expected_id']) for row in read_csv(lap / 'inspection_results.csv')
            if int(row['status']) != NAV_FAILED}
    # Red rings are stops that a lap did not reach, and red dots places where it touched something
    for marker, place in stops.items():
        floor.circles([place], BAD if marker in missed else GOOD, 14, 3)
    floor.circles(np.concatenate(touched), BAD, 6, -1)
    if not cv2.imwrite(str(out), floor.picture):
        raise OSError(f'cannot write {out.name}')
