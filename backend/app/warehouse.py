# The warehouse as the robot knows it: its saved map, shelves, stations and box colours

import math
import pathlib
from dataclasses import dataclass
from typing import Any

import yaml

# Value of a map pixel that Nav2 takes for free, the others are walls or unknown
FREE = 254


@dataclass(frozen=True)
class Warehouse:
    # Map pixels row by row from the top, and the map position of the lower left corner (m)
    pixels: bytes
    width: int
    height: int
    resolution: float
    origin: tuple[float, float]
    robot_radius: float
    # Where the robot stands to inspect one side of a shelf, as in inspection_waypoints.yaml
    waypoints: list[dict[str, Any]]
    # Shelves and bays -> x, y and yaw of the robot when it is docked there (m, rad)
    stations: dict[str, list[float]]
    colours: list[str]
    # Focus score below which the robot reports a marker as blurry
    focus_threshold: float

    @property
    def shelves(self) -> list[str]:
        return sorted({waypoint['shelf'] for waypoint in self.waypoints})

    # map position (m) -> True if the whole robot fits there without touching anything
    def fits(self, x: float, y: float) -> bool:
        column = (x - self.origin[0]) / self.resolution
        row = self.height - (y - self.origin[1]) / self.resolution
        reach = self.robot_radius / self.resolution
        if not (0 <= column < self.width and 0 <= row < self.height):
            return False
        return all(
            0 <= i < self.width
            and 0 <= j < self.height
            and self.pixels[j * self.width + i] == FREE
            for j in range(math.floor(row - reach), math.ceil(row + reach))
            for i in range(math.floor(column - reach), math.ceil(column + reach))
            if _distance_to_pixel(column - i, row - j) < reach
        )


# point relative to a pixel's corner -> distance to the pixel, both in pixels
def _distance_to_pixel(x: float, y: float) -> float:
    return math.hypot(max(-x, 0, x - 1), max(-y, 0, y - 1))


# binary PGM file -> width, height and pixels
# Raises ValueError if it is not the kind of file that Nav2's map saver writes
def read_pgm(path: pathlib.Path) -> tuple[int, int, bytes]:
    magic, size, deepest, pixels = path.read_bytes().split(b'\n', 3)
    width, height = map(int, size.split())
    if magic != b'P5' or deepest != b'255' or len(pixels) != width * height:
        raise ValueError(f'{path.name} is not a map with 8 bit pixels')
    return width, height, pixels


# folder of inspector_bringup -> warehouse
# Raises OSError, KeyError or ValueError if a file is missing or not as expected
def load_warehouse(bringup: pathlib.Path) -> Warehouse:
    def load(name: str) -> Any:
        return yaml.safe_load((bringup / name).read_text())

    about = load('maps/warehouse.yaml')
    if about['mode'] != 'trinary' or about['negate'] or about['origin'][2]:
        raise ValueError('the map has to be trinary, not negated and not turned')
    width, height, pixels = read_pgm(bringup / 'maps' / about['image'])
    costmap = load('config/nav2_params.yaml')['global_costmap']['global_costmap']
    return Warehouse(
        pixels=pixels,
        width=width,
        height=height,
        resolution=about['resolution'],
        origin=(about['origin'][0], about['origin'][1]),
        robot_radius=costmap['ros__parameters']['robot_radius'],
        waypoints=load('config/inspection_waypoints.yaml')['waypoints'],
        stations={name: dock['pose'] for name, dock in load('config/docks.yaml')['docks'].items()},
        colours=list(load('config/stock.yaml')['colours']),
        focus_threshold=load('config/inspection_camera.yaml')['focus_threshold'],
    )
