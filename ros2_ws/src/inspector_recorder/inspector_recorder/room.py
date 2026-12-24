# Laser scan -> how much room there is around the robot

import math

import numpy as np

# Half the length and width of the robot with its wheels, around the laser at its centre (m)
HALF_BODY_M = (0.1325, 0.153)


# laser ranges (m), angle of the first and between two (rad) -> room around the robot's body (m)
# 0 when something touches it, infinite when no beam hits anything
def room_around(ranges, first: float, step: float) -> float:
    ranges = np.asarray(ranges, dtype=float)
    angles = first + step * np.arange(len(ranges))
    # Minus infinite is closer than the laser can measure, which is only the robot's own arm column
    hit = np.isfinite(ranges)
    points = ranges[hit, None] * np.stack([np.cos(angles[hit]), np.sin(angles[hit])], axis=1)
    outside = np.maximum(np.abs(points) - HALF_BODY_M, 0.0)
    return float(np.hypot(*outside.T).min(initial=math.inf))
