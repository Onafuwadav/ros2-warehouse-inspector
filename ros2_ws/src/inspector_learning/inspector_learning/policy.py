# Runs the trained network and keeps its commands within what the robot can do

import pathlib

import cv2
from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
import numpy as np


class Policy:

    # ONNX file with observations in, and speeds as a share of MAX_SPEED out
    # Raises RuntimeError if the file is missing or takes a different observation
    def __init__(self, model: pathlib.Path):
        try:
            # OpenCV runs small networks itself, so the robot needs no machine learning library
            self._net = cv2.dnn.readNetFromONNX(str(model))
            sample = self._run(np.zeros(OBSERVATION_SIZE, dtype=np.float32))
        except cv2.error as e:
            # OpenCV's own text holds the full path of the file
            name = pathlib.Path(model).name
            raise RuntimeError(f'cannot use the model {name} (OpenCV error {e.code})') from None
        if sample.shape != (2,):
            raise RuntimeError(f'the model gives {sample.shape} numbers, not a speed and a turn')

    def _run(self, observation: np.ndarray) -> np.ndarray:
        self._net.setInput(observation.reshape(1, -1))
        return self._net.forward().ravel().astype(float)

    # observation from observe() -> forward and turning speed (m/s, rad/s), never above MAX_SPEED
    # Raises ValueError if the network fails, or a number that goes in or comes out is not finite
    def act(self, observation: np.ndarray) -> np.ndarray:
        if not np.isfinite(observation).all():
            raise ValueError('the observation holds a number that is not finite')
        try:
            action = self._run(observation)
        except cv2.error as e:
            raise ValueError(f'the network failed (OpenCV error {e.code})') from None
        if not np.isfinite(action).all():
            raise ValueError('the network gave a number that is not finite')
        return np.clip(action, -1.0, 1.0) * MAX_SPEED


# wanted and last speed, largest change of each per second, time since the last one (s) -> speed
def limit_change(wanted, last, max_accel, elapsed_s: float) -> np.ndarray:
    step = np.asarray(max_accel) * max(0.0, elapsed_s)
    return np.asarray(last) + np.clip(np.asarray(wanted) - np.asarray(last), -step, step)
