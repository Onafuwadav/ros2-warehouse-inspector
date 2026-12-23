# Unit tests for running the network and keeping its commands within the robot's limits

import pathlib
import types

import cv2
from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import limit_change, Policy
import numpy as np
import pytest

MODELS = pathlib.Path(__file__).resolve().parents[1] / 'models'
MODEL = MODELS / 'reinforcement.onnx'


# function: numbers -> policy whose network always answers them
@pytest.fixture
def policy_that_says(monkeypatch):
    def make(*answer):
        policy = Policy(MODEL)
        monkeypatch.setattr(policy, '_run', lambda observation: np.array(answer))
        return policy
    return make


def test_missing_and_broken_models_are_refused(tmp_path):
    broken = tmp_path / 'broken.onnx'
    broken.write_bytes(b'not a network')
    for path in (tmp_path / 'missing.onnx', broken):
        with pytest.raises(RuntimeError, match=path.name) as refused:
            Policy(path)
        # Messages end up in logs, which show no folders of the machine
        assert str(tmp_path) not in str(refused.value)


# A network that fails like OpenCV does when the number of inputs is wrong, or gives three numbers
@pytest.mark.parametrize('answer', [None, np.zeros((1, 3))])
def test_models_for_something_else_are_refused(monkeypatch, answer):
    def forward():
        if answer is None:
            raise cv2.error('wrong size')
        return answer
    monkeypatch.setattr(cv2.dnn, 'readNetFromONNX', lambda file: types.SimpleNamespace(
        setInput=lambda blob: None, forward=forward))
    with pytest.raises(RuntimeError, match='other.onnx' if answer is None else r'\(3,\)'):
        Policy(pathlib.Path('other.onnx'))


def test_network_that_fails_while_driving_is_reported():
    policy = Policy(MODEL)
    with pytest.raises(ValueError, match='network failed'):
        policy.act(np.zeros(OBSERVATION_SIZE + 2, dtype=np.float32))


@pytest.mark.parametrize('answer, expected', [
    ((0.5, -0.5), (0.13, -0.91)), ((7.0, -7.0), (0.26, -1.82)), ((0.0, 0.0), (0.0, 0.0))])
def test_answer_is_a_share_of_the_top_speed(policy_that_says, answer, expected):
    act = policy_that_says(*answer).act(np.zeros(OBSERVATION_SIZE, dtype=np.float32))
    assert act == pytest.approx(expected)


@pytest.mark.parametrize('bad', [np.nan, np.inf])
def test_numbers_that_are_not_finite_are_refused(policy_that_says, bad):
    fine = np.zeros(OBSERVATION_SIZE, dtype=np.float32)
    with pytest.raises(ValueError, match='network'):
        policy_that_says(bad, 0.0).act(fine)
    odd = fine.copy()
    odd[3] = bad
    with pytest.raises(ValueError, match='observation'):
        policy_that_says(0.0, 0.0).act(odd)


@pytest.mark.parametrize('name', ['imitation.onnx', 'reinforcement.onnx'])
def test_installed_models_drive_along_a_clear_straight_path(name):
    clear = np.zeros(OBSERVATION_SIZE, dtype=np.float32)
    clear[:36] = 0.2 / 3.5
    clear[36:54:2] = np.array([0, 1, 2, 3, 4, 6, 8, 10, 15]) / 15
    clear[54] = 1.0
    forward, turning = Policy(MODELS / name).act(clear)
    assert forward > 0.8 * MAX_SPEED[0]
    assert abs(turning) < 0.1 * MAX_SPEED[1]


@pytest.mark.parametrize('elapsed_s, expected', [
    (0.1, (0.25, -0.32)), (1.0, (1.0, -1.0)), (0.0, (0.0, 0.0)), (-1.0, (0.0, 0.0))])
def test_change_is_limited_by_the_time_passed(elapsed_s, expected):
    assert limit_change((1.0, -1.0), (0.0, 0.0), (2.5, 3.2), elapsed_s) == pytest.approx(expected)
