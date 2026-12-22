# Tests how the network gets to the file that the robot runs, and back

import argparse

from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import Policy
import network as net
import numpy as np
import onnx
import pytest
import torch


# Network that has learned nothing, but sees its numbers shifted and scaled
@pytest.fixture
def network():
    torch.manual_seed(1)
    rng = np.random.default_rng(1)
    return net.Network(rng.normal(size=OBSERVATION_SIZE), rng.uniform(0.5, 2, OBSERVATION_SIZE))


def test_answer_is_the_average_of_all_members(network):
    observations = torch.ones(3, OBSERVATION_SIZE)
    answers = network.answers(observations)
    assert len(answers) == net.MEMBERS
    assert not torch.allclose(answers[0], answers[1])
    assert torch.allclose(network(observations), torch.stack(answers).mean(dim=0), atol=1e-6)


def test_robot_and_a_loaded_copy_answer_the_same(network, tmp_path):
    path = tmp_path / 'models' / 'model.onnx'
    net.export(network, path)
    observations = np.random.default_rng(2).normal(size=(20, OBSERVATION_SIZE)).astype(np.float32)
    with torch.no_grad():
        expected = network(torch.from_numpy(observations)).numpy()
        copied = net.load(path)(torch.from_numpy(observations)).numpy()
    assert copied == pytest.approx(expected, abs=1e-6)
    policy = Policy(path)
    assert np.array([policy.act(o) for o in observations]) == pytest.approx(
        np.clip(expected, -1, 1) * MAX_SPEED, abs=1e-4)


def test_only_a_network_of_this_kind_is_loaded(network, tmp_path):
    path = tmp_path / 'model.onnx'
    reason = 'cannot read a network from model.onnx'
    with pytest.raises(ValueError, match=reason):
        net.load(path)
    path.write_text('no model')
    with pytest.raises(ValueError, match=reason):
        net.load(path)
    net.export(network, path)
    model = onnx.load(str(path))
    del model.graph.initializer[0]
    onnx.save(model, str(path))
    with pytest.raises(ValueError, match=reason):
        net.load(path)


def test_failed_export_keeps_the_old_model(network, tmp_path, monkeypatch):
    path = tmp_path / 'model.onnx'
    path.write_text('the old one')

    def refuse(file):
        raise RuntimeError('cannot be read')
    monkeypatch.setattr(net, 'Policy', refuse)
    with pytest.raises(RuntimeError, match='OpenCV cannot read it'):
        net.export(network, path)
    assert path.read_text() == 'the old one'
    assert list(tmp_path.iterdir()) == [path]


def test_output_that_cannot_be_written_is_refused(tmp_path, monkeypatch, capsys):
    (tmp_path / 'file').touch()
    # A test cannot take away its own rights when it runs as root, so the last folder only says so
    monkeypatch.setattr(net.os, 'access', lambda path, mode: path != tmp_path / 'locked')
    net.check_output(argparse.ArgumentParser(), tmp_path / 'new' / 'model.onnx')
    for output, reason in ((tmp_path, 'must be a file'),
                           (tmp_path / 'file' / 'model.onnx', 'cannot save to --output'),
                           (tmp_path / ('n' * 300), 'cannot save to --output'),
                           (tmp_path / 'locked' / 'model.onnx', 'that can be written to')):
        with pytest.raises(SystemExit):
            net.check_output(argparse.ArgumentParser(), output)
        printed = capsys.readouterr().err
        assert reason in printed
        assert str(tmp_path) not in printed


@pytest.mark.parametrize('error, reason', [
    (RuntimeError('OpenCV cannot read it'), 'OpenCV cannot read it'),
    (OSError(28, 'No space left', '/some/folder'), 'No space left'),
    (OSError('no reason known'), 'no reason known')])
def test_network_that_cannot_be_saved_ends_the_script(
        network, tmp_path, monkeypatch, error, reason):
    def refuse(network, path):
        raise error
    monkeypatch.setattr(net, 'export', refuse)
    with pytest.raises(SystemExit) as ended:
        net.save(network, tmp_path / 'model.onnx')
    assert str(ended.value) == f'the network was not saved: {reason}'
