# Data of the demo's simulation in the dashboard: that it is up to date, and what is refused

import json

import export_simulation
from export_simulation import ANSWERS_FILE, SIMULATION_FILE
import numpy as np
import pytest

SPAWN = {'x': -6.0, 'y': 1.0}
MODEL = ('<sdf><model name="shelf"><pose>1 2 0 0 0 {}</pose><link><visual>'
         '<pose>0 0 0.5 0 0 0</pose><geometry>{}</geometry>'
         '<material><diffuse>0.1 0.2 0.3 1</diffuse></material></visual>'
         '</link></model></sdf>')


def test_the_committed_files_are_up_to_date():
    assert json.loads(SIMULATION_FILE.read_text()) == export_simulation.describe_simulation()
    committed = json.loads(ANSWERS_FILE.read_text())
    assert len(committed) == len(export_simulation.SITUATIONS)
    # Two ways can be equally short, so the answers are for the paths that were exported
    answers = export_simulation.answer([np.array(old['path']) for old in committed])
    for old, new in zip(committed, json.loads(json.dumps(answers))):
        assert old.keys() == new.keys()
        for name, numbers in new.items():
            assert np.array(numbers) == pytest.approx(np.array(old[name]), abs=2e-4), name


def test_the_exported_paths_are_as_short_as_new_ones():
    def measure(path):
        return np.hypot(*np.diff(path, axis=0).T).sum()

    committed = json.loads(ANSWERS_FILE.read_text())
    for old, new in zip(committed, export_simulation.answer()):
        assert measure(old['path']) == pytest.approx(measure(new['path']), abs=0.05)


@pytest.mark.parametrize('shape, solid', [
    ('<box><size>1 2 3</size></box>', {'round': False, 'size': [1.0, 2.0, 3.0]}),
    ('<cylinder><radius>0.5</radius><length>2</length></cylinder>',
     {'round': True, 'size': [1.0, 1.0, 2.0]}),
])
def test_boxes_and_cylinders_are_read_with_their_place_in_the_map(tmp_path, shape, solid):
    world = tmp_path / 'world.sdf'
    world.write_text(MODEL.format(0, shape))
    assert export_simulation.read_solids(world, SPAWN) == [
        solid | {'at': [7.0, 1.0, 0.5], 'colour': [0.1, 0.2, 0.3]}]


@pytest.mark.parametrize('turned, shape', [
    (1, '<box><size>1 2 3</size></box>'), (0, '<sphere><radius>1</radius></sphere>')])
def test_what_the_dashboard_cannot_draw_is_refused(tmp_path, turned, shape):
    world = tmp_path / 'world.sdf'
    world.write_text(MODEL.format(turned, shape))
    with pytest.raises(ValueError, match='shelf cannot be drawn'):
        export_simulation.read_solids(world, SPAWN)


def test_a_missing_marker_is_told():
    with pytest.raises(FileNotFoundError, match='marker 99'):
        export_simulation.read_marker(99)
