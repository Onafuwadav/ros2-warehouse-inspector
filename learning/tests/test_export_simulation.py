# Data of the demo's simulation in the dashboard: that it is up to date, and what is refused

import json

import export_simulation
from export_simulation import ANSWERS_FILE, SIMULATION_FILE
import pytest

SPAWN = {'x': -6.0, 'y': 1.0}
MODEL = ('<sdf><model name="shelf"><pose>1 2 0 0 0 {}</pose><link><visual>'
         '<pose>0 0 0.5 0 0 0</pose><geometry>{}</geometry><material><diffuse>0.1 0.2 0.3 1</diffuse></material></visual>'
         '</link></model></sdf>')


def test_the_committed_files_are_up_to_date():
    assert json.loads(SIMULATION_FILE.read_text()) == export_simulation.describe_simulation()
    committed = json.loads(ANSWERS_FILE.read_text())
    answers = json.loads(json.dumps(export_simulation.answer()))
    assert len(committed) == len(answers)
    for old, new in zip(committed, answers):
        # Two ways can be equally short, so the path itself may be another one
        assert old.keys() == new.keys()
        for name in ('pose', 'goal', 'last', 'moved', 'ranges', 'to_go', 'slowed'):
            assert new[name] == pytest.approx(old[name], abs=2e-4)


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
