# Unit tests for outbox.py

import json
import math

from inspector_bridge.outbox import Outbox
import pytest


def kinds(outbox, after=0):
    return [json.loads(text)['type'] for _, text in outbox.after(after)]


def test_messages_wait_in_order_until_they_are_answered():
    outbox = Outbox(10)
    for name in ('run_start', 'pose', 'event'):
        last = outbox.add(name, run_id='a')
    (first, text), (second, _), (third, _) = outbox.after(0)
    assert first < second < third == last
    assert json.loads(text) == {'type': 'run_start', 'seq': first, 'run_id': 'a'}
    assert kinds(outbox, after=first) == ['pose', 'event']
    assert outbox.after(third) == []
    assert outbox.has(second)
    assert outbox.remove(second) == 'pose'
    assert not outbox.has(second)
    assert outbox.remove(second) is None
    assert kinds(outbox) == ['run_start', 'event']


def test_numbers_go_on_after_a_restart():
    first, second = Outbox(10), Outbox(10)
    first.add('pose')
    first.add('pose')
    second.add('pose')
    assert second.after(0)[0][0] > first.after(0)[0][0]


def test_pictures_and_positions_go_first_when_there_is_no_room():
    outbox = Outbox(4)
    for name in ('run_start', 'pose', 'picture', 'inspection'):
        outbox.add(name)
    outbox.add('event')
    assert kinds(outbox) == ['run_start', 'pose', 'inspection', 'event']
    outbox.add('run_end')
    assert kinds(outbox) == ['run_start', 'inspection', 'event', 'run_end']
    outbox.add('delivery')
    assert kinds(outbox) == ['run_start', 'inspection', 'run_end', 'delivery']
    outbox.add('run_start')
    outbox.add('task_status')
    # The picture does not count, since it is no report
    assert outbox.dropped == 4
    # Without these the backend could not make sense of the rest
    outbox.add('run_end')
    assert kinds(outbox) == ['run_start', 'run_end', 'run_start', 'task_status', 'run_end']
    assert len(outbox) == 5


def test_brief_messages_are_forgotten_with_their_connection():
    outbox = Outbox(10)
    outbox.add('ready', is_brief=True)
    outbox.add('event')
    outbox.forget_brief()
    assert kinds(outbox) == ['event']


def test_not_a_number_is_refused():
    outbox = Outbox(10)
    with pytest.raises(ValueError, match='JSON'):
        outbox.add('pose', data={'x': math.nan})
    assert len(outbox) == 0
