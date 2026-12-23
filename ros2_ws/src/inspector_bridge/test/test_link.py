# Unit tests for link.py against a server that acts as the backend

import asyncio

from fake_backend import FakeBackend, KEY, wait_for
from inspector_bridge import link as link_module
from inspector_bridge.link import Link
from inspector_bridge.outbox import Outbox
import pytest
from websockets.exceptions import InvalidURI


class Log:

    def __init__(self):
        self.lines = []
        self.info = self.warn = self.error = self.lines.append


@pytest.fixture
def backend():
    backend = FakeBackend()
    yield backend
    backend.close()


# Function that starts a link to the backend, with its outbox, log and received messages in it
@pytest.fixture
def connect(backend, monkeypatch):
    monkeypatch.setattr(link_module, 'FIRST_WAIT_S', 0.05)
    links = []

    def connect(key=KEY, size=1000):
        received, outbox, log = [], Outbox(size), Log()
        link = Link(backend.url + '/', key, outbox, log, lambda: None, received.append)
        link.outbox, link.log, link.received = outbox, log, received
        links.append(link)
        link.start()
        return link

    yield connect
    for link in links:
        link.stop()


def test_messages_go_both_ways(backend, connect):
    link = connect()
    for i in range(3):
        link.outbox.add('event', number=i)
    wait_for(lambda: len(link.outbox) == 0, 'the answers')
    assert [message['number'] for message in backend.messages] == [0, 1, 2]
    backend.send('cancel_task', task_id=4)
    wait_for(lambda: link.received, 'the message')
    assert link.received == [{'type': 'cancel_task', 'task_id': 4}]


def test_unanswered_messages_are_sent_again_after_a_lost_connection(backend, connect):
    backend.answers = False
    link = connect()
    wait_for(lambda: link.connected, 'the connection')
    link.outbox.add('event', number=0)
    link.outbox.add('ready', is_brief=True, number=1)
    backend.wait_for('ready')
    backend.stop()
    wait_for(lambda: not link.connected, 'the end of the connection')
    link.outbox.add('event', number=2)
    backend.answers = True
    backend.start()
    wait_for(lambda: len(link.outbox) == 0, 'the answers')
    assert [message['number'] for message in backend.messages] == [0, 1, 2]
    assert sorted(backend.counts.values()) == [1, 1, 2]
    assert backend.connections == 2


def test_refused_message_is_dropped_and_logged(backend, connect):
    backend.refused = 'event'
    link = connect()
    link.outbox.add('event')
    wait_for(lambda: len(link.outbox) == 0, 'the refusal')
    wait_for(lambda: 'The backend refused a event message: No' in link.log.lines, 'the log')


def test_wrong_key_is_explained_once(connect):
    link = connect(key='wrong')
    wait_for(lambda: link.log.lines, 'the log')
    assert link.log.lines[0].endswith('the backend does not know ROBOT_KEY')
    # Later tries fail the same way
    link._thread.join(0.5)
    assert len(link.log.lines) == 1
    assert not link.connected


def test_unknown_text_does_not_end_the_connection(backend, connect):
    link = connect()
    wait_for(lambda: link.connected, 'the connection')
    for text in ('hello', '[]', '{}', '{"type": "ack"}'):
        backend._run(backend._socket.send(text))
    backend.send('cancel_task', task_id=4)
    wait_for(lambda: link.received, 'the message')
    assert backend.connections == 1
    assert len([line for line in link.log.lines if 'something unknown' in line]) == 4


# As when the network is gone and nobody says so
def test_silent_backend_counts_as_lost(backend, connect, monkeypatch):
    monkeypatch.setattr(link_module, 'SILENCE_S', 0.4)
    link = connect()
    wait_for(lambda: link.connected, 'the connection')
    backend._loop.call_soon_threadsafe(link._thread.join, 1.5)
    wait_for(lambda: not link.connected, 'the end of the connection')


def test_each_loss_is_told_and_a_long_connection_counts(backend, connect, monkeypatch):
    monkeypatch.setattr(link_module, 'LONGEST_WAIT_S', 0.1)
    lasted = []
    next_wait = link_module.next_wait
    monkeypatch.setattr(link_module, 'next_wait', lambda wait_s, lasted_s: (
        lasted.append(lasted_s), next_wait(wait_s, lasted_s))[1])
    link = connect()
    for count in (1, 2):
        wait_for(lambda: backend.connections == count and link.connected, 'the connection')
        link._thread.join(0.2)
        backend._run(backend._socket.close())
        wait_for(lambda: len(lasted) == count, 'the end of the connection')
    assert min(lasted) > 0.1
    assert len([line for line in link.log.lines if 'the backend closed it' in line]) == 2


def test_no_answer_is_told():
    assert link_module.describe(asyncio.TimeoutError()) == 'no answer'


def test_waits_get_longer_until_a_connection_lasts():
    waits = [0.0]
    for _ in range(7):
        waits.append(link_module.next_wait(waits[-1], lasted_s=2.0))
    assert waits[1:] == [1.0, 2.0, 4.0, 8.0, 16.0, 30.0, 30.0]
    assert link_module.next_wait(30.0, lasted_s=31.0) == 1.0


def test_unexpected_error_is_kept_for_the_node(backend, connect):
    link = connect()
    wait_for(lambda: link.connected, 'the connection')

    def fail(_):
        raise RuntimeError('broken')

    link._on_message = fail
    backend.send('cancel_task', task_id=4)
    wait_for(lambda: link.error is not None, 'the error')
    link._thread.join(1.0)
    assert not link._thread.is_alive()


@pytest.mark.parametrize('url', [
    'http://localhost:8000', 'localhost', 'ws://.example.com', f'ws://{"a" * 64}.com'])
def test_wrong_address_is_refused(url):
    with pytest.raises(InvalidURI):
        Link(url, KEY, Outbox(1), Log(), print, print)
