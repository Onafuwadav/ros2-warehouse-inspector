# How the assistant gets from a question to a checked answer, with replies that are set beforehand

import asyncio
import datetime as dt
import json
import threading
import time
import zoneinfo
from concurrent.futures import ThreadPoolExecutor

import pytest
from conftest import PASSWORD_HASH, run_sql
from records import NOW, add_records
from sqlalchemy import insert, select, update
from sqlalchemy.exc import DBAPIError

from app import assistant
from app.assistant import Assistant, answer, find_doubts, tidy_citations, write_brief
from app.config import BACKEND_DIR
from app.database import make_engine, make_sessions
from app.hub import Hub
from app.language_model import Call, ModelError, Reply
from app.lookups import Records
from app.models import Lookup, Question, User
from app.schemas import QuestionIn
from app.warehouse import load_warehouse

WAREHOUSE = load_warehouse(BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup')
SHELVES = Reply('', [Call('a', 'compare_shelves', '{}')])
GOOD = Reply('B3 failed 3 of 3 inspections [1].', [])


# Gives its replies one after the other, and the last one for ever. An exception is raised instead
class ScriptedModel:
    name = 'scripted'

    def __init__(self, *replies):
        self.replies = list(replies)
        self.seen = []
        self.is_closed = False

    async def chat(self, messages, tools):
        assert tools
        self.seen.append(json.loads(json.dumps(messages)))
        reply = self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]
        if isinstance(reply, Exception):
            raise reply
        return reply

    async def close(self):
        self.is_closed = True


# Never answers
class SlowModel(ScriptedModel):
    async def chat(self, messages, tools):
        await asyncio.Event().wait()


# Function that asks a model a question about the test data -> answer and lookups
@pytest.fixture
def ask(client, settings):
    add_records(settings)

    def ask(model, question='Which shelf fails most?', earlier=()):
        lookups = []

        async def keep(lookup):
            lookups.append(lookup)

        async def run():
            engine = make_engine(settings)
            records = Records(make_sessions(engine), Hub(), WAREHOUSE, NOW)
            try:
                return await answer(question, list(earlier), records, model, keep)
            finally:
                await engine.dispose()

        return asyncio.run(run()), lookups

    return ask


def test_answer_comes_from_what_was_looked_up(ask):
    model = ScriptedModel(SHELVES, GOOD)
    found, (lookup,) = ask(model)
    assert (found.text, found.doubts) == (GOOD.text, [])
    assert (lookup.number, lookup.tool, lookup.arguments) == (1, 'compare_shelves', {})
    assert lookup.result['most_failures_first'][0]['shelf'] == 'shelf_B3'
    first, second = model.seen
    assert [message['role'] for message in first] == ['system', 'user']
    assert first[1]['content'] == 'Which shelf fails most?'
    # The model sees what it asked for, and the result that is stored
    assert second[2] == SHELVES.as_message()
    assert (second[3]['role'], second[3]['tool_call_id']) == ('tool', 'a')
    assert json.loads(second[3]['content']) == lookup.result


def test_brief_has_the_facts_of_this_warehouse():
    brief = write_brief(WAREHOUSE, NOW)
    assert 'Monday 30 March 2026, 10:00' in brief
    assert 'A1, A2, A3, A4, B1, B2, B3, B4' in brief
    assert '16 markers' in brief and 'below 1700' in brief


def test_wrong_answer_gets_one_more_try(ask):
    model = ScriptedModel(SHELVES, Reply('B3 failed 7 times [1].', []), GOOD)
    found, _ = ask(model)
    assert (found.text, found.doubts) == (GOOD.text, [])
    assert '7 is not in what was looked up' in model.seen[-1][-1]['content']


def test_answer_that_stays_wrong_is_marked(ask):
    model = ScriptedModel(SHELVES, Reply('B3 failed 7 times [9].', []))
    found, _ = ask(model)
    assert found.text == 'B3 failed 7 times [9].'
    assert found.doubts == ['There is no source [9]', '7 is not in what was looked up']
    assert len(model.seen) == 3


def test_model_may_look_again_before_it_corrects_itself(ask):
    model = ScriptedModel(Reply('B3 failed 3 times.', []), SHELVES, GOOD)
    found, lookups = ask(model)
    assert (found.doubts, len(lookups)) == ([], 1)


def test_empty_reply_gets_one_more_try(ask):
    # And does not use up the one for a wrong answer
    model = ScriptedModel(SHELVES, Reply('', []), Reply('B3 failed 7 times [1].', []), GOOD)
    found, _ = ask(model)
    assert (found.text, found.doubts) == (GOOD.text, [])


# Numbers that people asked about are known, those of earlier answers have to be looked up again
@pytest.mark.parametrize(
    'number, doubts', [(41, []), (42, ['42 is not in what was looked up']), (43, [])]
)
def test_numbers_of_earlier_questions_are_known(ask, number, doubts):
    model = ScriptedModel(SHELVES, Reply(f'It was {number} [1].', []))
    found, _ = ask(model, 'Really 43?', [('Was it 41?', 'It was 42 [1].')])
    assert found.doubts == doubts


@pytest.mark.parametrize('replies', [[Reply('', [])], [SHELVES]])
def test_model_that_never_answers_is_stopped(ask, replies):
    model = ScriptedModel(*replies)
    with pytest.raises(ModelError, match='no answer'):
        ask(model)
    assert len(model.seen) == assistant.MOST_REPLIES


def test_lookups_are_limited(ask):
    call = SHELVES.calls[0]
    # Two at a time, and one more than allowed
    model = ScriptedModel(*[Reply('', [call, call])] * 3, SHELVES, GOOD)
    _, lookups = ask(model)
    assert [lookup.number for lookup in lookups] == [1, 2, 3, 4, 5, 6]
    assert 'No lookups are left' in model.seen[-1][-1]['content']


@pytest.mark.parametrize(
    'call, tool, kind, problem',
    [
        (Call('a', 'list_inspections', '{"shelf": "C7"}'), 'list_inspections', 'error', "'C7'"),
        (Call('a', 'list_runs', '{"limit": 99}'), 'list_runs', 'refused', 'limit'),
        (Call('a', 'list_runs', '{"a\\u0000b": 1}'), 'list_runs', 'refused', 'ab'),
        (Call('a', 'x' * 100, '{}'), 'unknown', 'refused', 'no lookup'),
    ],
)
def test_wrong_call_is_told_to_the_model(ask, call, tool, kind, problem):
    model = ScriptedModel(Reply('', [call]), Reply('I do not know that shelf.', []))
    found, (lookup,) = ask(model)
    # That there is no such shelf is an answer, but nothing follows from a wrong call
    assert found.doubts == ([] if kind == 'error' else ['Nothing was looked up'])
    assert (lookup.tool, list(lookup.result)) == (tool, [kind])
    assert problem in lookup.result[kind] and '\0' not in lookup.result[kind]


def test_earlier_answers_are_remembered_without_their_sources(ask):
    model = ScriptedModel(SHELVES, GOOD)
    ask(model, 'And why?', [('Which shelf is worst?', 'B3 [4][5].')])
    assert model.seen[0][1:] == [
        {'role': 'user', 'content': 'Which shelf is worst?'},
        {'role': 'assistant', 'content': 'B3 .'},
        {'role': 'user', 'content': 'And why?'},
    ]


@pytest.mark.parametrize(
    'written, tidy',
    [
        ('Yes [1].', 'Yes [1].'),
        ('Yes [1, 2] and [3,4].', 'Yes [1][2] and [3][4].'),
        ('Yes [source 1] [Sources 2 and 13].', 'Yes [1] [2][13].'),
        ('Yes [1][2] [maybe].', 'Yes [1][2] [maybe].'),
        ('Yes [sources 1, 2, and 3] [4; 5].', 'Yes [1][2][3] [4][5].'),
        # No source has such a number, and Python reads none with thousands of digits
        ('Yes [12345].', 'Yes [12345].'),
        ('No [no source available]. Never [list_runs].', 'No. Never.'),
    ],
)
def test_sources_are_named_in_one_way(written, tidy):
    assert tidy_citations(written) == tidy


RESULT = {
    'rows': [{'source': '[88]', 'shelf': 'shelf_B3', 'mean': 6.5}],
    'found': 14,
    'time': 'Mon 30 Mar 2026 09:03',
    'took': '5 min 17 s',
    'marker_error_cm': 3.4,
    'focus_score': 1000,
    'run': '280a4af4',
    'day': 'Thu 24 Dec 2026',
    'message': 'first\n12',
}


@pytest.mark.parametrize(
    'text, doubts',
    [
        ('There were 14 runs [1].', []),
        ('It took 5 min 17 s at 09:03 [1].', []),
        ('Run 280a4af4 had an error of 3.4 cm [1].', []),
        # Rounded, and with other decimals
        ('An error of 3 cm, a score of 1000.0 [2].', []),
        ('A score of 1,000 at 9:03 [1].', []),
        ('A score of 1,001 [1].', ['1001 is not in what was looked up']),
        ('An error of 4 cm [1].', ['4 is not in what was looked up']),
        ('An error of 3.41 cm [1].', ['3.41 is not in what was looked up']),
        ('At 09:04 [1].', ['09:04 is not in what was looked up']),
        ('It took 5 min 18 s, really 18 s [1].', ['18 is not in what was looked up']),
        ('14 runs [3].', ['There is no source [3]']),
        ('14 runs [0].', ['There is no source [0]']),
        ('14 runs.', ['It names no source']),
        ('Which of the runs do you mean?', []),
        # Part of the question, and not a number
        ('Of the last 25 runs, B3 failed [1].', []),
        ('Shelf B3 failed [1].', []),
        ('Shelf B4 failed [1].', ['B4 is not in what was looked up']),
        ('Shelf C7 does not exist [1].', []),
        # Not only the last word is a question
        ('Was it 14 runs? No, it was 14 runs.', ['It names no source']),
        # The number of a source says nothing about the robot
        ('It failed 88 times [1].', ['88 is not in what was looked up']),
        (
            'It was off by -9 cm, or 3-8 cm [1].',
            [f'{n} is not in what was looked up' for n in (9, 8)],
        ),
        ('On 2026-12-24 it was fine [1].', []),
        ('On the 24th of December, or December 24, it was fine [1].', []),
        ('On 2026-11-24 it was fine [1].', ['24 Nov is not in what was looked up']),
        ('On 30 January it was fine [1].', ['30 Jan is not in what was looked up']),
        ('It may 14 times be [1].', ['14 May is not in what was looked up']),
        # After a line break
        ('It said 12 [1].', []),
        ('Score:77 [1].', ['77 is not in what was looked up']),
        ('Everything went well at B3. Anything else?', ['It names no source']),
        # Halves can be rounded up
        ('A mean of 7 [1].', []),
        ('A mean of 8 [1].', ['8 is not in what was looked up']),
        ('There were [12345] runs [1].', ['12345 is not in what was looked up']),
    ],
)
def test_what_the_lookups_do_not_show_is_doubted(text, doubts):
    lookups = [Lookup(number=1, tool='list_runs', arguments={}, result=RESULT)]
    assert find_doubts(text, 'How were the last 25 runs at c7?', lookups, 2) == doubts


def test_answer_without_lookups_is_doubted():
    # One doubt is enough, whatever it says
    assert find_doubts('All 5 at B3 are fine.', 'How is it?', [], 0) == ['Nothing was looked up']
    said = 'Everything went well, B3 failed 7 times. Anything else?'
    assert find_doubts(said, 'How is it?', [], 0) == ['Nothing was looked up']
    assert find_doubts('Which shelf do you mean?', 'How is it?', [], 0) == []
    refused = Lookup(number=1, tool='list_runs', arguments={}, result={'refused': 'limit: 21'})
    assert find_doubts('All runs went well.', 'How is it?', [refused], 0) == [
        'Nothing was looked up'
    ]


def test_answer_needs_no_source_if_nothing_was_found():
    lookups = [Lookup(number=1, tool='list_runs', arguments={}, result={'found': 0})]
    assert find_doubts('There were no runs.', 'How many?', lookups, 0) == []


# App whose assistant has a scripted model
@pytest.fixture
def use(client):
    def use(model):
        state = client.app.state
        state.assistant = Assistant(state.sessions, state.hub, state.warehouse, model)
        return model

    return use


def wait_for_end(client, number=1):
    for _ in range(200):
        questions = client.get('/questions').json()
        if [q['status'] for q in questions].count('waiting') == 0 and len(questions) == number:
            if all(q['ended_at'] for q in questions):
                return questions
        time.sleep(0.02)
    raise AssertionError(questions)


def test_question_is_answered_and_stored(client, settings, use, connect_dashboard):
    add_records(settings)
    use(ScriptedModel(SHELVES, GOOD))
    with connect_dashboard() as socket:
        asked = client.post('/questions', json={'text': '  Which shelf fails most? '})
        assert asked.status_code == 201
        assert asked.json() | {'asked_at': ''} == {
            'id': 1,
            'follows': None,
            'text': 'Which shelf fails most?',
            'status': 'waiting',
            'answer': '',
            'doubts': [],
            'sources': [],
            'lookups': [],
            'detail': '',
            'model': 'scripted',
            'asked_at': '',
            'ended_at': None,
        }
        told = [socket.receive_json() for _ in range(4)]
    assert {message['type'] for message in told} == {'question'}
    steps = [message['question'] for message in told]
    assert [step['status'] for step in steps] == ['waiting', 'running', 'running', 'answered']
    assert [len(step['lookups']) for step in steps] == [0, 0, 1, 1]
    # A lookup is shown together with its sources
    assert [len(step['sources']) for step in steps] == [0, 0, 4, 4]
    (stored,) = wait_for_end(client)
    assert stored == steps[-1]
    assert (stored['answer'], stored['doubts']) == (GOOD.text, [])
    assert stored['sources'][0]['shelf'] == 'shelf_B3'
    assert stored['lookups'][0]['tool'] == 'compare_shelves'


def test_today_begins_in_the_time_zone_of_the_question(client, use):
    model = use(ScriptedModel(Reply('Hello?', [])))
    for zone in ('Pacific/Kiritimati', 'Pacific/Niue'):
        client.post('/questions', json={'text': 'Hi', 'time_zone': zone})
    wait_for_end(client, 2)
    days = [messages[0]['content'].partition(' It is ')[2][:30] for messages in model.seen]
    # 25 hours apart
    assert days[0] != days[1]


@pytest.mark.parametrize(
    'question',
    [
        {},
        {'text': ''},
        {'text': '  '},
        {'text': 'a' * 501},
        {'text': 'a\0'},
        {'text': 'Why?', 'time_zone': 'Mars/Base'},
        {'text': 'Why?', 'time_zone': '../../etc/passwd'},
        {'text': 'Why?', 'time_zone': 'Europe'},
        {'text': 'Why?', 'follows': 0},
        {'text': 'Why?', 'model': 'other'},
    ],
)
def test_wrong_questions_are_refused(client, use, question):
    use(ScriptedModel(GOOD))
    assert client.post('/questions', json=question).status_code == 422


def test_question_goes_on_from_the_ones_before(client, settings, use):
    model = use(ScriptedModel(Reply('Fine?', [])))
    asked = {'text': 'Question 1'}
    for number in range(1, 6):
        client.post('/questions', json=asked)
        wait_for_end(client, number)
        asked = {'text': f'Question {number + 1}', 'follows': number}
    # Questions without an answer are left out
    run_sql(settings, update(Question).where(Question.id == 4).values(status='failed'))
    client.post('/questions', json={'text': 'Question 6', 'follows': 5})
    wait_for_end(client, 6)
    texts = [message['content'] for message in model.seen[-1][1:]]
    # The first is too long ago
    assert texts == [
        'Question 2',
        'Fine?',
        'Question 3',
        'Fine?',
        'Question 5',
        'Fine?',
        'Question 6',
    ]


def test_question_cannot_go_on_from_nothing(client, use):
    use(ScriptedModel(GOOD))
    assert client.post('/questions', json={'text': 'Why?', 'follows': 7}).status_code == 404


@pytest.mark.parametrize(
    'error, detail',
    [
        (
            ModelError('The language model cannot be reached'),
            'The language model cannot be reached',
        ),
        (RuntimeError('secret detail'), 'Something went wrong in the backend'),
    ],
)
def test_problem_ends_the_question(client, use, error, detail):
    use(ScriptedModel(error))
    client.post('/questions', json={'text': 'Why?'})
    (question,) = wait_for_end(client)
    assert (question['status'], question['detail'], question['answer']) == ('failed', detail, '')


def test_questions_wait_for_their_turn_and_can_be_cancelled(client, use):
    use(SlowModel(GOOD))
    for _ in range(2):
        client.post('/questions', json={'text': 'Why?'})
    for _ in range(100):
        statuses = [question['status'] for question in client.get('/questions').json()]
        if statuses == ['waiting', 'running']:
            break
        time.sleep(0.02)
    assert statuses == ['waiting', 'running']
    for question_id in (2, 1):
        cancelled = client.post(f'/questions/{question_id}/cancel')
        assert (cancelled.status_code, cancelled.json()['status']) == (200, 'cancelled')
        assert cancelled.json()['ended_at'] is not None
        assert client.post(f'/questions/{question_id}/cancel').status_code == 409


# The second one must not stop the first one from being stored
def test_question_can_be_cancelled_twice_at_once(client, use):
    use(SlowModel(GOOD))
    client.post('/questions', json={'text': 'Why?'})
    with ThreadPoolExecutor(8) as pool:
        codes = {
            answered.status_code
            for answered in pool.map(lambda _: client.post('/questions/1/cancel'), range(8))
        }
    assert codes <= {200, 409} and 200 in codes
    (question,) = client.get('/questions').json()
    assert (question['status'], question['detail']) == ('cancelled', '')


def test_cancel_does_not_lose_an_answer_that_is_there(client, use, monkeypatch):
    end, interrupt = Assistant._end, Assistant._interrupt
    is_ending, is_cancelled = threading.Event(), threading.Event()

    async def wait_and_end(*args):
        is_ending.set()
        await asyncio.to_thread(is_cancelled.wait, 10)
        await end(*args)

    def interrupt_and_tell(*args):
        interrupt(*args)
        is_cancelled.set()

    monkeypatch.setattr(Assistant, '_end', wait_and_end)
    monkeypatch.setattr(Assistant, '_interrupt', interrupt_and_tell)
    use(ScriptedModel(Reply('Fine?', [])))
    client.post('/questions', json={'text': 'Why?'})
    assert is_ending.wait(10)
    cancelled = client.post('/questions/1/cancel').json()
    assert (cancelled['status'], cancelled['answer']) == ('answered', 'Fine?')


# Without a connection, or with a text that Postgres refuses
@pytest.mark.parametrize('error', [OSError('lost'), DBAPIError('UPDATE', {}, ValueError('NUL'))])
@pytest.mark.parametrize('failures, detail', [(1, 'could not be stored'), (2, 'backend stopped')])
def test_answer_that_cannot_be_stored_ends_the_question(
    client, use, monkeypatch, failures, detail, error
):
    change = Assistant._change
    failed = []

    async def refuse(self, question_id, lookup=None, **values):
        if 'ended_at' in values and len(failed) < failures:
            failed.append(values)
            raise error
        return await change(self, question_id, lookup, **values)

    monkeypatch.setattr(Assistant, '_change', refuse)
    use(ScriptedModel(Reply('Fine?', [])))
    client.post('/questions', json={'text': 'Why?'})
    (question,) = wait_for_end(client)
    assert question['status'] == 'failed' and detail in question['detail']


# The list closes questions that nobody answers, and a new one is stored a moment before it starts
def test_new_question_is_not_taken_for_a_lost_one(client, settings):
    async def run():
        engine = make_engine(settings)
        sessions = make_sessions(engine)
        asked = Assistant(sessions, Hub(), WAREHOUSE, SlowModel(GOOD))
        async with sessions() as session, sessions() as other:
            commit = session.commit
            is_stored, may_go_on = asyncio.Event(), asyncio.Event()

            async def commit_slowly():
                await commit()
                is_stored.set()
                await may_go_on.wait()

            session.commit = commit_slowly
            asking = asyncio.create_task(asked.ask(session, 1, QuestionIn(text='Why?')))
            await is_stored.wait()
            listing = asyncio.create_task(asked.list_newest(other, 1, 0))
            # Long enough for the list, which has to wait for the question
            await asyncio.wait([listing], timeout=0.3)
            may_go_on.set()
            await asking
            (listed,) = await listing
        await asked.stop()
        await engine.dispose()
        return listed.status

    assert asyncio.run(run()) in ('waiting', 'running')


def test_too_many_questions_are_refused(client, use, monkeypatch):
    monkeypatch.setattr(assistant, 'MOST_WAITING', 1)
    use(SlowModel(GOOD))
    asked = [client.post('/questions', json={'text': 'Why?'}) for _ in range(3)]
    assert [answer.status_code for answer in asked] == [201, 201, 429]
    assert 'waiting' in asked[-1].json()['detail']


def test_question_that_a_stopped_backend_left_is_closed(client, settings, use):
    use(ScriptedModel(GOOD))
    left = [
        {'text': 'Why?', 'model': 'old', 'status': status, 'answer': '', 'detail': ''}
        | {'doubts': [], 'sources': []}
        for status in ('running', 'waiting', 'answered')
    ]
    run_sql(settings, insert(Question).values(left))
    questions = client.get('/questions').json()
    assert [question['status'] for question in questions] == ['answered', 'failed', 'failed']
    assert 'stopped' in questions[1]['detail']
    assert questions[1]['ended_at'] is not None and questions[0]['ended_at'] is None


def test_questions_end_when_the_backend_stops(client, settings, use):
    model = use(SlowModel(GOOD))
    with client:
        client.post('/questions', json={'text': 'Why?'})
    assert model.is_closed
    assert run_sql(settings, select(Question.status)) == [('cancelled',)]


def test_newest_questions_come_first_and_in_parts(client, use):
    use(ScriptedModel(Reply('Fine?', [])))
    for number in range(1, 4):
        client.post('/questions', json={'text': f'Question {number}'})
        wait_for_end(client, number)
    texts = [q['text'] for q in client.get('/questions?limit=2').json()]
    assert texts == ['Question 3', 'Question 2']
    assert [q['id'] for q in client.get('/questions?limit=2&offset=2').json()] == [1]


def test_questions_of_a_deleted_user_stay(client, settings, use):
    run_sql(settings, insert(User).values(email='you@example.com', password_hash=PASSWORD_HASH))
    use(ScriptedModel(Reply('Fine?', [])))
    client.post('/questions', json={'text': 'Why?'})
    wait_for_end(client)
    assert run_sql(settings, select(Question.asked_by)) == [(1,)]
    run_sql(settings, User.__table__.delete().where(User.id == 1))
    assert run_sql(settings, select(Question.asked_by, Question.text)) == [(None, 'Why?')]


def test_backend_without_a_model_takes_no_questions(client):
    assert client.get('/assistant').json() == {'model': None}
    for answer_ in (client.post('/questions', json={'text': 'Why?'}), client.get('/questions')):
        assert answer_.status_code == 503


def test_backend_names_its_model(client, use):
    use(ScriptedModel(GOOD))
    assert client.get('/assistant').json() == {'model': 'scripted'}


# Without the files of the system, since an image has fewer names than a desktop
def test_old_names_of_time_zones_are_known():
    zoneinfo.reset_tzpath(to=[])
    try:
        zoneinfo.ZoneInfo.clear_cache()
        asked = QuestionIn(text='Why?', time_zone='Asia/Calcutta')
    finally:
        zoneinfo.reset_tzpath()
    assert asked.time_zone == 'Asia/Calcutta'


def test_browser_without_a_time_zone_gets_utc():
    assert QuestionIn(text='Why?', time_zone='Etc/Unknown').time_zone == 'UTC'


def test_utc_is_the_default_time_zone(client, use):
    model = use(ScriptedModel(Reply('Fine?', [])))
    before = dt.datetime.now(dt.UTC)
    client.post('/questions', json={'text': 'What time is it?'})
    wait_for_end(client)
    brief = model.seen[0][0]['content']
    times = {f'{time:%H:%M}' for time in (before, dt.datetime.now(dt.UTC))}
    assert any(time in brief for time in times)
