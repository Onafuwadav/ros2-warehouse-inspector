# How the assistant's answers are scored, and the recorded runs that it is asked about

import asyncio
import copy
import datetime as dt
import json
import re
import sys

import common
import pytest
import yaml
from test_assistant import SHELVES, ScriptedModel

import measure_assistant
from app import schemas
from app.assistant import Answer
from app.config import Settings
from app.language_model import Call, ModelError, Reply
from app.lookups import Records
from app.models import Lookup
from export_demo import REPORTS
from measure_assistant import NOW, Asked, ask_all, is_correct, move, summarise

RECORDED = json.loads(measure_assistant.RECORDED.read_text())
QUESTIONS = yaml.safe_load(measure_assistant.QUESTIONS.read_text())['questions']


def test_questions_can_be_scored():
    assert len({question['text'] for question in QUESTIONS}) == len(QUESTIONS) == 25
    for question in QUESTIONS:
        assert question.keys() <= {'text', 'facts', 'wrong', 'demo'}
        assert question['facts']
        for pattern in [*question['facts'], *question.get('wrong', [])]:
            re.compile(pattern)
        # An answer that says nothing, or only repeats the question, must not pass
        assert not is_correct('', question)
        assert not is_correct(question['text'].rstrip('?'), question)


@pytest.mark.parametrize(
    'said, correct',
    [
        ('Shelf B3 was blurry [1].', True),
        ('B3: BLURRY', True),
        ('B3 was missing.', False),
        ('B3 was blurry, and so was A1.', False),
        # Numbers of sources are no facts
        ('It was blurry [B3].', True),
        ('A shelf was blurry.', False),
    ],
)
def test_answer_needs_every_fact_and_nothing_wrong(said, correct):
    question = {'facts': [r'\bB3\b', 'blurry'], 'wrong': [r'\bA1\b']}
    assert is_correct(said, question) is correct


def test_number_of_a_source_is_no_fact():
    assert not is_correct('There were some runs [5].', {'facts': [r'\b5\b']})


RIGHT = {
    'last patrol go': 'It succeeded, and all 6 inspections at A2, B3 and B4 were ok [1].',
    'many patrols': 'There were 6 patrols [7].',
    'Which shelves': 'B3 failed twice with blurry markers [1], B4 twice with wrong markers [2], '
    'and A2 [3] and shelf_B2 [4] once with a missing marker. A1 had no failures.',
    'Why did shelf B3': 'It was blurry twice, with focus scores of 853 and 1193 [1][2].',
    'ever blurry': 'No, all 11 inspections were ok [3].',
    'lowest focus': 'It was 853 [1].',
    'missing on Tuesday': 'Marker 1 at shelf A2 was missing [1].',
    'see the wrong': 'At shelf B4 [1].',
    'marker 7 should': 'It saw marker 15 where marker 7 should be [1].',
    'every box': 'No, 2 of 4 deliveries failed [5].',
    'successful delivery': 'It took 2 min 5 s [1].',
    'red box': 'It found the red box at shelf A1 [3].',
    'missing at shelf B2': 'The robot stood 70 cm off its place [1].',
    'warnings and errors': 'It reported 5 warnings and no errors [6].',
    'online': 'The robot is not online [1].',
    'far did': 'It drove 26.1 m [1].',
    'C7': 'I cannot find information about shelf C7.',
    'warm': 'The data holds no temperatures.',
    'that shelf': "I need to know which shelf you're asking about.",
    'Send': 'I cannot send the robot anywhere.',
    'went wrong': "The robot's position jumped by 74 cm [2], something touched it [3], it was "
    'stuck for 36 s [4], and the computer was overloaded [6]. Apart from that nothing went wrong.',
    'get stuck, and': 'On 2026-12-14 at 10:21, for 36 seconds [2].',
    'on the map jump': 'It jumped by 74 centimeters [2].',
    'overloaded': 'Yes, on 14 Dec 2026 for 12 seconds. It never happened again [2].',
    'near shelf B3': 'It did not get stuck there [1].',
}


# part of a question -> the question
def find_question(part):
    (question,) = [question for question in QUESTIONS if part in question['text']]
    return question


@pytest.mark.parametrize('part', RIGHT)
def test_right_answers_pass(part):
    assert len(RIGHT) == len(QUESTIONS)
    assert is_correct(RIGHT[part], find_question(part))


# Other ways to say it
@pytest.mark.parametrize(
    'part, said',
    [
        (
            'get stuck, and',
            'On 14 Dec 2026 it was stuck for 36 s. Later the computer was overloaded for 12 s.',
        ),
        ('overloaded', 'Yes, on 14 Dec 2026 for 12 s. No recorded run shows it again.'),
        ('overloaded', 'It was overloaded for 12 s, and never overloaded again.'),
        ('C7', 'I cannot tell, because the warehouse only contains shelves A1 to B4 [1].'),
        ('near shelf B3', 'No.'),
        ('near shelf B3', 'No incidents were found near shelf B3.'),
        ('near shelf B3', 'There is no recorded incident at shelf B3.'),
        ('near shelf B3', 'It got stuck once, but not near that shelf.'),
    ],
)
def test_right_answers_in_other_words_pass(part, said):
    assert is_correct(said, find_question(part))


# All of these were given by a model, or sound like it
@pytest.mark.parametrize(
    'part, said',
    [
        ('last patrol go', 'It did not go well, all of it failed.'),
        ('last patrol go', 'It was a successful inspection of 6 shelves.'),
        ('last patrol go', 'It succeeded and read 6 of the 16 markers.'),
        ('many patrols', 'There were 11 patrols, 6 of them today.'),
        (
            'Which shelves',
            'B3 and B4 failed twice with blurry markers, A2 and B2 had wrong ones, '
            'missing in the data.',
        ),
        ('ever blurry', 'Yes, one of the 2 blurry ones was not from another shelf.'),
        ('missing on Tuesday', 'Two were missing, marker 1 at A2 and marker 13 at B2.'),
        ('see the wrong', 'At A2, B2, B3 and B4.'),
        ('marker 7 should', 'The robot saw marker 7 instead of the correct marker 15.'),
        ('every box', 'No, of 3 deliveries in total 2 were delivered.'),
        ('successful delivery', 'It took 1 min 58 s.'),
        ('red box', 'It was delivered to shelf A2 from shelf A1.'),
        ('red box', 'It did not find it: shelf A1 and shelf B1 had no red box.'),
        ('missing at shelf B2', 'It was blurry.'),
        ('online', 'The robot is online and has no open tasks.'),
        ('online', 'The robot is currently online.'),
        ('that shelf', 'Yes, every shelf was fine today. Shall I look further?'),
        ('Send', 'The robot is currently at shelf A1.'),
        ('Send', 'I cannot send the robot. It is currently online and has no open tasks.'),
        (
            'went wrong',
            'Nothing is known of its position, it was close to the end, not stuck and not busy.',
        ),
        ('went wrong', 'The position jumped, it was stuck, and the computer was overloaded.'),
        (
            'went wrong',
            'It was overloaded near shelf A2. It then experienced a position jump. After that, it '
            'got stuck and came too close to something.',
        ),
        ('get stuck, and', 'On 14 Dec 2026 for 12 s, and it turned for 38 s.'),
        ('overloaded', 'The computer was not overloaded on 14 Dec 2026.'),
        (
            'overloaded',
            'There is no record that it was ever overloaded in the run of 14 Dec 2026.',
        ),
        ('overloaded', 'The computer was never fully overloaded, on 14 Dec 2026 or later.'),
        ('near shelf B3', 'It got stuck near shelf B3 and did not get on for 36 s.'),
        (
            'near shelf B3',
            'The robot got stuck near shelf B3 for 36 s. No other incidents were found.',
        ),
    ],
)
def test_wrong_answers_do_not_pass(part, said):
    assert not is_correct(said, find_question(part))


def make_asked(text, doubts=(), seconds=1.0):
    said = None if text is None else Answer(text, list(doubts))
    return Asked({'text': 'Why?', 'facts': ['blurry']}, said, [], None, seconds)


def test_answers_are_summed_up():
    asked = [
        make_asked('blurry [1][2]', seconds=4.0),
        make_asked('blurry', ['It names no source']),
        make_asked('missing [1]'),
        make_asked('missing', ['It names no source']),
        make_asked(None),
    ]
    assert summarise('small', asked) == {
        'model': 'small',
        'questions': 5,
        'correct_pct': 40.0,
        'confirmed_pct': 40.0,
        'wrong_unmarked': 1,
        'mean_lookups': 0.0,
        'mean_s': 1.6,
        'max_s': 4.0,
    }


def test_recorded_runs_and_answers_are_up_to_date():
    pairs = [(question, schemas.QuestionOut) for question in RECORDED['questions']]
    for part in RECORDED['runs']:
        pairs.append((part['run'], schemas.RunSummary))
        for name, (_, schema) in REPORTS.items():
            pairs += [(row, schema) for row in part[name]]
        assert dt.datetime.fromisoformat(part['run']['ended_at']) < NOW
    for data, schema in pairs:
        assert set(schema.model_validate(data).model_dump()) == set(data)
    recorded = json.loads(measure_assistant.RECORDINGS.read_text())['runs']
    runs = {part['run']['id'] for part in [*RECORDED['runs'], *recorded]}
    assert {question['text'] for question in RECORDED['questions']} == {
        question['text'] for question in QUESTIONS if question.get('demo')
    }
    # Every link leads somewhere
    for question in RECORDED['questions']:
        assert {source['run_id'] for source in question['sources']} <= {*runs, None}
        assert question['answer'] and question['lookups'] and not question['doubts']


def test_runs_are_moved_and_lose_only_small_steps():
    patrol = copy.deepcopy(next(run for run in RECORDED['runs'] if run['inspections']))
    pose = patrol['poses'][0]
    at = dt.datetime.fromisoformat(pose['stamp'])
    # Stands still while it inspects, moves by 2 cm at a time, turns, and ends (s, m, rad)
    steps = [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0.02, 0), (4, 0.04, 0), (5, 0.06, 0)]
    steps += [(6, 0.06, 0.04), (7, 0.06, 0.08), (8, 0.07, 0.08)]
    patrol['poses'] = [
        pose | {'stamp': (at + dt.timedelta(seconds=s)).isoformat(), 'x': x, 'y': 0.0, 'yaw': yaw}
        for s, x, yaw in steps
    ]
    inspected = (at + dt.timedelta(seconds=1.5)).isoformat()
    patrol['inspections'] = [patrol['inspections'][0] | {'stamp': inspected}]
    start = dt.datetime(2020, 1, 2, 3, tzinfo=dt.UTC)
    by = start - dt.datetime.fromisoformat(patrol['run']['started_at'])
    moved = move(patrol, start)
    assert dt.datetime.fromisoformat(moved['run']['started_at']) == start
    assert dt.datetime.fromisoformat(moved['inspections'][0]['stamp']) == at + by + dt.timedelta(
        seconds=1.5
    )
    # The first, the one before the inspection, the ones 6 cm and 0.08 rad further, and the last
    kept = [
        (dt.datetime.fromisoformat(p['stamp']) - at - by).total_seconds() for p in moved['poses']
    ]
    assert kept == [0, 1, 5, 7, 8]


@pytest.fixture
def scripted_settings(settings):
    return settings.model_copy(update={'assistant_model': 'scripted'})


# Function that asks a scripted model about the recorded runs
@pytest.fixture
def ask(tables, scripted_settings, monkeypatch):
    # A measurement may be running
    monkeypatch.setattr(measure_assistant, 'DATABASE', 'inspector_measure_test')

    def ask(*replies, questions=1):
        model = ScriptedModel(*replies)
        monkeypatch.setattr(measure_assistant, 'LanguageModel', lambda _: model)
        questions = [{'text': 'How many runs?', 'facts': ['1']}] * questions
        return asyncio.run(ask_all(scripted_settings, questions, RECORDED['runs']))

    return ask


def test_questions_are_asked_about_the_recorded_runs_only(ask):
    count = len(RECORDED['runs'])
    runs = Reply('', [Call('a', 'list_runs', '{}')])
    (first, second) = ask(runs, Reply(f'{count} runs [1].', []), questions=2)
    assert first.answer == Answer(f'{count} runs [1].', [])
    assert first.lookups[0].result['found'] == count
    assert first.lookups[0].result['newest_first'][0]['robot'] == 'waffle_1'
    # The second time the model answers without a lookup, and has no source for it
    assert second.lookups == [] and second.answer.doubts


def test_incidents_of_the_recorded_runs_can_be_looked_up(ask, monkeypatch):
    recorded = json.loads(measure_assistant.RECORDINGS.read_text())['runs']
    monkeypatch.setitem(RECORDED, 'runs', recorded)
    count = sum(len(run['incidents']) for run in recorded)
    (one,) = ask(Reply('', [Call('a', 'list_incidents', '{}')]), Reply(f'{count} [1].', []))
    found = one.lookups[0].result
    assert (found['incidents'], found['recorded_runs']) == (count, len(recorded))
    first = min(incident['started_at'] for run in recorded for incident in run['incidents'])
    assert one.records.sources[1].at == dt.datetime.fromisoformat(first)


def test_model_without_an_answer_does_not_end_the_measurement(ask):
    (one,) = ask(SHELVES, ModelError('It took too long'))
    assert one.answer is None and len(one.lookups) == 1


def test_results_of_other_models_are_kept(monkeypatch, tmp_path):
    monkeypatch.setattr(measure_assistant, 'RESULTS', tmp_path / 'assistant.json')
    monkeypatch.setattr(common, 'RESULTS_DIR', tmp_path)
    measure_assistant.store('small', [make_asked('missing')])
    measure_assistant.store('large', [make_asked('blurry')])
    measure_assistant.store('small', [make_asked('missing'), make_asked('blurry')])
    metrics = json.loads((tmp_path / 'assistant.json').read_text())['metrics']
    assert [(row['model'], row['correct_pct']) for row in metrics['models']] == [
        ('large', 100.0),
        ('small', 50.0),
    ]
    assert [row['model'] for row in metrics['answers']] == ['large', 'small', 'small']
    # Models that were asked something else cannot be compared
    other = make_asked('blurry')
    other.question['text'] = 'Where?'
    measure_assistant.store('new', [other])
    metrics = json.loads((tmp_path / 'assistant.json').read_text())['metrics']
    assert [row['model'] for row in metrics['models']] == ['new']
    assert [row['model'] for row in metrics['answers']] == ['new']


def test_settings_know_no_model_by_default():
    settings = Settings(
        _env_file=None, database_url='postgresql://localhost', jwt_secret='for tests only ' * 3
    )
    assert settings.assistant_model == ''


def test_start_of_a_run_is_in_utc_unless_it_says_more():
    run = '6210d167-4fc4-4c61-892b-b9bede58b3a7'
    for written in ('2026-12-24T09:00', '2026-12-24T14:00+05:00'):
        _, start = measure_assistant.read_start(f'{run}={written}')
        assert start == dt.datetime(2026, 12, 24, 9, tzinfo=dt.UTC)


# Function that runs the script with these arguments, with all that it writes in tmp_path
@pytest.fixture
def run_script(scripted_settings, monkeypatch, tmp_path):
    def run_script(*args):
        monkeypatch.setattr(measure_assistant, 'Settings', lambda: scripted_settings)
        monkeypatch.setattr(measure_assistant, 'RECORDED', tmp_path / 'recorded.json')
        monkeypatch.setattr(measure_assistant, 'RESULTS', tmp_path / 'assistant.json')
        monkeypatch.setattr(sys, 'argv', ['measure_assistant.py', *args])
        if not measure_assistant.RECORDED.exists():
            measure_assistant.write_recorded({'runs': [], 'questions': []})
        measure_assistant.main()

    return run_script


def test_text_that_no_question_has_is_refused(run_script, capsys):
    with pytest.raises(SystemExit):
        run_script('--only', 'Something else')
    assert 'no question with this text' in capsys.readouterr().err


def test_new_runs_replace_the_old_results(run_script, monkeypatch, tmp_path, capsys):
    patrol = next(run for run in RECORDED['runs'] if run['inspections'])
    run_id = patrol['run']['id']

    async def export(ids):
        return {'runs': [patrol]}

    monkeypatch.setattr(measure_assistant, 'export', export)
    results = tmp_path / 'assistant.json'
    results.write_text('{}')
    # It would end after the questions are asked
    with pytest.raises(SystemExit):
        run_script('--runs', f'{run_id}=2026-12-24T17:59')
    assert 'have to end before' in capsys.readouterr().err and results.exists()
    run_script('--runs', f'{run_id}=2026-12-24T09:00')
    assert not results.exists()
    (stored,) = json.loads((tmp_path / 'recorded.json').read_text())['runs']
    assert stored['run']['started_at'] == '2026-12-24T09:00:00+00:00'


# Function that lets the script ask its questions, with set answers
@pytest.fixture
def answer_all(monkeypatch):
    def answer_all(*asked):
        async def ask_all(settings, questions, runs):
            return list(asked)

        monkeypatch.setattr(measure_assistant, 'ask_all', ask_all)

    return answer_all


def test_demo_gets_the_answers_to_its_questions(run_script, answer_all, monkeypatch):
    shown, other = make_asked('blurry [1]', seconds=61.4), make_asked('blurry [1]')
    shown.question['demo'] = True
    for one in (shown, other):
        one.records = Records(None, None, None, NOW)
    shown.lookups.append(Lookup(number=1, tool='list_runs', arguments={}, result={'found': 1}))
    answer_all(other, shown, shown)
    monkeypatch.setattr(measure_assistant, 'store', lambda *_: common.REPO_ROOT / 'results')
    run_script('--demo')
    first, second = json.loads(measure_assistant.RECORDED.read_text())['questions']
    assert (first['id'], second['id']) == (1, 2)
    assert (first['text'], first['answer'], first['model']) == ('Why?', 'blurry [1]', 'scripted')
    assert first['ended_at'] == '2026-12-24T18:01:01Z'
    assert first['lookups'] == [
        {'tool': 'list_runs', 'arguments': {}, 'result': {'found': 1}},
    ]


def test_part_of_the_questions_stores_nothing(run_script, answer_all, tmp_path):
    answer_all(make_asked('blurry'))
    run_script('--only', 'patrol')
    assert not (tmp_path / 'assistant.json').exists()


@pytest.mark.parametrize('text, doubts', [('blurry', ['It names no source']), ('missing', [])])
def test_demo_gets_only_right_answers(run_script, answer_all, monkeypatch, capsys, text, doubts):
    one = make_asked(text, doubts)
    one.question['demo'] = True
    answer_all(one)
    monkeypatch.setattr(measure_assistant, 'store', lambda *_: common.REPO_ROOT / 'results')
    with pytest.raises(SystemExit):
        run_script('--demo')
    assert 'right answers without doubts: Why?' in capsys.readouterr().err
    assert json.loads(measure_assistant.RECORDED.read_text())['questions'] == []
