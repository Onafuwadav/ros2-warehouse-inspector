# Asks the assistant the questions in assistant_questions.yaml -> results/assistant.json

# Usage from backend/, with the model running. It makes a database of its own, and removes it:
#   ASSISTANT_MODEL=qwen3.5:4b python measure_assistant.py [--demo]

# --demo also puts the answers that the demo of the dashboard plays back in assistant.json there

# To measure with runs from your database instead, moved to other times:
#   python measure_assistant.py --runs RUN_ID=2026-12-24T09:00 [RUN_ID=START ...]

import argparse
import asyncio
import datetime as dt
import json
import math
import pathlib
import re
import sys
import time
import uuid
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import dataclass
from typing import Any

import yaml
from sqlalchemy import insert, text
from sqlalchemy.ext.asyncio import AsyncEngine

from app.assistant import Answer, answer
from app.config import BACKEND_DIR, Settings
from app.database import Base, make_engine, make_sessions
from app.hub import Hub
from app.language_model import LanguageModel, ModelError
from app.lookups import Records
from app.models import Incident, Lookup, QuestionStatus, Recording, Robot, Run
from app.schemas import IncidentOut, QuestionOut, RecordingOut, RunOut
from app.warehouse import load_warehouse
from export_demo import PUBLIC_DIR, REPORTS, export

sys.path.insert(0, str(BACKEND_DIR.parent / 'eval'))
from common import REPO_ROOT, RESULTS_DIR, metadata, write_result  # noqa: E402

QUESTIONS = BACKEND_DIR / 'assistant_questions.yaml'
# Recorded runs, and the answers for the demo
RECORDED = PUBLIC_DIR / 'assistant.json'
# More recorded runs of the demo, with what went wrong in them
RECORDINGS = PUBLIC_DIR / 'recordings.json'
RESULTS = RESULTS_DIR / 'assistant.json'
DATABASE = 'inspector_measure'
# The recorded patrols and deliveries are all before this moment, at which every question is asked
NOW = dt.datetime(2026, 12, 24, 18, 0, tzinfo=dt.UTC)
# A position is left out if the robot moved less than this since the last one (m, rad)
STEP_M = 0.05
STEP_RAD = 0.05


@dataclass
class Asked:
    question: dict[str, Any]
    # None if the model came to no answer
    answer: Answer | None
    lookups: list[Lookup]
    records: Records
    seconds: float


# answer in plain text and a question from the file -> whether it says what it has to say
# Each fact is a regular expression, and so is what must not be in the answer
def is_correct(said: str, question: dict[str, Any]) -> bool:
    # Some models write shelf_B3 as the data has it
    plain = re.sub(r'\[\d+\]', '', said).replace('_', ' ')
    has_facts = all(re.search(fact, plain, re.I) for fact in question.get('facts', []))
    return has_facts and not any(re.search(w, plain, re.I) for w in question.get('wrong', []))


# all answers of a model, at least one -> its row in the results
def summarise(model: str, asked: list[Asked]) -> dict[str, Any]:
    count = len(asked)
    answered = [one for one in asked if one.answer is not None]
    correct = [one for one in answered if is_correct(one.answer.text, one.question)]

    def share(part: int) -> float:
        return round(100 * part / count, 1)

    return {
        'model': model,
        'questions': count,
        'correct_pct': share(len(correct)),
        'confirmed_pct': share(sum(not one.answer.doubts for one in answered)),
        # The worst kind, which nobody is warned about
        'wrong_unmarked': sum(not one.answer.doubts for one in answered if one not in correct),
        'mean_lookups': round(sum(len(one.lookups) for one in asked) / count, 1),
        'mean_s': round(sum(one.seconds for one in asked) / count, 1),
        'max_s': round(max(one.seconds for one in asked), 1),
    }


def describe(model: str, one: Asked) -> dict[str, Any]:
    said = one.answer.text if one.answer else ''
    return {
        'model': model,
        'question': one.question['text'],
        'correct': bool(said) and is_correct(said, one.question),
        'doubts': '; '.join(one.answer.doubts) if one.answer else 'no answer',
        'lookups': ' '.join(lookup.tool for lookup in one.lookups),
        'seconds': round(one.seconds, 1),
        'answer': said,
    }


# answered question and its number -> what the demo plays back
def record(number: int, model: str, one: Asked) -> dict[str, Any]:
    return QuestionOut(
        id=number,
        follows=None,
        text=one.question['text'],
        status=QuestionStatus.ANSWERED,
        answer=one.answer.text,
        doubts=one.answer.doubts,
        sources=one.records.sources,
        lookups=one.lookups,
        detail='',
        model=model,
        asked_at=NOW,
        ended_at=NOW + dt.timedelta(seconds=round(one.seconds)),
    ).model_dump(mode='json')


# recorded runs -> their rows in the database
async def fill(engine: AsyncEngine, runs: list[dict[str, Any]]) -> None:
    async with engine.begin() as connection:
        await connection.run_sync(Base.metadata.create_all)
        await connection.execute(insert(Robot).values(id=1, name='waffle_1', key_hash='none'))
        for recorded in runs:
            run = RunOut.model_validate(recorded['run'])
            # The tasks were not recorded
            await connection.execute(
                insert(Run).values(run.model_dump() | {'robot_id': 1, 'task_id': None})
            )
            for name, (table, schema) in REPORTS.items():
                rows = [
                    {'run_id': run.id, 'seq': seq, **schema.model_validate(row).model_dump()}
                    for seq, row in enumerate(recorded[name])
                ]
                if rows:
                    await connection.execute(insert(table), rows)
            if 'recording' in recorded:
                recording = RecordingOut.model_validate(recorded['recording'])
                columns = recording.model_dump(exclude={'signals', 'pictures'})
                await connection.execute(insert(Recording).values(run_id=run.id, **columns))
                incidents = [IncidentOut.model_validate(row) for row in recorded['incidents']]
                if incidents:
                    rows = [incident.model_dump() for incident in incidents]
                    await connection.execute(insert(Incident), rows)


# Database with only these runs, which is gone afterwards
@asynccontextmanager
async def make_database(settings: Settings, runs: list) -> AsyncIterator[AsyncEngine]:
    server = make_engine(settings).execution_options(isolation_level='AUTOCOMMIT')
    engine = make_engine(settings, database=DATABASE)
    remove = text(f'DROP DATABASE IF EXISTS {DATABASE} WITH (FORCE)')
    try:
        async with server.connect() as connection:
            await connection.execute(remove)
            await connection.execute(text(f'CREATE DATABASE {DATABASE}'))
        await fill(engine, runs)
        yield engine
    finally:
        await engine.dispose()
        async with server.connect() as connection:
            await connection.execute(remove)
        await server.dispose()


async def ask_all(settings: Settings, questions: list, runs: list) -> list[Asked]:
    warehouse = load_warehouse(settings.bringup_dir)
    model = LanguageModel(settings)
    asked = []
    try:
        async with make_database(settings, runs) as engine:
            for question in questions:
                records = Records(make_sessions(engine), Hub(), warehouse, NOW)
                lookups: list[Lookup] = []

                # Bound now, since each question has a list of its own
                async def keep(lookup: Lookup, lookups: list[Lookup] = lookups) -> None:
                    lookups.append(lookup)

                start = time.monotonic()
                try:
                    said = await answer(question['text'], [], records, model, keep)
                except ModelError as e:
                    print(f'{question["text"]}: {e}')
                    said = None
                one = Asked(question, said, lookups, records, time.monotonic() - start)
                asked.append(one)
                row = describe(model.name, one)
                print(f'{"ok   " if row["correct"] else "WRONG"} {row["seconds"]:5} s', end=' ')
                print(f'{row["question"]}\n      {row["lookups"]}\n      {row["answer"]}')
                if row['doubts']:
                    print(f'      ({row["doubts"]})')
    finally:
        await model.close()
    return asked


# Replaces the rows of this model, those of others stay if they were asked the same questions
def store(model: str, asked: list[Asked]) -> pathlib.Path:
    old = {'models': [], 'answers': []}
    if RESULTS.exists():
        old = json.loads(RESULTS.read_text())['metrics']

    questions: dict[str, set[str]] = {}
    for row in old['answers']:
        questions.setdefault(row['model'], set()).add(row['question'])
    same = {one.question['text'] for one in asked}

    def others(rows: list) -> list:
        return [
            row for row in rows if row['model'] != model and questions.get(row['model']) == same
        ]

    rows = [*others(old['models']), summarise(model, asked)]
    answers = [*others(old['answers']), *(describe(model, one) for one in asked)]
    metrics = {'models': sorted(rows, key=lambda row: -row['correct_pct']), 'answers': answers}
    return write_result('assistant', metadata(__file__, [RECORDED, RECORDINGS]), metrics)


# exported run and when it should have started -> the same run at that time, with fewer positions
def move(recorded: dict[str, Any], start: dt.datetime) -> dict[str, Any]:
    by = start - dt.datetime.fromisoformat(recorded['run']['started_at'])

    def later(row: dict[str, Any], *names: str) -> dict[str, Any]:
        moved = {name: dt.datetime.fromisoformat(row[name]) + by for name in names if row[name]}
        return row | {name: time.isoformat() for name, time in moved.items()}

    moved = {
        'run': later(recorded['run'], 'started_at', 'ended_at') | {'task_id': None},
        'poses': [later(pose, 'stamp') for pose in thin(recorded)],
        **{
            name: [later(row, 'stamp') for row in recorded[name]]
            for name in ('inspections', 'deliveries', 'events')
        },
    }
    if 'recording' in recorded:
        moved['recording'] = later(recorded['recording'], 'started_at')
        moved['incidents'] = [
            later(row, 'started_at', 'ended_at') for row in recorded['incidents']
        ]
    return moved


# exported run -> its positions without small steps, but with each from which a shelf was inspected
def thin(recorded: dict[str, Any]) -> list[dict[str, Any]]:
    poses = recorded['poses']
    stamps = [dt.datetime.fromisoformat(pose['stamp']) for pose in poses]
    needed = {0, len(poses) - 1}
    for row in recorded['inspections']:
        at = dt.datetime.fromisoformat(row['stamp'])
        needed.add(sum(stamp <= at for stamp in stamps) - 1)
    kept: list[dict[str, Any]] = []
    for i, pose in enumerate(poses):
        if i not in needed:
            last = kept[-1]
            moved = math.hypot(pose['x'] - last['x'], pose['y'] - last['y'])
            turned = abs(math.remainder(pose['yaw'] - last['yaw'], math.tau))
            if moved < STEP_M and turned < STEP_RAD:
                continue
        kept.append(pose)
    return kept


def read_start(value: str) -> tuple[uuid.UUID, dt.datetime]:
    run_id, _, written = value.partition('=')
    start = dt.datetime.fromisoformat(written)
    # UTC, unless it says something else
    return uuid.UUID(run_id), start if start.tzinfo else start.replace(tzinfo=dt.UTC)


# exported run -> whether it ended before the questions are asked
def is_in_time(recorded: dict[str, Any]) -> bool:
    ended_at = recorded['run']['ended_at']
    return ended_at is not None and dt.datetime.fromisoformat(ended_at) < NOW


def write_recorded(recorded: dict[str, Any]) -> None:
    RECORDED.write_text(json.dumps(recorded, separators=(',', ':')) + '\n')


def main() -> None:
    parser = argparse.ArgumentParser(description='Measure how well the assistant answers')
    parser.add_argument('--demo', action='store_true', help='store answers for the demo')
    parser.add_argument('--only', help='ask only questions with this text, and store nothing')
    parser.add_argument(
        '--runs', metavar='RUN_ID=START', type=read_start, nargs='+', help='runs to store first'
    )
    args = parser.parse_args()
    if args.runs:
        starts = dict(args.runs)
        exported = asyncio.run(export(list(starts)))['runs']
        runs = [move(run, starts[uuid.UUID(run['run']['id'])]) for run in exported]
        if not all(is_in_time(run) for run in runs):
            parser.error(f'the runs have to end before {NOW:%Y-%m-%d %H:%M} UTC')
        # The old answers, and the results of all models, were about other runs
        write_recorded({'runs': runs, 'questions': []})
        RESULTS.unlink(missing_ok=True)
        print(f'Stored {len(runs)} runs, now measure again')
        return
    settings = Settings()
    if not settings.assistant_model:
        parser.error('ASSISTANT_MODEL has to name the language model')
    recorded = json.loads(RECORDED.read_text())
    questions = yaml.safe_load(QUESTIONS.read_text())['questions']
    if args.only:
        questions = [q for q in questions if args.only.lower() in q['text'].lower()]
        if not questions:
            parser.error('there is no question with this text')
    runs = recorded['runs'] + json.loads(RECORDINGS.read_text())['runs']
    asked = asyncio.run(ask_all(settings, questions, runs))
    print(summarise(settings.assistant_model, asked))
    if args.only:
        return
    print(f'Wrote {store(settings.assistant_model, asked).relative_to(REPO_ROOT)}')
    if args.demo:
        shown = [one for one in asked if one.question.get('demo')]
        rows = [describe(settings.assistant_model, one) for one in shown]
        if bad := [row['question'] for row in rows if row['doubts'] or not row['correct']]:
            parser.error(f'the demo needs right answers without doubts: {"; ".join(bad)}')
        recorded['questions'] = [
            record(number, settings.assistant_model, one)
            for number, one in enumerate(shown, start=1)
        ]
        write_recorded(recorded)


if __name__ == '__main__':
    main()
