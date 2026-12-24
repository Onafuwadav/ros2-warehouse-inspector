# Assistant that answers questions about the robots, only from what it looks up in the database

# Its answers name their sources, and are checked against them before anyone sees them

import asyncio
import datetime as dt
import json
import logging
import re
import zoneinfo
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Any

from sqlalchemy import select, update
from sqlalchemy.exc import SQLAlchemyError
from sqlalchemy.ext.asyncio import AsyncSession, async_sessionmaker

from app.hub import Hub
from app.language_model import Call, LanguageModel, ModelError
from app.lookups import (
    TOOLS,
    ArgumentProblem,
    LookupProblem,
    Records,
    describe_tools,
    look_up,
    read_arguments,
)
from app.models import Lookup, Question, QuestionStatus
from app.schemas import QuestionIn, QuestionOut
from app.warehouse import Warehouse

# Lookups for one question, and replies of the model after which it gets no other try
MOST_LOOKUPS = 6
MOST_REPLIES = 10
# Earlier questions of a conversation that the model is reminded of
MOST_REMINDERS = 3
# Questions that may wait for their turn, each can take minutes
MOST_WAITING = 10

OPEN = (QuestionStatus.WAITING, QuestionStatus.RUNNING)

log = logging.getLogger(__name__)

# [2], [2, 3] or [source 2], in all of which models name their sources
CITATION = re.compile(
    r'\[((?:sources? *)?\d{1,4}(?: *(?:[,;]|,? and) *(?:sources? *)?\d{1,4})*)\]', re.I
)
SOURCE = re.compile(r'\[(\d{1,4})\]')
# A number that does not belong to a name such as B3, with its decimals or as a time such as 04:47
NUMBER = re.compile(r'(?<!\w)(?<![A-Za-z]-)\d+(?:[.:]\d+)*(?!\w*\d)')
# In 1,700
THOUSANDS = re.compile(r'(?<=\d),(?=\d{3}\b)')
MONTHS = 'jan feb mar apr may jun jul aug sep oct nov dec'.split()
# 2026-12-24, 24 Dec, 24th of December or December 24
ISO_DATE = re.compile(r'\b(\d{4})-(0[1-9]|1[0-2])-(\d\d)\b')
DAY = re.compile(
    rf'\b(\d{{1,2}})(?:st|nd|rd|th)?(?: of)? ({"|".join(MONTHS)})[a-z]*'
    rf'|\b({"|".join(MONTHS)})[a-z]* (\d{{1,2}})\b',
    re.I,
)
# [list_runs] or [no source], which models write where they have none
NO_SOURCE = re.compile(rf' ?\[(?:no sources?[^\]]*|{"|".join(TOOLS)})\]', re.I)
SHELF = re.compile(r'\b(?:shelf[ _]?)?([A-Z]\d+)\b', re.I)


@dataclass(frozen=True)
class Answer:
    text: str
    # What it says that the lookups do not show
    doubts: list[str]


def write_brief(warehouse: Warehouse, now: dt.datetime) -> str:
    shelves = ', '.join(name.removeprefix('shelf_') for name in warehouse.shelves)
    return f"""You answer questions about simulated robots that inspect the shelves of a \
warehouse and move boxes. It is {now:%A %d %B %Y, %H:%M}.

Facts:
- The shelves are {shelves}. Each has a marker on its aisle side and one on its wall side, \
{len(warehouse.waypoints)} markers in all.
- A run is one drive, one patrol that inspects shelves (kind inspect) or one box delivery \
(kind move_box).
- Results of an inspection: ok, blurry (the marker was seen, but its focus score was below \
{warehouse.focus_threshold:g}), missing (no marker was seen), wrong marker (another one was \
there) and not reached (the robot could not get there). All but ok are failures.
- robot_in_place says whether the robot stood where it should. If it is false, that is the likely \
cause of a blurry or missing marker. If it is true, the cause is something else.
- Run status: a patrol that reached its end has succeeded, even if inspections failed.

Rules:
- Look things up before you answer, also when an earlier answer seems to have it. Never guess.
- Every result and every row in it has a source, such as [4]. Copy it behind each statement that \
is based on it, like this: B3 was blurry [4].
- Only use numbers that stand in the results. Do not calculate.
- If the data does not hold the answer, say so. Say what is likely only when the data points to \
it, and call it likely.
- If you cannot tell which shelf, run or time is meant, ask one short question back instead.
- Answer in plain words, at most four sentences, without headings or lists."""


# question, earlier ones with their answers, what it may look at -> answer, and on_lookup is called
# Raises ModelError if the model gives no answer
async def answer(
    question: str,
    earlier: list[tuple[str, str]],
    records: Records,
    model: LanguageModel,
    on_lookup: Callable[[Lookup], Awaitable[None]],
) -> Answer:
    messages = [{'role': 'system', 'content': write_brief(records.warehouse, records.now)}]
    for asked, answered in earlier:
        messages.append({'role': 'user', 'content': asked})
        # The numbers of its sources mean something else now
        messages.append({'role': 'assistant', 'content': CITATION.sub('', answered)})
    messages.append({'role': 'user', 'content': question})
    # What an answer may say without having it looked up
    known = ' '.join([f'{records.now:%d %b %Y}', question, *(text for text, _ in earlier)])
    lookups: list[Lookup] = []
    was_corrected = False
    for _ in range(MOST_REPLIES):
        reply = await model.chat(messages, describe_tools())
        messages.append(reply.as_message())
        for call in reply.calls:
            if len(lookups) < MOST_LOOKUPS:
                lookup = await _follow(call, len(lookups) + 1, records)
                lookups.append(lookup)
                await on_lookup(lookup)
                result = lookup.result
            else:
                result = {'error': 'No lookups are left. Answer now, and say what is not known'}
            content = json.dumps(result, ensure_ascii=False)
            messages.append({'role': 'tool', 'tool_call_id': call.id, 'content': content})
        if reply.calls:
            continue
        text = tidy_citations(reply.text)
        doubts = find_doubts(text, known, lookups, len(records.sources))
        if text and (not doubts or was_corrected):
            return Answer(text, doubts)
        was_corrected = was_corrected or bool(text)
        messages.append({'role': 'user', 'content': _ask_to_correct(doubts)})
    raise ModelError('The language model came to no answer')


# what the model asks for -> what was looked up, with the problem as its result if there is one
async def _follow(call: Call, number: int, records: Records) -> Lookup:
    arguments = {}
    try:
        checked = read_arguments(call.name, call.arguments)
        arguments = checked.model_dump(mode='json', exclude_unset=True)
        result = await look_up(call.name, checked, records)
    except ArgumentProblem as e:
        result = {'refused': str(e)}
    except LookupProblem as e:
        result = {'error': str(e)}
    tool = call.name if call.name in TOOLS else 'unknown'
    return Lookup(number=number, tool=tool, arguments=arguments, result=result)


def _ask_to_correct(doubts: list[str]) -> str:
    if not doubts:
        return 'Answer the question now.'
    problems = '\n'.join(f'- {doubt}' for doubt in doubts)
    return (
        f'Your answer cannot be shown yet:\n{problems}\n'
        'Write the whole answer again, only from the results, with a source such as [4] behind '
        'each statement.'
    )


# [2, 3] or [source 2] -> [2][3] or [2]
def tidy_citations(text: str) -> str:
    return CITATION.sub(
        lambda found: ''.join(f'[{number}]' for number in re.findall(r'\d+', found[1])),
        NO_SOURCE.sub('', text),
    )


# answer, what else is known, the lookups for it and how many sources they have
# -> each thing it says that they do not show, none if all is well
def find_doubts(text: str, known: str, lookups: list[Lookup], sources: int) -> list[str]:
    cited = {int(number) for number in SOURCE.findall(text)}
    unknown = sorted(number for number in cited if not 1 <= number <= sources)
    doubts = [f'There is no source [{number}]' for number in unknown]
    # Nothing else before it, which would be an answer all the same
    is_question = re.fullmatch(r'[^.!?]*\?', text) is not None
    # One that was refused has not looked at anything
    results = [lookup.result for lookup in lookups if 'refused' not in lookup.result]
    if not results:
        return doubts if is_question else [*doubts, 'Nothing was looked up']
    if sources and not cited and not is_question:
        doubts.append('It names no source')
    plain = _tidy_numbers(SOURCE.sub('', text))
    seen = _tidy_numbers(' '.join([known, *map(_spell_out, results)]))
    numbers = NUMBER.findall(seen)
    missing = [
        number
        for number in NUMBER.findall(plain)
        if not any(_is_same(number, other) for other in numbers)
    ]
    missing += sorted(_find_days(plain) - _find_days(seen))
    shelves = {shelf.upper() for shelf in SHELF.findall(seen)}
    missing += [shelf for shelf in SHELF.findall(plain) if shelf.upper() not in shelves]
    return doubts + [f'{part} is not in what was looked up' for part in dict.fromkeys(missing)]


# text -> with numbers and dates as the results have them
def _tidy_numbers(text: str) -> str:
    return ISO_DATE.sub(
        lambda found: f'{found[3]} {MONTHS[int(found[2]) - 1].capitalize()} {found[1]}',
        THOUSANDS.sub('', text),
    )


# text -> its days in one form, such as 24 Dec
def _find_days(text: str) -> set[str]:
    return {
        f'{int(day or other_day)} {(month or other_month)[:3].capitalize()}'
        for day, month, other_month, other_day in DAY.findall(text)
    }


# result -> its names and values, without the sources, whose numbers say nothing about the robot
def _spell_out(result: Any) -> str:
    if isinstance(result, dict):
        parts = [
            f'{name} {_spell_out(value)}' for name, value in result.items() if name != 'source'
        ]
        return ' '.join(parts)
    return ' '.join(map(_spell_out, result)) if isinstance(result, list) else str(result)


# number as the answer has it, and as a result has it -> True if they are equal once rounded
def _is_same(number: str, other: str) -> bool:
    # 9:03 is 09:03
    if number.lstrip('0') == other.lstrip('0'):
        return True
    try:
        # Half of the last digit that is there, and a little for how computers store numbers
        most = 0.5 * 10 ** -len(number.partition('.')[2]) + 1e-9
        return abs(float(number) - float(other)) <= most
    except ValueError:
        # Times, which have to be equal
        return False


class QuestionProblem(Exception):
    pass


# Answers questions one after the other, since a model on this computer needs all of it
class Assistant:
    def __init__(
        self, sessions: async_sessionmaker, hub: Hub, warehouse: Warehouse, model: LanguageModel
    ) -> None:
        self._sessions = sessions
        self._hub = hub
        self._warehouse = warehouse
        self._model = model
        self._turn = asyncio.Lock()
        # Held while questions start or are listed, so that a new one does not look like a lost one
        self._starting = asyncio.Lock()
        # Those that have not ended
        self._tasks: dict[int, asyncio.Task[None]] = {}
        # Those whose end is being stored, which must not be interrupted
        self._ending: set[int] = set()

    @property
    def model(self) -> str:
        return self._model.name

    # user and question -> stored question, which is answered soon
    # Raises QuestionProblem if too many wait already
    async def ask(self, session: AsyncSession, user_id: int, data: QuestionIn) -> Question:
        async with self._starting:
            if len(self._tasks) > MOST_WAITING:
                raise QuestionProblem('Too many questions are waiting, try again later')
            question = Question(
                asked_by=user_id, follows=data.follows, text=data.text, model=self.model
            )
            question.lookups = []
            session.add(question)
            await session.commit()
            zone = zoneinfo.ZoneInfo(data.time_zone)
            task = asyncio.create_task(self._run(question.id, zone))
            self._tasks[question.id] = task
            task.add_done_callback(lambda _: self._tasks.pop(question.id))
        self._tell_dashboards(question)
        return question

    # -> stored questions, newest first
    async def list_newest(self, session: AsyncSession, limit: int, offset: int) -> list[Question]:
        async with self._starting:
            # Left by a backend that was stopped by force
            await session.execute(
                update(Question)
                .where(Question.status.in_(OPEN), Question.id.not_in(self._tasks))
                .values(
                    status=QuestionStatus.FAILED,
                    detail='The backend stopped before the answer',
                    ended_at=dt.datetime.now(dt.UTC),
                )
            )
            await session.commit()
        questions = await session.scalars(
            select(Question).order_by(Question.id.desc()).limit(limit).offset(offset)
        )
        return list(questions)

    # Stops answering a question, and returns once that is stored
    # Raises QuestionProblem if it is not being answered
    async def cancel(self, question_id: int) -> None:
        task = self._tasks.get(question_id)
        if task is None:
            raise QuestionProblem('The question is not being answered')
        self._interrupt(question_id)
        await asyncio.wait([task])

    async def stop(self) -> None:
        tasks = dict(self._tasks)
        for question_id in tasks:
            self._interrupt(question_id)
        if tasks:
            await asyncio.wait(tasks.values())
        await self._model.close()

    def _interrupt(self, question_id: int) -> None:
        if question_id not in self._ending:
            self._tasks[question_id].cancel()

    async def _run(self, question_id: int, zone: dt.tzinfo) -> None:
        records = Records(self._sessions, self._hub, self._warehouse, dt.datetime.now(zone))
        changes: dict[str, Any]
        try:
            async with self._turn:
                question = await self._change(question_id, status=QuestionStatus.RUNNING)
                earlier = await self._find_earlier(question.follows)

                async def store(lookup: Lookup) -> None:
                    lookup.question_id = question_id
                    await self._change(question_id, lookup, **_store_sources(records))

                found = await answer(question.text, earlier, records, self._model, store)
            changes = {
                'status': QuestionStatus.ANSWERED,
                'answer': found.text,
                'doubts': found.doubts,
            }
        except asyncio.CancelledError:
            changes = {'status': QuestionStatus.CANCELLED}
        except ModelError as e:
            changes = {'status': QuestionStatus.FAILED, 'detail': str(e)}
        except Exception:
            # Or else it would seem to go on for ever
            log.exception('Question %s could not be answered', question_id)
            changes = {
                'status': QuestionStatus.FAILED,
                'detail': 'Something went wrong in the backend',
            }
        self._ending.add(question_id)
        try:
            await self._end(question_id, changes)
        finally:
            self._ending.remove(question_id)

    async def _end(self, question_id: int, changes: dict[str, Any]) -> None:
        lost = {'status': QuestionStatus.FAILED, 'detail': 'The answer could not be stored'}
        for values in (changes, lost):
            try:
                await self._change(question_id, ended_at=dt.datetime.now(dt.UTC), **values)
                return
            except (SQLAlchemyError, OSError):
                # If this happens twice, the next list of questions closes it
                log.exception('The end of question %s could not be stored', question_id)

    # Stores a lookup if there is one, and new values of the question's columns
    async def _change(
        self, question_id: int, lookup: Lookup | None = None, **values: Any
    ) -> Question:
        async with self._sessions() as session:
            question = await session.get_one(Question, question_id)
            for name, value in values.items():
                setattr(question, name, value)
            if lookup is not None:
                question.lookups.append(lookup)
            await session.commit()
        self._tell_dashboards(question)
        return question

    # question that a new one goes on from -> it and the ones before it, oldest first
    async def _find_earlier(self, question_id: int | None) -> list[tuple[str, str]]:
        earlier: list[tuple[str, str]] = []
        async with self._sessions() as session:
            while question_id is not None and len(earlier) < MOST_REMINDERS:
                question = await session.get_one(Question, question_id)
                if question.status == QuestionStatus.ANSWERED:
                    earlier.insert(0, (question.text, question.answer))
                question_id = question.follows
        return earlier

    def _tell_dashboards(self, question: Question) -> None:
        message = QuestionOut.model_validate(question).model_dump(mode='json')
        self._hub.broadcast({'type': 'question', 'question': message})


def _store_sources(records: Records) -> dict[str, Any]:
    return {'sources': [source.model_dump(mode='json') for source in records.sources]}
