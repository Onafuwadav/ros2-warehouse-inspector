# What is sent to the language model, and how its answers and its problems are read

import asyncio
import json
import logging

import httpx2
import pytest

from app.config import Settings
from app.language_model import Call, LanguageModel, ModelError, Reply

QUESTION = [{'role': 'user', 'content': 'How many runs?'}]
TOOLS = [{'type': 'function', 'function': {'name': 'list_runs'}}]


# settings that differ from the usual ones, and what the server does -> reply, and the requests
def chat(handle, **changes):
    requests = []

    def answer(request):
        requests.append(request)
        return handle(request)

    async def run():
        settings = Settings(
            _env_file=None,
            database_url='postgresql://localhost',
            jwt_secret='for tests only ' * 3,
            assistant_model='small:4b',
            **changes,
        )
        model = LanguageModel(settings, httpx2.MockTransport(answer))
        try:
            return await model.chat(QUESTION, TOOLS)
        finally:
            await model.close()

    return asyncio.run(run()), requests


def send(message, status=200):
    return lambda _: httpx2.Response(status, json={'choices': [{'message': message}]})


def test_question_is_sent_with_the_tools():
    reply, (request,) = chat(send({'content': ' Six runs [1]. \n', 'tool_calls': None}))
    assert reply == Reply('Six runs [1].', [])
    assert request.url == 'http://localhost:11434/v1/chat/completions'
    assert 'authorization' not in request.headers
    body = json.loads(request.content)
    assert (body['model'], body['messages'], body['tools']) == ('small:4b', QUESTION, TOOLS)
    assert (body['temperature'], body['reasoning_effort']) == (0, 'none')
    assert (body['presence_penalty'], body['max_tokens']) == (0, 1000)
    # Nobody waits minutes for a host that is not there
    timeout = request.extensions['timeout']
    assert (timeout['connect'], timeout['read']) == (10, 600)


def test_another_host_gets_the_key_and_only_what_it_knows():
    _, (request,) = chat(
        send({'content': 'Yes'}),
        assistant_url='https://models.example.com/api/v1/',
        assistant_key='secret',
        assistant_reasoning='',
    )
    assert request.url == 'https://models.example.com/api/v1/chat/completions'
    assert request.headers['authorization'] == 'Bearer secret'
    assert 'reasoning_effort' not in json.loads(request.content)


def test_calls_are_read_and_sent_back_as_they_came():
    calls = [
        {
            'id': 'a',
            'type': 'function',
            'function': {'name': 'get_run', 'arguments': '{"run": 1}'},
        },
        {'id': 'b', 'type': 'function', 'function': {'name': 'get_robots', 'arguments': '{}'}},
    ]
    reply, _ = chat(send({'content': None, 'tool_calls': calls}))
    assert reply == Reply('', [Call('a', 'get_run', '{"run": 1}'), Call('b', 'get_robots', '{}')])
    assert reply.as_message() == {'role': 'assistant', 'content': '', 'tool_calls': calls}


def test_call_without_arguments_has_none():
    call = {'id': 'a', 'function': {'name': 'get_robots'}}
    reply, _ = chat(send({'tool_calls': [call]}))
    assert reply.calls == [Call('a', 'get_robots', '{}')]


def fail(error):
    def handle(request):
        raise error('secret detail', request=request)

    return handle


@pytest.mark.parametrize(
    'handle, problem',
    [
        (fail(httpx2.ConnectError), 'cannot be reached'),
        (fail(httpx2.ReadTimeout), 'took too long'),
        (send({}, status=404), 'no language model small:4b'),
        (send({}, status=429), 'no more questions for now'),
        (send({}, status=500), 'answered with 500'),
        (lambda _: httpx2.Response(200, text='<html>'), 'not an answer'),
        (lambda _: httpx2.Response(200, json={'choices': []}), 'not an answer'),
        (lambda _: httpx2.Response(200, json={'error': 'secret detail'}), 'not an answer'),
    ],
)
def test_problems_are_told_in_words(handle, problem):
    with pytest.raises(ModelError, match=problem) as error:
        chat(handle)
    assert 'secret' not in str(error.value)


def test_text_can_be_stored_whatever_the_model_writes():
    call = {'id': 'a', 'function': {'name': 'get\0_run', 'arguments': '{\0}'}}
    reply, _ = chat(send({'content': 'Fi\0ne\0', 'tool_calls': [call]}))
    assert reply == Reply('Fine', [Call('a', 'get_run', '{}')])


def test_answer_that_was_cut_off_is_a_problem():
    choice = {'message': {'content': 'B3 was blurry because the'}, 'finish_reason': 'length'}
    with pytest.raises(ModelError, match='too long'):
        chat(lambda _: httpx2.Response(200, json={'choices': [choice]}))
    # A call that is complete can be followed
    choice['message']['tool_calls'] = [{'id': 'a', 'function': {'name': 'get_robots'}}]
    reply, _ = chat(lambda _: httpx2.Response(200, json={'choices': [choice]}))
    assert reply.calls == [Call('a', 'get_robots', '{}')]


def test_reason_of_the_host_is_logged_without_the_key(caplog):
    with pytest.raises(ModelError):
        chat(
            lambda _: httpx2.Response(400, text='reasoning_effort is unknown' + 'x' * 1000),
            assistant_key='secret',
        )
    with pytest.raises(ModelError):
        chat(fail(httpx2.ConnectError))
    first, second = caplog.messages
    assert '400: reasoning_effort is unknown' in first and len(first) < 600
    assert 'ConnectError' in second
    assert 'secret' not in caplog.text


# httpx2 itself would log every address, at a level that is only shown on demand
def test_address_with_a_password_is_not_logged(caplog):
    with caplog.at_level(logging.INFO):
        chat(send({'content': 'Yes'}), assistant_url='https://me:secret@example.com')
    assert 'secret' not in caplog.text


def test_wrong_address_is_refused_at_the_start(settings):
    settings = settings.model_copy(update={'assistant_url': 'http://localhost:port/v1'})
    with pytest.raises(ValueError, match='ASSISTANT_URL'):
        LanguageModel(settings)
