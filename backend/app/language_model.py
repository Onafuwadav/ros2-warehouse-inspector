# A language model that can ask for lookups, over the chat API that Ollama and most hosts share

import logging
from dataclasses import dataclass
from typing import Any

import httpx2
from pydantic import BaseModel, ValidationError

from app.config import Settings

# A model on a computer without a graphics card can take minutes to read and answer (s)
TIMEOUT_S = 600
CONNECT_TIMEOUT_S = 10
# Far more than a short answer needs, for a model that would never stop (tokens)
LONGEST_REPLY = 1000
# Of what the host says about a problem (characters)
LONGEST_LOG = 500

log = logging.getLogger(__name__)
# It would log the whole address, which can have a password in it
logging.getLogger('httpx2').setLevel(logging.WARNING)


class ModelError(Exception):
    pass


class _Function(BaseModel):
    name: str
    # JSON, but written by the model, so it can be anything
    arguments: str | None = None


class _Call(BaseModel):
    id: str
    function: _Function


class _Message(BaseModel):
    content: str | None = None
    tool_calls: list[_Call] | None = None


class _Choice(BaseModel):
    message: _Message
    # length if the reply was cut off
    finish_reason: str | None = None


class _Completion(BaseModel):
    choices: list[_Choice]


@dataclass(frozen=True)
class Call:
    id: str
    name: str
    arguments: str


@dataclass(frozen=True)
class Reply:
    text: str
    calls: list[Call]

    # -> the reply as a message of the conversation
    def as_message(self) -> dict[str, Any]:
        message = {'role': 'assistant', 'content': self.text}
        if self.calls:
            message['tool_calls'] = [
                {
                    'id': call.id,
                    'type': 'function',
                    'function': {'name': call.name, 'arguments': call.arguments},
                }
                for call in self.calls
            ]
        return message


class LanguageModel:
    # settings, and what replaces the network in tests
    # Raises ValueError if the address cannot be one
    def __init__(self, settings: Settings, transport: Any = None) -> None:
        self.name = settings.assistant_model
        self._reasoning = settings.assistant_reasoning
        key = settings.assistant_key.get_secret_value()
        try:
            url = httpx2.URL(settings.assistant_url)
        except httpx2.InvalidURL as e:
            raise ValueError(f'ASSISTANT_URL: {e}') from None
        self._client = httpx2.AsyncClient(
            base_url=url,
            headers={'Authorization': f'Bearer {key}'} if key else {},
            timeout=httpx2.Timeout(TIMEOUT_S, connect=CONNECT_TIMEOUT_S),
            transport=transport,
        )

    # conversation so far and the tools it may ask for -> its next message
    # Raises ModelError if it cannot be reached, refuses, or answers with something else
    async def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> Reply:
        request = {
            'model': self.name,
            'messages': messages,
            'tools': tools,
            # The same question gets the same answer
            'temperature': 0,
            # Some models have one set, which keeps them from naming the same number again
            'presence_penalty': 0,
            'max_tokens': LONGEST_REPLY,
        }
        if self._reasoning:
            request['reasoning_effort'] = self._reasoning
        try:
            response = await self._client.post('chat/completions', json=request)
        except httpx2.TimeoutException:
            raise ModelError('The language model took too long') from None
        except httpx2.HTTPError as e:
            log.warning('The language model cannot be reached: %s', type(e).__name__)
            raise ModelError('The language model cannot be reached') from None
        if not response.is_success:
            log.warning(
                'The language model answered with %s: %s',
                response.status_code,
                response.text[:LONGEST_LOG],
            )
        if response.status_code == httpx2.codes.TOO_MANY_REQUESTS:
            raise ModelError('The language model takes no more questions for now')
        if response.status_code == httpx2.codes.NOT_FOUND:
            raise ModelError(f'There is no language model {self.name} at its address')
        if not response.is_success:
            raise ModelError(f'The language model answered with {response.status_code}')
        try:
            choice = _Completion.model_validate_json(response.content).choices[0]
        except (ValidationError, IndexError):
            raise ModelError('The language model sent something that is not an answer') from None
        calls = [
            Call(
                call.id, _drop_nul(call.function.name), _drop_nul(call.function.arguments or '{}')
            )
            for call in choice.message.tool_calls or []
        ]
        if choice.finish_reason == 'length' and not calls:
            raise ModelError('The answer of the language model was too long')
        return Reply(_drop_nul(choice.message.content or '').strip(), calls)

    async def close(self) -> None:
        await self._client.aclose()


# Postgres cannot store NUL characters
def _drop_nul(text: str) -> str:
    return text.replace('\0', '')
