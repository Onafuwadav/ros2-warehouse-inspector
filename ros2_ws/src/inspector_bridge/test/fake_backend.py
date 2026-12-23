# WebSocket server that answers the bridge like the backend does, and keeps what it was sent

import asyncio
import http
import json
import threading
import time

import websockets

KEY = 'key of the robot'
# Only reached when something is broken
TIMEOUT_S = 15.0


# condition to poll and its description -> returns once the condition is true
# Raises AssertionError after TIMEOUT_S
def wait_for(condition, what: str):
    deadline = time.monotonic() + TIMEOUT_S
    while not condition():
        assert time.monotonic() < deadline, f'timed out waiting for {what}'
        time.sleep(0.01)


class FakeBackend:

    def __init__(self):
        # Everything received, each number once, and how often a number came
        self.messages = []
        self.counts = {}
        self.connections = 0
        # Type of messages to refuse, and whether to answer at all
        self.refused = None
        self.answers = True
        self.port = 0
        self._socket = None
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever)
        self._thread.start()
        self._server = None
        self.start()

    @property
    def url(self) -> str:
        return f'ws://127.0.0.1:{self.port}'

    # Listens, on the same port as before if it was stopped
    def start(self):
        self._server = self._run(self._serve())
        self.port = self._server.sockets[0].getsockname()[1]

    # Closes the connection, and refuses new ones until start()
    def stop(self):
        async def stop():
            self._server.close()
            # Otherwise websockets 10 waits for ever on Python 3.12
            if self._socket is not None:
                await self._socket.close()
            await self._server.wait_closed()
        self._run(stop())

    def close(self):
        self.stop()
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join()
        self._loop.close()

    def send(self, message_type: str, **fields):
        self._run(self._socket.send(json.dumps({'type': message_type, **fields})))

    def of_type(self, *types) -> list[dict]:
        return [message for message in list(self.messages) if message['type'] in types]

    # Waits for message number index of these types, and returns it
    def wait_for(self, *types, index: int = 0) -> dict:
        wait_for(lambda: len(self.of_type(*types)) > index, f'{types} number {index}')
        return self.of_type(*types)[index]

    def _run(self, coroutine):
        return asyncio.run_coroutine_threadsafe(coroutine, self._loop).result(TIMEOUT_S)

    async def _serve(self):
        return await websockets.serve(
            self._answer, '127.0.0.1', self.port, process_request=self._check_key)

    async def _check_key(self, path, headers):
        if path != '/ws/robot' or headers.get('X-Robot-Key') != KEY:
            return http.HTTPStatus.FORBIDDEN, [], b''
        return None

    async def _answer(self, socket):
        self._socket = socket
        self.connections += 1
        async for text in socket:
            message = json.loads(text)
            seq = message['seq']
            self.counts[seq] = self.counts.get(seq, 0) + 1
            if self.counts[seq] == 1:
                self.messages.append(message)
            if message['type'] == self.refused:
                await socket.send(json.dumps({'type': 'error', 'seq': seq, 'detail': 'No'}))
            elif self.answers:
                await socket.send(json.dumps({'type': 'ack', 'seq': seq}))
