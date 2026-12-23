# WebSocket to the backend in a thread of its own, which connects again whenever it is lost

import asyncio
import contextlib
import json
import threading
from typing import Callable

from inspector_bridge.outbox import Outbox
import websockets
from websockets.exceptions import (
    ConnectionClosed, InvalidStatusCode, InvalidURI, WebSocketException)
from websockets.uri import parse_uri

# Waits between two tries (s), twice as long after each one that failed
FIRST_WAIT_S = 1.0
LONGEST_WAIT_S = 30.0
# A connection that does not answer for this long is lost (s)
SILENCE_S = 10.0
# Next look for new messages (s)
SEND_PERIOD_S = 0.05


class Link:

    # Calls on_connect() after each new connection, on_message(dict) for all but answers
    # Raises InvalidURI if the address is wrong
    def __init__(self, url: str, key: str, outbox: Outbox, logger,
                 on_connect: Callable, on_message: Callable):
        self._url = url.rstrip('/') + '/ws/robot'
        try:
            parse_uri(self._url).host.encode('idna')
        except UnicodeError as e:
            raise InvalidURI(url, str(e)) from None
        self._key = key
        self._outbox = outbox
        self._logger = logger
        self._on_connect = on_connect
        self._on_message = on_message
        self.connected = False
        # What ended the thread, if it was not stop()
        self.error: Exception | None = None
        self._loop = asyncio.new_event_loop()
        self._task = None
        self._thread = threading.Thread(target=self._run)

    def start(self):
        self._thread.start()

    # Closes the connection, what is still in the outbox is not sent
    def stop(self):
        if self._thread.ident is None:
            # It was never started
            self._loop.close()
            return
        # The loop is closed already if the thread has ended by itself
        with contextlib.suppress(RuntimeError):
            self._loop.call_soon_threadsafe(lambda: self._task.cancel())
        self._thread.join()

    def _run(self):
        self._task = self._loop.create_task(self._keep_connected())
        try:
            self._loop.run_until_complete(self._task)
        except asyncio.CancelledError:
            pass
        except Exception as e:
            self.error = e
        finally:
            self._loop.close()

    async def _keep_connected(self):
        wait_s = 0.0
        last_reason = None
        while True:
            connected_at = None
            try:
                async with websockets.connect(
                        self._url, extra_headers={'X-Robot-Key': self._key},
                        ping_interval=SILENCE_S / 2, ping_timeout=SILENCE_S / 2,
                        open_timeout=SILENCE_S, close_timeout=1.0) as socket:
                    self._logger.info(f'Connected to {self._url}')
                    last_reason = None
                    connected_at = self._loop.time()
                    await self._use(socket)
            except (OSError, asyncio.TimeoutError, WebSocketException) as e:
                reason = describe(e)
                # Said once, and not at every try
                if reason != last_reason:
                    self._logger.warn(f'No connection to {self._url}: {reason}')
                    last_reason = reason
            lasted_s = 0.0 if connected_at is None else self._loop.time() - connected_at
            wait_s = next_wait(wait_s, lasted_s)
            await asyncio.sleep(wait_s)

    # Sends and listens until the connection is lost
    # Raises ConnectionClosed or OSError when it is
    async def _use(self, socket):
        self._outbox.start_connection()
        self.connected = True
        self._on_connect()
        sender = asyncio.ensure_future(self._send(socket))
        try:
            async for text in socket:
                self._receive(text)
            # Only a normal end gets here
            raise ConnectionError('the backend closed it')
        finally:
            self.connected = False
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)

    async def _send(self, socket):
        sent = 0
        while True:
            for seq, text in self._outbox.after(sent):
                try:
                    await socket.send(text)
                except ConnectionClosed:
                    # The listening side tells why
                    return
                sent = seq
            await asyncio.sleep(SEND_PERIOD_S)

    def _receive(self, text: str):
        try:
            message = json.loads(text)
            if message['type'] not in ('ack', 'error'):
                self._on_message(message)
                return
            kind = self._outbox.remove(message['seq'])
            if message['type'] == 'error':
                self._logger.warn(f'The backend refused a {kind} message: {message["detail"]}')
        except (ValueError, KeyError, TypeError) as e:
            self._logger.error(f'The backend sent something unknown: {e!r}')


# Wait before the last try, and how long that connection lasted (s) -> wait before the next (s)
def next_wait(wait_s: float, lasted_s: float) -> float:
    # Not after a short one, or two robots with one key would take turns fast
    if lasted_s > LONGEST_WAIT_S:
        return FIRST_WAIT_S
    return min(max(2.0 * wait_s, FIRST_WAIT_S), LONGEST_WAIT_S)


# error that ended a connection -> why, in words for whoever runs the robot
def describe(error: Exception) -> str:
    if isinstance(error, InvalidStatusCode) and error.status_code == 403:
        return 'the backend does not know ROBOT_KEY'
    if isinstance(error, asyncio.TimeoutError):
        return 'no answer'
    return str(error)
