# Messages for the backend that it has not answered yet, which outlive a lost connection

import itertools
import json
import threading
import time
from typing import NamedTuple

# What goes first when there is no room, everything else is kept
EXPENDABLE = (('picture',), ('pose',), ('event',), ('inspection', 'delivery'))


class Message(NamedTuple):
    kind: str
    text: str
    # Means nothing any more once the connection it was meant for is gone
    is_brief: bool


# Filled by the ROS thread and emptied by the one of the connection
class Outbox:

    # size is how many messages may wait
    def __init__(self, size: int):
        self._size = size
        # Counts on from the time, so that a restarted bridge does not repeat numbers in a run
        self._seq = itertools.count(time.time_ns() // 1000)
        self._messages: dict[int, Message] = {}
        self._lock = threading.Lock()
        self.dropped = 0

    def __len__(self) -> int:
        return len(self._messages)

    # type and fields of a message -> its seq
    # Raises ValueError if a field holds a number that JSON has no word for
    def add(self, message_type: str, is_brief: bool = False, **fields) -> int:
        with self._lock:
            seq = next(self._seq)
            text = json.dumps({'type': message_type, 'seq': seq, **fields}, allow_nan=False)
            if len(self._messages) >= self._size:
                self._make_room()
            self._messages[seq] = Message(message_type, text, is_brief)
        return seq

    # Whether the message with this seq still waits to be answered
    def has(self, seq: int) -> bool:
        return seq in self._messages

    def _make_room(self):
        for types in EXPENDABLE:
            for seq, message in self._messages.items():
                if message.kind in types:
                    del self._messages[seq]
                    # A picture is no report
                    self.dropped += message.kind != 'picture'
                    return

    # seq that the backend has answered -> type of that message, None if there is none
    def remove(self, seq: int) -> str | None:
        with self._lock:
            message = self._messages.pop(seq, None)
        return message and message.kind

    # Forgets what only the last connection was to be told, called when there is a new one or none
    def forget_brief(self):
        with self._lock:
            self._messages = {
                seq: message for seq, message in self._messages.items() if not message.is_brief}

    # seq, 0 for the start -> (seq, text) of every later message, in order
    def after(self, seq: int) -> list[tuple[int, str]]:
        with self._lock:
            later = itertools.takewhile(lambda item: item[0] > seq, reversed(
                self._messages.items()))
            return [(number, message.text) for number, message in later][::-1]
