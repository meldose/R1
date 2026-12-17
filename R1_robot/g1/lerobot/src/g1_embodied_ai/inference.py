from __future__ import annotations

from collections import deque
from time import monotonic

from .safety import SafetySupervisor
from .types import ActionChunk, Observation


class ActionBuffer:
    """Bounded, timestamped buffer for remote policy output."""

    def __init__(self, safety: SafetySupervisor, depth: int | None = None):
        self.safety = safety
        self._items: deque[ActionChunk] = deque(maxlen=depth or safety.limits.max_queue_depth)

    def push(self, action: ActionChunk) -> None:
        self.safety.validate_action(action)
        self._items.append(action)

    def pop(self) -> ActionChunk | None:
        while self._items:
            action = self._items.popleft()
            try:
                self.safety.validate_action(action)
            except Exception:
                continue
            return action
        return None


def observation_age(observation: Observation) -> float:
    return monotonic() - observation.timestamp
