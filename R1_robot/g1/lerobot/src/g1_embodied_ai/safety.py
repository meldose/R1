from __future__ import annotations

from dataclasses import dataclass
from time import monotonic

from .types import ActionChunk, Observation


class SafetyViolation(RuntimeError):
    """A command was rejected by the safety boundary."""


@dataclass
class SafetyLimits:
    max_observation_age_s: float = 0.25
    max_action_age_s: float = 0.25
    max_abs_action: float = 3.2
    max_queue_depth: int = 4


class SafetySupervisor:
    def __init__(self, limits: SafetyLimits | None = None):
        self.limits = limits or SafetyLimits()
        self.safe_stop_requested = False
        self._last_reason = ""

    @property
    def last_reason(self) -> str:
        return self._last_reason

    def check_observation(self, observation: Observation, now: float | None = None) -> None:
        age = (monotonic() if now is None else now) - observation.timestamp
        if age > self.limits.max_observation_age_s:
            self.trip(f"stale observation: {age:.3f}s")

    def validate_action(self, action: ActionChunk, now: float | None = None) -> None:
        current = monotonic() if now is None else now
        age = current - action.timestamp
        if age > min(self.limits.max_action_age_s, action.ttl_s):
            self.trip(f"expired action from {action.source}: {age:.3f}s")
        if any(abs(value) > self.limits.max_abs_action for value in action.actions):
            self.trip(f"action limit exceeded by {action.source}")

    def trip(self, reason: str) -> None:
        self.safe_stop_requested = True
        self._last_reason = reason
        raise SafetyViolation(reason)

    def clear_for_simulation(self) -> None:
        self.safe_stop_requested = False
        self._last_reason = ""
