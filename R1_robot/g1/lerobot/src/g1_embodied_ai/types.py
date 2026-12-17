from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from time import monotonic
from typing import Any


class ControllerMode(str, Enum):
    LOCOMOTION_ONLY = "locomotion_only"
    STATIONARY_MANIPULATION = "stationary_manipulation"
    COORDINATED = "coordinated"


class TaskState(str, Enum):
    IDLE = "IDLE"
    PERCEIVE = "PERCEIVE"
    PLAN = "PLAN"
    NAVIGATE = "NAVIGATE"
    APPROACH = "APPROACH"
    STABILIZE = "STABILIZE"
    REACH = "REACH"
    GRASP = "GRASP"
    VERIFY_GRASP = "VERIFY_GRASP"
    LIFT = "LIFT"
    CARRY = "CARRY"
    PLACE = "PLACE"
    VERIFY_SUCCESS = "VERIFY_SUCCESS"
    RECOVER = "RECOVER"
    SAFE_STOP = "SAFE_STOP"


@dataclass(frozen=True)
class Observation:
    timestamp: float = field(default_factory=monotonic)
    state: dict[str, Any] = field(default_factory=dict)
    images: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class ActionChunk:
    timestamp: float
    actions: tuple[float, ...]
    source: str
    ttl_s: float = 0.25


@dataclass(frozen=True)
class TaskRequest:
    instruction: str
    simulation: bool = True

