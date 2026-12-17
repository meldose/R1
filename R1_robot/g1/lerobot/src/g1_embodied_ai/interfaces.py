from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from .types import ActionChunk, Observation


class LocomotionController(Protocol):
    name: str
    def reset(self) -> None: ...
    def step(self, observation: Observation, command: tuple[float, float, float]) -> ActionChunk: ...
    def safe_stop(self) -> None: ...


class ManipulationPolicy(Protocol):
    name: str
    def select_action(self, observation: Observation, instruction: str) -> ActionChunk: ...


class ObservationSource(Protocol):
    def latest(self) -> Observation: ...


@dataclass(frozen=True)
class PolicyContract:
    """The feature/action contract that must be checked before loading a checkpoint."""

    action_dim: int
    state_dim: int
    image_keys: tuple[str, ...]
    action_semantics: str

    def validate(self, observation: Observation, action: ActionChunk) -> None:
        if len(action.actions) != self.action_dim:
            raise ValueError(f"expected {self.action_dim} actions, got {len(action.actions)}")
        missing = [key for key in self.image_keys if key not in observation.images]
        if missing:
            raise ValueError(f"missing observation images: {missing}")
        if self.state_dim and len(observation.state) != self.state_dim:
            raise ValueError(f"expected {self.state_dim} state values, got {len(observation.state)}")
