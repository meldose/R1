from __future__ import annotations

from dataclasses import dataclass

from .safety import SafetySupervisor
from .types import ActionChunk, ControllerMode


@dataclass
class CommandArbiter:
    safety: SafetySupervisor
    mode: ControllerMode = ControllerMode.LOCOMOTION_ONLY
    owner: str | None = None

    def acquire(self, owner: str, mode: ControllerMode) -> None:
        if self.owner is not None and self.owner != owner:
            raise RuntimeError(f"command ownership held by {self.owner}")
        if mode is ControllerMode.COORDINATED and owner != "coordinator":
            raise RuntimeError("coordinated mode requires the coordinator owner")
        self.owner, self.mode = owner, mode

    def release(self, owner: str) -> None:
        if self.owner not in (None, owner):
            raise RuntimeError(f"cannot release ownership held by {self.owner}")
        self.owner = None

    def accept(self, action: ActionChunk, owner: str) -> ActionChunk:
        if self.owner != owner:
            raise RuntimeError(f"{owner} is not the active command publisher")
        self.safety.validate_action(action)
        return action
