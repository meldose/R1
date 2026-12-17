from __future__ import annotations

from dataclasses import dataclass, field

from .coordination import CommandArbiter
from .types import TaskRequest, TaskState


@dataclass
class TaskOrchestrator:
    arbiter: CommandArbiter
    state: TaskState = TaskState.IDLE
    retries: int = 0
    max_retries: int = 2
    history: list[TaskState] = field(default_factory=list)

    def transition(self, state: TaskState) -> None:
        self.state = state
        self.history.append(state)

    def plan(self, request: TaskRequest) -> list[TaskState]:
        text = request.instruction.lower()
        if not text.strip():
            raise ValueError("instruction must not be empty")
        self.transition(TaskState.PERCEIVE)
        self.transition(TaskState.PLAN)
        if any(word in text for word in ("pick", "grasp", "bring", "carry", "place")):
            return [TaskState.NAVIGATE, TaskState.APPROACH, TaskState.STABILIZE,
                    TaskState.REACH, TaskState.GRASP, TaskState.VERIFY_GRASP,
                    TaskState.LIFT, TaskState.PLACE, TaskState.VERIFY_SUCCESS]
        return [TaskState.NAVIGATE, TaskState.APPROACH, TaskState.STABILIZE, TaskState.VERIFY_SUCCESS]

    def recover(self) -> None:
        if self.retries >= self.max_retries:
            self.transition(TaskState.SAFE_STOP)
            return
        self.retries += 1
        self.transition(TaskState.RECOVER)
