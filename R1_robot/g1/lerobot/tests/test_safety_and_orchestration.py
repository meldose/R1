from time import monotonic

import pytest

from g1_embodied_ai.coordination import CommandArbiter
from g1_embodied_ai.orchestration import TaskOrchestrator
from g1_embodied_ai.safety import SafetyLimits, SafetySupervisor, SafetyViolation
from g1_embodied_ai.types import ActionChunk, ControllerMode, Observation, TaskRequest, TaskState


def test_task_plan_is_bounded_and_validated():
    o = TaskOrchestrator(CommandArbiter(SafetySupervisor()))
    states = o.plan(TaskRequest("Pick up the red cup"))
    assert states[-1] is TaskState.VERIFY_SUCCESS
    assert len(states) < 16


def test_single_authoritative_owner():
    a = CommandArbiter(SafetySupervisor())
    a.acquire("locomotion", ControllerMode.LOCOMOTION_ONLY)
    with pytest.raises(RuntimeError):
        a.accept(ActionChunk(monotonic(), (0.0,), "manipulation"), "manipulation")


def test_stale_observation_trips_safe_stop():
    s = SafetySupervisor(SafetyLimits(max_observation_age_s=0.1))
    with pytest.raises(SafetyViolation):
        s.check_observation(Observation(timestamp=monotonic() - 1.0))
    assert s.safe_stop_requested


def test_action_limit_is_enforced():
    s = SafetySupervisor(SafetyLimits(max_abs_action=1.0))
    with pytest.raises(SafetyViolation):
        s.validate_action(ActionChunk(monotonic(), (1.1,), "test"))
