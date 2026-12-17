from __future__ import annotations

from time import monotonic

from .types import ActionChunk, Observation


class DryRunLocomotion:
    """Deterministic backend used until a validated G1 controller is selected."""

    name = "dry-run-locomotion"

    def reset(self) -> None:
        return None

    def step(self, observation: Observation, command: tuple[float, float, float]) -> ActionChunk:
        del observation
        vx, vy, wz = command
        return ActionChunk(monotonic(), (vx, vy, wz), self.name)

    def safe_stop(self) -> None:
        return None


class DryRunManipulation:
    name = "dry-run-manipulation"

    def select_action(self, observation: Observation, instruction: str) -> ActionChunk:
        del observation, instruction
        return ActionChunk(monotonic(), tuple(), self.name)


def optional_lerobot_g1_config(**kwargs):
    """Create an upstream config only when LeRobot is installed.

    Keeping this import lazy lets diagnostics and safety tests run without CUDA,
    Unitree DDS, MuJoCo, or the SDK installed.
    """
    try:
        from lerobot.robots.unitree_g1 import UnitreeG1Config
    except ImportError as exc:
        raise RuntimeError("install LeRobot with the unitree_g1 extra first") from exc
    return UnitreeG1Config(**kwargs)
