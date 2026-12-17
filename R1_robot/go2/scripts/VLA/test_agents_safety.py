from __future__ import annotations

import unittest

from ollama_vla.agents import ActorAgent, PerceptionResult, PlannerAgent
from ollama_vla.config import RuntimeConfig
from ollama_vla.ollama_client import DryRunOllamaChatClient


class PlannerSafetyTests(unittest.TestCase):
    def setUp(self) -> None:
        self.planner = PlannerAgent(DryRunOllamaChatClient(), "planner agent")

    def test_missing_perception_holds_position(self) -> None:
        result = self.planner._sanitize({}, None)
        self.assertEqual(result["suggested_actions"][0]["name"], "stop_move")

    def test_hazard_holds_position(self) -> None:
        perception = PerceptionResult(
            prompt="scan",
            frame_timestamp=1.0,
            data={
                "targets": [],
                "hazards": ["person close to the robot"],
                "recommended_cautions": [],
                "free_space": {"confidence": 1.0},
            },
        )
        result = self.planner._sanitize({}, perception)
        self.assertEqual(result["suggested_actions"][0]["name"], "stop_move")

    def test_clear_confident_scene_scans_in_place(self) -> None:
        perception = PerceptionResult(
            prompt="scan",
            frame_timestamp=1.0,
            data={
                "targets": [],
                "hazards": [],
                "recommended_cautions": [],
                "free_space": {"confidence": 0.9},
            },
        )
        result = self.planner._sanitize({}, perception)
        command = result["suggested_actions"][0]
        self.assertEqual(command["name"], "move")
        self.assertEqual(command["args"]["vx"], 0.0)
        self.assertEqual(command["args"]["vy"], 0.0)

    def test_stop_sign_holds_position(self) -> None:
        perception = PerceptionResult(
            prompt="scan",
            frame_timestamp=1.0,
            data={
                "targets": ["red STOP SIGN"],
                "hazards": [],
                "recommended_cautions": [],
                "free_space": {"confidence": 1.0},
            },
        )
        result = self.planner._sanitize({}, perception)
        self.assertEqual(result["suggested_actions"][0]["name"], "stop_move")


class ActorSafetyTests(unittest.TestCase):
    def setUp(self) -> None:
        self.actor = ActorAgent(DryRunOllamaChatClient(), "actor agent", RuntimeConfig())

    def test_zero_move_does_not_become_forward_motion(self) -> None:
        result = self.actor.map_actions(
            {"suggested_actions": [{"name": "move", "args": {}, "duration_sec": 0.0}]}
        )
        self.assertEqual(result["commands"], [{"name": "stop_move", "args": {}, "duration_sec": 0.0}])


if __name__ == "__main__":
    unittest.main()
