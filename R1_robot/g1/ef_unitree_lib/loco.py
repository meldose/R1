"""Walking and robot modes.

    g1.loco.stand()              # balanced stand / walk mode
    g1.loco.walk(0.3, 0, 0, 2)   # vx m/s, vy m/s, vyaw rad/s for 2 s, then stop
    g1.loco.forward(0.5)         # roughly 0.5 m forward (dead reckoning)
    g1.loco.turn(90)             # roughly 90 degrees to the left
    g1.loco.stop()
    g1.loco.damp()               # motors soft -- only when the robot is supported!
"""
from __future__ import annotations

import math
from typing import Any, Dict

MAX_VX, MAX_VY, MAX_VYAW = 0.6, 0.4, 1.0


def _clip(v: float, lim: float) -> float:
    return max(-lim, min(lim, float(v)))


class Loco:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def walk(self, vx: float = 0.0, vy: float = 0.0, vyaw: float = 0.0, duration_s: float = 1.0) -> int:
        """Velocity command (clipped to safe limits); blocks for duration_s and stops.
        duration_s=None: send once and return (keeps walking until stop())."""
        return self._robot.loco_move(_clip(vx, MAX_VX), _clip(vy, MAX_VY), _clip(vyaw, MAX_VYAW), duration_s=duration_s)

    def forward(self, metres: float, speed: float = 0.3) -> int:
        speed = abs(_clip(speed, MAX_VX))
        return self.walk(math.copysign(speed, metres), 0.0, 0.0, abs(metres) / max(1e-3, speed))

    def sideways(self, metres: float, speed: float = 0.2) -> int:
        """+ = to the robot's left."""
        speed = abs(_clip(speed, MAX_VY))
        return self.walk(0.0, math.copysign(speed, metres), 0.0, abs(metres) / max(1e-3, speed))

    def turn(self, degrees: float, speed: float = 0.5) -> int:
        """+ = counter-clockwise (to the left)."""
        speed = abs(_clip(speed, MAX_VYAW))
        return self.walk(0.0, 0.0, math.copysign(speed, degrees), math.radians(abs(degrees)) / max(1e-3, speed))

    def stop(self):
        return self._robot.loco_stop()

    # -- modes --------------------------------------------------------------
    def stand(self):
        """Balanced stand (FSM walk mode, waist locked)."""
        return self._robot.walk_mode()

    def prepare(self):
        return self._robot.prepare_mode()

    def squat(self):
        return self._robot.squat_mode()

    def damp(self):
        """Damping mode: the robot goes limp.  Only when it hangs in the gantry or sits."""
        return self._robot.damp_mode()

    def zero_torque(self):
        return self._robot.zero_torque_mode()

    def mode(self) -> Dict[str, Any]:
        return {"fsm": self._robot.get_fsm(), "gait": self._robot.get_gait()}
