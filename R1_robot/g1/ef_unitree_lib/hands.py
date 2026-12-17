"""Hands: one class per hand type, all with the same simple surface.

    g1.right_hand.open()
    g1.right_hand.close()
    g1.right_hand.grip(40)                 # 0 = open ... 100 = closed
    g1.right_hand.pose(index=0.2)          # single fingers, by name (Dex3: radians, Inspire: 0..1000)
    g1.right_hand.state()                  # joint positions, temperatures, errors
    g1.right_hand.tactile()                # touch / force sensors
    g1.right_hand.move_ik(0.30, -0.20, 0.10)   # move the palm (the arm does the work)

Hand types: "dex3" (Unitree Dex3-1, DDS), "inspire" (Inspire RH56, serial or
Modbus TCP), "none".  Left/right always mean the robot's own left/right wrist;
the Dex3 units mounted on the opposite wrists are handled inside sdk_wrapper.
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Any, Dict, List, Optional, Sequence, Union

from ._backend import RobotError, check, sdk, side_of

if TYPE_CHECKING:  # pragma: no cover
    from .arms import Arm

Targets = Union[Sequence[float], Dict[str, float], None]
MAX_REACH_M = 0.55  # palm targets farther than this from the shoulder are refused before moving


class Hand:
    """Common interface.  Subclasses implement the hardware calls."""

    kind = "none"
    joint_names: List[str] = []

    def __init__(self, robot: Any, side: str, arm: "Arm") -> None:
        self._robot = robot          # sdk_wrapper.G1
        self.side = side_of(side)
        self.arm = arm

    # -- the arm, reached through the hand ---------------------------------
    def move_ik(self, x: float, y: float, z: float, **kwargs: Any) -> Dict[str, Any]:
        """Move the palm to (x, y, z) metres in the torso frame (x forward, y left, z up).  See Arm.move_ik."""
        return self.arm.move_ik(x, y, z, **kwargs)

    def move_by(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, **kwargs: Any) -> Dict[str, Any]:
        """Move the palm by (dx, dy, dz) metres in the torso frame.  See Arm.move_by."""
        return self.arm.move_by(dx, dy, dz, **kwargs)

    def position(self) -> tuple:
        """Current palm position (x, y, z) in the torso frame."""
        return self.arm.palm_position()

    # -- high level -----------------------------------------------------------
    def grab_object(self, keyword: str, approach_m: float = 0.08, offset: Sequence[float] = (0.0, 0.0, 0.02),
                    grip_percent: Optional[float] = None, lift_m: float = 0.08, hold_pose: Optional[str] = None,
                    dry_run: bool = False) -> Dict[str, Any]:
        """Find `keyword` with the camera and grasp it with this hand.

        Steps: detect (3D from depth) -> open -> pre-grasp approach_m in front
        of the object -> palm to object + offset -> close (or grip_percent) ->
        lift by lift_m -> optional saved hold pose (e.g. "stable hold").
        dry_run=True only detects and returns the planned palm targets.
        The object must be within arm reach (about 0.25-0.45 m in front of the
        torso); walk closer first if IK says it is out of reach.
        """
        g1 = getattr(self, "_g1", None)
        if g1 is None:
            raise RobotError("grab_object needs the hand to belong to a G1()")
        det = g1.vision.find(keyword)
        if det is None:
            raise RobotError(f"could not see a {keyword!r} with a depth reading")
        target = [float(v) + float(o) for v, o in zip(det.position, offset)]
        pre = [target[0] - float(approach_m), target[1], target[2] + 0.02]
        plan = {"object": det, "pre_grasp": tuple(pre), "grasp": tuple(target), "side": self.side}
        shoulder = (0.0, 0.15 if self.side == "left" else -0.15, 0.10)  # approx. shoulder in the torso frame
        reach = sum((a - b) ** 2 for a, b in zip(target, shoulder)) ** 0.5
        plan["reach_m"] = reach
        if reach > MAX_REACH_M and not dry_run:
            raise RobotError(f"the {keyword} is {reach:.2f} m from the {self.side} shoulder (max ~{MAX_REACH_M:.2f} m): "
                             f"walk about {reach - MAX_REACH_M + 0.05:.2f} m closer first")
        if dry_run:
            return plan
        stage = "open"
        try:
            self.open()
            stage = "pre-grasp"
            self.arm.move_ik(*pre)
            stage = "grasp"
            self.arm.move_ik(*target, tolerance_m=0.02)
            stage = "close"
            closed = self.close() if grip_percent is None else self.grip(grip_percent)
            stage = "lift"
            if lift_m:
                self.arm.move_by(dz=float(lift_m))
            if hold_pose:
                stage = "hold pose"
                g1.saved_poses.go(hold_pose, side=self.side)
        except Exception as exc:
            raise RobotError(f"grab {keyword!r} failed at {stage}: {exc}") from exc
        # Dex3 reports ok=False when a finger stalls on the object: that means it is held.
        plan["holding"] = isinstance(closed, dict) and closed.get("reason") == "collision_or_stall" or self.kind != "dex3"
        plan["ok"] = True
        return plan

    def give(self, forward_m: float = 0.10) -> Dict[str, Any]:
        """Hand an object over: reach forward a bit and open."""
        if forward_m:
            self.arm.move_by(dx=float(forward_m))
        return self.open()

    # -- fingers ------------------------------------------------------------
    def open(self, **kwargs: Any) -> Dict[str, Any]:
        raise RobotError(f"no hand configured on the {self.side} side")

    def close(self, **kwargs: Any) -> Dict[str, Any]:
        raise RobotError(f"no hand configured on the {self.side} side")

    def grip(self, percent: float, **kwargs: Any) -> Dict[str, Any]:
        raise RobotError(f"no hand configured on the {self.side} side")

    def pose(self, targets: Targets = None, **fingers: float) -> Dict[str, Any]:
        raise RobotError(f"no hand configured on the {self.side} side")

    def release(self, **kwargs: Any) -> Dict[str, Any]:
        """Let the fingers go limp (only Dex3 supports this)."""
        raise RobotError(f"{self.kind} hands cannot be released")

    def state(self) -> Optional[Dict[str, Any]]:
        return None

    def tactile(self) -> Any:
        return None

    def positions(self) -> Optional[Dict[str, float]]:
        """Finger joint positions by name, or None if the hand does not answer."""
        st = self.state() or {}
        return st.get("positions") or None

    def _merge(self, targets: Targets, fingers: Dict[str, float], current: List[float]) -> List[float]:
        """A full target list from a list, a {name: value} dict and/or keyword fingers."""
        names = self.joint_names
        out = list(current)
        if targets is not None and not isinstance(targets, dict):
            values = [float(v) for v in targets]
            if len(values) != len(names):
                raise ValueError(f"{self.kind} pose needs {len(names)} values: {', '.join(names)}")
            out = values
        updates = dict(targets) if isinstance(targets, dict) else {}
        updates.update(fingers)
        for name, value in updates.items():
            if name not in names:
                raise ValueError(f"unknown {self.kind} joint {name!r}; use one of {', '.join(names)}")
            out[names.index(name)] = float(value)
        return out

    def __repr__(self) -> str:
        return f"<{type(self).__name__} {self.side}>"


class NoHand(Hand):
    """Placeholder for a wrist without a hand: arm motions still work."""


class Dex3Hand(Hand):
    """Unitree Dex3-1: 7 joints in radians, 9 tactile pads (3x4 taxels each)."""

    kind = "dex3"

    @property
    def joint_names(self) -> List[str]:  # type: ignore[override]
        return list(sdk().HAND_JOINT_NAMES)

    def open(self, duration_s: float = 0.6) -> Dict[str, Any]:
        """Open (thumb kept off its hard stop).  A finger that stalls on an obstacle is released."""
        return check(self._robot.open_dex3_hand(self.side, hold_s=duration_s), "open")

    def close(self, duration_s: float = 0.6) -> Dict[str, Any]:
        """Close; a stalled finger (object in the hand) is released and reported as ok=False."""
        return self._robot.close_dex3_hand(self.side, hold_s=duration_s)

    def grip(self, percent: float, duration_s: float = 0.6) -> Dict[str, Any]:
        return check(self._robot.grip_dex3_hand(self.side, percent, hold_s=duration_s), "grip")

    def pose(self, targets: Targets = None, duration_s: float = 0.6, **fingers: float) -> Dict[str, Any]:
        """Joint targets in radians: a 7-list, a dict, or keywords (thumb_0=..., index_1=...)."""
        current = list((self.positions() or {}).values()) or list(sdk().HAND_SAFE_OPEN[self.side])
        return self._robot.hand_pose(self._merge(targets, fingers, current), hand=self.side, hold_s=duration_s)

    def stream(self, percent: float) -> Dict[str, Any]:
        """One non-blocking grip command -- call it from your own loop (e.g. a joystick at 20 Hz)."""
        return self._robot.write_dex3_grip(self.side, percent)

    def release(self, persistent: bool = False) -> Dict[str, Any]:
        """Zero-gain fingers you can move by hand.  persistent=True keeps them limp until hold()."""
        return self._robot.release_dex3_fingers(self.side, persistent=persistent)

    def hold(self) -> Dict[str, Any]:
        """End a persistent release()."""
        return self._robot.stop_release_dex3_fingers(self.side)

    def state(self) -> Optional[Dict[str, Any]]:
        dex3 = self._robot._dex3_hand(self.side)
        dex3.wait_for_current_positions(timeout_s=1.0)
        snap = dex3.snapshot()
        return snap

    def tactile(self) -> Optional[List[List[float]]]:
        """Pressure values per tactile pad (list of 9 pads), or None."""
        st = self.state()
        return None if st is None else st.get("tactile_pressures")


class InspireHand(Hand):
    """Inspire RH56: 6 DOF, 0..1000 per joint (1000 = open / straight), force sensors per finger."""

    kind = "inspire"

    def __init__(self, robot: Any, side: str, arm: "Arm", transport: Optional[str] = None) -> None:
        super().__init__(robot, side, arm)
        self.transport = transport  # "serial" (default) or "modbus"

    @property
    def joint_names(self) -> List[str]:  # type: ignore[override]
        return list(sdk().INSPIRE_FINGERS)

    def _move(self, targets: Sequence[float], duration_s: float, force: int, action: str) -> Dict[str, Any]:
        return check(self._robot.move_inspire_hand(targets, self.side, duration_s=duration_s, force=force,
                                                   transport=self.transport, action=action), action)

    def open(self, duration_s: float = 1.5, force: int = 300) -> Dict[str, Any]:
        return self._move(sdk().INSPIRE_OPEN, duration_s, force, "open")

    def close(self, duration_s: float = 1.5, force: int = 300) -> Dict[str, Any]:
        """force 0..1000 limits the grip: use ~100-300 for objects."""
        return self._move(sdk().INSPIRE_CLOSE, duration_s, force, "close")

    def grip(self, percent: float, duration_s: float = 1.5, force: int = 300) -> Dict[str, Any]:
        a = min(1.0, max(0.0, float(percent) / 100.0))
        targets = [o + (c - o) * a for o, c in zip(sdk().INSPIRE_OPEN, sdk().INSPIRE_CLOSE)]
        return self._move(targets, duration_s, force, "grip")

    def pose(self, targets: Targets = None, duration_s: float = 1.5, force: int = 300, **fingers: float) -> Dict[str, Any]:
        """Targets 0..1000: a 6-list, a dict, or keywords (little, ring, middle, index, thumb_bend, thumb_rotation)."""
        st = self.state() or {}
        current = st.get("angles") or list(sdk().INSPIRE_OPEN)
        return self._move(self._merge(targets, fingers, current), duration_s, force, "pose")

    def state(self) -> Optional[Dict[str, Any]]:
        st = self._robot.get_inspire_tactile(self.side, transport=self.transport)
        if not st.get("ok"):
            return None
        st["positions"] = dict(zip(st["fingers"], st["angles"]))
        return st

    def tactile(self) -> Optional[Dict[str, int]]:
        """Force per finger (about grams), or None."""
        st = self.state()
        return None if st is None else dict(zip(st["fingers"], st["forces"]))


def make_hand(hand_type: str, robot: Any, side: str, arm: "Arm", hand_iface: Optional[str] = None) -> Hand:
    kind = str(hand_type or "none").strip().lower()
    if kind == "auto":  # Inspire if its USB-RS485 adapter for this side is plugged in, else Dex3
        import os
        port = sdk().INSPIRE_SERIAL_PORTS.get(side_of(side), "")
        kind = "inspire" if (hand_iface == "modbus" or os.path.exists(port)) else "dex3"
    if kind in ("dex3", "dex3-1", "unitree"):
        return Dex3Hand(robot, side, arm)
    if kind in ("inspire", "rh56"):
        return InspireHand(robot, side, arm, transport=hand_iface)
    if kind in ("none", ""):
        return NoHand(robot, side, arm)
    raise ValueError("hand_type must be 'auto', 'dex3', 'inspire' or 'none'")
