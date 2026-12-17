"""Arms: IK in the torso frame, joint moves, saved poses, built-in gestures.

Frame: torso frame of the G1, x forward, y LEFT, z up, metres.  The same for
both arms (sdk_wrapper mirrors y internally for the right arm; this module
undoes that, so +y is always the robot's left).

    g1.right_arm.move_ik(0.30, -0.20, 0.10)    # palm to an absolute point
    g1.right_arm.move_by(dz=0.05)              # palm 5 cm up
    g1.right_arm.palm_position()
    g1.right_arm.joints()                      # {"shoulder_pitch": q, ...}
    g1.right_arm.move_joints(elbow=0.8)        # radians, other joints stay
    g1.arms.release() / g1.arms.engage()       # hand arm control back to / take it from the robot
    g1.arms.clap()                             # built-in gestures
    g1.saved_poses.stable_hold()               # saved joint poses by name
"""
from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from typing import Any, Dict, List, Optional

from ._backend import G1_DIR, RobotError, check, sdk, side_of

ARM_JOINT_NAMES = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
MAX_IK_STEP_M = 0.15  # sdk_wrapper.ik_move_ee clamps one step to this


class Arm:
    def __init__(self, robot: Any, side: str) -> None:
        self._robot = robot
        self.side = side_of(side)

    @property
    def joint_ids(self) -> List[int]:
        s = sdk()
        return list(s.RIGHT_ARM_JOINTS if self.side == "right" else s.LEFT_ARM_JOINTS)

    # -- reading ------------------------------------------------------------
    def joints(self) -> Dict[str, float]:
        """Current joint angles (rad) by name."""
        pose = self._robot._upper_body_pose()
        return {name: pose[j] for name, j in zip(ARM_JOINT_NAMES, self.joint_ids)}

    def palm_position(self) -> tuple:
        """Palm (x, y, z) in the torso frame (forward kinematics of the measured joints)."""
        return self._robot.current_palm_xyz(self.side)

    # -- moving -------------------------------------------------------------
    def move_joints(self, targets: Optional[Dict[str, float]] = None, duration_s: float = 2.0,
                    max_speed: float = 0.6, **joints: float) -> Dict[str, Any]:
        """Move named joints (radians) smoothly; joints not given keep their position.

        g1.right_arm.move_joints(elbow=0.9, shoulder_pitch=-0.3)
        """
        wanted = dict(targets or {})
        wanted.update(joints)
        pose = self._robot._upper_body_pose()
        for name, value in wanted.items():
            if name not in ARM_JOINT_NAMES:
                raise ValueError(f"unknown arm joint {name!r}; use one of {', '.join(ARM_JOINT_NAMES)}")
            jid = self.joint_ids[ARM_JOINT_NAMES.index(name)]
            pose[jid] = self._robot._clamp_joint_target(jid, float(value))
        return self._robot.interpolate_to_pose(pose, duration_s=duration_s, max_joint_speed=max_speed)

    def move_by(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, keep_orientation: bool = False,
                speed: float = 0.35) -> Dict[str, Any]:
        """Move the palm by (dx, dy, dz) metres in the torso frame (+y = robot's left), max 15 cm per axis."""
        sdk_dy = dy if self.side == "left" else -dy  # sdk_wrapper: +dy = outward for both arms
        result = self._robot.ik_move_ee(self.side, pose_increment=[dx, sdk_dy, dz, 0.0, 0.0, 0.0],
                                        position_only=not keep_orientation, max_speed=speed)
        return check(result, f"{self.side} arm IK")

    def move_ik(self, x: float, y: float, z: float, tolerance_m: float = 0.015, max_steps: int = 8,
                keep_orientation: bool = False, speed: float = 0.35) -> Dict[str, Any]:
        """Move the palm to (x, y, z) in the torso frame.

        Runs IK steps (each <= 15 cm, joints rate-limited) until the palm is
        within tolerance_m.  Raises RobotError if IK fails or the point is not
        reached (usually: out of reach -- walk closer).
        """
        target = (float(x), float(y), float(z))
        last = None
        for _ in range(max(1, int(max_steps))):
            cur = self.palm_position()
            err = [t - c for t, c in zip(target, cur)]
            dist = math.sqrt(sum(e * e for e in err))
            if dist <= tolerance_m:
                return {"ok": True, "side": self.side, "palm": cur, "error_m": dist}
            scale = min(1.0, MAX_IK_STEP_M / max(abs(e) for e in err))
            last = self.move_by(*(e * scale for e in err), keep_orientation=keep_orientation, speed=speed)
            if last.get("steps", 1) == 0:
                break
        cur = self.palm_position()
        dist = math.dist(cur, target)
        if dist <= tolerance_m * 2:
            return {"ok": True, "side": self.side, "palm": cur, "error_m": dist}
        raise RobotError(f"{self.side} palm stopped {dist * 100:.1f} cm from {target} (out of reach?); last IK: {last}")


class Arms:
    """Both arms together: arm control ownership and the robot's built-in gestures."""

    def __init__(self, robot: Any, left: Arm, right: Arm) -> None:
        self._robot = robot
        self.left, self.right = left, right

    def release(self, duration_s: float = 3.0) -> Dict[str, Any]:
        """Fade our arm control out: the robot's own controller takes the arms back (arms drop to its default)."""
        return self._robot.release_arms(duration_s=duration_s)

    def engage(self, duration_s: float = 1.0) -> Dict[str, Any]:
        """Take arm control at the current pose (before your own joint/IK moves after release())."""
        return self._robot.engage_arms(duration_s=duration_s)

    def action(self, name: str) -> int:
        """A built-in gesture by name: see actions()."""
        return check(self._robot.execute_arm_action(name), f"arm action {name!r}")

    @staticmethod
    def actions() -> List[str]:
        return sorted(sdk().HL_ARM_ACTIONS)

    def clap(self):
        return self.action("clap")

    def wave(self):
        return self.action("high wave")

    def face_wave(self):
        return self.action("face wave")

    def shake_hand(self):
        return check(self._robot.shake_hand(), "shake hand")

    def hug(self):
        return check(self._robot.hug(), "hug")

    def heart(self):
        return self.action("heart")

    def high_five(self):
        return self.action("high five")

    def hands_up(self):
        return self.action("hands up")

    def stop_action(self):
        return self.action("release arm")


def _key(name: str) -> str:
    """'stable hold' / 'Stable-Hold' -> 'stable_hold' (attribute style)."""
    return re.sub(r"[^0-9a-z]+", "_", str(name).strip().lower()).strip("_")


class SavedPoses:
    """Named upper-body joint poses, callable as attributes.

        g1.saved_poses.names()          # what is there
        g1.saved_poses.stable_hold()    # move there (arms only, smooth, speed limited)
        g1.saved_poses.save("my pose")  # store the current arm pose
        g1.saved_poses.go("my pose")

    Sources (later ones win on equal names):
      * ../WBC/saved_ik_pose_cli_v3_poses.json  (poses saved with the WBC IK tool, e.g. "stable hold")
      * EF_POSES_FILE (default ~/.config/ef_unitree_lib/poses.json): poses saved with save()
    """

    WBC_FILE = G1_DIR / "WBC" / "saved_ik_pose_cli_v3_poses.json"

    def __init__(self, robot: Any, path: Optional[str] = None) -> None:
        self._robot = robot
        self.path = Path(path or os.environ.get("EF_POSES_FILE") or Path.home() / ".config" / "ef_unitree_lib" / "poses.json")

    # -- storage ------------------------------------------------------------
    def _load(self) -> Dict[str, Dict[str, Any]]:
        poses: Dict[str, Dict[str, Any]] = {}
        try:
            for p in json.loads(self.WBC_FILE.read_text(encoding="utf-8")).get("poses", []):
                poses[_key(p["name"])] = {"name": p["name"], "joints": {int(j): float(q) for j, q in p["arm_joints"].items()}}
        except (OSError, ValueError, KeyError):
            pass
        try:
            for name, joints in json.loads(self.path.read_text(encoding="utf-8")).items():
                poses[_key(name)] = {"name": name, "joints": {int(j): float(q) for j, q in joints.items()}}
        except (OSError, ValueError):
            pass
        return poses

    def names(self) -> List[str]:
        return sorted(self._load())

    def get(self, name: str) -> Dict[int, float]:
        poses = self._load()
        key = _key(name)
        if key not in poses:
            raise KeyError(f"no saved pose {name!r}; known: {', '.join(sorted(poses)) or 'none'}")
        return dict(poses[key]["joints"])

    def save(self, name: str, include_waist: bool = False) -> Dict[int, float]:
        """Store the current arm joints (and optionally the waist) under name."""
        s = sdk()
        current = self._robot._upper_body_pose()
        ids = s.LEFT_ARM_JOINTS + s.RIGHT_ARM_JOINTS + (s.WAIST_JOINTS if include_waist else [])
        pose = {j: float(current[j]) for j in ids}
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            data = {}
        data[str(name)] = {str(j): q for j, q in pose.items()}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(data, indent=2), encoding="utf-8")
        return pose

    def delete(self, name: str) -> bool:
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return False
        hit = [k for k in data if _key(k) == _key(name)]
        for k in hit:
            del data[k]
        self.path.write_text(json.dumps(data, indent=2), encoding="utf-8")
        return bool(hit)

    # -- moving -------------------------------------------------------------
    def go(self, name: str, duration_s: float = 3.0, side: str = "both", max_speed: float = 0.6) -> Dict[str, Any]:
        """Move to a saved pose.  side="left"/"right" moves only that arm."""
        s = sdk()
        pose = self.get(name)
        if side != "both":
            keep = s.LEFT_ARM_JOINTS if side_of(side) == "left" else s.RIGHT_ARM_JOINTS
            pose = {j: q for j, q in pose.items() if j in keep}
        target = self._robot._upper_body_pose()
        target.update({j: self._robot._clamp_joint_target(j, q) for j, q in pose.items()})
        return self._robot.interpolate_to_pose(target, duration_s=duration_s, max_joint_speed=max_speed)

    def __getattr__(self, name: str):
        if name.startswith("_"):
            raise AttributeError(name)
        if _key(name) not in self._load():
            raise AttributeError(f"no saved pose {name!r}; known: {', '.join(self.names()) or 'none'}")
        return lambda duration_s=3.0, side="both", **kw: self.go(name, duration_s=duration_s, side=side, **kw)

    def __dir__(self):  # tab completion in Jupyter
        return list(super().__dir__()) + self.names()

    def __repr__(self) -> str:
        return f"<SavedPoses {', '.join(self.names())}>"
