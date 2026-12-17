"""The robot calls IWIS uses, on the dashboard's existing sdk_wrapper.G1 instance.

Only methods that exist in sdk_wrapper.py are used:

  joint state     G1.get_joint_positions(joints, max_age_s), G1._upper_body_pose()
  arm motion      G1._arm_sdk_client().write(frame, weight=, waist_kp=, waist_kd=) - the same
                  rt/arm_sdk scheme as G1.interpolate_to_pose (smoothstep, joint speed cap
                  sdk_wrapper._safe_duration, blend-weight ramp), but checking a cancel event
                  every step, so Stop interrupts a move (the arm keeps the last frame).
  kinematics      G1._arm_fk_solver(side).compute_arm(q)  or  sdk_wrapper._fallback_arm_fk
  joint limits    sdk_wrapper.JOINT_LIMITS (hand_pose_navigation) or _FALLBACK_ARM_LIMITS
  Inspire hands   G1.move_inspire_hand(targets, hand, duration_s, force, transport),
                  open_inspire_hand / close_inspire_hand, get_inspire_tactile
  Dex3 hands      G1.open_dex3_hand / close_dex3_hand / hand_pose(targets, hand), get_dex3_hand_sensors
  walking         G1.loco_stop

There is no second robot connection: the adapter wraps the dashboard's robot object.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Any

WAIST_JOINTS = [12, 13, 14]
LEFT_ARM_JOINTS = [15, 16, 17, 18, 19, 20, 21]
RIGHT_ARM_JOINTS = [22, 23, 24, 25, 26, 27, 28]
UPPER_BODY_JOINTS = WAIST_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ARM_JOINTS = {"left": LEFT_ARM_JOINTS, "right": RIGHT_ARM_JOINTS}
INSPIRE_FINGERS = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotation")

REQUIRED_API = {
    "joint state": ("get_joint_positions", "_upper_body_pose"),
    "arm motion": ("_arm_sdk_client", "_upper_body_pose"),
    "inspire": ("move_inspire_hand", "open_inspire_hand", "close_inspire_hand", "get_inspire_tactile"),
    "dex3": ("open_dex3_hand", "close_dex3_hand", "hand_pose", "get_dex3_hand_sensors"),
    "stop": ("loco_stop",),
}


class AdapterError(RuntimeError):
    pass


class Cancelled(RuntimeError):
    pass


def _sdk() -> Any:
    """sdk_wrapper as the dashboard imported it (or its --off-robot stub); None if it cannot be imported.
    Without it there is no FK and no joint limits, so every arm motion is refused."""
    try:
        import sdk_wrapper
    except Exception:
        return None
    return sdk_wrapper


class PhysicalAdapter:
    """Physical robot access for IWIS skills.  Every motion method needs the caller to hold
    the IWIS motion ownership (app.py checks the dashboard's arm_conflict first)."""

    def __init__(self, dash: Any) -> None:
        self.dash = dash
        self.lock = threading.Lock()   # one IWIS motion at a time

    @property
    def robot(self) -> Any:
        return getattr(self.dash, "robot", None)

    # -- availability ------------------------------------------------------------
    def connected(self) -> bool:
        return self.robot is not None and not getattr(self.dash, "offline", False) and not getattr(self.dash, "off_robot", False)

    def missing_api(self, group: str) -> list[str]:
        robot = self.robot
        if robot is None:
            return ["robot connection"]
        return [name for name in REQUIRED_API[group] if not hasattr(robot, name)]

    def hand_type(self) -> str:
        return str((getattr(self.dash, "settings", {}) or {}).get("hand_type", "dex3"))

    def transport(self) -> str | None:
        return (getattr(self.dash, "settings", {}) or {}).get("inspire_transport")

    guard: Any = None   # IwisApp sets it: returns a reason when no robot command may be sent (SIMULATION mode)

    def _require(self, group: str) -> Any:
        reason = self.guard() if self.guard is not None else None
        if reason:
            raise AdapterError(reason)
        if not self.connected():
            raise AdapterError("no physical robot (off-robot / offline)")
        missing = self.missing_api(group)
        if missing:
            raise AdapterError(f"{group}: sdk_wrapper.G1 has no {', '.join(missing)}")
        return self.robot

    # -- state ---------------------------------------------------------------------
    def joints(self, max_age_s: float) -> dict[int, float]:
        robot = self._require("joint state")
        sample = robot.get_joint_positions(UPPER_BODY_JOINTS, max_age_s=max_age_s)
        if sample is None:
            raise AdapterError(f"joint state missing or older than {max_age_s:.2f} s (rt/lowstate)")
        q, _ts = sample
        return {int(j): float(v) for j, v in q.items()}

    def joint_age(self) -> float | None:
        robot = self.robot
        if robot is None or not hasattr(robot, "get_joint_positions"):
            return None
        try:
            sample = robot.get_joint_positions([UPPER_BODY_JOINTS[0]])
        except Exception:
            return None
        return None if sample is None else max(0.0, time.time() - float(sample[1]))

    def tcp(self, side: str, joints: dict[int, float]) -> dict[str, Any] | None:
        """TCP (palm) pose in the robot frame used by sdk_wrapper's IK, from forward kinematics."""
        sdk = _sdk()
        if sdk is None:
            return {"error": "sdk_wrapper not importable: no forward kinematics"}
        q = [joints[j] for j in ARM_JOINTS[side]]
        try:
            if getattr(sdk, "ArmFK", None) is not None and hasattr(self.robot, "_arm_fk_solver"):
                import numpy as np
                m = self.robot._arm_fk_solver(side).compute_arm(np.array(q, dtype=float))
                method = "ArmFK (hand_pose_navigation)"
            elif hasattr(sdk, "_fallback_arm_fk"):
                import numpy as np
                m = sdk._fallback_arm_fk(side, np.array(q, dtype=float))
                method = "sdk_wrapper fallback FK (position-accurate URDF chain)"
            else:
                return None
            m = [[float(m[i][j]) for j in range(4)] for i in range(4)]
        except Exception as exc:
            return {"error": f"{type(exc).__name__}: {exc}"}
        return {"xyz": [round(m[i][3], 5) for i in range(3)], "rotation": [[round(m[i][j], 6) for j in range(3)] for i in range(3)],
                "frame": "robot_base", "method": method}

    def limits(self, side: str) -> list[tuple[float, float]] | None:
        sdk = _sdk()
        if sdk is None:
            return None
        limits = getattr(sdk, "JOINT_LIMITS", {}) or {}
        if side in limits:
            return [tuple(map(float, lim)) for lim in limits[side]]  # type: ignore[misc]
        fallback = getattr(sdk, "_FALLBACK_ARM_LIMITS", {}) or {}
        return [tuple(map(float, lim)) for lim in fallback[side]] if side in fallback else None  # type: ignore[misc]

    def limit_problems(self, target: dict[int, float]) -> list[str]:
        problems = []
        for side, joints in ARM_JOINTS.items():
            limits = self.limits(side)
            if limits is None:
                problems.append(f"no joint limits known for the {side} arm")
                continue
            for joint, (low, high) in zip(joints, limits):
                if joint in target and not (low - 1e-6 <= target[joint] <= high + 1e-6):
                    problems.append(f"joint {joint} target {target[joint]:.3f} rad outside [{low:.3f}, {high:.3f}]")
        return problems

    def hand_state(self, side: str) -> dict[str, Any]:
        robot = self.robot
        kind = self.hand_type()
        try:
            if kind == "inspire":
                self._require("inspire")
                data = robot.get_inspire_tactile(side, transport=self.transport())
                return {"hand_type": "inspire", "ok": bool(data.get("ok")), "angles": data.get("angles"), "forces": data.get("forces"),
                        "errors": data.get("errors"), "error": data.get("error") or data.get("detail")}
            self._require("dex3")
            snap = robot.get_dex3_hand_sensors(side)
            positions = snap.get("positions") or {}
            pressures = snap.get("tactile_pressures") or []
            return {"hand_type": "dex3", "ok": bool(positions), "positions": list(positions.values()),
                    "pressure_sum": float(sum(sum(row) for row in pressures)) if pressures else None,
                    "error": snap.get("error") or snap.get("detail")}
        except Exception as exc:   # also AdapterError: a missing hand API is reported, not fatal for a pose recording
            return {"hand_type": kind, "ok": False, "error": f"{type(exc).__name__}: {exc}"}

    def capture(self, arm: str, max_age_s: float) -> dict[str, Any]:
        """A pose recording: upper-body joints, the TCP of `arm`, the hand state."""
        if arm not in ARM_JOINTS:
            raise ValueError("arm must be left or right")
        joints = self.joints(max_age_s)
        hand = self.hand_state(arm)
        return {"arm": arm, "joints": joints, "tcp": self.tcp(arm, joints), "hand": hand, "source": "robot",
                "hand_type": self.hand_type()}

    # -- motion ----------------------------------------------------------------------
    def move_joints(self, target: dict[int, float], duration_s: float, max_speed: float, cancel: threading.Event,
                    max_age_s: float, tolerance_rad: float = 0.06) -> dict[str, Any]:
        """Smooth, cancellable joint-space move of the upper body over rt/arm_sdk.

        ``target`` holds the moving arm's joints; every other upper-body joint holds its current
        measured value (so the other arm and the waist stay where they are)."""
        robot = self._require("arm motion")
        sdk = _sdk()
        if sdk is None:
            raise AdapterError("sdk_wrapper cannot be imported: no joint limits / speed cap, motion refused")
        if not self.lock.acquire(blocking=False):
            raise AdapterError("another IWIS motion is running")
        try:
            start = self.joints(max_age_s)
            full = {j: float(target.get(j, start[j])) for j in UPPER_BODY_JOINTS}
            problems = self.limit_problems(full)
            if problems:
                raise AdapterError("; ".join(problems))
            safe_duration = getattr(sdk, "_safe_duration", None)
            duration = safe_duration(start, full, duration_s, max_speed) if safe_duration else float(duration_s)
            smooth = getattr(sdk, "_smoothstep", lambda t: t * t * (3.0 - 2.0 * t))
            arm_sdk = robot._arm_sdk_client()
            try:
                start_weight = float(arm_sdk.msg.motor_cmd[29].q)
            except Exception:
                start_weight = 1.0
            waist_kp = {j: 480.0 for j in WAIST_JOINTS}   # the values interpolate_to_pose uses
            waist_kd = {j: 12.0 for j in WAIST_JOINTS}
            steps = max(20, int(duration * 50))
            frame = dict(start)
            for step in range(1, steps + 1):
                if cancel.is_set():
                    return {"ok": False, "cancelled": True, "progress": round((step - 1) / steps, 3), "duration_s": duration,
                            "message": f"stopped at {100 * (step - 1) / steps:.0f}% of the move; the arm holds the last command"}
                s = smooth(step / steps)
                frame = {j: start[j] + (q - start[j]) * s for j, q in full.items()}
                ramp = min(1.0, step / 25.0)
                weight = start_weight + (1.0 - start_weight) * ramp if start_weight < 1.0 else 1.0
                arm_sdk.write(frame, weight=weight, waist_kp=waist_kp, waist_kd=waist_kd)
                time.sleep(duration / steps)
            time.sleep(0.3)
            reached = self.joints(max(max_age_s, 1.0))
            moving = [j for j in UPPER_BODY_JOINTS if j in target]
            error = max((abs(reached[j] - full[j]) for j in moving), default=0.0)
            return {"ok": error <= tolerance_rad, "cancelled": False, "duration_s": round(duration, 2),
                    "max_error_rad": round(error, 4), "tolerance_rad": tolerance_rad,
                    "message": (f"reached (max joint error {error:.3f} rad)" if error <= tolerance_rad
                                else f"commanded, but the arm is {error:.3f} rad from the target (tolerance {tolerance_rad:.3f})")}
        finally:
            self.lock.release()

    def hand_command(self, side: str, action: str, targets: list[float] | None = None, force: int = 300,
                     duration_s: float = 1.2) -> dict[str, Any]:
        """open / close / targets (a recorded hand configuration)."""
        kind = self.hand_type()
        robot = self._require("inspire" if kind == "inspire" else "dex3")
        if kind == "inspire":
            kw = {"duration_s": duration_s, "force": int(force), "transport": self.transport()}
            if action == "open":
                result = robot.open_inspire_hand(side, **kw)
            elif action == "close":
                result = robot.close_inspire_hand(side, **kw)
            else:
                if not targets or len(targets) != 6:
                    raise AdapterError("an Inspire hand configuration has 6 finger values")
                result = robot.move_inspire_hand([int(round(v)) for v in targets], hand=side, **kw)
        else:
            if action == "open":
                result = robot.open_dex3_hand(hand=side)
            elif action == "close":
                result = robot.close_dex3_hand(hand=side)
            else:
                if not targets or len(targets) != 7:
                    raise AdapterError("a Dex3 hand configuration has 7 joint values")
                result = robot.hand_pose([float(v) for v in targets], hand=side)
        ok = bool(result.get("ok", "error" not in result))
        return {"ok": ok, "hand_type": kind, "result": result,
                "message": f"{kind} {side} {action}: " + ("done" if ok else str(result.get("error") or result.get("detail") or result.get("reason")))}

    def stop(self) -> list[str]:
        """Software stop of what IWIS may have started: walking (arm moves stop via the cancel event)."""
        done = []
        robot = self.robot
        if robot is not None and hasattr(robot, "loco_stop") and self.connected():
            try:
                robot.loco_stop()
                done.append("walking")
            except Exception as exc:
                done.append(f"walking stop failed: {exc}")
        return done


def joint_distance(a: dict[Any, float], b: dict[Any, float], joints: list[int]) -> float:
    """Largest absolute joint difference over `joints` (radians)."""
    out = 0.0
    for j in joints:
        qa, qb = a.get(j, a.get(str(j))), b.get(j, b.get(str(j)))
        if qa is None or qb is None:
            return math.inf
        out = max(out, abs(float(qa) - float(qb)))
    return out
