"""Teach-and-replay store: named poses, hand configurations and trajectories.

* A **pose** is recorded from the robot (joint angles of waist + both arms, the TCP pose by
  forward kinematics, the hand state) - never typed in.  Poses recorded in simulation are
  marked ``source = "simulation"`` and can never be released for the physical robot.
* A **hand configuration** is a recorded set of finger targets (e.g. the two-finger precision
  grasp), per hand type.
* A **trajectory** is an ordered list of steps (``pose`` steps and ``hand`` steps).  Only a
  trajectory replays physically, never an ad-hoc interpolation between arbitrary poses:
  interpolation between two saved poses is not assumed to be collision-free; a trajectory is the
  operator's statement that this specific sequence was taught and checked.

Validation status (poses and trajectories):  DRAFT -> READY_FOR_TEST -> VALIDATED, and
INVALIDATED when a calibration frame the item depends on changed since it was taught.
A trajectory can be VALIDATED only after at least one successful physical test run.
"""
from __future__ import annotations

import re
import time
from typing import Any

from .config import CONFIG_DIR, TRAJECTORY_DIR, load_json, save_json

VALIDATION = ("DRAFT", "READY_FOR_TEST", "VALIDATED", "INVALIDATED")
NAME_RE = re.compile(r"^[a-z][a-z0-9_]{1,48}$")

STANDARD_POSES = (
    "home",
    "pick_pregrasp", "pick_grasp", "pick_lift",
    "orient_pins_up",
    "insert_approach", "insert_alignment", "insert_target", "insert_retract",
    "button_approach", "button_contact", "button_retract",
    "extract_approach", "extract_grasp", "extract_lift",
    "place_approach", "place_target", "place_retract",
)
# Which calibration frame each standard pose relates to (its revision is recorded with it).
POSE_FRAME = {
    "pick_pregrasp": "input_tray", "pick_grasp": "input_tray", "pick_lift": "input_tray",
    "insert_approach": "fixture", "insert_alignment": "fixture", "insert_target": "fixture", "insert_retract": "machine",
    "button_approach": "start_button", "button_contact": "start_button", "button_retract": "start_button",
    "extract_approach": "extraction", "extract_grasp": "extraction", "extract_lift": "extraction",
    "place_approach": "output_tray", "place_target": "output_tray", "place_retract": "output_tray",
}

# The Generation 1 skills replay these trajectories.  Created as DRAFT definitions; the poses
# they name must be taught on the robot before they can be released for testing.
DEFAULT_TRAJECTORIES: dict[str, list[dict[str, Any]]] = {
    "home": [{"type": "pose", "pose": "home", "duration_s": 4.0}],
    "pick": [{"type": "pose", "pose": "pick_pregrasp", "duration_s": 4.0}, {"type": "pose", "pose": "pick_grasp", "duration_s": 2.5},
             {"type": "hand", "action": "grasp"}, {"type": "pose", "pose": "pick_lift", "duration_s": 2.5}],
    "orient": [{"type": "pose", "pose": "orient_pins_up", "duration_s": 3.0}],
    "insert": [{"type": "pose", "pose": "insert_approach", "duration_s": 4.0},
               {"type": "pose", "pose": "insert_alignment", "duration_s": 2.5},
               {"type": "pose", "pose": "insert_target", "duration_s": 2.5}],
    "release": [{"type": "hand", "action": "open"}],
    "retract": [{"type": "pose", "pose": "insert_retract", "duration_s": 3.0}],
    "press_button": [{"type": "pose", "pose": "button_approach", "duration_s": 4.0},
                     {"type": "pose", "pose": "button_contact", "duration_s": 2.0},
                     {"type": "pose", "pose": "button_retract", "duration_s": 2.0}],
    "remove": [{"type": "pose", "pose": "extract_approach", "duration_s": 4.0}, {"type": "hand", "action": "open"},
               {"type": "pose", "pose": "extract_grasp", "duration_s": 2.5}, {"type": "hand", "action": "grasp"},
               {"type": "pose", "pose": "extract_lift", "duration_s": 2.5}],
    "place": [{"type": "pose", "pose": "place_approach", "duration_s": 4.0}, {"type": "pose", "pose": "place_target", "duration_s": 2.5},
              {"type": "hand", "action": "open"}, {"type": "pose", "pose": "place_retract", "duration_s": 2.5}],
}
HAND_ACTIONS = ("open", "close", "grasp")   # grasp = the hand configuration selected as grasp type


def _now() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


def check_name(name: str) -> str:
    name = str(name or "").strip()
    if not NAME_RE.match(name):
        raise ValueError("names are lower case letters, digits and _ (2..49 characters, starting with a letter)")
    return name


class PoseStore:
    def __init__(self, poses_path: Any = None, trajectories_path: Any = None) -> None:
        self.poses_path = poses_path or CONFIG_DIR / "poses.json"
        self.trajectories_path = trajectories_path or TRAJECTORY_DIR / "trajectories.json"
        data = load_json(self.poses_path, {}) or {}
        self.poses: dict[str, dict[str, Any]] = data.get("poses") or {}
        self.hand_configs: dict[str, dict[str, Any]] = data.get("hand_configs") or {}
        self.trajectories: dict[str, dict[str, Any]] = (load_json(self.trajectories_path, {}) or {}).get("trajectories") or {}
        created = False
        for name, steps in DEFAULT_TRAJECTORIES.items():
            if name not in self.trajectories:
                self.trajectories[name] = self._new_trajectory(name, steps, arm=None, note="default definition (poses still to teach)")
                created = True
        if created:
            self.save()

    def save(self) -> None:
        save_json(self.poses_path, {"poses": self.poses, "hand_configs": self.hand_configs, "saved": _now()})
        save_json(self.trajectories_path, {"trajectories": self.trajectories, "saved": _now()})

    # -- poses ---------------------------------------------------------------
    def record_pose(self, name: str, record: dict[str, Any], frame_revisions: dict[str, int], note: str = "") -> dict[str, Any]:
        """``record`` from robot_adapter.capture(): arm, joints, tcp, hand, source."""
        name = check_name(name)
        if not record.get("joints"):
            raise ValueError("no joint angles in the recording")
        frame = POSE_FRAME.get(name)
        old = self.poses.get(name)
        pose = {"name": name, "arm": record["arm"], "joints": {str(k): float(v) for k, v in record["joints"].items()},
                "tcp": record.get("tcp"), "hand": record.get("hand"), "source": record.get("source", "robot"),
                "reference_frame": frame, "frame_revision": frame_revisions.get(frame, 0) if frame else None,
                "calibration_revision": frame_revisions.get("_workstation", 0),
                "constraints": (old or {}).get("constraints") or {"max_joint_speed_rad_s": None, "free_move": False},
                "validation": "DRAFT", "recorded": _now(), "timestamp": time.time(), "note": note or (old or {}).get("note", ""),
                "revision": int((old or {}).get("revision", 0)) + 1}
        self.poses[name] = pose
        self._pose_changed(name)
        self.save()
        return pose

    def delete_pose(self, name: str) -> None:
        if name not in self.poses:
            raise ValueError(f"no pose {name!r}")
        del self.poses[name]
        self._pose_changed(name)
        self.save()

    def update_pose(self, name: str, body: dict[str, Any]) -> dict[str, Any]:
        pose = self.poses.get(name)
        if pose is None:
            raise ValueError(f"no pose {name!r}")
        if "note" in body:
            pose["note"] = str(body["note"])[:300]
        constraints = dict(pose.get("constraints") or {})
        if "max_joint_speed_rad_s" in body:
            v = body["max_joint_speed_rad_s"]
            constraints["max_joint_speed_rad_s"] = None if v in (None, "") else max(0.05, min(0.6, float(v)))
        if "free_move" in body:
            constraints["free_move"] = bool(body["free_move"])  # operator: a direct move to this pose is collision-free
        pose["constraints"] = constraints
        if "validation" in body:
            self.set_pose_validation(name, str(body["validation"]))
        self.save()
        return pose

    def set_pose_validation(self, name: str, status: str) -> dict[str, Any]:
        pose = self.poses.get(name)
        if pose is None:
            raise ValueError(f"no pose {name!r}")
        if status not in VALIDATION or status == "INVALIDATED":
            raise ValueError("validation must be DRAFT, READY_FOR_TEST or VALIDATED")
        if status != "DRAFT" and pose.get("source") != "robot":
            raise ValueError(f"{name} was recorded in {pose.get('source')}; only poses recorded on the robot can be released")
        if status == "VALIDATED" and pose["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
            raise ValueError("a pose is READY_FOR_TEST before it can be VALIDATED")
        pose["validation"] = status
        pose["validated"] = _now() if status == "VALIDATED" else None
        self.save()
        return pose

    def _pose_changed(self, name: str) -> None:
        """A re-taught or deleted pose sends every trajectory using it back to DRAFT."""
        for traj in self.trajectories.values():
            if any(s.get("pose") == name for s in traj["steps"]) and traj["validation"] != "DRAFT":
                traj["validation"] = "DRAFT"
                traj["invalid_reason"] = f"pose {name} changed {_now()}"

    # -- hand configurations ----------------------------------------------------
    def record_hand_config(self, name: str, hand_type: str, side: str, targets: list[float], source: str) -> dict[str, Any]:
        name = check_name(name)
        expected = {"inspire": 6, "dex3": 7}.get(hand_type)
        if expected is None:
            raise ValueError("hand type must be inspire or dex3")
        if len(targets) != expected:
            raise ValueError(f"{hand_type} needs {expected} finger values, got {len(targets)}")
        config = {"name": name, "hand_type": hand_type, "side": side, "targets": [float(v) for v in targets],
                  "source": source, "recorded": _now(), "validation": "DRAFT"}
        self.hand_configs[f"{hand_type}:{side}:{name}"] = config
        self.save()
        return config

    def hand_config(self, hand_type: str, side: str, name: str) -> dict[str, Any] | None:
        return self.hand_configs.get(f"{hand_type}:{side}:{name}")

    def delete_hand_config(self, key: str) -> None:
        if key not in self.hand_configs:
            raise ValueError(f"no hand configuration {key!r}")
        del self.hand_configs[key]
        self.save()

    # -- trajectories --------------------------------------------------------------
    @staticmethod
    def _clean_steps(steps: Any) -> list[dict[str, Any]]:
        if not isinstance(steps, list) or not steps:
            raise ValueError("a trajectory needs at least one step")
        out = []
        for step in steps:
            kind = step.get("type")
            if kind == "pose":
                out.append({"type": "pose", "pose": check_name(step.get("pose", "")),
                            "duration_s": max(0.5, min(30.0, float(step.get("duration_s", 3.0))))})
            elif kind == "hand":
                action = str(step.get("action", ""))
                if action not in HAND_ACTIONS:
                    raise ValueError(f"hand step action must be one of {HAND_ACTIONS}")
                out.append({"type": "hand", "action": action})
            else:
                raise ValueError("step type must be pose or hand")
        return out

    def _new_trajectory(self, name: str, steps: list[dict[str, Any]], arm: str | None, note: str) -> dict[str, Any]:
        steps = self._clean_steps(steps)
        frames = sorted({POSE_FRAME[s["pose"]] for s in steps if s["type"] == "pose" and s["pose"] in POSE_FRAME})
        return {"name": name, "arm": arm, "steps": steps, "frames": frames, "frame_revisions": {},
                "validation": "DRAFT", "invalid_reason": "", "note": note, "created": _now(), "updated": _now(),
                "test_runs_ok": 0, "test_runs_failed": 0, "validated": None}

    def save_trajectory(self, name: str, steps: Any, arm: str | None, note: str = "") -> dict[str, Any]:
        name = check_name(name)
        if arm not in (None, "left", "right"):
            raise ValueError("arm must be left or right")
        old = self.trajectories.get(name)
        traj = self._new_trajectory(name, steps, arm, note or (old or {}).get("note", ""))
        if old:
            traj["created"] = old.get("created", traj["created"])
        self.trajectories[name] = traj
        self.save()
        return traj

    def delete_trajectory(self, name: str) -> None:
        if name not in self.trajectories:
            raise ValueError(f"no trajectory {name!r}")
        del self.trajectories[name]
        self.save()

    def trajectory_problems(self, name: str, hand_type: str | None = None) -> list[str]:
        """Why a trajectory cannot be replayed physically (empty: it can, given its validation)."""
        traj = self.trajectories.get(name)
        if traj is None:
            return [f"no trajectory {name}"]
        problems = []
        arms = set()
        for step in traj["steps"]:
            if step["type"] == "pose":
                pose = self.poses.get(step["pose"])
                if pose is None:
                    problems.append(f"pose {step['pose']} not taught")
                    continue
                arms.add(pose["arm"])
                if pose.get("source") != "robot":
                    problems.append(f"pose {step['pose']} was recorded in {pose.get('source')}")
                if pose["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
                    problems.append(f"pose {step['pose']} is {pose['validation']}")
        if len(arms) > 1:
            problems.append(f"poses of different arms ({', '.join(sorted(arms))})")
        if traj["validation"] == "INVALIDATED":
            problems.append(f"invalidated: {traj.get('invalid_reason') or 'calibration changed'}")
        return problems

    def set_trajectory_validation(self, name: str, status: str, frame_revisions: dict[str, int]) -> dict[str, Any]:
        traj = self.trajectories.get(name)
        if traj is None:
            raise ValueError(f"no trajectory {name!r}")
        if status not in VALIDATION or status == "INVALIDATED":
            raise ValueError("validation must be DRAFT, READY_FOR_TEST or VALIDATED")
        if status in ("READY_FOR_TEST", "VALIDATED"):
            problems = [p for p in self.trajectory_problems(name) if not p.startswith("invalidated")]
            if problems:
                raise ValueError(f"{name} cannot be {status}: " + "; ".join(problems))
        if status == "VALIDATED":
            if traj["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
                raise ValueError("a trajectory is READY_FOR_TEST before it can be VALIDATED")
            if int(traj.get("test_runs_ok", 0)) < 1:
                raise ValueError("a trajectory needs at least one successful physical test run before it can be VALIDATED")
        traj["validation"] = status
        traj["invalid_reason"] = ""
        traj["frame_revisions"] = {f: frame_revisions.get(f, 0) for f in traj["frames"]}
        traj["validated"] = _now() if status == "VALIDATED" else None
        traj["updated"] = _now()
        self.save()
        return traj

    def record_test_run(self, name: str, ok: bool) -> None:
        traj = self.trajectories.get(name)
        if traj is None:
            return
        traj["test_runs_ok" if ok else "test_runs_failed"] = int(traj.get("test_runs_ok" if ok else "test_runs_failed", 0)) + 1
        self.save()

    def check_calibration(self, frame_revisions: dict[str, int]) -> list[str]:
        """Invalidates trajectories whose frames changed since they were released.  Returns their names."""
        changed = []
        for traj in self.trajectories.values():
            if traj["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
                continue
            stale = [f for f in traj["frames"] if traj.get("frame_revisions", {}).get(f) != frame_revisions.get(f, 0)]
            if stale:
                traj["validation"] = "INVALIDATED"
                traj["invalid_reason"] = f"calibration of {', '.join(stale)} changed {_now()}"
                changed.append(traj["name"])
        if changed:
            self.save()
        return changed

    # -- status -------------------------------------------------------------------
    def status(self) -> dict[str, Any]:
        poses = []
        for name in list(STANDARD_POSES) + sorted(n for n in self.poses if n not in STANDARD_POSES):
            pose = self.poses.get(name)
            if pose is None:
                poses.append({"name": name, "taught": False, "standard": True, "reference_frame": POSE_FRAME.get(name)})
            else:
                poses.append({**{k: v for k, v in pose.items() if k != "joints"}, "taught": True, "standard": name in STANDARD_POSES,
                              "joint_count": len(pose.get("joints") or {})})
        trajectories = [{**t, "problems": self.trajectory_problems(t["name"])} for t in self.trajectories.values()]
        return {"poses": poses, "hand_configs": list(self.hand_configs.values()), "trajectories": trajectories,
                "standard_poses": list(STANDARD_POSES)}
