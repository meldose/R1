"""Skill registry, atomic and composite skills.

Every skill has: a unique name, a description, typed parameters, required capabilities,
preconditions, a process state, a timeout, a simulated and (where the repository allows it)
a physical implementation, a postcondition verification, and a structured result.

Implementation status is reported per target and kept apart from availability:

  status_sim       SIMULATION_ONLY when a simulated implementation exists, else NOT_IMPLEMENTED
  status_physical  NOT_IMPLEMENTED / REQUIRES_CALIBRATION / READY_FOR_TEST / VALIDATED
                   (from the trajectory, pose, calibration and interface data it depends on)
  available        whether it can run *now* (mode, robot connection, ownership, ...)

Outcomes: success | failed | unverified | refused | cancelled | timeout | error.
``unverified`` = the motion ran but its effect could not be confirmed by a sensor or an
interface; it is never counted as a success and stops a composite.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Callable

from .machine import MachineError
from .robot_adapter import ARM_JOINTS, AdapterError, joint_distance
from .state import (HANDS, HELD, PHYSICALLY_EXECUTABLE, ComponentState, MachineState, OperatingMode, ProcessState,
                    SkillStatus, SlotState)
from .tasks import Cancelled, TimedOut

C, M, P, S = ComponentState, MachineState, ProcessState, SlotState

OUTCOMES = ("success", "failed", "unverified", "refused", "cancelled", "timeout", "error")


@dataclass
class SkillResult:
    skill: str
    outcome: str
    message: str
    data: dict[str, Any] = field(default_factory=dict)
    verification: dict[str, Any] = field(default_factory=dict)
    fault: bool = False            # the physical state may be unsafe / unknown: the process goes to FAULT
    started: float = 0.0
    ended: float = 0.0
    target: str = "simulation"
    steps: list[dict[str, Any]] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return self.outcome == "success"

    @property
    def duration(self) -> float:
        return max(0.0, self.ended - self.started) if self.ended else 0.0

    def to_dict(self) -> dict[str, Any]:
        return {"skill": self.skill, "outcome": self.outcome, "ok": self.ok, "message": self.message, "data": self.data,
                "verification": self.verification, "fault": self.fault, "duration_s": round(self.duration, 2),
                "target": self.target, "steps": self.steps, "started": self.started, "ended": self.ended}

    def line(self) -> str:
        sim = " (simulated)" if self.target == "simulation" else ""
        return f"{self.skill}: {self.outcome}{sim} - {self.message}"


class StepFailed(Exception):
    def __init__(self, result: SkillResult) -> None:
        super().__init__(result.message)
        self.result = result


class SkillRefused(Exception):
    """Raised by an implementation for a condition found during execution (e.g. a missing
    connector seen at the slot); the skill ends with ``failed`` without a fault."""


def _fail(skill: str, message: str, fault: bool = False, **data: Any) -> SkillResult:
    return SkillResult(skill, "failed", message, data=data, fault=fault)


@dataclass
class SkillSpec:
    name: str
    description: str
    kind: str                                   # read | control | motion | perception | composite | hand
    params: dict[str, dict[str, Any]] = field(default_factory=dict)
    required: tuple[str, ...] = ()
    capabilities: tuple[str, ...] = ()
    process_state: ProcessState | None = None
    timeout_s: float | None = 60.0
    modes: tuple[OperatingMode, ...] = (OperatingMode.SIMULATION, OperatingMode.STEP)
    sim: Callable[..., SkillResult] | None = None
    physical: Callable[..., SkillResult] | None = None
    preconditions: Callable[..., list[str]] | None = None
    status_physical: Callable[[Any], tuple[SkillStatus, str]] | None = None
    trajectory: str | None = None
    generation: int = 1
    moves: bool = False                         # commands robot motion (physical target)
    chat: bool = True                           # offered to the chat

    @property
    def composite(self) -> bool:
        return self.kind == "composite"

    def status_sim(self) -> SkillStatus:
        return SkillStatus.SIMULATION_ONLY if self.sim is not None else SkillStatus.NOT_IMPLEMENTED

    def physical_status(self, app: Any) -> tuple[SkillStatus, str]:
        if self.kind in ("read", "control"):
            return SkillStatus.READY_FOR_TEST, "no robot motion"
        if self.physical is None:
            return SkillStatus.NOT_IMPLEMENTED, self.not_implemented_reason
        if self.status_physical is not None:
            return self.status_physical(app)
        return SkillStatus.READY_FOR_TEST, ""

    not_implemented_reason: str = "no physical implementation"

    def schema(self) -> dict[str, Any]:
        return {"type": "object", "properties": self.params, "required": list(self.required)}

    def validate(self, params: dict[str, Any] | None) -> dict[str, Any]:
        params = dict(params or {})
        unknown = [k for k in params if k not in self.params]
        if unknown:
            raise ValueError(f"{self.name}: unknown parameter(s) {', '.join(unknown)}")
        out: dict[str, Any] = {}
        for key, spec in self.params.items():
            if key not in params or params[key] in (None, ""):
                if key in self.required:
                    raise ValueError(f"{self.name}: parameter {key} is required")
                continue
            value = params[key]
            kind = spec.get("type")
            try:
                if kind == "integer":
                    if isinstance(value, bool) or (isinstance(value, float) and not value.is_integer()):
                        raise ValueError
                    value = int(str(value).strip())
                elif kind == "number":
                    value = float(value)
                elif kind == "boolean":
                    if isinstance(value, str):
                        value = value.strip().lower() in ("1", "true", "yes", "ja", "on")
                    value = bool(value)
                else:
                    value = str(value).strip()
            except (TypeError, ValueError):
                raise ValueError(f"{self.name}: {key} must be {kind}") from None
            if "enum" in spec and value not in spec["enum"]:
                raise ValueError(f"{self.name}: {key} must be one of {', '.join(map(str, spec['enum']))}")
            if "minimum" in spec and value < spec["minimum"]:
                raise ValueError(f"{self.name}: {key} must be >= {spec['minimum']}")
            if "maximum" in spec and value > spec["maximum"]:
                raise ValueError(f"{self.name}: {key} must be <= {spec['maximum']}")
            out[key] = value
        return out

    def describe(self, app: Any) -> dict[str, Any]:
        status, reason = self.physical_status(app)
        return {"name": self.name, "description": self.description, "kind": self.kind, "params": self.params,
                "required": list(self.required), "capabilities": list(self.capabilities),
                "process_state": self.process_state.value if self.process_state else None,
                "timeout_s": self.timeout_s, "modes": [m.value for m in self.modes], "generation": self.generation,
                "status_sim": self.status_sim().value, "status_physical": status.value, "status_physical_reason": reason,
                "trajectory": self.trajectory, "moves": self.moves}


# ---------------------------------------------------------------------------
# Context passed to implementations
# ---------------------------------------------------------------------------

class SkillContext:
    def __init__(self, app: Any, domain: Any, target: str, control: Any, requester: str, task_id: str) -> None:
        self.app, self.domain, self.target, self.control = app, domain, target, control
        self.requester, self.task_id = requester, task_id
        self.state = domain.state
        self.trays = domain.trays
        self.parents: list[str] = []
        self._deadlines: list[float] = []

    @property
    def simulated(self) -> bool:
        return self.target == "simulation"

    @property
    def world(self) -> Any:
        return self.app.world

    @property
    def machine(self) -> Any:
        return self.domain.machine()

    def check(self) -> None:
        self.control.check()
        if self._deadlines and time.monotonic() > self._deadlines[-1]:
            raise TimedOut("step timeout exceeded")

    def sleep(self, seconds: float) -> None:
        """Simulated motion time (scaled)."""
        if not self.world.sleep(seconds, self.control.cancel):
            raise Cancelled(self.control.cancel_reason or "cancelled")
        self.check()

    def scaled(self, seconds: float) -> float:
        return float(seconds) * (float(self.app.settings["sim_time_scale"]) if self.simulated else 1.0)

    def step(self, name: str, **params: Any) -> SkillResult:
        """One step of a composite: honour pause / stop, run, stop the composite on anything but success."""
        self.control.checkpoint(on_pause=self.app._on_pause, on_resume=self.app._on_resume)
        result = self.app.run_skill(self, name, params)
        if not result.ok:
            raise StepFailed(result)
        return result

    def refresh_machine(self) -> dict[str, Any]:
        return self.app.refresh_machine(self.domain)


# ---------------------------------------------------------------------------
# Common parameter specs
# ---------------------------------------------------------------------------

HAND = {"type": "string", "enum": list(HANDS), "description": "the robot's own left or right hand (default: the configured hand)"}
SLOT = {"type": "integer", "minimum": 1, "maximum": 40, "description": "tray position 1..40 (default: the next one)"}
SIDE = {"type": "string", "enum": ["input", "output"], "description": "input (left, untested) or output (right, tested) tray"}
GRASP_TYPES = ["pinch_two_finger", "power"]


def _hand(ctx: SkillContext, hand: str | None) -> str:
    return hand or ctx.app.settings["default_hand"]


def _holding(ctx: SkillContext, hand: str) -> Any:
    return ctx.state.holding(hand)


def _held_component(ctx: SkillContext, hand: str) -> Any:
    held = _holding(ctx, hand)
    if held in (None, "UNKNOWN"):
        return None
    return ctx.state.components.get(held)


# ---------------------------------------------------------------------------
# Physical helpers: trajectory replay and hand configuration
# ---------------------------------------------------------------------------

def trajectory_status(name: str, extra: Callable[[Any], list[str]] | None = None) -> Callable[[Any], tuple[SkillStatus, str]]:
    def status(app: Any) -> tuple[SkillStatus, str]:
        problems = app.poses.trajectory_problems(name)
        if extra is not None:
            problems += extra(app)
        traj = app.poses.trajectories.get(name) or {}
        if problems:
            return SkillStatus.REQUIRES_CALIBRATION, f"trajectory {name}: " + "; ".join(problems)
        if traj.get("validation") == "VALIDATED":
            return SkillStatus.VALIDATED, f"trajectory {name} validated"
        if traj.get("validation") == "READY_FOR_TEST":
            return SkillStatus.READY_FOR_TEST, f"trajectory {name} released for supervised tests"
        return SkillStatus.REQUIRES_CALIBRATION, f"trajectory {name} is {traj.get('validation', 'missing')} (release it after teaching)"
    return status


def _grasp_config(app: Any, hand: str) -> tuple[str, list[float] | None, str]:
    """(action, targets, label) for the hand's selected grasp type."""
    kind = app.adapter.hand_type() if app.adapter else "inspire"
    grasp = app.domain_for("physical").state.hands[hand].get("grasp_type") or "pinch_two_finger"
    if grasp == "power":
        return "close", None, "power grasp (built-in close)"
    config = app.poses.hand_config(kind, hand, grasp)
    if config is None:
        raise AdapterError(f"no recorded {kind} hand configuration {grasp!r} for the {hand} hand (Teach & replay)")
    return "targets", config["targets"], f"hand configuration {grasp}"


def replay(ctx: SkillContext, traj_name: str, hand: str) -> dict[str, Any]:
    """Replays a released trajectory on the robot.  Returns {"ok", "message", "steps": [...]}.
    Refuses before any motion if the arm is not at a defined start (no blind first move)."""
    app = ctx.app
    traj = app.poses.trajectories.get(traj_name)
    problems = app.poses.trajectory_problems(traj_name)
    if traj is None or problems:
        raise AdapterError(f"trajectory {traj_name} cannot be replayed: " + "; ".join(problems or ["missing"]))
    if traj["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
        raise AdapterError(f"trajectory {traj_name} is {traj['validation']}")
    stale = [f for f in traj["frames"] if traj.get("frame_revisions", {}).get(f) != app.calibration.frame_revision(f)]
    if stale:
        raise AdapterError(f"calibration of {', '.join(stale)} changed since {traj_name} was released")
    pose_steps = [s for s in traj["steps"] if s["type"] == "pose"]
    arm = app.poses.poses[pose_steps[0]["pose"]]["arm"] if pose_steps else hand
    if arm != hand:
        raise AdapterError(f"trajectory {traj_name} was taught with the {arm} arm, not the {hand} arm")
    max_age = float(app.settings["sensor_max_age_s"])
    tol = float(app.settings["pose_start_tolerance_rad"])
    if pose_steps:
        current = app.adapter.joints(max_age)
        first = app.poses.poses[pose_steps[0]["pose"]]
        start_name = traj.get("start_pose")
        near_first = joint_distance(current, {int(k): v for k, v in first["joints"].items()}, ARM_JOINTS[arm]) <= tol
        near_start = False
        if start_name and start_name in app.poses.poses:
            start = app.poses.poses[start_name]
            near_start = joint_distance(current, {int(k): v for k, v in start["joints"].items()}, ARM_JOINTS[arm]) <= tol
        if not (near_first or near_start or (first.get("constraints") or {}).get("free_move")):
            raise AdapterError(f"the {arm} arm is not at the start of {traj_name} (within {tol:.2f} rad of "
                               f"{pose_steps[0]['pose']}" + (f" or {start_name}" if start_name else "")
                               + "); move it there first - interpolation from an arbitrary pose is not assumed collision-free")
    done = []
    for index, step in enumerate(traj["steps"]):
        ctx.check()
        if step["type"] == "pose":
            pose = app.poses.poses[step["pose"]]
            target = {int(j): float(q) for j, q in pose["joints"].items() if int(j) in ARM_JOINTS[arm]}
            speed = (pose.get("constraints") or {}).get("max_joint_speed_rad_s") or float(app.settings["joint_speed_rad_s"])
            ctx.control.extend(step["duration_s"] * 4 + 30)
            moved = app.adapter.move_joints(target, step["duration_s"], speed, ctx.control.cancel, max_age)
            done.append({"step": index + 1, "pose": step["pose"], **moved})
            if moved.get("cancelled"):
                raise Cancelled(moved["message"])
            if not moved["ok"]:
                return {"ok": False, "message": f"{traj_name} step {index + 1} ({step['pose']}): {moved['message']}", "steps": done}
        else:
            if step["action"] == "grasp":
                action, targets, label = _grasp_config(app, hand)
            else:
                action, targets, label = step["action"], None, step["action"]
            out = app.adapter.hand_command(hand, action, targets)
            ctx.state.set_hand_command(hand, label)
            done.append({"step": index + 1, "hand": label, "ok": out["ok"], "message": out["message"]})
            if not out["ok"]:
                return {"ok": False, "message": f"{traj_name} step {index + 1}: {out['message']}", "steps": done}
    return {"ok": True, "message": f"{traj_name}: {len(done)} step(s) executed", "steps": done}


def physical_grasp_check(app: Any, hand: str) -> tuple[bool | None, str, dict[str, Any]]:
    """(held?, why, sensor data) from the hand sensors and the calibrated thresholds.
    None: cannot be decided (thresholds not calibrated or sensor unavailable)."""
    data = app.adapter.hand_state(hand)
    if not data.get("ok"):
        return None, f"hand sensors unavailable: {data.get('error')}", data
    if data["hand_type"] == "inspire":
        min_force, min_gap = app.calibration.param("grasp_min_force"), app.calibration.param("grasp_min_angle_gap")
        if min_force is None or min_gap is None:
            return None, "grasp thresholds grasp_min_force / grasp_min_angle_gap are not calibrated", data
        forces, angles = data.get("forces") or [0] * 6, data.get("angles") or [1000] * 6
        thumb, index = forces[4], forces[3]
        # The closed target of a pinch is the recorded configuration; fingers that stopped well above
        # it plus force on thumb and index mean something is between them.
        action, targets, _label = _grasp_config(app, hand)
        closed = targets or [0, 0, 0, 0, 0, 1000]
        gap = min(angles[3] - closed[3], angles[4] - closed[4])
        held = thumb >= min_force and index >= min_force and gap >= min_gap
        return held, f"thumb force {thumb}, index force {index}, finger gap {gap} (thresholds {min_force:.0f} / {min_gap:.0f})", data
    min_pressure = app.calibration.param("dex3_grasp_min_pressure")
    if min_pressure is None:
        return None, "dex3_grasp_min_pressure is not calibrated", data
    total = data.get("pressure_sum")
    if total is None:
        return None, "no Dex3 tactile data", data
    return total >= min_pressure, f"tactile pressure sum {total:.0f} (threshold {min_pressure:.0f})", data


# ---------------------------------------------------------------------------
# Preconditions
# ---------------------------------------------------------------------------

def pre_hand_empty(ctx: SkillContext, hand: str) -> list[str]:
    held = _holding(ctx, hand)
    if held == "UNKNOWN":
        return [f"the {hand} hand occupancy is UNKNOWN (verify it first)"]
    if held is not None:
        return [f"the {hand} hand already holds {held}"]
    return []


def pre_holding(ctx: SkillContext, hand: str, *states: ComponentState) -> list[str]:
    held = _holding(ctx, hand)
    if held == "UNKNOWN":
        return [f"the {hand} hand occupancy is UNKNOWN (verify it first)"]
    if held is None:
        return [f"the {hand} hand holds no connector"]
    rec = ctx.state.hands[hand]
    if not rec["holding_verified"]:
        return [f"the grasp of the {hand} hand is not verified"]
    comp = ctx.state.components.get(held)
    if comp is None:
        return [f"unknown component {held}"]
    if states and comp.state not in states:
        return [f"component {comp.id} is {comp.state.value}, expected {' or '.join(s.value for s in states)}"]
    return []


def pre_machine(ctx: SkillContext, *states: MachineState) -> list[str]:
    status = ctx.refresh_machine()
    state = ctx.state.machine
    if status.get("error"):
        return [f"machine interface: {status['error']}"]
    if state not in states:
        return [f"machine is {state.value} ({ctx.state.machine_source}), needs {' or '.join(s.value for s in states)}"]
    return []


def resolve_input_slot(ctx: SkillContext, slot: int | None) -> int:
    tray = ctx.trays["input"]
    if not ctx.simulated:
        fixed = int(ctx.app.settings["fixed_input_slot"])
        if slot is not None and int(slot) != fixed:
            raise SkillRefused(f"Generation 1: physically only the taught input position {fixed} is used "
                               "(slot-specific targets need the Generation 2 tray calibration)")
        return fixed
    if slot is not None:
        return int(slot)
    fixed = tray.slot(ctx.app.settings["fixed_input_slot"])
    if fixed.state == S.OCCUPIED:
        return fixed.index
    nxt = tray.next_input()
    if nxt is None:
        raise SkillRefused("no OCCUPIED input slot left")
    return nxt.index


def resolve_output_slot(ctx: SkillContext, slot: int | None) -> int:
    tray = ctx.trays["output"]
    if not ctx.simulated:
        fixed = int(ctx.app.settings["fixed_output_slot"])
        if slot is not None and int(slot) != fixed:
            raise SkillRefused(f"Generation 1: physically only the taught output position {fixed} is used")
        return fixed
    if slot is not None:
        return int(slot)
    fixed = tray.slot(ctx.app.settings["fixed_output_slot"])
    if fixed.state == S.EMPTY:
        return fixed.index
    nxt = tray.next_output()
    if nxt is None:
        raise SkillRefused("the output tray has no EMPTY slot")
    return nxt.index


# ---------------------------------------------------------------------------
# Atomic skills: read / control
# ---------------------------------------------------------------------------

def sk_get_status(ctx: SkillContext) -> SkillResult:
    snap = ctx.app.status(brief=True)
    st = snap["state"]
    hands = ", ".join(f"{h}: {('empty' if r['holding'] is None else r['holding'])}{'' if r['holding_verified'] or r['holding'] is None else ' (unverified)'}"
                      for h, r in st["hands"].items())
    msg = (f"mode {st['mode']}, process {st['process']}" + (f" ({st['active_skill']})" if st["active_skill"] else "")
           + f", machine {st['machine']['state']}, hands {hands}, input occupied {snap['trays']['input']['counts']['OCCUPIED']}"
           + f", output occupied {snap['trays']['output']['counts']['OCCUPIED']}"
           + (f", faults: {'; '.join(f['message'] for f in st['faults'])}" if st["faults"] else "")
           + (f", unknown: {', '.join(st['unknowns'])}" if st["unknowns"] else ""))
    return SkillResult("iwis_get_status", "success", msg, data=snap)


def sk_list_skills(ctx: SkillContext) -> SkillResult:
    rows = [s.describe(ctx.app) for s in ctx.app.registry.values()]
    lines = [f"{r['name']}: simulation {r['status_sim']}, physical {r['status_physical']}" for r in rows
             if r["kind"] not in ("read", "control")]
    return SkillResult("iwis_list_skills", "success", "; ".join(lines), data={"skills": rows})


def sk_machine_state(ctx: SkillContext) -> SkillResult:
    status = ctx.refresh_machine()
    st = ctx.state
    msg = (f"machine {st.machine.value} (source {st.machine_source}{', not validated' if not status.get('validated') else ''})"
           + (f", last result {st.machine_result}" if st.machine_result else "")
           + (f", conditions {status.get('conditions')}" if status.get("conditions") else "")
           + (f", {status.get('error')}" if status.get("error") else ""))
    return SkillResult("iwis_get_machine_state", "success", msg, data=status)


def sk_calibration_status(ctx: SkillContext) -> SkillResult:
    cal = ctx.app.calibration.status()
    poses = ctx.app.poses.status()
    taught = [p["name"] for p in poses["poses"] if p.get("taught")]
    missing_poses = [p["name"] for p in poses["poses"] if p.get("standard") and not p.get("taught")]
    released = [t["name"] for t in poses["trajectories"] if t["validation"] in ("READY_FOR_TEST", "VALIDATED")]
    msg = (f"workstation revision {cal['revision']}; frames missing: {', '.join(cal['missing_frames']) or 'none'}; "
           f"{len(cal['missing_params'])} parameter(s) uncalibrated; poses taught: {len(taught)}, missing: {len(missing_poses)}; "
           f"released trajectories: {', '.join(released) or 'none'}")
    return SkillResult("iwis_get_calibration_status", "success", msg,
                       data={"calibration": cal, "missing_poses": missing_poses, "released_trajectories": released})


def sk_tray_state(ctx: SkillContext, side: str = "input") -> SkillResult:
    tray = ctx.trays[side]
    d = tray.to_dict()
    counts = {k: v for k, v in d["counts"].items() if v}
    nxt = tray.next_input() if side == "input" else tray.next_output()
    msg = (f"{side} tray: " + ", ".join(f"{v} {k}" for k, v in counts.items())
           + (f"; next {'connector' if side == 'input' else 'free position'}: {nxt.index}" if nxt else "; none available")
           + ("" if d["layout_calibrated"] else "; layout not calibrated (no slot coordinates)"))
    return SkillResult("iwis_get_tray_state", "success", msg, data=d)


def sk_explain(ctx: SkillContext) -> SkillResult:
    st = ctx.state
    last = st.last_error
    failures = [r for r in reversed(ctx.app.logger.recent) if r.get("outcome") not in ("success",) and r.get("domain") == ctx.domain.name][:3]
    parts = []
    if st.faults:
        parts.append("active fault: " + "; ".join(f["message"] for f in st.faults) + " (acknowledge it after checking the workstation)")
    if last:
        parts.append(f"last error: {last.get('message')}")
    for r in failures:
        parts.append(f"{r.get('skill')} {r.get('outcome')}: {r.get('message')}")
    if st.unknowns():
        parts.append("needs verification: " + ", ".join(st.unknowns()))
    return SkillResult("iwis_explain_last_error", "success", " | ".join(parts) or "Nothing went wrong so far.",
                       data={"last_error": last, "faults": st.faults, "recent_failures": failures})


# ---------------------------------------------------------------------------
# Atomic skills: hand
# ---------------------------------------------------------------------------

def pre_open_hand(ctx: SkillContext, hand: str | None = None) -> list[str]:
    hand = _hand(ctx, hand)
    held = _holding(ctx, hand)
    if held == "UNKNOWN":
        return [f"the {hand} hand occupancy is UNKNOWN: opening could drop a connector; verify it first"]
    comp = _held_component(ctx, hand)
    if comp is not None and comp.state != C.IN_MACHINE:
        return [f"the {hand} hand holds {comp.id} outside the fixture; opening would drop it (use release in the "
                "machine or place in the output tray)"]
    return []


def sk_open_hand_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    ctx.sleep(0.6)
    ok, msg = ctx.world.release(hand)
    ctx.state.set_hand_command(hand, "open")
    ctx.state.set_hand_holding(hand, None, "simulation sensor")
    return SkillResult("iwis_open_hand", "success", f"{hand} hand open; {msg}", verification={"hand_empty": True})


def sk_open_hand_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    out = ctx.app.adapter.hand_command(hand, "open")
    ctx.state.set_hand_command(hand, "open")
    if not out["ok"]:
        return _fail("iwis_open_hand", out["message"], fault=True)
    held, why, _data = physical_grasp_check(ctx.app, hand)
    if held is False:
        ctx.state.set_hand_holding(hand, None, "hand sensors")
        return SkillResult("iwis_open_hand", "success", f"{hand} hand open ({why})", verification={"hand_empty": True})
    if _holding(ctx, hand) is None:
        return SkillResult("iwis_open_hand", "success", f"{hand} hand open (it was verified empty before)",
                           verification={"hand_empty": "unchanged"})
    ctx.state.set_hand_holding(hand, "UNKNOWN", None)
    return SkillResult("iwis_open_hand", "unverified", f"{hand} hand opened; emptiness not verified ({why})")


def sk_close_hand_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    ctx.sleep(0.6)
    ctx.state.set_hand_command(hand, "closed")
    return SkillResult("iwis_close_hand", "success", f"{hand} hand closed (simulated; nothing picked)")


def sk_close_hand_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    out = ctx.app.adapter.hand_command(hand, "close")
    ctx.state.set_hand_command(hand, "closed")
    return SkillResult("iwis_close_hand", "success" if out["ok"] else "failed", out["message"])


def sk_set_grasp_type(ctx: SkillContext, grasp_type: str, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    note = ""
    if grasp_type != "power" and not ctx.simulated:
        kind = ctx.app.adapter.hand_type()
        if ctx.app.poses.hand_config(kind, hand, grasp_type) is None:
            return _fail("iwis_set_grasp_type", f"no recorded {kind} hand configuration {grasp_type!r} for the {hand} hand; "
                                                "record it in Teach & replay first")
        note = f" ({kind} configuration recorded)"
    with ctx.state.lock:
        ctx.state.hands[hand]["grasp_type"] = grasp_type
    ctx.state.event("hand", f"{hand} hand grasp type: {grasp_type}")
    return SkillResult("iwis_set_grasp_type", "success", f"{hand} hand grasp type {grasp_type}{note}; no motion")


# ---------------------------------------------------------------------------
# Atomic skills: motion to poses
# ---------------------------------------------------------------------------

def sk_home_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    ctx.sleep(1.5)
    ctx.world.retract()
    ctx.machine.notify_workspace(True)
    return SkillResult("iwis_home", "success", f"{hand} arm at home (simulated)", verification={"at_pose": True})


def sk_home_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    out = replay(ctx, "home", hand)
    return SkillResult("iwis_home", "success" if out["ok"] else "failed", out["message"], data={"steps": out["steps"]},
                       verification={"at_pose": out["ok"]}, fault=not out["ok"])


def pre_move_to_pose(ctx: SkillContext, pose_name: str, hand: str | None = None) -> list[str]:
    if ctx.simulated:
        return []
    pose = ctx.app.poses.poses.get(pose_name)
    if pose is None:
        return [f"pose {pose_name} is not taught"]
    problems = []
    if pose.get("source") != "robot":
        problems.append(f"pose {pose_name} was recorded in {pose.get('source')}")
    if pose["validation"] not in ("READY_FOR_TEST", "VALIDATED"):
        problems.append(f"pose {pose_name} is {pose['validation']} (release it first)")
    if not (pose.get("constraints") or {}).get("free_move"):
        problems.append(f"pose {pose_name} is not marked 'direct move allowed'; a direct interpolation to it is not "
                        "assumed collision-free (use a trajectory)")
    return problems


def sk_move_to_pose_sim(ctx: SkillContext, pose_name: str, hand: str | None = None) -> SkillResult:
    ctx.sleep(1.2)
    known = pose_name in ctx.app.poses.poses
    return SkillResult("iwis_move_to_pose", "success", f"moved to {pose_name} (simulated{'' if known else '; pose not taught'})")


def sk_move_to_pose_phys(ctx: SkillContext, pose_name: str, hand: str | None = None) -> SkillResult:
    app = ctx.app
    pose = app.poses.poses[pose_name]
    arm = pose["arm"]
    target = {int(j): float(q) for j, q in pose["joints"].items() if int(j) in ARM_JOINTS[arm]}
    speed = (pose.get("constraints") or {}).get("max_joint_speed_rad_s") or float(app.settings["joint_speed_rad_s"])
    moved = app.adapter.move_joints(target, 4.0, speed, ctx.control.cancel, float(app.settings["sensor_max_age_s"]))
    if moved.get("cancelled"):
        raise Cancelled(moved["message"])
    return SkillResult("iwis_move_to_pose", "success" if moved["ok"] else "failed", f"{pose_name}: {moved['message']}",
                       data=moved, verification={"at_pose": moved["ok"]}, fault=not moved["ok"])


# ---------------------------------------------------------------------------
# Atomic skills: perception
# ---------------------------------------------------------------------------

def sk_detect_tray_sim(ctx: SkillContext, side: str = "input") -> SkillResult:
    ctx.sleep(0.5)
    return SkillResult("iwis_detect_tray", "success", f"{side} tray present (simulated; no pose estimation in the simulation)",
                       data={"detected": True, "simulated": True})


def sk_detect_tray_phys(ctx: SkillContext, side: str = "input", store: bool = False) -> SkillResult:
    app = ctx.app
    perception = getattr(app.dash, "perception", None)
    if perception is None:
        return _fail("iwis_detect_tray", "the dashboard perception is not available")
    perception.status("aruco")         # keeps the detector running while someone needs it
    deadline = time.monotonic() + 3.0
    markers = []
    while time.monotonic() < deadline:
        ctx.check()
        markers = list(perception.markers or [])
        if markers:
            break
        ctx.control.wait(0.3)
        perception.status("aruco")
    frame = f"{side}_tray"
    out = app.calibration.localize_tray(frame, markers)
    if not out.get("ok"):
        outcome = "failed" if not out.get("detected") else "unverified"
        return SkillResult("iwis_detect_tray", outcome, out.get("message", "not detected"), data=out)
    msg = out["message"]
    if store:
        if "base_T_tray" not in out:
            return SkillResult("iwis_detect_tray", "unverified", msg + "; not stored (camera frame uncalibrated)", data=out)
        app.set_frame(frame, out["base_T_tray"], "aruco", note=f"ArUco, {out['reprojection_error_px']} px")
        msg += f"; stored as {frame} (trajectories using it are invalidated)"
    return SkillResult("iwis_detect_tray", "success", msg, data=out)


def sk_scan_tray_sim(ctx: SkillContext, side: str = "input") -> SkillResult:
    tray = ctx.trays[side]
    ctx.sleep(1.0)
    changed = 0
    for slot in tray.slots:
        if slot.state in (S.IN_PROCESS, S.RESERVED):
            continue
        content = ctx.world.slot_content(side, slot.index)
        unreadable = side == "input" and slot.index in ctx.world.unreadable_variant_slots
        if side == "input":
            new = S.OCCUPIED if content else (S.PROCESSED if slot.state == S.PROCESSED else S.EMPTY)
        else:
            new = S.OCCUPIED if content else S.EMPTY
        variant = None if (unreadable or not content) else content
        if new != slot.state or variant != slot.variant:
            changed += 1
        slot.state, slot.variant = new, variant
        if new == S.EMPTY:
            slot.component_id = None
        slot.verified_by, slot.verified_at = "simulated scan", time.time()
    counts = {k: v for k, v in tray.to_dict()["counts"].items() if v}
    return SkillResult("iwis_scan_tray", "success", f"{side} tray scanned (simulated): {counts}; {changed} slot(s) changed",
                       data={"counts": counts})


def sk_detect_connector_sim(ctx: SkillContext, slot: int, side: str = "input") -> SkillResult:
    ctx.sleep(0.3)
    content = ctx.world.slot_content(side, slot)
    target = ctx.app.slot_target(side, slot)
    msg = f"{side} slot {slot}: " + ("connector present" if content else "empty") + " (simulated)"
    if target.get("ok"):
        msg += f"; target {target['xyz_base_m']} m in robot_base"
    return SkillResult("iwis_detect_connector", "success" if content else "failed", msg,
                       data={"present": bool(content), "target": target}, verification={"present": bool(content)})


def sk_identify_variant_sim(ctx: SkillContext, slot: int) -> SkillResult:
    ctx.sleep(0.3)
    content = ctx.world.slot_content("input", slot)
    if not content:
        return _fail("iwis_identify_connector_variant", f"input slot {slot} is empty (simulated)")
    if slot in ctx.world.unreadable_variant_slots:
        return SkillResult("iwis_identify_connector_variant", "unverified", f"slot {slot}: variant not recognisable (simulated)")
    ctx.trays["input"].slot(slot).variant = content
    return SkillResult("iwis_identify_connector_variant", "success", f"slot {slot}: {content} variant (simulated)",
                       data={"variant": content})


# ---------------------------------------------------------------------------
# Atomic skills: the process
# ---------------------------------------------------------------------------

def pre_pick(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> list[str]:
    hand = _hand(ctx, hand)
    problems = pre_hand_empty(ctx, hand)
    try:
        index = resolve_input_slot(ctx, slot)
    except SkillRefused as exc:
        return problems + [str(exc)]
    state = ctx.trays["input"].slot(index).state
    if state != S.OCCUPIED:
        problems.append(f"input slot {index} is {state.value}, needs a verified OCCUPIED slot")
    return problems


def _begin_pick(ctx: SkillContext, slot: int | None, hand: str | None) -> tuple[str, Any, Any]:
    hand = _hand(ctx, hand)
    index = resolve_input_slot(ctx, slot)
    tray_slot = ctx.trays["input"].slot(index)
    comp = ctx.state.new_component(tray_slot.variant, index)
    tray_slot.component_id = comp.id
    ctx.trays["input"].set_slot(index, S.IN_PROCESS, "pick")
    with ctx.state.lock:
        ctx.state.current_input_slot = index
    return hand, tray_slot, comp


def _pick_failed(ctx: SkillContext, tray_slot: Any, comp: Any, missing: bool, why: str) -> SkillResult:
    with ctx.state.lock:
        ctx.state.components.pop(comp.id, None)
        ctx.state.counters["grasps_failed"] += 1
    if missing:
        ctx.trays["input"].set_slot(tray_slot.index, S.EMPTY, "pick (connector missing)", force=True, note="connector missing at pick")
        return _fail("iwis_pick_connector", f"slot {tray_slot.index}: no connector there ({why}); slot marked EMPTY",
                     slot=tray_slot.index, missing=True)
    ctx.trays["input"].set_slot(tray_slot.index, S.OCCUPIED, "pick failed", force=True)
    tray_slot.component_id = None
    return _fail("iwis_pick_connector", f"grasp at slot {tray_slot.index} failed: {why}", slot=tray_slot.index)


def sk_pick_sim(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand, tray_slot, comp = _begin_pick(ctx, slot, hand)
    ctx.sleep(1.5)
    ok, why = ctx.world.pick(tray_slot.index, hand, comp.id)
    ctx.state.set_hand_command(hand, ctx.state.hands[hand].get("grasp_type") or "pinch_two_finger")
    if ok:
        ctx.state.move_component(comp.id, HELD[hand], "picked")
        ctx.state.set_hand_holding(hand, comp.id, None)   # commanded; the verification below decides
    ctx.sleep(0.8)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand, "expect": comp.id})
    if not verify.ok:
        return _pick_failed(ctx, tray_slot, comp, missing="no connector" in why, why=why if not ok else verify.message)
    tray_slot.component_id = comp.id
    with ctx.state.lock:
        ctx.state.counters["grasps_ok"] += 1
    return SkillResult("iwis_pick_connector", "success", f"picked the {comp.variant or 'unknown'} connector from slot {tray_slot.index} "
                       f"with the {hand} hand; grasp verified", data={"slot": tray_slot.index, "component": comp.id},
                       verification=verify.verification)


def sk_pick_phys(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand, tray_slot, comp = _begin_pick(ctx, slot, hand)
    out = replay(ctx, "pick", hand)
    if not out["ok"]:
        ctx.state.set_hand_holding(hand, "UNKNOWN", None)
        return _fail("iwis_pick_connector", out["message"], fault=True, steps=out["steps"])
    ctx.state.move_component(comp.id, HELD[hand], "pick trajectory done")
    ctx.state.set_hand_holding(hand, comp.id, None)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand, "expect": comp.id})
    if verify.outcome == "failed":
        return _pick_failed(ctx, tray_slot, comp, missing=False, why=verify.message)
    if not verify.ok:
        return SkillResult("iwis_pick_connector", "unverified", f"pick trajectory done; grasp not verified: {verify.message}",
                           data={"steps": out["steps"]})
    with ctx.state.lock:
        ctx.state.counters["grasps_ok"] += 1
    return SkillResult("iwis_pick_connector", "success", f"picked from slot {tray_slot.index}; grasp verified ({verify.message})",
                       data={"steps": out["steps"]}, verification=verify.verification)


def sk_verify_grasp(ctx: SkillContext, hand: str | None = None, expect: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    expected = expect or (_holding(ctx, hand) if _holding(ctx, hand) not in (None, "UNKNOWN") else None)
    if ctx.simulated:
        ctx.sleep(0.4)
        content = ctx.world.hand_content(hand)
        held = content is not None
        why = "simulated hand sensor"
        if held and expected and content.get("id") != expected:
            why += f" (holds {content.get('id')}, expected {expected})"
            expected = content.get("id")
    else:
        held, why, _data = physical_grasp_check(ctx.app, hand)
    if held is None:
        ctx.state.set_hand_holding(hand, "UNKNOWN" if expected else _holding(ctx, hand), None)
        return SkillResult("iwis_verify_grasp", "unverified", f"{hand} hand: cannot verify the grasp ({why})",
                           verification={"held": None, "how": why})
    if held:
        comp_id = expected or _holding(ctx, hand)
        if comp_id in (None, "UNKNOWN"):
            ctx.state.set_hand_holding(hand, "UNKNOWN", None)
            return SkillResult("iwis_verify_grasp", "unverified", f"{hand} hand holds something, but which component is unknown",
                               verification={"held": True, "how": why})
        ctx.state.set_hand_holding(hand, comp_id, "simulation sensor" if ctx.simulated else "hand sensors")
        return SkillResult("iwis_verify_grasp", "success", f"{hand} hand holds {comp_id} ({why})", verification={"held": True, "how": why})
    previous = _holding(ctx, hand)
    ctx.state.set_hand_holding(hand, None, "simulation sensor" if ctx.simulated else "hand sensors")
    if previous not in (None, "UNKNOWN") and previous in ctx.state.components:
        comp = ctx.state.components[previous]
        if comp.state in (C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND):
            ctx.state.move_component(previous, C.LOST, "not in the hand any more")
    return SkillResult("iwis_verify_grasp", "failed", f"{hand} hand is empty ({why})", verification={"held": False, "how": why})


def pre_orient(ctx: SkillContext, hand: str | None = None) -> list[str]:
    return pre_holding(ctx, _hand(ctx, hand), C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND)


def sk_orient_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    ctx.sleep(1.2)
    ok, why = ctx.world.orient(hand)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand})
    if not verify.ok:
        return _fail("iwis_orient_connector", f"connector lost while orienting: {why}", fault=True)
    if not ok:
        return _fail("iwis_orient_connector", why)
    comp = _held_component(ctx, hand)
    if comp is not None:
        comp.history.append((time.time(), "PINS_UP"))
    return SkillResult("iwis_orient_connector", "success", "connector oriented with the pins up (simulated sensor)",
                       verification={"pins_up": True, "held": True})


def sk_orient_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    out = replay(ctx, "orient", hand)
    if not out["ok"]:
        return _fail("iwis_orient_connector", out["message"], fault=True)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand})
    if verify.outcome == "failed":
        return _fail("iwis_orient_connector", "connector lost while orienting", fault=True)
    comp = _held_component(ctx, hand)
    if comp is not None:
        comp.history.append((time.time(), "PINS_UP_COMMANDED"))
    return SkillResult("iwis_orient_connector", "unverified",
                       "orientation trajectory done; pins-up orientation cannot be verified (no sensing for it yet)"
                       + ("" if verify.ok else f"; grasp: {verify.message}"), verification={"pins_up": None, "held": verify.verification.get("held")})


def _oriented(comp: Any) -> bool:
    """Pins-up confirmed by the (simulated) sensor or by the operator - never by a finished motion alone."""
    return comp is not None and any(h[1] in ("PINS_UP", "PINS_UP_OPERATOR") for h in comp.history)


def pre_insert(ctx: SkillContext, hand: str | None = None) -> list[str]:
    hand = _hand(ctx, hand)
    problems = pre_holding(ctx, hand, C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND)
    comp = _held_component(ctx, hand)
    if comp is not None and comp.result is not None:
        problems.append(f"{comp.id} is already tested ({comp.result})")
    problems += pre_machine(ctx, M.READY)
    status = ctx.app.last_machine_status(ctx.domain)
    if (status.get("conditions") or {}).get("access_permitted") is False:
        problems.append("the machine does not permit access")
    return problems


def _orient_first(ctx: SkillContext, hand: str) -> SkillResult | None:
    """The keyed fixture needs the pins up: orient first unless that is already confirmed.
    Returns a result that ends the insertion, or None to go on."""
    if _oriented(_held_component(ctx, hand)):
        return None
    oriented = ctx.app.run_skill(ctx, "iwis_orient_connector", {"hand": hand})
    if oriented.ok and _oriented(_held_component(ctx, hand)):
        if ctx.state.process != P.INSERTING:
            ctx.state.set_process(P.INSERTING, "insert after orienting")
        return None
    outcome = "failed" if oriented.outcome in ("failed", "error", "timeout") else oriented.outcome
    return SkillResult("iwis_insert_connector", outcome, f"not inserted: the pins-up orientation is not confirmed "
                       f"({oriented.message}); confirm it (operator) and insert again", fault=oriented.fault)


def sk_insert_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    stop = _orient_first(ctx, hand)
    if stop is not None:
        return stop
    comp = _held_component(ctx, hand)
    ctx.machine.notify_workspace(False)
    ctx.sleep(2.0)
    ok, why = ctx.world.insert(hand)
    if ok:
        ctx.machine.notify_inserted(comp.to_dict() if comp else None)
    verify = ctx.app.run_skill(ctx, "iwis_verify_insertion", {})
    if not verify.ok:
        with ctx.state.lock:
            ctx.state.counters["insertions_failed"] += 1
        return _fail("iwis_insert_connector", f"insertion not confirmed: {why if not ok else verify.message}",
                     fault=True, verification=verify.verification)
    return SkillResult("iwis_insert_connector", "success", "connector inserted; insertion verified", verification=verify.verification)


def sk_insert_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    stop = _orient_first(ctx, hand)
    if stop is not None:
        return stop
    out = replay(ctx, "insert", hand)
    if not out["ok"]:
        return _fail("iwis_insert_connector", out["message"], fault=True)
    verify = ctx.app.run_skill(ctx, "iwis_verify_insertion", {})
    if verify.outcome == "failed":
        with ctx.state.lock:
            ctx.state.counters["insertions_failed"] += 1
        return _fail("iwis_insert_connector", f"insertion not confirmed: {verify.message}", fault=True)
    if not verify.ok:
        return SkillResult("iwis_insert_connector", "unverified", f"insert trajectory done; {verify.message}")
    return SkillResult("iwis_insert_connector", "success", f"inserted; {verify.message}", verification=verify.verification)


def sk_verify_insertion(ctx: SkillContext) -> SkillResult:
    status = ctx.refresh_machine()
    machine_loaded = ctx.state.machine == M.LOADED
    held = None
    for hand in HANDS:
        comp = _held_component(ctx, hand)
        if comp is not None and comp.state in (C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND) and comp.result is None:
            held = comp
    if ctx.simulated:
        ctx.sleep(0.4)
        fixture = ctx.world.describe()["fixture"]
        seated = bool(fixture and fixture.get("seated"))
        how = "simulated fixture sensor and simulated machine state"
        verified = seated and machine_loaded
    else:
        if not status.get("available", True) or ctx.state.machine == M.UNKNOWN:
            return SkillResult("iwis_verify_insertion", "unverified",
                               f"insertion cannot be verified: the machine interface ({ctx.state.machine_source}) reports "
                               f"{ctx.state.machine.value}; no other sensing for the fixture exists yet",
                               verification={"seated": None})
        verified = machine_loaded
        how = f"machine interface {ctx.state.machine_source}" + ("" if status.get("validated") else " (not validated)")
    if verified:
        if held is not None:
            ctx.state.move_component(held.id, C.IN_MACHINE, "insertion verified")
        with ctx.state.lock:
            ctx.state.counters["insertions_ok"] += 1
        return SkillResult("iwis_verify_insertion", "success", f"connector seated, machine LOADED ({how})",
                           verification={"seated": True, "machine": ctx.state.machine.value, "how": how})
    return SkillResult("iwis_verify_insertion", "failed", f"not seated: machine {ctx.state.machine.value} ({how})",
                       verification={"seated": False, "machine": ctx.state.machine.value, "how": how})


def pre_release(ctx: SkillContext, hand: str | None = None) -> list[str]:
    hand = _hand(ctx, hand)
    held = _holding(ctx, hand)
    if held == "UNKNOWN":
        return [f"the {hand} hand occupancy is UNKNOWN; verify it first"]
    comp = _held_component(ctx, hand)
    if comp is not None and comp.state != C.IN_MACHINE:
        return [f"{comp.id} is {comp.state.value}, not verified in the fixture; releasing would drop it"]
    return []


def sk_release_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    ctx.sleep(0.6)
    ok, why = ctx.world.release(hand)
    ctx.state.set_hand_command(hand, "open")
    empty = ctx.world.hand_content(hand) is None
    ctx.state.set_hand_holding(hand, None if empty else "UNKNOWN", "simulation sensor" if empty else None)
    return SkillResult("iwis_release_connector", "success" if empty else "failed", why, verification={"hand_empty": empty})


def sk_release_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    out = replay(ctx, "release", hand)
    if not out["ok"]:
        return _fail("iwis_release_connector", out["message"], fault=True)
    held, why, _ = physical_grasp_check(ctx.app, hand)
    if held is False:
        ctx.state.set_hand_holding(hand, None, "hand sensors")
        return SkillResult("iwis_release_connector", "success", f"released ({why})", verification={"hand_empty": True})
    ctx.state.set_hand_holding(hand, "UNKNOWN", None)
    return SkillResult("iwis_release_connector", "unverified" if held is None else "failed",
                       f"hand opened; emptiness {'not verified' if held is None else 'contradicted'} ({why})")


def _release_first(ctx: SkillContext, hand: str) -> SkillResult | None:
    """Withdrawing while still gripping the seated connector would pull it out: release first
    (process step 9 before 10).  Only for a component verified IN_MACHINE."""
    comp = _held_component(ctx, hand)
    if comp is None or comp.state != C.IN_MACHINE:
        return None
    released = ctx.app.run_skill(ctx, "iwis_release_connector", {"hand": hand})
    if released.ok:
        return None
    return SkillResult("iwis_retract_from_machine", released.outcome if released.outcome != "refused" else "failed",
                       f"not withdrawn: releasing the connector first failed ({released.message})", fault=released.fault)


def sk_retract_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    stop = _release_first(ctx, hand)
    if stop is not None:
        return stop
    ctx.sleep(1.2)
    ctx.world.retract()
    ctx.machine.notify_workspace(True)
    status = ctx.refresh_machine()
    clear = (status.get("conditions") or {}).get("workspace_clear")
    return SkillResult("iwis_retract_from_machine", "success" if clear else "failed",
                       f"{hand} hand withdrawn from the machine workspace (simulated light barrier {'clear' if clear else 'interrupted'})",
                       verification={"workspace_clear": clear})


def sk_retract_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    stop = _release_first(ctx, hand)
    if stop is not None:
        return stop
    out = replay(ctx, "retract", hand)
    if not out["ok"]:
        return _fail("iwis_retract_from_machine", out["message"], fault=True)
    status = ctx.refresh_machine()
    clear = (status.get("conditions") or {}).get("workspace_clear")
    if clear is True:
        return SkillResult("iwis_retract_from_machine", "success", f"withdrawn; workspace clear ({ctx.state.machine_source})",
                           verification={"workspace_clear": True})
    return SkillResult("iwis_retract_from_machine", "unverified", f"retract trajectory done; the machine interface "
                       f"({ctx.state.machine_source}) does not confirm a clear workspace", verification={"workspace_clear": clear})


def pre_press(ctx: SkillContext, **_: Any) -> list[str]:
    problems = pre_machine(ctx, M.LOADED)
    status = ctx.app.last_machine_status(ctx.domain)
    cond = status.get("conditions") or {}
    if cond.get("workspace_clear") is not True:
        problems.append("the machine workspace is not confirmed clear (retract the hand first)")
    if cond.get("start_permitted") is not True:
        problems.append("the machine does not report start permission")
    return problems


def sk_press_sim(ctx: SkillContext) -> SkillResult:
    ctx.sleep(1.0)
    if not ctx.world.take_fault("button_miss"):
        ctx.machine.notify_button_pressed()
    ctx.sleep(0.8)
    return _confirm_running(ctx)


def _confirm_running(ctx: SkillContext) -> SkillResult:
    deadline = time.monotonic() + max(1.0, ctx.scaled(3.0))
    while time.monotonic() < deadline:
        ctx.refresh_machine()
        if ctx.state.machine in (M.RUNNING, M.COMPLETE_OK, M.COMPLETE_NIO):
            comp = ctx.state.component_in(C.IN_MACHINE)
            if comp is not None:
                ctx.state.move_component(comp.id, C.TESTING, "test started")
            return SkillResult("iwis_press_start_button", "success", f"start button pressed; machine {ctx.state.machine.value} "
                               f"({ctx.state.machine_source})", verification={"machine_running": True})
        ctx.control.wait(0.1)
    return _fail("iwis_press_start_button", f"the machine did not start (still {ctx.state.machine.value}); the press may have "
                 "missed the button or the machine refused", verification={"machine_running": False})


def sk_press_phys(ctx: SkillContext) -> SkillResult:
    hand = ctx.app.settings["default_hand"]
    out = replay(ctx, "press_button", hand)
    if not out["ok"]:
        return _fail("iwis_press_start_button", out["message"], fault=True)
    if ctx.state.machine_source in ("none",) or not ctx.app.machine_backend_available(ctx.domain):
        return SkillResult("iwis_press_start_button", "unverified", "button trajectory done; no machine interface can confirm the start")
    result = _confirm_running(ctx)
    if not result.ok:
        result.outcome = "unverified" if ctx.state.machine == M.UNKNOWN else result.outcome
    return result


def pre_wait(ctx: SkillContext, **_: Any) -> list[str]:
    return pre_machine(ctx, M.RUNNING, M.COMPLETE_OK, M.COMPLETE_NIO)


def sk_wait(ctx: SkillContext) -> SkillResult:
    app = ctx.app
    timeout = ctx.scaled(float(app.settings["test_timeout_s"]))
    nominal = ctx.scaled(float(app.settings["nominal_test_time_s"]))
    ctx.control.extend(timeout + 10)
    started = time.time()
    try:
        status = ctx.machine.wait_for_completion(timeout, ctx.control.cancel,
                                                 on_poll=lambda s: app.observe_machine(ctx.domain, s))
    except MachineError as exc:
        app.observe_machine_error(ctx.domain, exc)
        return _fail("iwis_wait_for_test_completion", f"machine communication failure: {exc}", fault=True)
    app.observe_machine(ctx.domain, status)
    if status.get("cancelled"):
        raise Cancelled("cancelled while waiting for the test")
    state = ctx.state.machine
    comp = ctx.state.component_in(C.TESTING, C.IN_MACHINE)
    cycle = None
    if ctx.state.machine_cycle_started and ctx.state.machine_cycle_ended:
        cycle = ctx.state.machine_cycle_ended - ctx.state.machine_cycle_started
    observed = {"machine": state.value, "source": ctx.state.machine_source, "machine_cycle_s": cycle, "nominal_s": nominal}
    if status.get("timed_out"):
        if state == M.UNKNOWN:
            return _fail("iwis_wait_for_test_completion", f"machine state UNKNOWN for {timeout:.0f} s", fault=True, observed=observed)
        return SkillResult("iwis_wait_for_test_completion", "timeout", f"no completion signal within {timeout:.0f} s "
                           f"(nominal {nominal:.1f} s; machine {state.value})", data={"observed": observed}, fault=True)
    if state in (M.COMPLETE_OK, M.COMPLETE_NIO):
        result = "OK" if state == M.COMPLETE_OK else "NIO"
        if comp is not None:
            if comp.state == C.IN_MACHINE:
                ctx.state.move_component(comp.id, C.TESTING, "machine ran")
            ctx.state.move_component(comp.id, C.TESTED_OK if result == "OK" else C.TESTED_NIO, f"test result {result}")
            comp.result = result
            slot = ctx.trays["input"].slot(comp.source_slot) if comp.source_slot else None
            if slot is not None:
                slot.result = result
        with ctx.state.lock:
            ctx.state.counters["accepted" if result == "OK" else "rejected"] += 1
            ctx.state.machine_result = result
        return SkillResult("iwis_wait_for_test_completion", "success",
                           f"test finished: {result}" + (f" after {cycle:.1f} s" if cycle else "") +
                           ("" if result == "OK" else "; the machine removes the rejected component itself"),
                           data={"result": result, "observed": observed, "elapsed_s": round(time.time() - started, 2)},
                           verification={"completion_signal": state.value, "source": ctx.state.machine_source})
    if state == M.BLOCKED:
        return _fail("iwis_wait_for_test_completion", "the machine is BLOCKED (e.g. after repeated rejected components)", fault=True)
    return _fail("iwis_wait_for_test_completion", f"the machine reports {state.value}", fault=True)


def pre_remove(ctx: SkillContext, hand: str | None = None, **_: Any) -> list[str]:
    hand = _hand(ctx, hand)
    problems = pre_hand_empty(ctx, hand) + pre_machine(ctx, M.COMPLETE_OK)
    status = ctx.app.last_machine_status(ctx.domain)
    if (status.get("conditions") or {}).get("access_permitted") is not True:
        problems.append("the machine does not report access permission")
    if ctx.state.component_in(C.TESTED_OK) is None:
        problems.append("no component with result OK is known to be in the machine")
    return problems


def sk_remove_sim(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    comp = ctx.state.component_in(C.TESTED_OK)
    ctx.machine.notify_workspace(False)
    ctx.sleep(1.8)
    ok, why = ctx.world.remove(hand)
    if ok:
        ctx.state.move_component(comp.id, HELD[hand], "taken out of the machine")
        ctx.state.set_hand_holding(hand, comp.id, None)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand, "expect": comp.id})
    if not verify.ok:
        with ctx.state.lock:
            ctx.state.counters["grasps_failed"] += 1
        ctx.sleep(0.6)
        ctx.world.retract()
        ctx.machine.notify_workspace(True)
        return _fail("iwis_remove_connector", f"extraction failed: {why if not ok else verify.message}")
    with ctx.state.lock:
        ctx.state.counters["grasps_ok"] += 1
    ctx.sleep(0.8)
    ctx.machine.notify_removed()
    ctx.world.retract()
    ctx.machine.notify_workspace(True)
    ctx.refresh_machine()
    return SkillResult("iwis_remove_connector", "success", f"tested connector removed with the {hand} hand; grasp verified, "
                       f"machine {ctx.state.machine.value}", verification=verify.verification)


def sk_remove_phys(ctx: SkillContext, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    comp = ctx.state.component_in(C.TESTED_OK)
    out = replay(ctx, "remove", hand)
    if not out["ok"]:
        ctx.state.set_hand_holding(hand, "UNKNOWN", None)
        return _fail("iwis_remove_connector", out["message"], fault=True)
    ctx.state.move_component(comp.id, HELD[hand], "extraction trajectory done")
    ctx.state.set_hand_holding(hand, comp.id, None)
    verify = ctx.app.run_skill(ctx, "iwis_verify_grasp", {"hand": hand, "expect": comp.id})
    if not verify.ok:
        return SkillResult("iwis_remove_connector", "unverified" if verify.outcome != "failed" else "failed",
                           f"extraction trajectory done; grasp: {verify.message}", fault=verify.outcome == "failed")
    with ctx.state.lock:
        ctx.state.counters["grasps_ok"] += 1
    return SkillResult("iwis_remove_connector", "success", f"removed; {verify.message}", verification=verify.verification)


def pre_place(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> list[str]:
    hand = _hand(ctx, hand)
    problems = pre_holding(ctx, hand, C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND)
    comp = _held_component(ctx, hand)
    if comp is not None and comp.result != "OK":
        problems.append(f"{comp.id} has no OK test result ({comp.result or 'untested'}); only accepted parts go to the output tray")
    try:
        index = resolve_output_slot(ctx, slot)
        state = ctx.trays["output"].slot(index).state
        if state != S.EMPTY:
            problems.append(f"output slot {index} is {state.value}, needs a verified EMPTY slot")
    except SkillRefused as exc:
        problems.append(str(exc))
    return problems


def _placed(ctx: SkillContext, hand: str, index: int, comp: Any, how: str) -> SkillResult:
    out_tray, in_tray = ctx.trays["output"], ctx.trays["input"]
    out_tray.set_slot(index, S.OCCUPIED, how, variant=comp.variant or "unknown")
    out_slot = out_tray.slot(index)
    out_slot.component_id, out_slot.result = comp.id, comp.result
    ctx.state.move_component(comp.id, C.IN_OUTPUT_TRAY, f"output slot {index}")
    comp.output_slot = index
    if comp.source_slot:
        src = in_tray.slot(comp.source_slot)
        if src.state == S.IN_PROCESS:
            in_tray.set_slot(src.index, S.PROCESSED, how)
        src.output_slot = index
    with ctx.state.lock:
        ctx.state.current_output_slot = index
    return SkillResult("iwis_place_connector", "success", f"tested connector placed in output slot {index} ({how})",
                       data={"output_slot": index, "component": comp.id}, verification={"placed": True, "hand_empty": True})


def sk_place_sim(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    index = resolve_output_slot(ctx, slot)
    comp = _held_component(ctx, hand)
    ctx.trays["output"].set_slot(index, S.RESERVED, "place")
    ctx.sleep(1.8)
    ok, why = ctx.world.place(index, hand)
    ctx.state.set_hand_command(hand, "open")
    in_slot = ctx.world.slot_content("output", index) is not None
    empty = ctx.world.hand_content(hand) is None
    if not (ok and in_slot and empty):
        ctx.trays["output"].set_slot(index, S.EMPTY if not in_slot else S.OCCUPIED, "place failed", force=True)
        ctx.state.set_hand_holding(hand, None if empty else comp.id, "simulation sensor")
        if empty and not in_slot:
            ctx.state.move_component(comp.id, C.LOST, "dropped while placing")
        return _fail("iwis_place_connector", f"placement in slot {index} not confirmed: {why}", fault=empty and not in_slot)
    ctx.state.set_hand_holding(hand, None, "simulation sensor")
    return _placed(ctx, hand, index, comp, "simulated slot sensor")


def sk_place_phys(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    index = resolve_output_slot(ctx, slot)
    comp = _held_component(ctx, hand)
    ctx.trays["output"].set_slot(index, S.RESERVED, "place")
    out = replay(ctx, "place", hand)
    if not out["ok"]:
        ctx.state.set_hand_holding(hand, "UNKNOWN", None)
        ctx.trays["output"].set_slot(index, S.UNKNOWN, "place aborted", force=True)
        return _fail("iwis_place_connector", out["message"], fault=True)
    held, why, _ = physical_grasp_check(ctx.app, hand)
    if held is False:
        ctx.state.set_hand_holding(hand, None, "hand sensors")
        ctx.trays["output"].set_slot(index, S.UNKNOWN, "placed; slot occupancy not sensed", force=True)
        return SkillResult("iwis_place_connector", "unverified", f"hand empty ({why}); the output slot occupancy cannot be "
                           "sensed yet: confirm it in the tray panel", data={"output_slot": index})
    ctx.state.set_hand_holding(hand, "UNKNOWN", None)
    ctx.trays["output"].set_slot(index, S.UNKNOWN, "place unverified", force=True)
    return SkillResult("iwis_place_connector", "unverified", f"place trajectory done; not verified ({why})")


# ---------------------------------------------------------------------------
# Composite skills (deterministic sequences, no LLM decision in between)
# ---------------------------------------------------------------------------

def _composite(name: str, ctx: SkillContext, body: Callable[[], SkillResult]) -> SkillResult:
    try:
        return body()
    except StepFailed as exc:
        r = exc.result
        return SkillResult(name, r.outcome, f"stopped at {r.skill}: {r.message}", data={"failed_step": r.to_dict()}, fault=r.fault)


def pre_load(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> list[str]:
    return pre_pick(ctx, slot, hand) + pre_machine(ctx, M.READY)


def sk_load_machine(ctx: SkillContext, slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)

    def body() -> SkillResult:
        steps = [ctx.step("iwis_pick_connector", slot=slot, hand=hand), ctx.step("iwis_orient_connector", hand=hand),
                 ctx.step("iwis_insert_connector", hand=hand), ctx.step("iwis_release_connector", hand=hand),
                 ctx.step("iwis_retract_from_machine", hand=hand)]
        return SkillResult("iwis_load_machine", "success", "machine loaded, hand withdrawn", steps=[s.to_dict() for s in steps])
    return _composite("iwis_load_machine", ctx, body)


def sk_start_test(ctx: SkillContext) -> SkillResult:
    def body() -> SkillResult:
        r = ctx.step("iwis_press_start_button")
        return SkillResult("iwis_start_test", "success", r.message, steps=[r.to_dict()])
    return _composite("iwis_start_test", ctx, body)


def sk_unload_machine(ctx: SkillContext, output_slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)

    def body() -> SkillResult:
        steps = [ctx.step("iwis_remove_connector", hand=hand), ctx.step("iwis_place_connector", slot=output_slot, hand=hand)]
        return SkillResult("iwis_unload_machine", "success", steps[-1].message, steps=[s.to_dict() for s in steps])
    return _composite("iwis_unload_machine", ctx, body)


def _wait_ready_after_nio(ctx: SkillContext) -> SkillResult:
    deadline = time.monotonic() + max(2.0, ctx.scaled(15.0))
    while time.monotonic() < deadline:
        ctx.refresh_machine()
        if ctx.state.machine == M.READY:
            if ctx.simulated:
                ctx.world.machine_ejected()
            return SkillResult("iwis_run_cycle", "success", "rejected component ejected by the machine; machine READY")
        if ctx.state.machine == M.BLOCKED:
            return _fail("iwis_run_cycle", "the machine is BLOCKED after rejected components; operator action required", fault=True)
        ctx.control.wait(0.1)
    return _fail("iwis_run_cycle", f"after the NIO result the machine did not become READY (it is {ctx.state.machine.value})", fault=True)


def sk_run_cycle(ctx: SkillContext, input_slot: int | None = None, output_slot: int | None = None, hand: str | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    started = time.time()

    def body() -> SkillResult:
        steps = [ctx.step("iwis_load_machine", slot=input_slot, hand=hand), ctx.step("iwis_start_test"),
                 ctx.step("iwis_wait_for_test_completion")]
        result = steps[-1].data.get("result")
        machine_s = (steps[-1].data.get("observed") or {}).get("machine_cycle_s") or 0.0
        if result == "OK":
            steps.append(ctx.step("iwis_unload_machine", output_slot=output_slot, hand=hand))
            text = f"cycle complete: connector tested OK and placed in output slot {ctx.state.current_output_slot}"
        else:
            ready = _wait_ready_after_nio(ctx)
            if not ready.ok:
                raise StepFailed(ready)
            comp = ctx.state.components.get(steps[0].steps[0]["data"].get("component", "")) if steps[0].steps else None
            if comp is not None and comp.source_slot:
                ctx.trays["input"].set_slot(comp.source_slot, S.PROCESSED, "rejected (NIO)", force=True)
            text = "cycle complete: connector rejected (NIO), removed by the machine; output tray unchanged"
        total = time.time() - started
        with ctx.state.lock:
            ctx.state.counters["cycles_completed"] += 1
            ctx.state.cycle_times.append(total)
            ctx.state.handling_times.append(max(0.0, total - machine_s))
        return SkillResult("iwis_run_cycle", "success", text, data={"result": result, "handling_s": round(total - machine_s, 2)},
                           steps=[s.to_dict() for s in steps])
    out = _composite("iwis_run_cycle", ctx, body)
    out.data.setdefault("handling_s", None)
    return out


def pre_run_tray(ctx: SkillContext, **_: Any) -> list[str]:
    problems = []
    if ctx.trays["input"].next_input() is None:
        problems.append("no OCCUPIED input slot (scan the input tray first)")
    if ctx.trays["output"].next_output() is None:
        problems.append("no EMPTY output slot")
    return problems + pre_machine(ctx, M.READY)


def sk_run_tray(ctx: SkillContext, hand: str | None = None, max_cycles: int | None = None) -> SkillResult:
    hand = _hand(ctx, hand)
    done, ok_count, nio_count = 0, 0, 0
    steps: list[dict[str, Any]] = []
    limit = int(max_cycles) if max_cycles else 40
    while done < limit:
        nxt_in, nxt_out = ctx.trays["input"].next_input(), ctx.trays["output"].next_output()
        if nxt_in is None:
            break
        if nxt_out is None:
            return SkillResult("iwis_run_tray", "failed", f"output tray full after {done} cycle(s)", steps=steps)
        try:
            r = ctx.step("iwis_run_cycle", input_slot=nxt_in.index, output_slot=nxt_out.index, hand=hand)
        except StepFailed as exc:
            r = exc.result
            return SkillResult("iwis_run_tray", r.outcome, f"stopped after {done} cycle(s) ({ok_count} OK, {nio_count} NIO): {r.message}",
                               data={"cycles": done, "ok": ok_count, "nio": nio_count}, fault=r.fault, steps=steps)
        done += 1
        ok_count += r.data.get("result") == "OK"
        nio_count += r.data.get("result") == "NIO"
        steps.append({"cycle": done, "input_slot": nxt_in.index, "result": r.data.get("result")})
    return SkillResult("iwis_run_tray", "success", f"tray done: {done} cycle(s), {ok_count} OK, {nio_count} NIO",
                       data={"cycles": done, "ok": ok_count, "nio": nio_count}, steps=steps)


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------

def _need_calibration(*keys: str) -> Callable[[Any], list[str]]:
    def check(app: Any) -> list[str]:
        return [f"calibration parameter {k} missing" for k in keys if app.calibration.param(k) is None]
    return check


def _need_frames(*frames: str) -> Callable[[Any], list[str]]:
    def check(app: Any) -> list[str]:
        return [f"frame {f} not calibrated" for f in frames if not app.calibration.frame_calibrated(f)]
    return check


def _all(*checks: Callable[[Any], list[str]]) -> Callable[[Any], list[str]]:
    return lambda app: [p for c in checks for p in c(app)]


def _machine_status(app: Any) -> tuple[SkillStatus, str]:
    backend = app.physical_machine_name
    if not app.machine_backend_available(app.domain_for("physical")):
        return SkillStatus.NOT_IMPLEMENTED, f"machine backend {backend}: no interface that reports the machine state"
    if app.machines[backend].validated:
        return SkillStatus.VALIDATED, f"machine backend {backend}"
    return SkillStatus.READY_FOR_TEST, f"machine backend {backend} (not validated; supervised tests only)"


def _hand_status(app: Any) -> tuple[SkillStatus, str]:
    missing = app.adapter.missing_api("inspire" if app.adapter.hand_type() == "inspire" else "dex3") if app.adapter else ["robot"]
    if missing:
        return SkillStatus.NOT_IMPLEMENTED, "missing " + ", ".join(missing)
    return SkillStatus.READY_FOR_TEST, f"existing {app.adapter.hand_type()} hand API"


def _detect_tray_status(app: Any) -> tuple[SkillStatus, str]:
    missing = []
    for tray in ("input_tray", "output_tray"):
        if not (app.calibration.markers.get(tray) or {}).get("pattern"):
            missing.append(f"ArUco pattern for {tray}")
    if app.calibration.param("tray_marker_size_m") is None:
        missing.append("tray_marker_size_m")
    if app.calibration.camera_model() is None:
        missing.append("camera intrinsics")
    if missing:
        return SkillStatus.REQUIRES_CALIBRATION, "; ".join(missing)
    return SkillStatus.READY_FOR_TEST, "ArUco via the dashboard perception + solvePnP"


def _move_pose_status(app: Any) -> tuple[SkillStatus, str]:
    ready = [p for p in app.poses.poses.values() if p.get("source") == "robot" and p["validation"] in ("READY_FOR_TEST", "VALIDATED")
             and (p.get("constraints") or {}).get("free_move")]
    if not ready:
        return SkillStatus.REQUIRES_CALIBRATION, "no released pose marked 'direct move allowed'"
    return SkillStatus.READY_FOR_TEST, "released direct-move poses: " + ", ".join(p["name"] for p in ready)


def _composite_status(*parts: str) -> Callable[[Any], tuple[SkillStatus, str]]:
    def status(app: Any) -> tuple[SkillStatus, str]:
        order = [SkillStatus.NOT_IMPLEMENTED, SkillStatus.REQUIRES_CALIBRATION, SkillStatus.READY_FOR_TEST, SkillStatus.VALIDATED]
        worst, why = SkillStatus.VALIDATED, []
        for part in parts:
            st, reason = app.registry[part].physical_status(app)
            if st == SkillStatus.SIMULATION_ONLY:
                st = SkillStatus.NOT_IMPLEMENTED
            if order.index(st) < order.index(worst):
                worst = st
            if st != SkillStatus.VALIDATED:
                why.append(f"{part}: {st.value}")
        return worst, "; ".join(why) or "all steps validated"
    return status


def build_registry() -> dict[str, SkillSpec]:
    O = OperatingMode
    ALL = (O.SIMULATION, O.TEACH, O.STEP, O.AUTOMATIC)
    STEPS = (O.SIMULATION, O.STEP)
    COMP = (O.SIMULATION, O.AUTOMATIC)
    hand_opt = {"hand": HAND}
    specs = [
        # -- read -------------------------------------------------------------------------------
        SkillSpec("iwis_get_status", "Current IWIS state: mode, process step, hands, machine, trays, faults. Use it as the "
                  "physical truth instead of the conversation.", "read", sim=sk_get_status, physical=sk_get_status, modes=ALL, timeout_s=None),
        SkillSpec("iwis_list_skills", "List the IWIS skills with their implementation status (simulation / physical).",
                  "read", sim=sk_list_skills, physical=sk_list_skills, modes=ALL, timeout_s=None),
        SkillSpec("iwis_get_machine_state", "State of the testing machine (Prüfautomat), its source and operating conditions.",
                  "read", sim=sk_machine_state, physical=sk_machine_state, modes=ALL, timeout_s=None, capabilities=("machine_interface",)),
        SkillSpec("iwis_get_calibration_status", "Which workstation frames, parameters, poses and trajectories are calibrated.",
                  "read", sim=sk_calibration_status, physical=sk_calibration_status, modes=ALL, timeout_s=None),
        SkillSpec("iwis_get_tray_state", "Occupancy of the input or output tray and the next available position.", "read",
                  params={"side": SIDE}, sim=sk_tray_state, physical=sk_tray_state, modes=ALL, timeout_s=None),
        SkillSpec("iwis_explain_last_error", "Explain what went wrong: active faults, the last error, recent failed steps, "
                  "what must be verified.", "read", sim=sk_explain, physical=sk_explain, modes=ALL, timeout_s=None),
        # -- control (implemented in app.py) ------------------------------------------------------
        SkillSpec("iwis_pause", "Pause the running IWIS operation at the next step boundary.", "control", modes=ALL, timeout_s=None),
        SkillSpec("iwis_stop", "Stop the current IWIS operation now (software stop, not an emergency stop).", "control", modes=ALL, timeout_s=None),
        SkillSpec("iwis_resume", "Resume an interrupted operation after the physical state and the operating conditions are verified.",
                  "control", modes=ALL, timeout_s=None),
        SkillSpec("iwis_acknowledge_faults", "Acknowledge active IWIS faults after the operator checked the workstation.",
                  "control", modes=ALL, timeout_s=None),
        SkillSpec("iwis_set_mode", "Switch the operating mode (SIMULATION, TEACH, STEP, AUTOMATIC).", "control",
                  params={"mode": {"type": "string", "enum": [m.value for m in O]}}, required=("mode",), modes=ALL, timeout_s=None),
        # -- hand ------------------------------------------------------------------------------------
        SkillSpec("iwis_open_hand", "Open a hand (refused if it would drop a held connector).", "hand", params=hand_opt,
                  capabilities=("hand",), modes=(O.SIMULATION, O.TEACH, O.STEP), sim=sk_open_hand_sim, physical=sk_open_hand_phys,
                  preconditions=pre_open_hand, status_physical=_hand_status, timeout_s=15, moves=True),
        SkillSpec("iwis_close_hand", "Close a hand (power grasp; nothing is picked by this).", "hand", params=hand_opt,
                  capabilities=("hand",), modes=(O.SIMULATION, O.TEACH, O.STEP), sim=sk_close_hand_sim, physical=sk_close_hand_phys,
                  status_physical=_hand_status, timeout_s=15, moves=True),
        SkillSpec("iwis_set_grasp_type", "Select the grasp used by pick / extract: pinch_two_finger (precision, taught hand "
                  "configuration) or power.", "hand", params={"grasp_type": {"type": "string", "enum": GRASP_TYPES}, "hand": HAND},
                  required=("grasp_type",), modes=ALL, sim=sk_set_grasp_type, physical=sk_set_grasp_type, timeout_s=None),
        # -- motion ------------------------------------------------------------------------------------
        SkillSpec("iwis_home", "Move the working arm to the taught home pose.", "motion", params=hand_opt,
                  capabilities=("arm_motion",), process_state=P.PREPARING, modes=(O.SIMULATION, O.TEACH, O.STEP),
                  sim=sk_home_sim, physical=sk_home_phys, status_physical=trajectory_status("home"), trajectory="home",
                  timeout_s=60, moves=True),
        SkillSpec("iwis_move_to_pose", "Move to a saved, released pose that is marked as safe for a direct move.", "motion",
                  params={"pose_name": {"type": "string", "description": "a taught pose name"}, "hand": HAND}, required=("pose_name",),
                  capabilities=("arm_motion",), process_state=P.PREPARING, modes=(O.SIMULATION, O.TEACH, O.STEP),
                  sim=sk_move_to_pose_sim, physical=sk_move_to_pose_phys, preconditions=pre_move_to_pose,
                  status_physical=_move_pose_status, timeout_s=60, moves=True),
        # -- perception --------------------------------------------------------------------------------
        SkillSpec("iwis_detect_tray", "Detect a tray and estimate its pose from its ArUco markers.", "perception",
                  params={"side": SIDE, "store": {"type": "boolean", "description": "store the result as the tray frame"}},
                  capabilities=("camera", "aruco"), process_state=P.PREPARING, modes=(O.SIMULATION, O.TEACH, O.STEP),
                  sim=sk_detect_tray_sim, physical=sk_detect_tray_phys, status_physical=_detect_tray_status, timeout_s=20, generation=2),
        SkillSpec("iwis_scan_tray", "Scan all 40 positions of a tray for connectors (occupancy and variant).", "perception",
                  params={"side": SIDE}, capabilities=("camera",), process_state=P.PREPARING, sim=sk_scan_tray_sim, timeout_s=30,
                  generation=2, not_implemented_reason="no validated occupancy detection for black connectors in black trays yet; "
                                                       "set slot states in the tray panel"),
        SkillSpec("iwis_detect_connector", "Check whether a connector is at a tray position; reports the grasp target if the "
                  "tray is calibrated.", "perception", params={"slot": SLOT, "side": SIDE}, required=("slot",),
                  capabilities=("camera",), process_state=P.PREPARING, sim=sk_detect_connector_sim, timeout_s=15, generation=2,
                  not_implemented_reason="no validated connector detection yet"),
        SkillSpec("iwis_identify_connector_variant", "Identify the connector variant (left / right) at an input position.",
                  "perception", params={"slot": SLOT}, required=("slot",), capabilities=("camera",), process_state=P.PREPARING,
                  sim=sk_identify_variant_sim, timeout_s=15, generation=2, not_implemented_reason="no validated variant recognition yet"),
        # -- process -------------------------------------------------------------------------------------
        SkillSpec("iwis_pick_connector", "Pick an untested connector from the input tray with a precision two-finger grasp; "
                  "the grasp is verified.", "motion", params={"slot": SLOT, "hand": HAND}, capabilities=("arm_motion", "hand", "grasp_sensing"),
                  process_state=P.PICKING, sim=sk_pick_sim, physical=sk_pick_phys, preconditions=pre_pick,
                  status_physical=trajectory_status("pick"), trajectory="pick", timeout_s=90, moves=True),
        SkillSpec("iwis_verify_grasp", "Check with the hand sensors whether the hand holds the connector.", "perception",
                  params={"hand": HAND, "expect": {"type": "string", "description": "expected component id"}},
                  capabilities=("grasp_sensing",), process_state=P.VERIFYING_GRASP, sim=sk_verify_grasp, physical=sk_verify_grasp,
                  status_physical=lambda app: (SkillStatus.REQUIRES_CALIBRATION, "grasp thresholds not calibrated")
                  if physical_thresholds_missing(app) else (SkillStatus.READY_FOR_TEST, "hand sensor thresholds set"), timeout_s=15),
        SkillSpec("iwis_orient_connector", "Turn the held connector so its metal pins point up.", "motion", params=hand_opt,
                  capabilities=("arm_motion",), process_state=P.ORIENTING, sim=sk_orient_sim, physical=sk_orient_phys,
                  preconditions=pre_orient, status_physical=trajectory_status("orient"), trajectory="orient", timeout_s=60, moves=True),
        SkillSpec("iwis_insert_connector", "Insert the held connector into the keyed test fixture (orienting it pins-up first if "
                  "that is not confirmed yet); the insertion is verified.",
                  "motion", params=hand_opt, capabilities=("arm_motion", "machine_interface"), process_state=P.INSERTING,
                  sim=sk_insert_sim, physical=sk_insert_phys, preconditions=pre_insert,
                  status_physical=trajectory_status("insert", _need_frames("fixture")), trajectory="insert", timeout_s=90, moves=True),
        SkillSpec("iwis_verify_insertion", "Verify that the connector is seated in the fixture (machine LOADED).", "perception",
                  capabilities=("machine_interface",), process_state=P.VERIFYING_INSERTION, sim=sk_verify_insertion,
                  physical=sk_verify_insertion, status_physical=_machine_status, timeout_s=15),
        SkillSpec("iwis_release_connector", "Open the hand to let go of the connector in the fixture.", "motion", params=hand_opt,
                  capabilities=("hand",), process_state=P.RETRACTING, sim=sk_release_sim, physical=sk_release_phys,
                  preconditions=pre_release, status_physical=trajectory_status("release"), trajectory="release", timeout_s=20, moves=True),
        SkillSpec("iwis_retract_from_machine", "Withdraw the hand from the monitored machine workspace (releasing a connector seated in the fixture first).", "motion", params=hand_opt,
                  capabilities=("arm_motion",), process_state=P.RETRACTING, sim=sk_retract_sim, physical=sk_retract_phys,
                  status_physical=trajectory_status("retract"), trajectory="retract", timeout_s=60, moves=True),
        SkillSpec("iwis_press_start_button", "Press the green start button; succeeds only when the machine reports that it runs.",
                  "motion", capabilities=("arm_motion", "machine_interface"), process_state=P.STARTING_TEST, sim=sk_press_sim,
                  physical=sk_press_phys, preconditions=pre_press,
                  status_physical=trajectory_status("press_button", _need_frames("start_button")), trajectory="press_button",
                  timeout_s=60, moves=True),
        SkillSpec("iwis_wait_for_test_completion", "Wait for the machine's completion signal and read the test result (OK / NIO).",
                  "perception", capabilities=("machine_interface",), process_state=P.WAITING_FOR_TEST, sim=sk_wait, physical=sk_wait,
                  preconditions=pre_wait, status_physical=_machine_status, timeout_s=None),
        SkillSpec("iwis_remove_connector", "Take the tested (OK) connector out of the machine when access is permitted.", "motion",
                  params=hand_opt, capabilities=("arm_motion", "hand", "machine_interface"), process_state=P.REMOVING,
                  sim=sk_remove_sim, physical=sk_remove_phys, preconditions=pre_remove,
                  status_physical=trajectory_status("remove", _need_frames("extraction")), trajectory="remove", timeout_s=90, moves=True),
        SkillSpec("iwis_place_connector", "Place the held, accepted connector into an output tray position.", "motion",
                  params={"slot": SLOT, "hand": HAND}, capabilities=("arm_motion", "hand"), process_state=P.PLACING,
                  sim=sk_place_sim, physical=sk_place_phys, preconditions=pre_place,
                  status_physical=trajectory_status("place"), trajectory="place", timeout_s=90, moves=True),
        # -- composite -------------------------------------------------------------------------------------
        SkillSpec("iwis_load_machine", "Pick, orient, insert, release and withdraw: load the machine with one connector.", "composite",
                  params={"slot": SLOT, "hand": HAND}, process_state=P.PREPARING, modes=COMP, sim=sk_load_machine, physical=sk_load_machine,
                  preconditions=pre_load, status_physical=_composite_status("iwis_pick_connector", "iwis_orient_connector",
                  "iwis_insert_connector", "iwis_release_connector", "iwis_retract_from_machine"), timeout_s=None, moves=True),
        SkillSpec("iwis_start_test", "Check the operating conditions and press the start button.", "composite",
                  process_state=P.PREPARING, modes=COMP, sim=sk_start_test, physical=sk_start_test, preconditions=pre_press,
                  status_physical=_composite_status("iwis_press_start_button"), timeout_s=None, moves=True),
        SkillSpec("iwis_unload_machine", "Remove the tested connector and place it in the output tray.", "composite",
                  params={"output_slot": SLOT, "hand": HAND}, process_state=P.PREPARING, modes=COMP, sim=sk_unload_machine,
                  physical=sk_unload_machine, preconditions=pre_remove,
                  status_physical=_composite_status("iwis_remove_connector", "iwis_place_connector"), timeout_s=None, moves=True),
        SkillSpec("iwis_run_cycle", "One complete cycle: load, start, wait for the result, unload an accepted connector.", "composite",
                  params={"input_slot": SLOT, "output_slot": SLOT, "hand": HAND}, process_state=P.PREPARING, modes=COMP,
                  sim=sk_run_cycle, physical=sk_run_cycle, preconditions=lambda ctx, input_slot=None, output_slot=None, hand=None:
                  pre_load(ctx, input_slot, hand),
                  status_physical=_composite_status("iwis_load_machine", "iwis_start_test", "iwis_wait_for_test_completion",
                                                    "iwis_unload_machine"), timeout_s=None, moves=True),
        SkillSpec("iwis_run_tray", "Process every connector of the input tray, one cycle after the other.", "composite",
                  params={"hand": HAND, "max_cycles": {"type": "integer", "minimum": 1, "maximum": 40}}, process_state=P.PREPARING,
                  modes=COMP, sim=sk_run_tray, preconditions=pre_run_tray, timeout_s=None, generation=2, moves=True,
                  not_implemented_reason="needs per-slot targets (Generation 2 tray calibration and slot-relative motion)"),
        SkillSpec("iwis_exchange_trays", "Exchange an empty input tray / a full output tray (Generation 3).", "composite",
                  modes=COMP, timeout_s=None, generation=3, moves=True, not_implemented_reason="Generation 3: not implemented"),
        SkillSpec("iwis_stack_tray", "Stack a tray on the pallet, four per layer (Generation 3).", "composite", modes=COMP,
                  timeout_s=None, generation=3, moves=True, not_implemented_reason="Generation 3: not implemented"),
        SkillSpec("iwis_run_production", "Autonomous production with material handling (Generation 3).", "composite", modes=COMP,
                  timeout_s=None, generation=3, moves=True, not_implemented_reason="Generation 3: not implemented"),
    ]
    return {s.name: s for s in specs}


def physical_thresholds_missing(app: Any) -> bool:
    kind = app.adapter.hand_type() if app.adapter else "inspire"
    keys = ("grasp_min_force", "grasp_min_angle_gap") if kind == "inspire" else ("dex3_grasp_min_pressure",)
    return any(app.calibration.param(k) is None for k in keys)
