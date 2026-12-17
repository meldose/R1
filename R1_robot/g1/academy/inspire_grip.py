"""Inspire RH56 hand for the V2 grasp pipeline (sorting / delivery).

``InspireGrip`` has the interface of ``grasp_pipeline_v2.Dex3Grip`` that
``sorting_backup_v2.SorterV2`` and ``GraspPipelineV2`` use (close/open/
close_neutral/retained/load_reference/load_change/record_baseline/
tactile_deltas/snapshot/motor_health/finger_check/cool_down/revive/release,
holding, start_hold/stop_hold, event, cmd_lock), driven through
``sdk_wrapper.G1.get_inspire_tactile`` / ``move_inspire_hand`` (serial by
default, see the dashboard's "Inspire hand interface" setting).

How a grasp is judged (the RH56 has finger force sensors, no tactile skin):
  * the fingers are closed with the hand's own force limit (``grip_force``):
    a finger that meets the object stops there and keeps pressing;
  * kinematic evidence: fingers that stopped clearly short of closed
    (angle >= ``block_min_angle``; a finger closing on nothing reaches ~0);
  * force evidence: per-finger force change against the baseline taken with
    the open hand (``contact_force``/``firm_force``).  A fist closed on
    nothing also shows large forces, so force alone never verifies a grasp.

``InspireGraspPipeline`` is GraspPipelineV2 with this grip on the sort arm.
The arm geometry (``SortV2Config.hand``: palm offset, capture zone, finger
radius) is the Dex3's unless overridden: calibrate it for the Inspire hand.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, fields
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import grasp_pipeline_v2
from grasp_pipeline_v2 import GripResult

# DOF order of the hand: little, ring, middle, index, thumb bend, thumb rotation (1000 = open/straight;
# thumb rotation reversed: 0 = beside the hand, 1000 = across the palm).
INSPIRE_JOINT_NAMES = ["little", "ring", "middle", "index", "thumb_bend", "thumb_rotation"]
FINGERS = (0, 1, 2, 3)
THUMB_BEND, THUMB_ROT = 4, 5
OPEN = [1000, 1000, 1000, 1000, 1000, 0]
CLOSED = [0, 0, 0, 0, 0, 1000]


@dataclass
class InspireGripTuning:
    transport: Optional[str] = None      # None: sdk_wrapper.INSPIRE_TRANSPORT (the dashboard setting)
    grip_force: int = 500                # hand force limit while grasping (0..1000)
    move_force: int = 300                # force limit for opening / free moves
    # Moves are one target write (sdk_wrapper.move_inspire_hand): the hand's own per-joint speeds are
    # set so every joint arrives in the stage time below, which keeps the motion smooth; `speed` only
    # applies to a zero-duration move.
    speed: int = 400
    close_s: float = 1.2                 # closing stage (fingers + thumb bend onto the object)
    open_s: float = 1.0                  # each opening stage
    rotate_s: float = 0.6                # thumb rotation stage
    settle_s: float = 0.4                # wait after closing before judging
    block_min_angle: int = 120           # finger stopped above this (target 0) = blocked by the object
    min_blocked: int = 2                 # blocked fingers/thumb needed for kinematic evidence
    contact_force: float = 150.0         # per-finger force change counted as contact
    firm_force: float = 400.0
    min_contacts: int = 2
    reach_tolerance: int = 80            # open/close counts as reached within this
    thumb_rest_angle: int = 450          # empty fist: the thumb bend stops on the curled fingers below this
    slip_angle: int = 60                 # a blocked finger closing further than this = object slipping
    temp_warn_c: float = 60.0
    temp_limit_c: float = 70.0


def tuning_from(values: Optional[Dict[str, Any]]) -> InspireGripTuning:
    t = InspireGripTuning()
    for f in fields(t):
        if values and f.name in values:
            setattr(t, f.name, type(getattr(t, f.name))(values[f.name]) if getattr(t, f.name) is not None
                    else values[f.name])
    return t


class InspireGrip:
    def __init__(self, robot: Any, side: str, cfg: Any, diag: Callable[..., None],
                 tuning: Optional[InspireGripTuning] = None) -> None:
        self.robot = robot
        self.side = side
        self.cfg = cfg
        self.diag = diag
        self.t = tuning or InspireGripTuning()
        self.open_t = list(OPEN)
        self.closed_t = list(CLOSED)
        self.movable = list(range(6))
        self.baseline: Optional[List[float]] = None
        self.baseline_ts = 0.0
        self.last_grip: Optional[GripResult] = None
        self._holding = False
        self._blocked: List[int] = []
        self.last_snapshot_error = ""
        self.last_state_warnings: List[str] = ["hand sensor state has not been read yet"]
        self.event: Callable[[str, str], None] = lambda kind, message: None
        self.cmd_lock = threading.RLock()

    # -- sensing ----------------------------------------------------------
    def snapshot(self, max_age_s: float = 0.5) -> Optional[Dict[str, Any]]:
        try:
            snap = self.robot.get_inspire_tactile(self.side, transport=self.t.transport)
        except Exception as exc:
            self.last_snapshot_error = f"{type(exc).__name__}: {exc}"
            self.last_state_warnings = [f"hand state read failed: {self.last_snapshot_error}"]
            return None
        if not isinstance(snap, dict) or not snap.get("ok"):
            detail = snap.get("error") if isinstance(snap, dict) else "invalid response"
            self.last_snapshot_error = str(detail or "hand returned no state")
            self.last_state_warnings = [f"hand state read failed: {self.last_snapshot_error}"]
            return None
        self.last_snapshot_error = ""
        self.last_state_warnings = [str(v) for v in snap.get("state_warnings", [])]
        snap = dict(snap)
        snap["q"] = [float(v) for v in snap["angles"]]
        snap["dq"] = [0.0] * 6
        return snap

    def record_baseline(self, duration_s: float) -> Optional[List[float]]:
        samples: List[List[float]] = []
        deadline = time.time() + max(0.05, duration_s)
        while time.time() < deadline or not samples:
            snap = self.snapshot()
            if snap is not None:
                samples.append([float(v) for v in snap["forces"]])
            if time.time() > deadline + 1.0:
                break
            time.sleep(0.03)
        if not samples:
            self.baseline = None
            return None
        self.baseline = [sum(s[i] for s in samples) / len(samples) for i in range(6)]
        self.baseline_ts = time.time()
        return self.baseline

    def tactile_deltas(self, snap: Optional[Dict[str, Any]]) -> Optional[List[float]]:
        """Per-finger force change against the open-hand baseline."""
        if snap is None or self.baseline is None:
            return None
        return [abs(float(f) - b) for f, b in zip(snap["forces"], self.baseline)]

    def closure_of(self, j: int, q: float) -> float:
        o, c = self.open_t[j], self.closed_t[j]
        return (q - o) / (c - o) if c != o else 0.0

    def motor_health(self, snap: Optional[Dict[str, Any]]) -> Tuple[List[str], List[str]]:
        faults: List[str] = []
        warns: List[str] = []
        if snap is None:
            return faults, warns
        for name, temp, errs in zip(INSPIRE_JOINT_NAMES, snap.get("temperatures_c") or [], snap.get("errors") or [[]] * 6):
            if temp >= self.t.temp_limit_c:
                faults.append(f"{name} {temp:.0f} C")
            elif temp >= self.t.temp_warn_c:
                warns.append(f"{name} {temp:.0f} C")
            hard = [e for e in errs if e != "stall"]
            if hard:
                faults.append(f"{name}: {', '.join(hard)}")
            elif errs:
                warns.append(f"{name}: {', '.join(errs)}")
        return faults, warns

    # -- commands ----------------------------------------------------------
    def _move(self, target: Sequence[float], duration_s: float, force: int) -> Dict[str, Any]:
        result = self.robot.move_inspire_hand([int(v) for v in target], self.side, duration_s=duration_s,
                                              speed=self.t.speed, force=force, transport=self.t.transport)
        if not isinstance(result, dict) or not result.get("ok"):
            raise RuntimeError((result or {}).get("detail") or (result or {}).get("error") or "Inspire hand not answering")
        return result

    def _staged(self, stages: Sequence[Tuple[Any, ...]], force: int) -> Dict[str, Any]:
        """Each stage (joints, target, duration[, must_reach]) moves `joints` to the matching values
        of `target`; the others keep their measured angles.  A must_reach stage is checked before
        the next one starts: short of its target it is repeated once with twice the force and
        1.5x the time, and if it still falls short the sequence stops (RuntimeError).  The thumb
        rotation stalled at the gentle force in some arm orientations (gravity, friction) and the
        thumb then bent into the index finger."""
        result: Dict[str, Any] = {}
        for stage in stages:
            joints, target, duration = stage[0], stage[1], stage[2]
            must_reach = bool(stage[3]) if len(stage) > 3 else False
            for attempt in range(2 if must_reach else 1):
                snap = self.snapshot()
                if snap is None:
                    raise RuntimeError("no Inspire hand state" + (f": {self.last_snapshot_error}" if self.last_snapshot_error else ""))
                cmd = list(snap["q"])
                for j in joints:
                    cmd[j] = target[j]
                f = force if attempt == 0 else min(1000, 2 * force)
                result = self._move(cmd, duration if attempt == 0 else 1.5 * duration, f)
                if not must_reach:
                    break
                short = self._short_of(joints, target)
                if not short:
                    break
                if attempt == 0:
                    self.event("warn", f"Inspire {', '.join(short)}; repeating with force {min(1000, 2 * force)}")
                else:
                    raise RuntimeError(f"{', '.join(short)}: stopped before the next stage "
                                       "(the thumb would bend into the fingers)")
        return result

    def _short_of(self, joints: Sequence[int], target: Sequence[float]) -> List[str]:
        snap = self.snapshot()
        if snap is None:
            return ["no hand state"]
        return [f"{INSPIRE_JOINT_NAMES[j]} at {snap['q'][j]:.0f} (target {target[j]:.0f})" for j in joints
                if abs(snap["q"][j] - target[j]) > self.t.reach_tolerance]

    def _verified(self, target: Sequence[float], what: str, tolerance: Optional[Dict[int, int]] = None) -> Tuple[bool, str]:
        time.sleep(0.2)
        snap = self.snapshot()
        if snap is None:
            return False, f"{what}: no Inspire hand state"
        tol = {j: self.t.reach_tolerance for j in range(6)}
        tol.update(tolerance or {})
        off = [f"{INSPIRE_JOINT_NAMES[j]} at {snap['q'][j]:.0f}" for j in range(6)
               if abs(snap["q"][j] - target[j]) > tol[j]]
        self.diag(finger_positions=snap["q"], tactile_deltas=self.tactile_deltas(snap))
        return (not off), ("" if not off else f"{what}: {', '.join(off)} (target {list(target)})")

    def start_hold(self, cmd: List[float]) -> None:
        """The Inspire keeps its last target with the force limit by itself."""
        self._holding = True

    def stop_hold(self) -> None:
        pass  # nothing is streamed; the fingers keep their grip until opened

    @property
    def holding(self) -> bool:
        return self._holding

    def open(self, duration_s: float) -> Tuple[bool, str]:
        """Thumb straightens first (it lies over the curled fingers), then the
        fingers open and the thumb rotates out."""
        with self.cmd_lock:
            d = max(0.3, float(duration_s) / 2.0)
            try:
                self._staged([((THUMB_BEND,), OPEN, d, True), ((*FINGERS, THUMB_ROT), OPEN, d)], self.t.move_force)
            except Exception as exc:
                return False, f"opening: {exc}"
            ok, detail = self._verified(OPEN, "opening")
            if ok:
                self._holding = False
                self._blocked = []
                self.last_grip = None
            return ok, detail

    def close_neutral(self) -> Tuple[bool, str]:
        """Empty fist: thumb rotates across, fingers curl, thumb bends over them."""
        with self.cmd_lock:
            try:
                snap = self.snapshot()
                stages = []
                if snap is not None and snap["q"][THUMB_BEND] < OPEN[THUMB_BEND] - self.t.reach_tolerance:
                    # A bent thumb swings into the index finger when it rotates: straighten it first.
                    stages.append(((THUMB_BEND,), OPEN, self.t.rotate_s, True))
                stages += [((THUMB_ROT,), CLOSED, self.t.rotate_s, True), (FINGERS, CLOSED, self.t.close_s, True),
                           ((THUMB_BEND,), CLOSED, self.t.rotate_s)]
                self._staged(stages, self.t.move_force)
            except Exception as exc:
                return False, f"neutral close: {exc}"
            # The bent thumb comes to rest on the curled fingers (~115), not at 0.
            return self._verified(CLOSED, "neutral close", {THUMB_BEND: self.t.thumb_rest_angle})

    def release(self) -> None:
        """No limp mode on the Inspire: open the hand."""
        self.open(self.t.open_s * 2)

    def cool_down(self, cancel: threading.Event) -> Tuple[bool, str]:
        faults, _w = self.motor_health(self.snapshot())
        if not faults:
            return True, ""
        self.event("warn", f"Inspire hand faults ({', '.join(faults)}): opening and waiting to cool down")
        self.open(self.t.open_s * 2)
        deadline = time.time() + float(getattr(self.cfg.tuning, "finger_cooldown_max_s", 120.0))
        while time.time() < deadline and not cancel.is_set():
            cancel.wait(2.0)
            faults, _w = self.motor_health(self.snapshot())
            if not faults:
                return True, ""
        return False, f"Inspire hand still faulty: {', '.join(faults)}"

    def finger_check(self, cancel: threading.Event) -> Tuple[bool, str]:
        """No free-space wiggle needed (no stale motors): the hand answers and reports no faults."""
        ok, detail = self.cool_down(cancel)
        if not ok:
            return False, detail
        snap = self.snapshot()
        if snap is None:
            return False, "Inspire hand not answering"
        _f, warns = self.motor_health(snap)
        return True, "Inspire hand ok" + (f" ({'; '.join(warns)})" if warns else "")

    def revive(self, names: Sequence[str]) -> List[str]:
        return []

    # -- grasp ------------------------------------------------------------
    def _evidence(self, snap: Dict[str, Any]) -> Tuple[bool, bool, List[int], List[int], float]:
        """(force ok, kinematic ok, contact fingers, blocked fingers, max delta)."""
        t = self.t
        deltas = self.tactile_deltas(snap) or [0.0] * 6
        blocked = [j for j in (*FINGERS, THUMB_BEND) if snap["q"][j] - CLOSED[j] >= t.block_min_angle]
        contacts = [j for j in range(6) if deltas[j] >= t.contact_force]
        max_delta = max(deltas) if deltas else 0.0
        force_ok = len(contacts) >= t.min_contacts or max_delta >= t.firm_force
        kinematic = len(blocked) >= t.min_blocked
        return force_ok, kinematic, contacts, blocked, max_delta

    def close(self, cancel: threading.Event) -> GripResult:
        with self.cmd_lock:
            t = self.t
            snap = self.snapshot()
            if snap is None:
                return GripResult("no_feedback", False, detail="no Inspire hand state")
            if self.baseline is None or time.time() - self.baseline_ts > 20.0:
                self.record_baseline(0.3)
            try:
                # Thumb into opposition with the fingers still open, then wrap fingers and thumb together.
                self._staged([((THUMB_ROT,), CLOSED, t.rotate_s, True)], t.move_force)
                if cancel.is_set():
                    return GripResult("cancelled", False, detail="operator stop during closing")
                self._staged([((*FINGERS, THUMB_BEND), CLOSED, t.close_s)], t.grip_force)
            except Exception as exc:
                return GripResult("no_feedback", False, detail=f"closing: {exc}")
            self._holding = True
            time.sleep(t.settle_s)
            confirm_until = time.time() + float(getattr(self.cfg.tuning, "grip_confirm_s", 0.3))
            held_force = held_kin = True
            contacts: List[int] = []
            blocked: List[int] = []
            max_delta = 0.0
            snap = None
            while True:
                snap = self.snapshot()
                if snap is None:
                    return GripResult("no_feedback", False, detail="Inspire hand state lost while confirming")
                force_ok, kin, contacts, blocked, max_delta = self._evidence(snap)
                held_force &= force_ok
                held_kin &= kin
                if time.time() >= confirm_until:
                    break
                time.sleep(0.05)
            closure = sum(self.closure_of(j, snap["q"][j]) for j in FINGERS) / len(FINGERS)
            if held_kin and held_force:
                evidence = "tactile"
            elif held_kin:
                evidence = "kinematic"
            else:
                evidence = "none"
            names = [INSPIRE_JOINT_NAMES[j] for j in blocked]
            detail = (f"{evidence} evidence; blocked: {', '.join(names) or 'none'}; force contacts: "
                      f"{[INSPIRE_JOINT_NAMES[j] for j in contacts] or 'none'} (max change {max_delta:.0f}); "
                      f"angles {[int(v) for v in snap['q']]}")
            result = GripResult(evidence, evidence in ("tactile", "kinematic"), closure=closure, blocked=names,
                                contact_sensors=contacts, max_delta_raw=max_delta, hold_target=list(CLOSED), detail=detail)
            self.last_grip = result
            self._blocked = list(blocked)
            self._blocked_q = {j: snap["q"][j] for j in blocked}
            self.diag(finger_positions=snap["q"], finger_targets=list(CLOSED), grip_fraction=closure,
                      tactile_deltas=self.tactile_deltas(snap), grasp_status=detail)
            return result

    def load_reference(self) -> Optional[Dict[str, Any]]:
        snap = self.snapshot()
        if snap is None:
            return None
        return {"q": list(snap["q"]), "tactile": self.tactile_deltas(snap)}

    def load_change(self, ref: Optional[Dict[str, Any]]) -> str:
        snap = self.snapshot()
        if ref is None or snap is None:
            return ""
        for j in self._blocked:
            moved = abs(snap["q"][j] - ref["q"][j])
            if moved >= self.t.slip_angle:
                return f"{INSPIRE_JOINT_NAMES[j]} moved {moved:.0f} (object pushed in the hand)"
        now, before = self.tactile_deltas(snap), ref.get("tactile")
        if now and before:
            for j, (a, b) in enumerate(zip(now, before)):
                if max(a, b) >= self.t.contact_force and abs(a - b) >= max(self.t.contact_force, 0.4 * max(a, b)):
                    return f"{INSPIRE_JOINT_NAMES[j]} force changed {b:.0f} -> {a:.0f}"
        return ""

    def retained(self) -> Tuple[Optional[bool], str]:
        grip = self.last_grip
        snap = self.snapshot()
        if grip is None or snap is None:
            return None, "no grip / no Inspire feedback"
        force_ok, kin, contacts, blocked, max_delta = self._evidence(snap)
        self.diag(finger_positions=snap["q"], tactile_deltas=self.tactile_deltas(snap))
        slipped = [INSPIRE_JOINT_NAMES[j] for j, q in getattr(self, "_blocked_q", {}).items()
                   if q - snap["q"][j] >= self.t.slip_angle]
        if kin and not slipped:
            return True, f"fingers still blocked by the object ({', '.join(INSPIRE_JOINT_NAMES[j] for j in blocked)})"
        return False, ("fingers closed further: " + ", ".join(slipped) if slipped
                       else "fingers closed past the contact point (object slipped)")


class InspireGraspPipeline(grasp_pipeline_v2.GraspPipelineV2):
    """GraspPipelineV2 with the Inspire RH56 on the sort arm."""

    grip_tuning: Optional[InspireGripTuning] = None

    def _build_arm(self, arm: str) -> None:
        super()._build_arm(arm)
        self.grip = InspireGrip(self.robot, arm, self.cfg, self.diag, self.grip_tuning)
