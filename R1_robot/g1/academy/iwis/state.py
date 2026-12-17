"""Enums, explicit transition tables and the authoritative state manager.

The state manager, not the chat history, is the physical truth the chat and the UI see.
Every value separates what was *commanded* from what was *observed / verified*: a motion
that finished is only a commanded state until a verification confirms the effect.
After a stop, a fault or an application restart, anything that may have changed while
nobody watched becomes UNKNOWN until it is verified again.
"""
from __future__ import annotations

import threading
import time
from enum import Enum
from typing import Any, Callable


class OperatingMode(str, Enum):
    SIMULATION = "SIMULATION"   # no physical robot commands at all
    TEACH = "TEACH"             # manual control, recording, calibration; no process execution
    STEP = "STEP"               # single validated skills, operator confirmation, pre/postconditions
    AUTOMATIC = "AUTOMATIC"     # predefined validated workflows only


class SkillStatus(str, Enum):
    NOT_IMPLEMENTED = "NOT_IMPLEMENTED"
    SIMULATION_ONLY = "SIMULATION_ONLY"
    REQUIRES_CALIBRATION = "REQUIRES_CALIBRATION"
    READY_FOR_TEST = "READY_FOR_TEST"
    VALIDATED = "VALIDATED"


PHYSICALLY_EXECUTABLE = (SkillStatus.READY_FOR_TEST, SkillStatus.VALIDATED)


class MachineState(str, Enum):
    UNKNOWN = "UNKNOWN"
    READY = "READY"
    LOADED = "LOADED"
    RUNNING = "RUNNING"
    COMPLETE_OK = "COMPLETE_OK"
    COMPLETE_NIO = "COMPLETE_NIO"
    BLOCKED = "BLOCKED"
    FAULT = "FAULT"


class ComponentState(str, Enum):
    UNKNOWN = "UNKNOWN"
    IN_INPUT_TRAY = "IN_INPUT_TRAY"
    HELD_BY_LEFT_HAND = "HELD_BY_LEFT_HAND"
    HELD_BY_RIGHT_HAND = "HELD_BY_RIGHT_HAND"
    IN_MACHINE = "IN_MACHINE"
    TESTING = "TESTING"
    TESTED_OK = "TESTED_OK"
    TESTED_NIO = "TESTED_NIO"
    IN_OUTPUT_TRAY = "IN_OUTPUT_TRAY"
    LOST = "LOST"


class ProcessState(str, Enum):
    IDLE = "IDLE"
    PREPARING = "PREPARING"
    PICKING = "PICKING"
    VERIFYING_GRASP = "VERIFYING_GRASP"
    ORIENTING = "ORIENTING"
    INSERTING = "INSERTING"
    VERIFYING_INSERTION = "VERIFYING_INSERTION"
    RETRACTING = "RETRACTING"
    STARTING_TEST = "STARTING_TEST"
    WAITING_FOR_TEST = "WAITING_FOR_TEST"
    REMOVING = "REMOVING"
    PLACING = "PLACING"
    COMPLETED = "COMPLETED"
    PAUSED = "PAUSED"
    CANCELLING = "CANCELLING"
    CANCELLED = "CANCELLED"
    FAULT = "FAULT"


class SlotState(str, Enum):
    UNKNOWN = "UNKNOWN"
    EMPTY = "EMPTY"
    OCCUPIED = "OCCUPIED"
    RESERVED = "RESERVED"
    IN_PROCESS = "IN_PROCESS"
    PROCESSED = "PROCESSED"
    FAILED = "FAILED"


HELD = {"left": ComponentState.HELD_BY_LEFT_HAND, "right": ComponentState.HELD_BY_RIGHT_HAND}
HANDS = ("left", "right")


class TransitionError(RuntimeError):
    pass


# ---------------------------------------------------------------------------
# Transition tables
# ---------------------------------------------------------------------------

P = ProcessState
_ACTIVE = {P.PREPARING, P.PICKING, P.VERIFYING_GRASP, P.ORIENTING, P.INSERTING, P.VERIFYING_INSERTION, P.RETRACTING,
           P.STARTING_TEST, P.WAITING_FOR_TEST, P.REMOVING, P.PLACING}
# Which working states may follow which.  Step mode runs single skills from IDLE / COMPLETED,
# so every working state can be entered from there; inside a run the order is the process order.
_NEXT_WORK: dict[ProcessState, set[ProcessState]] = {
    P.PREPARING: {P.PICKING, P.REMOVING, P.STARTING_TEST, P.PLACING, P.INSERTING, P.RETRACTING, P.PREPARING},
    P.PICKING: {P.VERIFYING_GRASP, P.ORIENTING, P.PREPARING},
    P.VERIFYING_GRASP: {P.ORIENTING, P.INSERTING, P.PICKING, P.PLACING, P.PREPARING, P.RETRACTING},
    P.ORIENTING: {P.INSERTING, P.VERIFYING_GRASP, P.PREPARING},
    P.INSERTING: {P.VERIFYING_INSERTION, P.ORIENTING, P.PREPARING},
    P.VERIFYING_INSERTION: {P.RETRACTING, P.INSERTING, P.PREPARING},
    P.RETRACTING: {P.STARTING_TEST, P.PLACING, P.PREPARING, P.PICKING},
    P.STARTING_TEST: {P.WAITING_FOR_TEST, P.RETRACTING, P.PREPARING},
    P.WAITING_FOR_TEST: {P.REMOVING, P.PREPARING, P.PICKING},
    P.REMOVING: {P.VERIFYING_GRASP, P.PLACING, P.PREPARING},
    P.PLACING: {P.RETRACTING, P.PREPARING, P.PICKING},
}
PROCESS_TRANSITIONS: dict[ProcessState, set[ProcessState]] = {
    P.IDLE: set(_ACTIVE),
    P.COMPLETED: set(_ACTIVE) | {P.IDLE},
    P.PAUSED: set(_ACTIVE) | {P.CANCELLING, P.IDLE},
    P.CANCELLING: {P.CANCELLED, P.FAULT},
    P.CANCELLED: {P.IDLE},
    P.FAULT: {P.IDLE},     # only through an operator acknowledgement
}
for _state, _next in _NEXT_WORK.items():
    PROCESS_TRANSITIONS[_state] = set(_next) | {P.COMPLETED, P.PAUSED, P.CANCELLING, P.FAULT}

M = MachineState
MACHINE_TRANSITIONS: dict[MachineState, set[MachineState]] = {
    M.UNKNOWN: set(M),
    M.READY: {M.READY, M.LOADED, M.UNKNOWN, M.FAULT, M.BLOCKED},
    M.LOADED: {M.LOADED, M.RUNNING, M.READY, M.UNKNOWN, M.FAULT, M.BLOCKED},
    M.RUNNING: {M.RUNNING, M.COMPLETE_OK, M.COMPLETE_NIO, M.FAULT, M.BLOCKED, M.UNKNOWN},
    M.COMPLETE_OK: {M.COMPLETE_OK, M.READY, M.UNKNOWN, M.FAULT},
    M.COMPLETE_NIO: {M.COMPLETE_NIO, M.READY, M.BLOCKED, M.UNKNOWN, M.FAULT},
    M.BLOCKED: {M.BLOCKED, M.READY, M.UNKNOWN, M.FAULT},
    M.FAULT: {M.FAULT, M.READY, M.UNKNOWN},
}

C = ComponentState
COMPONENT_TRANSITIONS: dict[ComponentState, set[ComponentState]] = {
    C.UNKNOWN: set(C),
    C.IN_INPUT_TRAY: {C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND, C.LOST, C.UNKNOWN},
    C.HELD_BY_LEFT_HAND: {C.IN_MACHINE, C.IN_INPUT_TRAY, C.IN_OUTPUT_TRAY, C.HELD_BY_RIGHT_HAND, C.LOST, C.UNKNOWN},
    C.HELD_BY_RIGHT_HAND: {C.IN_MACHINE, C.IN_INPUT_TRAY, C.IN_OUTPUT_TRAY, C.HELD_BY_LEFT_HAND, C.LOST, C.UNKNOWN},
    C.IN_MACHINE: {C.TESTING, C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND, C.LOST, C.UNKNOWN},
    C.TESTING: {C.TESTED_OK, C.TESTED_NIO, C.UNKNOWN},
    C.TESTED_OK: {C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND, C.UNKNOWN},
    C.TESTED_NIO: {C.UNKNOWN},       # the machine removes rejected components itself
    C.IN_OUTPUT_TRAY: {C.UNKNOWN},
    C.LOST: {C.UNKNOWN},
}

S = SlotState
SLOT_TRANSITIONS: dict[SlotState, set[SlotState]] = {
    S.UNKNOWN: set(S),
    S.EMPTY: {S.OCCUPIED, S.RESERVED, S.UNKNOWN, S.EMPTY},
    S.OCCUPIED: {S.RESERVED, S.IN_PROCESS, S.EMPTY, S.UNKNOWN, S.OCCUPIED, S.FAILED},
    S.RESERVED: {S.IN_PROCESS, S.OCCUPIED, S.EMPTY, S.UNKNOWN, S.FAILED},
    S.IN_PROCESS: {S.PROCESSED, S.FAILED, S.OCCUPIED, S.EMPTY, S.UNKNOWN},
    S.PROCESSED: {S.UNKNOWN, S.EMPTY, S.OCCUPIED},
    S.FAILED: {S.UNKNOWN, S.OCCUPIED, S.EMPTY},
}


def check_transition(table: dict[Any, set[Any]], old: Any, new: Any, what: str) -> None:
    if new not in table.get(old, set()):
        raise TransitionError(f"{what}: {old.value} -> {new.value} is not an allowed transition")


# ---------------------------------------------------------------------------
# State manager
# ---------------------------------------------------------------------------

class Component:
    _seq = 0

    def __init__(self, variant: str | None, source_slot: int | None, state: ComponentState) -> None:
        Component._seq += 1
        self.id = f"C{int(time.time()) % 100000:05d}-{Component._seq}"
        self.variant = variant
        self.source_slot = source_slot
        self.state = state
        self.result: str | None = None      # "OK" / "NIO"
        self.output_slot: int | None = None
        self.history: list[tuple[float, str]] = [(time.time(), state.value)]

    def to_dict(self) -> dict[str, Any]:
        return {"id": self.id, "variant": self.variant, "source_slot": self.source_slot, "state": self.state.value,
                "result": self.result, "output_slot": self.output_slot}


def _hand_record() -> dict[str, Any]:
    return {"commanded_grip": None,      # "open" / "closed" / a grasp type, as last commanded
            "grasp_type": None,          # the selected grasp type
            "holding": None,             # component id held (verified), None = empty (verified), "UNKNOWN"
            "holding_verified": False,   # whether `holding` was verified by a sensor or the operator
            "verified_by": None, "verified_at": None}


class StateManager:
    """Thread-safe authoritative state.  ``on_event(event)`` is called for every change."""

    def __init__(self, physical: bool, on_event: Callable[[dict[str, Any]], None] | None = None) -> None:
        self.lock = threading.RLock()
        self.physical = physical
        self.on_event = on_event
        self.mode = OperatingMode.SIMULATION
        self.process = ProcessState.IDLE
        self.process_since = time.time()
        self.active_skill: str | None = None
        self.active_task: str | None = None
        self.current_input_slot: int | None = None
        self.current_output_slot: int | None = None
        self.hands = {h: _hand_record() for h in HANDS}
        self.machine = MachineState.UNKNOWN
        self.machine_source = "none"
        self.machine_since = time.time()
        self.machine_result: str | None = None
        self.machine_cycle_started: float | None = None
        self.machine_cycle_ended: float | None = None
        self.components: dict[str, Component] = {}
        self.faults: list[dict[str, Any]] = []     # active, until acknowledged
        self.cancel_requested = False
        self.pause_requested = False
        self.last_error: dict[str, Any] | None = None
        self.events: list[dict[str, Any]] = []
        self.counters = {"cycles_completed": 0, "grasps_ok": 0, "grasps_failed": 0, "insertions_ok": 0,
                         "insertions_failed": 0, "accepted": 0, "rejected": 0, "interruptions": 0,
                         "failed_operations": 0, "manual_interventions": 0}
        self.cycle_times: list[float] = []
        self.handling_times: list[float] = []
        self.machine_times: list[float] = []
        self.run_started: float | None = None

    # -- events -------------------------------------------------------------
    def event(self, kind: str, message: str, **data: Any) -> dict[str, Any]:
        entry = {"t": time.time(), "kind": kind, "message": message, **data}
        with self.lock:
            self.events.append(entry)
            del self.events[:-500]
        if self.on_event is not None:
            try:
                self.on_event(entry)
            except Exception:
                pass
        return entry

    # -- process ------------------------------------------------------------
    def set_process(self, new: ProcessState, reason: str = "") -> None:
        with self.lock:
            old = self.process
            if old == new:
                return
            check_transition(PROCESS_TRANSITIONS, old, new, "process")
            self.process, self.process_since = new, time.time()
        self.event("process", f"{old.value} -> {new.value}" + (f" ({reason})" if reason else ""), old=old.value, new=new.value)

    def force_process(self, new: ProcessState, reason: str) -> None:
        """Fault / cancel paths: leave any state for FAULT, CANCELLING, CANCELLED (never a working state)."""
        if new not in (P.FAULT, P.CANCELLING, P.CANCELLED, P.IDLE, P.PAUSED, P.COMPLETED):
            raise TransitionError(f"force_process cannot enter {new.value}")
        with self.lock:
            old = self.process
            self.process, self.process_since = new, time.time()
        if old != new:
            self.event("process", f"{old.value} -> {new.value} ({reason})", old=old.value, new=new.value)

    def raise_fault(self, code: str, message: str, **data: Any) -> None:
        with self.lock:
            self.faults.append({"t": time.time(), "code": code, "message": message, **data})
            self.last_error = {"t": time.time(), "code": code, "message": message, **data}
        self.force_process(P.FAULT, f"{code}: {message}")
        self.event("fault", f"{code}: {message}", code=code)

    def acknowledge_faults(self, by: str) -> int:
        with self.lock:
            count = len(self.faults)
            self.faults = []
            if self.process == P.FAULT:
                self.process, self.process_since = P.IDLE, time.time()
            self.counters["manual_interventions"] += 1 if count else 0
        self.event("operator", f"{count} fault(s) acknowledged by {by}; process IDLE")
        return count

    # -- machine ------------------------------------------------------------
    def observe_machine(self, state: MachineState, source: str, result: str | None = None) -> str | None:
        """Records the machine state an interface reported.  Returns a warning text when the
        report is not an allowed transition (the state is then UNKNOWN: inconsistent status)."""
        warning = None
        with self.lock:
            old = self.machine
            if state not in MACHINE_TRANSITIONS.get(old, set()):
                warning = f"inconsistent machine status: {old.value} -> {state.value} reported by {source}"
                state = M.UNKNOWN
            if state == M.RUNNING and old != M.RUNNING:
                self.machine_cycle_started, self.machine_cycle_ended = time.time(), None
            if state in (M.COMPLETE_OK, M.COMPLETE_NIO) and old == M.RUNNING:
                self.machine_cycle_ended = time.time()
                if self.machine_cycle_started:
                    self.machine_times.append(self.machine_cycle_ended - self.machine_cycle_started)
            changed = old != state or self.machine_source != source
            self.machine, self.machine_source = state, source
            if old != state:
                self.machine_since = time.time()
            if result is not None:
                self.machine_result = result
        if warning:
            self.event("warning", warning)
        elif changed:
            self.event("machine", f"{old.value} -> {state.value} ({source})", old=old.value, new=state.value)
        return warning

    # -- hands --------------------------------------------------------------
    def set_hand_command(self, hand: str, grip: str) -> None:
        with self.lock:
            self.hands[hand]["commanded_grip"] = grip
        self.event("hand", f"{hand} hand commanded: {grip}")

    def set_hand_holding(self, hand: str, component_id: str | None | object, verified_by: str | None) -> None:
        """component id, None (empty) or "UNKNOWN".  verified_by=None: not verified."""
        with self.lock:
            rec = self.hands[hand]
            rec["holding"] = component_id
            rec["holding_verified"] = verified_by is not None and component_id != "UNKNOWN"
            rec["verified_by"], rec["verified_at"] = verified_by, time.time() if verified_by else None
        what = "empty" if component_id is None else str(component_id)
        self.event("hand", f"{hand} hand: {what}" + (f" (verified by {verified_by})" if verified_by else " (not verified)"))

    def holding(self, hand: str) -> Any:
        with self.lock:
            return self.hands[hand]["holding"]

    # -- components ---------------------------------------------------------
    def new_component(self, variant: str | None, source_slot: int | None) -> Component:
        comp = Component(variant, source_slot, C.IN_INPUT_TRAY)
        with self.lock:
            self.components[comp.id] = comp
        return comp

    def move_component(self, comp_id: str, new: ComponentState, reason: str = "") -> Component:
        with self.lock:
            comp = self.components[comp_id]
            check_transition(COMPONENT_TRANSITIONS, comp.state, new, f"component {comp_id}")
            old, comp.state = comp.state, new
            comp.history.append((time.time(), new.value))
        self.event("component", f"{comp_id}: {old.value} -> {new.value}" + (f" ({reason})" if reason else ""))
        return comp

    def component_in(self, *states: ComponentState) -> Component | None:
        with self.lock:
            for comp in reversed(list(self.components.values())):
                if comp.state in states:
                    return comp
        return None

    # -- uncertainty ----------------------------------------------------------
    def mark_uncertain(self, reason: str) -> list[str]:
        """After a stop / fault / restart: what may have changed unobserved becomes UNKNOWN."""
        changed = []
        with self.lock:
            for hand, rec in self.hands.items():
                if rec["holding"] is not None or rec["commanded_grip"] not in (None, "open"):
                    if rec["holding"] != "UNKNOWN":
                        rec.update(holding="UNKNOWN", holding_verified=False, verified_by=None, verified_at=None)
                        changed.append(f"{hand} hand")
            if self.machine not in (M.UNKNOWN,):
                self.machine, self.machine_source, self.machine_since = M.UNKNOWN, "uncertain", time.time()
                changed.append("machine")
            for comp in self.components.values():
                if comp.state in (C.HELD_BY_LEFT_HAND, C.HELD_BY_RIGHT_HAND, C.IN_MACHINE, C.TESTING):
                    comp.state = C.UNKNOWN
                    comp.history.append((time.time(), C.UNKNOWN.value))
                    changed.append(f"component {comp.id}")
        if changed:
            self.event("uncertain", f"{reason}: now UNKNOWN until verified: {', '.join(changed)}")
        return changed

    def unknowns(self) -> list[str]:
        """Physical states that must be verified before a process may continue."""
        out = []
        with self.lock:
            for hand, rec in self.hands.items():
                if rec["holding"] == "UNKNOWN":
                    out.append(f"{hand} hand occupancy")
            if self.machine == M.UNKNOWN:
                out.append("machine state")
            out += [f"component {c.id}" for c in self.components.values() if c.state == C.UNKNOWN]
        return out

    # -- snapshot -------------------------------------------------------------
    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            now = time.time()
            cycle_elapsed = None
            if self.machine_cycle_started and self.machine == M.RUNNING:
                cycle_elapsed = now - self.machine_cycle_started
            elif self.machine_cycle_started and self.machine_cycle_ended:
                cycle_elapsed = self.machine_cycle_ended - self.machine_cycle_started
            avg = lambda xs: round(sum(xs) / len(xs), 2) if xs else None  # noqa: E731
            return {
                "mode": self.mode.value, "physical": self.physical,
                "process": self.process.value, "process_since": self.process_since,
                "active_skill": self.active_skill, "active_task": self.active_task,
                "input_slot": self.current_input_slot, "output_slot": self.current_output_slot,
                "hands": {h: dict(r) for h, r in self.hands.items()},
                "machine": {"state": self.machine.value, "source": self.machine_source, "since": self.machine_since,
                            "result": self.machine_result, "cycle_elapsed_s": None if cycle_elapsed is None else round(cycle_elapsed, 1)},
                "components": [c.to_dict() for c in list(self.components.values())[-12:]],
                "faults": list(self.faults), "last_error": self.last_error,
                "cancel_requested": self.cancel_requested, "pause_requested": self.pause_requested,
                "counters": dict(self.counters),
                "timing": {"avg_cycle_s": avg(self.cycle_times), "avg_handling_s": avg(self.handling_times),
                           "avg_machine_s": avg(self.machine_times), "cycles_timed": len(self.cycle_times),
                           "run_elapsed_s": round(now - self.run_started, 1) if self.run_started else None},
                "unknowns": self.unknowns(),
            }

    # -- persistence (counters and tray-independent state) ------------------
    def persistable(self) -> dict[str, Any]:
        with self.lock:
            return {"counters": dict(self.counters), "cycle_times": self.cycle_times[-200:],
                    "handling_times": self.handling_times[-200:], "machine_times": self.machine_times[-200:],
                    "saved": time.time()}

    def restore(self, data: dict[str, Any]) -> None:
        """Counters only.  Hands, machine and components are never restored: after a restart
        they are UNKNOWN until verified (physical) or reset (simulation)."""
        with self.lock:
            for key, value in (data.get("counters") or {}).items():
                if key in self.counters:
                    self.counters[key] = int(value)
            self.cycle_times = [float(v) for v in data.get("cycle_times") or []]
            self.handling_times = [float(v) for v in data.get("handling_times") or []]
            self.machine_times = [float(v) for v in data.get("machine_times") or []]
