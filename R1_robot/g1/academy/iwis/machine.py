"""Machine (Prüfautomat) interface and its backends.

None of these backends is safety-rated.  The machine's own light barriers and safety
systems stay independent and are never bypassed or modified; IWIS only reads states.

  SimulatedMachine         the simulated cycle (state machine, results, faults); simulation only
  OperatorMachineInterface the operator reports the machine state in the UI (STEP mode testing);
                           ``validated = False``, never accepted for automatic operation
  DigitalMachineInterface  extension point for a future digital interface (PLC / IO); not available
  VisualMachineInterface   extension point for validated camera-based state detection; not available

A completion is only accepted from a positive signal of an interface (never from a timer):
``wait_for_completion`` returns the observed state; the nominal test time (20.7 s) is used
for progress display and the timeout, nothing else.
"""
from __future__ import annotations

import threading
import time
from typing import Any, Callable

from .state import MachineState

M = MachineState


class MachineError(RuntimeError):
    """Communication failure or unusable interface."""


class MachineStatus(dict):
    """state, result, access_permitted, conditions {...}, source, validated, message, stamp."""


class MachineInterface:
    name = "none"
    validated = False         # True only for an interface whose signals were validated on the workstation
    available = False         # whether the backend can report anything at all
    simulated = False

    def get_state(self) -> MachineStatus:
        raise NotImplementedError

    def get_test_result(self) -> str | None:
        """'OK', 'NIO' or None (no result available)."""
        return self.get_state().get("result")

    def get_operating_conditions(self) -> dict[str, Any]:
        """{"start_permitted": bool|None, "access_permitted": bool|None, "workspace_clear": bool|None, ...}
        None means: this interface cannot tell."""
        return dict(self.get_state().get("conditions") or {})

    def wait_for_completion(self, timeout: float, cancel: threading.Event | None = None,
                            on_poll: Callable[[MachineStatus], None] | None = None) -> MachineStatus:
        """Polls until the machine reports COMPLETE_OK / COMPLETE_NIO / BLOCKED / FAULT, or the
        timeout passes (then the last status, with ``timed_out = True``)."""
        deadline = time.monotonic() + float(timeout)
        status = self.get_state()
        while time.monotonic() < deadline:
            if on_poll is not None:
                on_poll(status)
            if status["state"] in (M.COMPLETE_OK, M.COMPLETE_NIO, M.BLOCKED, M.FAULT):
                return status
            if cancel is not None and cancel.wait(0.1):
                status["cancelled"] = True
                return status
            if cancel is None:
                time.sleep(0.1)
            status = self.get_state()
        status["timed_out"] = True
        return status

    # Notifications from the robot side (the simulator uses them; real backends ignore them).
    def notify_inserted(self, component: dict[str, Any] | None) -> None:
        pass

    def notify_button_pressed(self) -> None:
        pass

    def notify_removed(self) -> None:
        pass

    def notify_workspace(self, clear: bool) -> None:
        pass

    def describe(self) -> dict[str, Any]:
        return {"name": self.name, "validated": self.validated, "available": self.available, "simulated": self.simulated}


def _status(state: MachineState, source: str, validated: bool, result: str | None = None,
            conditions: dict[str, Any] | None = None, message: str = "") -> MachineStatus:
    return MachineStatus(state=state, result=result, conditions=conditions or {}, source=source, validated=validated,
                         message=message, stamp=time.time())


class UnavailableMachine(MachineInterface):
    """Placeholder backends: they report UNKNOWN, honestly."""

    def __init__(self, name: str, reason: str) -> None:
        self.name, self.reason = name, reason

    def get_state(self) -> MachineStatus:
        return _status(M.UNKNOWN, self.name, False, conditions={"start_permitted": None, "access_permitted": None,
                                                                "workspace_clear": None}, message=self.reason)


def DigitalMachineInterface() -> UnavailableMachine:  # noqa: N802 (extension point)
    return UnavailableMachine("digital", "No digital machine interface (PLC / IO) is connected or specified yet.")


def VisualMachineInterface() -> UnavailableMachine:  # noqa: N802 (extension point)
    return UnavailableMachine("visual", "Camera-based machine state detection is not implemented / validated.")


class OperatorMachineInterface(MachineInterface):
    """The operator reports what the machine shows (for supervised STEP-mode tests)."""

    name = "operator"
    available = True
    validated = False

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.state = M.UNKNOWN
        self.result: str | None = None
        self.conditions: dict[str, Any] = {"start_permitted": None, "access_permitted": None, "workspace_clear": None}
        self.updated: float | None = None

    def report(self, state: str, result: str | None = None, conditions: dict[str, Any] | None = None) -> MachineStatus:
        new = M(state)
        with self.lock:
            self.state = new
            self.result = result if result in ("OK", "NIO") else (None if new not in (M.COMPLETE_OK, M.COMPLETE_NIO)
                                                                   else ("OK" if new == M.COMPLETE_OK else "NIO"))
            for key, value in (conditions or {}).items():
                if key in self.conditions:
                    self.conditions[key] = None if value is None else bool(value)
            self.updated = time.time()
        return self.get_state()

    def get_state(self) -> MachineStatus:
        with self.lock:
            return _status(self.state, "operator", False, self.result, dict(self.conditions),
                           "reported by the operator" + (f" {time.time() - self.updated:.0f} s ago" if self.updated else " (nothing reported yet)"))


class SimulatedMachine(MachineInterface):
    """The Prüfautomat cycle in simulation.

    READY --insert--> LOADED --start (workspace clear)--> RUNNING --test time--> COMPLETE_OK / COMPLETE_NIO
    COMPLETE_OK --component removed--> READY;  COMPLETE_NIO --machine ejects it--> READY (or BLOCKED after
    ``max_nio`` rejects in a row).  Faults can be injected (scenario)."""

    name = "simulated"
    available = True
    validated = False
    simulated = True

    def __init__(self, test_time_s: Callable[[], float], max_nio: Callable[[], int]) -> None:
        self.lock = threading.Lock()
        self.test_time_s = test_time_s
        self.max_nio = max_nio
        self.state = M.READY
        self.result: str | None = None
        self.loaded: dict[str, Any] | None = None
        self.workspace_clear = True
        self.started: float | None = None
        self.nio_in_row = 0
        self.ejected_at: float | None = None
        self.on_eject: Callable[[], None] | None = None   # the simulated world drops the reject too
        self.scenario: dict[str, Any] = {"results": [], "default_result": "OK", "never_complete": False,
                                         "unknown_state": False, "comm_failure": False, "not_ready": False,
                                         "no_permission": False, "inconsistent": False}

    def configure(self, **scenario: Any) -> dict[str, Any]:
        with self.lock:
            for key, value in scenario.items():
                if key not in self.scenario:
                    raise ValueError(f"unknown machine scenario key {key!r}")
                if key == "results":
                    values = [str(v).upper() for v in (value or [])]
                    if any(v not in ("OK", "NIO") for v in values):
                        raise ValueError("results are OK / NIO")
                    self.scenario[key] = values
                elif key == "default_result":
                    if str(value).upper() not in ("OK", "NIO"):
                        raise ValueError("default_result is OK or NIO")
                    self.scenario[key] = str(value).upper()
                else:
                    self.scenario[key] = bool(value)
            return dict(self.scenario)

    def reset(self) -> None:
        with self.lock:
            self.state, self.result, self.loaded, self.started = M.READY, None, None, None
            self.nio_in_row, self.ejected_at, self.workspace_clear = 0, None, True

    def _advance(self) -> None:
        now = time.time()
        if self.state == M.RUNNING and self.started is not None and not self.scenario["never_complete"]:
            if now - self.started >= self.test_time_s():
                result = self.scenario["results"].pop(0) if self.scenario["results"] else self.scenario["default_result"]
                self.result = result
                if result == "OK":
                    self.state, self.nio_in_row = M.COMPLETE_OK, 0
                else:
                    self.state = M.COMPLETE_NIO
                    self.nio_in_row += 1
                    self.ejected_at = now + min(2.0, 0.2 * self.test_time_s())
        if self.state == M.COMPLETE_NIO and self.ejected_at is not None and now >= self.ejected_at:
            self.loaded, self.ejected_at = None, None   # the machine removed the reject itself
            if self.on_eject is not None:
                self.on_eject()
            self.state = M.BLOCKED if self.nio_in_row >= self.max_nio() else M.READY

    def get_state(self) -> MachineStatus:
        with self.lock:
            if self.scenario["comm_failure"]:
                raise MachineError("simulated communication failure")
            self._advance()
            state = M.UNKNOWN if self.scenario["unknown_state"] else self.state
            if self.scenario["inconsistent"] and state == M.READY:
                state = M.COMPLETE_OK   # READY -> COMPLETE_OK is not an allowed transition
            running = self.state == M.RUNNING
            conditions = {"start_permitted": (self.state == M.LOADED and self.workspace_clear and not self.scenario["no_permission"]
                                              and not self.scenario["not_ready"]),
                          "access_permitted": not running and not self.scenario["no_permission"],
                          "workspace_clear": self.workspace_clear, "loaded": self.loaded is not None,
                          "rejects_in_row": self.nio_in_row}
            progress = None
            if running and self.started:
                progress = min(1.0, (time.time() - self.started) / max(1e-6, self.test_time_s()))
            status = _status(state, "simulated", False, self.result if state in (M.COMPLETE_OK, M.COMPLETE_NIO) else None,
                             conditions, "simulated machine")
            status["progress"] = progress
            status["component"] = dict(self.loaded) if self.loaded else None
            return status

    # -- robot-side events ----------------------------------------------------
    def notify_inserted(self, component: dict[str, Any] | None) -> None:
        with self.lock:
            if self.state == M.READY and not self.scenario["not_ready"]:
                self.loaded, self.state, self.result = dict(component or {}), M.LOADED, None

    def notify_workspace(self, clear: bool) -> None:
        with self.lock:
            self.workspace_clear = bool(clear)

    def notify_button_pressed(self) -> None:
        with self.lock:
            self._advance()
            # The light barrier: the machine does not start with a hand in its workspace.
            if (self.state == M.LOADED and self.workspace_clear and not self.scenario["no_permission"]
                    and not self.scenario["not_ready"]):
                self.state, self.started, self.result = M.RUNNING, time.time(), None

    def notify_removed(self) -> None:
        with self.lock:
            if self.state == M.COMPLETE_OK:
                self.loaded, self.state, self.result = None, M.READY, None

    def clear_block(self) -> None:
        """The operator cleared the machine (simulated)."""
        with self.lock:
            if self.state in (M.BLOCKED, M.FAULT):
                self.state, self.nio_in_row = M.READY, 0
