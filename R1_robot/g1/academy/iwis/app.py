"""IwisApp: the IWIS core, independent of the HTTP server (testable without a dashboard).

One instance per process.  The chat tools, the UI buttons and the tests all go through
``request()`` -> gate (mode, implementation status, ownership, faults, preconditions,
operator confirmation) -> TaskManager (background thread) -> ``run_skill`` (logging,
process state, verification) -> result.

Two data domains are kept strictly apart: ``simulation`` (simulated world, simulated machine,
simulation log) and ``physical`` (robot, physical machine backend, physical log).  The
operating mode selects the domain: SIMULATION -> simulation, TEACH / STEP / AUTOMATIC -> physical.
"""
from __future__ import annotations

import threading
import time
import traceback
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable

from . import config
from .calibration import FRAMES, Calibration, apply
from .config import Settings, load_json, save_json
from .machine import (DigitalMachineInterface, MachineError, OperatorMachineInterface, SimulatedMachine,
                      VisualMachineInterface)
from .poses import PoseStore
from .process_logger import ProcessLogger
from .robot_adapter import AdapterError, PhysicalAdapter
from .simulator import IwisWorldSim
from .skills import (SkillContext, SkillRefused, SkillResult, StepFailed, build_registry)
from .state import (HELD, PHYSICALLY_EXECUTABLE, ComponentState, MachineState, OperatingMode, ProcessState,
                    SkillStatus, SlotState, StateManager, TransitionError)
from .tasks import Cancelled, TaskControl, TaskManager, TimedOut
from .trays import Tray

C, M, P, S, O = ComponentState, MachineState, ProcessState, SlotState, OperatingMode
ACTIVE = {P.PREPARING, P.PICKING, P.VERIFYING_GRASP, P.ORIENTING, P.INSERTING, P.VERIFYING_INSERTION, P.RETRACTING,
          P.STARTING_TEST, P.WAITING_FOR_TEST, P.REMOVING, P.PLACING, P.PAUSED}
PHYSICAL_MACHINE_BACKENDS = ("operator", "digital", "visual")
# The atomic skills automatic operation needs (all VALIDATED, plus a validated machine interface).
AUTOMATIC_SKILLS = ("iwis_pick_connector", "iwis_verify_grasp", "iwis_orient_connector", "iwis_insert_connector",
                    "iwis_verify_insertion", "iwis_release_connector", "iwis_retract_from_machine",
                    "iwis_press_start_button", "iwis_wait_for_test_completion", "iwis_remove_connector",
                    "iwis_place_connector")


class Domain:
    def __init__(self, name: str, app: "IwisApp") -> None:
        self.name = name
        self.app = app
        self.state = StateManager(physical=name == "physical", on_event=lambda e: app._on_event(self, e))
        self.trays = {"input": Tray("IN-1", "input"), "output": Tray("OUT-1", "output")}
        self.last_machine: dict[str, Any] = {}
        self.inconsistent = False   # latched until the operator acknowledges

    def machine(self) -> Any:
        return self.app.machines["simulated" if self.name == "simulation" else self.app.physical_machine_name]


class IwisApp:
    def __init__(self, dash: Any = None, physical_possible: bool = False, config_dir: Path | None = None,
                 log_dir: Path | None = None, trajectory_dir: Path | None = None,
                 notify: Callable[[str], None] | None = None, poll: bool = True) -> None:
        cfg = Path(config_dir) if config_dir else config.CONFIG_DIR
        traj = Path(trajectory_dir) if trajectory_dir else (cfg.parent / "iwis_trajectories" if config_dir else config.TRAJECTORY_DIR)
        self.config_dir = cfg
        self.dash = dash
        self.notify = notify
        self.settings = Settings(cfg / "settings.json")
        self.calibration = Calibration(cfg / "workstation.json")
        self.poses = PoseStore(cfg / "poses.json", traj / "trajectories.json")
        self.world = IwisWorldSim(time_scale=lambda: self.settings["sim_time_scale"])
        self.machines: dict[str, Any] = {
            "simulated": SimulatedMachine(lambda: self.settings["nominal_test_time_s"] * self.settings["sim_time_scale"],
                                          lambda: self.settings["max_nio_before_block"]),
            "operator": OperatorMachineInterface(), "digital": DigitalMachineInterface(), "visual": VisualMachineInterface()}
        self.machines["simulated"].on_eject = self.world.machine_ejected
        app_cfg = load_json(cfg / "app.json", {}) or {}
        backend = app_cfg.get("physical_machine_backend", "operator")
        self.physical_machine_name = backend if backend in PHYSICAL_MACHINE_BACKENDS else "operator"
        self.adapter = PhysicalAdapter(dash) if dash is not None else None
        if self.adapter is not None:
            self.adapter.guard = self._physical_guard   # type: ignore[attr-defined]
        self.physical_possible = bool(physical_possible and self.adapter is not None and self.adapter.connected())
        self.logger = ProcessLogger(Path(log_dir) if log_dir else None)
        self.tasks = TaskManager(on_finish=self._task_finished)
        self.registry = build_registry()
        self.domains = {"simulation": Domain("simulation", self), "physical": Domain("physical", self)}
        self.mode = O.SIMULATION
        self.blockers: list[str] = []          # missing modules etc., filled by iwis_studie.py
        self._paused_from: ProcessState | None = None
        self._last_interrupted: dict[str, Any] | None = None
        self._chat_tasks: set[str] = set()
        self._init_simulation()
        self._init_physical()
        self._stop_poll = threading.Event()
        if poll:
            threading.Thread(target=self._poll, name="iwis-machine-poll", daemon=True).start()

    # ------------------------------------------------------------------
    # Domains and initial state
    # ------------------------------------------------------------------
    @property
    def domain(self) -> Domain:
        return self.domains["simulation" if self.mode == O.SIMULATION else "physical"]

    def domain_for(self, name: str) -> Domain:
        return self.domains[name]

    @property
    def target(self) -> str:
        return "simulation" if self.mode == O.SIMULATION else "physical"

    def _init_simulation(self, pattern: str = "alternate") -> None:
        dom = self.domains["simulation"] if hasattr(self, "domains") else None
        self.world.reset(pattern)
        self.machines["simulated"].reset()
        if dom is None:
            return
        st = dom.state
        with st.lock:
            st.components.clear()
            st.process, st.faults, st.last_error = P.IDLE, [], None
        variants = [self.world.input[i] for i in range(1, 41)]
        dom.trays["input"].reset(S.OCCUPIED, "simulation setup", variants)
        dom.trays["output"].reset(S.EMPTY, "simulation setup")
        for hand in ("left", "right"):
            st.set_hand_holding(hand, None, "simulation setup")
            with st.lock:
                st.hands[hand]["commanded_grip"] = "open"
        dom.inconsistent = False
        self.refresh_machine(dom)

    def _init_physical(self) -> None:
        dom = self.domains["physical"]
        data = load_json(self.config_dir / "state_physical.json", {}) or {}
        for side, tray in dom.trays.items():
            if isinstance((data.get("trays") or {}).get(side), dict):
                tray.load(data["trays"][side], uncertain=True)
        dom.state.restore(data)
        for hand in ("left", "right"):
            with dom.state.lock:
                dom.state.hands[hand].update(holding="UNKNOWN", holding_verified=False)
        dom.state.event("startup", "physical domain: hands, machine and in-process components are UNKNOWN until verified"
                        + (" (restored tray states from the last session; RESERVED / IN_PROCESS slots are UNKNOWN)" if data else ""))

    def _persist(self, dom: Domain) -> None:
        if dom.name != "physical":
            return
        try:
            save_json(self.config_dir / "state_physical.json",
                      {**dom.state.persistable(), "trays": {k: t.to_dict() for k, t in dom.trays.items()}})
        except Exception as exc:
            dom.state.event("warning", f"state not saved: {exc}")

    def reset_simulation(self, pattern: str = "alternate") -> dict[str, Any]:
        if self.tasks.busy():
            raise ValueError("a task is running; stop it first")
        if pattern not in ("alternate", "left", "right", "random"):
            raise ValueError("pattern must be alternate, left, right or random")
        self._init_simulation(pattern)
        self.domains["simulation"].state.event("simulation", f"simulation reset ({pattern})")
        return {"ok": True, "message": f"simulation reset: 40 connectors ({pattern}), output tray empty, machine READY"}

    # ------------------------------------------------------------------
    # Machine
    # ------------------------------------------------------------------
    def refresh_machine(self, dom: Domain) -> dict[str, Any]:
        machine = dom.machine()
        try:
            status = dict(machine.get_state())
        except MachineError as exc:
            return self.observe_machine_error(dom, exc)
        status["available"], status["validated"] = machine.available, machine.validated
        self.observe_machine(dom, status)
        return dom.last_machine

    def observe_machine(self, dom: Domain, status: dict[str, Any]) -> None:
        state = status["state"] if isinstance(status["state"], MachineState) else M(status["state"])
        if dom.inconsistent:
            state = M.UNKNOWN
        warning = dom.state.observe_machine(state, str(status.get("source", "?")), status.get("result"))
        status = {**status, "state": dom.state.machine}
        if warning and not dom.inconsistent:
            dom.inconsistent = True
            dom.state.raise_fault("MACHINE_INCONSISTENT", warning)
            self.tasks.cancel(warning)
        dom.last_machine = {k: (v.value if isinstance(v, MachineState) else v) for k, v in status.items()}

    def observe_machine_error(self, dom: Domain, exc: Exception) -> dict[str, Any]:
        dom.state.observe_machine(M.UNKNOWN, "communication failure")
        dom.last_machine = {"state": "UNKNOWN", "source": "communication failure", "error": f"{exc}", "validated": False,
                            "available": False, "conditions": {}}
        if not any(f["code"] == "MACHINE_COMM" for f in dom.state.faults) and self.tasks.busy():
            dom.state.event("warning", f"machine communication failure: {exc}")
        return dom.last_machine

    def last_machine_status(self, dom: Domain) -> dict[str, Any]:
        return dom.last_machine

    def machine_backend_available(self, dom: Domain) -> bool:
        return bool(dom.machine().available)

    def _poll(self) -> None:
        while not self._stop_poll.wait(0.5):
            try:
                self.refresh_machine(self.domain)
            except Exception:
                pass

    def close(self) -> None:
        self._stop_poll.set()
        self.tasks.cancel("application closed")

    # ------------------------------------------------------------------
    # Gate
    # ------------------------------------------------------------------
    def _physical_guard(self) -> str | None:
        """Last line before any robot command (checked in the adapter as well)."""
        if self.mode == O.SIMULATION:
            return "SIMULATION mode: no physical robot commands"
        return None

    def needs_confirmation(self, name: str, params: dict[str, Any] | None = None) -> bool:
        spec = self.registry.get(name)
        if spec is None:
            return False
        if spec.name in ("iwis_acknowledge_faults",):
            return True
        if spec.name == "iwis_set_mode":
            return str((params or {}).get("mode")) in ("STEP", "AUTOMATIC", "TEACH")
        return self.target == "physical" and spec.moves

    def gate(self, name: str, params: dict[str, Any]) -> list[str]:
        spec = self.registry[name]
        dom = self.domain
        problems: list[str] = []
        if self.mode not in spec.modes:
            problems.append(f"{name} is not available in {self.mode.value} mode (allowed: {', '.join(m.value for m in spec.modes)})")
        if spec.kind in ("read", "control"):
            return problems
        if dom.state.process == P.FAULT or dom.state.faults:
            problems.append("an IWIS fault is active: check the workstation and acknowledge it first")
        if self.tasks.busy():
            problems.append("another IWIS task is running (one at a time)")
        if self.target == "simulation":
            if spec.sim is None:
                problems.append(f"{name}: NOT_IMPLEMENTED ({spec.not_implemented_reason})")
            return problems
        if not self.physical_possible:
            problems.append("no physical robot connected")
            return problems
        status, reason = spec.physical_status(self)
        if status not in PHYSICALLY_EXECUTABLE:
            problems.append(f"physical status {status.value}: {reason}")
        if self.mode == O.AUTOMATIC:
            if status != SkillStatus.VALIDATED:
                problems.append("AUTOMATIC mode runs VALIDATED skills only")
            problems += self.automatic_readiness()
        if spec.moves and self.dash is not None and hasattr(self.dash, "arm_conflict"):
            conflict = self.dash.arm_conflict("iwis")
            if conflict:
                problems.append(f"motion ownership: {conflict}")
        if spec.moves and self.adapter is not None:
            age = self.adapter.joint_age()
            if age is None or age > float(self.settings["sensor_max_age_s"]):
                problems.append("joint state (rt/lowstate) is missing or stale" + (f" ({age:.2f} s old)" if age is not None else ""))
        return problems

    def automatic_readiness(self) -> list[str]:
        reasons = []
        for name in AUTOMATIC_SKILLS:
            status, reason = self.registry[name].physical_status(self)
            if status != SkillStatus.VALIDATED:
                reasons.append(f"{name} is {status.value}")
        backend = self.machines[self.physical_machine_name]
        if not backend.validated:
            reasons.append(f"machine interface {self.physical_machine_name} is not validated")
        if not self.physical_possible:
            reasons.append("no physical robot")
        return reasons

    # ------------------------------------------------------------------
    # Requests (chat tools, UI buttons, tests)
    # ------------------------------------------------------------------
    def request(self, name: str, params: dict[str, Any] | None = None, requester: str = "ui", confirmed: bool = False,
                wait: float | None = None) -> dict[str, Any]:
        spec = self.registry.get(name)
        if spec is None:
            raise ValueError(f"unknown IWIS skill {name!r}")
        params = spec.validate(params)
        if spec.kind == "control":
            if self.needs_confirmation(name, params) and not confirmed:
                return self._refused(name, "operator confirmation required", requester, params)
            return self.control(name, params, requester)
        problems = self.gate(name, params)
        if problems:
            return self._refused(name, "; ".join(problems), requester, params)
        if spec.kind == "read":
            ctx = SkillContext(self, self.domain, self.target, TaskControl(None), requester, "inline")
            result = (spec.sim if self.target == "simulation" else spec.physical)(ctx, **params)
            return {**result.to_dict(), "line": result.line()}
        if self.needs_confirmation(name, params) and not confirmed:
            return self._refused(name, "operator confirmation required for a physical motion", requester, params)
        pre = self._preconditions(spec, params)
        if pre:
            return self._refused(name, "precondition: " + "; ".join(pre), requester, params)
        dom, target = self.domain, self.target
        timeout = spec.timeout_s
        if timeout and target == "simulation":
            timeout = max(5.0, timeout * float(self.settings["sim_time_scale"]))
        try:
            task = self.tasks.submit(name, params, requester, timeout, lambda t: self._run_task(t, spec, params, target, dom))
        except RuntimeError as exc:
            return self._refused(name, str(exc), requester, params)
        if requester == "chat":
            self._chat_tasks.add(task.id)
        if wait:
            task.done.wait(float(wait))
        if task.done.is_set() and isinstance(task.result, SkillResult):
            self._chat_tasks.discard(task.id)
            return {**task.result.to_dict(), "task": task.id, "line": task.result.line()}
        return {"skill": name, "outcome": "running", "ok": True, "task": task.id,
                "message": f"{name} started as task {task.id}" + (" (simulated)" if target == "simulation" else ""),
                "line": f"{name}: started (task {task.id}); the result is reported when it finishes"}

    def _preconditions(self, spec: Any, params: dict[str, Any]) -> list[str]:
        if spec.preconditions is None:
            return []
        ctx = SkillContext(self, self.domain, self.target, TaskControl(None), "gate", "gate")
        try:
            return list(spec.preconditions(ctx, **params))
        except SkillRefused as exc:
            return [str(exc)]

    def _refused(self, name: str, message: str, requester: str, params: dict[str, Any]) -> dict[str, Any]:
        self.domain.state.event("refused", f"{name}: {message}", skill=name)
        self.logger.write({"t_start": time.time(), "t_end": time.time(), "duration_s": 0.0, "domain": self.domain.name,
                           "skill": name, "outcome": "refused", "mode": self.mode.value, "requester": requester,
                           "message": message, "params": params, "calibration_revision": self.calibration.revision})
        return {"skill": name, "outcome": "refused", "ok": False, "message": message, "line": f"{name}: refused - {message}"}

    def wait_task(self, task_id: str, timeout: float) -> dict[str, Any] | None:
        task = self.tasks.current if self.tasks.current and self.tasks.current.id == task_id else \
            next((t for t in self.tasks.history if t.id == task_id), None)
        if task is None:
            return None
        task.done.wait(timeout)
        return task.result.to_dict() if isinstance(task.result, SkillResult) else None

    # ------------------------------------------------------------------
    # Execution
    # ------------------------------------------------------------------
    def _run_task(self, task: Any, spec: Any, params: dict[str, Any], target: str, dom: Domain) -> SkillResult:
        st = dom.state
        ctx = SkillContext(self, dom, target, task.control, task.requester, task.id)
        with st.lock:
            st.active_task, st.cancel_requested, st.pause_requested = task.id, False, False
            if spec.composite:
                st.run_started = time.time()
        result = self.run_skill(ctx, spec.name, params, top=True)
        try:
            self._finish(dom, spec, params, result)
        except Exception as exc:  # never leave the task without a result
            st.event("error", f"finishing {spec.name}: {exc}")
        with st.lock:
            st.active_task, st.active_skill = None, None
            st.pause_requested = st.cancel_requested = False
        self._persist(dom)
        return result

    def _finish(self, dom: Domain, spec: Any, params: dict[str, Any], result: SkillResult) -> None:
        st = dom.state
        if result.outcome == "success":
            if st.process in ACTIVE and not st.faults:
                st.set_process(P.COMPLETED, spec.name)
        elif result.outcome == "cancelled":
            st.force_process(P.CANCELLING, result.message)
            with st.lock:
                st.counters["interruptions"] += 1
            self._uncertain(dom, f"{spec.name} stopped")
            st.force_process(P.CANCELLED, result.message)
            self._last_interrupted = {"name": spec.name, "params": params, "domain": dom.name, "outcome": "cancelled"}
        elif result.fault or result.outcome in ("timeout", "error"):
            with st.lock:
                st.counters["failed_operations"] += 1
                st.counters["interruptions"] += 1
            st.raise_fault(result.outcome.upper() if result.outcome != "failed" else "SKILL_FAILED", result.line())
            self._uncertain(dom, f"{spec.name} fault")
            self._last_interrupted = {"name": spec.name, "params": params, "domain": dom.name, "outcome": result.outcome}
        else:   # failed without fault, unverified, refused at run time
            with st.lock:
                st.counters["failed_operations"] += 1
                st.last_error = {"t": time.time(), "code": result.outcome.upper(), "message": result.line()}
            if st.process in ACTIVE:
                st.force_process(P.IDLE, f"{spec.name} {result.outcome}")
            if spec.composite:
                self._last_interrupted = {"name": spec.name, "params": params, "domain": dom.name, "outcome": result.outcome}
        if st.faults and st.process != P.FAULT:
            st.force_process(P.FAULT, "active fault")

    def _uncertain(self, dom: Domain, reason: str) -> None:
        dom.state.mark_uncertain(reason)
        if dom.name == "physical":
            operator = self.machines["operator"]
            operator.report("UNKNOWN")     # an old operator report is not valid after an interruption

    def run_skill(self, ctx: SkillContext, name: str, params: dict[str, Any], top: bool = False) -> SkillResult:
        spec = self.registry[name]
        started = time.time()
        st = ctx.state
        pre: list[str] = []
        try:
            params = spec.validate(params)
        except ValueError as exc:
            return self._log(ctx, spec, params, SkillResult(name, "refused", str(exc)), started, pre)
        impl = spec.sim if ctx.simulated else spec.physical
        if impl is None:
            return self._log(ctx, spec, params, SkillResult(name, "refused", f"NOT_IMPLEMENTED: {spec.not_implemented_reason}"), started, pre)
        if not ctx.simulated and not top:
            status, reason = spec.physical_status(self)
            if status not in PHYSICALLY_EXECUTABLE:
                return self._log(ctx, spec, params, SkillResult(name, "refused", f"physical status {status.value}: {reason}"), started, pre)
        try:
            pre = list(spec.preconditions(ctx, **params)) if spec.preconditions else []
        except SkillRefused as exc:
            pre = [str(exc)]
        if pre:
            return self._log(ctx, spec, params, SkillResult(name, "refused", "precondition: " + "; ".join(pre)), started, pre)
        previous = st.active_skill
        timeout = spec.timeout_s
        if timeout:
            timeout = max(5.0, ctx.scaled(timeout)) if ctx.simulated else timeout
            ctx._deadlines.append(time.monotonic() + timeout)
        ctx.parents.append(name)
        try:
            if spec.process_state is not None and st.process != P.FAULT:
                st.set_process(spec.process_state, name)
            with st.lock:
                st.active_skill = name
            result = impl(ctx, **params)
        except Cancelled as exc:
            result = SkillResult(name, "cancelled", str(exc) or "cancelled")
        except TimedOut as exc:
            result = SkillResult(name, "timeout", f"{exc} ({timeout:.0f} s)" if timeout else str(exc), fault=True)
        except StepFailed as exc:
            result = SkillResult(name, exc.result.outcome, exc.result.message, fault=exc.result.fault)
        except SkillRefused as exc:
            result = SkillResult(name, "failed", str(exc))
        except AdapterError as exc:
            result = SkillResult(name, "failed", f"robot: {exc}", fault=spec.moves)
        except MachineError as exc:
            self.observe_machine_error(ctx.domain, exc)
            result = SkillResult(name, "failed", f"machine communication failure: {exc}", fault=True)
        except TransitionError as exc:
            result = SkillResult(name, "error", f"state error: {exc}", fault=True)
        except Exception as exc:
            result = SkillResult(name, "error", f"{type(exc).__name__}: {exc}", fault=True,
                                 data={"traceback": traceback.format_exc(limit=6)})
        finally:
            ctx.parents.pop()
            if timeout:
                ctx._deadlines.pop()
            with st.lock:
                st.active_skill = previous
        if not ctx.simulated and spec.trajectory and result.outcome != "refused":
            self.poses.record_test_run(spec.trajectory, result.ok)
        return self._log(ctx, spec, params, result, started, pre)

    def _log(self, ctx: SkillContext, spec: Any, params: dict[str, Any], result: SkillResult, started: float,
             pre: list[str]) -> SkillResult:
        result.started, result.ended, result.target = started, time.time(), ctx.target
        st = ctx.state
        snap_hands = {h: {"commanded": r["commanded_grip"], "holding": r["holding"], "verified": r["holding_verified"]}
                      for h, r in st.hands.items()}
        observed = {"machine": st.machine.value, "machine_source": st.machine_source, "hands": snap_hands}
        observed.update(result.data.get("observed") or {})
        if "handling_s" in result.data:
            observed["handling_s"] = result.data.get("handling_s")
        self.logger.write({
            "t_start": started, "t_end": result.ended, "duration_s": round(result.duration, 3), "domain": ctx.domain.name,
            "skill": spec.name, "parent": ctx.parents[-1] if ctx.parents else None, "outcome": result.outcome,
            "verified": bool(result.verification) and result.ok, "verification": result.verification, "mode": self.mode.value,
            "requester": ctx.requester, "task": ctx.task_id, "params": params, "preconditions": pre or "ok",
            "commanded": {"process": st.process.value, "hands": {h: r["commanded_grip"] for h, r in st.hands.items()}},
            "observed": observed, "input_slot": st.current_input_slot, "output_slot": st.current_output_slot,
            "hand": params.get("hand"), "machine_result": result.data.get("result") or st.machine_result if spec.name == "iwis_wait_for_test_completion" else None,
            "calibration_revision": self.calibration.revision, "message": result.message,
            "error": result.message if result.outcome in ("error", "timeout", "failed") else None, "fault": result.fault})
        return result

    def _task_finished(self, task: Any) -> None:
        if task.id in self._chat_tasks:
            self._chat_tasks.discard(task.id)
            result = task.result
            line = result.line() if isinstance(result, SkillResult) else str(result)
            if self.notify is not None:
                try:
                    self.notify(line)
                except Exception:
                    pass

    def _on_pause(self) -> None:
        st = self.domain.state
        with st.lock:
            self._paused_from = st.process if st.process not in (P.PAUSED,) else self._paused_from
        st.force_process(P.PAUSED, "paused by the operator")

    def _on_resume(self) -> None:
        st = self.domain.state
        back = self._paused_from or P.PREPARING
        if st.process == P.PAUSED:
            st.set_process(back if back in ACTIVE else P.PREPARING, "resumed")
        self._paused_from = None

    def _on_event(self, dom: Domain, event: dict[str, Any]) -> None:
        if event.get("kind") == "fault" and self.notify is not None and dom.name == self.domain.name:
            try:
                self.notify(f"IWIS fault: {event['message']}")
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Control: pause / stop / resume / acknowledge / mode
    # ------------------------------------------------------------------
    def control(self, name: str, params: dict[str, Any], requester: str) -> dict[str, Any]:
        handlers = {"iwis_pause": self.pause, "iwis_stop": self.stop, "iwis_resume": self.resume,
                    "iwis_acknowledge_faults": lambda by: self.acknowledge(by),
                    "iwis_set_mode": lambda by: self.set_mode(params["mode"], by)}
        out = handlers[name](requester)
        out.setdefault("skill", name)
        out.setdefault("outcome", "success" if out.get("ok") else "refused")
        out.setdefault("line", f"{name}: {out['message']}")
        self.logger.write({"t_start": time.time(), "t_end": time.time(), "duration_s": 0.0, "domain": self.domain.name,
                           "skill": name, "outcome": out["outcome"], "mode": self.mode.value, "requester": requester,
                           "message": out["message"], "params": params, "calibration_revision": self.calibration.revision})
        return out

    def pause(self, by: str = "operator") -> dict[str, Any]:
        task = self.tasks.pause()
        if task is None:
            return {"ok": False, "message": "nothing is running"}
        with self.domain.state.lock:
            self.domain.state.pause_requested = True
        self.domain.state.event("operator", f"pause requested by {by}")
        return {"ok": True, "message": f"{task.name} pauses at the next step boundary (the current motion finishes)"}

    def stop(self, by: str = "operator") -> dict[str, Any]:
        task = self.tasks.cancel(f"stopped by {by}")
        done = self.adapter.stop() if (self.adapter is not None and self.target == "physical") else []
        with self.domain.state.lock:
            self.domain.state.cancel_requested = task is not None
        self.domain.state.event("operator", f"stop requested by {by}" + (f" ({', '.join(done)})" if done else ""))
        msg = (f"stopping {task.name}: motion is interrupted, the arm holds its last command" if task else "nothing was running")
        return {"ok": True, "message": msg + ". Software stop - not an emergency stop."}

    def resume(self, by: str = "operator") -> dict[str, Any]:
        dom = self.domain
        st = dom.state
        if self.target == "simulation":
            self._sim_resense(dom)
        self.refresh_machine(dom)
        if st.faults:
            return {"ok": False, "message": "an active fault must be acknowledged first: " + "; ".join(f["message"] for f in st.faults)}
        unknowns = st.unknowns()
        if unknowns:
            return {"ok": False, "message": "verify before resuming: " + ", ".join(unknowns)}
        current = self.tasks.current
        if current is not None and not current.done.is_set() and not current.control.unpaused.is_set():
            self.tasks.unpause()
            with st.lock:
                st.pause_requested = False
            st.event("operator", f"resumed by {by}")
            return {"ok": True, "message": f"{current.name} resumed"}
        last = self._last_interrupted
        if not last or last["domain"] != dom.name:
            return {"ok": False, "message": "nothing to resume"}
        hint = self._recovery_hint(dom)
        if hint:
            return {"ok": False, "message": f"{last['name']} cannot simply restart: {hint}"}
        if last["name"] not in ("iwis_run_tray", "iwis_run_cycle", "iwis_run_production"):
            return {"ok": False, "message": f"{last['name']} was interrupted; nothing is held or in the machine, start the next step again"}
        params = dict(last["params"])
        if last["name"] == "iwis_run_cycle":
            params.pop("input_slot", None)    # the interrupted slot is UNKNOWN / processed: take the next one
            params.pop("output_slot", None)
        self._last_interrupted = None
        st.event("operator", f"resume by {by}: restarting {last['name']} from the verified state")
        out = self.request(last["name"], params, requester=by, confirmed=True)
        return {**out, "message": f"restarted {last['name']}: {out.get('message')}"}

    def _recovery_hint(self, dom: Domain) -> str:
        st = dom.state
        for hand in ("left", "right"):
            held = st.holding(hand)
            if held not in (None, "UNKNOWN"):
                comp = st.components.get(held)
                if comp is not None and comp.result == "OK":
                    return f"the {hand} hand holds the tested connector {held}: place it (iwis_place_connector)"
                return f"the {hand} hand holds {held}: insert it (iwis_insert_connector) or put it back manually"
        comp = st.component_in(C.IN_MACHINE)
        if comp is not None:
            return f"{comp.id} is in the machine: start the test (iwis_start_test)"
        comp = st.component_in(C.TESTING)
        if comp is not None:
            return f"{comp.id} is being tested: wait for the result (iwis_wait_for_test_completion)"
        comp = st.component_in(C.TESTED_OK)
        if comp is not None:
            return f"{comp.id} passed the test and is in the machine: unload it (iwis_unload_machine)"
        if st.machine not in (M.READY,):
            return f"the machine is {st.machine.value}, not READY"
        return ""

    def acknowledge(self, by: str = "operator") -> dict[str, Any]:
        dom = self.domain
        if self.tasks.busy():
            return {"ok": False, "message": "a task is still running; stop it first"}
        dom.inconsistent = False
        count = dom.state.acknowledge_faults(by)
        if self.target == "simulation":
            self.machines["simulated"].clear_block()
        self.refresh_machine(dom)
        return {"ok": True, "message": f"{count} fault(s) acknowledged; process IDLE. Unknown states still need verification: "
                + (", ".join(dom.state.unknowns()) or "none")}

    def set_mode(self, mode: str, by: str = "operator") -> dict[str, Any]:
        new = O(mode)
        if self.tasks.busy():
            return {"ok": False, "message": "a task is running; stop it before changing the mode"}
        if new != O.SIMULATION and not self.physical_possible:
            return {"ok": False, "message": f"{new.value} needs the physical robot; this session has none (off-robot / offline)"}
        if new == O.AUTOMATIC:
            reasons = self.automatic_readiness()
            if reasons:
                return {"ok": False, "message": "AUTOMATIC is not available: " + "; ".join(reasons[:6])
                        + (f" (+{len(reasons) - 6} more)" if len(reasons) > 6 else "")}
        old, self.mode = self.mode, new
        for dom in self.domains.values():
            dom.state.mode = new
        self.domain.state.event("mode", f"{old.value} -> {new.value} by {by}")
        self.refresh_machine(self.domain)
        return {"ok": True, "message": f"mode {new.value}" + (" - physical robot commands are possible; every motion asks for "
                                                              "confirmation" if new in (O.TEACH, O.STEP) else "")}

    # ------------------------------------------------------------------
    # Operator verification
    # ------------------------------------------------------------------
    def verify(self, body: dict[str, Any], by: str = "operator") -> dict[str, Any]:
        dom = self.domain
        st = dom.state
        item = str(body.get("item", ""))
        if self.tasks.busy():
            raise ValueError("a task is running; stop it first")
        if item == "sim_resense":
            if dom.name != "simulation":
                raise ValueError("simulated re-sensing exists only in SIMULATION mode")
            msg = self._sim_resense(dom)
        elif item == "hand":
            hand = str(body.get("hand", ""))
            if hand not in ("left", "right"):
                raise ValueError("hand must be left or right")
            holding = body.get("holding")
            if holding in (None, "", "empty"):
                st.set_hand_holding(hand, None, by)
                msg = f"{hand} hand verified empty by {by}"
            else:
                comp = st.components.get(str(holding))
                if comp is None:
                    raise ValueError(f"unknown component {holding}")
                if comp.state not in (HELD[hand],):
                    st.move_component(comp.id, HELD[hand], f"verified in the {hand} hand by {by}")
                st.set_hand_holding(hand, comp.id, by)
                msg = f"{hand} hand verified holding {comp.id} by {by}"
        elif item == "component":
            comp = st.components.get(str(body.get("id", "")))
            if comp is None:
                raise ValueError("unknown component")
            new = C(str(body.get("state")))
            st.move_component(comp.id, new, f"verified by {by}")
            msg = f"{comp.id} verified {new.value} by {by}"
        elif item == "orientation":
            hand = str(body.get("hand", self.settings["default_hand"]))
            comp = st.components.get(st.holding(hand)) if st.holding(hand) not in (None, "UNKNOWN") else None
            if comp is None:
                raise ValueError(f"the {hand} hand holds no known component")
            comp.history.append((time.time(), "PINS_UP_OPERATOR"))
            st.event("operator", f"{comp.id}: pins-up orientation confirmed by {by}")
            msg = f"{comp.id}: pins up, confirmed by {by}"
        elif item == "machine":
            if dom.name != "physical" or self.physical_machine_name != "operator":
                raise ValueError("the machine state is reported by the operator only with the 'operator' machine backend")
            self.machines["operator"].report(str(body.get("state", "UNKNOWN")), body.get("result"), body.get("conditions"))
            self.refresh_machine(dom)
            msg = f"machine reported {st.machine.value} by {by}"
        else:
            raise ValueError("item must be hand, component, orientation, machine or sim_resense")
        with st.lock:
            st.counters["manual_interventions"] += 0 if item == "sim_resense" else 1
        self.logger.write({"t_start": time.time(), "t_end": time.time(), "duration_s": 0.0, "domain": dom.name,
                           "skill": "operator", "outcome": "success", "mode": self.mode.value, "requester": by,
                           "message": msg, "params": body, "calibration_revision": self.calibration.revision})
        self._persist(dom)
        return {"ok": True, "message": msg}

    def _sim_resense(self, dom: Domain) -> str:
        """Simulation only: re-read the simulated truth (a perfect sensor) for everything UNKNOWN."""
        st = dom.state
        world = self.world.describe()
        machine = self.machines["simulated"].get_state()
        fixture_id = (world["fixture"] or {}).get("id")
        changed = []
        for hand in ("left", "right"):
            content = world["hands"][hand]
            if st.holding(hand) == "UNKNOWN" or (content is None) != (st.holding(hand) is None):
                st.set_hand_holding(hand, content.get("id") if content else None, "simulated re-sensing")
                changed.append(f"{hand} hand")
        in_output = {c for c in (st.components.values()) if c.output_slot}
        for comp in list(st.components.values()):
            if comp.state != C.UNKNOWN:
                continue
            if world["hands"]["left"] and world["hands"]["left"].get("id") == comp.id:
                new = C.HELD_BY_LEFT_HAND
            elif world["hands"]["right"] and world["hands"]["right"].get("id") == comp.id:
                new = C.HELD_BY_RIGHT_HAND
            elif fixture_id == comp.id:
                new = {M.LOADED: C.IN_MACHINE, M.RUNNING: C.TESTING, M.COMPLETE_OK: C.TESTED_OK,
                       M.COMPLETE_NIO: C.TESTED_NIO}.get(machine["state"], C.IN_MACHINE)
            elif comp in in_output:
                new = C.IN_OUTPUT_TRAY
            else:
                new = C.LOST
            st.move_component(comp.id, new, "simulated re-sensing")
            changed.append(f"{comp.id} {new.value}")
        with st.lock:
            st.machine, st.machine_source = M.UNKNOWN, "re-sensing"
        dom.inconsistent = False
        self.refresh_machine(dom)
        changed.append(f"machine {st.machine.value}")
        for tray in dom.trays.values():
            for slot in tray.slots:
                if slot.state == S.UNKNOWN:
                    content = self.world.slot_content(tray.role, slot.index)
                    slot.state = S.OCCUPIED if content else S.EMPTY
                    slot.verified_by = "simulated re-sensing"
        msg = "simulated re-sensing: " + ", ".join(changed)
        st.event("simulation", msg)
        return msg

    # ------------------------------------------------------------------
    # Teach and replay
    # ------------------------------------------------------------------
    def _frame_revisions(self) -> dict[str, int]:
        revs = {f: self.calibration.frame_revision(f) for f in FRAMES}
        revs["_workstation"] = self.calibration.revision
        return revs

    def capture(self, arm: str) -> dict[str, Any]:
        if self.mode == O.TEACH and self.physical_possible:
            return self.adapter.capture(arm, max(1.0, float(self.settings["sensor_max_age_s"])))
        if self.mode == O.SIMULATION:
            robot = getattr(self.dash, "robot", None)
            if robot is None or not hasattr(robot, "_upper_body_pose"):
                joints = {j: 0.0 for j in range(12, 29)}
            else:
                joints = {int(k): float(v) for k, v in robot._upper_body_pose().items()}
            return {"arm": arm, "joints": joints, "tcp": None, "hand": None, "source": "simulation"}
        raise ValueError(f"recording needs TEACH mode on the robot (now {self.mode.value})")

    def teach(self, body: dict[str, Any]) -> dict[str, Any]:
        action = str(body.get("action", ""))
        if self.tasks.busy() and action not in ("status",):
            raise ValueError("a task is running")
        if action == "record_pose":
            arm = str(body.get("arm", self.settings["default_hand"]))
            record = self.capture(arm)
            existing = self.poses.poses.get(str(body.get("name", "")))
            if existing and existing.get("source") == "robot" and record["source"] != "robot":
                raise ValueError(f"{existing['name']} was taught on the robot; a simulated recording does not overwrite it")
            pose = self.poses.record_pose(str(body.get("name", "")), record, self._frame_revisions(), str(body.get("note", "")))
            self.domain.state.event("teach", f"pose {pose['name']} recorded ({record['source']}, {arm} arm)")
            return {"ok": True, "message": f"pose {pose['name']} recorded from the {record['source']} ({arm} arm)", "pose": pose}
        if action == "update_pose":
            return {"ok": True, "message": "pose updated", "pose": self.poses.update_pose(str(body.get("name")), body)}
        if action == "delete_pose":
            self.poses.delete_pose(str(body.get("name")))
            return {"ok": True, "message": f"pose {body.get('name')} deleted"}
        if action == "record_hand_config":
            side = str(body.get("hand", self.settings["default_hand"]))
            if self.mode == O.TEACH and self.physical_possible:
                data = self.adapter.hand_state(side)
                if not data.get("ok"):
                    raise ValueError(f"hand sensors unavailable: {data.get('error')}")
                targets = data.get("angles") if data["hand_type"] == "inspire" else data.get("positions")
                kind, source = data["hand_type"], "robot"
            elif self.mode == O.SIMULATION:
                robot = getattr(self.dash, "robot", None)
                kind = (getattr(self.dash, "settings", {}) or {}).get("hand_type", "inspire")
                if kind == "inspire" and robot is not None and hasattr(robot, "get_inspire_tactile"):
                    targets = robot.get_inspire_tactile(side).get("angles")
                else:
                    targets = [500.0] * (6 if kind == "inspire" else 7)
                source = "simulation"
            else:
                raise ValueError("recording needs TEACH mode on the robot")
            config_ = self.poses.record_hand_config(str(body.get("name", "pinch_two_finger")), kind, side, list(targets or []), source)
            return {"ok": True, "message": f"hand configuration {config_['name']} recorded ({source}, {kind} {side})", "config": config_}
        if action == "delete_hand_config":
            self.poses.delete_hand_config(str(body.get("key")))
            return {"ok": True, "message": "hand configuration deleted"}
        if action == "save_trajectory":
            traj = self.poses.save_trajectory(str(body.get("name", "")), body.get("steps"), body.get("arm") or None, str(body.get("note", "")))
            if body.get("start_pose"):
                traj["start_pose"] = str(body["start_pose"])
                self.poses.save()
            return {"ok": True, "message": f"trajectory {traj['name']} saved (DRAFT)", "trajectory": traj}
        if action == "set_trajectory_start":
            traj = self.poses.trajectories.get(str(body.get("name")))
            if traj is None:
                raise ValueError("no such trajectory")
            traj["start_pose"] = str(body.get("start_pose") or "") or None
            self.poses.save()
            return {"ok": True, "message": f"{traj['name']}: start pose {traj['start_pose']}"}
        if action == "delete_trajectory":
            self.poses.delete_trajectory(str(body.get("name")))
            return {"ok": True, "message": f"trajectory {body.get('name')} deleted"}
        if action == "set_trajectory_validation":
            traj = self.poses.set_trajectory_validation(str(body.get("name")), str(body.get("validation")), self._frame_revisions())
            self.domain.state.event("teach", f"trajectory {traj['name']} -> {traj['validation']}")
            return {"ok": True, "message": f"trajectory {traj['name']} is {traj['validation']}", "trajectory": traj}
        raise ValueError("unknown teach action")

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------
    def set_frame(self, name: str, matrix: Any, source: str, note: str = "") -> dict[str, Any]:
        frame = self.calibration.set_frame(name, matrix, source, note=note)
        invalid = self.poses.check_calibration(self._frame_revisions())
        self.domain.state.event("calibration", f"frame {name} set ({source}, revision {frame['revision']})"
                                + (f"; invalidated: {', '.join(invalid)}" if invalid else ""))
        return {"ok": True, "frame": frame, "invalidated": invalid,
                "message": f"frame {name} stored" + (f"; invalidated trajectories: {', '.join(invalid)}" if invalid else "")}

    def calibrate(self, body: dict[str, Any]) -> dict[str, Any]:
        from .calibration import from_xyz_rpy
        import math
        action = str(body.get("action", ""))
        if action == "set_frame":
            if body.get("clear"):
                return self.set_frame(str(body.get("name")), None, "manual", "cleared")
            xyz = [float(v) for v in body.get("xyz") or []]
            rpy = [math.radians(float(v)) for v in body.get("rpy_deg") or []]
            if len(xyz) != 3 or len(rpy) != 3:
                raise ValueError("xyz (m) and rpy_deg need 3 values each")
            return self.set_frame(str(body.get("name")), from_xyz_rpy(xyz, rpy), "manual", str(body.get("note", "")))
        if action == "frame_from_tcp":
            if not (self.mode == O.TEACH and self.physical_possible):
                raise ValueError("a frame is taught from the TCP in TEACH mode on the robot")
            arm = str(body.get("arm", self.settings["default_hand"]))
            rec = self.adapter.capture(arm, 1.0)
            tcp = rec.get("tcp") or {}
            if "xyz" not in tcp:
                raise ValueError(f"no TCP pose: {tcp.get('error', 'forward kinematics unavailable')}")
            rot = tcp["rotation"]
            matrix = [rot[0] + [tcp["xyz"][0]], rot[1] + [tcp["xyz"][1]], rot[2] + [tcp["xyz"][2]], [0.0, 0.0, 0.0, 1.0]]
            return self.set_frame(str(body.get("name")), matrix, "taught_tcp", f"{arm} TCP ({tcp['method']})")
        if action == "set_param":
            value = self.calibration.set_param(str(body.get("key")), body.get("value"), str(body.get("source", "operator")))
            return {"ok": True, "message": f"{body.get('key')} = {value['value']}", "param": value}
        if action == "set_markers":
            self.calibration.set_marker_config(str(body.get("tray")), body.get("pattern"), body.get("marker_poses"))
            return {"ok": True, "message": f"marker configuration of {body.get('tray')} saved"}
        raise ValueError("unknown calibration action")

    # ------------------------------------------------------------------
    # Trays, machine backend, settings
    # ------------------------------------------------------------------
    def tray_action(self, body: dict[str, Any], by: str = "operator") -> dict[str, Any]:
        if self.tasks.busy():
            raise ValueError("a task is running")
        dom = self.domain
        side = str(body.get("side", "input"))
        if side not in dom.trays:
            raise ValueError("side must be input or output")
        tray = dom.trays[side]
        action = str(body.get("action", ""))
        if action == "set_slot":
            slots = body.get("slots") or [body.get("slot")]
            state = S(str(body.get("state")))
            for slot in slots:
                tray.set_slot(slot, state, by, variant=body.get("variant"), force=True, note=str(body.get("note", "")))
            msg = f"{side} slot(s) {', '.join(map(str, slots))} set {state.value} by {by}"
        elif action == "set_all":
            state = S(str(body.get("state")))
            tray.reset(state, by)
            msg = f"all {side} slots set {state.value} by {by}"
        elif action == "set_layout":
            tray.set_layout(body)
            msg = f"{side} tray layout saved" + ("" if tray.layout_calibrated() else " (still incomplete: no slot coordinates)")
        else:
            raise ValueError("unknown tray action")
        dom.state.event("tray", msg)
        self._persist(dom)
        return {"ok": True, "message": msg, "tray": tray.to_dict()}

    def slot_target(self, side: str, slot: int) -> dict[str, Any]:
        tray = self.domain.trays[side]
        offset = tray.slot_offset_mm(slot)
        missing = []
        if offset is None:
            missing.append(f"{side} tray layout")
        base = self.calibration.to_base(f"{side}_tray")
        if base is None:
            missing.append(f"{side}_tray frame")
        if missing:
            return {"ok": False, "missing": missing}
        xyz = apply(base, [v / 1000.0 for v in offset])
        return {"ok": True, "xyz_base_m": [round(v, 4) for v in xyz], "offset_mm": offset}

    def machine_action(self, body: dict[str, Any]) -> dict[str, Any]:
        action = str(body.get("action", ""))
        if action == "set_backend":
            name = str(body.get("backend"))
            if name not in PHYSICAL_MACHINE_BACKENDS:
                raise ValueError(f"backend must be one of {PHYSICAL_MACHINE_BACKENDS}")
            if self.tasks.busy():
                raise ValueError("a task is running")
            self.physical_machine_name = name
            save_json(self.config_dir / "app.json", {"physical_machine_backend": name})
            self.refresh_machine(self.domains["physical"])
            return {"ok": True, "message": f"physical machine backend: {name}"}
        if action == "sim_scenario":
            if self.mode != O.SIMULATION:
                raise ValueError("scenarios exist only in SIMULATION mode")
            scenario = {k: v for k, v in body.items() if k in self.machines["simulated"].scenario}
            world = {k: v for k, v in body.items() if k not in scenario and k not in ("action",)}
            out = {"machine": self.machines["simulated"].configure(**scenario), "world": self.world.inject(world) if world else self.world.describe()}
            self.domains["simulation"].state.event("simulation", f"scenario: {scenario or ''} {world or ''}".strip())
            return {"ok": True, "message": "simulation scenario updated", **out}
        if action == "sim_reset":
            return self.reset_simulation(str(body.get("pattern", "alternate")))
        if action == "sim_clear_block":
            self.machines["simulated"].clear_block()
            return {"ok": True, "message": "simulated machine cleared"}
        raise ValueError("unknown machine action")

    def set_setting(self, key: str, value: Any) -> dict[str, Any]:
        new = self.settings.set(key, value)
        return {"ok": True, "message": f"{key} = {new}", "settings": self.settings.describe()}

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------
    def status(self, brief: bool = False) -> dict[str, Any]:
        dom = self.domain
        snap = dom.state.snapshot()
        snap["mode"] = self.mode.value
        out: dict[str, Any] = {
            "app": {"mode": self.mode.value, "domain": dom.name, "physical_possible": self.physical_possible,
                    "robot_connected": bool(self.adapter and self.adapter.connected()),
                    "off_robot": bool(getattr(self.dash, "off_robot", False)), "hand_type": self.adapter.hand_type() if self.adapter else None,
                    "blockers": list(self.blockers), "modes": [m.value for m in O]},
            "state": snap,
            "trays": {k: (t.to_dict() if not brief else {"counts": t.to_dict()["counts"], "layout_calibrated": t.layout_calibrated()})
                      for k, t in dom.trays.items()},
            "machine": {"backend": "simulated" if dom.name == "simulation" else self.physical_machine_name,
                        "backends": list(PHYSICAL_MACHINE_BACKENDS), "status": dom.last_machine,
                        "nominal_test_time_s": self.settings["nominal_test_time_s"]},
            "tasks": self.tasks.status(),
        }
        if not brief:
            out["automatic_readiness"] = self.automatic_readiness()
            out["stats"] = self.logger.stats(dom.name, session_only=True)
            out["events"] = dom.state.events[-60:]
            out["settings"] = self.settings.describe()
            if self.adapter is not None and self.physical_possible:
                out["robot"] = {"joint_age_s": self.adapter.joint_age(), "hand_type": self.adapter.hand_type(),
                                "conflict": self.dash.arm_conflict("iwis") if hasattr(self.dash, "arm_conflict") else None}
            if dom.name == "simulation":
                out["sim"] = {"world": self.world.describe(), "scenario": dict(self.machines["simulated"].scenario)}
        return out

    def chat_situation(self) -> str:
        st = self.domain.state
        hands = []
        for hand, rec in st.hands.items():
            if rec["holding"] not in (None,):
                hands.append(f"{hand} hand {'holds ' + str(rec['holding']) if rec['holding'] != 'UNKNOWN' else 'occupancy UNKNOWN'}")
        parts = [f"IWIS mode {self.mode.value}" + (" (simulation: nothing moves physically)" if self.mode == O.SIMULATION else ""),
                 f"process {st.process.value}", f"machine {st.machine.value}"]
        if hands:
            parts.append(", ".join(hands))
        if st.faults:
            parts.append("active fault: " + st.faults[-1]["message"][:160])
        if self.tasks.busy() and self.tasks.current is not None:
            parts.append(f"running {self.tasks.current.name}")
        return "IWIS: " + "; ".join(parts) + "."

    def describe_skills(self) -> list[dict[str, Any]]:
        out = []
        for spec in self.registry.values():
            d = spec.describe(self)
            d["available_now"] = not self.gate(spec.name, {}) if spec.kind not in ("read", "control") else True
            d["needs_confirmation"] = self.needs_confirmation(spec.name)
            out.append(d)
        return out

    def confirm_text(self, name: str, params: dict[str, Any]) -> str:
        spec = self.registry[name]
        where = ("SIMULATION (no robot motion)" if self.target == "simulation"
                 else f"PHYSICAL robot, {self.mode.value} mode - the robot will move")
        return f"IWIS {name} {params or ''} on the {where}. {spec.description}"
