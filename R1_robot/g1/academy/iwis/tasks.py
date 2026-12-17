"""Background task manager: one IWIS task at a time, outside the HTTP and chat threads.

A task is one skill call (atomic or composite).  It gets a ``TaskControl`` with:

  cancel   threading.Event - Stop sets it; every wait and motion loop checks it
  pause    cooperative: a composite holds at the next step boundary while paused
  deadline the skill timeout; ``check()`` raises TimedOut past it
"""
from __future__ import annotations

import itertools
import threading
import time
from typing import Any, Callable


class Cancelled(RuntimeError):
    pass


class TimedOut(RuntimeError):
    pass


class TaskControl:
    def __init__(self, timeout_s: float | None) -> None:
        self.cancel = threading.Event()
        self.unpaused = threading.Event()
        self.unpaused.set()
        self.deadline = None if not timeout_s else time.monotonic() + float(timeout_s)
        self.cancel_reason = ""

    def check(self) -> None:
        if self.cancel.is_set():
            raise Cancelled(self.cancel_reason or "cancelled")
        if self.deadline is not None and time.monotonic() > self.deadline:
            raise TimedOut("skill timeout exceeded")

    def extend(self, seconds: float) -> None:
        if self.deadline is not None:
            self.deadline = max(self.deadline, time.monotonic() + float(seconds))

    def checkpoint(self, on_pause: Callable[[], None] | None = None, on_resume: Callable[[], None] | None = None) -> None:
        """Between steps: honour Stop, then wait here while paused (the deadline does not run while paused)."""
        self.check()
        if not self.unpaused.is_set():
            paused_at = time.monotonic()
            if on_pause:
                on_pause()
            while not self.unpaused.wait(0.1):
                if self.cancel.is_set():
                    raise Cancelled(self.cancel_reason or "cancelled while paused")
            if self.deadline is not None:
                self.deadline += time.monotonic() - paused_at
            if on_resume:
                on_resume()
        self.check()

    def wait(self, seconds: float) -> None:
        if self.cancel.wait(max(0.0, float(seconds))):
            raise Cancelled(self.cancel_reason or "cancelled")
        self.check()


class Task:
    _ids = itertools.count(1)

    def __init__(self, name: str, params: dict[str, Any], requester: str, timeout_s: float | None) -> None:
        self.id = f"T{next(self._ids)}"
        self.name, self.params, self.requester = name, params, requester
        self.control = TaskControl(timeout_s)
        self.created = time.time()
        self.started: float | None = None
        self.ended: float | None = None
        self.result: Any = None
        self.done = threading.Event()
        self.thread: threading.Thread | None = None

    def to_dict(self) -> dict[str, Any]:
        result = self.result
        return {"id": self.id, "name": self.name, "params": self.params, "requester": self.requester,
                "started": self.started, "ended": self.ended, "running": not self.done.is_set(),
                "paused": not self.control.unpaused.is_set(),
                "result": result.to_dict() if hasattr(result, "to_dict") else result}


class TaskManager:
    def __init__(self, on_finish: Callable[[Task], None] | None = None) -> None:
        self.lock = threading.Lock()
        self.current: Task | None = None
        self.history: list[Task] = []
        self.on_finish = on_finish

    def busy(self) -> bool:
        with self.lock:
            return self.current is not None and not self.current.done.is_set()

    def submit(self, name: str, params: dict[str, Any], requester: str, timeout_s: float | None,
               run: Callable[[Task], Any]) -> Task:
        with self.lock:
            if self.current is not None and not self.current.done.is_set():
                raise RuntimeError(f"task {self.current.id} ({self.current.name}) is still running; "
                                   "stop it or wait for it (one IWIS task at a time)")
            task = Task(name, params, requester, timeout_s)
            self.current = task

        def body() -> None:
            task.started = time.time()
            try:
                task.result = run(task)
            except BaseException as exc:  # the runner reports skill errors itself; this is a last resort
                task.result = {"outcome": "error", "message": f"{type(exc).__name__}: {exc}"}
            finally:
                task.ended = time.time()
                with self.lock:
                    self.history.append(task)
                    del self.history[:-50]
                task.done.set()
                if self.on_finish is not None:
                    try:
                        self.on_finish(task)
                    except Exception:
                        pass

        task.thread = threading.Thread(target=body, name=f"iwis-{task.id}-{name}", daemon=True)
        task.thread.start()
        return task

    def cancel(self, reason: str) -> Task | None:
        with self.lock:
            task = self.current
        if task is None or task.done.is_set():
            return None
        task.control.cancel_reason = reason
        task.control.cancel.set()
        task.control.unpaused.set()
        return task

    def pause(self) -> Task | None:
        with self.lock:
            task = self.current
        if task is None or task.done.is_set():
            return None
        task.control.unpaused.clear()
        return task

    def unpause(self) -> Task | None:
        with self.lock:
            task = self.current
        if task is None or task.done.is_set():
            return None
        task.control.unpaused.set()
        return task

    def status(self) -> dict[str, Any]:
        with self.lock:
            current = self.current
            history = list(self.history[-8:])
        return {"current": current.to_dict() if current else None, "recent": [t.to_dict() for t in reversed(history)]}
