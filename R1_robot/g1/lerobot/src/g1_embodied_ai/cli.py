from __future__ import annotations

import argparse
import platform
import sys

from .coordination import CommandArbiter
from .orchestration import TaskOrchestrator
from .safety import SafetySupervisor
from .types import TaskRequest, TaskState


def diagnostics() -> int:
    print(f"python={sys.version.split()[0]}")
    print(f"platform={platform.platform()}")
    try:
        import torch  # type: ignore
        print(f"torch={torch.__version__} cuda={torch.cuda.is_available()}")
    except ImportError:
        print("torch=not-installed")
    try:
        import mujoco  # type: ignore
        print(f"mujoco={mujoco.__version__}")
    except ImportError:
        print("mujoco=not-installed")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="g1")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("diagnostics")
    for name in ("simulation", "teleop", "locomotion", "manipulation", "record", "replay", "train", "inference-server", "safe-stop"):
        sub.add_parser(name)
    task = sub.add_parser("task")
    task.add_argument("instruction")
    task.add_argument("--simulation", action="store_true", default=False)
    args = parser.parse_args(argv)
    if args.command == "diagnostics":
        return diagnostics()
    if args.command == "task":
        if not args.simulation:
            parser.error("hardware execution is disabled; pass --simulation")
        orchestrator = TaskOrchestrator(CommandArbiter(SafetySupervisor()))
        states = orchestrator.plan(TaskRequest(args.instruction, simulation=True))
        print(" -> ".join(state.value for state in [TaskState.IDLE, *orchestrator.history, *states]))
        return 0
    if args.command == "safe-stop":
        print("simulation safe-stop requested; no hardware backend is enabled")
        return 0
    print(f"{args.command}: interface reserved; hardware/policy dependencies are not installed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
