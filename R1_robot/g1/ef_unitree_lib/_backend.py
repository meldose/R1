"""Finds and loads the tested academy code that does the real robot I/O.

ef_unitree_lib does not re-implement DDS, the Dex3/Inspire protocols or the arm
IK: it sits on top of ``academy/sdk_wrapper.py`` (the same code the dashboard
uses).  This module puts the academy directory on ``sys.path`` and imports it
lazily, so ``import ef_unitree_lib`` works on a laptop without the Unitree SDK.

Environment:
    EF_ACADEMY_DIR   where sdk_wrapper.py lives (default: ../academy next to this package)
"""
from __future__ import annotations

import importlib
import os
import sys
from pathlib import Path

LIB_DIR = Path(__file__).resolve().parent
ACADEMY_DIR = Path(os.environ.get("EF_ACADEMY_DIR") or LIB_DIR.parent / "academy").resolve()
G1_DIR = ACADEMY_DIR.parent  # holds hand_pose_navigation/ (FK/IK, YOLO detector)

for _path in (ACADEMY_DIR, G1_DIR):
    if _path.is_dir() and str(_path) not in sys.path:
        sys.path.append(str(_path))

_sdk = None


def sdk():
    """The academy ``sdk_wrapper`` module (imported on first use)."""
    global _sdk
    if _sdk is None:
        if not (ACADEMY_DIR / "sdk_wrapper.py").is_file():
            raise ImportError(f"sdk_wrapper.py not found in {ACADEMY_DIR}; set EF_ACADEMY_DIR")
        _sdk = importlib.import_module("sdk_wrapper")
    return _sdk


def side_of(side: str) -> str:
    side = str(side).strip().lower()
    if side in ("left", "l"):
        return "left"
    if side in ("right", "r"):
        return "right"
    raise ValueError("side must be 'left' or 'right'")


def check(result, what: str = "command"):
    """Turns SDK return codes into exceptions: 0 (or a dict with ok/success True) passes."""
    code = result
    if isinstance(result, dict):
        if result.get("ok") is False or result.get("success") is False:
            raise RobotError(f"{what} failed: {result}")
        code = result.get("code", 0)
    if isinstance(code, tuple):
        code = code[0]
    try:
        code = int(code or 0)
    except (TypeError, ValueError):
        return result
    if code != 0:
        raise RobotError(f"{what} failed with code {code}")
    return result


class RobotError(RuntimeError):
    """A robot command was refused or failed."""
