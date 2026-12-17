"""Paths, project settings and explicitly uncalibrated parameters.

Nothing in here is a workstation measurement.  Geometry the project does not have yet
(tray matrix, slot pitch, connector size, insertion tolerances, workstation coordinates)
is stored as an *uncalibrated parameter*: ``{"value": None, "calibrated": False, ...}``.
Code that needs such a value must check ``is_calibrated`` and refuse otherwise.
"""
from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from typing import Any

ACADEMY = Path(__file__).resolve().parent.parent
CONFIG_DIR = Path(os.environ.get("IWIS_CONFIG_DIR") or ACADEMY / "iwis_configs")
TRAJECTORY_DIR = Path(os.environ.get("IWIS_TRAJECTORY_DIR") or ACADEMY / "iwis_trajectories")
LOG_DIR = Path(os.environ.get("IWIS_LOG_DIR") or ACADEMY / "iwis_logs")

# Project settings (not measurements).  Changed in the UI (Settings) or iwis_configs/settings.json.
DEFAULT_SETTINGS: dict[str, Any] = {
    "nominal_test_time_s": 20.7,     # nominal Prüfautomat cycle (configurable, never proof of completion)
    "test_timeout_s": 60.0,          # waiting for a completion signal longer than this is a fault
    "max_nio_before_block": 4,       # the machine may block after this many rejected components
    "default_hand": "right",
    "fixed_input_slot": 1,           # Generation 1: the one input position used
    "fixed_output_slot": 1,          # Generation 1: the one output position used
    "sim_time_scale": 1.0,           # simulation: 1.0 = real time, 0.1 = ten times faster
    "chat_wait_s": 30.0,             # a chat tool waits this long for its task before answering "under way"
    "joint_speed_rad_s": 0.35,       # physical replay: max average joint speed
    "pose_start_tolerance_rad": 0.10,  # physical replay: the arm must be this close to a trajectory's start pose
    "sensor_max_age_s": 0.5,         # joint state older than this blocks physical motion
}
SETTINGS_LIMITS: dict[str, tuple[float, float]] = {
    "nominal_test_time_s": (1.0, 600.0), "test_timeout_s": (5.0, 1800.0), "max_nio_before_block": (1, 20),
    "fixed_input_slot": (1, 40), "fixed_output_slot": (1, 40), "sim_time_scale": (0.001, 5.0),
    "chat_wait_s": (0.0, 120.0), "joint_speed_rad_s": (0.05, 0.6), "pose_start_tolerance_rad": (0.02, 0.5),
    "sensor_max_age_s": (0.05, 5.0),
}
SETTINGS_CHOICES: dict[str, tuple[str, ...]] = {"default_hand": ("right", "left")}


def uncalibrated(unit: str, note: str = "") -> dict[str, Any]:
    return {"value": None, "unit": unit, "calibrated": False, "source": None, "note": note, "updated": None}


def is_calibrated(param: Any) -> bool:
    return isinstance(param, dict) and bool(param.get("calibrated")) and param.get("value") is not None


def set_param(param: dict[str, Any], value: Any, source: str) -> dict[str, Any]:
    """A measured / taught value; ``value=None`` makes it uncalibrated again."""
    out = dict(param)
    out.update(value=value, calibrated=value is not None, source=source if value is not None else None,
               updated=time.strftime("%Y-%m-%d %H:%M:%S"))
    return out


def load_json(path: Path, default: Any) -> Any:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return default
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"{path} could not be read: {exc}") from exc


_write_lock = threading.Lock()


def save_json(path: Path, data: Any) -> None:
    path = Path(path)
    with _write_lock:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(path.suffix + ".tmp")
        tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        os.replace(tmp, path)


class Settings:
    """Project settings with bounds, persisted to iwis_configs/settings.json."""

    def __init__(self, path: Path | None = None) -> None:
        self.path = Path(path) if path else CONFIG_DIR / "settings.json"
        self.values = dict(DEFAULT_SETTINGS)
        stored = load_json(self.path, {})
        for key, value in (stored or {}).items():
            if key in DEFAULT_SETTINGS:
                try:
                    self.values[key] = self._clean(key, value)
                except ValueError:
                    pass

    def __getitem__(self, key: str) -> Any:
        return self.values[key]

    def get(self, key: str, default: Any = None) -> Any:
        return self.values.get(key, default)

    @staticmethod
    def _clean(key: str, value: Any) -> Any:
        if key not in DEFAULT_SETTINGS:
            raise ValueError(f"unknown setting {key!r}")
        if key in SETTINGS_CHOICES:
            if value not in SETTINGS_CHOICES[key]:
                raise ValueError(f"{key} must be one of {SETTINGS_CHOICES[key]}")
            return value
        low, high = SETTINGS_LIMITS[key]
        number = float(value)
        if number != number:  # NaN
            raise ValueError(f"{key} is not a number")
        number = max(low, min(high, number))
        return int(round(number)) if isinstance(DEFAULT_SETTINGS[key], int) else number

    def set(self, key: str, value: Any, persist: bool = True) -> Any:
        self.values[key] = self._clean(key, value)
        if persist:
            save_json(self.path, self.values)
        return self.values[key]

    def describe(self) -> list[dict[str, Any]]:
        return [{"key": k, "value": v, "default": DEFAULT_SETTINGS[k], "limits": SETTINGS_LIMITS.get(k),
                 "choices": SETTINGS_CHOICES.get(k)} for k, v in self.values.items()]
