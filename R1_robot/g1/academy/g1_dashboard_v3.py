#!/usr/bin/env python3
"""G1 Dashboard V3: the V2 dashboard in a workspace layout, behind a login.

Run from academy/:

    G1_DASHBOARD_PASSWORD=... python3 g1_dashboard_v3.py     # same flags as g1_dashboard_v2.py
    python3 g1_dashboard_v3.py --off-robot                   # UI test: simulated robot

No password set: one is generated and printed at startup (user G1_DASHBOARD_USER,
default "admin").  There are no tabs any more:

  * left sidebar     the chat (toggle, drag the edge to resize)
  * centre           one large perception view with a small nav: main, depth,
                     recognition, reach, lidar2d, lidar3d; under it the mode,
                     hand and arm buttons
  * right sidebar    Unity-style inspector with foldable sections: agent tool
                     access, objects to recognize, ArUco patterns (one per
                     column), view overlays, teleop and browser IK, the /wbc
                     remote controller session, SLAM and navigation, settings
  * modals           Monitor (state, jetson, topics, services) and Help
  * /usecases        cards linking to the use case pages: /usecases/sort (sorting
                     controls and views) and /usecases/mocap (camera view plus
                     teleoperation from ../mocap/sonic and ../mocap/teleop)

g1_dashboard.py and g1_dashboard_v2.py are imported, not edited: their backend
is reused and this page is assembled at startup from their markup and script
sections, with exact-text patches that fail at startup if the source changes.

The login protects every API route and stream.  The browser keeps the user name
and a server-issued session token in sessionStorage, never the password, so
closing the tab ends the session.  The dashboard is served over plain HTTP, so
use it on a trusted network: the login stops casual access, not a network sniffer.
"""
from __future__ import annotations

import argparse
import hashlib
import hmac
import html
import importlib
import importlib.abc
import importlib.util
import json
import math
import os
import re
import secrets
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

import g1_dashboard_v2 as v2  # g1_dashboard handles --off-robot stubbing before robot modules load

base = v2.base
np, cv2 = base.np, base.cv2

# Which hands are built in (Settings → Arms & hands).  The quick-bar Open/Close,
# the o/c keys and the inspector's tactile section follow this choice.  Added to
# the shared dicts/lists in place so G1Console loads and persists them too.
HAND_TYPES = ["dex3", "inspire"]
INSPIRE_TRANSPORTS = ["serial", "modbus"]
base.g1_cli.DEFAULT_SETTINGS.setdefault("hand_type", "inspire")
base.g1_cli.DEFAULT_SETTINGS.setdefault("inspire_transport", "serial")
if not any(f[0] == "hand_type" for f in base.SETTINGS_FIELDS):
    base.SETTINGS_FIELDS += [
        ("hand_type", "Hands built in", HAND_TYPES, None, None, None, "Arms & hands"),
        ("inspire_transport", "Inspire hand interface (serial = USB-RS485, modbus = network)", INSPIRE_TRANSPORTS,
         None, None, None, "Arms & hands"),
    ]


# The V2 sort modules import `sorting_v2`; the file is sorting_backup_v2.py since the 2026-11-02 merge.
# Resolved lazily and to the same module object, so its State enum compares equal everywhere.
class _SortingV2Alias(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name: str, path: Any = None, target: Any = None) -> Any:
        if name != "sorting_v2" or importlib.util.find_spec("sorting_backup_v2") is None:
            return None
        return importlib.util.spec_from_loader(name, self)

    def create_module(self, spec: Any) -> Any:
        return importlib.import_module("sorting_backup_v2")

    def exec_module(self, module: Any) -> None:
        pass


if not (Path(__file__).resolve().parent / "sorting_v2.py").exists() and not any(
        type(f).__name__ == "_SortingV2Alias" for f in sys.meta_path):
    sys.meta_path.insert(0, _SortingV2Alias())


# ---------------------------------------------------------------------------
# Inspire hands for the finger users that were written for the Dex3
# ---------------------------------------------------------------------------
# With "Hands built in" = inspire, /wbc's grip (A button, grip slider, hand
# mode), the sort use case (and the chat agent's grab/place, which run on the
# sort pipeline) and the mocap glove programs drive the Inspire RH56 hands over
# the chosen "Inspire hand interface" instead of the Dex3.

INSPIRE_GRIP_SPEED = 600       # hand speed limit for /wbc grip moves (0..1000)
INSPIRE_GRIP_FORCE = 500       # hand force limit for /wbc grip moves: a finger stops on the object and presses
INSPIRE_GRIP_STAGE_S = 0.4     # big jumps: thumb rotation (closing) / thumb bend (opening) leads by this


def inspire_grip_targets(percent: float) -> list[int]:
    """Dex3-style grip percentage (0 open, 100 closed) as Inspire angles (1000 = open).

    The thumb rotates into opposition over the first 40 % so it meets the
    fingers from the front instead of landing on them."""
    a = max(0.0, min(1.0, float(percent) / 100.0))
    curl = int(round(1000 * (1.0 - a)))
    return [curl, curl, curl, curl, curl, int(round(1000 * min(1.0, a / 0.4)))]



def inspire_serial_ports() -> dict[str, str]:
    """sdk_wrapper's Inspire serial ports (udev names), also with the off-robot stub."""
    return dict(getattr(base.sdk_wrapper, "INSPIRE_SERIAL_PORTS", None) or {"right": "/dev/inspire_right", "left": "/dev/inspire_left"})

class InspireGripStream:
    """Streams grip percentages to the Inspire hands for /wbc's 10 Hz loop.

    The latest value per hand wins and is sent from a worker thread, so the IK
    loop never waits on the serial link; a failed send is reported on the next
    write (wbc_ik shows it as "write failed")."""

    def __init__(self, dash: Any) -> None:
        self.dash = dash
        self._want: dict[str, float] = {}
        self._sent: dict[str, float] = {}
        self._errors: dict[str, str] = {}
        self._cv = threading.Condition()
        self._thread: threading.Thread | None = None

    def write(self, hand: str, percent: float) -> dict[str, Any]:
        side = str(hand).strip().lower()
        if side not in ("left", "right"):
            raise ValueError(f"hand must be left or right, got {hand!r}")
        conflict = self.dash._inspire_conflict()
        if conflict:
            raise RuntimeError(conflict)
        percent = max(0.0, min(100.0, float(percent)))
        with self._cv:
            error = self._errors.pop(side, None)
            self._want[side] = percent
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="inspire-grip", daemon=True)
                self._thread.start()
            self._cv.notify()
        if error:
            raise RuntimeError(error)
        return {"hand": side, "ok": True, "action": "write_inspire_grip", "percent": percent}

    def _pending(self) -> dict[str, float]:
        return {s: p for s, p in self._want.items() if s not in self._sent or abs(p - self._sent[s]) >= 1.0}

    def _run(self) -> None:
        while True:
            with self._cv:
                while not self._pending():
                    self._cv.wait()
                jobs = self._pending()
            for side, percent in jobs.items():
                self._send(side, percent)

    def _move(self, side: str, targets: list[int]) -> None:
        result = self.dash.robot.move_inspire_hand(targets, side, duration_s=0.0, speed=INSPIRE_GRIP_SPEED,
                                                   force=INSPIRE_GRIP_FORCE, transport=self.dash.settings.get("inspire_transport"))
        if not isinstance(result, dict) or not result.get("ok"):
            raise RuntimeError((result or {}).get("detail") or (result or {}).get("error") or "Inspire hand not answering")

    def _send(self, side: str, percent: float) -> None:
        previous = self._sent.get(side)
        target = inspire_grip_targets(percent)
        try:
            if previous is not None and abs(percent - previous) >= 40.0:
                stage = inspire_grip_targets(previous)
                lead = 5 if percent > previous else 4  # closing: thumb rotates in first; opening: thumb straightens first
                stage[lead] = target[lead]
                self._move(side, stage)
                time.sleep(INSPIRE_GRIP_STAGE_S)
            self._move(side, target)
        except Exception as exc:
            with self._cv:
                self._errors[side] = f"Inspire {side}: {exc}"
        with self._cv:
            self._sent[side] = percent  # also after a failure: no hot retry loop, the next change tries again


class _HandRoutedRobot:
    """The robot as wbc_ik sees it: Dex3 grip writes go to the Inspire hands
    while Settings → Hands built in is inspire (checked on every write)."""

    def __init__(self, dash: Any, stream: InspireGripStream) -> None:
        self._dash = dash
        self._stream = stream

    def __getattr__(self, name: str) -> Any:
        return getattr(self._dash.robot, name)

    def write_dex3_grip(self, hand: str, percent: float, **gains: Any) -> dict[str, Any]:
        if self._dash.settings.get("hand_type") == "inspire":
            return self._stream.write(hand, percent)
        return self._dash.robot.write_dex3_grip(hand, percent, **gains)


class _WbcModule:
    """wbc_ik with IKPoseController built on the hand-routing robot."""

    def __init__(self, module: Any, robot: _HandRoutedRobot) -> None:
        self._module = module
        self._robot = robot

    def __getattr__(self, name: str) -> Any:
        return getattr(self._module, name)

    def IKPoseController(self, robot: Any, *args: Any, **kwargs: Any) -> Any:  # noqa: N802 (wbc_ik's name)
        return self._module.IKPoseController(self._robot, *args, **kwargs)


class WbcSessionV3(base.WbcSession):
    """The /wbc session (and the control session's IK) with the hand routed by the hand setting."""

    def __init__(self, dash: Any, args: argparse.Namespace) -> None:
        super().__init__(dash, args)
        self.grip_stream = InspireGripStream(dash)
        self._robot = _HandRoutedRobot(dash, self.grip_stream)

    def _module(self) -> Any:  # base calls self._module() / dash.wbc._module()
        return _WbcModule(base.WbcSession._module(), self._robot)

    def status(self) -> dict[str, Any]:
        out = super().status()
        if self.dash.settings.get("hand_type") == "inspire" and isinstance(out.get("status"), str):
            out["status"] = out["status"].replace("Dex3", "Inspire")
        return out


class SortSessionV3(v2.SortSessionV2):
    """The V2 sort session with the hand from Settings → Hands built in.

    inspire: inspire_grip.InspireGraspPipeline (the InspireGrip on the sort
    arm, transport following "Inspire hand interface").  A change of the
    setting rebuilds the pipeline the next time it is idle and used.  The arm
    geometry (sort_v2_config hand section) stays the Dex3's: calibrate it."""

    def __init__(self, dash: Any, args: Any) -> None:
        super().__init__(dash, args)
        self.hand_kind: str | None = None

    def _drop_if_hand_changed(self, want: str) -> None:
        if self._pipeline is None or self.hand_kind == want or self.dash.off_robot or self.busy():
            return
        self.yield_arms()
        with self._lock:
            sorter, self.sorter, self._pipeline = self.sorter, None, None
        if sorter is not None:
            sorter.close()
        self.dash.say("system", f"/sort: hands changed to {want}; the sort pipeline is rebuilt.")

    def pipeline(self) -> Any:
        want = "inspire" if self.dash.settings.get("hand_type") == "inspire" else "dex3"
        self._drop_if_hand_changed(want)
        if want == "dex3" or self.dash.off_robot:
            before = self._pipeline
            pipeline = super().pipeline()
            if pipeline is not before and not self.dash.off_robot:
                self.hand_kind = "dex3"
            return pipeline
        self.dash._require_live()
        with self._lock:
            if self._pipeline is not None:
                return self._pipeline
            if np is None or cv2 is None:
                raise base.LiveRequired("The V2 sort pipeline needs numpy and opencv-contrib-python.")
            try:
                import sort_v2_config
                import inspire_grip
            except ImportError as exc:
                raise base.LiveRequired(f"The Inspire sort pipeline could not load its modules: {exc}") from exc
            cfg = sort_v2_config.default_config()
            camera, notes = sort_v2_config.load_calibration(cfg, base.HERE / "sort_v2_calibration.json")
            # transport None: sdk_wrapper.INSPIRE_TRANSPORT, which _apply_hand_settings keeps on the setting.
            inspire_grip.InspireGraspPipeline.grip_tuning = inspire_grip.InspireGripTuning(transport=None)
            openai_vision = self.args.vision_backend == "openai"
            self._pipeline = inspire_grip.InspireGraspPipeline(
                self.dash.robot, self.args.rgbd, cfg=cfg, vision_backend=self.args.vision_backend,
                vision_model=self.args.openai_vision_model if openai_vision else self.args.vision_model)
            if camera is not None:
                with self._pipeline.lock:
                    self._pipeline.camera_extrinsic = camera
            self.hand_kind = "inspire"
            self.dash.say("system", f"/sort pipeline: Inspire hand over {self.dash.settings.get('inspire_transport')}"
                          + (f"; calibration: {'; '.join(notes)}" if notes else ""))
        return self._pipeline


TITLE = "G1 Dashboard V3"
SESSION_TTL_S = 12 * 3600.0
MAX_LOGIN_FAILURES = 5
LOGIN_LOCKOUT_S = 30.0
PERCEPTION_IDLE_S = 5.0
MAX_OBJECTS = 40
MAX_PATTERNS = 12

# Always listed in the recognition view; they can be switched off, not removed.
HARDCODED_OBJECTS = [("human", "person"), ("desk", "desk"), ("shelf", "shelf")]
DEFAULT_OBJECTS = [("chair", "chair"), ("door", "door"), ("box", "cardboard box"), ("bottle", "bottle"), ("cup", "cup")]
# Same layout and dictionaries as sorting.DEFAULT_PATTERNS (Spot A and Spot B).
DEFAULT_PATTERNS = [
    {"name": "Spot A", "dict": "DICT_6X6_250", "first_id": 0, "marker_mm": 30.0, "rows": 4, "cols": 3, "gap_mm": 6.0, "enabled": True},
    {"name": "Spot B", "dict": "DICT_7X7_250", "first_id": 0, "marker_mm": 30.0, "rows": 4, "cols": 3, "gap_mm": 6.0, "enabled": True},
]
# One card per entry on /usecases; a new use case page only needs a line here and a page in build_pages.
USECASES = [
    {"path": "/usecases/sort", "title": "Sorting",
     "description": "Pick two kinds of objects with the right arm and place each on its ArUco spot, with live views, configuration and diagnostics."},
    {"path": "/usecases/mocap", "title": "Mocap teleoperation",
     "description": "Watch the camera and run whole-body teleoperation with SONIC, motion retargeting and the glove bridges for the Dex3 and RH56 hands."},
]
ARUCO_DICTIONARIES = {
    "DICT_4X4_50": 50, "DICT_4X4_100": 100, "DICT_4X4_250": 250, "DICT_5X5_50": 50, "DICT_5X5_100": 100, "DICT_5X5_250": 250,
    "DICT_6X6_50": 50, "DICT_6X6_100": 100, "DICT_6X6_250": 250, "DICT_7X7_50": 50, "DICT_7X7_250": 250, "DICT_ARUCO_ORIGINAL": 1024,
}


# ---------------------------------------------------------------------------
# Login
# ---------------------------------------------------------------------------

class Auth:
    """One operator account and in-memory session tokens (restart = log in again)."""

    def __init__(self, user: str, password: str) -> None:
        self.user = user
        self._digest = hashlib.sha256(password.encode("utf-8")).digest()
        self._sessions: dict[str, float] = {}
        self._failures: dict[str, tuple[int, float]] = {}
        self._lock = threading.Lock()

    def login(self, client: str, user: str, password: str) -> tuple[int, dict[str, Any]]:
        now = time.monotonic()
        with self._lock:
            count, until = self._failures.get(client, (0, 0.0))
            if count >= MAX_LOGIN_FAILURES and now < until:
                return 429, {"error": f"Too many failed logins; try again in {until - now:.0f} s."}
            digest = hashlib.sha256(password.encode("utf-8")).digest()
            ok = hmac.compare_digest(user.encode("utf-8"), self.user.encode("utf-8"))
            ok = hmac.compare_digest(digest, self._digest) and ok
            if not ok:
                count = 1 if count >= MAX_LOGIN_FAILURES else count + 1
                self._failures[client] = (count, now + LOGIN_LOCKOUT_S)
                return 401, {"error": "Wrong user name or password."}
            self._failures.pop(client, None)
            self._sessions = {t: exp for t, exp in self._sessions.items() if exp > now}
            token = secrets.token_urlsafe(32)
            self._sessions[token] = now + SESSION_TTL_S
        return 200, {"ok": True, "user": self.user, "token": token}

    def check(self, token: str | None) -> bool:
        if not token:
            return False
        now = time.monotonic()
        with self._lock:
            expires = self._sessions.get(token)
            if expires is None or expires <= now:
                self._sessions.pop(token, None)
                return False
            self._sessions[token] = now + SESSION_TTL_S
        return True

    def logout(self, token: str | None) -> None:
        with self._lock:
            self._sessions.pop(token or "", None)


# ---------------------------------------------------------------------------
# Inspector settings and perception
# ---------------------------------------------------------------------------

class Store:
    """Inspector settings kept across restarts: agent tool switches, objects, patterns."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.lock = threading.RLock()
        self.agent_disabled: set[str] = set()
        self.objects = [{"name": n, "prompt": p, "enabled": True, "core": True} for n, p in HARDCODED_OBJECTS]
        self.objects += [{"name": n, "prompt": p, "enabled": True, "core": False} for n, p in DEFAULT_OBJECTS]
        self.patterns = [dict(p) for p in DEFAULT_PATTERNS]
        try:
            saved = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return
        if isinstance(saved, dict):
            self.agent_disabled = {str(n) for n in saved.get("agent_disabled") or []}
            try:
                self.objects = self.clean_objects(saved.get("objects") or self.objects)
                self.patterns = self.clean_patterns(saved.get("patterns") if isinstance(saved.get("patterns"), list) else self.patterns)
            except (TypeError, ValueError, AttributeError) as exc:
                print(f"Ignoring invalid saved objects/patterns in {path}: {exc}", file=sys.stderr)

    def save(self) -> None:
        with self.lock:
            data = {"agent_disabled": sorted(self.agent_disabled), "objects": self.objects, "patterns": self.patterns}
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
            os.replace(temporary, self.path)

    @staticmethod
    def clean_objects(items: Any) -> list[dict[str, Any]]:
        """Hardcoded entries always stay, first; anything else is free text."""
        given = {str(o.get("name", "")).strip().lower(): o for o in items}
        core_names = [n for n, _p in HARDCODED_OBJECTS]
        out = []
        for name, prompt in HARDCODED_OBJECTS:
            out.append({"name": name, "prompt": prompt, "enabled": bool(given.get(name, {}).get("enabled", True)), "core": True})
        for raw_name, item in given.items():
            name = raw_name[:40]
            if not name or name in core_names:
                continue
            prompt = str(item.get("prompt") or name).strip()[:60] or name
            out.append({"name": name, "prompt": prompt, "enabled": bool(item.get("enabled", True)), "core": False})
        if len(out) > MAX_OBJECTS:
            raise ValueError(f"At most {MAX_OBJECTS} objects can be listed.")
        return out

    @staticmethod
    def clean_patterns(items: Any) -> list[dict[str, Any]]:
        if len(items) > MAX_PATTERNS:
            raise ValueError(f"At most {MAX_PATTERNS} patterns can be listed.")
        out = []
        for i, item in enumerate(items):
            dictionary = str(item.get("dict"))
            if dictionary not in ARUCO_DICTIONARIES:
                raise ValueError(f"Unknown ArUco dictionary {dictionary!r}.")
            first_id, rows, cols = int(item.get("first_id", 0)), int(item.get("rows", 1)), int(item.get("cols", 1))
            if first_id < 0 or not 1 <= rows <= 20 or not 1 <= cols <= 20:
                raise ValueError("First ID must be 0 or more; rows and columns 1 to 20.")
            if first_id + rows * cols > ARUCO_DICTIONARIES[dictionary]:
                raise ValueError(f"{dictionary} only has IDs 0-{ARUCO_DICTIONARIES[dictionary] - 1}; "
                                 f"this pattern needs up to {first_id + rows * cols - 1}.")
            marker, gap = float(item.get("marker_mm", 30.0)), float(item.get("gap_mm", 0.0))
            if not (0.0 < marker <= 1000.0 and 0.0 <= gap <= 1000.0):
                raise ValueError("Marker size must be above 0 and gap 0 or more, in millimetres.")
            out.append({"name": str(item.get("name") or f"Pattern {i + 1}").strip()[:40], "dict": dictionary, "first_id": first_id,
                        "marker_mm": marker, "rows": rows, "cols": cols, "gap_mm": gap, "enabled": bool(item.get("enabled", True))})
        return out


class VisionViewV3(base.VisionView):
    """Adds a switchable hull overlay and an unannotated "raw" stream."""

    def __init__(self, endpoint: str) -> None:
        super().__init__(endpoint)
        self.params["hulls"] = True
        self.frames["raw"] = (0, None, "image/jpeg")

    def set_params(self, body: dict[str, Any]) -> dict[str, Any]:
        if "hulls" in body:
            self.params["hulls"] = bool(body["hulls"])
        return super().set_params(body)

    def _process(self, parts: list[bytes]) -> None:
        with self.cond:
            self.frames["raw"] = (self.frames["raw"][0] + 1, bytes(parts[0]), "image/jpeg")
            self.cond.notify_all()
        super()._process(parts)

    def _draw_rgb(self, rgb: Any, obstacles: list[dict[str, Any]], floor: Any, factor: int) -> Any:
        return super()._draw_rgb(rgb, obstacles if self.params.get("hulls", True) else [], floor, factor)

    def stream(self, handler: Any, kind: str) -> None:
        super().stream(handler, "rgb" if kind == "raw" and self.sim is not None else kind)

    def snapshot(self, kind: str) -> tuple[bytes | None, str]:
        return super().snapshot("rgb" if kind == "raw" and self.sim is not None else kind)


class Perception:
    """Object recognition and ArUco detection for the views, run while someone watches.

    Results are normalized image coordinates; the browser draws them over the
    stream.  Recognition uses local YOLO-World (per-frame cloud vision would be
    slow and billed); in --off-robot mode results come from the simulated scene.
    """

    def __init__(self, dash: Any, store: Store, vision_model: str) -> None:
        self.dash = dash
        self.store = store
        self.vision_model = vision_model
        self.want_objects = False
        self.want_aruco = False
        self.last_viewer = 0.0
        self.detections: list[dict[str, Any]] = []
        self.markers: list[dict[str, Any]] = []
        self.message = "Idle"
        self.fps = 0.0
        self.sim: Any = None
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._model: Any = None
        self._classes: list[str] = []
        self._aruco: dict[str, Any] = {}
        self._seq = -1

    def status(self, want: str) -> dict[str, Any]:
        self.want_objects = "objects" in want
        self.want_aruco = "aruco" in want
        self.last_viewer = time.monotonic()
        with self._lock:
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._run, name="g1-dash-perception", daemon=True)
                self._thread.start()
        return {"message": self.message, "fps": round(self.fps, 1), "simulated": self.sim is not None,
                "detections": self.detections if self.want_objects else [], "markers": self.markers if self.want_aruco else []}

    def _run(self) -> None:
        while time.monotonic() - self.last_viewer <= PERCEPTION_IDLE_S:
            started = time.monotonic()
            try:
                worked = self._sim_step() if self.sim is not None else self._step()
                if worked:
                    elapsed = max(1e-3, time.monotonic() - started)
                    self.fps = 0.7 * self.fps + 0.3 / elapsed if self.fps else 1.0 / elapsed
            except Exception as exc:
                self.message = f"Recognition failed: {type(exc).__name__}: {exc}"
            time.sleep(max(0.05, 0.3 - (time.monotonic() - started)))
        self.message = "Idle"

    def _sim_step(self) -> bool:
        objects = {o["name"] for o in self.store.objects if o["enabled"]}
        patterns = [p for p in self.store.patterns if p["enabled"]]
        self.detections, self.markers = self.sim.perceive(objects, patterns)
        self.message = "Simulated scene (ground truth, no detector running)"
        return True

    def _step(self) -> bool:
        if np is None or cv2 is None:
            self.message = "Recognition needs numpy and opencv-contrib-python."
            return False
        seq, jpeg, _mime = self.dash.vision.frames["raw"]
        if jpeg is None:
            self.dash.vision.touch()
            self.message = str(self.dash.vision.info.get("message", "Waiting for camera frames"))
            return False
        if seq == self._seq:
            return False
        self._seq = seq
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return False
        notes = []
        self.markers = self._find_markers(image, notes) if self.want_aruco else []
        self.detections = self._find_objects(image, notes) if self.want_objects else []
        self.message = " · ".join(notes) or "Running"
        return True

    def _find_objects(self, image: Any, notes: list[str]) -> list[dict[str, Any]]:
        enabled = [o for o in self.store.objects if o["enabled"]]
        if not enabled:
            notes.append("No objects enabled")
            return []
        if self._model is None:
            try:
                from ultralytics import YOLOWorld
            except ImportError:
                notes.append("Object recognition needs the ultralytics package")
                return []
            local = Path(__file__).resolve().parent / "visualizations" / self.vision_model
            self._model = YOLOWorld(str(local if local.exists() else self.vision_model))
            self._classes = []
        prompts = [o["prompt"] for o in enabled]
        if prompts != self._classes:
            self._model.set_classes(prompts)
            self._classes = prompts
        result = self._model.predict(image, conf=0.25, verbose=False)[0]
        h, w = image.shape[:2]
        depth = self.dash.vision.depth_m
        out = []
        boxes = result.boxes
        for xyxy, cls, conf in zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist()):
            x0, y0, x1, y1 = xyxy
            distance = None
            if depth is not None and depth.shape[:2] == (h, w):
                patch = depth[int(y0 + 0.35 * (y1 - y0)):int(y0 + 0.65 * (y1 - y0)) + 1,
                              int(x0 + 0.35 * (x1 - x0)):int(x0 + 0.65 * (x1 - x0)) + 1]
                valid = patch[patch > 0]
                distance = round(float(np.median(valid)), 2) if valid.size else None
            out.append({"label": enabled[int(cls)]["name"], "score": round(float(conf), 2),
                        "box": [round(x0 / w, 4), round(y0 / h, 4), round(x1 / w, 4), round(y1 / h, 4)], "distance": distance})
        return out

    def _find_markers(self, image: Any, notes: list[str]) -> list[dict[str, Any]]:
        if not hasattr(cv2, "aruco"):
            notes.append("ArUco needs opencv-contrib-python")
            return []
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]
        found: dict[str, tuple[Any, Any]] = {}
        out = []
        for pattern in self.store.patterns:
            if not pattern["enabled"]:
                continue
            dictionary = pattern["dict"]
            if dictionary not in found:
                found[dictionary] = self._detect_dictionary(gray, dictionary)
            corners, ids = found[dictionary]
            if ids is None:
                continue
            first, last = pattern["first_id"], pattern["first_id"] + pattern["rows"] * pattern["cols"]
            seen = [(int(i), c) for i, c in zip(ids.flatten().tolist(), corners) if first <= int(i) < last]
            if seen:
                out.append({"name": pattern["name"], "dict": dictionary, "ids": sorted(i for i, _c in seen),
                            "expected": pattern["rows"] * pattern["cols"],
                            "quads": [[[round(float(x) / w, 4), round(float(y) / h, 4)] for x, y in c.reshape(-1, 2)] for _i, c in seen]})
        return out

    def _detect_dictionary(self, gray: Any, name: str) -> tuple[Any, Any]:
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
        if hasattr(aruco, "ArucoDetector"):
            detector = self._aruco.get(name)
            if detector is None:
                detector = self._aruco[name] = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
            corners, ids, _rejected = detector.detectMarkers(gray)
        else:
            corners, ids, _rejected = aruco.detectMarkers(gray, dictionary)
        return corners, ids


# ---------------------------------------------------------------------------
# Mocap teleoperation: ../mocap/sonic and ../mocap/teleop as terminal processes
# ---------------------------------------------------------------------------

MOCAP_ROOT = base.HERE.parent / "mocap"
SONIC_DIR = MOCAP_ROOT / "sonic"
TELEOP_DIR = MOCAP_ROOT / "teleop"
SONIC_BINARY = SONIC_DIR / "bin" / "g1_deploy_onnx_ref"
SONIC_STAMP = SONIC_DIR / "logs" / "teleop_safety" / "VALIDATED"
# The only keys the browser may send to the controller.  Its keyboard handler
# has more (planner motion, heading), which the terminal-free page does not need.
SONIC_KEYS = {"]": b"]", "enter": b"\n", "space": b" ", "O": b"O"}
ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b\][^\x07]*\x07|\x1b[@-_]")
HOST_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9.\-]{0,252}$")
# A program waiting for its operator.  Never answered automatically.
PROMPTS = ((re.compile(r"type enable", re.I), "word", "ENABLE"), (re.compile(r"type run\b", re.I), "word", "RUN"),
           # Not SONIC's startup hint "Press ENTER to toggle between loaded motions and ZMQ stream".
           (re.compile(r"press enter(?! to toggle)", re.I), "enter", ""))
STATUS_RE = re.compile(r"mode=(\w+) deadman=(\w+) src=(\w+) frame_age=(-?\d+)ms.*?temp=(-?\d+)C")


def _field(key: str, label: str, kind: str, default: Any, options: Any = None, hint: str = "") -> dict[str, Any]:
    return {"key": key, "label": label, "type": kind, "default": default, "options": options, "hint": hint}


_SONIC_FIELDS = [
    _field("streamer", "Retargeting host", "text", "10.34.0.135", hint="Computer running the retargeter (ZMQ publisher). Use localhost if it runs on this robot."),
    _field("port", "ZMQ port", "number", 5556),
    _field("model", "Model", "select", "release", ["release", "low_latency"]),
]
MOCAP_PROFILES = [
    {"id": "sonic_check", "group": "sonic", "title": "Check installation", "summary": "check_onboard.sh: architecture, TensorRT version, models and libraries. Changes nothing.", "fields": []},
    {"id": "sonic_selftest", "group": "sonic", "title": "Safety selftest", "summary": "teleop_safe.sh selftest: offline tests and a dry run with injected faults on loopback. A pass is required before a real run.",
     "fields": [_SONIC_FIELDS[2]]},
    {"id": "sonic_dry", "group": "sonic", "title": "Dry run", "summary": "teleop_safe.sh dry-run: the full pipeline against the live mocap stream. Nothing is sent to the robot.",
     "fields": _SONIC_FIELDS + [_field("iface", "Network", "iface", "lo", hint="lo uses a synthetic robot state; the robot interface reads the real state but still sends nothing.")]},
    {"id": "sonic_real", "group": "sonic", "title": "Real robot", "summary": "teleop_safe.sh real: SONIC controls the physical robot through the safety layer. Needs a passing selftest for the same model, and you type ENABLE.",
     "fields": _SONIC_FIELDS + [_field("iface", "Network", "iface", "", hint="Auto picks the 192.168.123.x interface.")],
     "danger": True, "checklist": ["The robot is suspended and unloaded", "The physical emergency stop is in someone's hand", "The workspace is clear", "The selftest passed for this model"]},
    {"id": "sonic_dex3", "group": "sonic", "title": "Whole robot with Dex3 gloves", "summary": "teleop/run_sonic_with_dex3.py: the retargeted body stream and the MotionStudio gloves from one operator computer. SONIC (run_onboard.sh, without the teleop_safe.sh safety layer) drives the body and both Dex3 hands. A hand that is not connected is skipped. You type RUN.",
     "fields": [_field("host", "Operator host", "text", "10.34.0.60", hint="Runs Teleop Studio (ZMQ pose publisher) and MotionStudio (glove UDP). Packets from other machines are ignored."),
                _field("port", "ZMQ port", "number", 5556), _field("udp_port", "Glove UDP port", "number", 9999),
                _field("model", "Model", "select", "release", ["release", "low_latency"]),
                _field("hands", "Gloves drive", "select", "both", ["both", "left", "right", "none"], hint="Other wrists hold their position."),
                _field("iface", "Network", "iface", "eth0"),
                _field("recalibrate", "Recalibrate gloves", "check", False, hint="Three poses per glove: open, fist, thumb across the palm.")],
     "danger": True, "confirm_word": "RUN", "deadman": False,
     "checklist": ["The robot is suspended and unloaded", "The physical emergency stop is in someone's hand", "The workspace is clear", "The Dex3 hands are mechanically safe to move"]},
    {"id": "sonic_rh56", "group": "sonic", "title": "Whole robot with RH56 gloves", "summary": "teleop/run_sonic_with_rh56.py: the retargeted body stream and the MotionStudio gloves from one operator computer. SONIC (run_onboard.sh, without the teleop_safe.sh safety layer) drives the body; the Inspire RH56 hands follow the gloves with rh56_glove_bridge's calibration and mapping. A hand that does not answer is skipped. You type RUN.",
     "fields": [_field("host", "Operator host", "text", "10.34.0.60", hint="Runs Teleop Studio (ZMQ pose publisher) and MotionStudio (glove UDP). Packets from other machines are ignored."),
                _field("port", "ZMQ port", "number", 5556), _field("udp_port", "Glove UDP port", "number", 9999),
                _field("model", "Model", "select", "release", ["release", "low_latency"]),
                _field("hands", "Gloves drive", "select", "both", ["both", "left", "right", "none"], hint="Other hands are not commanded."),
                _field("transport", "Hand connection", "select", "serial", ["serial", "modbus"], hint="serial: USB-RS485 adapters (sdk_wrapper's link, udev names). modbus: legacy hands on the robot network (right 192.168.123.210, left .211)."),
                _field("serial_port_left", "Left serial port", "text", "/dev/inspire_left", hint="Serial connection only. udev name; never swaps with the right hand."),
                _field("serial_port_right", "Right serial port", "text", "/dev/inspire_right", hint="Serial connection only. udev name; never swaps with the left hand."),
                _field("speed", "Hand speed", "number", 200, hint="0..1000. Below ~100 the hands are too slow for the startup check."),
                _field("force", "Hand force", "number", 150, hint="0..1000 force limit."),
                _field("iface", "Network", "iface", "eth0"),
                _field("skip_startup", "Skip the startup hand check", "check", False, hint="Normally each hand opens and closes once before teleoperation, then the program waits for ENTER."),
                _field("recalibrate", "Recalibrate gloves", "check", False, hint="Six poses per glove: open, closed, thumb tip extended/bent, thumb base neutral/rotated.")],
     "danger": True, "confirm_word": "RUN", "deadman": False,
     "checklist": ["The robot is suspended and unloaded", "The physical emergency stop is in someone's hand", "The workspace is clear", "The RH56 hands are mechanically safe to move"]},
    {"id": "retarget", "group": "teleop", "title": "Motion retargeting", "summary": "gmr/scripts/moretion_stream_to_sonic.py: Moretion stream to G1 joint targets, published for SONIC. Normally runs on the operator computer; needs its Python environment.",
     "fields": [_field("server_ip", "Moretion host", "text", "192.168.2.92"), _field("server_port", "Moretion port", "number", 9999),
                _field("use_udp", "Use UDP", "check", False), _field("sonic_port", "ZMQ port", "number", 5556),
                _field("model", "Model", "select", "release", ["release", "low_latency"], hint="Must match the SONIC model.")]},
    {"id": "dex3", "group": "teleop", "title": "Dex3 glove bridge", "summary": "dex3_glove_bridge.py: MotionStudio glove stream to a Dex3 hand. Dry run unless you switch on Execute.",
     "fields": [_field("host", "Glove sender host", "text", "", hint="Packets from any other machine are ignored."), _field("udp_port", "UDP port", "number", 9999),
                _field("side", "Robot wrist", "select", "left", ["left", "right"]), _field("glove_side", "Glove", "select", "same as wrist", ["same as wrist", "left", "right"]),
                _field("iface", "Network", "iface", "eth0"), _field("recalibrate", "Recalibrate", "check", False), _field("execute", "Execute (moves the hand)", "check", False)],
     "execute_checklist": ["Calibration has been checked", "The hand is mechanically safe to move"]},
    {"id": "rh56", "group": "teleop", "title": "RH56 glove bridge", "summary": "rh56_glove_bridge.py: MotionStudio glove stream to an Inspire RH56 hand over serial. Dry run unless you switch on Execute.",
     "fields": [_field("serial_port", "Serial port", "text", "/dev/ttyUSB0"), _field("udp_port", "UDP port", "number", 9999), _field("hand_id", "Hand ID", "number", 1),
                _field("speed", "Speed (0-100)", "number", 20), _field("force", "Force (0-100)", "number", 15),
                _field("recalibrate", "Recalibrate", "check", False), _field("execute", "Execute (moves the hand)", "check", False)],
     "execute_checklist": ["Calibration has been checked", "The hand is mechanically safe to move"]},
]


class MocapProcess:
    """One program on a pseudo-terminal, as Teleop Studio runs it: the controller's
    keyboard handler needs a TTY.  Only the page's whitelisted keys reach it."""

    def __init__(self, slot: str, profile: str, label: str, argv: list[str], cwd: Path, owns_robot: bool, env: dict[str, str],
                 shown: str | None = None) -> None:
        import pty
        import termios

        self.slot, self.profile, self.label, self.owns_robot = slot, profile, label, owns_robot
        self.lines: list[tuple[int, str]] = []
        self.seq = 0
        self.prompt: dict[str, str] | None = None
        self.state: dict[str, Any] = {}
        self.exit_code: int | None = None
        self.started = time.time()
        self.stopping = False
        self._lock = threading.Lock()
        master, child = pty.openpty()
        attrs = termios.tcgetattr(child)
        attrs[3] &= ~termios.ECHO  # the dead-man's repeated spaces must not fill the log
        termios.tcsetattr(child, termios.TCSANOW, attrs)
        self.master = master
        try:
            self.proc = subprocess.Popen(argv, stdin=child, stdout=child, stderr=child, cwd=str(cwd), env=env, close_fds=True, start_new_session=True)
        except OSError:
            os.close(master)
            raise
        finally:
            os.close(child)
        self._add("$ " + (shown or " ".join(argv)))
        threading.Thread(target=self._read_loop, name=f"mocap-{slot}", daemon=True).start()

    @property
    def running(self) -> bool:
        return self.exit_code is None

    def _add(self, line: str) -> None:
        with self._lock:
            self.seq += 1
            self.lines.append((self.seq, line))
            del self.lines[:-3000]
        self._parse(line)

    def _parse(self, line: str) -> None:
        low = line.lower()
        if "transitioning to control state" in low:
            self.state["control"] = True
        elif "stopping control system" in low or "emergency stop" in low:
            self.state["control"] = False
        if "zmq streaming mode: enabled" in low:
            self.state["tracking"] = True
        elif "zmq streaming mode: disabled" in low or "zmq streaming mode: force disabled" in low:
            self.state["tracking"] = False
        status = STATUS_RE.search(line)
        if status:
            self.state.update(mode=status[1], deadman=status[2], source=status[3], frame_age_ms=int(status[4]), temp_c=int(status[5]))

    def _check_prompt(self, text: str) -> None:
        for pattern, kind, word in PROMPTS:
            if pattern.search(text):
                self.prompt = {"text": text.strip(), "kind": kind, "word": word}

    def _read_loop(self) -> None:
        partial = ""
        while True:
            try:
                data = os.read(self.master, 4096)
            except OSError:  # EIO: every writer of the terminal has exited
                break
            if not data:
                break
            partial += ANSI_RE.sub("", data.decode("utf-8", "replace")).replace("\r\n", "\n")
            *complete, partial = partial.split("\n")
            for line in complete:
                line = line.rsplit("\r", 1)[-1]
                if line.strip():
                    self._add(line)
                    self._check_prompt(line)
            if partial.strip():  # prompts end without a newline
                before = self.prompt
                self._check_prompt(partial)
                if self.prompt is not before:
                    self._add(partial)
                    partial = ""
        self.exit_code = self.proc.wait()
        self.prompt = None
        self.state["control"] = False
        os.close(self.master)
        self._add(f"[exit code {self.exit_code}]")

    def write(self, data: bytes) -> None:
        if not self.running:
            raise ValueError(f"{self.label} is not running.")
        os.write(self.master, data)

    def stop(self) -> None:
        """Ctrl+C first: the controller leaves through damping, bridges release the fingers."""
        if not self.running or self.stopping:
            return
        self.stopping = True
        self._add("[stopping: Ctrl+C]")

        def escalate(sig: int, label: str) -> None:
            if self.running:
                self._add(f"[still running: {label}]")
                try:
                    os.killpg(self.proc.pid, sig)
                except OSError:
                    pass

        try:
            os.killpg(self.proc.pid, signal.SIGINT)
        except OSError:
            return
        for delay, sig, label in ((8.0, signal.SIGTERM, "SIGTERM"), (14.0, signal.SIGKILL, "SIGKILL")):
            timer = threading.Timer(delay, escalate, (sig, label))
            timer.daemon = True
            timer.start()

    def view(self) -> dict[str, Any]:
        return {"slot": self.slot, "profile": self.profile, "label": self.label, "running": self.running, "stopping": self.stopping and self.running,
                "owns_robot": self.owns_robot and self.running, "exit_code": self.exit_code, "prompt": self.prompt, "state": self.state,
                "started": self.started, "seq": self.seq}

    def tail(self, since: int) -> list[str]:
        with self._lock:
            return [line for seq, line in self.lines if seq > since]


class MocapSession:
    """Starts the mocap programs with fixed commands and checked options.

    The programs keep their own safety gates: the selftest stamp, typing ENABLE,
    dry run by default.  A prompt can only be answered by the operator on the page.
    """

    def __init__(self, dash: Any) -> None:
        self.dash = dash
        self.processes: dict[str, MocapProcess] = {}
        self._lock = threading.Lock()
        self.python = os.environ.get("G1_MOCAP_PYTHON", sys.executable)
        self.sim_stamp = Path(tempfile.gettempdir()) / "g1_dashboard_v3_sim_selftest"

    def owners(self) -> list[str]:
        return [p.label for p in self.processes.values() if p.owns_robot and p.running]

    def sonic_real_running(self) -> bool:
        process = self.processes.get("sonic")
        return process is not None and process.running and process.owns_robot

    def _validated(self) -> dict[str, Any] | None:
        try:
            if self.dash.off_robot:
                return json.loads(self.sim_stamp.read_text())
            stamp = json.loads(SONIC_STAMP.read_text())
            return {"timestamp": stamp.get("timestamp"), "model": stamp.get("model")}
        except (OSError, json.JSONDecodeError, AttributeError):
            return None

    @staticmethod
    def _stray_controllers(known: set[int]) -> list[int]:
        """Controllers this dashboard did not start, e.g. left behind by a crashed one."""
        found = []
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit() or int(entry.name) in known:
                continue
            try:
                argv0 = (entry / "cmdline").read_bytes().split(b"\0", 1)[0]
            except OSError:
                continue
            if argv0.endswith(SONIC_BINARY.name.encode()):
                found.append(int(entry.name))
        return found

    def _hand_problems(self, profile: str) -> list[str]:
        """The glove programs follow Settings → Hands built in / Inspire hand interface."""
        hand = self.dash.settings.get("hand_type", "dex3")
        if profile in ("sonic_dex3", "dex3") and hand == "inspire":
            return ["Settings → Hands built in is inspire: use the RH56 program (or change the setting)"]
        if profile in ("sonic_rh56", "rh56") and hand != "inspire":
            return ["Settings → Hands built in is dex3: use the Dex3 program (or change the setting)"]
        if profile == "rh56" and self.dash.settings.get("inspire_transport") != "serial":
            return ["rh56_glove_bridge talks serial only; Settings → Inspire hand interface is modbus"]
        return []

    def _profiles(self) -> list[dict[str, Any]]:
        """MOCAP_PROFILES with the RH56 connection defaults taken from the dashboard's Inspire setup."""
        ports = inspire_serial_ports()
        transport = self.dash.settings.get("inspire_transport", "serial")
        out = []
        for p in MOCAP_PROFILES:
            fields = []
            for f in p["fields"]:
                f = dict(f)
                if p["id"] == "sonic_rh56" and f["key"] == "transport":
                    f["default"], f["hint"] = transport, "Follows Settings → Inspire hand interface while the hands are inspire."
                elif p["id"] == "sonic_rh56" and f["key"] in ("serial_port_left", "serial_port_right") and ports:
                    side = f["key"].split("_")[-1]
                    f["default"] = ports.get(side, f["default"])
                    f["hint"] = f"Follows the dashboard's Inspire port ({f['default']}) while the hands are inspire."
                elif p["id"] == "rh56" and f["key"] == "serial_port" and ports:
                    f["default"] = ports.get("right", f["default"])
                    f["hint"] = f"Dashboard ports: right {ports.get('right')}, left {ports.get('left')}."
                fields.append(f)
            out.append({**p, "fields": fields, "problems": self._problems(p["id"])})
        return out

    def _problems(self, profile: str) -> list[str]:
        hand = self._hand_problems(profile)
        if hand or self.dash.off_robot:
            return hand
        if profile.startswith("sonic"):
            out = [] if (SONIC_DIR / "teleop_safe.sh").exists() else [f"{SONIC_DIR} is missing"]
            runner = {"sonic_dex3": "run_sonic_with_dex3.py", "sonic_rh56": "run_sonic_with_rh56.py"}.get(profile)
            if runner and not (TELEOP_DIR / runner).exists():
                out.append(f"{TELEOP_DIR / runner} is missing")
            if profile != "sonic_check":
                stray = self._stray_controllers({p.proc.pid for p in self.processes.values() if p.running})
                if stray:
                    out.append(f"Another SONIC controller is already running (PID {', '.join(map(str, stray))}); stop it first")
            if profile != "sonic_check" and not os.access(SONIC_BINARY, os.X_OK):
                out.append("The controller is not built or not executable; run build_onboard.sh")
            return out
        script = {"retarget": TELEOP_DIR / "gmr" / "scripts" / "moretion_stream_to_sonic.py", "dex3": TELEOP_DIR / "dex3_glove_bridge.py",
                  "rh56": TELEOP_DIR / "rh56_glove_bridge.py"}[profile]
        return [] if script.exists() else [f"{script} is missing"]

    def status(self, log: str | None, since: int) -> dict[str, Any]:
        try:
            interfaces = sorted(p.name for p in Path("/sys/class/net").iterdir())
        except OSError:
            interfaces = []
        with self._lock:
            processes = list(self.processes.values())
        out: dict[str, Any] = {"processes": [p.view() for p in processes], "interfaces": interfaces, "validated": self._validated(),
                               "simulated": self.dash.off_robot, "owners": self.owners(),
                               "profiles": self._profiles()}
        chosen = self.processes.get(log or "")
        if chosen is not None:
            out["log"] = {"slot": chosen.slot, "seq": chosen.seq, "lines": chosen.tail(since), "reset": since > chosen.seq}
        return out

    @staticmethod
    def _host(value: Any, label: str) -> str:
        text = str(value or "").strip()
        if not HOST_RE.match(text):
            raise ValueError(f"{label} must be a host name or IP address.")
        return text

    @staticmethod
    def _int(value: Any, label: str, low: int, high: int) -> str:
        try:
            number = int(value)
        except (TypeError, ValueError):
            raise ValueError(f"{label} must be a whole number.") from None
        if not low <= number <= high:
            raise ValueError(f"{label} must be between {low} and {high}.")
        return str(number)

    @staticmethod
    def _choice(value: Any, label: str, options: tuple[str, ...]) -> str:
        if value not in options:
            raise ValueError(f"{label} must be one of: {', '.join(options)}.")
        return str(value)

    def _iface(self, value: Any, allow_auto: bool) -> str:
        text = str(value or "")
        if not text and allow_auto:
            return ""
        if self.dash.off_robot and text in ("lo", "eth0"):
            return text
        if not re.fullmatch(r"[A-Za-z0-9_.\-]{1,15}", text):
            raise ValueError(f"Network interface {text!r} is not valid.")
        try:
            known = os.listdir("/sys/class/net")
        except OSError:  # cannot be listed here: teleop_safe.sh still checks it
            return text
        if text not in known:
            raise ValueError(f"Network interface {text!r} does not exist.")
        return text

    def _command(self, profile: str, v: dict[str, Any]) -> tuple[str, str, list[str], Path, bool]:
        """(slot, label, argv, cwd, owns the robot) from checked values; never through a shell."""
        if profile == "sonic_check":
            return "sonic_check", "SONIC check", ["bash", "check_onboard.sh"], SONIC_DIR, False
        if profile == "sonic_dex3":
            argv = [self.python, "run_sonic_with_dex3.py", "--host", self._host(v.get("host"), "Operator host"),
                    "--zmq-port", self._int(v.get("port"), "ZMQ port", 1, 65535), "--udp-port", self._int(v.get("udp_port"), "Glove UDP port", 1, 65535),
                    "--model", self._choice(v.get("model"), "Model", ("release", "low_latency")),
                    "--hands", self._choice(v.get("hands"), "Gloves drive", ("both", "left", "right", "none")),
                    "--iface", self._iface(v.get("iface"), False), "--domain-id", str(int(self.dash.domain_id))]
            return "sonic", "SONIC whole robot + Dex3", argv + (["--recalibrate"] if v.get("recalibrate") else []), TELEOP_DIR, True
        if profile == "sonic_rh56":
            inspire = self.dash.settings.get("hand_type") == "inspire"
            if inspire:  # the dashboard's Inspire interface and ports, whatever the form still holds
                transport = self._choice(self.dash.settings.get("inspire_transport"), "Inspire hand interface", ("modbus", "serial"))
                ports = inspire_serial_ports()
                v = {**v, **{f"serial_port_{side}": ports[side] for side in ("left", "right") if side in ports}}
            else:
                transport = self._choice(v.get("transport") or "serial", "Hand connection", ("serial", "modbus"))
            argv = [self.python, "run_sonic_with_rh56.py", "--host", self._host(v.get("host"), "Operator host"),
                    "--zmq-port", self._int(v.get("port"), "ZMQ port", 1, 65535), "--udp-port", self._int(v.get("udp_port"), "Glove UDP port", 1, 65535),
                    "--model", self._choice(v.get("model"), "Model", ("release", "low_latency")),
                    "--hands", self._choice(v.get("hands"), "Gloves drive", ("both", "left", "right", "none")),
                    "--transport", transport, "--speed", self._int(v.get("speed"), "Hand speed", 0, 1000),
                    "--force", self._int(v.get("force"), "Hand force", 0, 1000),
                    "--iface", self._iface(v.get("iface"), False), "--domain-id", str(int(self.dash.domain_id))]
            if transport == "serial":
                for key, label in (("serial_port_left", "Left serial port"), ("serial_port_right", "Right serial port")):
                    port = str(v.get(key) or "")
                    if not re.fullmatch(r"/dev/[A-Za-z0-9_/\-]{1,60}", port) or ".." in port:
                        raise ValueError(f"{label} must look like /dev/ttyUSB0.")
                    argv += ["--" + key.replace("_", "-"), port]
            argv += (["--no-startup-close"] if v.get("skip_startup") else []) + (["--recalibrate"] if v.get("recalibrate") else [])
            return "sonic", "SONIC whole robot + RH56", argv, TELEOP_DIR, True
        if profile.startswith("sonic_"):
            model = self._choice(v.get("model"), "Model", ("release", "low_latency"))
            if profile == "sonic_selftest":
                return "sonic", "SONIC selftest", ["bash", "teleop_safe.sh", "selftest", "--model", model], SONIC_DIR, False
            argv = ["bash", "teleop_safe.sh", "dry-run" if profile == "sonic_dry" else "real", "--streamer", self._host(v.get("streamer"), "Retargeting host"),
                    "--port", self._int(v.get("port"), "ZMQ port", 1, 65535), "--model", model]
            iface = self._iface(v.get("iface"), allow_auto=profile == "sonic_real")
            if iface:
                argv += ["--iface", iface]
            real = profile == "sonic_real"
            return "sonic", "SONIC real robot" if real else "SONIC dry run", argv, SONIC_DIR, real
        if profile == "retarget":
            argv = [self.python, "scripts/moretion_stream_to_sonic.py", "--server_ip", self._host(v.get("server_ip"), "Moretion host"),
                    "--port", self._int(v.get("server_port"), "Moretion port", 1, 65535), "--sonic_host", "*",
                    "--sonic_port", self._int(v.get("sonic_port"), "ZMQ port", 1, 65535),
                    "--model_profile", {"release": "default", "low_latency": "low_latency"}[self._choice(v.get("model"), "Model", ("release", "low_latency"))]]
            return "retarget", "Motion retargeting", argv + (["--use_udp"] if v.get("use_udp") else []), TELEOP_DIR / "gmr", False
        execute = bool(v.get("execute"))
        flags = (["--recalibrate"] if v.get("recalibrate") else []) + (["--execute"] if execute else [])
        if profile == "dex3":
            side = self._choice(v.get("side"), "Robot wrist", ("left", "right"))
            glove = self._choice(v.get("glove_side"), "Glove", ("same as wrist", "left", "right"))
            argv = [self.python, "dex3_glove_bridge.py", "--host", self._host(v.get("host"), "Glove sender host"), "--udp-port", self._int(v.get("udp_port"), "UDP port", 1, 65535),
                    "--side", side, "--iface", self._iface(v.get("iface"), False), "--domain-id", str(int(self.dash.domain_id))]
            argv += [] if glove == "same as wrist" else ["--glove-side", glove]
            return f"dex3_{side}", f"Dex3 {side} glove" + ("" if execute else " (dry run)"), argv + flags, TELEOP_DIR, execute
        if profile == "rh56":
            port = str(v.get("serial_port") or "")
            if not re.fullmatch(r"/dev/[A-Za-z0-9_/\-]{1,60}", port) or ".." in port:
                raise ValueError("Serial port must look like /dev/ttyUSB0.")
            argv = [self.python, "rh56_glove_bridge.py", "--serial-port", port, "--udp-port", self._int(v.get("udp_port"), "UDP port", 1, 65535),
                    "--hand-id", self._int(v.get("hand_id"), "Hand ID", 1, 254), "--speed", self._int(v.get("speed"), "Speed", 0, 100), "--force", self._int(v.get("force"), "Force", 0, 100)]
            return "rh56", "RH56 glove" + ("" if execute else " (dry run)"), argv + flags, TELEOP_DIR, execute
        raise ValueError(f"Unknown mocap program {profile!r}.")

    def start(self, body: dict[str, Any]) -> dict[str, Any]:
        profile = str(body.get("profile"))
        values = body.get("values") if isinstance(body.get("values"), dict) else {}
        slot, label, argv, cwd, owns_robot = self._command(profile, values)
        with self._lock:
            current = self.processes.get(slot)
            if current is not None and current.running:
                raise ValueError(f"{current.label} is already running; stop it first.")
            problems = self._problems(profile)
            if problems:
                raise ValueError("; ".join(problems))
            if owns_robot:
                self.dash._require_live()
                if not body.get("acknowledged"):
                    raise ValueError("Confirm the safety checklist first.")
                conflict = self.dash.arm_conflict("mocap")
                if conflict:
                    raise ValueError(conflict)
                self.dash.sort.yield_arms()
            env = dict(os.environ)
            env["PYTHONUNBUFFERED"] = "1"
            if profile == "retarget":
                env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(cwd), env.get("PYTHONPATH")]))
            shown = " ".join(argv)
            if self.dash.off_robot:  # the real command is logged, a stand-in runs
                argv = [sys.executable, "-u", "-c", SIM_MOCAP_PROGRAM, profile, json.dumps(values), str(self.sim_stamp)]
                cwd = Path(tempfile.gettempdir())
            self.processes[slot] = process = MocapProcess(slot, profile, label, argv, cwd, owns_robot, env, shown)
        self.dash.say("system", f"Mocap: started {label}.")
        return {"ok": True, "slot": slot, "process": process.view()}

    def _process(self, slot: Any) -> MocapProcess:
        process = self.processes.get(str(slot))
        if process is None:
            raise ValueError("That program is not running.")
        return process

    def stop(self, slot: Any) -> dict[str, Any]:
        process = self._process(slot)
        process.stop()
        self.dash.say("system", f"Mocap: stopping {process.label}.")
        return {"ok": True}

    def key(self, slot: Any, key: Any) -> dict[str, Any]:
        process = self._process(slot)
        if slot != "sonic" or key not in SONIC_KEYS:
            raise ValueError("That key cannot be sent.")
        if process.prompt is not None and key != "O":
            raise ValueError("Answer the program's prompt first.")
        process.write(SONIC_KEYS[key])
        return {"ok": True}

    def answer(self, slot: Any, text: Any) -> dict[str, Any]:
        """Passes on what the operator typed.  What the program does with it is its own check."""
        process = self._process(slot)
        if process.prompt is None:
            raise ValueError("The program is not waiting for an answer.")
        word = str(text or "").strip()
        if process.prompt["kind"] == "enter":
            word = ""
        elif not re.fullmatch(r"[A-Za-z]{0,20}", word):
            raise ValueError("Only letters can be typed here.")
        process.prompt = None
        process.write(word.encode("ascii") + b"\n")
        return {"ok": True}

    def emergency_stop(self) -> bool:
        """The controller's O key; latches damping, so the robot must be supported."""
        process = self.processes.get("sonic")
        if process is None or not process.running:
            return False
        process.write(SONIC_KEYS["O"])
        self.dash.say("error", f"Mocap: emergency stop sent to {process.label}.")
        return True

    def close(self) -> None:
        for process in list(self.processes.values()):
            process.stop()
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline and any(p.running for p in self.processes.values()):
            time.sleep(0.1)


# Off-robot stand-in: same prompts, keys and log lines as the real programs, so the page's
# whole path (terminal, prompts, gates, status) runs, without touching any hardware.
SIM_MOCAP_PROGRAM = r"""
import json, os, select, sys, time, tty
profile, values, stamp = sys.argv[1], json.loads(sys.argv[2]), sys.argv[3]
print("[off-robot simulation: a stand-in is running instead of this command]", flush=True)
def ask(text):
    sys.stdout.write(text); sys.stdout.flush(); return sys.stdin.readline().strip()
def controller(real):
    if real:
        try:
            s = json.load(open(stamp))
        except (OSError, ValueError):
            print("Error: no dry-run validation found. Run: teleop_safe.sh selftest --model " + values["model"], file=sys.stderr); sys.exit(1)
        if s["model"] != values["model"]:
            print("Error: dry-run validation does not match: validated with model '%s', not '%s'" % (s["model"], values["model"]), file=sys.stderr); sys.exit(1)
        print("Dry-run validation OK", flush=True)
        print("PHYSICAL ROBOT CONTROL\n  - Robot suspended/unloaded for first tests, workspace clear\n  - Physical emergency stop in the operator's hand", flush=True)
        if ask("Type ENABLE to allow robot commands: ") != "ENABLE":
            print("Not confirmed. Exiting without commanding the robot.", flush=True); return
    else:
        print("DRY-RUN: nothing is sent to the robot.", flush=True)
    tty.setcbreak(0)
    control = tracking = False; dead = 0.0; ramp = None; status = 0.0
    while True:
        if select.select([0], [], [], 0.05)[0]:
            for ch in os.read(0, 64).decode():
                if ch == "]" and not control:
                    control = True; print("[Control] DEBUG: operator_state.start=true, transitioning to CONTROL state", flush=True)
                elif ch == "\n" and control:
                    tracking = not tracking; print("ZMQ STREAMING MODE: " + ("ENABLED" if tracking else "DISABLED"), flush=True)
                elif ch == " ":
                    dead = time.time()
                elif ch == "O":
                    print("EMERGENCY STOP: damping latched\nStopping control system.", flush=True); return
        now = time.time(); held = now - dead < 0.7
        ramp = (ramp or now) if control and tracking and held else None
        if now - status >= 1.0:
            status = now
            mode = "HOLD" if ramp is None else "RAMP" if now - ramp < 4.0 else "FOLLOW"
            print("[TeleopSafety] mode=%s deadman=%s src=%s frame_age=%dms temp=44C(normal) frames=%d" % (mode, "held" if held else "released", "mocap" if tracking else "preloaded", 12, int(now) % 100000), flush=True)
def bridge(name, execute, recalibrate):
    print("Listening for Raw device JSON on UDP " + str(values.get("udp_port")), flush=True)
    if recalibrate:
        ask("Open your hand, then press ENTER. "); print("Open features: [12.1, 8.4, 9.0]", flush=True)
        ask("Close your hand gently, then press ENTER. "); print("Closed features: [96.2, 180.5, 175.1]\nSaved calibration", flush=True)
    else:
        print("Loaded calibration", flush=True)
    print("EXECUTE enabled" if execute else "DRY RUN: nothing is published. Use --execute only for a safe hand test.", flush=True)
    if execute and name == "rh56":
        ask("Check the physical hand. Press ENTER to start glove teleoperation, or Ctrl+C to abort. ")
    print("Motion data received", flush=True)
    while True:
        print("thumb=0.42 index=0.30 middle=0.28", flush=True); time.sleep(1.0)
try:
    if profile == "sonic_check":
        for line in ("[ OK ] CPU architecture matches package target", "[ OK ] TensorRT version", "[ OK ] Models present"): print(line, flush=True)
    elif profile == "sonic_selftest":
        print("== Offline unit tests ==", flush=True); time.sleep(0.5); print("== Automated dry-run (loopback, synthetic mocap, fault injection) ==", flush=True); time.sleep(0.8)
        json.dump({"timestamp": time.strftime("%Y-%m-%d %H:%M:%S"), "model": values["model"]}, open(stamp, "w")); print("PASS (simulated)", flush=True)
    elif profile in ("sonic_dry", "sonic_real"):
        controller(profile == "sonic_real")
    elif profile == "sonic_dex3":
        print("Listening for glove Raw JSON from %s on UDP %s" % (values.get("host"), values.get("udp_port")), flush=True)
        print("WARNING: no Dex3 state for the left wrist (rt/dex3/right/state); ignoring that hand", flush=True)
        if values.get("recalibrate"):
            for pose in ("OPEN: right hand flat, fingers and thumb straight", "FIST: curl index and middle fully, keep the thumb straight",
                         "THUMB: fingers straight, fold the thumb across the palm to the little finger"):
                ask(pose + ". Press ENTER and hold. ")
            print("Saved calibration", flush=True)
        else:
            print("Loaded right glove calibration", flush=True)
        if ask("Type RUN (then ENTER) to launch the controller: ") != "RUN":
            print("Cancelled.", flush=True)
        else:
            print("Relay: tcp://%s:%s + gloves -> tcp://127.0.0.1:5558" % (values.get("host"), values.get("port")), flush=True)
            controller(False)
    elif profile == "sonic_rh56":
        print("Listening for glove Raw JSON from %s on UDP %s" % (values.get("host"), values.get("udp_port")), flush=True)
        print("WARNING: no RH56 left hand ([Errno 113] No route to host); ignoring that hand", flush=True)
        if values.get("recalibrate"):
            for pose in ("Open your right hand, then press ENTER. ", "Close your right hand gently, then press ENTER. "):
                ask(pose)
            print("Saved calibration", flush=True)
        else:
            print("Loaded right glove calibration", flush=True)
        if ask("Type RUN (then ENTER) to launch the controller: ") != "RUN":
            print("Cancelled.", flush=True)
        else:
            if not values.get("skip_startup"):
                print("Right RH56 startup close complete: [0, 0, 0, 0, 0, 1000]", flush=True)
                ask("Check the physical hands. Press ENTER to start the controller and glove teleoperation, or Ctrl+C to abort. ")
            print("Starting SONIC: run_onboard.sh eth0 %s %s %s real" % (values.get("host"), values.get("port"), values.get("model")), flush=True)
            controller(False)
    elif profile == "retarget":
        print("Waiting for Moretion stream on %s:%s" % (values.get("server_ip"), values.get("server_port")), flush=True)
        while True:
            time.sleep(1.0); print("publishing pose at 50 Hz", flush=True)
    else:
        bridge(profile, bool(values.get("execute")), bool(values.get("recalibrate")))
except KeyboardInterrupt:
    print("\nStopping (damping)" if profile.startswith("sonic") else "\nStopping bridge", flush=True)
"""


# ---------------------------------------------------------------------------
# Wi-Fi through NetworkManager (nmcli)
# ---------------------------------------------------------------------------

# A prompt ends in a colon; "sudo: a password is required" must not count as one.
NM_PASSWORD_PROMPT = re.compile(r"(password|passphrase|psk|secret)[^\n:]*:\s*$", re.I)
NM_JOB_TIMEOUT_S = 75.0
_TERSE_SPLIT = re.compile(r"(?<!\\):")


def _terse(line: str) -> list[str]:
    r"""Fields of one `nmcli -t` line, where ':' and '\' are escaped with '\'."""
    return [re.sub(r"\\(.)", r"\1", field) for field in _TERSE_SPLIT.split(line)]


class WifiManager:
    """Configures the Jetson's Wi-Fi with nmcli.

    The password is never put on a command line, where any local user could read
    it with ps: `nmcli --ask` runs on a private terminal and gets it at its prompt.
    Anything that can cut the network runs in the background, so the result is
    still there for a browser that reconnects, and a failed connect goes back to
    the previous network.
    """

    def __init__(self, dash: Any) -> None:
        self.dash = dash
        self.nmcli = "nmcli"
        self.job: dict[str, Any] = {"running": False}
        self._lock = threading.Lock()

    def _argv(self, args: list[str], sudo: bool) -> list[str]:
        command = [self.nmcli, *args]
        # A simulated nmcli runs as it is; nothing else in off-robot mode may touch the host.
        return command if self.dash.off_robot or not sudo else base._sudo(command)

    def _run(self, args: list[str], sudo: bool = False, timeout: float = 20.0) -> tuple[int, str]:
        env = {**os.environ, "LC_ALL": "C"}
        try:
            done = subprocess.run(self._argv(args, sudo), capture_output=True, text=True, timeout=timeout, env=env, stdin=subprocess.DEVNULL)
            return done.returncode, (done.stdout + done.stderr).strip()
        except FileNotFoundError:
            return 127, "nmcli is not installed."
        except subprocess.TimeoutExpired:
            return 124, f"nmcli did not answer within {timeout:.0f} s."

    def _ask(self, args: list[str], password: str) -> tuple[int, str]:
        """`nmcli --ask` on its own terminal; the password goes only to its prompt."""
        import pty
        import termios

        master, child = pty.openpty()
        attrs = termios.tcgetattr(child)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(child, termios.TCSANOW, attrs)
        try:
            proc = subprocess.Popen(self._argv(["--ask", "--wait", "60", *args], True), stdin=child, stdout=child, stderr=child,
                                    env={**os.environ, "LC_ALL": "C"}, close_fds=True, start_new_session=True)
        except FileNotFoundError:
            os.close(master)
            return 127, "nmcli is not installed."
        finally:
            os.close(child)
        output, pending, answered = "", "", False
        failure = None
        deadline = time.monotonic() + NM_JOB_TIMEOUT_S
        try:
            while time.monotonic() < deadline:
                ready = select.select([master], [], [], 0.5)[0]
                if ready:
                    try:
                        data = os.read(master, 4096)
                    except OSError:
                        data = b""
                    if not data:
                        break
                    text = ANSI_RE.sub("", data.decode("utf-8", "replace")).replace("\r", "")
                    output += text
                    pending = (pending + text).rsplit("\n", 1)[-1]
                    if NM_PASSWORD_PROMPT.search(pending):
                        pending = ""
                        if not password:
                            failure = "This network needs a password."
                            break
                        if answered:  # asked again: NetworkManager rejected it
                            failure = "The network rejected the password."
                            break
                        answered = True
                        os.write(master, password.encode("utf-8") + b"\n")
                elif proc.poll() is not None:
                    break
            else:
                failure = f"No result after {NM_JOB_TIMEOUT_S:.0f} s."
        finally:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except OSError:
                    pass
            try:
                code = proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                code = proc.wait()
            os.close(master)
        if password:
            output = output.replace(password, "***")
        if failure:
            return (code or 1), (output.strip() + "\n" + failure).strip()
        return code, output.strip()

    # -- state -------------------------------------------------------------------
    def _devices(self) -> tuple[int, list[list[str]], str]:
        code, out = self._run(["-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"])
        return code, [_terse(line) for line in out.splitlines() if line] if code == 0 else [], out

    def _device(self, devices: list[list[str]]) -> list[str] | None:
        return next((d for d in devices if len(d) >= 4 and d[1] == "wifi"), None)

    def _saved(self) -> list[dict[str, Any]]:
        code, out = self._run(["-t", "-f", "NAME,TYPE,AUTOCONNECT,DEVICE", "connection", "show"])
        rows = [_terse(line) for line in out.splitlines() if line] if code == 0 else []
        return [{"name": r[0], "autoconnect": r[2] == "yes", "device": r[3]} for r in rows if len(r) >= 4 and r[1] in ("802-11-wireless", "wifi")]

    def status(self) -> dict[str, Any]:
        code, devices, message = self._devices()
        out: dict[str, Any] = {"available": code == 0, "job": self.job, "simulated": self.dash.off_robot, "message": message if code else ""}
        if code != 0:
            return out
        device = self._device(devices)
        if device is None:
            return {**out, "iface": None, "message": "NetworkManager reports no Wi-Fi device."}
        iface, state, connection = device[0], device[2], device[3]
        unmanaged = state.startswith("unmanaged")
        networks: dict[str, dict[str, Any]] = {}
        if not unmanaged:
            _c, listing = self._run(["-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device", "wifi", "list", "ifname", iface, "--rescan", "no"])
            for line in listing.splitlines():
                row = _terse(line)
                if len(row) < 4 or not row[1]:
                    continue
                signal_pct = int(row[2]) if row[2].isdigit() else 0
                seen = networks.get(row[1])  # one row per name; access points of one network are merged
                if seen is None or signal_pct > seen["signal"]:
                    networks[row[1]] = {"ssid": row[1], "signal": signal_pct, "security": row[3], "in_use": row[0].strip() == "*" or bool(seen and seen["in_use"])}
                elif row[0].strip() == "*":
                    seen["in_use"] = True
        _c, radio = self._run(["radio", "wifi"])
        _c, address = self._run(["-t", "-f", "IP4.ADDRESS", "device", "show", iface])
        supplicant = "inactive"
        if not self.dash.off_robot and shutil.which("systemctl"):
            try:
                supplicant = subprocess.run(["systemctl", "is-active", f"wpa_supplicant@{iface}.service"], capture_output=True, text=True, timeout=4).stdout.strip() or "unknown"
            except (OSError, subprocess.TimeoutExpired):
                supplicant = "unknown"
        return {**out, "iface": iface, "state": state, "unmanaged": unmanaged, "connection": "" if connection == "--" else connection,
                "radio": radio.strip() == "enabled", "address": ", ".join(_terse(a)[1] for a in address.splitlines() if ":" in a),
                "supplicant": supplicant, "saved": self._saved(),
                "networks": sorted(networks.values(), key=lambda n: (not n["in_use"], -n["signal"]))}

    # -- actions -----------------------------------------------------------------
    def _start(self, label: str, work: Any) -> dict[str, Any]:
        with self._lock:
            if self.job.get("running"):
                raise ValueError(f"{self.job['label']} is still running.")
            self.job = {"running": True, "label": label, "started": time.time(), "output": ""}

        def runner() -> None:
            try:
                ok, output = work()
            except Exception as exc:
                ok, output = False, f"{type(exc).__name__}: {exc}"
            if "a password is required" in output:
                output += "\n\nsudo needs a password. Run the dashboard as root or allow nmcli in sudoers (NOPASSWD)."
            self.job = {"running": False, "label": label, "ok": ok, "output": output[-20000:], "finished": time.time()}
            self.dash.say("system" if ok else "error", f"Wi-Fi: {label}: {'done' if ok else 'failed'}.")

        threading.Thread(target=runner, name="g1-dash-wifi", daemon=True).start()
        return {"ok": True, "job": self.job}

    def _iface_or_fail(self, need_managed: bool = True) -> list[str]:
        code, devices, message = self._devices()
        if code != 0:
            raise ValueError(message or "nmcli failed.")
        device = self._device(devices)
        if device is None:
            raise ValueError("NetworkManager reports no Wi-Fi device.")
        if need_managed and device[2].startswith("unmanaged"):
            raise ValueError(f"NetworkManager does not manage {device[0]} yet; hand it over first.")
        return device

    def _saved_name(self, name: Any) -> str:
        text = str(name or "")
        if not any(c["name"] == text for c in self._saved()):
            raise ValueError("That saved network does not exist.")
        return text

    def _connect(self, iface: str, previous: str, ssid: str, password: str, hidden: bool) -> tuple[bool, str]:
        known = {c["name"] for c in self._saved()}
        log = []
        if ssid in known and password:  # a new password replaces the saved profile
            _c, out = self._run(["connection", "delete", "id", ssid], sudo=True)
            log.append(out)
        if ssid in known and not password:
            code, out = self._ask(["connection", "up", "id", ssid, "ifname", iface], "")
        else:
            code, out = self._ask(["device", "wifi", "connect", ssid, "ifname", iface] + (["hidden", "yes"] if hidden else []), password)
        log.append(out)
        # nmcli's exit status and prompts are not the truth: it can be killed or exit non-zero
        # (a redrawn prompt, a dropped D-Bus reply) while NetworkManager finishes the connection.
        # Ask NetworkManager what actually happened before reporting, deleting or rolling back.
        connected, address = self._wait_connected(iface, ssid, 25.0 if code == 0 else 30.0)
        if connected:
            if code != 0:
                log.append(f"(nmcli exited with {code}, but NetworkManager reports the connection is up.)")
            log.append(f"Connected to {ssid}" + (f", address {address}" if address else ", no IPv4 address yet") + ".")
            return True, "\n".join(filter(None, log))
        if code == 0:
            log.append(f"nmcli reported success, but {iface} is not connected to {ssid}.")
        if ssid in {c["name"] for c in self._saved()} and (ssid not in known or password):
            _c, out = self._run(["connection", "delete", "id", ssid], sudo=True)  # do not keep retrying a bad password
            log.append(out)
        if previous and previous != ssid:
            _c, out = self._run(["--wait", "45", "connection", "up", "id", previous], sudo=True, timeout=60.0)
            log.append(f"Going back to {previous}: {out}")
        return False, "\n".join(filter(None, log))

    def _active(self, iface: str) -> tuple[str, str, str]:
        """(device state, active connection name, IPv4 addresses) as NetworkManager reports them."""
        _c, out = self._run(["-t", "-f", "GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS", "device", "show", iface])
        state, connection, addresses = "", "", []
        for line in out.splitlines():
            parts = _terse(line)
            if len(parts) < 2:
                continue
            if parts[0] == "GENERAL.STATE":
                state = parts[1]
            elif parts[0] == "GENERAL.CONNECTION":
                connection = "" if parts[1] == "--" else parts[1]
            elif parts[0].startswith("IP4.ADDRESS") and parts[1]:
                addresses.append(parts[1])
        return state, connection, ", ".join(addresses)

    def _active_ssid(self, iface: str) -> str:
        _c, out = self._run(["-t", "-f", "ACTIVE,SSID", "device", "wifi", "list", "ifname", iface, "--rescan", "no"])
        return next((row[1] for row in map(_terse, out.splitlines()) if len(row) >= 2 and row[0] == "yes"), "")

    def _wait_connected(self, iface: str, name: str, timeout: float) -> tuple[bool, str]:
        """Wait until iface is connected to `name` (profile or SSID) with an IPv4 address."""
        deadline = time.monotonic() + timeout
        while True:
            state, connection, address = self._active(iface)
            if state.startswith("100") and name in (connection, self._active_ssid(iface)):
                if address or time.monotonic() >= deadline:
                    return True, address
            elif time.monotonic() >= deadline or (state.split(" ")[0] in ("10", "20", "30", "120") and time.monotonic() >= deadline - timeout + 8.0):
                # unmanaged, unavailable, disconnected or failed: give NetworkManager a few seconds to start, then stop waiting
                return False, address
            time.sleep(1.0)

    def _hand_over(self, iface: str) -> tuple[bool, str]:
        log = []
        if self.dash.off_robot:
            log.append(f"[off-robot: would stop and disable wpa_supplicant@{iface}.service and release its DHCP lease]")
        else:
            for command in (["systemctl", "disable", "--now", f"wpa_supplicant@{iface}.service"], ["dhclient", "-r", iface]):
                try:
                    done = subprocess.run(base._sudo(command), capture_output=True, text=True, timeout=30)
                    log.append(f"$ {' '.join(command)}\n{(done.stdout + done.stderr).strip()}".strip())
                except (OSError, subprocess.TimeoutExpired) as exc:
                    log.append(f"$ {' '.join(command)}\n{exc}")
        code, out = self._run(["device", "set", iface, "managed", "yes"], sudo=True)
        log.append(out)
        _c, devices, _m = self._devices()
        device = self._device(devices)
        managed = code == 0 and device is not None and not device[2].startswith("unmanaged")
        if not managed:
            log.append(f"{iface} is still unmanaged. Check unmanaged-devices in /etc/NetworkManager/ and the netplan renderer.")
        return managed, "\n".join(filter(None, log))

    def action(self, body: dict[str, Any]) -> dict[str, Any]:
        name = str(body.get("action"))
        if name != "scan":
            block = self.dash._mocap_block()
            if block:
                raise ValueError(block)
        if name == "handover":
            iface = self._iface_or_fail(need_managed=False)[0]
            return self._start(f"Hand {iface} over to NetworkManager", lambda: self._hand_over(iface))
        if name == "radio":
            on = bool(body.get("on"))
            return self._start(f"Wi-Fi radio {'on' if on else 'off'}", lambda: self._simple(["radio", "wifi", "on" if on else "off"]))
        device = self._iface_or_fail()
        iface, previous = device[0], "" if device[3] == "--" else device[3]
        if name == "scan":
            code, out = self._run(["device", "wifi", "rescan", "ifname", iface], sudo=True)
            if code != 0 and "not allowed" not in out.lower():  # scanning again too soon is harmless
                raise ValueError(out or "Scan failed.")
            return {"ok": True}
        if name == "connect":
            ssid, password = str(body.get("ssid") or ""), str(body.get("password") or "")
            if not ssid.strip() or len(ssid.encode("utf-8")) > 32 or any(ord(c) < 32 for c in ssid):
                raise ValueError("The network name must be 1 to 32 bytes, with no control characters.")
            if password and not (8 <= len(password) <= 63 or re.fullmatch(r"[0-9A-Fa-f]{64}", password)) or any(ord(c) < 32 for c in password):
                raise ValueError("The Wi-Fi password must be 8 to 63 characters.")
            hidden = bool(body.get("hidden"))
            return self._start(f"Connect to {ssid}", lambda: self._connect(iface, previous, ssid, password, hidden))
        if name == "disconnect":
            return self._start(f"Disconnect {iface}", lambda: self._simple(["device", "disconnect", iface]))
        saved = self._saved_name(body.get("name"))
        if name == "up":
            return self._start(f"Connect to {saved}", lambda: self._connect(iface, previous, saved, "", False))
        if name == "forget":
            return self._start(f"Forget {saved}", lambda: self._simple(["connection", "delete", "id", saved]))
        if name == "autoconnect":
            code, out = self._run(["connection", "modify", "id", saved, "connection.autoconnect", "yes" if body.get("on") else "no"], sudo=True)
            if code != 0:
                raise ValueError(out or "Could not change the setting.")
            return {"ok": True}
        raise ValueError(f"Unknown Wi-Fi action {name!r}.")

    def _simple(self, args: list[str]) -> tuple[bool, str]:
        code, out = self._run(["--wait", "45", *args], sudo=True, timeout=60.0)
        return code == 0, out


# Off-robot stand-in for nmcli, run by the real code above.  wlan0 starts out unmanaged,
# like a Jetson still on the wpa_supplicant setup; a password containing "wrong" is rejected, one
# containing "flaky" connects but makes nmcli exit with an error.
SIM_NMCLI_PROGRAM = r"""#!__PYTHON__
import json, os, sys
PATH = os.environ.get("G1_SIM_NMCLI_STATE") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "state.json")
NETS = [("EF Robotics", 82, "WPA2"), ("Lab:5G", 64, "WPA2 WPA3"), ("Guest", 41, ""), ("Workshop", 28, "WPA2")]
try:
    st = json.load(open(PATH))
except (OSError, ValueError):
    st = {"managed": False, "active": "", "saved": {}, "radio": True}
def save():
    json.dump(st, open(PATH, "w"))
def esc(v):
    return str(v).replace("\\", "\\\\").replace(":", "\\:")
args = sys.argv[1:]
open(PATH + ".argv", "a").write(json.dumps(args) + "\n")
FIELDS = args[args.index("-f") + 1].split(",") if "-f" in args else []
while args and args[0] in ("-t", "--ask", "-f", "--wait"):
    args = args[2:] if args[0] in ("-f", "--wait") else args[1:]
cmd = " ".join(args)
def fail(msg, code=4):
    print("Error: " + msg); sys.exit(code)
if args[:1] == ["device"] and len(args) == 1:
    state = "unmanaged" if not st["managed"] else "unavailable" if not st["radio"] else "connected" if st["active"] else "disconnected"
    print("eth0:ethernet:connected:Wired"); print("wlan0:wifi:%s:%s" % (state, esc(st["active"]) or "--"))
elif cmd.startswith("device show"):
    if "GENERAL.STATE" in FIELDS:
        print("GENERAL.STATE:" + ("100 (connected)" if st["active"] else "30 (disconnected)"))
    if "GENERAL.CONNECTION" in FIELDS:
        print("GENERAL.CONNECTION:" + (esc(st["active"]) or "--"))
    if st["active"] and (not FIELDS or "IP4.ADDRESS" in FIELDS):
        print("IP4.ADDRESS[1]:192.168.1.57/24")
elif cmd == "radio wifi":
    print("enabled" if st["radio"] else "disabled")
elif cmd.startswith("radio wifi "):
    st["radio"] = args[2] == "on"; st["active"] = st["active"] if st["radio"] else ""; save()
elif cmd.startswith("device wifi list"):
    for name, sig, sec in (NETS if st["radio"] else []):
        if FIELDS == ["ACTIVE", "SSID"]:
            print("%s:%s" % ("yes" if st["active"] == name else "no", esc(name)))
        else:
            print("%s:%s:%d:%s" % ("*" if st["active"] == name else " ", esc(name), sig, sec))
elif cmd.startswith("device wifi rescan"):
    pass
elif cmd.startswith("device set"):
    st["managed"] = True; save()
elif cmd.startswith("device disconnect"):
    st["active"] = ""; save(); print("Device 'wlan0' successfully disconnected.")
elif cmd.startswith("device wifi connect"):
    ssid = args[3]; net = next((n for n in NETS if n[0] == ssid), None)
    if net is None and "hidden" not in args:
        fail("No network with SSID '%s' found." % ssid, 10)
    if net is None or net[2]:
        sys.stdout.write("Password: "); sys.stdout.flush(); pw = sys.stdin.readline().strip()
        if "wrong" in pw:
            st["active"] = ""; st["saved"][ssid] = True; save()
            fail("Connection activation failed: Secrets were required, but not provided.")
    st["saved"][ssid] = True; st["active"] = ssid; save()
    if net is None or net[2]:
        if "flaky" in pw:  # NetworkManager connects, but nmcli itself reports an error (the real-robot bug)
            fail("Timeout expired (60 seconds)", 3)
    print("Device 'wlan0' successfully activated.")
elif cmd.startswith("connection show"):
    for name, auto in st["saved"].items():
        print("%s:802-11-wireless:%s:%s" % (esc(name), "yes" if auto else "no", "wlan0" if st["active"] == name else ""))
elif cmd.startswith("connection up"):
    name = args[3]
    if name not in st["saved"]:
        fail("unknown connection '%s'." % name, 10)
    st["active"] = name; save(); print("Connection successfully activated")
elif cmd.startswith("connection delete"):
    st["saved"].pop(args[3], None); st["active"] = "" if st["active"] == args[3] else st["active"]; save(); print("Connection '%s' successfully deleted." % args[3])
elif cmd.startswith("connection modify"):
    st["saved"][args[3]] = args[5] == "yes"; save()
else:
    fail("unsupported simulated command: " + cmd, 2)
"""


def _install_sim_nmcli(wifi: WifiManager) -> None:
    folder = Path(tempfile.mkdtemp(prefix="g1_sim_nmcli_"))
    script = folder / "nmcli"
    script.write_text(SIM_NMCLI_PROGRAM.replace("__PYTHON__", sys.executable), encoding="utf-8")
    script.chmod(0o700)
    wifi.nmcli = str(script)


# ---------------------------------------------------------------------------
# Dashboard
# ---------------------------------------------------------------------------

class DashboardV3(v2.DashboardV2):
    def __init__(self, robot: Any, agent: Any, offline: bool, args: argparse.Namespace, store_path: Path) -> None:
        self.domain_id = args.domain_id
        self._realsense_lock = threading.Lock()
        self.mocap = MocapSession(self)
        self.wifi = WifiManager(self)
        super().__init__(robot, agent, offline=offline, args=args)
        if self.off_robot:
            _install_sim_nmcli(self.wifi)
        self.store = Store(store_path)
        self.perception = Perception(self, self.store, args.vision_model)
        self.guard_agent()
        self._apply_hand_settings()
        self.wbc = WbcSessionV3(self, args)  # replaces base's (nothing can have started it yet)

    def update_setting(self, key: str, value: Any) -> dict[str, Any]:
        out = super().update_setting(key, value)
        if key in ("hand_type", "inspire_transport"):
            self._apply_hand_settings()
            self.say("system", f"Hands: {self.settings['hand_type']}"
                     + (f" over {self.settings['inspire_transport']}" if self.settings["hand_type"] == "inspire" else ""))
        return out

    def _apply_hand_settings(self) -> None:
        """Make the chosen Inspire interface the sdk_wrapper default, so the chat agent uses it too."""
        if self.settings.get("inspire_transport") in INSPIRE_TRANSPORTS:
            try:
                base.sdk_wrapper.INSPIRE_TRANSPORT = self.settings["inspire_transport"]
            except AttributeError:
                pass

    def guard_agent(self) -> None:
        """Route the chat agent's tools through the inspector's access switches."""
        agent = self.agent
        if not hasattr(agent, "tools") or not hasattr(agent, "policy") or getattr(agent, "_v3_guarded", False):
            return
        previous = agent.policy

        def policy(tool: Any, args: dict[str, Any]) -> Any:
            if tool.name in self.store.agent_disabled:
                return False, False, f"{tool.name} is switched off in the dashboard's agent access settings"
            if previous is not None:
                return previous(tool, args)
            return True, tool.tier == "confirm", tool.description

        agent.policy = policy
        agent._v3_guarded = True

    def _mocap_block(self) -> str | None:
        owners = self.mocap.owners()
        return f"Mocap teleoperation ({', '.join(owners)}) has the robot; stop it on the mocap page first." if owners else None

    def select_mode(self, index: int) -> dict[str, Any]:
        block = self._mocap_block()
        if block:
            raise ValueError(block)
        return super().select_mode(index)

    def set_service(self, name: str, enabled: bool) -> dict[str, Any]:
        block = self._mocap_block()
        if block:
            raise ValueError(block)
        result = super().set_service(name, enabled)
        if name == "ai_sport" and enabled and result.get("ok") and not self.off_robot and self.robot is not None:
            # Like sdk_wrapper.set_ai_sport(): a restarted ai_sport is idle until MotionSwitcher selects it again.
            with self.rpc_lock:
                try:
                    code = base.sdk_wrapper._result_code(self.robot._motion_client().SelectMode("ai_sport"))
                except Exception as exc:
                    code = f"{type(exc).__name__}: {exc}"
            if code != 0:
                result = {**result, "ok": False, "message": f"{result['message']} MotionSwitcher.SelectMode('ai_sport') returned {code}."}
                self.say("error", result["message"])
        return result

    def slam_action(self, body: dict[str, Any]) -> dict[str, Any]:
        block = self._mocap_block() if body.get("action") in ("pose_nav", "goto_point", "queue_run", "resume") else None
        if block:
            raise ValueError(block)
        return base._slam(self).action(body)

    def shutdown(self) -> dict[str, Any]:
        block = self._mocap_block()
        if block:
            raise ValueError(block)
        self.mocap.close()
        return super().shutdown()

    def arm_conflict(self, me: str) -> str | None:
        if me != "mocap":
            block = self._mocap_block()
            if block:
                return block
        message = super().arm_conflict(me)
        if message is None:
            return None
        for old, new in (("stop it in the /wbc tab first", "stop it in the inspector first"),
                         ("leave the /control tab first", "end the control session first"),
                         ("stop it in /sort", "stop it on the sort page")):
            message = message.replace(old, new)
        return message

    def chat(self, text: str) -> dict[str, Any]:
        if (text or "").strip().lower().split()[:1] == ["/monitor"]:
            return {"ok": True, "tab": "monitor"}
        if self.mocap.sonic_real_running() and v2.g1_agent.chat.is_stop_command(text or ""):
            self.mocap.emergency_stop()
        return super().chat(text)

    def meta(self) -> dict[str, Any]:
        out = super().meta()
        # Sorting is reached through the Usecases page, not listed on the main page.
        commands = {k: v for k, v in out["commands"].items() if k != "/sort"}
        out["commands"] = {**commands, "/monitor": "state, Jetson, topics and services"}
        return out

    def summary(self) -> dict[str, Any]:
        out = super().summary()
        out["wbc_active"] = self.wbc.active
        out["mocap_owners"] = self.mocap.owners()
        return out

    def agent_tools(self) -> list[dict[str, Any]]:
        tools = getattr(self.agent, "tools", None) or {}
        return [{"name": t.name, "description": t.description, "tier": t.tier, "enabled": t.name not in self.store.agent_disabled}
                for t in tools.values() if t.tier != "read"]

    def v3_config(self) -> dict[str, Any]:
        return {"agent_tools": self.agent_tools(), "objects": self.store.objects, "patterns": self.store.patterns,
                "dictionaries": list(ARUCO_DICTIONARIES)}

    def set_agent_tool(self, name: str, enabled: bool) -> dict[str, Any]:
        if name not in (getattr(self.agent, "tools", None) or {}):
            raise ValueError(f"Unknown agent tool {name!r}")
        with self.store.lock:
            (self.store.agent_disabled.discard if enabled else self.store.agent_disabled.add)(name)
            self.store.save()
        return {"ok": True, "agent_tools": self.agent_tools()}

    def set_objects(self, items: Any) -> dict[str, Any]:
        if not isinstance(items, list):
            raise ValueError("objects must be a list")
        with self.store.lock:
            self.store.objects = Store.clean_objects(items)
            self.store.save()
        return {"ok": True, "objects": self.store.objects}

    def set_patterns(self, items: Any) -> dict[str, Any]:
        if not isinstance(items, list):
            raise ValueError("patterns must be a list")
        with self.store.lock:
            self.store.patterns = Store.clean_patterns(items)
            self.store.save()
        return {"ok": True, "patterns": self.store.patterns}

    # -- Jetson network ------------------------------------------------------
    def jetson(self) -> dict[str, Any]:
        out = super().jetson()
        out["network"] = self.network_addresses()
        return out

    @staticmethod
    def network_addresses() -> list[dict[str, Any]]:
        """IPv4 address of every interface except loopback and the L4T USB gadget bridge."""
        try:
            done = subprocess.run(["ip", "-j", "-4", "addr", "show"], capture_output=True, text=True, timeout=3)
            items = json.loads(done.stdout or "[]")
        except (OSError, subprocess.TimeoutExpired, ValueError):
            return []
        rows = []
        for item in items:
            name = str(item.get("ifname", ""))
            if name == "lo" or name.startswith(("l4tbr", "usb", "docker", "veth")):
                continue
            addresses = [f"{a.get('local')}/{a.get('prefixlen')}" for a in item.get("addr_info", []) if a.get("local")]
            kind = "Wi-Fi" if name.startswith(("wl", "wlan")) else "Ethernet" if name.startswith(("eth", "en")) else ""
            rows.append({"iface": name, "kind": kind, "state": str(item.get("operstate", "")).lower(), "addresses": addresses})
        return rows

    # -- RealSense service ---------------------------------------------------
    REALSENSE_SERVICE = "real-sense.service"
    # Root-owned copy installed by services/install_g1_dashboard_service.sh, with a NOPASSWD sudoers rule.
    REALSENSE_HELPER = "/usr/local/sbin/g1-reinit-realsense"

    def realsense_status(self) -> dict[str, Any]:
        try:
            state = subprocess.run(["systemctl", "is-active", self.REALSENSE_SERVICE], capture_output=True,
                                   text=True, timeout=4).stdout.strip() or "unknown"
        except (OSError, subprocess.TimeoutExpired):
            state = "unknown"
        return {"service": self.REALSENSE_SERVICE, "state": state, "helper": os.path.exists(self.REALSENSE_HELPER),
                "busy": self._realsense_lock.locked()}

    def realsense_reinit(self) -> dict[str, Any]:
        if self.off_robot:
            return {"ok": True, "output": f"[off-robot dry run] would run: sudo -n {self.REALSENSE_HELPER}"}
        if not os.path.exists(self.REALSENSE_HELPER):
            raise ValueError(f"{self.REALSENSE_HELPER} is not installed: run sudo bash services/install_g1_dashboard_service.sh")
        if not self._realsense_lock.acquire(blocking=False):
            raise ValueError("A RealSense reinitialization is already running.")
        try:
            done = subprocess.run(base._sudo([self.REALSENSE_HELPER]), capture_output=True, text=True, timeout=90,
                                  stdin=subprocess.DEVNULL)
            code, output = done.returncode, (done.stdout + done.stderr).strip()
        except subprocess.TimeoutExpired:
            code, output = -1, "Timed out after 90 s."
        except OSError as exc:
            code, output = -1, str(exc)
        finally:
            self._realsense_lock.release()
        if "a password is required" in output:
            output += "\n\nsudo needs a password: run sudo bash services/install_g1_dashboard_service.sh to add the sudoers rule."
        self.say("system" if code == 0 else "error", f"RealSense reinitialization: exit {code}")
        return {"ok": code == 0, "code": code, "output": output or f"exit {code}"}

    # -- Inspire RH56 hands (sdk_wrapper.G1 *_inspire_* methods) -------------
    def _inspire_conflict(self) -> str | None:
        """The RH56 glove bridges talk to the same serial ports; never interleave with them."""
        users = [p.label for p in self.mocap.processes.values() if p.running and "rh56" in p.label.lower()]
        return f"{', '.join(users)} is using the Inspire hands; stop it first." if users else None

    def inspire_status(self, hand: str = "both") -> dict[str, Any]:
        self._require_live()
        conflict = self._inspire_conflict()
        if conflict:
            return {"ok": False, "message": conflict, "hands": {}}
        data = self.robot.get_inspire_tactile(hand, transport=self.settings["inspire_transport"])
        hands = data if "hand" not in data else {data["hand"]: data}
        return {"ok": any(h.get("ok") for h in hands.values()), "message": "", "hands": hands,
                "transport": self.settings["inspire_transport"]}

    def inspire_move(self, body: dict[str, Any]) -> dict[str, Any]:
        self._require_live()
        conflict = self._inspire_conflict()
        if conflict:
            raise ValueError(conflict)
        action = str(body.get("action", ""))
        if action not in ("open", "close"):
            raise ValueError("action must be open or close")
        hand = str(body.get("hand", "both"))
        if hand not in ("both", "left", "right"):
            raise ValueError("hand must be both, left or right")
        duration = max(0.3, min(10.0, float(body.get("duration_s", 1.5))))
        force = max(50, min(1000, int(body.get("force", 300))))
        method = self.robot.open_inspire_hand if action == "open" else self.robot.close_inspire_hand
        result = method(hand, duration_s=duration, force=force, transport=self.settings["inspire_transport"])
        hands = result if "hand" not in result else {result["hand"]: result}
        failed = [f"{side}: {r.get('detail') or r.get('error')}" for side, r in hands.items() if not r.get("ok")]
        message = f"Inspire {hand} {action}" + (" failed for " + "; ".join(failed) if failed else " done")
        self.say("error" if failed else "system", message)
        return {"ok": not failed, "message": message, "hands": hands}

    def stop_everything(self) -> dict[str, Any]:
        """Software stop of walking, navigation, the agent's motion and sorting (not an e-stop)."""
        self._require_live()
        done, errors = [], []

        def attempt(label: str, fn: Any) -> None:
            try:
                fn()
                done.append(label)
            except Exception as exc:
                errors.append(f"{label}: {exc}")

        if self.mocap.sonic_real_running():
            attempt("SONIC (emergency stop)", self.mocap.emergency_stop)
        attempt("walking", self.robot.loco_stop)
        stop_agent = getattr(self.agent, "stop_now", None)
        if stop_agent is not None:
            attempt("agent", stop_agent)
        if self.control.active:
            attempt("teleop", lambda: self.control.key("stop"))
        if self.slam is not None and self.slam.task_state.get("running"):
            attempt("navigation", lambda: self.slam.action({"action": "cancel"}))
        if self.sort.busy():
            attempt("sorting", lambda: self.sort.action("stop"))
        message = "Stopped: " + ", ".join(done) + ("; failed: " + "; ".join(errors) if errors else "")
        self.say("error" if errors else "system", message + " (software stop, not an e-stop)")
        return {"ok": not errors, "message": message}


V3_ROUTES = {
    ("GET", "/api/v3/config"): lambda d, q, b: d.v3_config(),
    ("POST", "/api/v3/agent-tool"): lambda d, q, b: d.set_agent_tool(str(b.get("name")), bool(b.get("enabled"))),
    ("POST", "/api/v3/objects"): lambda d, q, b: d.set_objects(b.get("objects")),
    ("POST", "/api/v3/patterns"): lambda d, q, b: d.set_patterns(b.get("patterns")),
    ("GET", "/api/v3/perception"): lambda d, q, b: d.perception.status(q.get("want", "")),
    ("POST", "/api/v3/stop"): lambda d, q, b: d.stop_everything(),
    ("GET", "/api/v3/realsense"): lambda d, q, b: d.realsense_status(),
    ("POST", "/api/v3/realsense/reinit"): lambda d, q, b: d.realsense_reinit(),
    ("GET", "/api/v3/inspire"): lambda d, q, b: d.inspire_status(q.get("hand", "both")),
    ("POST", "/api/v3/inspire/move"): lambda d, q, b: d.inspire_move(b),
    ("POST", "/api/slam/action"): lambda d, q, b: d.slam_action(b),
    ("GET", "/api/wifi"): lambda d, q, b: d.wifi.status(),
    ("POST", "/api/wifi"): lambda d, q, b: d.wifi.action(b),
    ("GET", "/api/mocap"): lambda d, q, b: d.mocap.status(q.get("log"), int(q.get("since", 0))),
    ("POST", "/api/mocap/start"): lambda d, q, b: d.mocap.start(b),
    ("POST", "/api/mocap/stop"): lambda d, q, b: d.mocap.stop(b.get("slot")),
    ("POST", "/api/mocap/key"): lambda d, q, b: d.mocap.key(b.get("slot"), b.get("key")),
    ("POST", "/api/mocap/answer"): lambda d, q, b: d.mocap.answer(b.get("slot"), b.get("text")),
    ("POST", "/api/mocap/estop"): lambda d, q, b: {"ok": d.mocap.emergency_stop()},
}


class HandlerV3(base.Handler):
    """Every path needs a session except the pages (markup only) and the login."""

    server_version = "G1DashboardV3/1.0"
    auth: Auth
    pages: dict[str, str] = {}  # extra pages, by path; markup only, their data needs a session

    def _token(self, url: Any) -> str | None:
        header = self.headers.get("Authorization") or ""
        if header.startswith("Bearer "):
            return header[7:].strip()
        # <img> requests cannot send headers, so read-only image routes accept a query token.
        if url.path.startswith(("/stream/", "/frame/")):
            return parse_qs(url.query).get("t", [None])[-1]
        return None

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length") or 0)
        try:
            parsed = json.loads(self.rfile.read(length) if length else b"{}")
        except json.JSONDecodeError:
            return {}
        return parsed if isinstance(parsed, dict) else {}

    def _dispatch(self, method: str) -> None:
        url = urlparse(self.path)
        if method == "POST" and url.path == "/api/login":
            body = self._read_json()
            code, payload = self.auth.login(self.client_address[0], str(body.get("user", "")), str(body.get("password", "")))
            return self._json(payload, code)
        page = self.pages.get(url.path.rstrip("/")) if method == "GET" else None
        if page is not None:
            return self._send(200, page.encode("utf-8"), "text/html; charset=utf-8")
        if not (method == "GET" and url.path in ("/", "/index.html")):
            token = self._token(url)
            if not self.auth.check(token):
                self.close_connection = True  # an unread request body must not reach the next request
                return self._json({"error": "Please log in."}, 401)
            if method == "POST" and url.path == "/api/logout":
                self.auth.logout(token)
                return self._json({"ok": True})
            if method == "GET" and url.path == "/api/session":
                return self._json({"ok": True, "user": self.auth.user})
            if method == "GET" and url.path == "/stream/raw":
                return self.dash.vision.stream(self, "raw")
            if method == "GET" and url.path == "/frame/raw":
                image, mime = self.dash.vision.snapshot("raw")
                if image is None:
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return None
                return self._send(200, image, mime)
        return super()._dispatch(method)


# ---------------------------------------------------------------------------
# Page assembly from the V2 page
# ---------------------------------------------------------------------------

def _patch(text: str, old: str, new: str, count: int = 1) -> str:
    found = text.count(old)
    if found != count:
        raise RuntimeError(f"g1_dashboard.PAGE changed; V3 expected {count} of {old[:70]!r}, found {found}")
    return text.replace(old, new)


def _script_sections(script: str) -> dict[str, str]:
    """{'head': helpers before the first marker, 'summary': ..., 'chat': ...}"""
    parts = re.split(r"/\* -{10} (.+?) -{10} \*/\n", script)
    sections = {"head": parts[0]}
    for name, body in zip(parts[1::2], parts[2::2]):
        sections[name] = body
    return sections


def _tab(page: str, name: str) -> str:
    match = re.search(rf'<section class="tab" id="tab-{name}">(.*?)</section>', page, re.S)
    if match is None:
        raise RuntimeError(f"g1_dashboard.PAGE changed; V3 cannot find the {name} section")
    return match.group(1)


def build_pages(source: str) -> tuple[str, dict[str, str]]:
    """(main page, {path: page} for /usecases and its pages), built from the V2 page."""
    style_end = source.index("</style>")
    head = _patch(source[:style_end], "<title>G1 Dashboard V2</title>", f"<title>{TITLE}</title>") + V3_CSS + "</style>\n</head>\n"
    logo = re.search(r'<div class="logo">.*?</div>', source, re.S)
    if logo is None:
        raise RuntimeError("g1_dashboard.PAGE changed; V3 cannot find the logo")
    script = source[source.index("<script>") + 8:source.index("</script>")]
    script = _patch(script, "if(l.tab!=='*'&&l.tab!==ACTIVE)continue;", "if(l.tab!=='*'&&!LIVE.has(l.tab))continue;")
    script = _patch(script, "setInterval(()=>{const now=performance.now();", "setInterval(()=>{if(!AUTHED)return;const now=performance.now();")
    s = _script_sections(script)
    for name in ("head", "summary", "chat", "settings", "topics", "services", "state", "wifi", "jetson", "mode", "theme",
                 "help / clear / exit", "control: teleop", "control: SLAM map", "control: camera", "control: processing params",
                 "wbc", "sort", "boot"):
        if name not in s:
            raise RuntimeError(f"g1_dashboard.PAGE changed; V3 cannot find the {name!r} script section")

    teleop = s["control: teleop"].replace("ACTIVE", "KBD")
    slam_map = _patch(s["control: SLAM map"], "if(ACTIVE==='control'&&dirty)drawMap();", "if(LIVE.has('map')&&dirty)drawMap();")
    slam_map = _patch(slam_map, "every('control',350,pollCloud);", "every('map',350,pollCloud);")
    camera = _patch(s["control: camera"], "const CAMS=[[rgbImg,'rgb','#cam-rgb-ph'],[depthImg,'depth','#cam-depth-ph']];",
                    "const CAMS=[[rgbImg,'rgb','#cam-rgb-ph'],[depthImg,'depth','#cam-depth-ph'],[$('#cam-raw'),'raw','#cam-raw-ph']];")
    camera = _patch(camera, "function snap(img,kind){if(ACTIVE!=='control'||img.dataset.mode!=='snap')return;img.src=`/frame/${kind}?${Date.now()}`;}",
                    "function snap(img,kind){if(!LIVE.has('cam:'+kind)||img.dataset.mode!=='snap')return;img.src=authUrl(`/frame/${kind}`);}")
    params = re.sub(r"window\.addEventListener\('pagehide'.*\n", "", s["control: processing params"])
    if params == s["control: processing params"]:
        raise RuntimeError("g1_dashboard.PAGE changed; V3 cannot find the pagehide handler")
    wbc = s["wbc"].replace("ACTIVE", "KBD")
    misc = _patch(s["help / clear / exit"], "python3 g1_dashboard.py", "python3 g1_dashboard_v3.py")
    misc = _patch(misc, "try{await api('/api/exit',{});}catch(e){}", "try{await api('/api/exit',{});}catch(e){toast(e.message,'err');return;}")
    jetson_js = _patch(s["jetson"], "const info=$('#j-info');",
                       "const net=$('#j-net');if(net){net.innerHTML='';(j.network||[]).forEach(n=>net.append(h('div',{},n.iface+(n.kind?' · '+n.kind:'')),"
                       "h('div',{class:'mono'},(n.addresses.length?n.addresses.join(', '):'no IPv4 address')+(n.state&&n.state!=='up'&&n.state!=='unknown'?' ('+n.state+')':''))));"
                       "if(!(j.network||[]).length)net.textContent='No network interfaces reported.';}const info=$('#j-info');")
    main_js = "\n".join([s["head"], s["summary"], s["chat"], s["settings"], s["topics"], s["services"], s["state"],
                         jetson_js, s["mode"], s["theme"], misc, teleop, slam_map, camera, params, wbc])

    chat_inner = _patch(_tab(source, "chat"), "<h2>Chat</h2>", '<h2>Chat</h2><button class="btn sm ghost" id="clear-btn" type="button">Clear</button>')
    help_inner = _tab(source, "help").replace("<h3>/control keys</h3>", "<h3>Teleop &amp; IK keys</h3>").replace(
        "Leaving /control stops", "Ending the control session stops")
    body = (MAIN_BODY.replace("__LOGO__", logo.group(0)).replace("__CHAT__", chat_inner).replace("__WBC__", _patch(_tab(source, "wbc"), "<h3>Dex3 hand</h3>", '<h3 id="wbc-hand-title">Dex3 hand</h3>'))
            .replace("__STATE__", _tab(source, "state")).replace("__JETSON__", _patch(_tab(source, "jetson"),
                '<div class="glass panel span-2"><h3>Board</h3>',
                '<div class="glass panel span-2"><h3>Network</h3><div id="j-net" class="kv"></div></div>\n    <div class="glass panel span-2"><h3>Board</h3>'))
            .replace("__TOPICS__", _tab(source, "topics")).replace("__SERVICES__", _tab(source, "services")).replace("__HELP__", help_inner))
    main_page = head + "<body>\n" + body + SHARED_DIALOGS + "<script>" + PRELUDE_JS + "</script>\n<script>\n" + main_js + "\n</script>\n<script>" + SHARED_JS + MAIN_JS + "</script>\n</body>\n</html>\n"

    sort_js = "\n".join([s["head"], s["summary"], "const fmtq=(v,d=3)=>v==null||!isFinite(v)?'—':(v>=0?'+':'')+Number(v).toFixed(d);", s["sort"]])
    sort_js = _patch(sort_js, "sortImg.src=`/frame/sort?view=${sortView}&${Date.now()}`;", "sortImg.src=authUrl(`/frame/sort?view=${sortView}`);")
    sort_js = _patch(sort_js, "sortImg.src=`/stream/sort?view=${sortView}&${Date.now()}`;", "sortImg.src=authUrl(`/stream/sort?view=${sortView}`);")
    sort_body = SORT_BODY.replace("__LOGO__", logo.group(0)).replace("__SORT__", _tab(source, "sort"))
    sort_head = head.replace(f"<title>{TITLE}</title>", f"<title>Sorting · {TITLE}</title>")
    sort_page = (sort_head + "<body>\n" + sort_body + SHARED_DIALOGS + "<script>" + PRELUDE_JS + "</script>\n<script>\n" + sort_js + "\n</script>\n"
                 + v2._V2_JS + "<script>" + SHARED_JS + SORT_JS + "</script>\n</body>\n</html>\n")

    cards = "".join(f'<a class="glass panel usecase" href="{u["path"]}"><h2>{html.escape(u["title"])}</h2>'
                    f'<p class="muted">{html.escape(u["description"])}</p><span class="usecase-open">Open</span></a>' for u in USECASES)
    list_js = "\n".join([s["head"], s["summary"]])
    list_body = USECASES_BODY.replace("__LOGO__", logo.group(0)).replace("__CARDS__", cards)
    list_head = head.replace(f"<title>{TITLE}</title>", f"<title>Usecases · {TITLE}</title>")
    list_page = (list_head + "<body>\n" + list_body + SHARED_DIALOGS + "<script>" + PRELUDE_JS + "</script>\n<script>\n" + list_js + "\n</script>\n"
                 + "<script>" + SHARED_JS + "function startApp(){}\nbootAuth();\n</script>\n</body>\n</html>\n")

    mocap_body = MOCAP_BODY.replace("__LOGO__", logo.group(0))
    mocap_head = head.replace(f"<title>{TITLE}</title>", f"<title>Mocap · {TITLE}</title>")
    mocap_page = (mocap_head + "<body>\n" + mocap_body + SHARED_DIALOGS + "<script>" + PRELUDE_JS + "</script>\n<script>\n" + list_js + "\n</script>\n"
                  + "<script>" + SHARED_JS + MOCAP_JS + "</script>\n</body>\n</html>\n")
    return main_page, {"/usecases": list_page, "/usecases/sort": sort_page, "/usecases/mocap": mocap_page}


V3_CSS = r"""
html,body{height:100%;overflow:hidden}
.topbar.v3{position:static;margin:0;border-radius:0;border-width:0 0 1px;padding:6px 12px;gap:10px;flex-wrap:nowrap;min-height:50px}
.topbar.v3 .brand small{display:block;white-space:nowrap}.topbar.v3 .logo{width:32px;height:32px;flex:0 0 auto}.topbar.v3 .logo svg{width:100%;height:100%}
.topbar.v3 .pills{flex-wrap:nowrap;overflow:hidden;min-width:0;flex:0 1 auto}
.topbar .grow{flex:1}.top-group{display:flex;gap:6px;align-items:center;flex:0 0 auto}
.nav-link{text-decoration:none;display:inline-block}
.notify{position:relative}.notify.unread::after{content:"";position:absolute;right:3px;top:3px;width:8px;height:8px;border-radius:50%;background:var(--accent)}
.shell{display:flex;height:calc(100vh - var(--top-h,51px));height:calc(100dvh - var(--top-h,51px));min-height:0}
.side{flex:0 0 auto;min-width:0;display:flex;flex-direction:column;background:var(--glass);backdrop-filter:blur(18px) saturate(140%);-webkit-backdrop-filter:blur(18px) saturate(140%);overflow:hidden}
.side.closed,.grip.closed{display:none}
#chat-side{width:340px;border-right:1px solid var(--border)}#insp-side{width:390px;border-left:1px solid var(--border)}
.grip{flex:0 0 7px;cursor:col-resize;touch-action:none;position:relative;background:transparent}
.grip::after{content:"";position:absolute;left:3px;top:50%;width:1px;height:44px;margin-top:-22px;background:var(--border)}.grip:hover::after,.grip.drag::after{left:2px;width:3px;background:var(--accent)}
#chat-side .chat{height:100%;min-height:0;border:0;border-radius:0;background:transparent;box-shadow:none;backdrop-filter:none;-webkit-backdrop-filter:none;padding:12px}
#chat-side .panel-head span{display:none}
.chat-tools{display:flex;gap:6px}
/* stage */
.stage{flex:1 1 0;min-width:0;display:flex;flex-direction:column;gap:8px;padding:8px;overflow-x:hidden;overflow-y:auto}
.viewnav{align-self:center;display:flex;gap:2px;padding:4px;border-radius:12px;max-width:100%;overflow-x:auto;flex:0 0 auto}
.viewnav button{border:0;background:transparent;color:var(--muted);padding:5px 13px;border-radius:9px;font:inherit;font-size:13px;font-weight:600;cursor:pointer;white-space:nowrap}
.viewnav button:hover{color:var(--text)}.viewnav button.on{background:var(--glass2);color:var(--text);box-shadow:inset 0 0 0 1px var(--border)}
.viewbox{position:relative;flex:1 0 0;min-height:240px;background:#000;border-radius:14px;overflow:hidden;border:1px solid var(--border)}
.sview{position:absolute;inset:0;display:none}.sview.on{display:block}
.sview img{width:100%;height:100%;object-fit:contain;display:block}.sview img:not([src]){display:none}
.sview .ph{position:absolute;inset:0;display:grid;place-items:center;color:#bbb;text-align:center;padding:24px;font-size:13px}
.sview .cam-hud{z-index:2}
#ov{position:absolute;inset:0;width:100%;height:100%;pointer-events:none;z-index:1;display:none}#ov.on{display:block}
.sview .map-wrap{height:100%;border:0;border-radius:0}#map{height:100%}
.map-tools{position:absolute;right:10px;top:10px;display:flex;gap:6px;z-index:2}
.map-layers{position:absolute;left:10px;bottom:10px;z-index:2;background:rgba(0,0,0,.45);color:#fff;padding:5px 9px;border-radius:9px;font-size:11.5px;display:flex;gap:10px;flex-wrap:wrap}
.chips{flex:0 0 auto;margin:0;max-height:64px;overflow:auto;display:flex;flex-wrap:wrap;gap:6px;min-height:24px;align-items:center}
.quickbar{flex:0 0 auto;display:flex;flex-wrap:wrap;gap:6px 14px;align-items:center;padding:8px 10px;border-radius:14px}
.quick-group{display:flex;flex-wrap:wrap;align-items:center;gap:4px}.quick-group>b{font-size:11px;letter-spacing:.6px;text-transform:uppercase;color:var(--muted);margin-right:4px}
#mode-grid{display:flex;flex-wrap:wrap;gap:4px}
.btn.current{box-shadow:inset 0 0 0 2px var(--accent)}
.mode-current{display:inline-flex;align-items:center;gap:6px;padding:4px 9px;border-radius:999px;background:var(--panel);font-weight:650}
.mode-current::before{content:'';width:8px;height:8px;border-radius:50%;background:var(--accent)}
.mode-group{display:flex;flex-wrap:wrap;align-items:center;gap:4px;padding-right:10px;border-right:1px solid var(--grid)}
.mode-group-label{width:100%;font-size:10px;letter-spacing:.5px;text-transform:uppercase;color:var(--muted);padding:0 0 2px 2px}
.btn.stopall{color:#fff;background:var(--err);border-color:transparent}
/* inspector */
.insp-head{padding:8px 10px;border-bottom:1px solid var(--border);display:flex;gap:8px;align-items:center;flex:0 0 auto}.insp-head input{flex:1;padding:5px 9px;font-size:12.5px}
.insp-body{flex:1;overflow-y:auto;overflow-x:hidden;min-height:0}
details.sec{border-bottom:1px solid var(--border)}
details.sec>summary{cursor:pointer;list-style:none;padding:7px 10px;font-weight:700;font-size:12.5px;display:flex;align-items:center;gap:7px;user-select:none;background:var(--glass)}
details.sec>summary::-webkit-details-marker{display:none}
details.sec>summary::before{content:"▸";color:var(--muted);transition:transform .12s;display:inline-block}details.sec[open]>summary::before{transform:rotate(90deg)}
details.sec>summary:hover{background:var(--glass2)}
details.sec>summary .tag{margin-left:auto;font-weight:500;color:var(--muted);font-size:11.5px}
.sec-body{padding:8px 10px 12px;font-size:12.5px}
.sec-body .glass{background:transparent;border:0;border-radius:0;box-shadow:none;backdrop-filter:none;-webkit-backdrop-filter:none;padding:6px 0}
.sec-body .grid{grid-template-columns:minmax(0,1fr)!important;gap:8px}.sec-body .span-2,.sec-body .span-3,.sec-body .span-all{grid-column:auto}
.sec-body .panel-head{margin-bottom:6px}.sec-body h2,.sec-body h3{font-size:12.5px;margin-bottom:6px}
.sec-body .section-title:first-child{margin-top:0}
.irow{display:grid;grid-template-columns:minmax(0,1fr) auto;gap:8px;align-items:center;padding:3px 0;min-height:26px}
.irow .lbl{overflow-wrap:anywhere}.irow small{display:block;color:var(--muted);font-size:11px}
.switch.sm{width:34px;height:19px}.switch.sm span::after{width:13px;height:13px}.switch.sm input:checked+span::after{transform:translateX(15px)}
.add-row{display:flex;gap:6px;margin-top:8px}.add-row input{flex:1;min-width:0;padding:5px 8px}
.ptable-wrap{overflow-x:auto;margin:0 -2px}
table.ptable{border-collapse:collapse;font-size:12px}table.ptable th,table.ptable td{padding:3px 4px;border-bottom:1px solid var(--grid);text-align:left;white-space:nowrap}
table.ptable th{color:var(--muted);font-weight:600;position:sticky;left:0;background:var(--bg2);z-index:1}
table.ptable input,table.ptable select{width:92px;padding:3px 5px;font-size:12px}table.ptable input[type=checkbox]{width:auto}
.pad{grid-template-columns:repeat(3,50px);grid-template-rows:repeat(3,42px)}
/* modals */
.modal.big{z-index:40;align-items:center}.big-card{width:min(1280px,96vw);height:min(90vh,1000px);display:flex;flex-direction:column;padding:14px;background:var(--bg2)}
.big-card.narrow{width:min(980px,96vw)}
.big-head{display:flex;gap:12px;align-items:center;justify-content:space-between;margin-bottom:10px;flex:0 0 auto}.big-body{flex:1;overflow:auto;min-height:0}
.mpane{display:none}.mpane.on{display:block}
.mpane .topic-list{max-height:60vh}
#modal{z-index:70}#toasts{z-index:90}
#login{z-index:80;background:rgba(0,0,0,.55);backdrop-filter:blur(14px);-webkit-backdrop-filter:blur(14px)}
.login-card{max-width:380px;width:100%;padding:24px;background:var(--bg2)}.login-card form{display:grid;gap:10px;margin-top:12px}
.login-err{color:var(--err);font-size:13px;min-height:18px}
.sortpage{height:calc(100vh - var(--top-h,51px));height:calc(100dvh - var(--top-h,51px));overflow:auto;padding:14px}.sortpage .cam{aspect-ratio:4/3}
.usecases-title{margin:4px 0 14px;font-size:22px}
.usecases{display:grid;gap:14px;grid-template-columns:repeat(auto-fill,minmax(280px,1fr))}
.usecase{display:flex;flex-direction:column;gap:6px;text-decoration:none;color:var(--text);transition:transform .1s,border-color .15s}
.usecase:hover,.usecase:focus-visible{transform:translateY(-2px);border-color:var(--accent)}.usecase h2,.usecase p{margin:0}
.usecase-open{margin-top:auto;padding-top:10px;color:var(--accent);font-weight:700}
.mocap-grid{display:grid;gap:14px;grid-template-columns:minmax(0,1.5fr) minmax(320px,1fr);align-items:start}.mocap-left,.mocap-right{display:grid;gap:14px;min-width:0}
.mc-group h2{margin:6px 0 2px}.mc-group p{margin:0}
.mc-card>summary{cursor:pointer;display:flex;gap:8px;align-items:center}.mc-card>summary .mc-run{margin-left:auto;color:var(--ok);font-size:12px;font-weight:700}
.mc-form{display:grid;gap:8px}.mc-field{display:grid;gap:3px;font-size:12.5px}.mc-field input,.mc-field select{width:100%}
.mc-checklist{display:grid;gap:5px;padding:8px 10px;border:1px solid var(--warn);border-radius:10px}.mc-checklist label{display:flex;gap:6px;align-items:flex-start}.mc-problem{color:var(--err)}.mc-problem:empty{display:none}
.mc-control{position:fixed;left:8px;right:8px;bottom:8px;z-index:30;background:var(--bg2);padding:10px 12px}.mc-control .panel-head{margin-bottom:6px}.mc-control p{margin:6px 0 0}
.sortpage.has-control{padding-bottom:150px}.mc-proc{cursor:pointer}.mc-proc.sel{box-shadow:inset 0 0 0 1px var(--accent)}.mc-hold{touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
#mc-prompt{border-color:var(--warn)}#mc-prompt input.hidden+button{flex:1}
/* phones: the whole page scrolls; the sidebars float over it */
@media (max-width:900px){
  html,body{height:auto;min-height:100%;overflow:visible}
  .topbar.v3{position:sticky;top:0;z-index:35;flex-wrap:wrap;background:var(--bg2);backdrop-filter:none;-webkit-backdrop-filter:none}
  .topbar.v3 .pills,.brand>div:last-child,.topbar .grow,#who{display:none}.top-group{flex:1 1 100%;min-width:0;flex-wrap:wrap}.top-group:first-child{flex:0 0 auto}.brand{margin-left:auto}
  .viewnav{align-self:stretch;flex-wrap:wrap;justify-content:center;overflow:visible}
  .shell,.sortpage{display:block;height:auto;overflow:visible}
  .stage{overflow:visible}.viewbox{flex:none;width:100%;aspect-ratio:4/3;max-height:70vh;min-height:0}.chips{max-height:none}
  .side{position:fixed;top:var(--top-h,51px);bottom:0;z-index:30;width:min(92vw,420px)!important;background:var(--bg2)}#chat-side{left:0}#insp-side{right:0}.grip{display:none}
  .big-card{height:94vh}.mocap-grid{grid-template-columns:minmax(0,1fr)}
  .mc-control p,.mc-control h2{display:none}.mc-control .btn{padding:7px 10px}.sortpage.has-control{padding-bottom:190px}}
"""

MAIN_BODY = r"""<div class="blobs"><i></i><i></i><i></i></div>
<header class="topbar glass v3">
  <div class="top-group"><button class="btn sm notify" id="toggle-chat" title="Toggle the chat sidebar">Chat</button></div>
  <div class="brand">__LOGO__<div><b>G1 Dashboard</b><small id="sub">connecting…</small></div></div>
  <div class="pills">
    <span class="pill" id="pill-link"><span class="dot"></span>link</span>
    <span class="pill" id="pill-batt">battery —</span>
    <span class="pill" id="pill-mode">mode —</span>
    <span class="pill" id="pill-agent">agent idle</span>
  </div>
  <span class="grow"></span>
  <div class="top-group">
    <button class="btn sm" id="toggle-monitor">Monitor</button>
    <button class="btn sm" id="toggle-help">Help</button>
    <a class="btn sm nav-link" href="/usecases">Usecases</a>
    <span class="muted small" id="who"></span>
    <button class="btn sm ghost" id="logout">Log out</button>
    <button class="btn sm ghost danger" id="exit-btn" title="Stop the dashboard server">Exit</button>
    <button class="btn sm" id="toggle-insp" title="Toggle the inspector sidebar">Inspector</button>
  </div>
</header>
<div class="shell" id="tab-control">
  <aside class="side" id="chat-side">__CHAT__</aside>
  <div class="grip" id="chat-grip" title="Drag to resize"></div>

  <main class="stage" id="stage">
    <nav class="viewnav glass" id="viewnav">
      <button data-view="main">main</button><button data-view="depth">depth</button><button data-view="recognition">recognition</button>
      <button data-view="reach">reach</button><button data-view="lidar2d">lidar2d</button><button data-view="lidar3d">lidar3d</button>
    </nav>
    <div class="viewbox" id="viewbox">
      <div class="sview" data-v="main"><img id="cam-rgb" alt="RGB view with obstacle hulls"><div class="ph" id="cam-rgb-ph">RGB stream</div><span class="hidden" id="cam-msg"></span><span class="hidden" id="cam-fps"></span></div>
      <div class="sview" data-v="depth" id="depth-box"><img id="cam-depth" alt="Depth view"><div class="ph" id="cam-depth-ph">Depth stream</div>
        <div class="cam-hud"><span>Depth</span><span id="depth-read">hover for distance</span></div>
        <div class="map-legend"><span>near</span><div class="cbar depth"></div><span id="depth-max">4 m</span></div></div>
      <div class="sview" data-v="recognition"><img id="cam-raw" alt="Camera view with recognized objects"><div class="ph" id="cam-raw-ph">Camera stream</div>
        <div class="cam-hud"><span id="rec-msg">Recognition</span></div></div>
      <div class="sview" data-v="reach"><img id="reach-img" alt="Reach map"><div class="ph" id="reach-ph">Starting the reach map…</div>
        <div class="cam-hud"><span id="reach-msg">Reach map</span></div></div>
      <div class="sview" data-v="lidar"><div class="map-wrap">
        <canvas id="map"></canvas>
        <div class="map-hud" id="map-hud"></div>
        <div class="map-tools"><span class="seg hidden" id="map-view"></span>
          <button class="btn sm on" id="map-follow">Follow</button><button class="btn sm" id="map-fit">Fit</button><button class="btn sm" id="map-goal">Set goal</button></div>
        <div class="map-layers">
          <label><input type="checkbox" id="ly-map" checked> map</label><label><input type="checkbox" id="ly-live" checked> live scan</label>
          <label><input type="checkbox" id="ly-cells" checked> occupancy</label><label><input type="checkbox" id="ly-points" checked> named points</label>
          <span id="map-hint">drag pan · wheel zoom</span></div>
        <div class="map-legend"><span>floor</span><div class="cbar"></div><span id="map-hmax">1.8 m</span></div>
        <div class="goalbar glass hidden" id="goalbar"><span class="mono small" id="goal-text"></span>
          <button class="btn sm primary" id="goal-nav">Navigate</button><button class="btn sm" id="goal-queue">Queue</button><button class="btn sm ghost" id="goal-cancel">Cancel</button></div>
      </div></div>
      <canvas id="ov"></canvas>
    </div>
    <div class="obs-list chips" id="obs-list"></div>
    <div class="quickbar glass">
      <div class="quick-group"><b>Robot state</b><span id="mode-current" class="mode-current">checking…</span><div id="mode-grid"></div><button class="btn sm ghost" id="mode-refresh" title="Refresh the current robot state">Refresh</button></div>
      <div class="quick-group"><b>Hand</b>
        <button class="btn sm" id="q-hand" title="Which hand and arm the buttons use">right</button>
        <button class="btn sm" data-q="open">Open</button><button class="btn sm" data-q="close">Close</button>
        <button class="btn sm" data-q="release" id="q-release">Release arms</button></div>
      <span class="grow"></span>
      <div class="quick-group"><span class="small muted" id="session-note"></span><button class="btn sm ghost hidden" id="session-end">End session</button>
        <button class="btn sm stopall" id="stop-all" title="Software stop, not an emergency stop">Stop</button></div>
      <div class="small muted" id="mode-msg" style="flex-basis:100%">Choose a state to send a mode change to the robot.</div>
      <div class="small hidden" id="mode-warn" style="flex-basis:100%;color:var(--warn)">Dev mode is active (ai_sport off). Only zero torque, which re-enables ai_sport first, and dev mode itself are available.</div>
    </div>
  </main>

  <div class="grip" id="insp-grip" title="Drag to resize"></div>
  <aside class="side" id="insp-side">
    <div class="insp-head"><b>Inspector</b><input id="insp-filter" placeholder="Filter sections"></div>
    <div class="insp-body" id="insp-body">

      <details class="sec" data-sec="agent" open><summary>Agent access<span class="tag" id="agent-tag"></span></summary><div class="sec-body">
        <p class="muted small" style="margin-top:0">Tools the chat agent may use. A tool that is off is refused even if the agent asks for it. Stopping always works.</p>
        <div id="agent-tools"></div></div></details>

      <details class="sec" data-sec="objects" open><summary>Objects to recognize<span class="tag" id="obj-tag"></span></summary><div class="sec-body">
        <div id="obj-list"></div>
        <form class="add-row" id="obj-add"><input id="obj-name" placeholder="Add an object, e.g. backpack" maxlength="40"><button class="btn sm">Add</button></form>
        <p class="muted small" id="rec-note" style="margin-bottom:0"></p></div></details>

      <details class="sec" data-sec="aruco" open><summary>ArUco patterns<span class="tag" id="aruco-tag"></span></summary><div class="sec-body">
        <div class="ptable-wrap"><table class="ptable" id="aruco-table"></table></div>
        <div class="row" style="margin-top:8px"><button class="btn sm" id="aruco-add">+ Add pattern</button></div>
        <p class="muted small" style="margin-bottom:0">One pattern per column. These are for the views; the sort page keeps its own two spots.</p></div></details>

      <details class="sec" data-sec="overlays" open><summary>View overlays</summary><div class="sec-body"><div id="overlay-list"></div></div></details>

      <details class="sec" data-sec="teleop" open><summary>Teleop &amp; IK control<span class="tag" id="kbd-state"></span></summary><div class="sec-body">
        <div class="irow"><span class="lbl">Control session<small>Needed for the buttons below. It blocks the agent, /wbc and sorting while on.</small></span>
          <label class="switch sm"><input type="checkbox" id="session-on"><span></span></label></div>
        <div class="irow"><span class="lbl">Keyboard drives the robot<small>Off by default so typing cannot move it.</small></span>
          <label class="switch sm"><input type="checkbox" id="kbd-on"><span></span></label></div>
        <div class="row" style="align-items:flex-start;gap:14px;margin-top:6px">
          <div><div class="section-title">Locomotion</div><div class="pad">
            <span></span><button class="btn hold" data-key="ArrowUp">↑</button><span></span>
            <button class="btn hold" data-key="ArrowLeft">↺</button><button class="btn danger" data-key="stop">■</button><button class="btn hold" data-key="ArrowRight">↻</button>
            <span></span><button class="btn hold" data-key="ArrowDown">↓</button><span></span></div></div>
          <div><div class="section-title">End effector (IK)</div><div class="pad">
            <button class="btn" data-key="q">⤒<small>q z+</small></button><button class="btn" data-key="w">▲<small>w x+</small></button><button class="btn" data-key="e">⤓<small>e z−</small></button>
            <button class="btn" data-key="a">◀<small>a y−</small></button><button class="btn" data-key="m" id="hand-btn">R<small>m hand</small></button><button class="btn" data-key="d">▶<small>d y+</small></button>
            <button class="btn" data-key="f" id="orient-btn">🔒<small>f orient</small></button><button class="btn" data-key="s">▼<small>s x−</small></button><button class="btn" data-key="r" id="release-btn">⇅<small>r arms</small></button></div></div>
        </div>
        <div class="kv" id="ctl-kv" style="margin-top:8px"></div>
        <div id="ctl-status" class="small" style="margin-top:6px"></div></div></details>

      <details class="sec" data-sec="tactile"><summary>Dex3 tactile<span class="tag" id="tac-thr"></span></summary><div class="sec-body"><div class="grid" id="tactile"></div></div></details>

      <details class="sec hidden" data-sec="inspire" open><summary>Inspire tactile &amp; hands<span class="tag mono" id="insp-iface"></span><span class="tag" id="insp-tag"></span></summary><div class="sec-body">
        <div class="row" style="gap:6px;flex-wrap:wrap">
          <select id="insp-hand" aria-label="Inspire hand"><option value="both">both</option><option value="left">left</option><option value="right">right</option></select>
          <label class="small">time <input id="insp-dur" type="number" min="0.3" max="10" step="0.1" value="1.5" style="width:58px"> s</label>
          <label class="small">force <input id="insp-force" type="number" min="50" max="1000" step="50" value="300" style="width:64px"></label>
          <button class="btn sm" data-insp="open" type="button">Open</button><button class="btn sm" data-insp="close" type="button">Close</button></div>
        <div class="ptable-wrap" style="margin-top:8px"><table class="ptable" id="insp-table"></table></div>
        <p class="muted small" id="insp-msg" style="margin-bottom:0">Finger force sensors (about grams), angles (1000 = open) and temperatures, refreshed while this section is open. Lower the force before closing on an object.</p></div></details>

      <details class="sec" data-sec="wbc"><summary>WBC remote controller</summary><div class="sec-body" id="tab-wbc">__WBC__</div></details>

      <details class="sec" data-sec="slam" open><summary>SLAM<span class="tag" id="slam-badges"></span></summary><div class="sec-body">
        <div class="kv" id="slam-kv"></div>
        <div class="section-title">Mapping</div>
        <div class="row"><select id="slam-type"><option value="indoor">indoor</option><option value="outdoor">outdoor</option></select>
          <button class="btn sm primary" data-slam="start_mapping">Start mapping</button><button class="btn sm" data-slam="save_map">Save map</button><button class="btn sm danger" data-slam="close_slam">Close SLAM</button></div>
        <div class="row" style="margin-top:6px"><input id="slam-path" class="grow mono" placeholder="/home/unitree/test.pcd"><button class="btn sm" data-slam="relocate">Relocate</button></div>
        <div class="section-title">Last action</div><div id="slam-last" class="small mono muted" style="overflow-wrap:anywhere"></div></div></details>

      <details class="sec" data-sec="nav" open><summary>Navigation</summary><div class="sec-body">
        <div class="row"><button class="btn sm" data-slam="pause">Pause</button><button class="btn sm" data-slam="resume">Resume</button><button class="btn sm danger" data-slam="cancel">Cancel sequence</button><button class="btn sm ghost" data-slam="clear_view">Clear cloud view</button></div>
        <div id="task-state" class="small" style="margin-top:6px"></div>
        <div class="section-title">Named points</div>
        <form class="row" id="point-form"><input id="point-name" class="grow" placeholder="Point name"><button class="btn sm primary">Save current pose</button></form>
        <div id="point-list" class="list" style="margin-top:6px"></div>
        <div class="section-title">Task queue</div>
        <div class="row"><button class="btn sm" data-slam="queue_add_current">+ Current pose</button><button class="btn sm primary" data-slam="queue_run">Run queue</button><button class="btn sm ghost" data-slam="queue_clear">Clear</button></div>
        <div id="task-list" class="list" style="margin-top:6px"></div>
        <p class="muted small" style="margin-bottom:0">To set a goal, open lidar2d or lidar3d, press Set goal, then drag on the map to place it and its heading.</p></div></details>

      <details class="sec" data-sec="proc"><summary>Perception settings<span class="tag" id="proc-stats"></span></summary><div class="sec-body">
        <div class="section-title">Obstacle cloud</div><div id="cloud-params"></div>
        <div class="section-title">Camera hulls</div><div id="cam-params"></div></div></details>

      <details class="sec" data-sec="robot"><summary>Robot settings</summary><div class="sec-body"><div id="settings-groups"></div>
        <div class="section-title">RealSense camera</div>
        <div class="kv" id="rs-status">Status not loaded.</div>
        <div class="row" style="margin-top:6px"><button class="btn sm" id="rs-reinit" type="button">Reinitialize RealSense service</button><button class="btn sm ghost" id="rs-refresh" type="button">Refresh</button></div>
        <p class="muted small">Stops real-sense.service, re-enumerates the camera on USB and starts the streamer again (about 15 s). The camera views are blank meanwhile.</p>
        <pre id="rs-out" class="console hidden" style="max-height:180px"></pre></div></details>
      <details class="sec" data-sec="wifi"><summary>Wi-Fi<span class="tag mono" id="wifi-ip"></span></summary><div class="sec-body">
        <div class="kv" id="wifi-status"></div>
        <div id="wifi-handover" class="mc-checklist hidden" style="margin-top:8px">
          <b class="small">NetworkManager does not manage this adapter yet</b>
          <span class="small" id="wifi-handover-text"></span>
          <button class="btn sm" id="wifi-handover-btn" type="button">Hand over to NetworkManager</button>
        </div>
        <div class="section-title">Networks</div>
        <div class="row"><button class="btn sm" id="wifi-scan" type="button">Scan</button><button class="btn sm" id="wifi-disconnect" type="button">Disconnect</button><span class="grow"></span>
          <span class="small muted">Radio</span><label class="switch sm"><input type="checkbox" id="wifi-radio" aria-label="Wi-Fi radio"><span></span></label></div>
        <div id="wifi-networks" class="list" style="margin-top:6px"></div>
        <div class="section-title">Connect</div>
        <form id="wifi-form" class="mc-form">
          <input id="wifi-ssid" placeholder="Network name" autocomplete="off" spellcheck="false" aria-label="Network name">
          <input id="wifi-pass" type="password" placeholder="Password (empty for open or saved networks)" autocomplete="new-password" aria-label="Wi-Fi password">
          <label class="small"><input type="checkbox" id="wifi-hidden"> Hidden network</label>
          <button class="btn primary" type="submit">Connect</button>
        </form>
        <div class="section-title">Saved networks</div>
        <div id="wifi-saved" class="list"></div>
        <div class="section-title" id="wifi-job-title">Last action</div>
        <pre id="wifi-out" class="console" style="max-height:180px">No action yet.</pre>
      </div></details>
      <details class="sec" data-sec="theme"><summary>Theme</summary><div class="sec-body"><div id="theme-grid" class="grid"></div></div></details>
    </div>
  </aside>
</div>

<div class="modal big hidden" id="monitor"><div class="glass big-card">
  <div class="big-head"><h2>Monitor</h2>
    <div class="seg" id="monitor-nav"><button data-p="state">State</button><button data-p="jetson">Jetson</button><button data-p="topics">Topics</button><button data-p="services">Services</button></div>
    <button class="btn sm ghost" data-close="monitor">Close</button></div>
  <div class="big-body">
    <div class="mpane" data-p="state">__STATE__</div>
    <div class="mpane" data-p="jetson">__JETSON__</div>
    <div class="mpane" data-p="topics">__TOPICS__</div>
    <div class="mpane" data-p="services">__SERVICES__</div>
  </div></div></div>

<div class="modal big hidden" id="help"><div class="glass big-card narrow">
  <div class="big-head"><h2>Help</h2><button class="btn sm ghost" data-close="help">Close</button></div>
  <div class="big-body">
    <div class="glass panel" style="margin-bottom:14px"><h3>Where things are</h3><table class="t">
      <tr><td>Chat</td><td>Left sidebar. Toggle it with the Chat button and drag its edge to resize. Slash commands open the matching panel.</td></tr>
      <tr><td>Views</td><td>Centre, with the small nav above the view: main, depth, recognition, reach, lidar2d, lidar3d.</td></tr>
      <tr><td>Mode, hands, arms, stop</td><td>Bar under the view. Stop is a software stop, not an emergency stop.</td></tr>
      <tr><td>Settings and control</td><td>Inspector, the right sidebar: agent access, objects, ArUco patterns, overlays, teleop and IK, WBC, SLAM, navigation, robot settings, Wi-Fi, theme.</td></tr>
      <tr><td>State and diagnostics</td><td>Monitor: state, Jetson, topics, services.</td></tr>
      <tr><td>Usecases</td><td>The Usecases button opens a page of cards, one per use case, such as Sorting.</td></tr></table></div>
    __HELP__
    <span id="clear-count" class="hidden"></span>
  </div></div></div>
"""

SORT_BODY = r"""<div class="blobs"><i></i><i></i><i></i></div>
<header class="topbar glass v3">
  <div class="brand">__LOGO__<div><b>Sorting</b><small id="sub">connecting…</small></div></div>
  <div class="pills">
    <span class="pill" id="pill-link"><span class="dot"></span>link</span>
    <span class="pill" id="pill-batt">battery —</span>
    <span class="pill" id="pill-mode">mode —</span>
    <span class="pill" id="pill-agent">agent idle</span>
  </div>
  <span class="grow"></span>
  <div class="top-group"><span class="muted small" id="who"></span><a class="btn sm nav-link" href="/usecases">Usecases</a><a class="btn sm nav-link" href="/">Dashboard</a><button class="btn sm ghost" id="logout">Log out</button></div>
</header>
<div class="sortpage"><section class="tab active" id="tab-sort">__SORT__</section></div>
"""

MOCAP_BODY = r"""<div class="blobs"><i></i><i></i><i></i></div>
<header class="topbar glass v3">
  <div class="brand">__LOGO__<div><b>Mocap teleoperation</b><small id="sub">connecting…</small></div></div>
  <div class="pills">
    <span class="pill" id="pill-link"><span class="dot"></span>link</span>
    <span class="pill" id="pill-batt">battery —</span>
    <span class="pill" id="pill-mode">mode —</span>
    <span class="pill" id="pill-agent">agent idle</span>
  </div>
  <span class="grow"></span>
  <div class="top-group"><span class="muted small" id="who"></span><a class="btn sm nav-link" href="/usecases">Usecases</a><a class="btn sm nav-link" href="/">Dashboard</a><button class="btn sm ghost" id="logout">Log out</button></div>
</header>
<div class="sortpage"><div class="mocap-grid">
  <div class="mocap-left">
    <div class="glass panel">
      <div class="panel-head"><h2>Camera</h2><div class="seg" id="mc-view"><button data-v="rgb" class="on">RGB &amp; hulls</button><button data-v="raw">Plain</button></div></div>
      <div class="cam"><img id="mc-img" alt="Robot camera view"><div class="ph" id="mc-ph">Camera stream</div><div class="cam-hud" id="mc-hud"></div></div>
    </div>
    <div class="glass panel hidden" id="mc-prompt" role="alert">
      <div class="small" id="mc-prompt-text"></div>
      <form class="row" id="mc-prompt-form" style="margin-top:8px"><input id="mc-prompt-input" class="grow" autocomplete="off" autocapitalize="characters" spellcheck="false"><button class="btn primary" id="mc-prompt-send">Send</button></form>
    </div>
    <div class="glass panel mc-control hidden" id="mc-control">
      <div class="panel-head"><h2 id="mc-control-title">SONIC control</h2><span class="row" id="mc-badges"></span></div>
      <div class="row">
        <button class="btn" id="mc-start-control">Start control <kbd>]</kbd></button>
        <button class="btn" id="mc-track">Mocap on/off</button>
        <button class="btn primary mc-hold" id="mc-deadman">Hold: dead-man <kbd>Space</kbd></button>
        <span class="grow"></span>
        <button class="btn stopall" id="mc-estop" title="Latches damping. The robot goes limp, so it must be supported.">Emergency stop <kbd>O</kbd></button>
      </div>
      <p class="muted small" style="margin-bottom:0">The robot follows only while you hold the dead-man. Letting go holds the pose. To finish: Mocap off, Emergency stop, then stop the programs. This does not replace the physical emergency stop.</p>
    </div>
    <div class="glass panel">
      <div class="panel-head"><h2>Running programs</h2><span class="muted small" id="mc-owner"></span></div>
      <div id="mc-procs" class="list" style="max-height:none"></div>
      <pre id="mc-log" class="console" style="margin-top:10px;height:260px;max-height:none">Nothing started yet.</pre>
    </div>
  </div>
  <div class="mocap-right" id="mc-profiles"></div>
</div></div>
"""

USECASES_BODY = r"""<div class="blobs"><i></i><i></i><i></i></div>
<header class="topbar glass v3">
  <div class="brand">__LOGO__<div><b>Usecases</b><small id="sub">connecting…</small></div></div>
  <div class="pills">
    <span class="pill" id="pill-link"><span class="dot"></span>link</span>
    <span class="pill" id="pill-batt">battery —</span>
    <span class="pill" id="pill-mode">mode —</span>
    <span class="pill" id="pill-agent">agent idle</span>
  </div>
  <span class="grow"></span>
  <div class="top-group"><span class="muted small" id="who"></span><a class="btn sm nav-link" href="/">Dashboard</a><button class="btn sm ghost" id="logout">Log out</button></div>
</header>
<div class="sortpage"><h1 class="usecases-title">Usecases</h1><div class="usecases">__CARDS__</div></div>
"""

SHARED_DIALOGS = r"""
<div id="modal" class="modal hidden"><div class="glass modal-card"><h3 id="modal-title"></h3><p id="modal-text"></p>
  <div class="row end"><button class="btn ghost" id="modal-no">Cancel</button><button class="btn primary" id="modal-yes">Confirm</button></div></div></div>
<div id="login" class="modal hidden"><div class="glass login-card"><h2>Log in</h2>
  <form id="login-form"><input id="login-user" autocomplete="username" placeholder="User name" required>
    <input id="login-pass" type="password" autocomplete="current-password" placeholder="Password" required>
    <div class="login-err" id="login-err" role="alert"></div><button class="btn primary" type="submit">Log in</button></form>
  <p class="muted small" style="margin-bottom:0">You stay logged in until you close this browser tab.</p></div></div>
<div id="toasts"></div>
"""

# Runs before the V1 script: session handling around every fetch and image URL.
PRELUDE_JS = r"""
'use strict';
const LIVE=new Set();let KBD=null,AUTHED=false;
const AUTH_KEY='g1.dashboard.session';
function authGet(){try{return JSON.parse(sessionStorage.getItem(AUTH_KEY))||{};}catch(e){return{};}}
function authSet(v){try{if(v)sessionStorage.setItem(AUTH_KEY,JSON.stringify(v));else sessionStorage.removeItem(AUTH_KEY);}catch(e){}}
function authUrl(p){return p+(p.includes('?')?'&':'?')+'t='+encodeURIComponent(authGet().token||'')+'&_='+Date.now();}
const rawFetch=window.fetch.bind(window);
window.fetch=async(url,o={})=>{const headers=new Headers(o.headers||{}),t=authGet().token;if(t)headers.set('Authorization','Bearer '+t);
  const r=await rawFetch(url,{...o,headers});if(r.status===401&&AUTHED)authLost();return r;};
function authLost(){AUTHED=false;LIVE.clear();authSet(null);if(window.onAuthLost)window.onAuthLost();document.getElementById('login').classList.remove('hidden');}
"""

# After the V1 script, on both pages.
SHARED_JS = r"""
'use strict';
const store={get(k,d){try{const v=localStorage.getItem('g1.v3.'+k);return v==null?d:JSON.parse(v);}catch(e){return d;}},set(k,v){try{localStorage.setItem('g1.v3.'+k,JSON.stringify(v));}catch(e){}}};
showTab=()=>{};
new ResizeObserver(([e])=>document.documentElement.style.setProperty('--top-h',Math.ceil(e.target.getBoundingClientRect().height)+'px')).observe($('.topbar'));
$('#login-form').addEventListener('submit',async e=>{e.preventDefault();$('#login-err').textContent='';
  try{const r=await rawFetch('/api/login',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({user:$('#login-user').value.trim(),password:$('#login-pass').value})});
    const j=await r.json();if(!r.ok)throw new Error(j.error||'Login failed');$('#login-pass').value='';authSet({user:j.user,token:j.token});$('#login').classList.add('hidden');await enterApp(j.user);}
  catch(err){$('#login-err').textContent=err.message;$('#login-pass').select();}});
$('#logout').onclick=async()=>{if(window.beforeLogout)await window.beforeLogout();try{await fetch('/api/logout',{method:'POST'});}catch(e){}AUTHED=false;authSet(null);location.reload();};
async function enterApp(user){AUTHED=true;setTimeout(loadWifi,800);$('#who').textContent=user;
  for(;;){try{META=await api('/api/meta');break;}catch(e){if(!AUTHED)return;$('#sub').textContent='waiting for server…';await new Promise(r=>setTimeout(r,1000));}}
  document.documentElement.dataset.theme=META.theme;$('#sub').textContent=`${META.hostname} · ${META.off_robot?'off-robot simulator':META.offline?'offline':'live robot'}`;startApp();}
async function bootAuth(){const s=authGet();if(s.token){const r=await rawFetch('/api/session',{headers:{Authorization:'Bearer '+s.token}}).catch(()=>null);if(r&&r.ok){await enterApp(s.user);return;}authSet(null);}
  $('#login').classList.remove('hidden');$('#login-user').focus();}
"""

MOCAP_JS = r"""
/* ---------- camera ---------- */
const mcImg=$('#mc-img');let mcKind=store.get('mocap.view','rgb'),mcMode='off',mcTimer=null;
function mcSnap(){if(mcMode==='snap')mcImg.src=authUrl(`/frame/${mcKind}`);}
function mcCam(){clearTimeout(mcTimer);$$('#mc-view button').forEach(b=>b.classList.toggle('on',b.dataset.v===mcKind));
  if(META.off_robot){mcMode='snap';mcSnap();return;}  /* simulated frames are PNG, which Chromium will not play as a multipart stream */
  mcMode='stream';mcImg.src=authUrl(`/stream/${mcKind}`);mcTimer=setTimeout(()=>{if(!mcImg.naturalWidth){mcMode='snap';mcSnap();}},4000);}
mcImg.onload=()=>{$('#mc-ph').classList.add('hidden');if(mcMode==='snap')setTimeout(mcSnap,150);};
mcImg.onerror=()=>{if(mcMode==='snap')setTimeout(mcSnap,1000);};
$$('#mc-view button').forEach(b=>b.onclick=()=>{mcKind=b.dataset.v;store.set('mocap.view',mcKind);mcCam();});
every('mocap-cam',1000,async()=>{const j=await api('/api/camera');if(!j.ok){$('#mc-ph').textContent=j.message;$('#mc-ph').classList.remove('hidden');}});

/* ---------- programs ---------- */
let MC=null,mcLog=null,mcSince=0,mcBuilt=false;const mcForms={};
const mcField=(k,d)=>store.get('mocap.field.'+k,d);
const mcCopy=(k,v)=>store.set('mocap.field.'+k,v);
function mcInput(f,profile){const id=`mc-${profile.id}-${f.key}`;let el;const saved=mcField(f.key+(f.type==='iface'?'.'+profile.id:''),f.default);
  const save=v=>mcCopy(f.key+(f.type==='iface'?'.'+profile.id:''),v);
  if(f.type==='check'){el=h('input',{type:'checkbox',id,onchange:e=>{mcChecklist(profile);}});el.checked=false;}
  else if(f.type==='select'){el=h('select',{id,onchange:e=>save(e.target.value)},f.options.map(o=>h('option',{value:o,selected:o===saved},o)));}
  else if(f.type==='iface'){el=h('select',{id,onchange:e=>save(e.target.value),'data-iface':'1','data-saved':saved,'data-auto':f.default===''?'1':''});}
  else el=h('input',{id,type:f.type==='number'?'number':'text',value:saved,autocomplete:'off',spellcheck:'false',onchange:e=>save(e.target.value)});
  mcForms[profile.id].inputs[f.key]=el;
  return f.type==='check'?h('label',{class:'irow',for:id},h('span',{class:'lbl'},f.label,f.hint?h('small',{},f.hint):null),el)
    :h('label',{class:'mc-field',for:id},h('span',{},f.label),el,f.hint?h('small',{class:'muted'},f.hint):null);}
function mcChecklist(profile){const form=mcForms[profile.id];if(!form.list)return;const exec=profile.execute_checklist;const show=profile.checklist||(exec&&form.inputs.execute.checked);form.list.classList.toggle('hidden',!show);}
function mcValues(profile){const out={};for(const[k,el]of Object.entries(mcForms[profile.id].inputs))out[k]=el.type==='checkbox'?el.checked:el.value;return out;}
function mcBuild(){const root=$('#mc-profiles');root.innerHTML='';const groups={sonic:['SONIC whole-body control','../mocap/sonic on this computer. Retargeted motion arrives over ZMQ.'],teleop:['Motion and hands','../mocap/teleop: the retargeting publisher and the glove bridges.']};
  for(const[g,[title,note]]of Object.entries(groups)){root.append(h('div',{class:'mc-group'},h('h2',{},title),h('p',{class:'muted small'},note)));
    for(const p of MC.profiles.filter(x=>x.group===g)){mcForms[p.id]={inputs:{},list:null};
      const items=p.checklist||p.execute_checklist;const list=items?h('div',{class:'mc-checklist hidden'},h('b',{class:'small'},'Before you start'),items.map(t=>h('label',{class:'small'},h('input',{type:'checkbox','data-ack':'1'}),' '+t))):null;mcForms[p.id].list=list;
      const start=h('button',{class:'btn '+(p.danger?'danger':'primary'),type:'submit'},p.danger?'Start on the real robot':'Start');
      const form=h('form',{class:'mc-form'},p.fields.map(f=>mcInput(f,p)),list,h('div',{class:'small mc-problem',id:'mc-problem-'+p.id}),h('div',{class:'row'},start));
      form.addEventListener('submit',e=>{e.preventDefault();mcStart(p);});
      root.append(h('details',{class:'glass panel mc-card',open:p.id==='sonic_dry'||p.id==='sonic_real'},h('summary',{},h('b',{},p.title),p.danger?h('span',{class:'badge err'},'moves the robot'):null,h('span',{class:'mc-run',id:'mc-run-'+p.id})),h('p',{class:'muted small'},p.summary),form));
      mcChecklist(p);}}
  mcBuilt=true;}
function mcSyncIfaces(){$$('select[data-iface]').forEach(s=>{const cur=s.value||s.dataset.saved;const names=[...new Set([...(s.dataset.auto?['']:[]),...MC.interfaces,...(s.dataset.saved?[s.dataset.saved]:[])])];
  if(s.options.length===names.length)return;s.innerHTML='';names.forEach(n=>s.append(h('option',{value:n,selected:n===cur},n||'Auto')));});}
async function mcStart(p){const form=mcForms[p.id];const acks=form.list&&!form.list.classList.contains('hidden')?$$('[data-ack]',form.list):[];
  if(acks.some(c=>!c.checked)){toast('Tick every item in the checklist first.','err');return;}
  if(p.danger&&!await confirmDialog('Start SONIC on the real robot?',`The controller starts and asks you to type ${p.confirm_word||'ENABLE'}. Typing it releases sport mode and ramps the robot to its standing pose.`,'Start'))return;
  try{const j=await api('/api/mocap/start',{profile:p.id,values:mcValues(p),acknowledged:acks.length>0});mcSelect(j.slot);acks.forEach(c=>c.checked=false);await pollMocap();}catch(e){toast(e.message,'err');}}
function mcSelect(slot){if(mcLog!==slot){mcLog=slot;mcSince=0;$('#mc-log').textContent='';}}
async function mcStop(pr){const real=pr.owns_robot&&pr.slot==='sonic';if(!await confirmDialog(`Stop ${pr.label}?`,real?'The controller leaves through damping, so the robot goes limp. Make sure it is supported.':'The program gets Ctrl+C, as in a terminal.','Stop'))return;
  try{await api('/api/mocap/stop',{slot:pr.slot});pollMocap();}catch(e){toast(e.message,'err');}}
function mcRenderProcs(){const root=$('#mc-procs');root.innerHTML='';if(!MC.processes.length)root.append(h('div',{class:'muted small'},'Nothing started yet.'));
  for(const pr of MC.processes){const badge=pr.stopping?['stopping','warn']:pr.running?['running','ok']:pr.exit_code===0?['finished','']:[`exit ${pr.exit_code}`,'err'];
    root.append(h('div',{class:'li mc-proc'+(mcLog===pr.slot?' sel':''),onclick:()=>mcSelect(pr.slot)},h('span',{class:'grow'},h('b',{},pr.label),pr.owns_robot?h('span',{class:'small',style:'color:var(--err)'},' has the robot'):null),
      h('span',{class:'badge '+badge[1]},badge[0]),pr.running&&!pr.stopping?h('button',{class:'btn sm danger',type:'button',onclick:e=>{e.stopPropagation();mcStop(pr);}},'Stop'):null));}
  for(const p of MC.profiles){const el=$('#mc-problem-'+p.id);if(el)el.textContent=p.problems.join('; ');const run=$('#mc-run-'+p.id);if(run){const live=MC.processes.find(x=>x.profile===p.id&&x.running);run.textContent=live?'running':'';}}}
function mcRenderPrompt(){const pr=MC.processes.find(x=>x.running&&x.prompt&&x.slot===mcLog)||MC.processes.find(x=>x.running&&x.prompt);const box=$('#mc-prompt'),input=$('#mc-prompt-input');box.classList.toggle('hidden',!pr);if(!pr){box.dataset.slot='';return;}
  const fresh=box.dataset.slot!==pr.slot+pr.prompt.text;box.dataset.slot=pr.slot+pr.prompt.text;box.dataset.target=pr.slot;$('#mc-prompt-text').textContent=`${pr.label} is waiting: ${pr.prompt.text}`;
  const word=pr.prompt.kind==='word';input.classList.toggle('hidden',!word);$('#mc-prompt-send').textContent=word?'Send':'Press Enter';input.placeholder=word?`Type ${pr.prompt.word}`:'';if(fresh){input.value='';if(word)input.focus();}}
$('#mc-prompt-form').addEventListener('submit',async e=>{e.preventDefault();const input=$('#mc-prompt-input');const text=input.value;input.value='';try{await api('/api/mocap/answer',{slot:$('#mc-prompt').dataset.target,text});pollMocap();}catch(err){toast(err.message,'err');}});
const mcSonic=()=>MC&&MC.processes.find(x=>x.slot==='sonic'&&x.running&&x.profile!=='sonic_selftest');
function mcRenderControl(){const pr=mcSonic();$('#mc-control').classList.toggle('hidden',!pr);$('.sortpage').classList.toggle('has-control',!!pr);const hud=$('#mc-hud');hud.innerHTML='';if(!pr){if(MC&&mcHolding)mcHold(false);return;}
  const st=pr.state||{};$('#mc-control-title').textContent=pr.label;
  const chips=[['control',st.control?'on':'off',st.control],['mocap',st.tracking?'on':'off',st.tracking],['mode',st.mode||'—',st.mode==='FOLLOW'],['dead-man',st.deadman||'—',st.deadman==='held']];
  const badges=$('#mc-badges');badges.innerHTML='';for(const[k,v,good]of chips){badges.append(h('span',{class:'badge '+(good?'ok':'')},`${k} ${v}`));hud.append(h('span',{},`${k}: ${v}`));}
  if(st.temp_c!=null){badges.append(h('span',{class:'badge'+(st.temp_c>=70?' warn':'')},`${st.temp_c} °C`));}
  const prof=MC.profiles.find(x=>x.id===pr.profile)||{};$('#mc-deadman').classList.toggle('hidden',prof.deadman===false);
  $('#mc-start-control').disabled=!!st.control;$('#mc-track').disabled=!st.control;$('#mc-deadman').disabled=!st.control||prof.deadman===false;}
async function pollMocap(){const q=mcLog?`?log=${encodeURIComponent(mcLog)}&since=${mcSince}`:'';let j;try{j=await api('/api/mocap'+q);}catch(e){$('#mc-owner').textContent=e.message;return;}MC=j;if(!mcBuilt)mcBuild();mcSyncIfaces();
  if(!mcLog&&MC.processes.length)mcSelect(MC.processes[MC.processes.length-1].slot);
  if(j.log&&j.log.slot===mcLog){const lg=$('#mc-log');if(j.log.reset){lg.textContent='';mcSince=0;}else if(j.log.lines.length){const atBottom=lg.scrollHeight-lg.scrollTop-lg.clientHeight<40;lg.append(j.log.lines.join('\n')+'\n');if(lg.textContent.length>200000)lg.textContent=lg.textContent.slice(-150000);if(atBottom)lg.scrollTop=lg.scrollHeight;mcSince=j.log.seq;}else mcSince=j.log.seq;}
  $('#mc-owner').textContent=j.owners.length?`The robot is under ${j.owners.join(', ')}. Dashboard controls are blocked.`:(j.validated?`Selftest passed: ${j.validated.model}, ${j.validated.timestamp}`:'No selftest pass recorded');
  mcRenderProcs();mcRenderPrompt();mcRenderControl();}
every('mocap',500,pollMocap);

/* ---------- controller keys ---------- */
const mcKey=async key=>{try{await api('/api/mocap/key',{slot:'sonic',key});}catch(e){toast(e.message,'err');}};
$('#mc-start-control').onclick=async()=>{const pr=mcSonic();if(pr&&pr.owns_robot&&!await confirmDialog('Start motor control?','SONIC takes the motors and holds the standing pose.','Start control'))return;mcKey(']');};
$('#mc-track').onclick=()=>mcKey('enter');
const mcEstop=async()=>{try{await api('/api/mocap/estop',{});toast('Emergency stop sent','err');pollMocap();}catch(e){toast(e.message,'err');}};
$('#mc-estop').onclick=mcEstop;
/* dead-man: keys flow only while held, and the controller holds the pose when they stop */
let mcHolding=false,mcHoldTimer=null,mcKeyBusy=false;
function mcHoldSend(){if(mcKeyBusy)return;mcKeyBusy=true;api('/api/mocap/key',{slot:'sonic',key:'space'}).catch(()=>{}).finally(()=>{mcKeyBusy=false;});}
function mcHold(on){if(on===mcHolding)return;mcHolding=on;clearInterval(mcHoldTimer);$('#mc-deadman').classList.toggle('flash',on);if(on){mcHoldSend();mcHoldTimer=setInterval(mcHoldSend,150);}}
const mcDead=$('#mc-deadman');mcDead.addEventListener('pointerdown',e=>{e.preventDefault();if(!mcDead.disabled){mcDead.setPointerCapture(e.pointerId);mcHold(true);}});
['pointerup','pointercancel','lostpointercapture'].forEach(ev=>mcDead.addEventListener(ev,()=>mcHold(false)));mcDead.addEventListener('contextmenu',e=>e.preventDefault());
const mcTyping=e=>e.target.closest&&e.target.closest('input,select,textarea,summary');
document.addEventListener('keydown',e=>{if(e.ctrlKey||e.metaKey||e.altKey||!mcSonic()||!$('#modal').classList.contains('hidden')||mcTyping(e))return;
  if(e.key===' '){e.preventDefault();if(!mcDead.disabled)mcHold(true);}else if(e.key==='O'||e.key==='o'){e.preventDefault();if(!e.repeat)mcEstop();}});
document.addEventListener('keyup',e=>{if(e.key===' ')mcHold(false);});
window.addEventListener('blur',()=>mcHold(false));document.addEventListener('visibilitychange',()=>{if(document.hidden)mcHold(false);});window.addEventListener('pagehide',()=>mcHold(false));
window.onAuthLost=()=>{mcHold(false);mcMode='off';mcImg.removeAttribute('src');};
function startApp(){LIVE.add('mocap');LIVE.add('mocap-cam');mcCam();pollMocap();}
bootAuth();
"""

SORT_JS = r"""
function startApp(){LIVE.add('sort');ACTIVE='sort';startSortStream();pollSort();}
bootAuth();
"""

MAIN_JS = r"""
/* ---------- sidebars ---------- */
function setSide(name,open){const side=$(`#${name}-side`),grip=$(`#${name}-grip`);side.classList.toggle('closed',!open);grip.classList.toggle('closed',!open);$(`#toggle-${name}`).classList.toggle('on',open);store.set(name+'.open',open);
  if(name==='chat'){if(open){LIVE.add('chat');chatRev=-1;$('#toggle-chat').classList.remove('unread');}else LIVE.delete('chat');}
  markDirty();}
function sideOpen(name){return !$(`#${name}-side`).classList.contains('closed');}
$('#toggle-chat').onclick=()=>{const o=!sideOpen('chat');setSide('chat',o);if(o)chatInput.focus();};$('#toggle-insp').onclick=()=>setSide('insp',!sideOpen('insp'));
function grip(name,dir){const g=$(`#${name}-grip`),side=$(`#${name}-side`);const w=store.get(name+'.width',null);if(w)side.style.width=w+'px';
  g.addEventListener('pointerdown',e=>{e.preventDefault();g.setPointerCapture(e.pointerId);g.classList.add('drag');const x0=e.clientX,w0=side.getBoundingClientRect().width;
    const move=ev=>{const v=Math.max(240,Math.min(window.innerWidth*.62,w0+dir*(ev.clientX-x0)));side.style.width=v+'px';markDirty();};
    const up=()=>{g.classList.remove('drag');g.removeEventListener('pointermove',move);g.removeEventListener('pointerup',up);store.set(name+'.width',side.getBoundingClientRect().width);};
    g.addEventListener('pointermove',move);g.addEventListener('pointerup',up);});}
grip('chat',1);grip('insp',-1);

/* ---------- inspector sections ---------- */
const secOpen=store.get('sections',{});
$$('details.sec').forEach(d=>{if(d.dataset.sec in secOpen)d.open=secOpen[d.dataset.sec];
  d.addEventListener('toggle',()=>{secOpen[d.dataset.sec]=d.open;store.set('sections',secOpen);secChanged(d.dataset.sec,d.open);});});
function secChanged(sec,open){if(sec==='wifi')LIVE[open?'add':'delete']('wifi');if(!open)return;if(sec==='robot'){hooks.settings.enter();loadRealsense();}if(sec==='theme')renderThemes();if(sec==='wifi')loadWifi();if(sec==='wbc'){hooks.wbc.enter();syncWbcLive();}}
$('#insp-filter').oninput=e=>{const q=e.target.value.toLowerCase();$$('details.sec').forEach(d=>{d.style.display=!q||d.textContent.toLowerCase().includes(q)?'':'none';});};
function openSec(sec){setSide('insp',true);const d=$(`details.sec[data-sec="${sec}"]`);if(d){d.open=true;d.scrollIntoView({block:'start'});}}

/* ---------- modals ---------- */
let monitorPane=store.get('monitor.pane','state');
const MONITOR_PANES=['state','jetson','topics','services'];
function setMonitorPane(p){monitorPane=p;store.set('monitor.pane',p);$$('#monitor-nav button').forEach(b=>b.classList.toggle('on',b.dataset.p===p));$$('.mpane').forEach(m=>m.classList.toggle('on',m.dataset.p===p));
  MONITOR_PANES.forEach(x=>LIVE.delete(x));if(!$('#monitor').classList.contains('hidden')){LIVE.add(p);if(hooks[p]&&hooks[p].enter)hooks[p].enter();}}
function toggleModal(id,open){const m=$('#'+id),on=open==null?m.classList.contains('hidden'):open;m.classList.toggle('hidden',!on);$(`#toggle-${id}`).classList.toggle('on',on);
  if(id==='monitor'){if(on)setMonitorPane(monitorPane);else MONITOR_PANES.forEach(x=>LIVE.delete(x));}if(id==='help'&&on)hooks.help.enter();}
$('#toggle-monitor').onclick=()=>toggleModal('monitor');$('#toggle-help').onclick=()=>toggleModal('help');
$$('[data-close]').forEach(b=>b.onclick=()=>toggleModal(b.dataset.close,false));
$$('#monitor-nav button').forEach(b=>b.onclick=()=>setMonitorPane(b.dataset.p));
$$('.modal.big').forEach(m=>m.addEventListener('pointerdown',e=>{if(e.target===m)toggleModal(m.id,false);}));
document.addEventListener('keydown',e=>{if(e.key==='Escape')$$('.modal.big').forEach(m=>{if(!m.classList.contains('hidden'))toggleModal(m.id,false);});},true);
showTab=id=>{id=String(id||'');if(!id)return;if(id==='chat')setSide('chat',true);else if(MONITOR_PANES.includes(id)){monitorPane=id;toggleModal('monitor',true);}else if(id==='monitor')toggleModal('monitor',true);else if(id==='help')toggleModal('help',true);
  else if(id==='sort')location.href='/usecases/sort';else if(id==='control')openSec('teleop');else if(id==='mode')loadMode();else if(id==='settings')openSec('robot');else if(id==='wifi'||id==='wbc'||id==='theme')openSec(id);
  else if(id==='exit')$('#exit-btn').click();else if(id==='clear')$('#clear-btn').click();};

/* ---------- views ---------- */
const VIEWS={main:'main',depth:'depth',recognition:'recognition',reach:'reach',lidar2d:'lidar',lidar3d:'lidar'};
let VIEW=null;
function setView(name){if(!VIEWS[name])name='main';VIEW=name;store.set('view',name);$$('#viewnav button').forEach(b=>b.classList.toggle('on',b.dataset.view===name));
  $$('.sview').forEach(s=>s.classList.toggle('on',s.dataset.v===VIEWS[name]));
  stopStreams();['cam:rgb','cam:depth','cam:raw','map','reach'].forEach(k=>LIVE.delete(k));stopReach();
  const cam={main:'rgb',depth:'depth',recognition:'raw'}[name];if(cam)startCam(cam);
  if(name==='reach')startReach();
  if(VIEWS[name]==='lidar'){LIVE.add('map');const three=name==='lidar3d';V.mode=three?'3d':'top';V.tilt=three?0.95:0;if(!three)V.yaw=0;$('#map-hint').textContent=three?'drag pan · Shift or right-drag orbit · wheel zoom':'drag pan · wheel zoom';dirty=true;pollCloud().catch(()=>{});}
  $('#ov').classList.toggle('on',name==='main'||name==='recognition');syncHud();drawOverlay();pollPerception();}
$$('#viewnav button').forEach(b=>b.onclick=()=>setView(b.dataset.view));
function startCam(kind){const[img]=CAMS.find(c=>c[1]===kind);LIVE.add('cam:'+kind);
  if(META.off_robot){img.dataset.mode='snap';snap(img,kind);return;}  /* simulated frames are PNG, which Chromium will not play as a multipart stream */
  img.dataset.mode='stream';img.src=authUrl(`/stream/${kind}`);
  camTimers.push(setTimeout(()=>{if(LIVE.has('cam:'+kind)&&!img.naturalWidth){img.dataset.mode='snap';snap(img,kind);}},4000));}
const renderCameraBase=renderCamera;
renderCamera=j=>{renderCameraBase(j);if(j.error)return;if(!j.ok){$('#cam-raw-ph').textContent=j.message;$('#cam-raw-ph').classList.remove('hidden');}
  if(VIEW!=='main')$('#obs-list').innerHTML='';HUD.cam=j;if(j.params)syncServerOverlays(j.params);renderChips();};
/* reach map (built by the V2 sort pipeline on first use) */
const reachImg=$('#reach-img');
reachImg.onload=()=>$('#reach-ph').classList.add('hidden');
reachImg.onerror=()=>{$('#reach-ph').classList.remove('hidden');};
function startReach(){LIVE.add('reach');$('#reach-ph').classList.remove('hidden');reachImg.src=authUrl('/stream/sort?view=reach');}
function stopReach(){reachImg.removeAttribute('src');}
every('reach',1500,async()=>{try{const s=await api('/api/sort');const r=(s.v2||{}).reach;$('#reach-msg').textContent=r?(r.state==='computing'?`computing ${Math.round(r.progress*100)}%`:r.state==='ready'?`ready · table z ${fmt(r.table_z,2)} m`:r.state+(r.error?': '+r.error:'')):'Reach map';}
  catch(e){$('#reach-ph').textContent=e.message;$('#reach-ph').classList.remove('hidden');$('#reach-msg').textContent='unavailable';}});

/* ---------- overlays on the main view ---------- */
const OVERLAYS=[['pose','SLAM pose',true],['status','Battery and mode',true],['motion','Velocity command',true],['arms','Arm and hand state',true],['attitude','Attitude (IMU)',false],['detections','Recognized objects',false],['aruco','ArUco patterns',true],['cross','Centre crosshair',false],['fps','Frame rate',true]];
const SERVER_OVERLAYS=[['hulls','Obstacle hulls'],['floor_tint','Floor tint']];
const ovState=Object.assign(Object.fromEntries(OVERLAYS.map(o=>[o[0],o[2]])),store.get('overlays',{}));
const HUD={cam:null,state:null,perception:null};
function renderOverlaySwitches(){const root=$('#overlay-list');root.innerHTML='';
  for(const[k,label]of SERVER_OVERLAYS)root.append(h('div',{class:'irow'},h('span',{class:'lbl'},label),h('label',{class:'switch sm'},h('input',{type:'checkbox',id:'ovs-'+k,onchange:e=>camSend(k,e.target.checked)}),h('span'))));
  for(const[k,label]of OVERLAYS)root.append(h('div',{class:'irow'},h('span',{class:'lbl'},label),h('label',{class:'switch sm'},h('input',{type:'checkbox',checked:ovState[k],onchange:e=>{ovState[k]=e.target.checked;store.set('overlays',ovState);syncHud();drawOverlay();pollPerception();}}),h('span'))));}
function syncServerOverlays(p){for(const[k]of SERVER_OVERLAYS){const el=$('#ovs-'+k);if(el&&document.activeElement!==el)el.checked=!!p[k];}}
function imageRect(img,w,hh){const iw=img.naturalWidth||4,ih=img.naturalHeight||3,s=Math.min(w/iw,hh/ih),rw=iw*s,rh=ih*s;return{x:(w-rw)/2,y:(hh-rh)/2,w:rw,h:rh};}
function chip(x,px,py,text,color){x.font='600 12px system-ui';const w=x.measureText(text).width+10;x.fillStyle='rgba(0,0,0,.6)';x.fillRect(px,py,w,18);x.fillStyle=color||'#fff';x.fillText(text,px+5,py+13);return w;}
function drawOverlay(){const c=$('#ov');if(!c.classList.contains('on'))return;const[x,w,hh]=setupCanvas(c);const rec=VIEW==='recognition',r=imageRect(rec?$('#cam-raw'):rgbImg,w,hh);
  const P=HUD.perception||{};const showDets=rec||ovState.detections,showAruco=rec||ovState.aruco;
  if(showDets)for(const d of P.detections||[]){const[a,b,c2,d2]=d.box,bx=r.x+a*r.w,by=r.y+b*r.h,bw=(c2-a)*r.w,bh=(d2-b)*r.h;x.strokeStyle='#4ade80';x.lineWidth=2;x.strokeRect(bx,by,bw,bh);
    chip(x,bx,Math.max(r.y,by-18),`${d.label} ${Math.round(d.score*100)}%${d.distance!=null?` · ${d.distance} m`:''}`,'#4ade80');}
  if(showAruco)for(const m of P.markers||[]){x.strokeStyle='#38bdf8';x.lineWidth=2;let ax=0,ay=0,n=0;for(const q of m.quads){x.beginPath();q.forEach((p,i)=>{const px=r.x+p[0]*r.w,py=r.y+p[1]*r.h;ax+=px;ay+=py;n++;i?x.lineTo(px,py):x.moveTo(px,py);});x.closePath();x.stroke();}
    if(n)chip(x,ax/n,ay/n,`${m.name} · ${m.ids.length}/${m.expected} markers`,'#38bdf8');}
  if(rec)return;
  let y=r.y+8;const line=(t,col)=>{chip(x,r.x+8,y,t,col);y+=21;};
  if(ovState.status){const S=SUMMARY||{};line(`${S.battery==null?'battery —':'battery '+S.battery+'%'} · ${S.off_robot?'simulator':S.dev_mode?'dev mode':'ai_sport'}${modeState&&modeState.fsm_id!=null?' · FSM '+modeState.fsm_id:''}`);}
  if(ovState.pose){const p=SLAM&&SLAM.pose;line(p?`pose ${fmt(p[0])}, ${fmt(p[1])} · ${fmt(p[2]*180/Math.PI,0)}°`:'no SLAM pose');if(SLAM&&SLAM.notice&&SLAM.notice.obstacle_blocked)line('path blocked','#f87171');}
  if(ovState.motion&&ctl.desired){const d=ctl.desired;if(ctl.active)line(`cmd vx ${fmt(d[0])} · vyaw ${fmt(d[2])}`,(d[0]||d[2])?'#fbbf24':'#fff');}
  if(ovState.arms&&ctl.active)line(`hands ${(ctl.hand_mode||'right')} · arms ${ctl.arms_released?'released':'engaged'}`);
  if(ovState.fps&&HUD.cam&&HUD.cam.ok)line(`${HUD.cam.fps} fps`);
  if(ovState.cross){x.strokeStyle='rgba(255,255,255,.7)';x.lineWidth=1;const cx=r.x+r.w/2,cy=r.y+r.h/2;x.beginPath();x.moveTo(cx-14,cy);x.lineTo(cx+14,cy);x.moveTo(cx,cy-14);x.lineTo(cx,cy+14);x.stroke();}
  if(ovState.attitude&&HUD.state&&HUD.state.imu&&HUD.state.imu.rpy){const[ro,pi]=HUD.state.imu.rpy,R=34,cx=r.x+r.w-R-12,cy=r.y+r.h-R-12;x.save();x.beginPath();x.arc(cx,cy,R,0,7);x.fillStyle='rgba(0,0,0,.5)';x.fill();x.clip();x.translate(cx,cy);x.rotate(-ro);x.strokeStyle='#fbbf24';x.lineWidth=2;const off=pi*R*1.6;x.beginPath();x.moveTo(-R,off);x.lineTo(R,off);x.stroke();x.restore();
    x.strokeStyle='#fff';x.lineWidth=1;x.beginPath();x.arc(cx,cy,R,0,7);x.stroke();}}
new ResizeObserver(()=>{markDirty();drawOverlay();}).observe($('#viewbox'));
every('hud',700,async()=>{HUD.state=await api('/api/state');drawOverlay();});
function syncHud(){LIVE[VIEW==='main'&&ovState.attitude?'add':'delete']('hud');}
async function pollPerception(){const want=[];if(VIEW==='recognition')want.push('objects','aruco');if(VIEW==='main'){if(ovState.detections)want.push('objects');if(ovState.aruco)want.push('aruco');}
  LIVE[want.length?'add':'delete']('perception');if(!want.length){HUD.perception=null;renderChips();return;}
  try{HUD.perception=await api('/api/v3/perception?want='+want.join(','));$('#rec-msg').textContent=HUD.perception.message;$('#rec-note').textContent='Recognition: '+HUD.perception.message;}catch(e){$('#rec-msg').textContent=e.message;}
  drawOverlay();renderChips();}
every('perception',400,pollPerception);
function renderChips(){const ol=$('#obs-list');if(VIEW==='recognition'){ol.innerHTML='';const P=HUD.perception||{};for(const d of P.detections||[])ol.append(h('span',{class:'obs'},h('b',{},d.label),`${Math.round(d.score*100)}%${d.distance!=null?` · ${d.distance} m`:''}`));
    for(const m of P.markers||[])ol.append(h('span',{class:'obs',style:'border-color:#38bdf8'},h('b',{},m.name),`${m.ids.length}/${m.expected} markers`));if(!ol.children.length)ol.append(h('span',{class:'muted small'},'Nothing recognized in view.'));}
  else if(VIEW!=='main')ol.innerHTML='';}

/* ---------- quick bar: mode, hands, arms, stop ---------- */
const FSM_OF_MODE=[0,1,3,2,4,500,802,null,null];
const MODE_GROUPS=[['Safe / control',[0,1,8]],['Posture',[2,3,4]],['Movement',[5,6,7]]];
renderModes=()=>{const g=$('#mode-grid');g.innerHTML='';const dev=modeState&&modeState.dev_mode;$('#mode-warn').classList.toggle('hidden',!dev);
  const fsm=modeState&&modeState.fsm_id;
  const active=dev?'Dev mode':fsm===501?'Walk · waist free':fsm===500?'Walk · waist locked':FSM_OF_MODE.indexOf(fsm)>=0?META.modes[FSM_OF_MODE.indexOf(fsm)]:null;
  $('#mode-current').textContent=active||'State unknown';
  MODE_GROUPS.forEach(([label,indices])=>{const group=h('div',{class:'mode-group'});group.append(h('span',{class:'mode-group-label'},label));
    indices.forEach(i=>{if(!META.modes[i])return;const name=META.modes[i],enabled=modeState?modeState.enabled[i]:false;
      const current=(dev&&i===8)||(FSM_OF_MODE[i]!=null&&fsm===FSM_OF_MODE[i])||(i===5&&fsm===501);
      group.append(h('button',{class:'btn sm'+(i<2?' danger':'')+(current?' current':''),disabled:!enabled||modeBusy,title:META.mode_hints[i],onclick:()=>selectMode(i)},name.replace(' (disable ai_sport)','')));});
    g.append(group);});};
loadMode=async()=>{try{modeState=await api('/api/mode');$('#mode-msg').textContent=modeState.message+(modeState.fsm_id!=null?` · FSM id ${modeState.fsm_id} · FSM mode ${modeState.fsm_mode}`:'');}catch(e){$('#mode-msg').textContent=e.message;modeState=null;}renderModes();};
$('#mode-refresh').onclick=loadMode;every('modes',5000,loadMode);
async function sessionSet(on){if(on){const j=await api('/api/control/enter',{});ctlActive=j.active;}else{await api('/api/control/exit',{});ctlActive=false;}syncSession();return ctlActive;}
function syncSession(){$('#session-on').checked=ctlActive;const mocap=SUMMARY.mocap_owners||[];$('#session-note').textContent=mocap.length?`Mocap has the robot: ${mocap.join(', ')}`:ctlActive?'Control session on':'';$('#session-end').classList.toggle('hidden',!ctlActive);
  KBD=$('#kbd-on').checked?(ctlActive?'control':(SUMMARY.wbc_active?'wbc':null)):null;
  const released=ctlActive?ctl.arms_released:(WBC.active?!WBC.armed:SUMMARY.arms_released);$('#q-release').textContent=released?'Engage arms':'Release arms';$('#q-hand').textContent=isInspire()?(INSP_HAND||'both'):((WBC.active?WBC.arm_mode:ctl.hand_mode)||'right');}
$('#session-on').onchange=async e=>{try{await sessionSet(e.target.checked);}catch(err){toast(err.message,'err');e.target.checked=false;}};
$('#kbd-on').onchange=syncSession;$('#session-end').onclick=()=>sessionSet(false).catch(err=>toast(err.message,'err'));
const baseSendKey=sendKey;
sendKey=async key=>{if(isInspire()&&(key==='o'||key==='c'))return inspireMove(key==='o'?'open':'close',INSP_HAND||'both');if(!ctlActive){if(key!=='stop')toast('Turn the control session on first (Inspector → Teleop & IK control).','err');return;}return baseSendKey(key);};
async function quick(action){
  if(isInspire()&&action!=='release'){  // Inspire hands: no control session needed, the hand button picks the side
    if(action==='hand'){const c=['right','left','both'];INSP_HAND=c[(c.indexOf(INSP_HAND||'both')+1)%3];syncSession();return;}
    return inspireMove(action,INSP_HAND||'both');}
  if(action==='release'&&!await confirmDialog($('#q-release').textContent+'?',$('#q-release').textContent.startsWith('Release')?'The arms go limp and drop anything the hand holds.':'The dashboard takes arm authority and holds the current pose.'))return;
  try{if(SUMMARY.wbc_active){const released=!WBC.armed;await wbcAct(...{open:['grip',{percent:0}],close:['grip',{percent:100}],release:[released?'engage':'release',{}],hand:['arm_mode',{}]}[action]);return;}
    if(!ctlActive){await sessionSet(true);toast('Control session started. It stays on until you end it.','ok');}
    await baseSendKey({open:'o',close:'c',release:'r',hand:'m'}[action]);}catch(e){toast(e.message,'err');}}
$$('[data-q]').forEach(b=>b.onclick=()=>quick(b.dataset.q));$('#q-hand').onclick=()=>quick('hand');
/* Inspire RH56 hands: finger forces + open/close over sdk_wrapper.G1 */
var INSP_HAND='both';let inspBusy=false;
function isInspire(){return typeof META!=='undefined'&&META&&META.settings&&META.settings.hand_type==='inspire';}
async function inspireMove(action,hand){
  const dur=+($('#insp-dur')||{}).value||1.5,force=+($('#insp-force')||{}).value||300;
  try{const j=await api('/api/v3/inspire/move',{action,hand,duration_s:dur,force});toast(j.message,j.ok?'ok':'err');}
  catch(e){toast(e.message,'err');}finally{pollInspire();}}
function syncHandsUi(){const insp=isInspire(),tac=$('details.sec[data-sec="tactile"]'),sec=$('details.sec[data-sec="inspire"]');
  if(tac)tac.classList.toggle('hidden',insp);if(sec)sec.classList.toggle('hidden',!insp);
  if(typeof META!=='undefined'&&META&&META.settings)$('#insp-iface').textContent=META.settings.inspire_transport||'serial';
  const wh=$('#wbc-hand-title');if(wh)wh.textContent=insp?'Inspire hand':'Dex3 hand';
  const qh=$('#q-hand');if(qh&&insp&&qh.textContent!==INSP_HAND)syncSession();}
function renderInspire(j){const t=$('#insp-table');t.innerHTML='';const hands=j.hands||{};const sides=['left','right'].filter(s=>hands[s]);
  const ok=sides.filter(s=>hands[s].ok);$('#insp-tag').textContent=sides.length?`${ok.length}/${sides.length} live`:'';
  if(j.message)$('#insp-msg').textContent=j.message;if(!sides.length)return;
  const names=['little','ring','middle','index','thumb','thumb rot'];
  t.append(h('tr',{},h('th',{},''),...names.map(n=>h('th',{},n))));
  for(const s of sides){const d=hands[s];
    if(!d.ok){t.append(h('tr',{},h('th',{},s),h('td',{colspan:6,class:'muted'},d.busy?'moving…':(d.detail||d.error||'no reply'))));continue;}
    const errs=(d.errors||[]).map((e,i)=>e.length?`${names[i]}: ${e.join(', ')}`:'').filter(Boolean);
    t.append(h('tr',{},h('th',{},s+' force'),...d.forces.map(v=>h('td',{class:'mono',style:Math.abs(v)>=300?'color:var(--warn);font-weight:600':''},v))));
    t.append(h('tr',{},h('th',{},s+' angle'),...d.angles.map(v=>h('td',{class:'mono muted'},v))));
    t.append(h('tr',{},h('th',{},s+' °C'),...d.temperatures_c.map(v=>h('td',{class:'mono muted'},v))));
    if(errs.length)t.append(h('tr',{},h('th',{},s+' error'),h('td',{colspan:6,style:'color:var(--err)'},errs.join(' · '))));}}
async function pollInspire(){if(!AUTHED)return;syncHandsUi();if(!isInspire()||inspBusy||!$('details.sec[data-sec="inspire"]').open)return;
  inspBusy=true;try{renderInspire(await api('/api/v3/inspire'));}catch(e){$('#insp-msg').textContent=e.message;}finally{inspBusy=false;}}
setInterval(pollInspire,1000);
$$('[data-insp]').forEach(b=>b.onclick=async()=>{const btns=$$('[data-insp]');btns.forEach(x=>x.disabled=true);
  try{await inspireMove(b.dataset.insp,$('#insp-hand').value);}finally{btns.forEach(x=>x.disabled=false);}});
async function loadRealsense(){try{const j=await api('/api/v3/realsense');$('#rs-status').textContent=j.service+': '+j.state+(j.busy?' (reinitializing…)':'')+(j.helper?'':' · helper not installed');}catch(e){$('#rs-status').textContent=e.message;}}
$('#rs-refresh').onclick=loadRealsense;
$('#rs-reinit').onclick=async()=>{if(!await confirmDialog('Reinitialize RealSense?','real-sense.service is stopped, the camera is re-enumerated on USB and the service is started again. Camera streams drop for about 15 s.','Reinitialize'))return;
  const b=$('#rs-reinit'),o=$('#rs-out');b.disabled=true;o.classList.remove('hidden');o.textContent='Running…';$('#rs-status').textContent='real-sense.service: reinitializing…';
  try{const j=await api('/api/v3/realsense/reinit',{});o.textContent=j.output;toast(j.ok?'RealSense service is running again':'RealSense reinitialization failed',j.ok?'ok':'err');}catch(e){o.textContent=e.message;toast(e.message,'err');}
  b.disabled=false;loadRealsense();};
$('#stop-all').onclick=async()=>{try{const j=await api('/api/v3/stop',{});toast(j.message,j.ok?'ok':'err');}catch(e){toast(e.message,'err');}};
const renderControlBase=renderControl;
renderControl=j=>{renderControlBase(j);syncSession();drawOverlay();$('#kbd-state').innerHTML=j.active?($('#kbd-on').checked?'<span class="dot ok"></span>keyboard on':'<span class="dot ok"></span>session on'):'<span class="dot"></span>off';};
function syncWbcLive(){const need=SUMMARY.wbc_active||$('details.sec[data-sec="wbc"]').open;LIVE[need?'add':'delete']('wbc');syncSession();}
every('*',1600,async()=>{syncWbcLive();const m=$('#toggle-chat');if(!sideOpen('chat')&&SUMMARY.rev!=null&&SUMMARY.rev!==chatRev&&chatRev>=0)m.classList.add('unread');});
window.onAuthLost=()=>{stopStreams();stopReach();};
window.beforeLogout=async()=>{if(ctlActive)await api('/api/control/exit',{}).catch(()=>{});};
window.addEventListener('pagehide',()=>{if(ctlActive)fetch('/api/control/exit',{method:'POST',keepalive:true}).catch(()=>{});});

/* ---------- inspector: Wi-Fi through nmcli ---------- */
let WIFI=null,wifiJobKey='';
const WIFI_DROP='If this browser reaches the robot over Wi-Fi, the page can lose its connection. Use the robot\'s new address if it changes.';
async function wifiAct(body,okText){try{const j=await api('/api/wifi',body);if(okText)toast(okText,'ok');await loadWifi();return j;}catch(e){toast(e.message,'err');}}
async function loadWifi(){let j;try{j=await api('/api/wifi');}catch(e){$('#wifi-status').textContent=e.message;return;}WIFI=j;renderWifi();}
function renderWifi(){const j=WIFI,kv=$('#wifi-status');kv.innerHTML='';$('#wifi-ip').textContent=j.address?j.address.replace(/\/\d+/g,''):'';const row=(a,b)=>kv.append(h('div',{},a),h('div',{class:'mono'},b));
  if(!j.available||!j.iface){kv.append(h('div',{},'status'),h('div',{},j.message||'nmcli is not available.'));}
  else{row('IP address',(j.address||'none').replace(/\/\d+/g,''));row('network',j.connection||'none');row('state',j.state);row('adapter',j.iface);if(j.simulated)row('mode','simulated nmcli');}
  const unmanaged=!!j.unmanaged,hand=$('#wifi-handover');hand.classList.toggle('hidden',!unmanaged);
  if(unmanaged)$('#wifi-handover-text').textContent=(j.supplicant==='active'?`wpa_supplicant@${j.iface} holds the adapter. `:'')+'Handing over stops and disables that service and releases its address, so do this over Ethernet, then connect below.';
  const busy=!!(j.job&&j.job.running),off=!j.iface||unmanaged;
  ['#wifi-scan','#wifi-disconnect'].forEach(id=>$(id).disabled=busy||off);$('#wifi-disconnect').disabled=busy||off||!j.connection;$('#wifi-handover-btn').disabled=busy;
  const radio=$('#wifi-radio');radio.disabled=busy||off;if(document.activeElement!==radio)radio.checked=!!j.radio;
  $('#wifi-form button').disabled=busy||off;
  const saved=new Map((j.saved||[]).map(c=>[c.name,c]));
  const nets=$('#wifi-networks');nets.innerHTML='';if(!(j.networks||[]).length)nets.append(h('div',{class:'muted small'},off?'Hand the adapter over to see networks.':'No networks found. Press Scan.'));
  for(const n of j.networks||[])nets.append(h('div',{class:'li'},h('span',{class:'grow'},h('b',{},n.ssid),n.in_use?h('span',{class:'badge ok',style:'margin-left:6px'},'connected'):null,
      h('div',{class:'muted small'},`${n.signal}% · ${n.security||'open'}${saved.has(n.ssid)?' · saved':''}`)),
    n.in_use?null:h('button',{class:'btn sm',type:'button',disabled:busy,onclick:()=>wifiPick(n,saved.has(n.ssid))},saved.has(n.ssid)||!n.security?'Connect':'Choose')));
  const list=$('#wifi-saved');list.innerHTML='';if(!saved.size)list.append(h('div',{class:'muted small'},'No saved networks.'));
  for(const c of saved.values())list.append(h('div',{class:'li'},h('span',{class:'grow'},c.name),
    h('label',{class:'small muted row',style:'gap:4px;flex-wrap:nowrap',title:'Connect automatically'},'auto',h('input',{type:'checkbox',checked:c.autoconnect,disabled:busy,'aria-label':`Connect automatically to ${c.name}`,onchange:e=>wifiAct({action:'autoconnect',name:c.name,on:e.target.checked})})),
    h('button',{class:'btn sm ghost danger',type:'button',disabled:busy,onclick:async()=>{if(await confirmDialog(`Forget ${c.name}?`,'The saved password is removed. '+(c.name===j.connection?WIFI_DROP:''),'Forget'))wifiAct({action:'forget',name:c.name});}},'Forget')));
  const job=j.job||{};const key=(job.label||'')+(job.running?'r':job.finished||'');if(job.label){$('#wifi-job-title').textContent=`${job.label} · ${job.running?'running…':job.ok?'done':'failed'}`;$('#wifi-out').textContent=job.running?'Working…':(job.output||(job.ok?'Done.':'Failed.'));
    if(key!==wifiJobKey&&wifiJobKey&&!job.running)toast(`${job.label}: ${job.ok?'done':'failed'}`,job.ok?'ok':'err');}wifiJobKey=key;}
async function wifiConnect(ssid,password,hidden){if(!await confirmDialog(`Connect to ${ssid}?`,WIFI_DROP+' If it fails, the robot goes back to its previous network.','Connect'))return;wifiAct({action:'connect',ssid,password,hidden});}
function wifiPick(n,isSaved){if(isSaved||!n.security){wifiConnect(n.ssid,'',false);return;}$('#wifi-ssid').value=n.ssid;$('#wifi-pass').value='';$('#wifi-pass').focus();}
$('#wifi-form').addEventListener('submit',e=>{e.preventDefault();const ssid=$('#wifi-ssid').value,password=$('#wifi-pass').value,hidden=$('#wifi-hidden').checked;$('#wifi-pass').value='';if(ssid.trim())wifiConnect(ssid,password,hidden);});
$('#wifi-scan').onclick=()=>wifiAct({action:'scan'},'Scanning. The list updates in a few seconds.');
$('#wifi-disconnect').onclick=async()=>{if(await confirmDialog('Disconnect Wi-Fi?',WIFI_DROP,'Disconnect'))wifiAct({action:'disconnect'});};
$('#wifi-radio').onchange=async e=>{const on=e.target.checked;if(!on&&!await confirmDialog('Turn the Wi-Fi radio off?',WIFI_DROP,'Turn off')){e.target.checked=true;return;}wifiAct({action:'radio',on});};
$('#wifi-handover-btn').onclick=async()=>{if(await confirmDialog('Hand Wi-Fi over to NetworkManager?','This stops and disables the old wpa_supplicant service and releases its address. Wi-Fi drops until you connect again, so do this over Ethernet.','Hand over'))wifiAct({action:'handover'});};
every('wifi',3000,loadWifi);

/* ---------- inspector: agent access, objects, patterns ---------- */
let V3CFG=null;
function renderAgentTools(){const root=$('#agent-tools');root.innerHTML='';const tools=V3CFG.agent_tools||[];
  if(!tools.length){root.append(h('div',{class:'muted small'},'This agent has no switchable tools (no robot or language model connected).'));$('#agent-tag').textContent='';return;}
  $('#agent-tag').textContent=`${tools.filter(t=>t.enabled).length}/${tools.length} on`;
  for(const t of tools)root.append(h('div',{class:'irow',title:t.description},h('span',{class:'lbl'},t.name.replace(/_/g,' '),h('small',{},t.tier==='confirm'?'asks you to confirm':'runs without asking')),
    h('label',{class:'switch sm'},h('input',{type:'checkbox',checked:t.enabled,'aria-label':t.name,onchange:async e=>{try{V3CFG.agent_tools=(await api('/api/v3/agent-tool',{name:t.name,enabled:e.target.checked})).agent_tools;renderAgentTools();}catch(err){toast(err.message,'err');e.target.checked=!e.target.checked;}}}),h('span'))));}
async function saveObjects(){try{V3CFG.objects=(await api('/api/v3/objects',{objects:V3CFG.objects})).objects;}catch(e){toast(e.message,'err');}renderObjects();}
function renderObjects(){const root=$('#obj-list');root.innerHTML='';$('#obj-tag').textContent=`${V3CFG.objects.filter(o=>o.enabled).length}/${V3CFG.objects.length} on`;
  V3CFG.objects.forEach((o,i)=>root.append(h('div',{class:'irow'},h('span',{class:'lbl'},o.name,o.prompt!==o.name?h('small',{},'prompt: '+o.prompt):null,o.core?h('small',{},'built in'):null),
    h('span',{class:'row',style:'gap:6px;flex-wrap:nowrap'},o.core?null:h('button',{class:'btn sm ghost',title:'Remove '+o.name,type:'button',onclick:()=>{V3CFG.objects.splice(i,1);saveObjects();}},'Remove'),
      h('label',{class:'switch sm'},h('input',{type:'checkbox',checked:o.enabled,'aria-label':o.name,onchange:e=>{o.enabled=e.target.checked;saveObjects();}}),h('span'))))));}
$('#obj-add').addEventListener('submit',e=>{e.preventDefault();const name=$('#obj-name').value.trim().toLowerCase();if(!name)return;if(V3CFG.objects.some(o=>o.name===name)){toast(name+' is already listed','err');return;}$('#obj-name').value='';V3CFG.objects.push({name,prompt:name,enabled:true,core:false});saveObjects();});
const PATTERN_ROWS=[['enabled','On','check'],['name','Name','text'],['dict','Dictionary','dict'],['first_id','First ID','int'],['rows','Rows','int'],['cols','Columns','int'],['marker_mm','Marker mm','num'],['gap_mm','Gap mm','num']];
let patternTimer=null;
function savePatterns(){clearTimeout(patternTimer);patternTimer=setTimeout(async()=>{try{V3CFG.patterns=(await api('/api/v3/patterns',{patterns:V3CFG.patterns})).patterns;$('#aruco-tag').textContent=`${V3CFG.patterns.filter(p=>p.enabled).length}/${V3CFG.patterns.length} on`;}catch(e){toast(e.message,'err');}},350);}
function renderPatterns(){const t=$('#aruco-table');t.innerHTML='';$('#aruco-tag').textContent=`${V3CFG.patterns.filter(p=>p.enabled).length}/${V3CFG.patterns.length} on`;
  if(!V3CFG.patterns.length){t.append(h('tr',{},h('td',{class:'muted'},'No patterns. Add one below.')));return;}
  for(const[key,label,kind]of PATTERN_ROWS){const tr=h('tr',{},h('th',{scope:'row'},label));
    V3CFG.patterns.forEach(p=>{let el;const change=v=>{p[key]=v;savePatterns();};
      if(kind==='check')el=h('input',{type:'checkbox',checked:p[key],'aria-label':`${p.name} ${label}`,onchange:e=>change(e.target.checked)});
      else if(kind==='dict')el=h('select',{'aria-label':`${p.name} ${label}`,onchange:e=>change(e.target.value)},V3CFG.dictionaries.map(d=>h('option',{value:d,selected:d===p[key]},d.replace('DICT_',''))));
      else el=h('input',{type:kind==='text'?'text':'number',min:kind==='text'?null:0,step:kind==='int'?1:(kind==='num'?0.5:null),value:p[key],'aria-label':`${p.name} ${label}`,onchange:e=>change(kind==='text'?e.target.value:+e.target.value)});
      tr.append(h('td',{},el));});t.append(tr);}
  const del=h('tr',{},h('th',{scope:'row'},''));V3CFG.patterns.forEach((p,i)=>del.append(h('td',{},h('button',{class:'btn sm ghost danger',type:'button',title:'Remove '+p.name,onclick:()=>{V3CFG.patterns.splice(i,1);savePatterns();renderPatterns();}},'Remove'))));t.append(del);}
$('#aruco-add').onclick=()=>{V3CFG.patterns.push({name:`Pattern ${V3CFG.patterns.length+1}`,dict:'DICT_4X4_50',first_id:0,marker_mm:30,rows:4,cols:3,gap_mm:6,enabled:true});savePatterns();renderPatterns();};

/* ---------- start ---------- */
function startApp(){applyTheme(META.theme);$('#mode-grid').textContent='';renderModes();renderOverlaySwitches();
  // Keep the dashboard chatbot visible after updates even if an old browser
  // preference had left the sidebar collapsed. The Chat button can still hide it.
  setSide('chat',true);setSide('insp',store.get('insp.open',window.innerWidth>900));
  LIVE.add('control');LIVE.add('modes');setView(store.get('view','main'));setMonitorPane(monitorPane);loadMode();
  api('/api/v3/config').then(c=>{V3CFG=c;renderAgentTools();renderObjects();renderPatterns();}).catch(e=>toast(e.message,'err'));
  $$('details.sec').forEach(d=>{if(d.open)secChanged(d.dataset.sec,true);});}
bootAuth();
"""


# ---------------------------------------------------------------------------
# Off-robot: the simulated scene also feeds recognition and ArUco
# ---------------------------------------------------------------------------

def _sim_camera(robot: Any) -> Any:
    sim = base.g1_dashboard_sim

    class SimCameraV3(sim.SimCamera):
        """Honours the hull switch; reports the scene's objects as detections."""

        LABELS = {0: "desk", 1: "box", 3: "shelf", 4: "chair", 5: "human"}
        _hulls = True

        def _render(self, rx: float, ry: float, ryaw: float, params: dict[str, Any]) -> dict[str, Any]:
            self._hulls = bool(params.get("hulls", True))
            return super()._render(rx, ry, ryaw, params)

        def _polyline(self, buf: Any, hull: Any, color: Any, thick: bool) -> None:
            if self._hulls:
                super()._polyline(buf, hull, color, thick)

        def _project(self, points: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
            r = self.robot
            cy, sy, cp, sp = math.cos(r.yaw), math.sin(r.yaw), math.cos(self.PITCH), math.sin(self.PITCH)
            ox, oy, oz = r.x + 0.08 * cy, r.y + 0.08 * sy, 1.25
            forward, right, down = (cp * cy, cp * sy, -sp), (sy, -cy, 0.0), (-sp * cy, -sp * sy, -cp)
            out = []
            for px, py, pz in points:
                v = (px - ox, py - oy, pz - oz)
                z = sum(a * b for a, b in zip(v, forward))
                if z < 0.1:
                    continue
                out.append(((self.CX + self.FX * sum(a * b for a, b in zip(v, right)) / z) / self.W,
                            (self.CY + self.FY * sum(a * b for a, b in zip(v, down)) / z) / self.H, z))
            return out

        def perceive(self, objects: set[str], patterns: list[dict[str, Any]]) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
            detections = []
            for index, label in self.LABELS.items():
                if label not in objects or index >= len(sim.BOXES):
                    continue
                cx, cy, w, d, height, _rgb = sim.BOXES[index]
                corners = [(cx + a * w / 2, cy + b * d / 2, z) for a in (-1, 1) for b in (-1, 1) for z in (0.0, height)]
                projected = self._project(corners)
                if len(projected) < 8:
                    continue
                us, vs = [p[0] for p in projected], [p[1] for p in projected]
                box = [max(0.0, min(us)), max(0.0, min(vs)), min(1.0, max(us)), min(1.0, max(vs))]
                if box[2] <= box[0] or box[3] <= box[1]:
                    continue
                distance = sorted(p[2] for p in projected)[4]
                if distance < 6.0:
                    detections.append({"label": label, "score": 0.9, "box": [round(v, 4) for v in box], "distance": round(distance, 2)})
            markers = []
            for pattern, (cx, cy, z) in zip(patterns, ((3.0, 1.0, 0.76), (5.5, -1.5, 0.51))):
                quad = self._project([(cx - 0.12, cy - 0.12, z), (cx + 0.12, cy - 0.12, z), (cx + 0.12, cy + 0.12, z), (cx - 0.12, cy + 0.12, z)])
                if len(quad) == 4 and all(0.0 <= p[0] <= 1.0 and 0.0 <= p[1] <= 1.0 for p in quad):
                    markers.append({"name": pattern["name"], "dict": pattern["dict"], "ids": list(range(pattern["first_id"], pattern["first_id"] + pattern["rows"] * pattern["cols"])),
                                    "expected": pattern["rows"] * pattern["cols"], "quads": [[[round(p[0], 4), round(p[1], 4)] for p in quad]]})
            return detections, markers

    return SimCameraV3(robot)


def _main_off_robot(args: argparse.Namespace) -> int:
    temp = Path(tempfile.gettempdir())
    sim_settings = temp / "g1_dashboard_off_robot_settings.json"
    if not sim_settings.exists() and base.g1_cli.SETTINGS_PATH.exists():
        shutil.copyfile(base.g1_cli.SETTINGS_PATH, sim_settings)
    base.g1_cli.SETTINGS_PATH = sim_settings
    sim = base.g1_dashboard_sim
    sim.BOXES.append((4.4, -1.4, 0.45, 0.3, 1.75, (60, 170, 120)))  # a standing person, for the recognition view
    robot = sim.SimRobot()
    dash = DashboardV3(robot, sim.SimAgent(robot), offline=False, args=args, store_path=temp / "g1_dashboard_v3_off_robot.json")
    dash.vision.sim = _sim_camera(robot)
    dash.perception.sim = dash.vision.sim
    dash.slam.points_path = temp / "g1_dashboard_off_robot_points.json"
    dash.sort = SortSessionV3(dash, args)
    v2._install_chat(dash, v2._sim_chat_agent(dash, robot))
    dash.guard_agent()
    dash.say("system", "Off-robot simulator (V3): robot, SLAM, camera, recognition, agent and the sort scene are simulated. "
                       "The recognition results are the simulator's ground truth, not a detector.")
    return _serve(dash, args, robot)


def _serve(dash: DashboardV3, args: argparse.Namespace, robot: Any) -> int:
    # kill or systemd must also stop the programs, or SONIC would be left with no way to reach it.
    def stop_serving(_signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_serving)
    signal.signal(signal.SIGINT, stop_serving)
    try:
        return base._serve(dash, args, robot)
    finally:
        dash.mocap.close()  # Ctrl-C of the dashboard: running programs leave through their own stop path


def _install() -> None:
    base.PAGE, HandlerV3.pages = build_pages(v2.build_page(base.PAGE))
    base.VisionView = VisionViewV3
    base.Handler = HandlerV3
    base.ROUTES.update(V3_ROUTES)
    user = os.environ.get("G1_DASHBOARD_USER", "admin").strip() or "admin"
    password = os.environ.get("G1_DASHBOARD_PASSWORD", "")
    if not password:
        password = secrets.token_urlsafe(9)
        print(f"Dashboard login: {user} / {password}  (set G1_DASHBOARD_PASSWORD to choose your own)", flush=True)
    HandlerV3.auth = Auth(user, password)


def main() -> int:
    args = base.parse_args()
    _install()
    if args.off_robot:
        return _main_off_robot(args)
    import g1_agent

    try:
        robot = None if args.offline else base.sdk_wrapper.G1(iface=args.iface, domain_id=args.domain_id)
        host = None if robot is None else g1_agent.AgentHost(robot, args.rgbd)
        agent = g1_agent.build_agent(args, robot, host)
    except Exception as exc:
        print(f"Could not start g1_dashboard_v3: {exc}", file=sys.stderr)
        return 2
    dash = DashboardV3(robot, agent, offline=args.offline, args=args, store_path=base.HERE / "g1_dashboard_v3_settings.json")
    dash.sort = SortSessionV3(dash, args)
    if host is not None:
        host.bind(arm_conflict=lambda: dash.arm_conflict("agent"), grasp_pipeline=dash.sort.pipeline)
        v2._install_chat(dash, g1_agent.build_chat_agent(
            agent, robot, sorter=dash.sort.get, built_sorter=lambda: dash.sort.sorter,
            conflict=lambda: dash.arm_conflict("agent"), notify=dash.chat_report))
        dash.guard_agent()
    return _serve(dash, args, robot)


if __name__ == "__main__":
    raise SystemExit(main())
