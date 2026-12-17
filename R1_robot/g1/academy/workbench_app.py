#!/usr/bin/env python3
"""Workbench grasp app: a small web app for upper-body work at a desk on the G1.

Only what a desk task needs, not the whole dashboard:

  * upper body: workbench pose (../WBC/ik_pose_cli_v3.py "workbench"), the other
    saved poses, engage / release, joint jog, save the current pose
  * IK: palm jog (x, y, z, roll, pitch, yaw) and go-to-point, per hand
  * hands: open / close / grip (Inspire RH56 or Dex3)
  * recognition: anything standing on the desk (depth, no keyword), keyword
    detection (YOLO-World), "what do you see?" (vision-language model)
  * grasp from above (topdown_grasp.py): from the workbench pose, plan the best
    approach (hand, finger direction, tilt), open, approach above, descend,
    close, lift, back to the workbench; put it back where it was
  * AI control: an instruction in English or German -> a short action plan
    (Codex / OpenAI / Ollama via ef_unitree_lib.llm, local keyword fallback),
    shown first and executed on a click (or right away when "auto" is on)

Run from academy/ (stop the dashboard service first: both would drive the arms):

    python3 workbench_app.py --sim                  # simulated robot + desk: try everything safely
    python3 workbench_app.py                        # robot (eth0); http://<robot>:8790
    WORKBENCH_APP_PASSWORD=... python3 workbench_app.py

Options: --port, --iface, --hand auto|inspire|dex3, --hand-iface serial|modbus,
--chat-model, --vision-model, --detector, --allow-dashboard.

Safety: the robot starts with the arms NOT engaged by this app; the first
motion takes the arms over at their current pose.  Every motion is speed
limited and the STOP button (or Esc in the page) stops arm motions at once
(the arms hold where they are).  STOP is a software stop, not an E-stop.
A grasp can run in step mode: every phase waits for "Continue".
"""
from __future__ import annotations

import argparse
import base64
import fcntl
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import traceback
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
from urllib.parse import urlparse

import numpy as np

HERE = Path(__file__).resolve().parent
G1_DIR = HERE.parent
for _p in (HERE, G1_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import topdown_grasp as tg  # noqa: E402
from topdown_grasp import ARM_JOINTS, UPPER_BODY_JOINTS, WAIST_JOINTS  # noqa: E402

PAGE = HERE / "workbench_app.html"
SETTINGS_PATH = HERE / "workbench_app_settings.json"
ARM_LOCK_FILE = "/tmp/ik_pose_cli_v3_rt_arm_sdk.lock"   # shared with ../WBC/ik_pose_cli_v3.py
JOINT_NAMES = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
WAIST_NAMES = {12: "waist_yaw", 13: "waist_roll", 14: "waist_pitch"}
INSPIRE_OPEN = [1000, 1000, 1000, 1000, 1000, 0]
INSPIRE_CLOSE = [0, 0, 0, 0, 0, 1000]

# Head camera (ef_unitree_lib.sensors defaults)
CAMERA_K_640 = {"fx": 604.2, "fy": 605.1, "cx": 324.7, "cy": 242.9}


class Stopped(Exception):
    """The operator pressed STOP."""


# ===========================================================================
# hardware: real robot
# ===========================================================================

class RealHardware:
    kind = "robot"

    def __init__(self, args: argparse.Namespace) -> None:
        import sdk_wrapper
        from ef_unitree_lib.hands import make_hand
        from ef_unitree_lib.sensors import RGBD

        self.sdk = sdk_wrapper
        self.robot = sdk_wrapper.G1(args.iface, domain_id=args.domain_id)
        self.hands = {s: make_hand(args.hand, self.robot, s, _NoArm(), args.hand_iface) for s in ("left", "right")}
        self.camera = RGBD(args.rgbd_endpoint)
        self.waist_kp = {j: 480.0 for j in WAIST_JOINTS}
        self.waist_kd = {j: 12.0 for j in WAIST_JOINTS}

    def read_pose(self) -> Dict[int, float]:
        return self.robot._upper_body_pose()

    def write(self, frame: Dict[int, float], kp: float = 30.0, kd: float = 1.5) -> None:
        target = {j: self.robot._clamp_joint_target(j, q) for j, q in frame.items()}
        self.robot._arm_sdk_client().write(target, weight=1.0, kp=kp, kd=kd, waist_kp=self.waist_kp, waist_kd=self.waist_kd)

    def engage(self) -> None:
        self.robot.engage_arms(duration_s=1.0)

    def release(self) -> None:
        self.robot.release_arms(duration_s=3.0)

    def frame(self, timeout: float = 1.0):
        return self.camera.data(timeout=timeout)

    def say(self, text: str) -> None:
        self.robot.say(text, language="DE" if re.search(r"[äöüß]|\b(ich|der|die|das|und)\b", text, re.I) else "EN")


class _NoArm:
    """ef_unitree_lib hands want an arm; this app moves the arms itself."""


# ===========================================================================
# hardware: simulator (desk, objects, hands, camera)
# ===========================================================================

@dataclass
class SimObject:
    name: str
    center: List[float]                  # x, y of the footprint centre; bottom on the desk
    size: List[float]                    # length (along yaw), width, height
    yaw: float = 0.0
    color: Tuple[int, int, int] = (40, 40, 200)   # BGR
    held_by: Optional[str] = None
    hold_offset: Optional[np.ndarray] = None       # object centre in the palm frame while held


class SimHand:
    def __init__(self, sim: "SimHardware", side: str) -> None:
        self.sim, self.side, self.kind = sim, side, "inspire"
        self.angles = list(INSPIRE_OPEN)
        self.joint_names = ["little", "ring", "middle", "index", "thumb_bend", "thumb_rotation"]

    def _move(self, target: Sequence[float], duration_s: float = 1.0) -> Dict[str, Any]:
        start = list(self.angles)
        blocked = None
        if all(t <= s for t, s in zip(target[:4], start[:4])):   # closing: does it close on an object?
            blocked = self.sim.object_in_hand(self.side)
        steps = 10
        for i in range(1, steps + 1):
            a = i / steps
            self.angles = [s + (t - s) * a for s, t in zip(start, target)]
            if blocked is not None and a >= 0.55:
                self.angles = [max(v, 420) if k < 5 else v for k, v in enumerate(self.angles)]
            time.sleep(duration_s / steps)
        if blocked is not None:
            self.sim.attach(blocked, self.side)
        elif any(t > s for t, s in zip(target[:4], start[:4])):
            self.sim.detach(self.side)
        return {"hand": self.side, "ok": True, "target": list(target)}

    def open(self, duration_s: float = 1.0, **_: Any) -> Dict[str, Any]:
        return self._move(INSPIRE_OPEN, duration_s)

    def close(self, duration_s: float = 1.0, **_: Any) -> Dict[str, Any]:
        return self._move(INSPIRE_CLOSE, duration_s)

    def grip(self, percent: float, duration_s: float = 1.0, **_: Any) -> Dict[str, Any]:
        a = min(1.0, max(0.0, percent / 100.0))
        return self._move([o + (c - o) * a for o, c in zip(INSPIRE_OPEN, INSPIRE_CLOSE)], duration_s)

    def pose(self, targets: Sequence[float], duration_s: float = 1.0, **_: Any) -> Dict[str, Any]:
        return self._move(list(targets), duration_s)

    def state(self) -> Dict[str, Any]:
        held = any(o.held_by == self.side for o in self.sim.objects)
        forces = [350 if held and k < 5 else 0 for k in range(6)]
        return {"ok": True, "fingers": self.joint_names, "angles": [int(v) for v in self.angles], "forces": forces,
                "positions": dict(zip(self.joint_names, [int(v) for v in self.angles]))}


class SimHardware:
    kind = "sim"

    def __init__(self) -> None:
        from ef_unitree_lib.sensors import CAMERA_EXTRINSIC, make_transform
        self.lock = threading.RLock()
        poses = tg.load_wbc_poses()
        start = poses.get("stable hold") or poses.get(tg.WORKBENCH_POSE) or {}
        self.pose = {j: float(start.get(j, 0.0)) for j in UPPER_BODY_JOINTS}
        self.hands = {s: SimHand(self, s) for s in ("left", "right")}
        self.table_z = 0.02
        self.objects = [SimObject("red box", [0.26, -0.14], [0.11, 0.05, 0.06], math.radians(25), (40, 40, 200)),
                        SimObject("green cup", [0.24, 0.13], [0.06, 0.06, 0.08], 0.0, (60, 170, 60)),
                        SimObject("blue block", [0.50, 0.02], [0.07, 0.04, 0.04], math.radians(-30), (190, 110, 30))]
        e = CAMERA_EXTRINSIC
        self.T_torso_camera = make_transform((e["x"], e["y"], e["z"]), (e["roll"], e["pitch"], e["yaw"]))
        self.W, self.H = 640, 480
        self.K = dict(CAMERA_K_640)
        v, u = np.mgrid[0:self.H, 0:self.W].astype(np.float64)
        dc = np.stack([(u - self.K["cx"]) / self.K["fx"], (v - self.K["cy"]) / self.K["fy"], np.ones_like(u)], -1).reshape(-1, 3)
        self.ray_dirs = dc @ self.T_torso_camera[:3, :3].T          # torso frame, depth-scaled (t == depth)
        self.ray_origin = self.T_torso_camera[:3, 3].copy()

    # -- robot interface -----------------------------------------------------------
    def read_pose(self) -> Dict[int, float]:
        with self.lock:
            return dict(self.pose)

    def write(self, frame: Dict[int, float], kp: float = 30.0, kd: float = 1.5) -> None:
        with self.lock:
            for j, q in frame.items():
                if j in ARM_JOINTS["left"] or j in ARM_JOINTS["right"]:
                    side = "left" if j in ARM_JOINTS["left"] else "right"
                    lo, hi = tg.JOINT_LIMITS[side][ARM_JOINTS[side].index(j)]
                    q = min(max(q, lo), hi)
                self.pose[j] = float(q)
            self._carry()

    def engage(self) -> None:
        time.sleep(0.3)

    def release(self) -> None:
        time.sleep(0.5)
        with self.lock:
            for j in ARM_JOINTS["left"] + ARM_JOINTS["right"]:
                self.pose[j] = 0.0
            self.pose[ARM_JOINTS["left"][3]] = self.pose[ARM_JOINTS["right"][3]] = 1.2
            self._carry()

    def say(self, text: str) -> None:
        print(f"[sim say] {text}")

    # -- objects in the hand ------------------------------------------------------------
    def palm_T(self, side: str) -> np.ndarray:
        return tg.fk_T(side, tg.arm_q(self.pose, side))

    def object_in_hand(self, side: str) -> Optional[SimObject]:
        """The object between the fingers of a palm-down hand, if any."""
        T = self.palm_T(side)
        palm = T[:3, 3]
        fwd = np.array([T[0, 0], T[1, 0], 0.0])
        fwd /= max(1e-9, np.linalg.norm(fwd))
        for o in self.objects:
            if o.held_by:
                continue
            top = self.table_z + o.size[2]
            d = np.array([o.center[0], o.center[1]]) - palm[:2]
            along, across = float(d @ fwd[:2]), float(d @ np.array([-fwd[1], fwd[0]]))
            if -0.02 <= along <= 0.10 and abs(across) <= 0.045 and -0.02 <= palm[2] - top <= 0.05:
                return o
        return None

    def attach(self, o: SimObject, side: str) -> None:
        with self.lock:
            T = self.palm_T(side)
            c = np.array([o.center[0], o.center[1], self.table_z + o.size[2] / 2])
            o.held_by, o.hold_offset = side, np.linalg.inv(T) @ np.append(c, 1.0)
            o.yaw0, o.palm_yaw0 = o.yaw, tg.finger_yaw(T[:3, :3])

    def detach(self, side: str) -> None:
        with self.lock:
            for o in self.objects:
                if o.held_by == side:
                    o.held_by = None
                    o.hold_offset = None

    def _carry(self) -> None:
        for o in self.objects:
            if o.held_by:
                T = self.palm_T(o.held_by)
                c = (T @ o.hold_offset)[:3]
                o.center = [float(c[0]), float(c[1])]
                o.lift = float(c[2] - o.size[2] / 2 - self.table_z)
                o.yaw = o.yaw0 + tg.finger_yaw(T[:3, :3]) - o.palm_yaw0
            else:
                o.lift = 0.0

    # -- camera ---------------------------------------------------------------------------
    def frame(self, timeout: float = 1.0):
        from ef_unitree_lib.sensors import RGBDFrame
        import cv2
        with self.lock:
            pose = dict(self.pose)
            objects = [(o, list(o.center), o.yaw, getattr(o, "lift", 0.0)) for o in self.objects]
        D, o = self.ray_dirs, self.ray_origin
        n = D.shape[0]
        depth = np.full(n, np.inf)
        color = np.zeros((n, 3))
        # background wall / floor
        color[:] = (90, 90, 95)
        # desk
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (self.table_z - o[2]) / D[:, 2]
        p = o + D * t[:, None]
        hit = (t > 0) & (p[:, 0] > 0.05) & (p[:, 0] < 0.90) & (np.abs(p[:, 1]) < 0.70)
        depth[hit] = t[hit]
        checker = ((np.floor(p[:, 0] / 0.1) + np.floor(p[:, 1] / 0.1)) % 2 == 0)
        color[hit] = np.where(checker[hit, None], (110, 150, 190), (100, 140, 180))
        # boxes
        for obj, c, yaw, lift in objects:
            L, W, Hh = obj.size
            z0 = self.table_z + lift
            cy, sy = math.cos(-yaw), math.sin(-yaw)
            ol = np.array([(o[0] - c[0]) * cy - (o[1] - c[1]) * sy, (o[0] - c[0]) * sy + (o[1] - c[1]) * cy, o[2] - z0 - Hh / 2])
            dl = np.column_stack([D[:, 0] * cy - D[:, 1] * sy, D[:, 0] * sy + D[:, 1] * cy, D[:, 2]])
            half = np.array([L / 2, W / 2, Hh / 2])
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (-half - ol) / dl
                t2 = (half - ol) / dl
            tmin = np.nanmax(np.minimum(t1, t2), axis=1)
            tmax = np.nanmin(np.maximum(t1, t2), axis=1)
            hb = (tmax >= tmin) & (tmin > 0) & (tmin < depth)
            depth[hb] = tmin[hb]
            face = np.argmax(np.isclose(np.minimum(t1, t2)[hb], tmin[hb][:, None]), axis=1)
            shade = np.array([0.75, 0.9, 1.15])[face]
            color[hb] = np.clip(np.array(obj.color)[None, :] * shade[:, None], 0, 255)
        # hands (spheres on palm and fingers so the motion is visible)
        for side in ("left", "right"):
            T = tg.fk_T(side, tg.arm_q(pose, side))
            for k, r in ((0.0, 0.045), (0.06, 0.03), (0.11, 0.022)):
                cpos = T[:3, 3] + T[:3, 0] * k
                oc = o - cpos
                a = np.einsum("ij,ij->i", D, D)
                b = 2 * D @ oc
                cc = oc @ oc - r * r
                disc = b * b - 4 * a * cc
                ok = disc > 0
                ts = np.full(n, np.inf)
                ts[ok] = (-b[ok] - np.sqrt(disc[ok])) / (2 * a[ok])
                hs = (ts > 0) & (ts < depth)
                depth[hs] = ts[hs]
                color[hs] = (200, 200, 200) if side == "left" else (170, 170, 220)
        depth = depth.reshape(self.H, self.W)
        depth[~np.isfinite(depth)] = 0.0
        rgb = color.reshape(self.H, self.W, 3).astype(np.uint8)
        noise = np.random.default_rng().normal(0, 0.002, depth.shape)
        depth = np.where(depth > 0, depth + noise, 0).astype(np.float32)
        ok, jpg = cv2.imencode(".jpg", rgb)
        time.sleep(0.05)
        return RGBDFrame(rgb=rgb, depth=depth, stamp=time.time(), K=dict(self.K), T_torso_camera=self.T_torso_camera,
                         jpeg=jpg.tobytes())

    def detect(self, rgb: np.ndarray, words: Sequence[str]) -> List[Dict[str, Any]]:
        """Stand-in for YOLO-World: boxes of the scene objects whose name matches a keyword."""
        out = []
        for o in self.objects:
            name = o.name.lower()
            if not any(set(w.lower().split()) & set(name.split()) for w in words if w.strip()):
                continue
            L, W, Hh = o.size
            z0 = self.table_z + getattr(o, "lift", 0.0)
            c, s = math.cos(o.yaw), math.sin(o.yaw)
            corners = []
            for dx in (-L / 2, L / 2):
                for dy in (-W / 2, W / 2):
                    for z in (z0, z0 + Hh):
                        corners.append([o.center[0] + dx * c - dy * s, o.center[1] + dx * s + dy * c, z])
            uv = tg.project_points(np.array(corners), self.K, self.T_torso_camera)
            if np.isnan(uv).any():
                continue
            label = next((w for w in words if set(w.lower().split()) & set(name.split())), o.name)
            out.append({"label": label, "score": 0.8, "box": [float(uv[:, 0].min()), float(uv[:, 1].min()),
                                                              float(uv[:, 0].max()), float(uv[:, 1].max())]})
        return out


# ===========================================================================
# motion: one streaming executor for every arm motion (stoppable, speed limited)
# ===========================================================================

def _smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class Motion:
    RATE_HZ = 50.0

    def __init__(self, hw: Any, log: Callable[[str], None]) -> None:
        self.hw, self.log = hw, log
        self.engaged = False
        self.cmd: Optional[Dict[int, float]] = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()

    def measured(self) -> Dict[int, float]:
        return self.hw.read_pose()

    def engage(self) -> None:
        if not self.engaged:
            self.log("taking over the arms at their current pose")
            self.hw.engage()
            self.cmd = self.measured()
            self.engaged = True

    def release(self) -> None:
        self.log("releasing the arms to the robot's own controller (they move to its default)")
        self.hw.release()
        self.engaged, self.cmd = False, None

    def base(self) -> Dict[int, float]:
        """Where the next motion starts: the last command (no sag drift), unless the arm was moved elsewhere."""
        meas = self.measured()
        if self.cmd is None or max(abs(meas[j] - self.cmd[j]) for j in UPPER_BODY_JOINTS) > 0.30:
            self.cmd = dict(meas)
        return dict(self.cmd)

    def follow(self, frames: Sequence[Dict[int, float]], speed: float = 0.5) -> None:
        """Stream the upper body through `frames` (full or partial joint dicts) at <= speed rad/s."""
        with self.lock:
            self.engage()
            start = self.base()
            pts = [start]
            for f in frames:
                nxt = dict(pts[-1])
                nxt.update({int(j): float(q) for j, q in f.items()})
                pts.append(nxt)
            keys = list(start)
            arr = np.array([[p[j] for j in keys] for p in pts])
            seg = np.max(np.abs(np.diff(arr, axis=0)), axis=1)
            total = float(seg.sum())
            if total < 1e-4:
                return
            duration = max(0.4, 1.5 * total / max(0.05, speed))
            n = max(2, int(duration * self.RATE_HZ))
            cum = np.concatenate([[0.0], np.cumsum(seg)])
            t0 = time.monotonic()
            for k in range(1, n + 1):
                if self.stop_event.is_set():
                    raise Stopped()
                s = _smoothstep(k / n) * total
                i = int(min(len(seg) - 1, np.searchsorted(cum, s, side="right") - 1))
                a = 0.0 if seg[i] < 1e-9 else (s - cum[i]) / seg[i]
                q = arr[i] + (arr[i + 1] - arr[i]) * min(1.0, max(0.0, a))
                frame = {j: float(v) for j, v in zip(keys, q)}
                self.hw.write(frame)
                self.cmd = frame
                delay = t0 + k / self.RATE_HZ - time.monotonic()
                if delay > 0:
                    time.sleep(delay)

    def arm_frames(self, side: str, qs: Sequence[np.ndarray]) -> List[Dict[int, float]]:
        return [{j: float(v) for j, v in zip(ARM_JOINTS[side], q)} for q in qs]

    def palm_T(self, side: str, commanded: bool = True) -> np.ndarray:
        pose = self.base() if commanded else self.measured()
        return tg.fk_T(side, tg.arm_q(pose, side))


# ===========================================================================
# the app
# ===========================================================================

@dataclass
class Task:
    name: str
    thread: Optional[threading.Thread] = None
    phase: str = ""
    started: float = field(default_factory=time.time)
    result: Any = None
    error: str = ""
    done: bool = False
    waiting: str = ""          # step mode: the phase waiting for Continue


class App:
    def __init__(self, hw: Any, args: argparse.Namespace) -> None:
        self.hw, self.args = hw, args
        self.logs: List[Dict[str, Any]] = []
        self.log_lock = threading.Lock()
        self.motion = Motion(hw, self.log)
        self.settings = self._load_settings()
        self.planner = tg.GraspPlanner(tg.GraspConfig())
        try:
            self.planner.cfg.update(self.settings.get("grasp", {}))
        except (KeyError, ValueError) as exc:
            self.log(f"ignoring a saved grasp setting: {exc}")
        self.task: Optional[Task] = None
        self.continue_event = threading.Event()
        self.frame = None
        self.frame_error = ""
        self.frame_lock = threading.Lock()
        self.objects: List[tg.ObjectEstimate] = []
        self.detections: List[Dict[str, Any]] = []
        self.selected: Optional[int] = None
        self.plan: Optional[tg.GraspPlan] = None
        self.grasped: Optional[tg.GraspPlan] = None    # the plan of the object in the hand
        self.hand_state: Dict[str, Any] = {}
        self.chat_history: List[Dict[str, Any]] = []
        self.pending_actions: List[Dict[str, Any]] = []
        self._detector = None
        self._detector_words: Tuple[str, ...] = ()
        self._llm = None
        self._vlm = None
        self.blockers: List[str] = []
        threading.Thread(target=self._camera_loop, daemon=True, name="camera").start()
        threading.Thread(target=self._hand_loop, daemon=True, name="hands").start()

    # -- bookkeeping -----------------------------------------------------------
    def log(self, text: str, level: str = "info") -> None:
        with self.log_lock:
            self.logs.append({"t": time.time(), "level": level, "text": str(text)})
            del self.logs[:-300]
        print(f"[{level}] {text}", flush=True)

    def _load_settings(self) -> Dict[str, Any]:
        try:
            return json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}

    def _save_settings(self) -> None:
        try:
            SETTINGS_PATH.write_text(json.dumps(self.settings, indent=2), encoding="utf-8")
        except OSError as exc:
            self.log(f"could not save settings: {exc}", "warn")

    def setting(self, key: str, default: Any) -> Any:
        return self.settings.get(key, default)

    # -- background loops -----------------------------------------------------------
    def _camera_loop(self) -> None:
        while True:
            try:
                f = self.hw.frame(timeout=1.5)
                with self.frame_lock:
                    self.frame, self.frame_error = f, ""
            except Exception as exc:
                with self.frame_lock:
                    self.frame_error = f"{type(exc).__name__}: {exc}"
                time.sleep(2.0)
            time.sleep(0.08 if self.hw.kind == "robot" else 0.15)

    def _hand_loop(self) -> None:
        while True:
            time.sleep(1.5)
            if self.busy():
                continue
            for side, hand in self.hw.hands.items():
                try:
                    st = hand.state() if getattr(hand, "kind", "none") != "none" else None
                    self.hand_state[side] = {"kind": getattr(hand, "kind", "none"), "ok": bool(st),
                                             "angles": (st or {}).get("angles"), "forces": (st or {}).get("forces"),
                                             "t": time.time()}
                except Exception as exc:
                    self.hand_state[side] = {"kind": getattr(hand, "kind", "none"), "ok": False, "error": str(exc)}

    def latest_frame(self, max_age: float = 3.0):
        with self.frame_lock:
            f = self.frame
        if f is None or time.time() - f.stamp > max_age:
            raise RuntimeError("no camera frame" + (f" ({self.frame_error})" if self.frame_error else ""))
        return f

    # -- tasks -----------------------------------------------------------------------
    def busy(self) -> bool:
        return self.task is not None and not self.task.done

    def run_task(self, name: str, fn: Callable[[Task], Any]) -> Dict[str, Any]:
        if self.busy():
            raise RuntimeError(f"busy with {self.task.name}; press STOP first")
        task = Task(name)
        self.motion.stop_event.clear()
        self.continue_event.clear()

        def body() -> None:
            try:
                task.result = fn(task)
                self.log(f"{name}: done")
            except Stopped:
                task.error = "stopped"
                self.log(f"{name}: stopped by the operator", "warn")
            except Exception as exc:
                task.error = f"{type(exc).__name__}: {exc}"
                self.log(f"{name} failed: {task.error}", "error")
                traceback.print_exc()
            finally:
                task.done, task.waiting = True, ""

        task.thread = threading.Thread(target=body, daemon=True, name=name)
        self.task = task
        task.thread.start()
        return {"ok": True, "message": f"{name} started"}

    def phase(self, task: Task, name: str, step_mode: bool = False) -> None:
        task.phase = name
        if self.motion.stop_event.is_set():
            raise Stopped()
        if step_mode:
            task.waiting = name
            self.log(f"step mode: next is '{name}' -- press Continue")
            self.continue_event.clear()
            while not self.continue_event.wait(0.1):
                if self.motion.stop_event.is_set():
                    raise Stopped()
            task.waiting = ""
        self.log(f"-> {name}")

    def stop(self) -> Dict[str, Any]:
        self.motion.stop_event.set()
        self.continue_event.set()
        self.pending_actions = []
        return {"ok": True, "message": "stopped (arms hold their pose)"}

    # -- upper body ---------------------------------------------------------------------
    def poses(self) -> Dict[str, Dict[int, float]]:
        return tg.load_wbc_poses()

    def go_pose(self, name: str, side: str = "both", speed: Optional[float] = None) -> None:
        poses = self.poses()
        if name not in poses:
            raise KeyError(f"no saved pose {name!r} in {tg.WBC_POSE_FILE}")
        target = poses[name]
        if side in ("left", "right"):
            target = {j: q for j, q in target.items() if j in ARM_JOINTS[side]}
        elif not self.setting("include_waist", True):
            target = {j: q for j, q in target.items() if j not in WAIST_JOINTS}
        self.motion.follow([target], speed=speed or float(self.setting("pose_speed", 0.5)))

    def at_pose(self, name: str, side: Optional[str] = None, tol: float = 0.10) -> bool:
        target = self.poses().get(name)
        if not target:
            return False
        cur = self.motion.measured()
        joints = ARM_JOINTS[side] if side else [j for j in target if j not in WAIST_JOINTS]
        return max(abs(cur[j] - target[j]) for j in joints) <= tol

    def jog_palm(self, side: str, d: Sequence[float], speed: float = 0.4) -> Dict[str, Any]:
        """Palm by (dx, dy, dz) m and (droll, dpitch, dyaw) rad about the torso axes, orientation kept otherwise."""
        T0 = self.motion.palm_T(side)
        R = T0[:3, :3]
        dr = list(d[3:6]) if len(d) >= 6 else [0, 0, 0]
        for axis, a in zip(("x", "y", "z"), dr):
            if a:
                R = {"x": _rx, "y": tg.rot_y, "z": tg.rot_z}[axis](a) @ R
        T1 = tg.make_T(R, T0[:3, 3] + np.asarray(d[:3], float))
        q0 = tg.arm_q(self.motion.base(), side)
        path, why = self.planner.cartesian(side, q0, T0, T1, 0.02, None, None)
        if path is None:
            raise RuntimeError(f"IK: {why} (out of reach?)")
        self.motion.follow(self.motion.arm_frames(side, path), speed=speed)
        return {"palm": [round(v, 4) for v in self.motion.palm_T(side)[:3, 3]]}

    def palm_to(self, side: str, xyz: Sequence[float], palm_down: bool = False, yaw_deg: float = 0.0) -> Dict[str, Any]:
        T0 = self.motion.palm_T(side)
        R = tg.palm_down_rotation(side, math.radians(yaw_deg)) if palm_down else T0[:3, :3]
        q0 = tg.arm_q(self.motion.base(), side)
        path, why = self.planner.cartesian(side, q0, T0, tg.make_T(R, xyz), 0.02, None, None)
        if path is None:
            raise RuntimeError(f"IK: {why} (out of reach?)")
        self.motion.follow(self.motion.arm_frames(side, path), speed=0.4)
        return {"palm": [round(v, 4) for v in self.motion.palm_T(side)[:3, 3]]}

    # -- hands ----------------------------------------------------------------------------
    def hand(self, side: str):
        h = self.hw.hands.get(side)
        if h is None or getattr(h, "kind", "none") == "none":
            raise RuntimeError(f"no hand on the {side} side")
        return h

    def hand_action(self, side: str, action: str, percent: float = 50.0) -> Any:
        h = self.hand(side)
        force = int(self.setting("grip_force", 300))
        inspire = h.kind == "inspire"
        if action == "open":
            return h.open(**({"force": force} if inspire else {}))
        if action == "preshape":
            if not inspire:
                return h.open()
            rot = int(self.setting("preshape_thumb_rotation", 500))
            return h.pose([1000, 1000, 1000, 1000, 1000, rot], force=force)
        if action == "close":
            return h.close(**({"force": force} if inspire else {}))
        if action == "grip":
            return h.grip(float(percent), **({"force": force} if inspire else {}))
        raise ValueError(f"unknown hand action {action!r}")

    def holding(self, side: str) -> Tuple[bool, str]:
        """Did the fingers stop on something?  Inspire: finger forces / angles; Dex3: stalled fingers."""
        h = self.hand(side)
        st = h.state() or {}
        if h.kind == "inspire":
            forces, angles = st.get("forces") or [], st.get("angles") or []
            if not forces:
                return False, "no hand state"
            thr = int(self.setting("hold_force_threshold", 120))
            touching = [n for n, f in zip(st.get("fingers", []), forces[:5]) if f >= thr]
            stopped = [n for n, a in zip(st.get("fingers", []), angles[:4]) if a > 180]
            ok = len(touching) >= 2 or (len(touching) >= 1 and len(stopped) >= 2)
            return ok, f"force on {', '.join(touching) or 'no finger'}; fingers stopped open: {', '.join(stopped) or 'none'}"
        return True, "Dex3: not checked"

    # -- perception ---------------------------------------------------------------------------
    def _points(self, frame) -> Tuple[np.ndarray, np.ndarray]:
        pts, uv = tg.frame_points(frame.depth, frame.K, frame.T_torso_camera, stride=2)
        keep = tg.mask_segments(pts, tg.arm_proxy_points(self.motion.measured()))
        return pts[keep], uv[keep]

    def scan_desk(self) -> Dict[str, Any]:
        """Every object standing on the desk, from depth (no keyword needed)."""
        frame = self.latest_frame()
        if frame.depth is None:
            raise RuntimeError("the camera sends no depth")
        pts, uv = self._points(frame)
        table = tg.estimate_table_z(pts)
        if table is None:
            raise RuntimeError("no desk surface found in front of the robot")
        self.objects = tg.find_desk_objects(pts, table)
        self.detections = []
        self.selected = 0 if self.objects else None
        self.plan = None
        msg = f"desk at z {table:+.3f} m; {len(self.objects)} object(s)"
        self.log(msg)
        return {"ok": True, "message": msg, "table_z": table, "objects": [o.to_json() for o in self.objects]}

    def _detect_boxes(self, frame, words: List[str]) -> List[Dict[str, Any]]:
        if self.hw.kind == "sim":
            return self.hw.detect(frame.rgb, words)
        import contextlib
        import vision_backends
        spec = str(self.args.detector)
        cwd = os.getcwd()
        try:
            os.chdir(HERE)    # YOLO-World loads CLIP from ./weights/clip
            if self._detector is None:
                backend, _, model = spec.partition(":")
                self.log(f"loading the {spec} detector (the first time takes ~25 s on the Jetson CPU)")
                self._detector = vision_backends.make_detector(backend.lower(), model or None)
                if not getattr(self._detector, "available", True):
                    err = getattr(self._detector, "error", "unavailable")
                    self._detector = None
                    raise RuntimeError(f"detector {spec}: {err}")
            if tuple(words) != self._detector_words:
                self._detector.set_prompt(", ".join(words))
                self._detector_words = tuple(words)
            raw = self._detector.detect(frame.rgb)
        finally:
            with contextlib.suppress(OSError):
                os.chdir(cwd)
        thr = float(self.setting("min_score", 0.15 if spec.startswith("yolo") else 0.4))
        return [{"label": str(d.label), "score": float(d.score), "box": [float(v) for v in d.box_xyxy]}
                for d in raw if float(d.score) >= thr]

    def detect(self, keywords: Sequence[str]) -> Dict[str, Any]:
        """Keyword detection; every box gets its 3D desk object (top, centre, axis) from depth."""
        words = [w.strip() for w in keywords if w and w.strip()]
        if not words:
            return self.scan_desk()
        frame = self.latest_frame()
        boxes = self._detect_boxes(frame, words)
        pts, uv = self._points(frame)
        table = tg.estimate_table_z(pts)
        objs, dets = [], []
        for b in sorted(boxes, key=lambda b: -b["score"]):
            est = None if table is None else tg.object_in_box(pts, uv, b["box"], table, label=b["label"], score=b["score"])
            dets.append({**b, "located": est is not None})
            if est is not None:
                objs.append(est)
        self.objects, self.detections = objs, dets
        self.selected = 0 if objs else None
        self.plan = None
        msg = f"{len(boxes)} detection(s) of {', '.join(words)}; {len(objs)} located on the desk" + \
              ("" if table is not None else " (no desk surface found)")
        self.log(msg)
        return {"ok": True, "message": msg, "objects": [o.to_json() for o in objs], "detections": dets}

    def select_pixel(self, u: float, v: float) -> Dict[str, Any]:
        """Click in the camera image: select the desk object there (scans the desk if needed)."""
        frame = self.latest_frame()
        p = frame.pixel_to_torso(u, v)
        if p is None:
            raise RuntimeError("no depth at that pixel")
        for o in self.objects:
            if o.box and o.box[0] <= u <= o.box[2] and o.box[1] <= v <= o.box[3]:
                self.selected = self.objects.index(o)
                self.plan = None
                return {"ok": True, "selected": self.selected, "point": p.tolist()}
        if not self.objects or tg.object_at_pixel(self.objects, p) is None:
            self.scan_desk()
        i = tg.object_at_pixel(self.objects, p, max_dist=0.08)
        if i is None:
            raise RuntimeError(f"no desk object at ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) m")
        self.selected, self.plan = i, None
        return {"ok": True, "selected": i, "point": p.tolist()}

    def describe(self, question: str) -> str:
        frame = self.latest_frame()
        if self._vlm is None:
            from ef_unitree_lib.llm import LLM
            self._vlm = LLM(self.args.vision_model, kind="vision",
                            system="You describe what a robot's head camera sees on a desk. Be brief and concrete.")
        return self._vlm.ask(question or "What objects are on the desk? Short list.", image=frame.jpeg or frame.rgb)

    # -- grasping ---------------------------------------------------------------------------------
    def selected_object(self) -> tg.ObjectEstimate:
        if self.selected is None or not (0 <= self.selected < len(self.objects)):
            raise RuntimeError("no object selected: scan the desk or detect an object first")
        return self.objects[self.selected]

    def make_plan(self, side: Optional[str] = None, obj: Optional[tg.ObjectEstimate] = None) -> tg.GraspPlan:
        obj = obj or self.selected_object()
        start = self.poses().get(tg.WORKBENCH_POSE)
        if not start:
            raise RuntimeError(f"no '{tg.WORKBENCH_POSE}' pose in {tg.WBC_POSE_FILE}: teach it with ik_pose_cli_v3.py")
        full = self.motion.measured()
        full.update(start)
        self.log(f"planning a grasp from above for the {obj.label} at ({obj.center[0]:.2f}, {obj.center[1]:.2f}) m, "
                 f"top {obj.top_z:+.3f} m, {obj.length * 100:.0f} x {obj.width * 100:.0f} x {obj.height * 100:.0f} cm")
        plan = self.planner.plan(obj, full, side=side if side in ("left", "right") else None)
        self.plan = plan
        self.log(("plan: " if plan.ok else "no plan: ") + plan.message + f" ({plan.seconds:.1f} s, {plan.ik_calls} IK solves)",
                 "info" if plan.ok else "warn")
        for w in plan.warnings:
            self.log(w, "warn")
        return plan

    def execute_grasp(self, task: Task, plan: tg.GraspPlan, step_mode: bool) -> Dict[str, Any]:
        s = plan.side
        sp = float(self.setting("move_speed", 0.5))
        slow = float(self.setting("descend_speed", 0.25))
        self.phase(task, "workbench pose", step_mode)
        if not self.at_pose(tg.WORKBENCH_POSE):
            self.go_pose(tg.WORKBENCH_POSE)
        self.phase(task, "open hand", step_mode)
        self.hand_action(s, "preshape")
        self.phase(task, "approach above the object", step_mode)
        self.motion.follow(self.motion.arm_frames(s, plan.segments["transit"]), speed=sp)
        self.phase(task, "descend", step_mode)
        self.motion.follow(self.motion.arm_frames(s, plan.segments["descend"]), speed=slow)
        self.phase(task, "close fingers", step_mode)
        self.hand_action(s, "close")
        held, why = self.holding(s)
        self.log(("holding: " if held else "NOT holding: ") + why, "info" if held else "warn")
        self.phase(task, "lift", step_mode)
        self.motion.follow(self.motion.arm_frames(s, plan.segments["lift"]), speed=slow)
        if held:
            held2, why2 = self.holding(s)
            if not held2:
                self.log("the object slipped during the lift: " + why2, "warn")
            held = held2
        if "retreat" in plan.segments:
            self.phase(task, "back to the workbench pose", step_mode)
            self.motion.follow(self.motion.arm_frames(s, plan.segments["retreat"]), speed=sp)
        self.grasped = plan if held else None
        return {"held": held, "side": s, "why": why}

    def place_back(self, task: Task, step_mode: bool = False) -> Dict[str, Any]:
        plan = self.grasped or self.plan
        if plan is None or not plan.ok:
            raise RuntimeError("nothing to put back (no executed grasp plan)")
        s = plan.side
        seg = tg.reverse_segments(plan)
        sp = float(self.setting("move_speed", 0.5))
        slow = float(self.setting("descend_speed", 0.25))
        self.phase(task, "lower the object", step_mode)
        self.motion.follow(self.motion.arm_frames(s, seg["place_down"]), speed=slow)
        self.phase(task, "open hand", step_mode)
        self.hand_action(s, "preshape")
        self.phase(task, "rise", step_mode)
        self.motion.follow(self.motion.arm_frames(s, seg["place_up"]), speed=slow)
        self.phase(task, "back to the workbench pose", step_mode)
        self.motion.follow(self.motion.arm_frames(s, seg["place_home"]), speed=sp)
        self.grasped = None
        return {"placed": True}

    def grab(self, task: Task, keyword: str = "", side: str = "auto", step_mode: bool = False) -> Dict[str, Any]:
        """The whole skill: workbench pose, find the object, plan, execute."""
        if not self.at_pose(tg.WORKBENCH_POSE):
            self.phase(task, "workbench pose (to see the desk)", step_mode)
            self.go_pose(tg.WORKBENCH_POSE)
            time.sleep(0.5)    # a fresh camera frame without the arms moving
        self.phase(task, "find the object")
        res = self.detect([keyword]) if keyword and keyword.lower() not in ("object", "it", "das objekt", "") else self.scan_desk()
        if not self.objects and keyword:
            scan = self.scan_desk()
            if len(self.objects) == 1:
                self.log(f"'{keyword}' was not recognised; taking the only object on the desk", "warn")
            else:
                self.objects, self.selected = [], None
                res = {"message": f"'{keyword}' not recognised; {len(scan['objects'])} unnamed object(s) on the desk "
                                  "(click one in the camera image, then Plan grasp)"}
        if not self.objects:
            raise RuntimeError(f"could not find {keyword or 'an object'} on the desk ({res.get('message')})")
        task.phase = "plan"
        plan = self.make_plan(side=side)
        if not plan.ok:
            raise RuntimeError(plan.message)
        return self.execute_grasp(task, plan, step_mode)

    # -- AI control ---------------------------------------------------------------------------------
    ACTIONS = {
        "workbench": "workbench(): both arms to the workbench pose (start pose for desk work)",
        "pose": "pose(name): move to a saved pose",
        "scan": "scan(): find every object on the desk",
        "detect": "detect(objects): find objects by name, e.g. [\"cup\"]",
        "grab": "grab(object, side): grasp an object on the desk from above (object '' = the nearest one; side auto/left/right)",
        "place_back": "place_back(): put the grasped object back where it was",
        "hand": "hand(side, action, percent): action open/close/grip",
        "move_hand": "move_hand(side, dx, dy, dz): palm offset in metres (x forward, y left, z up), each <= 0.10",
        "describe": "describe(question): answer a question about the camera image",
        "say": "say(text): speak",
    }

    def llm(self):
        if self._llm is None:
            from ef_unitree_lib.llm import LLM
            self._llm = LLM(self.args.chat_model, system="You control a Unitree G1 humanoid at a desk.")
        return self._llm

    def plan_actions(self, text: str) -> Tuple[str, List[Dict[str, Any]], str]:
        """(reply, actions, source) for an instruction."""
        catalog = "\n".join(f"- {v}" for v in self.ACTIONS.values())
        objs = ", ".join(f"{o.label} at ({o.center[0]:.2f}, {o.center[1]:.2f})" for o in self.objects) or "none scanned yet"
        system = ("You translate instructions for a Unitree G1 humanoid robot standing at a desk into robot actions.\n"
                  f"Actions:\n{catalog}\nSaved poses: {', '.join(self.poses())}.\nObjects seen: {objs}.\n"
                  f"Object in the hand: {'yes, ' + (self.grasped.object.label if self.grasped and self.grasped.object else '') if self.grasped else 'no'}.\n"
                  'Answer only with JSON: {"reply": "<one short sentence in the user\'s language>", '
                  '"actions": [{"action": "<name>", "args": {...}}]}. Use only the listed actions; '
                  "grab already includes the workbench pose, detection, opening and closing the hand. "
                  "Object names in args are short ENGLISH nouns for an open-vocabulary detector (e.g. 'red box', 'cup'), "
                  "whatever the user's language.")
        try:
            out = self.llm().ask_json(text, system=system)
            actions = out.get("actions", []) if isinstance(out, dict) else out
            actions = [a for a in actions if isinstance(a, dict) and a.get("action") in self.ACTIONS]
            reply = str(out.get("reply", "")) if isinstance(out, dict) else ""
            return reply, actions, self.llm().last_backend or "llm"
        except Exception as exc:
            self.log(f"language model unavailable ({exc}); using the keyword parser", "warn")
            reply, actions = local_parse(text)
            return reply, actions, "local parser"

    def run_actions(self, task: Task, actions: List[Dict[str, Any]], step_mode: bool) -> List[Dict[str, Any]]:
        results = []
        for i, a in enumerate(actions, 1):
            name, args = a.get("action"), a.get("args") or {}
            self.phase(task, f"{i}/{len(actions)} {name}")
            if name == "workbench":
                self.go_pose(tg.WORKBENCH_POSE)
            elif name == "pose":
                self.go_pose(str(args.get("name", "")))
            elif name == "scan":
                results.append(self.scan_desk())
            elif name == "detect":
                words = args.get("objects") or args.get("object") or []
                results.append(self.detect([words] if isinstance(words, str) else list(words)))
            elif name == "grab":
                results.append(self.grab(task, str(args.get("object", "")), str(args.get("side", "auto")), step_mode))
            elif name == "place_back":
                results.append(self.place_back(task, step_mode))
            elif name == "hand":
                self.hand_action(_side(args.get("side", "right")), str(args.get("action", "open")), float(args.get("percent", 50)))
            elif name == "move_hand":
                d = [max(-0.10, min(0.10, float(args.get(k, 0.0)))) for k in ("dx", "dy", "dz")]
                results.append(self.jog_palm(_side(args.get("side", "right")), d))
            elif name == "describe":
                answer = self.describe(str(args.get("question", "")))
                self.chat_history.append({"role": "robot", "text": answer})
                results.append(answer)
            elif name == "say":
                self.hw.say(str(args.get("text", "")))
                self.chat_history.append({"role": "robot", "text": str(args.get("text", ""))})
        return results

    # -- state for the page ----------------------------------------------------------------------------
    def state(self) -> Dict[str, Any]:
        try:
            pose = self.motion.measured()
            palms = {s: [round(v, 4) for v in tg.fk_T(s, tg.arm_q(pose, s))[:3, 3]] for s in ("left", "right")}
            yaws = {s: round(math.degrees(tg.finger_yaw(tg.fk_T(s, tg.arm_q(pose, s))[:3, :3])), 1) for s in ("left", "right")}
            pose_err = ""
        except Exception as exc:
            pose, palms, yaws, pose_err = {}, {}, {}, str(exc)
        t = self.task
        with self.frame_lock:
            cam = {"ok": self.frame is not None and time.time() - self.frame.stamp < 3.0, "error": self.frame_error}
        return {
            "mode": self.hw.kind, "engaged": self.motion.engaged, "blockers": self.blockers,
            "joints": {str(j): round(q, 4) for j, q in pose.items()}, "pose_error": pose_err,
            "palms": palms, "finger_yaw_deg": yaws, "hands": self.hand_state, "camera": cam,
            "at_workbench": self.at_pose(tg.WORKBENCH_POSE) if pose else False,
            "task": None if t is None else {"name": t.name, "phase": t.phase, "done": t.done, "error": t.error,
                                            "waiting": t.waiting, "seconds": round(time.time() - t.started, 1),
                                            "result": _jsonable(t.result) if t.done else None},
            "objects": [o.to_json() for o in self.objects], "selected": self.selected, "detections": self.detections,
            "plan": self.plan.to_json() if self.plan else None,
            "grasped": bool(self.grasped), "grasped_side": self.grasped.side if self.grasped else None,
            "pending_actions": self.pending_actions, "chat": self.chat_history[-30:],
            "logs": self.logs[-80:],
        }

    def overlay_jpeg(self) -> bytes:
        import cv2
        frame = self.latest_frame(max_age=10.0)
        img = frame.rgb.copy()
        K, T = frame.K, frame.T_torso_camera
        for d in self.detections:
            x1, y1, x2, y2 = [int(v) for v in d["box"]]
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 200, 255), 1)
        for i, o in enumerate(self.objects):
            c, s = math.cos(o.yaw), math.sin(o.yaw)
            L, W = max(o.length, 0.01) / 2, max(o.width, 0.01) / 2
            corners = np.array([[o.center[0] + a * L * c - b * W * s, o.center[1] + a * L * s + b * W * c, o.top_z]
                                for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            uv = tg.project_points(corners, K, T)
            if np.isnan(uv).any():
                continue
            sel = i == self.selected
            col = (0, 255, 0) if sel else (255, 200, 0)
            cv2.polylines(img, [uv.astype(np.int32)], True, col, 2 if sel else 1)
            p = uv.mean(axis=0).astype(int)
            cv2.putText(img, f"{i}:{o.label}", (int(uv[:, 0].min()), int(uv[:, 1].min()) - 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, col, 1, cv2.LINE_AA)
            cv2.circle(img, tuple(p), 3, col, -1)
        if self.plan is not None and self.plan.ok:
            path = np.array(self.plan.palm_path())
            uv = tg.project_points(path, K, T)
            good = ~np.isnan(uv).any(axis=1)
            if good.sum() >= 2:
                cv2.polylines(img, [uv[good].astype(np.int32)], False, (255, 0, 255), 2)
            for Tm, col in ((self.plan.T_pre, (255, 0, 255)), (self.plan.T_grasp, (0, 0, 255))):
                tip = np.array([Tm[:3, 3], Tm[:3, 3] + Tm[:3, 0] * 0.08])
                q = tg.project_points(tip, K, T)
                if not np.isnan(q).any():
                    cv2.arrowedLine(img, tuple(q[0].astype(int)), tuple(q[1].astype(int)), col, 2, tipLength=0.3)
        try:
            pose = self.motion.measured()
            for side, col in (("left", (255, 255, 255)), ("right", (180, 180, 255))):
                Tp = tg.fk_T(side, tg.arm_q(pose, side))
                q = tg.project_points(Tp[:3, 3][None], K, T)[0]
                if not np.isnan(q).any() and 0 <= q[0] < img.shape[1] and 0 <= q[1] < img.shape[0]:
                    cv2.circle(img, tuple(q.astype(int)), 6, col, 2)
        except Exception:
            pass
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpg.tobytes()


def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _side(value: Any) -> str:
    return "left" if str(value).lower().startswith(("l", "li")) else "right"


def _jsonable(x: Any) -> Any:
    try:
        json.dumps(x)
        return x
    except TypeError:
        if isinstance(x, dict):
            return {str(k): _jsonable(v) for k, v in x.items()}
        if isinstance(x, (list, tuple)):
            return [_jsonable(v) for v in x]
        return str(x)


def local_parse(text: str) -> Tuple[str, List[Dict[str, Any]]]:
    """Keyword fallback (English / German) when no language model answers."""
    t = text.lower()
    side = "left" if re.search(r"\b(left|links|linke[nmr]?)\b", t) else ("right" if re.search(r"\b(right|rechts|rechte[nmr]?)\b", t) else "auto")
    hand_side = "left" if side == "left" else "right"
    if re.search(r"zurück|put (it )?back|place|ablegen|abstellen|leg .* hin", t):
        return "Putting it back.", [{"action": "place_back", "args": {}}]
    m = re.search(r"(?:grab|grasp|pick up|take|greif\w*|nimm|heb\w*|fass\w*)\s+(?:the |a |an |den |die |das |einen |eine |ein )?([\w\- äöüß]+?)"
                  r"(?:\s+(?:with|mit|from|von|on|auf)\b.*)?$", t)
    if m:
        obj = re.sub(r"\b(up|auf|with.*|mit.*|left|right|links|rechts|hand)\b", "", m.group(1)).strip()
        obj = "" if obj in ("it", "es", "object", "objekt", "das objekt", "the object") else obj
        return f"Grabbing {obj or 'the object'}.", [{"action": "grab", "args": {"object": obj, "side": side}}]
    if re.search(r"workbench|werkbank|arbeitspos|start ?pos", t):
        return "Workbench pose.", [{"action": "workbench", "args": {}}]
    if re.search(r"\b(open|öffne|auf)\b", t) and re.search(r"hand|finger", t):
        return "Opening the hand.", [{"action": "hand", "args": {"side": hand_side, "action": "open"}}]
    if re.search(r"\b(close|schließ\w*|zu)\b", t) and re.search(r"hand|finger", t):
        return "Closing the hand.", [{"action": "hand", "args": {"side": hand_side, "action": "close"}}]
    if re.search(r"what do you see|was siehst|describe|beschreib", t):
        return "", [{"action": "describe", "args": {"question": text}}]
    if re.search(r"scan|what is on the desk|was liegt|find", t):
        return "Looking at the desk.", [{"action": "scan", "args": {}}]
    return "Sorry, I did not understand that.", []


# ===========================================================================
# HTTP
# ===========================================================================

def make_handler(app: App, password: str):
    token = base64.b64encode(f"g1:{password}".encode()).decode() if password else ""

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *a: Any) -> None:  # quiet
            pass

        def _auth(self) -> bool:
            if not token:
                return True
            if self.headers.get("Authorization", "") == f"Basic {token}":
                return True
            self.send_response(401)
            self.send_header("WWW-Authenticate", 'Basic realm="G1 workbench"')
            self.send_header("Content-Length", "0")
            self.end_headers()
            return False

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj: Any, code: int = 200) -> None:
            self._send(code, json.dumps(_jsonable(obj)).encode(), "application/json")

        def do_GET(self) -> None:
            if not self._auth():
                return
            url = urlparse(self.path)
            try:
                if url.path in ("/", "/index.html"):
                    self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif url.path == "/api/state":
                    self._json(app.state())
                elif url.path == "/api/poses":
                    self._json({"poses": sorted(app.poses()), "workbench": tg.WORKBENCH_POSE, "file": str(tg.WBC_POSE_FILE)})
                elif url.path == "/api/settings":
                    self._json({"app": app.settings, "grasp": _jsonable(app.planner.cfg.__dict__)})
                elif url.path == "/api/camera.jpg":
                    self._send(200, app.overlay_jpeg(), "image/jpeg")
                elif url.path == "/api/stream.mjpg":
                    self._stream()
                else:
                    self._json({"ok": False, "error": "not found"}, 404)
            except Exception as exc:
                self._json({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, 500)

        def _stream(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            try:
                while True:
                    try:
                        jpg = app.overlay_jpeg()
                    except Exception:
                        time.sleep(0.5)
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode()
                                     + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.2)
            except (BrokenPipeError, ConnectionResetError):
                pass
            self.close_connection = True

        def do_POST(self) -> None:
            if not self._auth():
                return
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            try:
                self._json(route(app, urlparse(self.path).path, body))
            except Exception as exc:
                app.log(f"{self.path}: {type(exc).__name__}: {exc}", "error")
                self._json({"ok": False, "error": f"{exc}"}, 400)

    return Handler


def route(app: App, path: str, b: Dict[str, Any]) -> Dict[str, Any]:
    side = _side(b.get("side", "right"))
    step = bool(b.get("step_mode"))
    if path == "/api/stop":
        return app.stop()
    if path == "/api/continue":
        app.continue_event.set()
        return {"ok": True}
    if path == "/api/arms":
        action = b.get("action")
        if action == "engage":
            return app.run_task("engage arms", lambda t: app.motion.engage())
        if action == "release":
            if app.grasped:
                raise RuntimeError("an object is in the hand: put it back first (or open the hand)")
            return app.run_task("release arms", lambda t: app.motion.release())
        raise ValueError("action must be engage or release")
    if path == "/api/workbench":
        return app.run_task("workbench pose", lambda t: app.go_pose(tg.WORKBENCH_POSE))
    if path == "/api/pose":
        name = str(b.get("name", ""))
        return app.run_task(f"pose {name}", lambda t: app.go_pose(name, side=str(b.get("side", "both"))))
    if path == "/api/save_pose":
        name = str(b.get("name", "")).strip()
        if not name:
            raise ValueError("name the pose")
        tg.save_wbc_pose(name, app.motion.measured())
        app.log(f"saved the current pose as '{name}' in {tg.WBC_POSE_FILE}")
        return {"ok": True}
    if path == "/api/joint":
        j = int(b["joint"])
        if j not in UPPER_BODY_JOINTS:
            raise ValueError("not an upper-body joint")
        delta = max(-0.3, min(0.3, float(b.get("delta", 0.0))))
        return app.run_task(f"joint {j}", lambda t: app.motion.follow([{j: app.motion.base()[j] + delta}], speed=0.3))
    if path == "/api/ik":
        if "xyz" in b:
            xyz = [float(v) for v in b["xyz"]]
            return app.run_task(f"{side} palm to point", lambda t: app.palm_to(side, xyz, bool(b.get("palm_down")),
                                                                             float(b.get("yaw_deg", 0.0))))
        d = [float(b.get(k, 0.0)) for k in ("dx", "dy", "dz", "droll", "dpitch", "dyaw")]
        if max(abs(v) for v in d[:3]) > 0.10 or max(abs(v) for v in d[3:]) > 0.6:
            raise ValueError("one jog is at most 10 cm / 0.6 rad")
        return app.run_task(f"{side} palm jog", lambda t: app.jog_palm(side, d))
    if path == "/api/hand":
        action, pct = str(b.get("action", "open")), float(b.get("percent", 50))
        if action == "open" and app.grasped and app.grasped.side == side:
            app.grasped = None
        return app.run_task(f"{side} hand {action}", lambda t: app.hand_action(side, action, pct))
    if path == "/api/scan":
        if app.busy():
            raise RuntimeError("busy")
        return app.scan_desk()
    if path == "/api/detect":
        words = b.get("keywords") or ""
        words = [w for w in re.split(r"[,;]", words)] if isinstance(words, str) else list(words)
        return app.run_task("detect", lambda t: app.detect(words))
    if path == "/api/select":
        if "index" in b:
            i = int(b["index"])
            if not 0 <= i < len(app.objects):
                raise ValueError("no such object")
            app.selected, app.plan = i, None
            return {"ok": True, "selected": i}
        return app.select_pixel(float(b["u"]), float(b["v"]))
    if path == "/api/describe":
        q = str(b.get("question", ""))

        def run(t: Task) -> str:
            ans = app.describe(q)
            app.chat_history.append({"role": "robot", "text": ans})
            return ans
        app.chat_history.append({"role": "user", "text": q or "What do you see?"})
        return app.run_task("describe", run)
    if path == "/api/plan":
        return app.run_task("plan grasp", lambda t: app.make_plan(side=str(b.get("side", "auto"))).to_json())
    if path == "/api/grasp":
        if app.plan is None or not app.plan.ok:
            raise RuntimeError("plan a grasp first")
        plan = app.plan
        return app.run_task("grasp from above", lambda t: app.execute_grasp(t, plan, step))
    if path == "/api/grab":
        kw, sd = str(b.get("object", "")), str(b.get("side", "auto"))
        return app.run_task("grab", lambda t: app.grab(t, kw, sd, step))
    if path == "/api/place":
        return app.run_task("put back", lambda t: app.place_back(t, step))
    if path == "/api/chat":
        text = str(b.get("text", "")).strip()
        if not text:
            raise ValueError("empty instruction")
        app.chat_history.append({"role": "user", "text": text})
        reply, actions, source = app.plan_actions(text)
        if reply:
            app.chat_history.append({"role": "robot", "text": reply})
        app.pending_actions = actions
        app.log(f"AI ({source}): {json.dumps(actions)}")
        if actions and b.get("auto"):
            acts = list(actions)
            app.pending_actions = []
            app.run_task("AI plan", lambda t: app.run_actions(t, acts, step))
        return {"ok": True, "reply": reply, "actions": actions, "source": source}
    if path == "/api/chat/execute":
        acts = list(b.get("actions") or app.pending_actions)
        app.pending_actions = []
        if not acts:
            raise RuntimeError("no actions to execute")
        return app.run_task("AI plan", lambda t: app.run_actions(t, acts, step))
    if path == "/api/settings":
        if "grasp" in b:
            app.planner.cfg.update(b["grasp"])
            app.settings["grasp"] = {**app.settings.get("grasp", {}), **b["grasp"]}
        for k, v in (b.get("app") or {}).items():
            app.settings[k] = v
        app._save_settings()
        app.plan = None
        return {"ok": True}
    raise ValueError(f"unknown endpoint {path}")


# ===========================================================================
# main
# ===========================================================================

class ArmLock:
    """The lock ../WBC/ik_pose_cli_v3.py takes for rt/arm_sdk: only one of us drives the arms."""

    def __init__(self, path: str = ARM_LOCK_FILE) -> None:
        self.path, self.fd = path, None

    def acquire(self) -> None:
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o666)
        try:
            os.fchmod(fd, 0o666)
        except OSError:
            pass
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            owner = os.read(fd, 512).decode("utf-8", "replace").strip()
            os.close(fd)
            raise SystemExit(f"another program drives the arms ({owner or self.path}); stop it first")
        os.ftruncate(fd, 0)
        os.write(fd, f"pid={os.getpid()} workbench_app.py\n".encode())
        self.fd = fd


def other_arm_drivers() -> List[str]:
    try:
        out = subprocess.run(["pgrep", "-af", r"g1_dashboard|iwis_studie|delivery_app|ik_pose_cli"], capture_output=True,
                             text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    return [line for line in out.splitlines() if str(os.getpid()) != line.split()[0] and "pgrep" not in line]


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="simulated robot, hands, desk and camera")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=int(os.environ.get("WORKBENCH_APP_PORT", "8790")))
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--domain-id", type=int, default=0)
    ap.add_argument("--hand", default="auto", help="auto | inspire | dex3 | none")
    ap.add_argument("--hand-iface", default=None, help="Inspire transport: serial | modbus")
    ap.add_argument("--rgbd-endpoint", default="tcp://127.0.0.1:5555")
    ap.add_argument("--chat-model", default="auto")
    ap.add_argument("--vision-model", default="auto")
    ap.add_argument("--detector", default="yolo")
    ap.add_argument("--password", default=os.environ.get("WORKBENCH_APP_PASSWORD", ""))
    ap.add_argument("--allow-dashboard", action="store_true", help="start although a dashboard is running")
    return ap.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    os.chdir(HERE)
    lock = None
    if args.sim:
        hw: Any = SimHardware()
    else:
        others = other_arm_drivers()
        if others and not args.allow_dashboard:
            print("These programs may drive the arms too:\n  " + "\n  ".join(others) +
                  "\nStop them first (sudo systemctl stop g1-dashboard-v3) or pass --allow-dashboard.", file=sys.stderr)
            return 2
        lock = ArmLock()
        lock.acquire()
        hw = RealHardware(args)
    app = App(hw, args)
    if tg.WORKBENCH_POSE not in app.poses():
        app.blockers.append(f"no '{tg.WORKBENCH_POSE}' pose in {tg.WBC_POSE_FILE}")
    app.log(f"workbench app ({hw.kind}) on http://{args.host}:{args.port}  hands: "
            + ", ".join(f"{s}={getattr(h, 'kind', 'none')}" for s, h in hw.hands.items()))
    server = ThreadingHTTPServer((args.host, args.port), make_handler(app, args.password))
    server.daemon_threads = True
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
