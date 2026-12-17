"""Robot side of the Claude VLA app: camera, LiDAR obstacles, recognition and actions.

Robot     the real G1 through ef_unitree_lib (one G1() per process)
SimRobot  a small simulated room for testing the app and the agent without the robot

Both expose the same methods; agent.py only talks to these.  Frames: the body
frame is x forward, y left, z up (the raw Mid-360 scan is used as body frame, as
the V4 dashboard does, with the floor taken as the 3rd percentile of z).
"""
from __future__ import annotations

import math
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

G1_DIR = Path(__file__).resolve().parent.parent          # .../g1 (holds ef_unitree_lib/)
if str(G1_DIR) not in sys.path:
    sys.path.insert(0, str(G1_DIR))

# Obstacle view (same packet as academy/g1_dashboard_v4.py, /api/v4/obstacles)
OBSTACLE_SECTORS = 72          # 5 degrees each
OBSTACLE_MAX_POINTS = 16_000
SELF_RADIUS = 0.25             # returns closer than this are the robot itself
CLEARANCE = 0.12               # obstacle band: from this height above the floor ...
MAX_HEIGHT = 1.8               # ... up to this
ROBOT_HALF_WIDTH = 0.32        # corridor half width for the motion safety check (m)
STOP_DISTANCE = 0.45           # a walk stops when an obstacle gets this close in the walking direction (m)

DEFAULT_KEYWORDS = ["person", "cup", "bottle", "chair", "box"]
PERCEPTION_IDLE_S = 6.0        # recognition runs while someone looked within this many seconds


# ---------------------------------------------------------------------------
# LiDAR helpers (pure numpy)
# ---------------------------------------------------------------------------

def floor_height(pts: np.ndarray) -> float:
    return float(np.percentile(pts[:, 2], 3.0)) if pts.shape[0] else 0.0


def obstacle_mask(pts: np.ndarray, floor: float) -> np.ndarray:
    r = np.hypot(pts[:, 0], pts[:, 1])
    return (r >= SELF_RADIUS) & (pts[:, 2] > floor + CLEARANCE) & (pts[:, 2] < floor + MAX_HEIGHT)


def obstacle_packet(pts: Optional[np.ndarray], stamp: float, radius: float) -> bytes:
    """Header <IIfffff (n, sectors, floor, clearance, max_height, radius, age), int16 cm xyz,
    uint16 cm nearest obstacle per sector (65535 = none), uint8 obstacle flag per point."""
    radius = max(1.0, min(20.0, float(radius)))
    if pts is None or pts.shape[0] < 10:
        return struct.pack("<IIfffff", 0, 0, 0.0, 0.0, 0.0, radius, -1.0)
    floor = floor_height(pts)
    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (r >= SELF_RADIUS) & (r <= radius) & (pts[:, 2] < floor + MAX_HEIGHT + 0.5)
    pts, r = pts[keep], r[keep]
    obstacle = (pts[:, 2] > floor + CLEARANCE) & (pts[:, 2] < floor + MAX_HEIGHT)
    sectors = np.full(OBSTACLE_SECTORS, 65535, dtype="<u2")
    if obstacle.any():
        angle = np.arctan2(pts[obstacle, 1], pts[obstacle, 0])
        index = ((angle + math.pi) / (2 * math.pi) * OBSTACLE_SECTORS).astype(np.int64) % OBSTACLE_SECTORS
        nearest = np.full(OBSTACLE_SECTORS, np.inf)
        np.minimum.at(nearest, index, r[obstacle])
        found = np.isfinite(nearest)
        sectors[found] = np.clip(np.round(nearest[found] * 100.0), 0, 65534).astype("<u2")
    if pts.shape[0]:
        keys = np.floor(pts / 0.05).astype(np.int64)
        _, first = np.unique(keys, axis=0, return_index=True)
        pts, obstacle = pts[first], obstacle[first]
    if pts.shape[0] > OBSTACLE_MAX_POINTS:
        pick = np.linspace(0, pts.shape[0] - 1, OBSTACLE_MAX_POINTS, dtype=np.int64)
        pts, obstacle = pts[pick], obstacle[pick]
    cm = np.clip(np.round(pts * 100.0), -32767, 32767).astype("<i2")
    return (struct.pack("<IIfffff", pts.shape[0], OBSTACLE_SECTORS, floor, CLEARANCE, MAX_HEIGHT, radius,
                        max(0.0, time.time() - stamp))
            + cm.tobytes() + sectors.tobytes() + obstacle.astype(np.uint8).tobytes())


DIRECTIONS = [("ahead", 0), ("front-left", 45), ("left", 90), ("back-left", 135), ("behind", 180),
              ("back-right", -135), ("right", -90), ("front-right", -45)]


def obstacle_summary(pts: Optional[np.ndarray], stamp: float, radius: float = 5.0) -> Dict[str, Any]:
    """Nearest obstacle in 8 directions (45 degree sectors) and the free corridor ahead."""
    if pts is None or pts.shape[0] < 10:
        return {"ok": False, "message": "no LiDAR scan"}
    floor = floor_height(pts)
    obs = pts[obstacle_mask(pts, floor)]
    r = np.hypot(obs[:, 0], obs[:, 1])
    obs, r = obs[r <= radius], r[r <= radius]
    ang = np.degrees(np.arctan2(obs[:, 1], obs[:, 0]))
    out: Dict[str, Any] = {"ok": True, "scan_age_s": round(max(0.0, time.time() - stamp), 2),
                           "range_m": radius, "nearest_by_direction_m": {}}
    for name, centre in DIRECTIONS:
        diff = (ang - centre + 180.0) % 360.0 - 180.0
        sel = np.abs(diff) <= 22.5
        out["nearest_by_direction_m"][name] = round(float(r[sel].min()), 2) if sel.any() else None
    if r.size:
        i = int(np.argmin(r))
        out["nearest"] = {"distance_m": round(float(r[i]), 2), "bearing_deg": round(float(ang[i])),
                          "height_above_floor_m": round(float(obs[i, 2] - floor), 2)}
    for name, deg in (("forward", 0), ("backward", 180), ("left", 90), ("right", -90)):
        d = corridor_clearance(pts, math.radians(deg))
        out.setdefault("free_corridor_m", {})[name] = None if d is None else round(d, 2)
    out["note"] = (f"None = nothing within {radius} m. Corridors are {2 * ROBOT_HALF_WIDTH:.2f} m wide "
                   "(the robot's width plus margin).")
    return out


def corridor_clearance(pts: Optional[np.ndarray], heading: float, half_width: float = ROBOT_HALF_WIDTH) -> Optional[float]:
    """Distance to the first obstacle in a straight corridor of the robot's width along `heading`
    (radians, body frame, 0 = forward, + = left).  None: nothing in the scan along it."""
    if pts is None or pts.shape[0] < 10:
        return None
    obs = pts[obstacle_mask(pts, floor_height(pts))]
    c, s = math.cos(heading), math.sin(heading)
    along = obs[:, 0] * c + obs[:, 1] * s
    lateral = np.abs(-obs[:, 0] * s + obs[:, 1] * c)
    sel = (along > 0.0) & (lateral < half_width)
    return float(along[sel].min()) if sel.any() else None


# ---------------------------------------------------------------------------
# Camera frames and recognition
# ---------------------------------------------------------------------------

class FrameHub:
    """The only reader of the camera stream: keeps the newest frame for everyone."""

    def __init__(self, grab: Callable[[], Any]) -> None:
        self._grab = grab
        self.frame: Any = None
        self.seq = 0
        self.message = "Waiting for camera frames"
        self._cond = threading.Condition()
        threading.Thread(target=self._run, name="frame-hub", daemon=True).start()

    def _run(self) -> None:
        while True:
            try:
                frame = self._grab()
                with self._cond:
                    self.frame, self.seq, self.message = frame, self.seq + 1, "ok"
                    self._cond.notify_all()
            except Exception as exc:  # camera streamer down: keep trying
                self.message = f"camera: {exc}"
                time.sleep(1.0)

    def latest(self, max_age_s: float = 2.0) -> Any:
        f = self.frame
        if f is None or time.time() - f.stamp > max_age_s:
            raise RuntimeError(self.message if self.message != "ok" else "camera frame is stale")
        return f

    def wait_next(self, seq: int, timeout: float = 2.0) -> Tuple[int, Any]:
        with self._cond:
            self._cond.wait_for(lambda: self.seq != seq, timeout=timeout)
            return self.seq, self.frame


class Perception:
    """Runs the detector on the newest frame while the recognition view is watched."""

    def __init__(self, robot: "BaseRobot") -> None:
        self.robot = robot
        self.keywords: List[str] = list(DEFAULT_KEYWORDS)
        self.detections: List[Dict[str, Any]] = []
        self.message = "Idle"
        self.fps = 0.0
        self.last_viewer = 0.0
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._loaded = False

    def set_keywords(self, words: Sequence[str]) -> None:
        words = [w.strip() for w in words if w and w.strip()]
        if words:
            self.keywords = words[:12]

    def status(self) -> Dict[str, Any]:
        self.last_viewer = time.monotonic()
        with self._lock:
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._run, name="perception", daemon=True)
                self._thread.start()
        return {"message": self.message, "fps": round(self.fps, 1), "keywords": self.keywords,
                "detections": self.detections}

    def _run(self) -> None:
        seq = -1
        while time.monotonic() - self.last_viewer <= PERCEPTION_IDLE_S:
            started = time.monotonic()
            try:
                seq, frame = self.robot.hub.wait_next(seq, timeout=1.0)
                if frame is None:
                    self.message = self.robot.hub.message
                    continue
                if not self._loaded:
                    self.message = "Loading the detector (first run ~25 s)…"
                dets = self.robot.detect(self.keywords, frame)
                self.detections = dets
                if not self._loaded:
                    self._loaded, self.fps = True, 0.0
                    continue
                dt = max(1e-3, time.monotonic() - started)
                self.fps = 0.7 * self.fps + 0.3 / dt if self.fps else 1.0 / dt
                self.message = f"{len(dets)} found · {', '.join(self.keywords)}"
            except Exception as exc:
                self.message = f"Recognition failed: {type(exc).__name__}: {exc}"
                time.sleep(1.0)
        self.message = "Idle"


# ---------------------------------------------------------------------------
# Robots
# ---------------------------------------------------------------------------

class BaseRobot:
    """What the agent and the web app use.  Subclasses fill in the hardware."""

    simulated = False
    hub: FrameHub

    def __init__(self) -> None:
        self.cancel = threading.Event()       # set by STOP: ends walks, approvals and the agent turn
        self.perception = Perception(self)
        self.detector_lock = threading.Lock()

    # sensors ------------------------------------------------------------------
    def lidar(self) -> Tuple[Optional[np.ndarray], float]:
        raise NotImplementedError

    def detect(self, keywords: Sequence[str], frame: Any = None) -> List[Dict[str, Any]]:
        raise NotImplementedError

    def state(self) -> Dict[str, Any]:
        raise NotImplementedError

    # motion -----------------------------------------------------------------
    def _velocity(self, vx: float, vy: float, vyaw: float) -> None:
        raise NotImplementedError

    def _halt(self) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        """Emergency stop: cancel everything running and stop walking."""
        self.cancel.set()
        self._halt()

    def walk(self, vx: float, vy: float, vyaw: float, duration_s: float, guard: bool = True) -> Dict[str, Any]:
        """Velocity walk for duration_s, interruptible by STOP; with guard, stops early when the
        LiDAR sees an obstacle within STOP_DISTANCE in the walking direction."""
        heading = math.atan2(vy, vx) if abs(vx) + abs(vy) > 1e-3 else None
        t0 = time.monotonic()
        reason = "done"
        self._velocity(vx, vy, vyaw)
        try:
            while time.monotonic() - t0 < duration_s:
                if self.cancel.wait(0.1):
                    reason = "stopped by the user"
                    break
                if guard and heading is not None:
                    pts, stamp = self.lidar()
                    if pts is not None and time.time() - stamp < 1.0:
                        d = corridor_clearance(pts, heading)
                        if d is not None and d < STOP_DISTANCE:
                            reason = f"obstacle {d:.2f} m away in the walking direction"
                            break
        finally:
            self._halt()
        return {"walked_s": round(time.monotonic() - t0, 2), "result": reason}


class Robot(BaseRobot):
    """The real G1 through ef_unitree_lib."""

    def __init__(self, iface: str = "eth0", hand_type: str = "auto", detector: str = "yolo",
                 language: str = "EN") -> None:
        super().__init__()
        from ef_unitree_lib import G1
        self.g1 = G1(iface, hand_type=hand_type, detector=detector, language=language)
        self.hub = FrameHub(lambda: self.g1.sensors.rgbd.data(timeout=2.0))

    def lidar(self) -> Tuple[Optional[np.ndarray], float]:
        scan = self.g1.sensors.lidar.data(timeout=0.3)
        if scan is None:
            return None, 0.0
        return scan.points, scan.stamp

    def detect(self, keywords: Sequence[str], frame: Any = None) -> List[Dict[str, Any]]:
        frame = frame if frame is not None else self.hub.latest()
        with self.detector_lock:
            dets = self.g1.vision.detect(list(keywords), frame=frame)
        h, w = frame.rgb.shape[:2]
        out = []
        for d in dets:
            x1, y1, x2, y2 = d.box
            out.append({"label": d.label, "score": round(d.score, 2),
                        "box": [round(x1 / w, 4), round(y1 / h, 4), round(x2 / w, 4), round(y2 / h, 4)],
                        "distance_m": None if d.distance is None else round(d.distance, 2),
                        "position_torso_m": None if d.position is None else [round(float(v), 3) for v in d.position]})
        return out

    def state(self) -> Dict[str, Any]:
        g1 = self.g1
        out: Dict[str, Any] = {"simulated": False}
        for key, fn in (("battery", g1.sensors.battery.data), ("mode", g1.loco.mode), ("slam_pose", g1.slam.pose),
                        ("imu_rpy_deg", g1.sensors.imu.rpy_deg)):
            try:
                out[key] = fn()
            except Exception as exc:
                out[key] = f"unavailable: {exc}"
        out["hands"] = {"left": g1.left_hand.kind, "right": g1.right_hand.kind}
        return out

    def _velocity(self, vx: float, vy: float, vyaw: float) -> None:
        self.g1.loco.walk(vx, vy, vyaw, duration_s=None)

    def _halt(self) -> None:
        try:
            self.g1.loco.stop()
        except Exception:
            pass

    def stop(self) -> None:
        self.cancel.set()
        try:
            self.g1.stop()          # slam goto cancel + loco stop
        finally:
            self._halt()

    # actions (each returns something JSON-able) -----------------------------
    def say(self, text: str) -> Any:
        return self.g1.say(text)

    def gestures(self) -> List[str]:
        return self.g1.arms.actions()

    def gesture(self, name: str) -> Any:
        return self.g1.arms.action(name)

    def hand(self, side: str, action: str, percent: Optional[float] = None) -> Any:
        h = self.g1.hand(side)
        if action == "open":
            return h.open()
        if action == "close":
            return h.close()
        return h.grip(float(percent if percent is not None else 50))

    def move_hand(self, side: str, dx: float, dy: float, dz: float) -> Any:
        self.g1.arms.engage()
        return self.g1.hand(side).move_by(dx, dy, dz)

    def palm_position(self, side: str) -> Any:
        return [round(float(v), 3) for v in self.g1.hand(side).position()]

    def grab(self, side: str, obj: str, hold_pose: Optional[str], dry_run: bool) -> Any:
        if not dry_run:
            self.g1.arms.engage()
        with self.detector_lock:
            plan = self.g1.hand(side).grab_object(obj, hold_pose=hold_pose, dry_run=dry_run)
        det = plan.get("object")
        plan["object"] = repr(det)
        return plan

    def give(self, side: str) -> Any:
        return self.g1.hand(side).give()

    def poses(self) -> List[str]:
        return self.g1.saved_poses.names()

    def pose(self, name: str, side: str) -> Any:
        return self.g1.saved_poses.go(name, side=side)

    def release_arms(self) -> Any:
        return self.g1.arms.release()

    def places(self) -> Dict[str, Any]:
        return {"pose": self.g1.slam.pose(), "places": self.g1.slam.points()}

    def goto_place(self, name: str) -> Any:
        return self.g1.slam.goto_point(name)

    def goto_xy(self, x: float, y: float, yaw: Optional[float]) -> Any:
        return self.g1.slam.goto(x, y, yaw)

    def light(self, color: str) -> Any:
        return self.g1.light(color)


class SimRobot(BaseRobot):
    """A 6 x 4 m room with a table, a cup, a bottle and a chair; walking moves the robot."""

    simulated = True
    OBJECTS = [  # name, world x, y, z (centre), size x, y, z, BGR colour
        ("table", 2.2, 0.0, 0.37, 0.8, 1.2, 0.75, (60, 90, 140)),
        ("cup", 1.95, 0.15, 0.80, 0.08, 0.08, 0.10, (40, 40, 220)),
        ("bottle", 1.95, -0.25, 0.86, 0.07, 0.07, 0.22, (200, 160, 40)),
        ("chair", 1.0, 1.4, 0.45, 0.45, 0.45, 0.9, (70, 140, 70)),
        ("person", -1.5, -1.2, 0.85, 0.35, 0.45, 1.7, (150, 100, 200)),
    ]
    ROOM = (-2.5, 3.5, -2.0, 2.0)

    def __init__(self) -> None:
        super().__init__()
        self.pose = [0.0, 0.0, 0.0]
        self.vel = (0.0, 0.0, 0.0)
        self._t = time.monotonic()
        self._lock = threading.Lock()
        self.points: Dict[str, List[float]] = {"table": [1.5, 0.0, 0.0], "door": [-2.0, 1.5, math.pi]}
        self.log: List[str] = []
        self._cloud = self._world_cloud()
        self.hub = FrameHub(self._render)

    # simulation ---------------------------------------------------------------
    def _integrate(self) -> None:
        with self._lock:
            now = time.monotonic()
            dt, self._t = now - self._t, now
            vx, vy, vyaw = self.vel
            x, y, yaw = self.pose
            c, s = math.cos(yaw), math.sin(yaw)
            self.pose = [x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, yaw + vyaw * dt]

    def _world_cloud(self) -> np.ndarray:
        rng = np.random.default_rng(0)
        x0, x1, y0, y1 = self.ROOM
        parts = []
        for _ in range(1):
            n = 3000
            t = rng.random(n)
            z = rng.random(n) * 2.2
            parts += [np.c_[x0 + (x1 - x0) * t, np.full(n, y0), z], np.c_[x0 + (x1 - x0) * t, np.full(n, y1), z],
                      np.c_[np.full(n, x0), y0 + (y1 - y0) * t, z], np.c_[np.full(n, x1), y0 + (y1 - y0) * t, z]]
        parts.append(np.c_[rng.uniform(x0, x1, 4000), rng.uniform(y0, y1, 4000), np.zeros(4000)])
        for _name, cx, cy, cz, sx, sy, sz, _col in self.OBJECTS:
            n = 600
            parts.append(np.c_[cx + (rng.random(n) - 0.5) * sx, cy + (rng.random(n) - 0.5) * sy, cz + (rng.random(n) - 0.5) * sz])
        return np.vstack(parts).astype(np.float32)

    def lidar(self) -> Tuple[Optional[np.ndarray], float]:
        self._integrate()
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self._cloud[:, 0] - x, self._cloud[:, 1] - y
        pts = np.c_[c * dx + s * dy, -s * dx + c * dy, self._cloud[:, 2]].astype(np.float32)
        return pts, time.time()

    def _project(self, wx: float, wy: float, wz: float) -> Optional[Tuple[float, float, float]]:
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * (wx - x) + s * (wy - y), -s * (wx - x) + c * (wy - y)
        bz = wz - 1.2
        tilt = math.radians(30)  # camera pitched down
        zc = bx * math.cos(tilt) - bz * math.sin(tilt)
        yc = bx * math.sin(tilt) + bz * math.cos(tilt)
        if zc < 0.2:
            return None
        return 320 - 600 * by / zc, 240 - 600 * yc / zc, math.sqrt(bx * bx + by * by + bz * bz)

    def _boxes(self) -> List[Tuple[str, List[float], float, tuple]]:
        out = []
        for name, cx, cy, cz, sx, sy, sz, col in self.OBJECTS:
            corners = [self._project(cx + ax * sx / 2, cy + ay * sy / 2, cz + az * sz / 2)
                       for ax in (-1, 1) for ay in (-1, 1) for az in (-1, 1)]
            if any(p is None for p in corners):
                continue
            us, vs = [p[0] for p in corners], [p[1] for p in corners]
            box = [max(0, min(us)), max(0, min(vs)), min(640, max(us)), min(480, max(vs))]
            if box[2] - box[0] < 3 or box[3] - box[1] < 3:
                continue
            out.append((name, box, min(p[2] for p in corners), col))
        return out

    def _render(self) -> Any:
        import cv2
        time.sleep(0.1)
        self._integrate()
        img = np.full((480, 640, 3), 200, np.uint8)
        img[240:] = (150, 150, 150)
        for name, box, dist, col in sorted(self._boxes(), key=lambda b: -b[2]):
            x1, y1, x2, y2 = [int(v) for v in box]
            cv2.rectangle(img, (x1, y1), (x2, y2), col, -1)
            cv2.putText(img, name, (x1 + 2, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1)
        cv2.putText(img, "SIMULATED", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 160), 1)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        from types import SimpleNamespace
        return SimpleNamespace(rgb=img, depth=None, jpeg=jpg.tobytes(), stamp=time.time())

    def detect(self, keywords: Sequence[str], frame: Any = None) -> List[Dict[str, Any]]:
        words = [k.lower() for k in keywords]
        out = []
        x, y, yaw = self.pose
        for name, box, dist, _col in self._boxes():
            if not any(w in name or name in w for w in words):
                continue
            obj = next(o for o in self.OBJECTS if o[0] == name)
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = c * (obj[1] - x) + s * (obj[2] - y), -s * (obj[1] - x) + c * (obj[2] - y)
            out.append({"label": name, "score": 0.9, "box": [round(box[0] / 640, 4), round(box[1] / 480, 4),
                                                             round(box[2] / 640, 4), round(box[3] / 480, 4)],
                        "distance_m": round(dist, 2), "position_torso_m": [round(bx, 3), round(by, 3), round(obj[3] - 1.0, 3)]})
        time.sleep(0.15)
        return out

    def state(self) -> Dict[str, Any]:
        self._integrate()
        return {"simulated": True, "battery": {"soc": 87}, "mode": {"fsm": 801, "gait": "walk"},
                "slam_pose": [round(v, 3) for v in self.pose], "hands": {"left": "inspire", "right": "inspire"}}

    def _velocity(self, vx: float, vy: float, vyaw: float) -> None:
        self._integrate()
        self.vel = (vx, vy, vyaw)

    def _halt(self) -> None:
        self._integrate()
        self.vel = (0.0, 0.0, 0.0)

    def _act(self, what: str, seconds: float = 1.0) -> Dict[str, Any]:
        self.log.append(what)
        if self.cancel.wait(seconds):
            return {"ok": False, "result": "stopped by the user"}
        return {"ok": True, "simulated": what}

    def say(self, text: str) -> Any:
        return self._act(f"say {text!r}", 0.3)

    def gestures(self) -> List[str]:
        return ["clap", "face wave", "hands up", "heart", "high five", "high wave", "hug", "shake hand"]

    def gesture(self, name: str) -> Any:
        if name not in self.gestures():
            raise ValueError(f"unknown gesture {name!r}")
        return self._act(f"gesture {name}", 2.0)

    def hand(self, side: str, action: str, percent: Optional[float] = None) -> Any:
        return self._act(f"{side} hand {action} {percent if percent is not None else ''}".strip(), 1.0)

    def move_hand(self, side: str, dx: float, dy: float, dz: float) -> Any:
        return self._act(f"{side} palm by ({dx}, {dy}, {dz})", 1.0)

    def palm_position(self, side: str) -> Any:
        return [0.25, 0.2 if side == "left" else -0.2, -0.05]

    def grab(self, side: str, obj: str, hold_pose: Optional[str], dry_run: bool) -> Any:
        hits = [d for d in self.detect([obj]) if d["position_torso_m"]]
        if not hits:
            raise RuntimeError(f"could not see a {obj!r} with a depth reading")
        p = hits[0]["position_torso_m"]
        reach = math.dist(p, (0.0, 0.15 if side == "left" else -0.15, 0.10))
        plan = {"object": hits[0]["label"], "grasp": p, "reach_m": round(reach, 2), "side": side}
        if reach > 0.55 and not dry_run:
            raise RuntimeError(f"the {obj} is {reach:.2f} m from the {side} shoulder (max ~0.55 m): "
                               f"walk about {reach - 0.5:.2f} m closer first")
        if dry_run:
            return plan
        return {**plan, **self._act(f"grab {obj} with {side} hand", 3.0)}

    def give(self, side: str) -> Any:
        return self._act(f"give with {side} hand", 1.5)

    def poses(self) -> List[str]:
        return ["stable_hold", "workbench", "right_arm_forward"]

    def pose(self, name: str, side: str) -> Any:
        if name not in self.poses():
            raise KeyError(f"no saved pose {name!r}")
        return self._act(f"pose {name} ({side})", 2.0)

    def release_arms(self) -> Any:
        return self._act("release arms", 1.0)

    def places(self) -> Dict[str, Any]:
        return {"pose": self.state()["slam_pose"], "places": self.points}

    def goto_place(self, name: str) -> Any:
        if name not in self.points:
            raise KeyError(f"no saved point {name!r}; known: {', '.join(self.points)}")
        x, y, yaw = self.points[name]
        return self.goto_xy(x, y, yaw)

    def goto_xy(self, x: float, y: float, yaw: Optional[float]) -> Any:
        if self.cancel.wait(min(4.0, math.dist(self.pose[:2], (x, y)) / 0.4)):
            return {"arrived": False, "cancelled": True}
        with self._lock:
            self.pose = [x, y, self.pose[2] if yaw is None else yaw]
        return {"arrived": True, "pose": self.pose}

    def light(self, color: str) -> Any:
        return self._act(f"light {color}", 0.1)
