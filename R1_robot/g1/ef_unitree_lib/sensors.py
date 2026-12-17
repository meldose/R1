"""Sensors: one object per sensor, each with .data() and (where it makes sense) .show().

    g1.sensors.rgbd.data()        -> RGBDFrame (rgb BGR image, depth in metres, intrinsics)
    g1.sensors.rgbd.show()
    g1.sensors.lidar.data()       -> LidarScan (N x 3 points in the LiDAR frame)
    g1.sensors.lidar.show()
    g1.sensors.lidar.map()        -> LidarScan of the SLAM map cloud (map frame), if SLAM runs
    g1.sensors.imu.data()         -> {"rpy", "gyro", "acc", "quat", "temp"}
    g1.sensors.joints.data()      -> {joint name: angle}
    g1.sensors.battery.data()     -> {"soc", "voltage", "current", ...}
    g1.sensors.odom.data()        -> {"position", "velocity", ...}
    g1.sensors.mic.data(5)        -> texts the robot's own speech recognition heard in 5 s
    g1.sensors.all()              -> one dict with everything cheap

All readers are non-blocking (they return the newest sample) except rgbd,
which waits up to `timeout` for a frame.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from . import viz
from ._backend import sdk

LIDAR_TOPIC = "rt/utlidar/cloud_livox_mid360"
RGBD_ENDPOINT = "tcp://127.0.0.1:5555"  # the head camera's ZMQ publisher (rgb jpeg, depth png, depth scale)

# 640x480 intrinsics of the head RealSense (scaled to other resolutions).
CAMERA_K_640 = {"fx": 604.2, "fy": 605.1, "cx": 324.7, "cy": 242.9}
# Head camera pose in the torso frame (from the Unitree drawing: optical axis 42 deg below horizontal).
CAMERA_EXTRINSIC = {"x": 0.04764571478, "y": 0.0, "z": 0.46268178553,
                    "roll": -math.pi / 2.0 - math.radians(48.0), "pitch": 0.0, "yaw": -math.pi / 2.0}

BODY_JOINT_NAMES = [
    "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee", "left_ankle_pitch", "left_ankle_roll",
    "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee", "right_ankle_pitch", "right_ankle_roll",
    "waist_yaw", "waist_roll", "waist_pitch",
    "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw", "left_elbow",
    "left_wrist_roll", "left_wrist_pitch", "left_wrist_yaw",
    "right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw", "right_elbow",
    "right_wrist_roll", "right_wrist_pitch", "right_wrist_yaw",
]


def make_transform(xyz, rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T = np.eye(4)
    T[:3, :3] = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
                 @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    T[:3, 3] = xyz
    return T


# ---------------------------------------------------------------------------
# data containers
# ---------------------------------------------------------------------------

@dataclass
class RGBDFrame:
    rgb: np.ndarray                    # H x W x 3, BGR (OpenCV order)
    depth: Optional[np.ndarray]        # H x W float32 metres (0 = no reading), aligned to rgb
    stamp: float
    K: Dict[str, float]                # fx, fy, cx, cy for this resolution
    T_torso_camera: np.ndarray = field(default_factory=lambda: np.eye(4))
    jpeg: bytes = b""

    @property
    def size(self) -> Tuple[int, int]:
        return self.rgb.shape[1], self.rgb.shape[0]

    def depth_at(self, u: float, v: float, radius: int = 3) -> Optional[float]:
        """Median depth (m) around pixel (u, v), ignoring holes."""
        if self.depth is None:
            return None
        h, w = self.depth.shape
        u, v = int(round(u)), int(round(v))
        patch = self.depth[max(0, v - radius):min(h, v + radius + 1), max(0, u - radius):min(w, u + radius + 1)]
        good = patch[(patch > 0.1) & (patch < 6.0)]
        return float(np.median(good)) if good.size else None

    def deproject(self, u: float, v: float, depth_m: Optional[float] = None) -> Optional[np.ndarray]:
        """Pixel (+ depth) -> 3D point in the camera optical frame (x right, y down, z forward)."""
        z = self.depth_at(u, v) if depth_m is None else float(depth_m)
        if z is None:
            return None
        return np.array([(u - self.K["cx"]) * z / self.K["fx"], (v - self.K["cy"]) * z / self.K["fy"], z])

    def to_torso(self, p_camera: np.ndarray) -> np.ndarray:
        """Camera-frame point -> torso frame (x forward, y left, z up)."""
        return (self.T_torso_camera @ np.append(np.asarray(p_camera, dtype=float), 1.0))[:3]

    def pixel_to_torso(self, u: float, v: float) -> Optional[np.ndarray]:
        p = self.deproject(u, v)
        return None if p is None else self.to_torso(p)

    def point_cloud(self, stride: int = 4, frame: str = "torso") -> np.ndarray:
        """(N, 3) points from the depth image (every stride-th pixel), in the torso or camera frame."""
        if self.depth is None:
            return np.zeros((0, 3))
        d = self.depth[::stride, ::stride]
        vs, us = np.mgrid[0:self.depth.shape[0]:stride, 0:self.depth.shape[1]:stride]
        ok = (d > 0.1) & (d < 6.0)
        z = d[ok]
        pts = np.column_stack([(us[ok] - self.K["cx"]) * z / self.K["fx"], (vs[ok] - self.K["cy"]) * z / self.K["fy"], z])
        if frame == "torso":
            pts = pts @ self.T_torso_camera[:3, :3].T + self.T_torso_camera[:3, 3]
        return pts

    def show(self, depth: bool = True, title: str = "rgbd") -> None:
        img = self.rgb
        if depth and self.depth is not None:
            dep = viz.colorize_depth(self.depth)
            if dep.shape[:2] != img.shape[:2]:
                import cv2
                dep = cv2.resize(dep, (img.shape[1], img.shape[0]))
            img = np.hstack([img, dep])
        viz.show_image(img, title)

    def save(self, path: str = "frame.jpg") -> str:
        import cv2
        cv2.imwrite(path, self.rgb)
        if self.depth is not None:
            np.save(path.rsplit(".", 1)[0] + "_depth.npy", self.depth)
        return path


@dataclass
class LidarScan:
    points: np.ndarray                 # (N, 3) float32
    stamp: float
    topic: str
    frame: str                         # "lidar" (sensor frame) or "map"
    intensity: Optional[np.ndarray] = None

    def __len__(self) -> int:
        return int(self.points.shape[0])

    def nearest(self, min_range: float = 0.3) -> Optional[Tuple[float, np.ndarray]]:
        """(distance, point) of the closest return beyond min_range (the robot's own body is closer)."""
        r = np.linalg.norm(self.points, axis=1)
        ok = r > min_range
        if not ok.any():
            return None
        i = int(np.argmin(np.where(ok, r, np.inf)))
        return float(r[i]), self.points[i]

    def crop(self, x=(-np.inf, np.inf), y=(-np.inf, np.inf), z=(-np.inf, np.inf)) -> "LidarScan":
        p = self.points
        keep = (p[:, 0] >= x[0]) & (p[:, 0] <= x[1]) & (p[:, 1] >= y[0]) & (p[:, 1] <= y[1]) & (p[:, 2] >= z[0]) & (p[:, 2] <= z[1])
        return LidarScan(p[keep], self.stamp, self.topic, self.frame, None if self.intensity is None else self.intensity[keep])

    def show(self, view: str = "top", **kwargs: Any) -> None:
        viz.show_points(self.points, view=view, title=f"{self.frame}: {len(self)} points", **kwargs)

    def save(self, path: str = "scan.pcd") -> str:
        return viz.write_pcd(path, self.points)


def decode_pointcloud2(msg: Any) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """sensor_msgs/PointCloud2 (DDS) -> ((N, 3) float32 xyz, intensity or None), finite points only."""
    fields = {str(f.name).lower(): int(f.offset) for f in list(msg.fields)}
    step, n = int(msg.point_step), int(msg.width) * int(msg.height)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    n = min(n, raw.size // max(1, step))
    rows = raw[:n * step].reshape(n, step)

    def col(name: str) -> np.ndarray:
        o = fields[name]
        return rows[:, o:o + 4].copy().view("<f4").ravel()

    xyz = np.column_stack([col("x"), col("y"), col("z")])
    ok = np.isfinite(xyz).all(axis=1)
    inten = col("intensity")[ok] if "intensity" in fields else None
    return xyz[ok], inten


# ---------------------------------------------------------------------------
# sensors
# ---------------------------------------------------------------------------

class RGBD:
    """Head RGB-D camera via its ZMQ stream (one subscriber, kept open)."""

    def __init__(self, endpoint: str = RGBD_ENDPOINT) -> None:
        self.endpoint = endpoint
        self.extrinsic = dict(CAMERA_EXTRINSIC)   # change if you calibrated the camera
        self._sock = None

    def _socket(self):
        if self._sock is None:
            import zmq
            sock = zmq.Context.instance().socket(zmq.SUB)
            sock.setsockopt(zmq.SUBSCRIBE, b"")
            sock.setsockopt(zmq.RCVHWM, 2)
            sock.setsockopt(zmq.LINGER, 0)
            sock.connect(self.endpoint)
            self._sock = sock
        return self._sock

    def intrinsics(self, width: int, height: int) -> Dict[str, float]:
        sx, sy = width / 640.0, height / 480.0
        k = CAMERA_K_640
        return {"fx": k["fx"] * sx, "fy": k["fy"] * sy, "cx": k["cx"] * sx, "cy": k["cy"] * sy}

    def data(self, timeout: float = 3.0) -> RGBDFrame:
        """Newest frame (waits up to timeout s).  Raises TimeoutError without a camera stream."""
        import cv2
        import zmq

        sock = self._socket()
        parts = None
        deadline = time.monotonic() + timeout
        while parts is None:
            if not sock.poll(int(max(0.0, deadline - time.monotonic()) * 1000)):
                raise TimeoutError(f"no camera frame from {self.endpoint} within {timeout:.0f} s "
                                   "(is the camera streamer running?)")
            parts = sock.recv_multipart()
            while sock.poll(0):                      # drop queued frames: keep the newest
                parts = sock.recv_multipart(zmq.NOBLOCK)
            if len(parts) < 3:
                parts = None
        rgb = cv2.imdecode(np.frombuffer(parts[0], np.uint8), cv2.IMREAD_COLOR)
        depth = None
        if parts[1] != b"0":
            raw = cv2.imdecode(np.frombuffer(parts[1], np.uint8), cv2.IMREAD_UNCHANGED)
            scale = float(np.frombuffer(parts[2][:4], "<f4")[0]) if len(parts[2]) == 4 else 0.001
            depth = raw.astype(np.float32) * scale
            if depth.shape[:2] != rgb.shape[:2]:
                depth = cv2.resize(depth, (rgb.shape[1], rgb.shape[0]), interpolation=cv2.INTER_NEAREST)
        e = self.extrinsic
        return RGBDFrame(rgb=rgb, depth=depth, stamp=time.time(), K=self.intrinsics(rgb.shape[1], rgb.shape[0]),
                         T_torso_camera=make_transform((e["x"], e["y"], e["z"]), (e["roll"], e["pitch"], e["yaw"])),
                         jpeg=bytes(parts[0]))

    def show(self, depth: bool = True) -> RGBDFrame:
        frame = self.data()
        frame.show(depth=depth)
        return frame

    def live(self, seconds: float = 30.0, depth: bool = True) -> None:
        """OpenCV window with the live stream (q closes).  Desktop only."""
        import cv2
        end = time.time() + seconds
        while time.time() < end:
            f = self.data()
            img = f.rgb if not (depth and f.depth is not None) else np.hstack([f.rgb, viz.colorize_depth(f.depth)])
            cv2.imshow("G1 camera", img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        cv2.destroyWindow("G1 camera")


class Lidar:
    """Livox MID-360 in the head.  data(): raw scan, sensor frame.  map(): SLAM cloud, map frame."""

    def __init__(self, robot: Any, topic: str = LIDAR_TOPIC) -> None:
        self._robot = robot
        self.topic = topic
        self._latest = None

    def _reader(self):
        if self._latest is None:
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            self._latest = sdk()._Latest(self.topic, PointCloud2_, lazy=True)
        return self._latest

    def data(self, timeout: float = 2.0) -> Optional[LidarScan]:
        """Newest scan (waits up to timeout s for the first one), or None."""
        deadline = time.monotonic() + timeout
        while True:
            msg, ts = self._reader().get()
            if msg is not None:
                pts, inten = decode_pointcloud2(msg)
                return LidarScan(pts, ts, self.topic, "lidar", inten)
            if time.monotonic() > deadline:
                return None
            time.sleep(0.05)

    def map(self) -> Optional[LidarScan]:
        """The newest SLAM cloud (mapping / relocation / saved global map), map frame."""
        latest = self._robot._latest_cloud_msg()
        if latest is None:
            return None
        topic, msg, ts = latest
        pts, inten = decode_pointcloud2(msg)
        return LidarScan(pts, ts, topic, "map", inten)

    def show(self, view: str = "top", **kwargs: Any) -> Optional[LidarScan]:
        scan = self.data()
        if scan is None:
            print(f"no LiDAR data on {self.topic}")
        else:
            scan.show(view=view, **kwargs)
        return scan


class IMU:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def data(self) -> Optional[Dict[str, Any]]:
        """Torso IMU: rpy (rad), gyro (rad/s), acc (m/s^2), quat (w, x, y, z), temp."""
        return self._robot.get_imus()

    def rpy_deg(self) -> Optional[Tuple[float, float, float]]:
        d = self.data() or {}
        return None if d.get("rpy") is None else tuple(math.degrees(v) for v in d["rpy"])


class Joints:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def data(self) -> Optional[Dict[str, float]]:
        """All 29 body joint angles (rad) by name."""
        got = self._robot.get_joint_positions()
        if got is None:
            return None
        q, _ts = got
        return {name: q[i] for i, name in enumerate(BODY_JOINT_NAMES) if i in q}

    def full(self) -> Optional[Dict[str, Any]]:
        """Positions, velocities, torques and temperatures as lists (index = joint id)."""
        st = self._robot.get_lowstate()
        if st is None:
            return None
        st = dict(st)
        st.pop("raw", None)
        try:
            msg = self._robot._lowstate_msg()
            st["temperatures"] = [max(int(t) for t in m.temperature) for m in list(msg.motor_state)[:29]]
        except Exception:
            pass
        st["names"] = list(BODY_JOINT_NAMES)
        return st

    def show(self) -> None:
        """Bar chart of the joint angles."""
        import matplotlib.pyplot as plt
        d = self.data() or {}
        plt.figure(figsize=(10, 4))
        plt.bar(range(len(d)), list(d.values()))
        plt.xticks(range(len(d)), list(d.keys()), rotation=90, fontsize=7)
        plt.ylabel("rad")
        plt.tight_layout()
        plt.show()


class Battery:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def data(self, timeout: float = 1.5) -> Optional[Dict[str, Any]]:
        deadline = time.monotonic() + timeout
        b = self._robot.get_battery()
        while (b is None or not (b.get("bms") or {}).get("soc")) and time.monotonic() < deadline:
            time.sleep(0.1)  # right after start the BMS topic has not been received yet
            b = self._robot.get_battery()
        if b is None:
            return None
        bms = b.get("bms") or {}
        cells = [v for v in bms.get("cell_vol") or [] if v]
        return {"soc": bms.get("soc"), "current": bms.get("current"), "voltage": b.get("power_v")
                or (sum(cells) / 1000.0 if cells else None), "cycles": bms.get("cycle"),
                "temperature": bms.get("temperature") or bms.get("bq_ntc"), "source": b.get("source", "rt/lowstate")}

    def percent(self) -> Optional[int]:
        return (self.data() or {}).get("soc")


class Odom:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def data(self) -> Optional[Dict[str, Any]]:
        """Body odometry (not the SLAM map pose -- that is g1.slam.pose())."""
        o = self._robot.get_odom()
        if o is None:
            return None
        o = dict(o)
        o.pop("raw", None)
        return o


class Mic:
    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def data(self, seconds: float = 5.0) -> List[str]:
        """What the robot's own speech recognition (rt/audio_msg) heard during the next `seconds`."""
        return [m["text"] for m in self._robot.get_mic_input(duration_s=seconds) if m.get("text")]


class Sensors:
    def __init__(self, robot: Any, rgbd_endpoint: str = RGBD_ENDPOINT, lidar_topic: str = LIDAR_TOPIC) -> None:
        self.rgbd = RGBD(rgbd_endpoint)
        self.camera = self.rgbd
        self.lidar = Lidar(robot, lidar_topic)
        self.imu = IMU(robot)
        self.joints = Joints(robot)
        self.battery = Battery(robot)
        self.odom = Odom(robot)
        self.mic = Mic(robot)

    def all(self) -> Dict[str, Any]:
        """IMU, joints, battery and odometry in one dict (no camera / LiDAR: those are big)."""
        return {"imu": self.imu.data(), "joints": self.joints.data(), "battery": self.battery.data(), "odom": self.odom.data()}
