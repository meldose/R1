"""Workstation model: coordinate frames, calibration revisions, transforms, ArUco pose estimation.

Frames (all relative to a parent, finally ``robot_base``):

    robot_base, camera, left_tcp, right_tcp, input_tray, output_tray, machine, fixture,
    extraction, start_button

``left_tcp`` / ``right_tcp`` are live (forward kinematics of the arm), the rest are stored.
A stored frame is UNCALIBRATED until a transform is recorded for it (manual entry, a taught
TCP pose, or an ArUco measurement).  Every change increments that frame's revision and the
workstation revision; trajectories record the revisions of the frames they depend on and are
invalidated when one changes (poses.py).

No workstation coordinates are shipped: every frame starts uncalibrated.
"""
from __future__ import annotations

import math
import time
from typing import Any, Sequence

from .config import CONFIG_DIR, is_calibrated, load_json, save_json, set_param, uncalibrated

FRAMES = ("robot_base", "camera", "left_tcp", "right_tcp", "input_tray", "output_tray", "machine", "fixture",
          "extraction", "start_button")
LIVE_FRAMES = ("left_tcp", "right_tcp")
STORED_FRAMES = tuple(f for f in FRAMES if f not in LIVE_FRAMES and f != "robot_base")
FRAME_SOURCES = ("manual", "taught_tcp", "aruco", "operator")

Matrix = list  # 4x4 nested list


# ---------------------------------------------------------------------------
# 4x4 homogeneous transforms (pure Python, so the tests need no numpy)
# ---------------------------------------------------------------------------

def identity() -> Matrix:
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def from_xyz_rpy(xyz: Sequence[float], rpy: Sequence[float]) -> Matrix:
    """Translation in metres, roll-pitch-yaw in radians (R = Rz(yaw) Ry(pitch) Rx(roll))."""
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
           [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
           [-sp, cp * sr, cp * cr]]
    return [rot[0] + [float(xyz[0])], rot[1] + [float(xyz[1])], rot[2] + [float(xyz[2])], [0.0, 0.0, 0.0, 1.0]]


def to_xyz_rpy(m: Matrix) -> tuple[list[float], list[float]]:
    pitch = math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0]))
    if abs(math.cos(pitch)) < 1e-9:
        roll, yaw = math.atan2(-m[1][2], m[1][1]), 0.0
    else:
        roll, yaw = math.atan2(m[2][1], m[2][2]), math.atan2(m[1][0], m[0][0])
    return [m[0][3], m[1][3], m[2][3]], [roll, pitch, yaw]


def compose(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def invert(m: Matrix) -> Matrix:
    rt = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(rt[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [rt[0] + [t[0]], rt[1] + [t[1]], rt[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def apply(m: Matrix, point: Sequence[float]) -> list[float]:
    x, y, z = (float(v) for v in point)
    return [m[i][0] * x + m[i][1] * y + m[i][2] * z + m[i][3] for i in range(3)]


def valid_matrix(m: Any) -> bool:
    try:
        if len(m) != 4 or any(len(row) != 4 for row in m):
            return False
        if any(not math.isfinite(float(v)) for row in m for v in row):
            return False
        rot = [[float(m[i][j]) for j in range(3)] for i in range(3)]
        # Orthonormal rotation, bottom row 0 0 0 1.
        for i in range(3):
            for j in range(3):
                dot = sum(rot[k][i] * rot[k][j] for k in range(3))
                if abs(dot - (1.0 if i == j else 0.0)) > 1e-3:
                    return False
        return [float(v) for v in m[3]] == [0.0, 0.0, 0.0, 1.0]
    except (TypeError, ValueError):
        return False


# ---------------------------------------------------------------------------
# Calibration store
# ---------------------------------------------------------------------------

def _default_params() -> dict[str, Any]:
    return {
        # Connector (SDO) and fixture geometry: not yet available.
        "connector_length_mm": uncalibrated("mm", "SDO connector body length"),
        "connector_width_mm": uncalibrated("mm", "SDO connector body width"),
        "connector_height_mm": uncalibrated("mm", "SDO connector body height"),
        "insertion_depth_mm": uncalibrated("mm", "travel from insert_alignment to insert_target"),
        "insertion_tolerance_mm": uncalibrated("mm", "lateral tolerance of the keyed fixture"),
        "insertion_tolerance_deg": uncalibrated("deg", "angular tolerance of the keyed fixture"),
        # Grasp verification thresholds (hand sensors): must be measured with real connectors.
        "grasp_min_force": uncalibrated("hand force units", "Inspire: min. force on thumb and index for a held connector"),
        "grasp_min_angle_gap": uncalibrated("0..1000", "Inspire: fingers stop at least this far above the closed target"),
        "dex3_grasp_min_pressure": uncalibrated("raw", "Dex3: min. tactile pressure sum for a held connector"),
        # Camera model (ArUco pose estimation).
        "camera_fx": uncalibrated("px"), "camera_fy": uncalibrated("px"), "camera_cx": uncalibrated("px"),
        "camera_cy": uncalibrated("px"), "camera_width": uncalibrated("px"), "camera_height": uncalibrated("px"),
        "tray_marker_size_m": uncalibrated("m", "edge length of the tray ArUco markers"),
    }


class Calibration:
    def __init__(self, path: Any = None) -> None:
        self.path = path or CONFIG_DIR / "workstation.json"
        data = load_json(self.path, {}) or {}
        self.revision = int(data.get("revision", 0))
        self.frames: dict[str, dict[str, Any]] = {}
        for name in STORED_FRAMES:
            stored = (data.get("frames") or {}).get(name) or {}
            self.frames[name] = {"name": name, "parent": stored.get("parent", "robot_base"),
                                 "transform": stored.get("transform") if valid_matrix(stored.get("transform")) else None,
                                 "source": stored.get("source"), "revision": int(stored.get("revision", 0)),
                                 "updated": stored.get("updated"), "note": stored.get("note", "")}
        self.params = _default_params()
        for key, value in (data.get("params") or {}).items():
            if key in self.params and isinstance(value, dict):
                self.params[key].update({k: value[k] for k in ("value", "calibrated", "source", "updated", "note") if k in value})
        # Which ArUco pattern (dashboard "ArUco patterns" section) marks which tray, and the
        # tray-frame pose of each marker id (for solvePnP).  Empty until configured.
        self.markers: dict[str, Any] = data.get("markers") or {"input_tray": {"pattern": None, "marker_poses": {}},
                                                               "output_tray": {"pattern": None, "marker_poses": {}}}

    def save(self) -> None:
        save_json(self.path, {"revision": self.revision, "frames": self.frames, "params": self.params,
                              "markers": self.markers, "saved": time.strftime("%Y-%m-%d %H:%M:%S")})

    # -- frames --------------------------------------------------------------
    def frame_calibrated(self, name: str) -> bool:
        if name == "robot_base" or name in LIVE_FRAMES:
            return True
        return self.frames[name]["transform"] is not None

    def frame_revision(self, name: str) -> int:
        return 0 if name == "robot_base" or name in LIVE_FRAMES else int(self.frames[name]["revision"])

    def set_frame(self, name: str, transform: Matrix | None, source: str, parent: str = "robot_base", note: str = "") -> dict[str, Any]:
        if name not in STORED_FRAMES:
            raise ValueError(f"{name} is not a stored frame ({', '.join(STORED_FRAMES)})")
        if parent not in FRAMES or parent in LIVE_FRAMES or parent == name:
            raise ValueError(f"invalid parent frame {parent!r}")
        if transform is not None and not valid_matrix(transform):
            raise ValueError("transform must be a valid 4x4 homogeneous matrix (orthonormal rotation)")
        if source not in FRAME_SOURCES:
            raise ValueError(f"source must be one of {FRAME_SOURCES}")
        self.revision += 1
        frame = self.frames[name]
        frame.update(transform=[[float(v) for v in row] for row in transform] if transform is not None else None,
                     source=source if transform is not None else None, parent=parent, revision=self.revision,
                     updated=time.strftime("%Y-%m-%d %H:%M:%S"), note=note)
        self.save()
        return frame

    def to_base(self, name: str) -> Matrix | None:
        """robot_base <- frame, or None if any frame in the chain is uncalibrated."""
        if name == "robot_base":
            return identity()
        chain, seen = [], set()
        while name != "robot_base":
            if name in seen or name in LIVE_FRAMES:
                return None
            seen.add(name)
            frame = self.frames.get(name)
            if frame is None or frame["transform"] is None:
                return None
            chain.append(frame["transform"])
            name = frame["parent"]
        out = identity()
        for m in reversed(chain):
            out = compose(out, m)
        return out

    def transform_point(self, point: Sequence[float], src: str, dst: str) -> list[float]:
        a, b = self.to_base(src), self.to_base(dst)
        if a is None or b is None:
            missing = [f for f in (src, dst) if self.to_base(f) is None]
            raise ValueError(f"frame(s) not calibrated: {', '.join(missing)}")
        return apply(compose(invert(b), a), point)

    # -- parameters ------------------------------------------------------------
    def set_param(self, key: str, value: Any, source: str = "operator") -> dict[str, Any]:
        if key not in self.params:
            raise ValueError(f"unknown calibration parameter {key!r}")
        number = None if value in (None, "") else float(value)
        if number is not None and not math.isfinite(number):
            raise ValueError(f"{key} must be a finite number")
        self.params[key] = set_param(self.params[key], number, source)
        self.revision += 1
        self.save()
        return self.params[key]

    def param(self, key: str) -> float | None:
        p = self.params.get(key)
        return float(p["value"]) if is_calibrated(p) else None

    def set_marker_config(self, tray: str, pattern: str | None, marker_poses: dict[str, Any] | None = None) -> None:
        if tray not in ("input_tray", "output_tray"):
            raise ValueError("tray must be input_tray or output_tray")
        entry = {"pattern": pattern or None, "marker_poses": dict(self.markers.get(tray, {}).get("marker_poses") or {})}
        if marker_poses is not None:
            clean = {}
            for marker_id, xyz in marker_poses.items():
                if not (isinstance(xyz, (list, tuple)) and len(xyz) == 3):
                    raise ValueError("marker pose = [x, y, z] of the marker centre in the tray frame (m)")
                clean[str(int(marker_id))] = [float(v) for v in xyz]
            entry["marker_poses"] = clean
        self.markers[tray] = entry
        self.save()

    # -- status ------------------------------------------------------------------
    def status(self) -> dict[str, Any]:
        frames = []
        for name in FRAMES:
            if name == "robot_base":
                frames.append({"name": name, "calibrated": True, "source": "reference", "revision": 0, "live": False})
            elif name in LIVE_FRAMES:
                frames.append({"name": name, "calibrated": True, "source": "forward kinematics (live)", "revision": 0, "live": True})
            else:
                f = self.frames[name]
                xyz_rpy = to_xyz_rpy(f["transform"]) if f["transform"] else None
                frames.append({"name": name, "calibrated": f["transform"] is not None, "source": f["source"],
                               "parent": f["parent"], "revision": f["revision"], "updated": f["updated"], "live": False,
                               "xyz": [round(v, 4) for v in xyz_rpy[0]] if xyz_rpy else None,
                               "rpy_deg": [round(math.degrees(v), 2) for v in xyz_rpy[1]] if xyz_rpy else None,
                               "note": f.get("note", "")})
        missing = [f["name"] for f in frames if not f["calibrated"]]
        params_missing = [k for k, v in self.params.items() if not is_calibrated(v)]
        return {"revision": self.revision, "frames": frames, "missing_frames": missing, "params": self.params,
                "missing_params": params_missing, "markers": self.markers, "camera_model": self.camera_model() is not None}

    # -- ArUco ---------------------------------------------------------------------
    def camera_model(self) -> dict[str, float] | None:
        keys = ("camera_fx", "camera_fy", "camera_cx", "camera_cy", "camera_width", "camera_height")
        values = {k: self.param(k) for k in keys}
        return None if any(v is None for v in values.values()) else values  # type: ignore[return-value]

    def localize_tray(self, tray: str, markers: list[dict[str, Any]]) -> dict[str, Any]:
        """Tray pose in the camera frame from the dashboard's ArUco detections (normalized quads).

        Needs: the tray's pattern name, the marker size, the camera model and the tray-frame
        position of the seen markers.  Returns {"ok": False, "missing": [...]} otherwise.
        The pose is in the *camera* frame; robot_base needs the calibrated ``camera`` frame."""
        cfg = self.markers.get(tray) or {}
        missing = []
        if not cfg.get("pattern"):
            missing.append(f"ArUco pattern for {tray}")
        size = self.param("tray_marker_size_m")
        if size is None:
            missing.append("tray_marker_size_m")
        cam = self.camera_model()
        if cam is None:
            missing.append("camera intrinsics (camera_fx/fy/cx/cy/width/height)")
        seen = next((m for m in markers if m.get("name") == cfg.get("pattern")), None) if cfg.get("pattern") else None
        if cfg.get("pattern") and seen is None:
            return {"ok": False, "detected": False, "missing": missing, "message": f"pattern {cfg['pattern']} not in view"}
        poses = cfg.get("marker_poses") or {}
        if seen is not None and not any(str(i) in poses for i in seen.get("ids", [])):
            missing.append("tray-frame positions of the seen marker ids")
        if missing:
            return {"ok": False, "detected": seen is not None, "missing": missing,
                    "ids": (seen or {}).get("ids", []), "message": "tray markers seen, pose not estimable: " + ", ".join(missing)
                    if seen is not None else "not configured: " + ", ".join(missing)}
        try:
            import cv2
            import numpy as np
        except ImportError:
            return {"ok": False, "detected": True, "missing": ["numpy / opencv"], "message": "pose estimation needs numpy and OpenCV"}
        half = size / 2.0
        obj, img = [], []
        for marker_id, quad in zip(seen["ids"], seen["quads"]):
            centre = poses.get(str(marker_id))
            if centre is None:
                continue
            cx, cy, cz = centre
            # Marker corners in the tray frame (marker plane = tray plane, ArUco corner order).
            obj += [[cx - half, cy + half, cz], [cx + half, cy + half, cz], [cx + half, cy - half, cz], [cx - half, cy - half, cz]]
            img += [[u * cam["camera_width"], v * cam["camera_height"]] for u, v in quad]
        K = np.array([[cam["camera_fx"], 0, cam["camera_cx"]], [0, cam["camera_fy"], cam["camera_cy"]], [0, 0, 1]], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(np.array(obj, dtype=np.float64), np.array(img, dtype=np.float64), K, None)
        if not ok:
            return {"ok": False, "detected": True, "missing": [], "message": "solvePnP failed"}
        rot, _ = cv2.Rodrigues(rvec)
        m = [[float(rot[i][0]), float(rot[i][1]), float(rot[i][2]), float(tvec[i][0])] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]
        projected, _ = cv2.projectPoints(np.array(obj, dtype=np.float64), rvec, tvec, K, None)
        err = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - np.array(img)) ** 2, axis=1))))
        out = {"ok": True, "detected": True, "camera_T_tray": m, "reprojection_error_px": round(err, 2),
               "markers_used": len(obj) // 4, "message": f"tray pose from {len(obj) // 4} marker(s), {err:.1f} px reprojection error"}
        cam_base = self.to_base("camera")
        if cam_base is not None:
            out["base_T_tray"] = compose(cam_base, m)
        else:
            out["message"] += " (camera frame not calibrated: no robot_base pose)"
        return out
