#!/usr/bin/env python3
"""Top-down grasping from the workbench pose: desk perception + grasp planning.

Pure numpy / OpenCV, no robot needed (unit-testable, used by workbench_app.py).

Frames: torso frame of the G1 (the arm FK base), x forward, y LEFT, z up, metres.
Hand frame (hand_pose_navigation.arm_fk, palm link): x along the fingers; with
the palm facing down the hand y axis points up for the left hand and down for
the right hand (the palm normal is -y left / +y right), z is horizontal.  The
"workbench" pose taught in ../WBC/ik_pose_cli_v3.py has exactly this
orientation (both palms down, fingers forward, palms at about x 0.10, y +-0.23,
z 0.21), so it is the natural start for a grasp from above.

Pipeline (GraspPlanner.plan):
  1. object estimate from the depth points above the desk plane: centre, top
     height, footprint long axis (PCA), size
  2. candidate hand yaws: fingers across the long axis (wrap), +- offsets, and
     for round objects the natural forward / shoulder directions; candidate
     finger pitch (0 = level, >0 = fingertips lower); left / right arm
  3. per candidate: IK of the grasp pose (palm above the object top, object
     under the fingers) and the pre-grasp pose (approach_height above),
     scored by joint travel from the workbench, joint-limit margin and the
     yaw deviation from the preferred grasp axis
  4. best candidate -> dense joint path: workbench -> pre-grasp (transit,
     Cartesian, checked against the desk), pre-grasp -> grasp (vertical
     descent), grasp -> lift, lift -> workbench (retreat)
"""
from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
G1_DIR = HERE.parent
for _p in (HERE, G1_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from hand_pose_navigation.arm_fk import (  # noqa: E402
    JOINT_LIMITS, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, ArmFK, _LEFT_SHOULDER_IN_BASE, _RIGHT_SHOULDER_IN_BASE,
)

WAIST_JOINTS = [12, 13, 14]
UPPER_BODY_JOINTS = WAIST_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ARM_JOINTS = {"left": LEFT_ARM_JOINTS, "right": RIGHT_ARM_JOINTS}
SHOULDER = {"left": np.asarray(_LEFT_SHOULDER_IN_BASE, float), "right": np.asarray(_RIGHT_SHOULDER_IN_BASE, float)}
ARM_REACH_M = 0.40            # shoulder -> palm link, arm straight (URDF)
WBC_POSE_FILE = Path(os.environ.get("G1_WBC_POSE_FILE") or G1_DIR / "WBC" / "saved_ik_pose_cli_v3_poses.json")
WORKBENCH_POSE = os.environ.get("G1_WORKBENCH_POSE", "workbench")


# ---------------------------------------------------------------------------
# saved poses (ik_pose_cli_v3 format)
# ---------------------------------------------------------------------------

def load_wbc_poses(path: Path = WBC_POSE_FILE) -> Dict[str, Dict[int, float]]:
    """{name: {joint id: q}} with arm and waist joints, as ik_pose_cli_v3.py saves them."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    out: Dict[str, Dict[int, float]] = {}
    for p in data.get("poses", []):
        if not isinstance(p, dict) or "name" not in p or not isinstance(p.get("arm_joints"), dict):
            continue
        q = {int(j): float(v) for j, v in p["arm_joints"].items()}
        q.update({int(j): float(v) for j, v in (p.get("waist_joints") or {}).items()})
        out[str(p["name"])] = q
    return out


def save_wbc_pose(name: str, pose: Dict[int, float], path: Path = WBC_POSE_FILE) -> None:
    """Append / replace a pose in the ik_pose_cli_v3 file (keeps its sequence list)."""
    from datetime import datetime, timezone
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = {"poses": [], "sequence": []}
    entry = {"arm_joints": {str(j): float(pose[j]) for j in LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS if j in pose},
             "name": str(name), "saved_at": datetime.now(timezone.utc).isoformat(),
             "waist_joints": {str(j): float(pose[j]) for j in WAIST_JOINTS if j in pose}}
    poses = [p for p in data.get("poses", []) if p.get("name") != name]
    poses.append(entry)
    data["poses"] = poses
    data.setdefault("sequence", [])
    Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")


def arm_q(pose: Dict[int, float], side: str) -> np.ndarray:
    return np.array([float(pose[j]) for j in ARM_JOINTS[side]], dtype=np.float64)


# ---------------------------------------------------------------------------
# small geometry helpers
# ---------------------------------------------------------------------------

def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def palm_down_rotation(side: str, yaw: float, finger_pitch: float = 0.0) -> np.ndarray:
    """Palm facing down, fingers pointing at `yaw` (rad, about +z, 0 = forward), tilted
    down by `finger_pitch` (rad, >0 = fingertips lower)."""
    up = 1.0 if side == "left" else -1.0
    R0 = np.column_stack([[1.0, 0.0, 0.0], [0.0, 0.0, up], np.cross([1.0, 0.0, 0.0], [0.0, 0.0, up])])
    return rot_z(yaw) @ rot_y(finger_pitch) @ R0


def palm_normal(side: str, R: np.ndarray) -> np.ndarray:
    """Unit vector out of the palm (where the fingers close to)."""
    return -R[:, 1] if side == "left" else R[:, 1]


def finger_yaw(R: np.ndarray) -> float:
    return math.atan2(R[1, 0], R[0, 0])


def rot_error(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def slerp_R(Ra: np.ndarray, Rb: np.ndarray, t: float) -> np.ndarray:
    Rd = Ra.T @ Rb
    angle = rot_error(Ra, Rb)
    if angle < 1e-6:
        return Ra.copy()
    axis = np.array([Rd[2, 1] - Rd[1, 2], Rd[0, 2] - Rd[2, 0], Rd[1, 0] - Rd[0, 1]])
    n = np.linalg.norm(axis)
    if n < 1e-9:  # 180 deg: any perpendicular axis
        w, v = np.linalg.eigh(Rd + Rd.T)
        axis = v[:, int(np.argmax(w))]
    else:
        axis = axis / n
    a = angle * t
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return Ra @ (np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * (K @ K))


def make_T(R: np.ndarray, p: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(p, dtype=np.float64)
    return T


# ---------------------------------------------------------------------------
# perception: desk plane and objects on it
# ---------------------------------------------------------------------------

@dataclass
class Workspace:
    """Where objects are looked for (torso frame, m)."""
    x: Tuple[float, float] = (0.08, 0.75)
    y: Tuple[float, float] = (-0.55, 0.55)
    z: Tuple[float, float] = (-0.60, 0.35)


@dataclass
class ObjectEstimate:
    center: List[float]                 # footprint centre at the top height (torso frame)
    top_z: float
    table_z: float
    yaw: float                          # long axis of the footprint (rad, mod pi)
    length: float                       # extent along the long axis (visible part)
    width: float                        # extent across
    height: float
    n_points: int
    label: str = "object"
    score: float = 1.0
    box: Optional[List[int]] = None     # image box (x1, y1, x2, y2) if known
    source: str = "depth"

    @property
    def roundish(self) -> bool:
        return self.length < 1.35 * max(self.width, 1e-3)

    def to_json(self) -> Dict[str, Any]:
        d = asdict(self)
        d.update(center=[round(v, 4) for v in self.center], yaw_deg=round(math.degrees(self.yaw), 1),
                 top_z=round(self.top_z, 4), table_z=round(self.table_z, 4), length=round(self.length, 4),
                 width=round(self.width, 4), height=round(self.height, 4), yaw=round(self.yaw, 4))
        return d


def frame_points(depth: np.ndarray, K: Dict[str, float], T_torso_camera: np.ndarray, stride: int = 2,
                 max_depth: float = 2.0) -> Tuple[np.ndarray, np.ndarray]:
    """Depth image -> ((N, 3) torso-frame points, (N, 2) pixel u, v)."""
    d = depth[::stride, ::stride].astype(np.float64)
    vs, us = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.12) & (d < max_depth)
    z = d[ok]
    u, v = us[ok].astype(np.float64), vs[ok].astype(np.float64)
    pc = np.column_stack([(u - K["cx"]) * z / K["fx"], (v - K["cy"]) * z / K["fy"], z])
    pts = pc @ T_torso_camera[:3, :3].T + T_torso_camera[:3, 3]
    return pts, np.column_stack([u, v])


def project_points(points: np.ndarray, K: Dict[str, float], T_torso_camera: np.ndarray) -> np.ndarray:
    """Torso-frame points -> (N, 2) pixels (NaN behind the camera)."""
    T_ct = np.linalg.inv(T_torso_camera)
    pc = np.asarray(points, float).reshape(-1, 3) @ T_ct[:3, :3].T + T_ct[:3, 3]
    out = np.full((pc.shape[0], 2), np.nan)
    ok = pc[:, 2] > 0.05
    out[ok, 0] = K["fx"] * pc[ok, 0] / pc[ok, 2] + K["cx"]
    out[ok, 1] = K["fy"] * pc[ok, 1] / pc[ok, 2] + K["cy"]
    return out


def arm_proxy_points(pose: Dict[int, float], fingers_m: float = 0.13) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Segments (elbow-wrist, wrist-palm, palm-fingertips) of both arms for masking them out of the cloud."""
    segs = []
    for side in ("left", "right"):
        try:
            fk = _fk(side)
            q = arm_q(pose, side)
            elbow = fk.compute_arm_partial(q, 4)[:3, 3]
            wrist = fk.compute_arm_partial(q, 5)[:3, 3]
            T = fk.compute_arm(q)
            palm = T[:3, 3]
            tip = palm + T[:3, 0] * fingers_m
            segs += [(elbow, wrist), (wrist, palm), (palm, tip)]
        except (KeyError, ValueError):
            continue
    return segs


def mask_segments(points: np.ndarray, segments: Sequence[Tuple[np.ndarray, np.ndarray]], radius: float = 0.07) -> np.ndarray:
    """True for points farther than radius from every segment."""
    keep = np.ones(len(points), dtype=bool)
    for a, b in segments:
        ab = b - a
        L2 = float(ab @ ab) or 1e-9
        t = np.clip((points - a) @ ab / L2, 0.0, 1.0)
        dist = np.linalg.norm(points - (a + t[:, None] * ab), axis=1)
        keep &= dist > radius
    return keep


def estimate_table_z(points: np.ndarray, ws: Workspace = Workspace(), bin_m: float = 0.01,
                     min_points: int = 150) -> Optional[float]:
    """Height of the desk: the highest densely populated horizontal layer in the workspace.

    Objects on the desk are small (few points per height bin), walls spread
    over many bins, the floor (if visible) is lower than the desk."""
    p = points[(points[:, 0] > ws.x[0]) & (points[:, 0] < ws.x[1]) & (points[:, 1] > ws.y[0]) & (points[:, 1] < ws.y[1])
               & (points[:, 2] > ws.z[0]) & (points[:, 2] < ws.z[1])]
    if len(p) < min_points:
        return None
    lo, hi = float(p[:, 2].min()), float(p[:, 2].max())
    edges = np.arange(lo, hi + bin_m, bin_m)
    if len(edges) < 2:
        return float(np.median(p[:, 2]))
    hist, edges = np.histogram(p[:, 2], bins=edges)
    hist = hist + np.concatenate([[0], hist[:-1]]) // 2 + np.concatenate([hist[1:], [0]]) // 2  # tolerate a tilted desk
    peak = int(hist.max())
    need = max(min_points, int(0.30 * peak))
    for i in range(len(hist) - 1, -1, -1):
        if hist[i] >= need and (i + 1 >= len(hist) or hist[i] >= hist[i + 1]):
            c = 0.5 * (edges[i] + edges[i + 1])
            near = p[np.abs(p[:, 2] - c) < 1.5 * bin_m, 2]
            return float(np.median(near)) if near.size else float(c)
    return None


def _footprint(pts: np.ndarray, table_z: float, label: str = "object", score: float = 1.0,
               box: Optional[Sequence[int]] = None, source: str = "depth") -> ObjectEstimate:
    xy = pts[:, :2]
    mean = xy.mean(axis=0)
    cov = np.cov((xy - mean).T) if len(xy) > 2 else np.eye(2) * 1e-6
    w, v = np.linalg.eigh(cov)
    major = v[:, int(np.argmax(w))]
    minor = np.array([-major[1], major[0]])
    a, b = (xy - mean) @ major, (xy - mean) @ minor
    a_lo, a_hi = np.percentile(a, [3, 97])
    b_lo, b_hi = np.percentile(b, [3, 97])
    center_xy = mean + major * 0.5 * (a_lo + a_hi) + minor * 0.5 * (b_lo + b_hi)
    top = float(np.percentile(pts[:, 2], 95))
    yaw = math.atan2(major[1], major[0])
    if yaw > math.pi / 2:
        yaw -= math.pi
    elif yaw <= -math.pi / 2:
        yaw += math.pi
    return ObjectEstimate(center=[float(center_xy[0]), float(center_xy[1]), top], top_z=top, table_z=float(table_z),
                          yaw=float(yaw), length=float(a_hi - a_lo), width=float(b_hi - b_lo),
                          height=float(top - table_z), n_points=int(len(pts)), label=label, score=float(score),
                          box=[int(v) for v in box] if box is not None else None, source=source)


def _components(pts: np.ndarray, cell: float, min_cells: int) -> List[np.ndarray]:
    """Index arrays of the connected footprints (xy grid) of pts, largest first."""
    import cv2
    if len(pts) == 0:
        return []
    x0, y0 = pts[:, 0].min(), pts[:, 1].min()
    ix = ((pts[:, 0] - x0) / cell).astype(int)
    iy = ((pts[:, 1] - y0) / cell).astype(int)
    grid = np.zeros((iy.max() + 1, ix.max() + 1), np.uint8)
    grid[iy, ix] = 1
    grid = cv2.dilate(grid, np.ones((3, 3), np.uint8))
    n, labels = cv2.connectedComponents(grid, connectivity=8)
    lab = labels[iy, ix]
    out = []
    for k in range(1, n):
        idx = np.nonzero(lab == k)[0]
        cells = len(set(zip(ix[idx].tolist(), iy[idx].tolist())))
        if cells >= min_cells:
            out.append(idx)
    out.sort(key=len, reverse=True)
    return out


def find_desk_objects(points: np.ndarray, table_z: float, ws: Workspace = Workspace(), min_height: float = 0.012,
                      max_height: float = 0.35, cell: float = 0.01, min_cells: int = 5,
                      max_footprint: float = 0.35) -> List[ObjectEstimate]:
    """Every separate thing standing on the desk (no detector, no keyword)."""
    p = points[(points[:, 0] > ws.x[0]) & (points[:, 0] < ws.x[1]) & (points[:, 1] > ws.y[0]) & (points[:, 1] < ws.y[1])
               & (points[:, 2] > table_z + min_height) & (points[:, 2] < table_z + max_height)]
    out = []
    for idx in _components(p, cell, min_cells):
        est = _footprint(p[idx], table_z)
        if est.length <= max_footprint and est.width <= max_footprint:
            out.append(est)
    out.sort(key=lambda o: math.hypot(o.center[0], o.center[1]))
    return out


def object_in_box(points: np.ndarray, uv: np.ndarray, box: Sequence[float], table_z: float, label: str = "object",
                  score: float = 1.0, min_height: float = 0.01, cell: float = 0.01) -> Optional[ObjectEstimate]:
    """The object a detector box points at: its points above the desk, largest connected footprint."""
    x1, y1, x2, y2 = box
    inside = (uv[:, 0] >= x1) & (uv[:, 0] <= x2) & (uv[:, 1] >= y1) & (uv[:, 1] <= y2)
    p = points[inside & (points[:, 2] > table_z + min_height) & (points[:, 2] < table_z + 0.40)]
    comps = _components(p, cell, 3)
    if not comps:
        return None
    return _footprint(p[comps[0]], table_z, label=label, score=score, box=[int(v) for v in box], source="detector")


def object_at_pixel(objects: Sequence[ObjectEstimate], point: np.ndarray, max_dist: float = 0.06) -> Optional[int]:
    """Index of the desk object nearest to a clicked torso-frame point."""
    best, best_d = None, max_dist
    for i, o in enumerate(objects):
        d = math.hypot(o.center[0] - point[0], o.center[1] - point[1]) - 0.5 * max(o.width, o.length) * 0.5
        if d < best_d:
            best, best_d = i, d
    return best


# ---------------------------------------------------------------------------
# kinematics
# ---------------------------------------------------------------------------

_FK: Dict[str, ArmFK] = {}


def _fk(side: str) -> ArmFK:
    if side not in _FK:
        _FK[side] = ArmFK(side, "urdf")
    return _FK[side]


def fk_T(side: str, q: np.ndarray) -> np.ndarray:
    return _fk(side).compute_arm(np.asarray(q, dtype=np.float64))


def limit_margin(side: str, q: np.ndarray) -> float:
    """Smallest distance (rad) of any joint to its limit."""
    lim = np.array(JOINT_LIMITS[side], dtype=np.float64)
    return float(np.min(np.minimum(q - lim[:, 0], lim[:, 1] - q)))


def rotvec_error(R_des: np.ndarray, R_cur: np.ndarray) -> np.ndarray:
    """Rotation vector (base frame) turning R_cur onto R_des; exact for large angles too."""
    Re = R_des @ R_cur.T
    angle = rot_error(np.eye(3), Re)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    s = np.linalg.norm(v)
    if angle < 1e-6:
        return 0.5 * v
    if s < 1e-9:  # 180 deg
        w, vec = np.linalg.eigh(Re + Re.T)
        return vec[:, int(np.argmax(w))] * angle
    return v / s * angle


class IK:
    """Full-pose damped least squares IK on the URDF arm chain (hand_pose_navigation.arm_fk).

    Like hand_pose_navigation.arm_ik's DLS, but with an exact rotation error
    (the arm_ik error is sin-based and stalls near 180 deg), an early exit
    when it stops improving (a miss costs ~30 ms instead of ~250 ms) and an
    explicit acceptance check."""

    def __init__(self, side: str, pos_tol: float = 0.006, rot_tol: float = math.radians(6.0), max_iter: int = 70,
                 damping: float = 0.05) -> None:
        self.side = side
        self.pos_tol, self.rot_tol = pos_tol, rot_tol
        self.max_iter, self.damping = max_iter, damping
        lim = np.array(JOINT_LIMITS[side], dtype=np.float64)
        self.lo, self.hi = lim[:, 0], lim[:, 1]
        self.calls = 0

    def _err(self, T: np.ndarray, q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        Tq = fk_T(self.side, q)
        return np.concatenate([T[:3, 3] - Tq[:3, 3], 0.5 * rotvec_error(T[:3, :3], Tq[:3, :3])]), Tq

    def _dls(self, T: np.ndarray, q: np.ndarray) -> Tuple[np.ndarray, float, float]:
        q = np.clip(q, self.lo, self.hi)
        best_q, best_score, stall = q, float("inf"), 0
        for _ in range(self.max_iter):
            e, Tq = self._err(T, q)
            pe = float(np.linalg.norm(e[:3]))
            re = rot_error(Tq[:3, :3], T[:3, :3])
            score = pe + 0.05 * re
            if score < best_score - 2e-4:
                best_q, best_score, stall = q, score, 0
            else:
                stall += 1
                if stall >= 8:
                    break
            if pe <= 0.6 * self.pos_tol and re <= 0.6 * self.rot_tol:
                return q, pe, re
            J = np.zeros((6, 7))
            h = 1e-5
            for i in range(7):
                dq = q.copy()
                dq[i] += h
                ei, _ = self._err(T, dq)
                J[:, i] = (e - ei) / h      # d(pose)/dq = -d(err)/dq
            dq = J.T @ np.linalg.solve(J @ J.T + self.damping ** 2 * np.eye(6), e)
            n = float(np.linalg.norm(dq))
            if n > 0.3:
                dq *= 0.3 / n
            q = np.clip(q + dq, self.lo, self.hi)
        Tq = fk_T(self.side, best_q)
        return best_q, float(np.linalg.norm(T[:3, 3] - Tq[:3, 3])), rot_error(Tq[:3, :3], T[:3, :3])

    def solve(self, T: np.ndarray, seeds: Sequence[np.ndarray]) -> Tuple[Optional[np.ndarray], float, float]:
        """(q or None, position error, rotation error) of the best seed."""
        best: Tuple[Optional[np.ndarray], float, float] = (None, float("inf"), float("inf"))
        for seed in seeds:
            self.calls += 1
            q, pe, re = self._dls(T, np.asarray(seed, dtype=np.float64).copy())
            if pe <= self.pos_tol and re <= self.rot_tol:
                return q, pe, re
            if pe + 0.05 * re < best[1] + 0.05 * best[2]:
                best = (None, pe, re)
        return best


# ---------------------------------------------------------------------------
# planning
# ---------------------------------------------------------------------------

@dataclass
class GraspConfig:
    # geometry of the grasp (Inspire RH56 defaults; tune on the robot)
    grasp_forward_m: float = 0.045        # object centre this far along the fingers from the palm link
    grasp_lateral_m: float = 0.0          # ... and this far sideways (hand z)
    palm_above_top_m: float = 0.015       # palm link this far above the object top when closing
    palm_min_above_table_m: float = 0.045 # never lower the palm link below desk + this
    approach_height_m: float = 0.10       # pre-grasp: this far above the grasp pose
    min_clear_top_m: float = 0.07         # pre-grasp palm at least this above the object top
    lift_m: float = 0.10
    # candidates
    yaw_offsets_deg: Tuple[float, ...] = (0.0, 20.0, -20.0, 40.0, -40.0)
    finger_pitch_deg: Tuple[float, ...] = (0.0, 20.0)
    level_palm: bool = True               # False: keep the workbench pose's own palm tilt
    side: str = "auto"                    # "auto", "left", "right"
    max_yaw_from_forward_deg: float = 100.0
    # path
    transit_step_m: float = 0.03
    descend_step_m: float = 0.015
    rot_step_rad: float = 0.15
    max_joint_jump_rad: float = 0.30
    table_clearance_m: float = 0.025      # hand proxy points above the desk during transit / retreat
    return_to_workbench: bool = True
    max_candidates_full_path: int = 4

    def update(self, values: Dict[str, Any]) -> None:
        for k, v in values.items():
            if not hasattr(self, k):
                raise KeyError(f"unknown grasp setting {k!r}")
            cur = getattr(self, k)
            if isinstance(cur, tuple):
                v = tuple(float(x) for x in (v if isinstance(v, (list, tuple)) else str(v).split(",")) if str(x).strip())
            elif isinstance(cur, bool):
                v = v if isinstance(v, bool) else str(v).lower() in ("1", "true", "yes", "on")
            elif isinstance(cur, float):
                v = float(v)
            elif isinstance(cur, int):
                v = int(float(v))
            setattr(self, k, v)


@dataclass
class Candidate:
    side: str
    yaw: float
    pitch: float
    T_grasp: np.ndarray
    T_pre: np.ndarray
    q_grasp: Optional[np.ndarray] = None
    q_pre: Optional[np.ndarray] = None
    cost: float = float("inf")
    reason: str = ""

    def summary(self) -> Dict[str, Any]:
        return {"side": self.side, "yaw_deg": round(math.degrees(self.yaw), 1), "pitch_deg": round(math.degrees(self.pitch), 1),
                "cost": None if not math.isfinite(self.cost) else round(self.cost, 3), "ok": self.q_grasp is not None,
                "reason": self.reason, "grasp_xyz": [round(v, 3) for v in self.T_grasp[:3, 3]]}


@dataclass
class GraspPlan:
    ok: bool
    side: str = ""
    object: Optional[ObjectEstimate] = None
    message: str = ""
    yaw: float = 0.0
    pitch: float = 0.0
    T_start: Optional[np.ndarray] = None
    T_pre: Optional[np.ndarray] = None
    T_grasp: Optional[np.ndarray] = None
    T_lift: Optional[np.ndarray] = None
    segments: Dict[str, List[np.ndarray]] = field(default_factory=dict)  # name -> arm joint waypoints (7,)
    start_pose: Dict[int, float] = field(default_factory=dict)            # full upper body at the start
    candidates: List[Dict[str, Any]] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    ik_calls: int = 0
    seconds: float = 0.0

    def palm_path(self) -> List[List[float]]:
        """Palm positions along all segments (for drawing)."""
        out = []
        for name in ("transit", "descend", "lift", "retreat"):
            for q in self.segments.get(name, []):
                out.append([float(v) for v in fk_T(self.side, q)[:3, 3]])
        return out

    def to_json(self) -> Dict[str, Any]:
        def T(x):
            if x is None:
                return None
            return {"xyz": [round(float(v), 4) for v in x[:3, 3]], "finger_yaw_deg": round(math.degrees(finger_yaw(x[:3, :3])), 1)}
        return {"ok": self.ok, "side": self.side, "message": self.message, "object": self.object.to_json() if self.object else None,
                "yaw_deg": round(math.degrees(self.yaw), 1), "pitch_deg": round(math.degrees(self.pitch), 1),
                "start": T(self.T_start), "pre_grasp": T(self.T_pre), "grasp": T(self.T_grasp), "lift": T(self.T_lift),
                "segments": {k: len(v) for k, v in self.segments.items()}, "candidates": self.candidates,
                "warnings": self.warnings, "ik_calls": self.ik_calls, "seconds": round(self.seconds, 2),
                "palm_path": [[round(v, 4) for v in p] for p in self.palm_path()] if self.ok else []}


class GraspPlanner:
    def __init__(self, cfg: Optional[GraspConfig] = None) -> None:
        self.cfg = cfg or GraspConfig()
        self._ik: Dict[str, IK] = {}

    def ik(self, side: str) -> IK:
        if side not in self._ik:
            self._ik[side] = IK(side)
        return self._ik[side]

    # -- candidate poses ---------------------------------------------------------
    def preferred_yaws(self, obj: ObjectEstimate, side: str) -> List[Tuple[float, float]]:
        """(yaw, preference cost) of the finger direction; fingers across the long axis wrap the object."""
        base: List[float] = []
        across = wrap(obj.yaw + math.pi / 2)
        for a in (across, wrap(across + math.pi)):
            base.append(a)
        if obj.roundish:  # any direction works: also straight forward and from the shoulder
            sh = SHOULDER[side]
            base += [0.0, math.atan2(obj.center[1] - sh[1], obj.center[0] - sh[0])]
        out: List[Tuple[float, float]] = []
        limit = math.radians(self.cfg.max_yaw_from_forward_deg)
        for i, b in enumerate(base):
            for off in self.cfg.yaw_offsets_deg:
                yaw = wrap(b + math.radians(off))
                if abs(yaw) > limit:
                    continue
                # fingers pointing across the body (left hand to the right) are awkward
                inward = -yaw if side == "left" else yaw
                pref = abs(math.radians(off)) * (0.15 if obj.roundish else 0.6) + 0.25 * max(0.0, inward - 0.5)
                if any(abs(wrap(yaw - y)) < math.radians(5) for y, _ in out):
                    continue
                out.append((yaw, pref + (0.05 if i >= 2 else 0.0)))
        return out

    def grasp_pose(self, obj: ObjectEstimate, side: str, yaw: float, pitch: float, R_ref: Optional[np.ndarray] = None) -> np.ndarray:
        c = self.cfg
        if c.level_palm or R_ref is None:
            R = palm_down_rotation(side, yaw, pitch)
        else:
            R = rot_z(yaw - finger_yaw(R_ref)) @ R_ref @ rot_y(pitch)
        z = max(obj.top_z + c.palm_above_top_m, obj.table_z + c.palm_min_above_table_m)
        # the object centre is grasp_forward_m along the (horizontal) finger direction from the palm
        fwd = np.array([R[0, 0], R[1, 0], 0.0])
        fwd /= max(1e-9, np.linalg.norm(fwd))
        lat = np.array([-fwd[1], fwd[0], 0.0])
        p = np.array([obj.center[0], obj.center[1], z]) - fwd * c.grasp_forward_m - lat * c.grasp_lateral_m
        return make_T(R, p)

    def hand_points(self, side: str, q: np.ndarray, fingers_m: float = 0.12) -> np.ndarray:
        T = fk_T(side, q)
        palm, x = T[:3, 3], T[:3, 0]
        n = palm_normal(side, T[:3, :3])
        return np.array([palm + n * 0.03, palm + x * fingers_m + n * 0.02, palm + x * 0.5 * fingers_m + n * 0.03])

    # -- path pieces -------------------------------------------------------------------
    def cartesian(self, side: str, q0: np.ndarray, T0: np.ndarray, T1: np.ndarray, step_m: float,
                  table_z: Optional[float], clearance: Optional[float]) -> Tuple[Optional[List[np.ndarray]], str]:
        """Joint waypoints that move the palm on a straight line (rotation slerped) from T0 to T1."""
        dist = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]))
        ang = rot_error(T0[:3, :3], T1[:3, :3])
        n = max(1, int(math.ceil(max(dist / step_m, ang / self.cfg.rot_step_rad))))
        ik = self.ik(side)
        path, q = [], np.asarray(q0, float)
        for i in range(1, n + 1):
            t = i / n
            T = make_T(slerp_R(T0[:3, :3], T1[:3, :3], t), T0[:3, 3] + (T1[:3, 3] - T0[:3, 3]) * t)
            q_new, pe, re = ik.solve(T, [q])
            if q_new is None:
                return None, f"no IK at {100 * t:.0f}% (miss {pe * 100:.1f} cm / {math.degrees(re):.0f} deg)"
            jump = float(np.max(np.abs(q_new - q)))
            if jump > self.cfg.max_joint_jump_rad:
                return None, f"joint jump {jump:.2f} rad at {100 * t:.0f}%"
            if table_z is not None and clearance is not None:
                low = float(self.hand_points(side, q_new)[:, 2].min())
                if low < table_z + clearance:
                    return None, f"hand {100 * (table_z + clearance - low):.1f} cm too close to the desk at {100 * t:.0f}%"
            path.append(q_new)
            q = q_new
        return path, ""

    # -- main entry ----------------------------------------------------------------------
    def plan(self, obj: ObjectEstimate, start_pose: Dict[int, float], side: Optional[str] = None) -> GraspPlan:
        import time
        t0 = time.monotonic()
        c = self.cfg
        side = side or c.side
        sides = [side] if side in ("left", "right") else (["left", "right"] if obj.center[1] > 0 else ["right", "left"])
        for s in sides:
            self.ik(s).calls = 0
        plan = GraspPlan(ok=False, object=obj, start_pose=dict(start_pose))
        if obj.top_z - obj.table_z > 0.30:
            plan.warnings.append("object is taller than 30 cm: a top grasp is unlikely to work")
        cands: List[Candidate] = []
        for s in sides:
            q0 = arm_q(start_pose, s)
            T0 = fk_T(s, q0)
            for yaw, pref in self.preferred_yaws(obj, s):
                for pitch_deg in c.finger_pitch_deg:
                    pitch = math.radians(pitch_deg)
                    Tg = self.grasp_pose(obj, s, yaw, pitch, R_ref=T0[:3, :3])
                    Tp = Tg.copy()
                    Tp[2, 3] = max(Tg[2, 3] + c.approach_height_m, obj.top_z + c.min_clear_top_m)
                    cand = Candidate(s, yaw, pitch, Tg, Tp)
                    reach = float(np.linalg.norm(Tg[:3, 3] - SHOULDER[s]))
                    if reach > ARM_REACH_M + 0.01:
                        cand.reason = f"out of reach ({reach:.2f} m from the shoulder)"
                        cands.append(cand)
                        continue
                    qp, pe, re = self.ik(s).solve(Tp, [q0])
                    if qp is None:
                        cand.reason = f"pre-grasp: IK miss {pe * 100:.1f} cm"
                        cands.append(cand)
                        continue
                    qg, pe, re = self.ik(s).solve(Tg, [qp])
                    if qg is None:
                        cand.reason = f"grasp: IK miss {pe * 100:.1f} cm / {math.degrees(re):.0f} deg"
                        cands.append(cand)
                        continue
                    cand.q_pre, cand.q_grasp = qp, qg
                    travel = float(np.sum(np.abs(qp - q0)) + np.sum(np.abs(qg - qp)))
                    margin = min(limit_margin(s, qp), limit_margin(s, qg))
                    # reaching across the body (left hand right of the midline) is awkward and nears the other arm
                    cross = max(0.0, -Tg[1, 3] if s == "left" else Tg[1, 3])
                    cand.cost = (0.15 * travel + pref + 0.15 * pitch + 0.8 * max(0.0, 0.25 - margin)
                                 + (0.1 if s != sides[0] else 0.0) + (0.4 + 4.0 * cross if cross > 0.02 else 0.0))
                    cand.reason = "ok"
                    cands.append(cand)
                    break  # a working pitch for this yaw: steeper tilts only when the flatter one fails
        good = sorted([k for k in cands if k.q_grasp is not None], key=lambda k: k.cost)
        plan.candidates = [k.summary() for k in sorted(cands, key=lambda k: k.cost)][:24]
        if not good:
            plan.message = self._why_not(obj, cands, sides)
            plan.ik_calls = sum(self.ik(s).calls for s in sides)
            plan.seconds = time.monotonic() - t0
            return plan
        failures = []
        for cand in good[:max(1, c.max_candidates_full_path)]:
            s = cand.side
            q0 = arm_q(start_pose, s)
            T0 = fk_T(s, q0)
            transit, why = self.cartesian(s, q0, T0, cand.T_pre, c.transit_step_m, obj.table_z, c.table_clearance_m)
            if transit is None:
                failures.append(f"{s} {math.degrees(cand.yaw):.0f} deg: transit {why}")
                continue
            descend, why = self.cartesian(s, transit[-1], cand.T_pre, cand.T_grasp, c.descend_step_m, None, None)
            if descend is None:
                failures.append(f"{s} {math.degrees(cand.yaw):.0f} deg: descent {why}")
                continue
            T_lift = cand.T_grasp.copy()
            T_lift[2, 3] += c.lift_m
            lift, why = self.cartesian(s, descend[-1], cand.T_grasp, T_lift, c.descend_step_m, None, None)
            if lift is None:
                failures.append(f"{s} {math.degrees(cand.yaw):.0f} deg: lift {why}")
                continue
            segments = {"transit": transit, "descend": descend, "lift": lift}
            if c.return_to_workbench:
                retreat, why = self.cartesian(s, lift[-1], T_lift, T0, c.transit_step_m, obj.table_z, c.table_clearance_m)
                if retreat is None:
                    plan.warnings.append(f"no straight retreat to the workbench ({why}); the hand stays at the lift pose")
                else:
                    segments["retreat"] = retreat + [q0.copy()]   # end on the taught joints, not just the same palm pose
            plan.ok, plan.side, plan.yaw, plan.pitch = True, s, cand.yaw, cand.pitch
            plan.T_start, plan.T_pre, plan.T_grasp, plan.T_lift = T0, cand.T_pre, cand.T_grasp, T_lift
            plan.segments = segments
            plan.message = (f"{s} hand from above, fingers at {math.degrees(cand.yaw):.0f} deg"
                            f"{'' if not cand.pitch else f', tilted {math.degrees(cand.pitch):.0f} deg'}; "
                            f"grasp palm at ({cand.T_grasp[0, 3]:.2f}, {cand.T_grasp[1, 3]:.2f}, {cand.T_grasp[2, 3]:.2f}) m")
            if failures:
                plan.warnings.append("better-scored candidates failed: " + "; ".join(failures))
            break
        else:
            plan.message = "no collision-free path to a grasp pose: " + "; ".join(failures)
        plan.ik_calls = sum(self.ik(s).calls for s in sides)
        plan.seconds = time.monotonic() - t0
        return plan

    def _why_not(self, obj: ObjectEstimate, cands: List[Candidate], sides: List[str]) -> str:
        s = sides[0]
        sh = SHOULDER[s]
        target = np.array([obj.center[0], obj.center[1], max(obj.top_z + self.cfg.palm_above_top_m,
                                                              obj.table_z + self.cfg.palm_min_above_table_m)])
        d = target - sh
        horiz = math.hypot(d[0], d[1])
        hints = []
        if d[2] < -0.30:
            hints.append(f"the desk is low for a grasp from above (grasp height {target[2]:+.2f} m in the torso frame; "
                         "palm-down poses reach down to about -0.05 m): use a higher desk")
        if horiz > 0.30 or obj.center[0] > 0.33:
            hints.append(f"the object is {obj.center[0]:.2f} m in front: bring it (or the robot) "
                         f"{max(0.0, obj.center[0] - 0.27):.2f} m closer")
        if abs(obj.center[1]) > 0.40:
            hints.append("the object is far to the side: move it in front of one hand")
        reasons = sorted({k.reason for k in cands})[:4]
        return "no reachable top grasp. " + (" ".join(hints) + " " if hints else "") + "(" + "; ".join(reasons) + ")"


def reverse_segments(plan: GraspPlan) -> Dict[str, List[np.ndarray]]:
    """Joint paths for putting the object back where it was: back down, open, up, home."""
    seg = plan.segments
    down: List[np.ndarray] = []
    if "retreat" in seg:
        down += list(reversed(seg["retreat"][:-1])) + [seg["lift"][-1]]
    down += list(reversed(seg["lift"][:-1])) + [seg["descend"][-1]]
    up = list(reversed(seg["descend"][:-1])) + [seg["transit"][-1]]
    home = list(reversed(seg["transit"][:-1])) + [arm_q(plan.start_pose, plan.side)]
    return {"place_down": down, "place_up": up, "place_home": home}
