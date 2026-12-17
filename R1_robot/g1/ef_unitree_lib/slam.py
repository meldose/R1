"""SLAM and navigation on the robot's unitree_slam service.

    g1.slam.start_mapping()          # walk the robot around (joystick / g1.loco) ...
    g1.slam.stop_mapping()           # ... saves the map on the robot (and a local PCD copy)
    g1.slam.relocate()               # later: localise in the saved map (stand where mapping started)
    g1.slam.pose()                   # (x, y, yaw) in the map frame
    g1.slam.save_point("kitchen")
    g1.slam.goto_point("kitchen")    # planned path around obstacles, step by step
    g1.slam.goto(2.0, 0.5)           # same for coordinates;  plan=False: the robot's own planner only
    g1.slam.show()                   # map, robot, last path
    g1.slam.stop()

Start/stop mapping and relocate need the "unitree_slam" service (g1.services.enable("unitree_slam")).
"""
from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from . import planner, viz
from ._backend import RobotError, check
from .sensors import decode_pointcloud2

VOXEL = 0.05
MAP_CAP = 800_000
BLOCK_RADIUS = 0.30


class Slam:
    def __init__(self, robot: Any, points_file: Optional[str] = None, map_dir: Optional[str] = None) -> None:
        self._robot = robot
        self.points_file = Path(points_file or os.environ.get("EF_SLAM_POINTS") or Path.home() / ".config" / "ef_unitree_lib" / "slam_points.json")
        self.map_dir = Path(map_dir or os.environ.get("EF_MAP_DIR") or Path.home() / "ef_maps")
        self.nav_params = dict(planner.NAV_DEFAULTS)
        self.last_plan: Optional[Dict[str, Any]] = None
        self._voxels: Dict[int, np.ndarray] = {}
        self._map_lock = threading.Lock()
        self._collector: Optional[threading.Thread] = None
        self._collect_stop = threading.Event()
        self._last_cloud_ts = 0.0
        self._cancel = threading.Event()
        self._blocks: List[Tuple[float, float, float]] = []

    # -- mapping --------------------------------------------------------------
    def start_mapping(self) -> Dict[str, Any]:
        self.clear_map()
        result = check(self._robot.start_mapping(), "start mapping")
        self.collect(True)
        return result

    def stop_mapping(self, save: bool = True, local_copy: bool = True) -> Dict[str, Any]:
        """Stop mapping; save=True stores the map on the robot (mainboard path) and a local PCD here."""
        result = check(self._robot.stop_mapping(save=save), "stop mapping")
        if save and local_copy and len(self):
            result["local_copy"] = self.save_map()
        return result

    def relocate(self, pose: Optional[Tuple[float, float, float]] = None) -> Dict[str, Any]:
        """Localise in the saved map; pose = where the robot stands now in that map (default: last known / origin)."""
        self.clear_map()
        result = check(self._robot.relocate(pose=pose), "relocate")
        self.collect(True)
        return result

    def pose(self) -> Optional[Tuple[float, float, float]]:
        """(x, y, yaw) in the map frame, or None before SLAM reports one."""
        return self._robot.get_slam_pose()

    def status(self) -> Optional[Dict[str, Any]]:
        """Latest SLAM notice: error code, is_arrived, obstacle_blocked, ..."""
        return self._robot.get_slam_notice()

    # -- map cloud ------------------------------------------------------------
    def collect(self, on: bool = True, period_s: float = 0.5) -> None:
        """Accumulate the SLAM clouds in the background (started by start_mapping / relocate / map())."""
        if not on:
            self._collect_stop.set()
            return
        if self._collector is not None and self._collector.is_alive():
            return
        self._collect_stop.clear()

        def loop() -> None:
            while not self._collect_stop.wait(period_s):
                try:
                    self._grab()
                except Exception:
                    pass

        self._collector = threading.Thread(target=loop, name="ef-slam-map", daemon=True)
        self._collector.start()

    def _grab(self) -> None:
        latest = self._robot._latest_cloud_msg()
        if latest is None or latest[2] <= self._last_cloud_ts:
            return
        _topic, msg, ts = latest
        self._last_cloud_ts = ts
        self.add_points(decode_pointcloud2(msg)[0])

    def add_points(self, pts: np.ndarray) -> None:
        pts = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
        if not pts.shape[0]:
            return
        k = np.floor(pts / VOXEL).astype(np.int64)
        keys = (k[:, 0] * 73856093) ^ (k[:, 1] * 19349663) ^ (k[:, 2] * 83492791)
        _, idx = np.unique(keys, return_index=True)
        with self._map_lock:
            for key, p in zip(keys[idx].tolist(), pts[idx]):
                if len(self._voxels) >= MAP_CAP:
                    break
                self._voxels.setdefault(key, p)

    def map(self) -> np.ndarray:
        """(N, 3) accumulated map points (map frame).  Starts collecting if not yet running."""
        self.collect(True)
        if not self._voxels:
            self._grab()
        with self._map_lock:
            return np.array(list(self._voxels.values()), dtype=np.float32).reshape(-1, 3)

    def __len__(self) -> int:
        return len(self._voxels)

    def clear_map(self) -> None:
        with self._map_lock:
            self._voxels.clear()
        self._last_cloud_ts = time.time()

    def save_map(self, path: Optional[str] = None) -> str:
        if path is None:
            self.map_dir.mkdir(parents=True, exist_ok=True)
            path = str(self.map_dir / time.strftime("map_%Y%m%d_%H%M%S.pcd"))
        return viz.write_pcd(path, self.map())

    def load_map(self, path: str) -> int:
        """Load a local PCD (e.g. a saved copy) as the map used for planning."""
        self.clear_map()
        self.add_points(viz.read_pcd(path))
        return len(self)

    def show(self, view: str = "top", save: Optional[str] = None) -> None:
        path = self.last_plan["path"] if self.last_plan else None
        viz.show_points(self.map(), view=view, title=f"SLAM map ({len(self)} voxels)", robot_pose=self.pose(), path=path, save=save)

    # -- named points ----------------------------------------------------------
    def points(self) -> Dict[str, List[float]]:
        try:
            return json.loads(self.points_file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}

    def save_point(self, name: str, pose: Optional[Tuple[float, float, float]] = None) -> List[float]:
        """Store the current pose (or the given one) under name."""
        pose = pose or self.pose()
        if pose is None:
            raise RobotError("no SLAM pose yet (start mapping or relocate first)")
        pts = self.points()
        pts[str(name)] = [float(v) for v in pose]
        self.points_file.parent.mkdir(parents=True, exist_ok=True)
        self.points_file.write_text(json.dumps(pts, indent=2), encoding="utf-8")
        return pts[str(name)]

    def remove_point(self, name: str) -> Optional[List[float]]:
        pts = self.points()
        gone = pts.pop(str(name), None)
        self.points_file.write_text(json.dumps(pts, indent=2), encoding="utf-8")
        return gone

    def goto_point(self, name: str, **kwargs: Any) -> Dict[str, Any]:
        pts = self.points()
        if name not in pts:
            raise KeyError(f"no saved point {name!r}; known: {', '.join(pts) or 'none'}")
        x, y, yaw = pts[name]
        return self.goto(x, y, yaw, **kwargs)

    # -- navigation --------------------------------------------------------------
    def plan(self, x: float, y: float, yaw: Optional[float] = None, use_live: bool = True) -> Dict[str, Any]:
        """Plan a path from the current pose (no motion).  Raises planner.PlanError when there is none."""
        start = self.pose()
        if start is None:
            raise RobotError("no SLAM pose yet (start mapping or relocate first)")
        pts = self.map()
        if use_live:
            latest = self._robot._latest_cloud_msg()
            if latest is not None and time.time() - latest[2] < 2.0:
                pts = np.vstack([pts, decode_pointcloud2(latest[1])[0]])
        obstacles = planner.obstacle_points(pts)
        self.last_plan = planner.plan_path(obstacles[:, :2], start[:2], (x, y, yaw), self.nav_params, self._blocks)
        return self.last_plan

    def goto(self, x: float, y: float, yaw: Optional[float] = None, plan: bool = True, wait: bool = True,
             timeout_s: float = 120.0, tolerance_m: float = 0.35, max_replans: int = 3) -> Dict[str, Any]:
        """Walk to (x, y, yaw) in the map frame.

        plan=True: our planner splits the way into short steps around mapped
        obstacles and re-plans (marking the spot) when a step gets blocked.
        plan=False: one target for the robot's own planner.
        wait=False returns right after sending (plan=False only).
        """
        self._cancel.clear()
        if not plan:
            result = check(self._robot.pose_nav(x, y, 0.0 if yaw is None else yaw), "pose_nav")
            if not wait:
                return result
            arrived, pose, notice = self._robot.wait_for_arrival(x, y, tolerance_m=tolerance_m, timeout_s=timeout_s)
            return {"arrived": bool(arrived), "pose": pose, "notice": notice}
        self._blocks = []
        deadline = time.time() + timeout_s
        for attempt in range(max_replans + 1):
            route = self.plan(x, y, yaw)
            steps = route["waypoints"]
            for k, step in enumerate(steps):
                if self._cancel.is_set():
                    return {"arrived": False, "cancelled": True, "pose": self.pose()}
                final = k == len(steps) - 1
                code = self._robot.pose_nav(step["x"], step["y"], step["yaw"])
                ok = int(code.get("code", 0)) == 0
                arrived = False
                if ok:
                    arrived, _pose, notice = self._robot.wait_for_arrival(
                        step["x"], step["y"], tolerance_m=tolerance_m if final else 0.40,
                        timeout_s=max(5.0, min(40.0, deadline - time.time())))
                if not arrived:
                    if time.time() > deadline:
                        return {"arrived": False, "reason": "timeout", "pose": self.pose(), "plan": route}
                    self._robot.pause_nav()
                    self._blocks.append((step["x"], step["y"], BLOCK_RADIUS))
                    break
            else:
                return {"arrived": True, "pose": self.pose(), "plan": route, "replans": attempt}
        return {"arrived": False, "reason": f"blocked after {max_replans} re-plans", "pose": self.pose()}

    def stop(self) -> None:
        """Cancel goto() and stop walking."""
        self._cancel.set()
        try:
            self._robot.pause_nav()
        finally:
            self._robot.loco_stop()

    def resume(self):
        return self._robot.resume_nav()
