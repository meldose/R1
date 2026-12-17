#!/usr/bin/env python3
"""G1 Dashboard V4: the V3 dashboard with working chat vision, a clean saved-map view and an obstacle view.

Run from academy/ (same flags and login as V3):

    G1_DASHBOARD_PASSWORD=... python3 g1_dashboard_v4.py
    python3 g1_dashboard_v4.py --off-robot                   # UI test: simulated robot

Changes against g1_dashboard_v3.py (which is imported, not edited):

  * Chat vision.  The chat agent's describe_view tool ("what objects do you
    see?") was gated by the agent's own setting vision.rgbd_enabled (default
    False, not shown anywhere in the dashboard) and, when enabled, opened a
    second ZMQ subscriber of its own.  V4 lets it use the frames the dashboard
    camera view already receives, and enables it for this session.

  * Saved map after Relocate.  The map layer kept the voxels collected by
    Start mapping, and relocation clouds were merged on top of them, so two
    maps in different frames were drawn over each other.  On Relocate the
    view is now cleared, stale frames are ignored, and only the saved map is
    shown: the robot's rt/unitree/slam_relocation/global_map if it publishes
    it, otherwise the local copy below.  While mapping, only the mapping cloud
    is used.

  * Local map copies.  Save map stores the map on the robot's main board
    (PC1, default /home/unitree/test.pcd), which cannot be read from here.
    V4 also accumulates the unfiltered mapping cloud and, on Save map, writes
    a copy as a PCD file next to this script, in slam_maps/ (env
    G1_LOCAL_MAP_DIR to change), with a .json sidecar naming the main board
    path.  When the robot publishes its global map during relocation and no
    local copy of that map exists yet, that cloud is saved too.  The SLAM
    section lists the copies and downloads them.

  * Obstacle view.  A new "obstacles" view: the live LiDAR scan in the
    robot's own frame, centred on the G1, with range rings, the nearest
    obstacle in every 5° sector and points coloured by distance.  Drag to
    orbit, wheel to zoom.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import struct
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, quote, urlparse

import g1_dashboard_v3 as v3
import voice_input

v2 = v3.v2
base = v3.base
np = base.np

TITLE = "G1 Dashboard V4"

MAPPING_TOPIC = "rt/unitree/slam_mapping/points"
# The robot's current scan registered in the map frame: rt/unitree/slam_relocation/points (~10 Hz,
# relocation mode) and slam_mapping/points outside mapping.  Live layer and obstacle view; the map
# layer only builds from them while no saved map (global_map, web_points, local copy) is there.
RELOCATION_SCAN_TOPIC = "rt/unitree/slam_relocation/points"
REGISTERED_HISTORY = 3
# Which map cloud the map layer shows when not mapping: the highest rank seen since the last reset.
MAP_RANK = {
    MAPPING_TOPIC: 0,
    "rt/unitree/slam_relocation/points": 1,
    "rt/unitree/slam_relocation/web_points": 2,
    "local": 3,
    "rt/unitree/slam_relocation/global_map": 4,
}
MAP_SOURCE_LABEL = {
    MAPPING_TOPIC: "mapping cloud",
    "rt/unitree/slam_relocation/points": "relocation scan (no saved map cloud received)",
    "rt/unitree/slam_relocation/web_points": "saved map (robot web_points)",
    "rt/unitree/slam_relocation/global_map": "saved map (robot global_map)",
}

RAW_VOXEL = 0.05          # local map copy resolution (m)
RAW_CAP = 800_000         # points kept for the local copy
OBSTACLE_SECTORS = 72     # 5° each
OBSTACLE_MAX_POINTS = 16_000
SELF_RADIUS = 0.25        # LiDAR returns closer than this are the robot itself
FLOOR_CELL = 0.5          # floor fit: one floor sample (a low z percentile) per cell of this size (m)
FLOOR_TOL = 0.06          # a floor sample within this of the plane is floor (m)
FLOOR_MAX_SLOPE = 0.3     # the SLAM map frame can be tilted (hannover: 5 cm per m); steeper is not a floor
FLOOR_MIN_CELLS = 40       # a plane needs this many floor samples ...
FLOOR_MIN_SHARE = 0.4      # ... and this share of all samples (sparse floors: one floor height instead)


# ---------------------------------------------------------------------------
# Floor plane of the map frame.  The SLAM map is not always level (the
# hannover map drops ~5 cm per metre in x, 0.5 m across the building), so one
# floor height left the floor of distant rooms as "obstacles" and the path
# planner found no route.  A plane through the floor samples of all map
# clouds seen gives every point its height above the local floor.
# ---------------------------------------------------------------------------

def floor_cell_lows(pts: Any, cell: float = FLOOR_CELL, q: float = 0.1, min_n: int = 5) -> tuple[Any, Any]:
    """(cell keys, [x, y, z] per cell): the q-quantile lowest point of every cell with min_n points."""
    k = np.floor(pts[:, :2] / cell).astype(np.int64)
    key = k[:, 0] * 1_000_003 + k[:, 1]
    order = np.lexsort((pts[:, 2], key))
    key_s = key[order]
    uniq, start, count = np.unique(key_s, return_index=True, return_counts=True)
    ok = count >= min_n
    idx = order[start[ok] + (count[ok] * q).astype(np.int64)]
    return uniq[ok], pts[idx, :3].astype(np.float64)


def fit_floor_plane(lows: Any, iters: int = 250) -> tuple[Any, int] | None:
    """RANSAC plane z = a*x + b*y + c through floor samples; tables and walls are outliers, and a plane
    with many samples well below it (a table top) loses.  ((a, b, c), inlier count) or None."""
    n = lows.shape[0]
    if n < FLOOR_MIN_CELLS:
        return None
    rng = np.random.default_rng(0)
    A = np.column_stack([lows[:, 0], lows[:, 1], np.ones(n)])
    z = lows[:, 2]
    best: tuple[int, Any] | None = None
    for _ in range(iters):
        sample = rng.choice(n, 3, replace=False)
        try:
            coef = np.linalg.solve(A[sample], z[sample])
        except np.linalg.LinAlgError:
            continue
        if abs(coef[0]) > FLOOR_MAX_SLOPE or abs(coef[1]) > FLOOR_MAX_SLOPE:
            continue
        r = z - A @ coef
        score = int((np.abs(r) < FLOOR_TOL).sum()) - 3 * int((r < -0.15).sum())
        if best is None or score > best[0]:
            best = (score, coef)
    if best is None:
        return None
    inliers = np.abs(z - A @ best[1]) < FLOOR_TOL
    if int(inliers.sum()) < max(FLOOR_MIN_CELLS, FLOOR_MIN_SHARE * n):
        return None
    coef = np.linalg.lstsq(A[inliers], z[inliers], rcond=None)[0]
    return coef, int(inliers.sum())


# ---------------------------------------------------------------------------
# Chat vision from the dashboard camera
# ---------------------------------------------------------------------------

class DashboardRgbdSource:
    """agent.vision.ZmqRgbdSource's get_rgbd() on the frames the dashboard camera view receives."""

    def __init__(self, dash: Any) -> None:
        self.dash = dash

    def get_rgbd(self, timeout: float = 2.0) -> dict[str, Any]:
        vision = self.dash.vision
        kind = "rgb" if vision.sim is not None else "raw"
        seq0 = vision.frames[kind][0]
        deadline = time.monotonic() + max(3.0, float(timeout))
        vision.touch()
        with vision.cond:
            while vision.frames[kind][0] == seq0 and time.monotonic() < deadline:
                vision.cond.wait(timeout=0.25)
                vision.touch()
            seq, image, mime = vision.frames[kind]
        # No new frame but a live camera with one already (the simulator re-sends an unchanged scene): use it.
        if image is None or (seq == seq0 and not vision.info.get("ok")):
            detail = str(vision.info.get("message", "")) or "no frames"
            raise RuntimeError(f"No camera frame from {vision.endpoint} within {max(3.0, float(timeout)):.0f} s ({detail}).")
        jpeg = bytes(image)
        if mime != "image/jpeg" and base.cv2 is not None and np is not None:
            decoded = base.cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), base.cv2.IMREAD_COLOR)
            ok, encoded = base.cv2.imencode(".jpg", decoded) if decoded is not None else (False, None)
            if ok:
                jpeg = encoded.tobytes()
        frame: dict[str, Any] = {"source": f"dashboard camera ({vision.endpoint})", "rgb_jpeg": jpeg, "valid_depth_fraction": 0.0}
        depth = getattr(vision, "depth_m", None)
        if depth is not None and np is not None and vision.sim is None:
            frame["depth_m"] = depth
            frame["valid_depth_fraction"] = float((depth > 0).mean()) if depth.size else 0.0
        return frame


def install_chat_vision(dash: Any) -> bool:
    """Point the chat agent's describe_view at the dashboard camera and enable it for this session."""
    agent = dash.agent
    inner = agent.__dict__.get("_inner") if agent is not None else None
    if inner is None or not hasattr(inner, "_answer_vision_question"):
        return False
    from agent.vision import OpenAIVisionAnswerer

    source = DashboardRgbdSource(dash)

    class DashboardVisionAnswerer(OpenAIVisionAnswerer):
        def _get_source(self, settings: Any) -> Any:
            return source

        def _send(self, model: str, messages: list[dict[str, Any]]) -> str:
            return chat_vision_answer(dash, model, messages)

    inner._vision_answerer = DashboardVisionAnswerer()
    # Session only: the agent's persistent settings file is left as it is.
    inner.settings.set("vision.rgbd_enabled", True, persist=False)
    return True


OLLAMA_VISION_MODEL = os.environ.get("G1_OLLAMA_VISION_MODEL", "qwen2.5vl:7b")


def chat_vision_answer(dash: Any, agent_model: str, messages: list[dict[str, Any]]) -> str:
    """describe_view's model call, by chat_vision_backend: codex, openai, ollama, or auto (that order, next on failure)."""
    mode = str(dash.settings.get("chat_vision_backend", "auto"))
    order = {"codex": ["codex"], "openai": ["openai"], "ollama": ["ollama"]}.get(mode, ["codex", "openai", "ollama"])
    if mode == "auto":
        order = [b for b in order if (b != "codex" or dash.codex is not None) and (b != "openai" or os.environ.get("OPENAI_API_KEY"))]
    errors = []
    for backend in order:
        try:
            if backend == "codex":
                if dash.codex is None:
                    raise RuntimeError("Codex chat is not installed")
                return dash.codex.vision_answer(messages)
            if backend == "openai":
                from agent.vision import OpenAIVisionAnswerer

                chosen = str(dash.settings.get("openai_vision_model", "default"))
                return OpenAIVisionAnswerer._send(agent_model if chosen == "default" else chosen, messages)
            return _ollama_vision(messages, str(dash.settings.get("ollama_vision_model") or OLLAMA_VISION_MODEL))
        except Exception as exc:
            errors.append(f"{backend}: {type(exc).__name__}: {exc}")
            print(f"chat vision: {errors[-1]}", flush=True)
    raise RuntimeError("no vision model answered (" + "; ".join(errors)[:600] + ")")


def _ollama_vision(messages: list[dict[str, Any]], model: str = OLLAMA_VISION_MODEL) -> str:
    """OpenAI-style chat messages (text and data: image parts) to the local Ollama /api/chat."""
    import requests
    from vision_backends import OLLAMA_HOST

    out = []
    for message in messages:
        content, images = message.get("content"), []
        if isinstance(content, list):
            texts = []
            for part in content:
                if part.get("type") == "text":
                    texts.append(str(part.get("text", "")))
                elif part.get("type") == "image_url":
                    images.append(str((part.get("image_url") or {}).get("url", "")).split(",", 1)[-1])
            content = "\n".join(texts)
        out.append({"role": message.get("role", "user"), "content": str(content or ""), **({"images": images} if images else {})})
    try:
        response = requests.post(f"{OLLAMA_HOST}/api/chat", timeout=180, json={
            "model": model, "messages": out, "stream": False, "keep_alive": "30m",
            "options": {"num_predict": 300, "temperature": 0.2}})
        response.raise_for_status()
    except Exception as exc:
        raise RuntimeError(f"Local vision model {model} at {OLLAMA_HOST} failed: {exc}") from exc
    return str((response.json().get("message") or {}).get("content", "")).strip()


# ---------------------------------------------------------------------------
# PCD files
# ---------------------------------------------------------------------------

def write_pcd(path: Path, pts: Any) -> None:
    pts = np.ascontiguousarray(pts, dtype="<f4")
    n = int(pts.shape[0])
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
              f"COUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(header.encode("ascii") + pts.tobytes())
    os.replace(tmp, path)


def read_pcd(path: Path, max_points: int = 400_000) -> Any:
    """x, y, z of an ascii or binary PCD file as (N, 3) float32."""
    data = path.read_bytes()
    header: dict[str, list[str]] = {}
    offset = 0
    while "DATA" not in header:
        end = data.index(b"\n", offset)
        line = data[offset:end].decode("ascii", "replace").strip()
        offset = end + 1
        if line and not line.startswith("#"):
            key, *values = line.split()
            header[key.upper()] = values
    fields = [f.lower() for f in header["FIELDS"]]
    sizes = [int(v) for v in header["SIZE"]]
    types = [v.upper() for v in header["TYPE"]]
    counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
    if not {"x", "y", "z"} <= set(fields):
        raise ValueError("PCD has no x, y, z fields")
    n = int(header.get("POINTS", ["0"])[0]) or int(header["WIDTH"][0]) * int(header.get("HEIGHT", ["1"])[0])
    kind = header["DATA"][0].lower()
    if kind == "ascii":
        columns, col = {}, 0
        for name, count in zip(fields, counts):
            columns[name] = col
            col += count
        rows = np.loadtxt(data[offset:].decode("ascii", "replace").splitlines(), dtype=np.float64, ndmin=2)
        pts = rows[:, [columns["x"], columns["y"], columns["z"]]].astype(np.float32)
    elif kind == "binary":
        offsets, step = {}, 0
        for name, size, typ, count in zip(fields, sizes, types, counts):
            offsets[name] = (step, size, typ)
            step += size * count
        formats = []
        for name in ("x", "y", "z"):
            _off, size, typ = offsets[name]
            if typ != "F" or size not in (4, 8):
                raise ValueError(f"PCD field {name} is {typ}{size}, expected a float")
            formats.append(f"<f{size}")
        dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats,
                          "offsets": [offsets[k][0] for k in ("x", "y", "z")], "itemsize": step})
        n = min(n, (len(data) - offset) // step)
        raw = np.frombuffer(data, dtype=dtype, count=n, offset=offset)
        pts = np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(np.float32)
    else:
        raise ValueError(f"PCD DATA {kind} is not supported (ascii or binary only)")
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] > max_points:
        pts = pts[np.linspace(0, pts.shape[0] - 1, max_points, dtype=np.int64)]
    return pts


# ---------------------------------------------------------------------------
# SLAM view: one map at a time, local copies, obstacle scan
# ---------------------------------------------------------------------------

class SlamViewV4(base.SlamView):
    def __init__(self, robot: Any) -> None:
        # Set before the base constructor: it calls _reset_map() and starts the worker.
        self._epoch = 0.0                 # map frames received before this are stale
        self._map_rank = -1
        self.map_source: str | None = None
        self.local_dir = Path(os.environ.get("G1_LOCAL_MAP_DIR") or base.HERE / "slam_maps")
        self._local_loaded: str | None = None
        self._capture_global = False      # save the first global map after a relocation if no copy exists
        self._raw_lock = threading.Lock()
        self._raw_keys = self._raw_pts = self._raw_ts = None
        self._reset_raw()
        self._obst_cache: tuple[Any, float, bytes] = (None, 0.0, b"")
        # The robot's current scan registered in the map frame (rt/unitree/slam_mapping/points keeps
        # publishing after a relocation): the live layer over a saved map, and the obstacle view.
        self._registered: tuple[Any, float] | None = None
        self._registered_hist: list[Any] = []
        self._obst_lock = threading.Lock()
        self._floor_lows: dict[int, Any] = {}   # floor sample per FLOOR_CELL cell, over all map clouds
        self.floor_plane: tuple[float, float, float] | None = None
        self._floor_fit_t = 0.0
        super().__init__(robot)

    # -- map layer ---------------------------------------------------------
    def _reset_map(self) -> None:
        super()._reset_map()
        self._map_rank = -1
        self.map_source = None
        self._local_loaded = None
        self._floor_lows = {}
        self.floor_plane = None

    def _update_floor(self, pts: Any, force: bool = False) -> None:
        """Adds a map cloud's floor samples (the lowest per cell wins) and refits the plane (at most 1 Hz)."""
        if pts.shape[0] < 200:
            return
        keys, lows = floor_cell_lows(pts)
        changed = False
        for key, low in zip(keys.tolist(), lows):
            old = self._floor_lows.get(key)
            if old is None or low[2] < old[2] - 0.01:
                self._floor_lows[key] = low
                changed = True
        now = time.time()
        if not changed or (not force and now - self._floor_fit_t < 1.0):
            return
        self._floor_fit_t = now
        lows = np.array(list(self._floor_lows.values()))
        if lows.shape[0] > 6000:
            lows = lows[np.random.default_rng(1).choice(lows.shape[0], 6000, replace=False)]
        fit = fit_floor_plane(lows)
        self.floor_plane = None if fit is None else tuple(float(v) for v in fit[0])
        self._floor_inliers = 0 if fit is None else fit[1]

    def floor_at(self, x: Any, y: Any) -> Any:
        a, b, c = self.floor_plane
        return a * x + b * y + c

    def _obstacles_map(self, pts: Any, floor: float) -> Any:
        """Map-frame points between clearance and max_height above the fitted floor plane (one floor
        height until a plane is fitted)."""
        if self.floor_plane is None:
            return self._obstacles(pts, floor)
        h = pts[:, 2] - self.floor_at(pts[:, 0], pts[:, 1])
        keep = (h > float(self.params["clearance"])) & (h < float(self.params["max_height"]))
        return pts[keep]

    def _reset_raw(self) -> None:
        with self._raw_lock:
            if np is not None:
                self._raw_keys = np.empty(0, dtype=np.int64)
                self._raw_pts = np.empty((0, 3), dtype=np.float32)
                self._raw_ts = np.empty(0, dtype=np.float64)

    def _accept(self, topic: str, stamp: float) -> bool:
        """Whether a map frame belongs in the map layer; switches the layer to a better source."""
        if stamp and stamp < self._epoch:
            return False
        if self.mapping:
            if topic != MAPPING_TOPIC:
                return False
            self._map_rank, self.map_source = max(self._map_rank, 0), topic
            return True
        rank = MAP_RANK.get(topic, 0)
        if rank < self._map_rank:
            return False
        if rank > self._map_rank:
            self._reset_map()
            self._map_rank = rank
            self.map_source = topic
        return True

    def _merge_raw(self, pts: Any, stamp: float) -> None:
        pts = base.voxel_downsample(pts, RAW_VOXEL)
        with self._raw_lock:
            keys = np.concatenate([base.voxel_keys(pts, RAW_VOXEL), self._raw_keys])
            all_pts = np.concatenate([pts, self._raw_pts])
            all_ts = np.concatenate([np.full(pts.shape[0], stamp), self._raw_ts])
            keys, first = np.unique(keys, return_index=True)
            all_pts, all_ts = all_pts[first], all_ts[first]
            if keys.shape[0] > RAW_CAP:
                newest = np.argsort(all_ts)[-RAW_CAP:]
                keys, all_pts, all_ts = keys[newest], all_pts[newest], all_ts[newest]
            self._raw_keys, self._raw_pts, self._raw_ts = keys, all_pts, all_ts

    def _show_cloud(self, pts: Any, stamp: float, force_floor: bool = False) -> None:
        floor = self._floor_z(pts, "map")
        self._update_floor(pts, force=force_floor or pts.shape[0] >= 5000)
        self._merge(self._obstacles_map(pts, floor), stamp)
        self._packet_dirty = True

    def _process(self) -> None:
        for topic, reader in self.map_topics:
            msg, stamp = reader.get()
            if msg is None or self._seen.get(topic) == stamp:
                continue
            self._seen[topic] = stamp
            if topic == RELOCATION_SCAN_TOPIC or (topic == MAPPING_TOPIC and not self.mapping):
                pts = base.decode_xyz(msg, max_points=0)
                if pts.shape[0] >= 10:
                    self._live_registered(pts, stamp)
                    if self._map_rank <= MAP_RANK[RELOCATION_SCAN_TOPIC] and self._accept(RELOCATION_SCAN_TOPIC, stamp):
                        self._show_cloud(pts, stamp)  # no saved map yet: the aligned scans build it
                continue
            if not self._accept(topic, stamp):
                continue
            pts = base.decode_xyz(msg, max_points=0)
            if pts.shape[0] < 10:
                continue
            if pts.shape[0] > 200_000:
                pts = pts[np.linspace(0, pts.shape[0] - 1, 200_000, dtype=np.int64)]
            if self.mapping and topic == MAPPING_TOPIC:
                self._merge_raw(pts, stamp)
            elif self._capture_global and topic == "rt/unitree/slam_relocation/global_map" and pts.shape[0] >= 1000:
                self._capture_global = False
                self._save_copy(pts, self.map_path, "robot global_map during relocation")
            self._show_cloud(pts, stamp)
        self._process_live()

    def _live_registered(self, pts: Any, stamp: float) -> None:
        """The current scan, already in the map frame: shown as the live layer (aligned with the
        relocated map, no pose transform) and kept for the obstacle view."""
        pts = pts.astype(np.float32, copy=False)
        self._registered_hist = (self._registered_hist + [pts])[-REGISTERED_HISTORY:]  # a few scans: denser
        recent = np.concatenate(self._registered_hist) if len(self._registered_hist) > 1 else pts
        self._registered = (recent, time.time())
        floor = self._floor.get("map", self._floor_z(recent, "live"))
        live = base.voxel_downsample(self._obstacles_map(recent, floor).copy(), float(self.params["voxel"]))
        with self.lock:
            self.live_pts = live
        self._packet_dirty = True

    def registered_fresh(self, max_age_s: float = 1.5) -> bool:
        reg = self._registered
        return reg is not None and time.time() - reg[1] <= max_age_s

    def _pick_live_topic(self) -> None:
        """The configured raw scan topic may be silent on this robot (cloud_deskewed is; the Mid-360
        publishes cloud_livox_mid360): use one that publishes."""
        reader = self.live_readers.get(self.params["live_topic"])
        if reader is not None and reader.get()[0] is not None:
            return
        for topic, other in self.live_readers.items():
            if other.get()[0] is not None:
                self.params["live_topic"] = topic
                return

    def _process_live(self) -> None:
        """The live-scan half of base.SlamView._process; over a saved map the registered scan
        replaces it (the raw scan is in the sensor frame, its pose transform does not line up)."""
        if not self.mapping and self.registered_fresh():
            return
        self._pick_live_topic()
        topic = self.params["live_topic"]
        reader = self.live_readers.get(topic)
        if reader is None:
            return
        msg, stamp = reader.get()
        if msg is None or self._seen.get(topic) == stamp:
            return
        self._seen[topic] = stamp
        pts = base.decode_xyz(msg, max_points=25000)
        if pts.shape[0] < 10:
            return
        floor_live = self._floor_z(pts, "live")
        pts = self._obstacles(pts, floor_live).copy()
        pose = self.pose()
        if self.params["live_frame"] == "body" and pose is not None:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            px, py = pts[:, 0].copy(), pts[:, 1].copy()
            pts[:, 0] = c * px - s * py + x
            pts[:, 1] = s * px + c * py + y
        pts[:, 2] += self._floor.get("map", floor_live) - floor_live
        pts = base.voxel_downsample(pts, float(self.params["voxel"]))
        with self.lock:
            self.live_pts = pts
        if self.params["accumulate_live"]:
            self._merge(pts, stamp)
        self._packet_dirty = True

    def _process_py(self) -> None:
        """Without numpy: the base pure-Python path, with the same map-source rule."""
        topics = self.map_topics
        accepted = []
        for topic, reader in topics:
            msg, stamp = reader.get()
            if msg is None or self._seen.get(topic) == stamp:
                continue
            if self._accept(topic, stamp):
                accepted.append((topic, reader))
            else:
                self._seen[topic] = stamp
        self.map_topics = accepted
        try:
            super()._process_py()
        finally:
            self.map_topics = topics

    def set_params(self, body: dict[str, Any]) -> dict[str, Any]:
        loaded = self._local_loaded
        out = super().set_params(body)
        if loaded and self._map_rank == -1 and self.relocated:
            self._load_local(loaded)
        return out

    # -- local copies ------------------------------------------------------
    def _drain(self) -> None:
        for _topic, reader in self.map_topics:
            try:
                reader.get()
            except Exception:
                pass

    def _save_copy(self, pts: Any, mainboard_path: str, source: str) -> dict[str, Any]:
        try:
            self.local_dir.mkdir(parents=True, exist_ok=True)
            stem = re.sub(r"[^A-Za-z0-9_.-]", "_", Path(str(mainboard_path)).stem) or "map"
            name = f"{stem}_{time.strftime('%Y%m%d-%H%M%S')}.pcd"
            write_pcd(self.local_dir / name, pts)
            meta = {"file": name, "mainboard_path": str(mainboard_path), "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "stamp": time.time(), "points": int(pts.shape[0]), "source": source, "frame": "SLAM map frame"}
            (self.local_dir / (name + ".json")).write_text(json.dumps(meta, indent=2), encoding="utf-8")
            return {"ok": True, "file": name, "path": str(self.local_dir / name), "points": int(pts.shape[0])}
        except Exception as exc:
            self.stats["error"] = f"local map copy: {type(exc).__name__}: {exc}"
            return {"ok": False, "message": f"{type(exc).__name__}: {exc}"}

    def local_maps(self) -> list[dict[str, Any]]:
        rows = []
        try:
            sidecars = list(self.local_dir.glob("*.pcd.json"))
        except OSError:
            return []
        for sidecar in sidecars:
            try:
                meta = json.loads(sidecar.read_text(encoding="utf-8"))
                pcd = self.local_dir / str(meta["file"])
                if pcd.is_file():
                    rows.append({**meta, "size": pcd.stat().st_size})
            except (OSError, ValueError, KeyError):
                continue
        rows.sort(key=lambda r: float(r.get("stamp", 0.0)), reverse=True)
        return rows

    def local_copy_for(self, mainboard_path: str) -> dict[str, Any] | None:
        return next((r for r in self.local_maps() if r.get("mainboard_path") == str(mainboard_path)), None)

    def local_file(self, name: str) -> Path:
        if not re.fullmatch(r"[A-Za-z0-9_.-]+\.pcd", name or ""):
            raise ValueError("Invalid map file name")
        path = self.local_dir / name
        if not path.is_file():
            raise ValueError(f"No local map {name}")
        return path

    def delete_local(self, name: str) -> dict[str, Any]:
        """Deletes the dashboard's copy of a map (the PCD and its .json); the robot's main board keeps its own."""
        path = self.local_file(name)
        sidecar = self.local_dir / (name + ".json")
        path.unlink()
        if sidecar.exists():
            sidecar.unlink()
        shown = " (still shown in the map view until the next relocation)" if self._local_loaded == name else ""
        return {"ok": True, "label": "delete map", "message": f"Deleted the local copy {name}{shown}"}

    def _load_local(self, name: str) -> bool:
        try:
            pts = read_pcd(self.local_file(name))
        except Exception as exc:
            self.stats["error"] = f"local map {name}: {type(exc).__name__}: {exc}"
            return False
        if pts.shape[0] < 10 or self._map_rank > MAP_RANK["local"]:
            return False
        self._reset_map()
        self._map_rank = MAP_RANK["local"]
        self.map_source = "local"
        self._local_loaded = name
        self._show_cloud(pts, time.time())
        return True

    # -- operations --------------------------------------------------------
    def action(self, body: dict[str, Any]) -> dict[str, Any]:
        name = str(body.get("action", ""))
        if name in ("relocate", "start_mapping"):
            self._drain()
            previous, self._epoch = self._epoch, time.time()
        result = super().action(body)
        ok = bool(result.get("ok"))
        if name == "relocate":
            if not ok:
                self._epoch = previous
                return result
            copy = self.local_copy_for(self.map_path) if np is not None else None
            self._capture_global = copy is None and np is not None
            self._seen.clear()
            self._reset_map()
            shown = copy is not None and self._load_local(str(copy["file"]))
            result["message"] = (f"{result.get('message', 'ok')} · the map view now shows only the saved map "
                                 + (f"(local copy {copy['file']} until the robot sends its map)" if shown
                                    else "(waiting for the robot's map cloud)"))
        elif name == "start_mapping" and ok:
            self._reset_raw()
            self._capture_global = False
        elif name == "start_mapping":
            self._epoch = previous
        elif name == "save_map" and ok:
            with self._raw_lock:
                pts = None if self._raw_pts is None else self._raw_pts.copy()
            if pts is None or pts.shape[0] < 10:
                result["message"] = (f"{result.get('message', 'ok')} · saved on the robot's main board at {self.map_path}; "
                                     "no local copy (no mapping cloud reached the dashboard)")
            else:
                saved = self._save_copy(pts, self.map_path, "dashboard mapping cloud")
                result["message"] = (f"{result.get('message', 'ok')} · main board: {self.map_path} · "
                                     + (f"local copy: {saved['path']} ({saved['points']} points)" if saved["ok"]
                                        else f"local copy failed: {saved['message']}"))
        return result

    def status(self) -> dict[str, Any]:
        out = super().status()
        source = self.map_source
        label = (f"saved map (local copy {self._local_loaded})" if source == "local"
                 else MAP_SOURCE_LABEL.get(source or "", "—"))
        with self._raw_lock:
            raw = 0 if self._raw_pts is None else int(self._raw_pts.shape[0])
        maps = self.local_maps()
        copy = next((r for r in maps if r.get("mainboard_path") == str(self.map_path)), None)
        plane = self.floor_plane
        out["floor_plane"] = None if plane is None else {
            "a": round(plane[0], 4), "b": round(plane[1], 4), "c": round(plane[2], 3), "samples": len(self._floor_lows),
            "floor_samples": getattr(self, "_floor_inliers", 0),
            "tilt_deg": round(math.degrees(math.atan(math.hypot(plane[0], plane[1]))), 2)}
        out.update({"map_source": source, "map_source_label": "mapping cloud" if self.mapping else label,
                    "local_dir": str(self.local_dir), "local_maps": maps[:20],
                    "local_copy": copy["file"] if copy else None, "raw_points": raw})
        return out

    # -- obstacle view -----------------------------------------------------
    def obstacle_packet(self, radius: float) -> bytes:
        """Live scan in the robot frame: header, int16 cm xyz, uint16 cm nearest per sector, uint8 obstacle flags."""
        radius = max(1.0, min(20.0, float(radius)))
        empty = struct.pack("<IIfffff", 0, 0, 0.0, 0.0, 0.0, radius, -1.0)
        if np is None:
            return empty
        registered = self._registered if self.registered_fresh() else None
        pose = self.pose() if registered is not None else None
        if registered is not None and pose is not None:
            msg, stamp = registered  # map-frame scan: into the robot frame with the SLAM pose below
            world = True
        else:
            self._pick_live_topic()
            reader = self.live_readers.get(self.params["live_topic"])
            if reader is None:
                return empty
            msg, stamp = reader.get()
            if msg is None:
                return empty
            world = self.params["live_frame"] == "world"
        with self._obst_lock:
            cached_msg, cached_radius, packet = self._obst_cache
            if cached_msg is msg and cached_radius == radius:
                return packet[:24] + struct.pack("<f", max(0.0, time.time() - stamp)) + packet[28:]
            pts = msg if isinstance(msg, np.ndarray) else base.decode_xyz(msg, max_points=60000)
            if world:
                pose = self.pose()
                if pose is not None:
                    x, y, yaw = pose
                    c, s = math.cos(yaw), math.sin(yaw)
                    dx, dy = pts[:, 0] - x, pts[:, 1] - y
                    pts = np.stack([c * dx + s * dy, -s * dx + c * dy, pts[:, 2]], axis=1).astype(np.float32)
            if pts.shape[0] < 10:
                return empty
            floor = (float(np.percentile(pts[:, 2], 3.0)) if self.params["auto_floor"] else float(self.params["floor_z"]))
            clearance, max_height = float(self.params["clearance"]), float(self.params["max_height"])
            r = np.hypot(pts[:, 0], pts[:, 1])
            keep = (r >= SELF_RADIUS) & (r <= radius) & (pts[:, 2] < floor + max_height + 0.5)
            pts, r = pts[keep], r[keep]
            obstacle = (pts[:, 2] > floor + clearance) & (pts[:, 2] < floor + max_height)
            sectors = np.full(OBSTACLE_SECTORS, 65535, dtype="<u2")
            if obstacle.any():
                angle = np.arctan2(pts[obstacle, 1], pts[obstacle, 0])
                index = ((angle + math.pi) / (2 * math.pi) * OBSTACLE_SECTORS).astype(np.int64) % OBSTACLE_SECTORS
                nearest = np.full(OBSTACLE_SECTORS, np.inf)
                np.minimum.at(nearest, index, r[obstacle])
                found = np.isfinite(nearest)
                sectors[found] = np.clip(np.round(nearest[found] * 100.0), 0, 65534).astype("<u2")
            if pts.shape[0]:
                _, first = np.unique(base.voxel_keys(pts, 0.05), return_index=True)
                pts, obstacle = pts[first], obstacle[first]
            if pts.shape[0] > OBSTACLE_MAX_POINTS:
                pick = np.linspace(0, pts.shape[0] - 1, OBSTACLE_MAX_POINTS, dtype=np.int64)
                pts, obstacle = pts[pick], obstacle[pick]
            cm = np.clip(np.round(pts * 100.0), -32767, 32767).astype("<i2")
            packet = (struct.pack("<IIfffff", pts.shape[0], OBSTACLE_SECTORS, floor, clearance, max_height, radius,
                                  max(0.0, time.time() - stamp))
                      + cm.tobytes() + sectors.tobytes() + obstacle.astype(np.uint8).tobytes())
            self._obst_cache = (msg, radius, packet)
            return packet


# ---------------------------------------------------------------------------
# Navigation layer: plan around every mapped point, walk the path step by step
# ---------------------------------------------------------------------------
# Unitree's navigation treats thinly scanned areas (a few points on a glass
# door, a table edge, a chair seen from one side) as free, plans through them
# without showing the path, and then stops with "obstacle blocked".  This layer
# plans its own path on an occupancy grid in which every mapped point counts,
# however sparse: a cell with a single point is occupied, gaps between sparse
# points are closed, and obstacles are grown by the robot's clearance.  The
# path is drawn on the map and walked as a sequence of short steps, each sent
# to the robot as its own pose_nav target, so the robot's planner only ever has
# to go a short, straight, known-free distance.  A step that reports blocked or
# stops making progress is marked as an obstacle and the rest is re-planned.

NAV_DEFAULTS: dict[str, Any] = {
    "use_planner": True,   # goals, named points and the queue walk the planned path
    "resolution": 0.10,    # grid cell (m)
    "clearance": 0.30,     # robot half-width (~0.24) + margin: obstacles are grown by this (m)
    "min_clearance": 0.25, # no path at the clearance: one more try with this (narrow doors) (m)
    "gap_fill": 0.25,      # gaps between sparse points narrower than ~2x this are closed (m)
    "min_points": 1,       # points that make a cell an obstacle
    "soft_margin": 0.45,   # beyond the clearance the path is pushed away from obstacles (m)
    "max_step": 1.2,       # longest step sent as one robot target (m)
    "pass_radius": 0.40,   # an intermediate step counts as reached within this (m)
    "goal_tolerance": 0.30,
    "use_live": True,      # the current scan is an obstacle source too
    "max_replans": 4,
    "stuck_s": 12.0,       # no progress for this long counts as stuck
    "nudge": True,         # robot reports blocked but the map has room: cancel its navigation, small steps to the next point
    "nudge_speed": 0.15,   # forward speed of the small steps (m/s)
    "nudge_max": 8,        # small-step recoveries per target
}
NAV_LIMITS: dict[str, tuple[float, float]] = {
    "resolution": (0.05, 0.3), "clearance": (0.15, 1.0), "gap_fill": (0.0, 0.8), "min_points": (1, 20),
    "soft_margin": (0.0, 1.5), "max_step": (0.3, 5.0), "pass_radius": (0.15, 1.0), "goal_tolerance": (0.1, 1.0),
    "max_replans": (0, 10), "stuck_s": (4.0, 60.0), "min_clearance": (0.15, 1.0), "nudge_speed": (0.05, 0.3),
    "nudge_max": (0, 20),
}
NUDGE_SPACING = 0.25       # the small-step path is followed through points this far apart (m)
NUDGE_MAX_LEN = 3.5        # longer detours are not walked with small steps (m)
NUDGE_STOP_AHEAD = 0.42    # a scan point this far in front of the body centre stops the small steps (m)
NUDGE_HALF_WIDTH = 0.20    # ... within this of the walking line (m)
NAV_MAX_CELLS = 1_500_000
NAV_MAX_EXPANSIONS = 600_000
NAV_GOAL_SNAP = 1.0        # a goal inside an obstacle's clearance moves to the nearest free cell within this (m)
NAV_BLOCK_RADIUS = 0.30    # virtual obstacle placed where a step got stuck (m)


class PlanError(RuntimeError):
    pass


def _disk(r: int) -> list[tuple[int, int]]:
    return [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r + r]


def _dilate(mask: Any, r: int) -> Any:
    if r <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, r)
    out = np.zeros_like(mask)
    for dx, dy in _disk(r):
        out |= padded[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def _erode(mask: Any, r: int) -> Any:
    return ~_dilate(~mask, r) if r > 0 else mask.copy()


class NavGrid:
    """Occupancy grid in the map frame: cell (iy, ix) covers [x0 + ix*res, +res) x [y0 + iy*res, +res)."""

    def __init__(self, x0: float, y0: float, res: float, occupied: Any, lethal: Any, dist: Any, clear_c: float) -> None:
        self.x0, self.y0, self.res = x0, y0, res
        self.h, self.w = lethal.shape
        self.occupied, self.lethal, self.dist, self.clear_c = occupied, lethal, dist, clear_c
        self.free = dist > clear_c

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return (min(self.h - 1, max(0, int(math.floor((y - self.y0) / self.res)))),
                min(self.w - 1, max(0, int(math.floor((x - self.x0) / self.res)))))

    def centre(self, iy: int, ix: int) -> tuple[float, float]:
        return self.x0 + (ix + 0.5) * self.res, self.y0 + (iy + 0.5) * self.res

    def export(self) -> dict[str, Any]:
        import base64
        inflated = ~self.free & ~self.lethal
        pack = lambda m: base64.b64encode(np.packbits(m.ravel()).tobytes()).decode("ascii")  # noqa: E731
        return {"x0": self.x0, "y0": self.y0, "res": self.res, "w": self.w, "h": self.h,
                "lethal": pack(self.lethal), "inflated": pack(inflated),
                "occupied_cells": int(self.lethal.sum()), "inflated_cells": int(inflated.sum())}


class GridPlanner:
    def __init__(self, params: dict[str, Any]) -> None:
        self.p = params

    def build(self, pts_xy: Any, start: tuple[float, float], goal: tuple[float, float],
              blocks: list[tuple[float, float, float]]) -> NavGrid:
        p = self.p
        res = float(p["resolution"])
        xs, ys = [start[0], goal[0]], [start[1], goal[1]]
        if pts_xy.shape[0]:
            xs += [float(pts_xy[:, 0].min()), float(pts_xy[:, 0].max())]
            ys += [float(pts_xy[:, 1].min()), float(pts_xy[:, 1].max())]
        x0, x1, y0, y1 = min(xs) - 2.0, max(xs) + 2.0, min(ys) - 2.0, max(ys) + 2.0
        while (x1 - x0) * (y1 - y0) / (res * res) > NAV_MAX_CELLS:
            res *= 1.5  # very large maps: a coarser grid, never a cropped one
        w, h = int(math.ceil((x1 - x0) / res)) + 1, int(math.ceil((y1 - y0) / res)) + 1
        ix = np.floor((pts_xy[:, 0] - x0) / res).astype(np.int64)
        iy = np.floor((pts_xy[:, 1] - y0) / res).astype(np.int64)
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        counts = np.bincount(iy[inside] * w + ix[inside], minlength=w * h).reshape(h, w)
        occupied = counts >= int(p["min_points"])
        gap = int(round(float(p["gap_fill"]) / res))
        lethal = (_erode(_dilate(occupied, gap), gap) | occupied) if gap else occupied.copy()
        if blocks:
            yy, xx = np.mgrid[0:h, 0:w]
            cx, cy = x0 + (xx + 0.5) * res, y0 + (yy + 0.5) * res
            for bx, by, br in blocks:
                lethal |= (cx - bx) ** 2 + (cy - by) ** 2 <= br * br
        clear_c = float(p["clearance"]) / res
        k_max = int(math.ceil(clear_c + float(p["soft_margin"]) / res))
        dist = np.full((h, w), float(k_max + 1), dtype=np.float32)  # approx. distance to the nearest lethal cell, in cells
        dist[lethal] = 0.0
        previous = lethal
        for k in range(1, k_max + 1):
            current = _dilate(lethal, k)
            dist[current & ~previous] = float(k)
            previous = current
        return NavGrid(x0, y0, res, occupied, lethal, dist, clear_c)

    def plan(self, grid: NavGrid, start: tuple[float, float], goal: tuple[float, float]) -> dict[str, Any]:
        started = time.perf_counter()
        p, res = self.p, grid.res
        free = grid.free.copy()
        # The robot stands where it is: the cells around it are passable even inside an obstacle's clearance.
        sy, sx = grid.cell(start[0], start[1])
        r0 = int(math.ceil(grid.clear_c)) + 1
        ys, xs = slice(max(0, sy - r0), sy + r0 + 1), slice(max(0, sx - r0), sx + r0 + 1)
        yy, xx = np.mgrid[ys, xs]
        near = (yy - sy) ** 2 + (xx - sx) ** 2 <= r0 * r0
        free[ys, xs] |= near & ~grid.lethal[ys, xs]
        if grid.lethal[sy, sx]:  # gap filling or a scan of the robot itself closed its own cell
            own = int(math.ceil(0.3 / res))
            free[max(0, sy - own):sy + own + 1, max(0, sx - own):sx + own + 1] = True
        gy, gx = grid.cell(goal[0], goal[1])
        snapped = False
        if not free[gy, gx]:
            rs = int(math.ceil(NAV_GOAL_SNAP / res))
            wy, wx = slice(max(0, gy - rs), gy + rs + 1), slice(max(0, gx - rs), gx + rs + 1)
            cand = np.argwhere(free[wy, wx])
            if not cand.shape[0]:
                raise PlanError(f"the target is inside an obstacle (no free cell within {NAV_GOAL_SNAP:.1f} m "
                                f"with {p['clearance']:.2f} m clearance)")
            cand += np.array([wy.start, wx.start])
            best = cand[np.argmin((cand[:, 0] - gy) ** 2 + (cand[:, 1] - gx) ** 2)]
            gy, gx = int(best[0]), int(best[1])
            snapped = True
        cells = self._astar(grid, free, (sy, sx), (gy, gx))
        # Straight legs between corners (line of sight on the free grid), then short steps.
        corners = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = i + 1
            while j + 1 < len(cells) and self._los(free, cells[i], cells[j + 1]):
                j += 1
            corners.append(cells[j])
            i = j
        goal_xy = (float(goal[0]), float(goal[1])) if not snapped else grid.centre(gy, gx)
        points = [(float(start[0]), float(start[1]))] + [grid.centre(*c) for c in corners[1:-1]] + [goal_xy]
        points = [pt for k, pt in enumerate(points) if k == 0 or math.dist(pt, points[k - 1]) > 0.05]
        if len(points) == 1:
            points.append(goal_xy)
        path, step = [points[0]], float(p["max_step"])
        for a, b in zip(points, points[1:]):
            n = max(1, int(math.ceil(math.dist(a, b) / step)))
            path += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
        waypoints = []
        for k in range(1, len(path)):
            if k == len(path) - 1:
                yaw = float(goal[2]) if len(goal) > 2 else math.atan2(path[k][1] - path[k - 1][1], path[k][0] - path[k - 1][0])
            else:  # face the next leg on arrival
                yaw = math.atan2(path[k + 1][1] - path[k][1], path[k + 1][0] - path[k][0])
            waypoints.append({"x": round(path[k][0], 3), "y": round(path[k][1], 3), "yaw": round(yaw, 4)})
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        return {"ok": True, "path": [[round(a, 3), round(b, 3)] for a, b in points], "waypoints": waypoints,
                "length": round(length, 2), "snapped": snapped,
                "goal": {"x": round(goal_xy[0], 3), "y": round(goal_xy[1], 3), "yaw": waypoints[-1]["yaw"]},
                "requested": {"x": float(goal[0]), "y": float(goal[1])},
                "ms": round((time.perf_counter() - started) * 1000.0, 1), "stamp": time.time()}

    @staticmethod
    def _los(free: Any, a: tuple[int, int], b: tuple[int, int]) -> bool:
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        for k in range(n + 1):
            t = k / n
            if not free[int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t))]:
                return False
        return True

    def _astar(self, grid: NavGrid, free: Any, s: tuple[int, int], g: tuple[int, int]) -> list[tuple[int, int]]:
        import heapq
        w, h = grid.w, grid.h
        soft_c = max(1e-6, float(self.p["soft_margin"]) / grid.res)
        # Cost per cell: 1 in open space, up to 5 right at the clearance edge (keeps the path centred).
        mult = (1.0 + 4.0 * np.clip((grid.clear_c + soft_c - grid.dist) / soft_c, 0.0, 1.0)).ravel().tolist()
        freel = free.ravel().tolist()
        start, target = s[0] * w + s[1], g[0] * w + g[1]
        gy, gx = g
        sq2 = math.sqrt(2.0)

        def heur(n: int) -> float:
            dy, dx = abs(n // w - gy), abs(n % w - gx)
            return (dx + dy) + (sq2 - 2.0) * min(dx, dy)

        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, sq2), (1, -1, sq2), (-1, 1, sq2), (-1, -1, sq2)]
        best = {start: 0.0}
        came: dict[int, int] = {}
        heap = [(heur(start), 0.0, start)]
        expansions = 0
        while heap:
            _f, cost, cur = heapq.heappop(heap)
            if cur == target:
                break
            if cost > best.get(cur, math.inf):
                continue
            expansions += 1
            if expansions > NAV_MAX_EXPANSIONS:
                raise PlanError("the search area is too large")
            cy, cx = divmod(cur, w)
            for dx, dy, c in moves:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                n = ny * w + nx
                if not freel[n] or (dx and dy and not (freel[cy * w + nx] and freel[ny * w + cx])):
                    continue  # no corner cutting past an obstacle
                new = cost + c * mult[n]
                if new < best.get(n, math.inf):
                    best[n] = new
                    came[n] = cur
                    heapq.heappush(heap, (new + heur(n), new, n))
        else:
            raise PlanError("no free path to the target (every route passes closer to mapped points than the clearance)")
        cells, cur = [target], target
        while cur != start:
            cur = came[cur]
            cells.append(cur)
        return [divmod(c, w) for c in reversed(cells)]


class SlamViewNav(SlamViewV4):
    """SlamViewV4 plus the navigation layer: planned paths, shown on the map, walked step by step."""

    def __init__(self, robot: Any) -> None:
        self.nav_params = dict(NAV_DEFAULTS)
        self.on_params: Any = None  # the dashboard keeps the clearances in its settings
        self.nav: dict[str, Any] = {"plan": None, "status": "idle", "message": "", "active": None, "replans": 0}
        self._nav_lock = threading.Lock()
        self._nav_grid: NavGrid | None = None
        self._grid_rev = 0
        self._grid_export: dict[str, Any] | None = None
        self._blocks: list[tuple[float, float, float]] = []
        super().__init__(robot)

    # -- planning ----------------------------------------------------------
    def _plan_points(self) -> Any:
        with self.lock:
            parts = [self.map_pts[:, :2]]
            if self.nav_params["use_live"] and self.live_pts.shape[0]:
                parts.append(self.live_pts[:, :2])
        return np.concatenate(parts).astype(np.float64)

    def plan_to(self, goal: dict[str, Any], start: tuple[float, float, float] | None = None,
                show: bool = True, clearance: float | None = None) -> dict[str, Any]:
        """A path at the clearance; if there is none, one more try at min_clearance (a narrow door).
        show=False: a check only, the plan and grid on the map stay as they are."""
        if np is None:
            raise PlanError("the path planner needs numpy")
        start = start or self.pose()
        if start is None:
            raise PlanError("no SLAM pose yet")
        target = (float(goal["x"]), float(goal["y"]), float(goal.get("yaw", 0.0)))
        pts = self._plan_points()
        first = float(self.nav_params["clearance"]) if clearance is None else float(clearance)
        tries = [first]
        if clearance is None and float(self.nav_params["min_clearance"]) < first - 0.01:
            tries.append(float(self.nav_params["min_clearance"]))
        plan = grid = None
        for k, clear in enumerate(tries):
            planner = GridPlanner({**self.nav_params, "clearance": clear})
            grid = planner.build(pts, start[:2], target[:2], list(self._blocks))
            try:
                plan = planner.plan(grid, start[:2], target)
                plan["clearance"] = clear
                plan["narrow"] = k > 0
                break
            except PlanError as exc:
                if k == len(tries) - 1:
                    if show:
                        self._show_grid(grid)
                    raise PlanError(f"{exc}; also tried {clear:.2f} m" if k else str(exc)) from None
        if show:
            self._show_grid(grid)
        plan["blocks"] = [[round(b[0], 2), round(b[1], 2), b[2]] for b in self._blocks]
        if show:
            with self._nav_lock:
                self.nav["plan"] = plan
        return plan

    def _show_grid(self, grid: NavGrid) -> None:
        with self._nav_lock:
            self._nav_grid, self._grid_export = grid, None
            self._grid_rev += 1

    def nav_grid(self) -> dict[str, Any]:
        with self._nav_lock:
            grid, rev = self._nav_grid, self._grid_rev
            if grid is None:
                return {"rev": rev, "w": 0}
            if self._grid_export is None:
                self._grid_export = grid.export()
            return {"rev": rev, **self._grid_export}

    def _set_nav(self, status: str, message: str = "", **extra: Any) -> None:
        with self._nav_lock:
            self.nav.update(status=status, message=message, **extra)

    def set_nav_params(self, params: dict[str, Any]) -> dict[str, Any]:
        for key, value in (params or {}).items():
            if key in ("use_planner", "use_live", "nudge"):
                self.nav_params[key] = bool(value)
            elif key in NAV_LIMITS:
                low, high = NAV_LIMITS[key]
                cast = int if key in ("min_points", "max_replans", "nudge_max") else float
                self.nav_params[key] = cast(max(low, min(high, float(value))))
        if self.on_params is not None:
            try:
                self.on_params(self.nav_params)
            except Exception:
                pass
        return {"ok": True, "label": "planner", "message": "Planner settings saved", "nav_params": self.nav_params}

    # -- operations --------------------------------------------------------
    def action(self, body: dict[str, Any]) -> dict[str, Any]:
        name = str(body.get("action", ""))
        if name == "nav_params":
            return self.set_nav_params(body.get("params") or {})
        if name == "nav_clear":
            if self.task_state.get("running"):
                return {"ok": False, "label": "plan", "message": "Navigation is running; cancel it first."}
            self._blocks = []
            self._set_nav("idle", "", plan=None, active=None, replans=0)
            return {"ok": True, "label": "plan", "message": "Path cleared"}
        if name in ("nav_plan", "nav_go"):
            plan = (self.nav.get("plan") or {}) if "x" not in body else {}
            goal = ({"x": float(body["x"]), "y": float(body["y"]), "yaw": float(body.get("yaw", 0.0))} if "x" in body
                    else plan.get("goal"))
            if not goal:
                raise ValueError("No target: give x, y (and yaw) or plan a path first")
            if name == "nav_go":
                result = self._start_tasks([{**goal, "name": str(body.get("name") or "goal")}])
                how = ("Walking the planned path step by step" if self.nav_params["use_planner"]
                       else "Walking with the robot's own planner")
                return self._record({"label": "nav_go", "stamp": time.time(), **result, "message": how})
            if self.task_state.get("running"):
                return {"ok": False, "label": "plan", "message": "Navigation is running; cancel it before planning a new path."}
            self._blocks = []
            try:
                plan = self.plan_to(goal)
            except PlanError as exc:
                self._set_nav("no path", str(exc), plan=None, active=None)
                return {"ok": False, "label": "plan", "message": str(exc)}
            narrow = f" · narrow passage: {plan['clearance']:.2f} m clearance" if plan.get("narrow") else ""
            self._set_nav("planned", f"{plan['length']:.1f} m in {len(plan['waypoints'])} steps{narrow}", active=None, replans=0)
            return {"ok": True, "label": "plan", "plan": plan,
                    "message": f"path {plan['length']:.1f} m · {len(plan['waypoints'])} steps"
                               + (" · target moved off an obstacle" if plan["snapped"] else "") + narrow}
        return super().action(body)

    def status(self) -> dict[str, Any]:
        out = super().status()
        with self._nav_lock:
            out["nav"] = {**self.nav, "params": dict(self.nav_params), "grid_rev": self._grid_rev,
                          "blocks": [[round(b[0], 2), round(b[1], 2), b[2]] for b in self._blocks]}
        return out

    # -- walking the path ----------------------------------------------------
    def _run_tasks(self, tasks: list[dict[str, Any]], cancel: threading.Event, tolerance: float = 0.35,
                   timeout: float = 120.0) -> None:
        if np is None:
            return super()._run_tasks(tasks, cancel, tolerance, timeout)
        planned = bool(self.nav_params["use_planner"])
        walk = self._walk_planned if planned else self._walk_direct
        total = len(tasks)
        for index, task in enumerate(tasks):
            if cancel.is_set():
                break
            self._blocks = []
            ok, phase, message = walk(task, index, total, cancel)
            if not ok:
                self.task_state = {"running": False, "index": index, "total": total, "phase": phase,
                                   "message": f"{task.get('name', 'target')}: {message}"}
                self._set_nav(phase, message, active=None)
                return
        self.goal = None
        done = not cancel.is_set()
        how = " along planned paths" if planned else ""
        self.task_state = {"running": False, "total": total, "phase": "done" if done else "cancelled",
                           "message": f"Reached {total} target(s){how}" if done else "Sequence cancelled"}
        self._set_nav("arrived" if done else "cancelled", self.task_state["message"], active=None)

    def _send_nav(self, step: dict[str, float], label: str) -> dict[str, Any]:
        with self.rpc_lock:
            result = base._rpc_result("pose_nav", self.robot.pose_nav(step["x"], step["y"], step["yaw"]))
        self._record({**result, "message": f"{label} → {step['x']:.2f}, {step['y']:.2f}: {result['message']}"})
        return result

    def _walk_planned(self, task: dict[str, Any], index: int, total: int, cancel: threading.Event) -> tuple[bool, str, str]:
        goal = {"x": float(task["x"]), "y": float(task["y"]), "yaw": float(task.get("yaw", 0.0))}
        replans = nudges = 0
        while not cancel.is_set():
            self.task_state = {"running": True, "index": index, "total": total, "target": task, "phase": "planning"}
            try:
                plan = self.plan_to(goal)
            except PlanError as exc:
                return False, "failed", f"no path: {exc}"
            steps = plan["waypoints"]
            narrow = f" · narrow passage ({plan['clearance']:.2f} m clearance)" if plan.get("narrow") else ""
            self._set_nav("walking", f"{plan['length']:.1f} m in {len(steps)} steps{narrow}"
                          + (f" (replan {replans})" if replans else ""), active=0, replans=replans)
            stuck: tuple[dict[str, float], str] | None = None
            k = 0
            while k < len(steps):
                step = steps[k]
                final = k == len(steps) - 1
                self._set_nav("walking", f"step {k + 1}/{len(steps)}" + (f" · replan {replans}" if replans else ""), active=k)
                result = self._send_nav(step, f"step {k + 1}/{len(steps)}")
                if not result["ok"]:
                    outcome = f"robot rejected step {k + 1}: {result['message']}"
                else:
                    self.goal = dict(step)
                    outcome = self._wait_step(step, final, task, index, total, k, len(steps), cancel)
                    if outcome == "arrived":
                        k += 1
                        continue
                    if outcome == "cancelled":
                        return False, "cancelled", "cancelled"
                    outcome = f"step {k + 1}: {outcome}"
                # The robot stopped (blocked, stuck or rejected): if the map has room, small steps to the next point.
                if self.nav_params["nudge"] and nudges < int(self.nav_params["nudge_max"]):
                    nudges += 1
                    done, reached, note = self._nudge_to(steps, k, task, index, total, cancel, outcome)
                    if done is None:
                        return False, "cancelled", "cancelled"
                    if done:
                        k = reached + 1
                        continue
                    outcome += f"; small steps: {note}"
                stuck = (step, outcome)
                break
            else:
                return True, "arrived", ""
            replans += 1
            if replans > int(self.nav_params["max_replans"]):
                return False, "blocked", f"still blocked after {replans - 1} re-plans ({stuck[1]})"
            self._pause_robot_nav()
            self._add_block(stuck[0], rejected=stuck[1].startswith("robot rejected"))
            self._set_nav("re-planning", stuck[1], replans=replans)
        return False, "cancelled", "cancelled"

    def _walk_direct(self, task: dict[str, Any], index: int, total: int, cancel: threading.Event) -> tuple[bool, str, str]:
        """Planner off: the goal goes to the robot's own planner.  When the robot stops (it reports a door
        as blocked) and the map has room, the next stretch of a path planned here is walked in small
        steps, then the goal is sent again."""
        goal = {"x": float(task["x"]), "y": float(task["y"]), "yaw": float(task.get("yaw", 0.0))}
        nudges = 0
        while not cancel.is_set():
            self.task_state = {"running": True, "index": index, "total": total, "target": task, "phase": "sending"}
            result = self._send_nav(goal, str(task.get("name", "goal")))
            if not result["ok"]:
                outcome = f"robot rejected the target: {result['message']}"
            else:
                self.goal = dict(goal)
                self._set_nav("walking", "the robot's own planner" + (f" · after {nudges} small-step recoveries" if nudges else ""))
                outcome = self._wait_step(goal, True, task, index, total, 0, 1, cancel)
                if outcome == "arrived":
                    return True, "arrived", ""
                if outcome == "cancelled":
                    return False, "cancelled", "cancelled"
            if not self.nav_params["nudge"] or nudges >= int(self.nav_params["nudge_max"]):
                return False, "blocked", outcome + (f" (after {nudges} small-step recoveries)" if nudges else "")
            nudges += 1
            try:
                plan = self.plan_to(goal)
            except PlanError as exc:
                self._pause_robot_nav()
                return False, "blocked", f"{outcome}; the map has no room either: {exc}"
            path, whole = self._path_head(plan["path"], NUDGE_MAX_LEN - 1.5)
            self._pause_robot_nav()
            before = self.pose()
            self._set_nav("small steps", f"{outcome} - the map has room ({plan['clearance']:.2f} m clearance): "
                                         f"small steps along the next {self._path_len(path):.1f} m", active=None)
            ok, note = self._small_steps(path, goal["yaw"] if whole else None, task, index, total, cancel)
            self._record({"ok": bool(ok), "label": "small steps", "stamp": time.time(), "message": f"small steps: {note}"})
            if ok is None:
                return False, "cancelled", "cancelled"
            if not ok:
                after = self.pose()
                if before is None or after is None or math.dist(before[:2], after[:2]) < 0.3:
                    return False, "blocked", f"{outcome}; small steps: {note}"
                # Some way made before they stalled: the robot's planner gets the goal again from here.
            elif whole:
                return True, "arrived", ""
        return False, "cancelled", "cancelled"

    # -- small steps (the robot's navigation reports blocked where the map has room) ----------------
    def _pause_robot_nav(self) -> None:
        with self.rpc_lock:
            try:
                self.robot.pause_nav()
            except Exception:
                pass

    @staticmethod
    def _path_len(path: list[tuple[float, float]]) -> float:
        return sum(math.dist(a, b) for a, b in zip(path, path[1:]))

    @staticmethod
    def _path_head(path: list[Any], length: float) -> tuple[list[tuple[float, float]], bool]:
        """The first `length` metres of a polyline; (points, whether it is the whole path)."""
        pts = [(float(p[0]), float(p[1])) for p in path]
        out, left = [pts[0]], float(length)
        for a, b in zip(pts, pts[1:]):
            d = math.dist(a, b)
            if d >= left:
                t = left / d if d > 1e-9 else 1.0
                out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
                return out, d - left < 0.3 and b == pts[-1]
            out.append(b)
            left -= d
        return out, True

    def _nudge_to(self, steps: list[dict[str, float]], k: int, task: dict[str, Any], index: int, total: int,
                  cancel: threading.Event, reason: str) -> tuple[bool | None, int, str]:
        """Is there room on the map from here to the next path point?  Then: cancel the robot's navigation
        and walk there in small steps.  (True, reached index, note), (False, k, why) or (None, ...) if cancelled."""
        pose = self.pose()
        if pose is None:
            return False, k, "no SLAM pose"
        j = k
        if math.hypot(steps[k]["x"] - pose[0], steps[k]["y"] - pose[1]) < 0.6 and k + 1 < len(steps):
            j = k + 1  # the stuck point is right here (in the door): through to the one after it
        target = steps[j]
        try:
            check = self.plan_to(target, show=False, clearance=float(self.nav_params["min_clearance"]))
        except PlanError as exc:
            return False, k, f"the map has no room either ({exc})"
        if check["length"] > NUDGE_MAX_LEN:
            return False, k, f"the free way to point {j + 1} is a {check['length']:.1f} m detour"
        self._pause_robot_nav()
        self._set_nav("small steps", f"{reason} - the map has room: small steps to point {j + 1} "
                                     f"({check['length']:.1f} m)", active=j)
        final_yaw = float(target["yaw"]) if j == len(steps) - 1 else None
        ok, note = self._small_steps(check["path"], final_yaw, task, index, total, cancel)
        self._record({"ok": bool(ok), "label": "small steps", "stamp": time.time(),
                      "message": f"small steps to point {j + 1}: {note}"})
        return ok, j, note

    def _obstacle_ahead(self, pose: tuple[float, float, float]) -> str:
        """Fresh scan points right in front of the body on the walking line ('' = clear or no scan)."""
        if not self.registered_fresh():
            return ""
        pts = self._obstacles_map(self._registered[0], self._floor.get("map", 0.0))
        if pts.shape[0] == 0:
            return ""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        hit = (bx > 0.0) & (bx < NUDGE_STOP_AHEAD) & (np.abs(by) < NUDGE_HALF_WIDTH) & (np.hypot(bx, by) >= SELF_RADIUS)
        if int(hit.sum()) < 3:
            return ""
        return f"something {float(bx[hit].min()):.2f} m in front of the robot ({int(hit.sum())} scan points)"

    def _small_steps(self, path: list[Any], final_yaw: float | None, task: dict[str, Any], index: int, total: int,
                     cancel: threading.Event) -> tuple[bool | None, str]:
        """Slow walking along a short path with velocity commands (each a ~1 s lease, so the robot stops by
        itself if this stops), turning toward each point first; stops for anything right in front."""
        pts: list[tuple[float, float]] = []
        for a, b in zip(path, path[1:]):
            n = max(1, int(math.ceil(math.dist(a, b) / NUDGE_SPACING)))
            pts += [(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n) for t in range(1, n + 1)]
        if not pts:
            return True, "already there"
        after = [0.0] * len(pts)  # path length after point i
        for i in range(len(pts) - 2, -1, -1):
            after[i] = after[i + 1] + math.dist(pts[i], pts[i + 1])
        speed = float(self.nav_params["nudge_speed"])
        started = time.time()
        deadline = started + 20.0 + 4.0 * (after[0] + 0.5) / speed
        best, best_t, i = math.inf, started, 0
        self.goal = {"x": pts[-1][0], "y": pts[-1][1], "yaw": final_yaw if final_yaw is not None else 0.0}

        def send(vx: float, vyaw: float) -> None:
            with self.rpc_lock:
                self.robot.loco_move(vx, 0.0, vyaw, duration_s=None, continuous=False)

        try:
            while True:
                if cancel.is_set():
                    return None, "cancelled"
                now = time.time()
                if now > deadline:
                    return False, f"timed out after {now - started:.0f} s"
                pose = self.pose()
                if pose is None:
                    return False, "no SLAM pose"
                while i < len(pts) - 1 and math.dist(pts[i], pose[:2]) < 0.2:
                    i += 1
                d = math.dist(pts[i], pose[:2])
                remaining = d + after[i]
                if remaining < best - 0.05:
                    best, best_t = remaining, now
                elif now - best_t > 10.0:
                    return False, f"no progress for 10 s ({remaining:.2f} m left)"
                if i == len(pts) - 1 and d < 0.12:
                    break
                err = math.atan2(pts[i][1] - pose[1], pts[i][0] - pose[0]) - pose[2]
                err = math.atan2(math.sin(err), math.cos(err))
                if abs(err) > 0.45:  # turn on the spot toward the point first
                    vx, vyaw = 0.0, max(-0.5, min(0.5, 1.5 * err))
                else:
                    ahead = self._obstacle_ahead(pose)
                    if ahead:
                        return False, ahead
                    vx = speed if remaining > 0.3 else max(0.06, speed * remaining / 0.3)
                    vyaw = max(-0.4, min(0.4, 1.2 * err))
                send(vx, vyaw)
                self.task_state = {"running": True, "index": index, "total": total, "target": task, "phase": "small steps",
                                   "elapsed": now - started, "message": f"{remaining:.2f} m left"}
                cancel.wait(0.15)
            if final_yaw is not None:
                turn_end = time.time() + 10.0
                while time.time() < turn_end and not cancel.is_set():
                    pose = self.pose()
                    if pose is None:
                        break
                    err = math.atan2(math.sin(final_yaw - pose[2]), math.cos(final_yaw - pose[2]))
                    if abs(err) < 0.1:
                        break
                    send(0.0, max(-0.5, min(0.5, 1.5 * err)))
                    cancel.wait(0.15)
            return True, f"reached in {time.time() - started:.0f} s"
        except Exception as exc:
            return False, f"{type(exc).__name__}: {exc}"
        finally:
            with self.rpc_lock:
                try:
                    self.robot.loco_stop()
                except Exception:
                    pass

    def _add_block(self, step: dict[str, float], rejected: bool) -> None:
        """A virtual obstacle where the robot could not get through: just ahead of it toward the step."""
        pose = self.pose()
        if rejected or pose is None:
            self._blocks.append((step["x"], step["y"], NAV_BLOCK_RADIUS))
            return
        d = math.hypot(step["x"] - pose[0], step["y"] - pose[1])
        if d < 0.05:
            heading = pose[2]
        else:
            heading = math.atan2(step["y"] - pose[1], step["x"] - pose[0])
        reach = min(max(d, 0.3), 0.7)
        self._blocks.append((pose[0] + math.cos(heading) * reach, pose[1] + math.sin(heading) * reach, NAV_BLOCK_RADIUS))

    def _wait_step(self, step: dict[str, float], final: bool, task: dict[str, Any], index: int, total: int,
                   k: int, n: int, cancel: threading.Event) -> str:
        sent = time.time()
        pose = self.pose()
        seg = math.hypot(step["x"] - pose[0], step["y"] - pose[1]) if pose else float(self.nav_params["max_step"])
        deadline = sent + max(30.0, 25.0 * seg + 15.0)
        tol = float(self.nav_params["goal_tolerance"] if final else self.nav_params["pass_radius"])
        stuck_s = float(self.nav_params["stuck_s"])
        best, best_t, blocked_since = math.inf, sent, None
        while time.time() < deadline:
            if cancel.is_set():
                return "cancelled"
            now = time.time()
            try:
                notice = self.robot.get_slam_notice()
            except Exception:
                notice = None
            fresh = bool(notice and notice.get("stamp", 0.0) >= sent)
            if fresh and notice.get("is_arrived") is True:
                return "arrived"
            pose = self.pose()
            d = math.hypot(step["x"] - pose[0], step["y"] - pose[1]) if pose else math.inf
            if d <= tol:
                return "arrived"
            if d < best - 0.1:
                best, best_t = d, now
            blocked = fresh and bool(notice.get("obstacle_blocked"))
            blocked_since = (blocked_since or now) if blocked else None
            self.task_state = {"running": True, "index": index, "total": total, "target": task,
                               "phase": "blocked" if blocked else "moving", "elapsed": now - sent, "step": k + 1, "steps": n}
            if blocked_since is not None and now - blocked_since > 2.0:
                return "the robot reported the path blocked"
            if now - best_t > stuck_s:
                return f"no progress for {stuck_s:.0f} s"
            cancel.wait(0.2)
        return "step timed out"


# ---------------------------------------------------------------------------
# Dashboard and HTTP
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Object detector selection (Settings -> Vision, and the dropdown under "Objects to recognize")
# ---------------------------------------------------------------------------

VISION_BACKENDS = ["yolo", "openai", "ollama"]
VISION_MODELS = {"yolo": "yolov8s-world.pt", "openai": os.environ.get("G1_OPENAI_VISION_MODEL", "gpt-4.1"),
                 "ollama": os.environ.get("G1_OLLAMA_VISION_MODEL", "qwen2.5vl:7b")}
# The sort was tuned on OpenAI scores; YOLO-World scores open-vocabulary objects lower (reports from 0.15).
VISION_MIN_SCORE = {"yolo": 0.15, "openai": 0.4, "ollama": 0.4}
base.g1_cli.DEFAULT_SETTINGS.setdefault("vision_backend", "yolo")
if not any(f[0] == "vision_backend" for f in base.SETTINGS_FIELDS):
    base.SETTINGS_FIELDS += [("vision_backend", "Object detector for /sort and grasping (yolo: YOLO-World, local · "
                              "openai: API · ollama: qwen2.5vl:7b, local)", VISION_BACKENDS, None, None, None, "Vision")]


# Chat backend (Settings -> Voice & AI): Codex app-server (codex_chat.py) or the previous OpenAI chat.
CHAT_BACKENDS = ["codex", "openai"]
base.g1_cli.DEFAULT_SETTINGS.setdefault("chat_backend", "codex")
if not any(f[0] == "chat_backend" for f in base.SETTINGS_FIELDS):
    base.SETTINGS_FIELDS += [("chat_backend", "Chat and intent router (codex: Codex app-server with the robot tools · "
                              "openai: the previous OpenAI chat)", CHAT_BACKENDS, None, None, None, "Voice & AI")]

# Path planner clearance (Settings -> Navigation, sliders); the Path planner panel's fields are the same values.
NAV_SETTINGS = {"nav_clearance": "clearance", "nav_min_clearance": "min_clearance"}
base.g1_cli.DEFAULT_SETTINGS.setdefault("nav_clearance", 0.30)
base.g1_cli.DEFAULT_SETTINGS.setdefault("nav_min_clearance", 0.25)
if not any(f[0] == "nav_clearance" for f in base.SETTINGS_FIELDS):
    base.SETTINGS_FIELDS += [
        ("nav_clearance", "Path planner clearance (m): robot half-width (~0.24) plus margin; paths keep this far "
         "from mapped points", None, 0.01, 0.15, 1.0, "Navigation"),
        ("nav_min_clearance", "Narrow-passage clearance (m): one more try with this when no path fits the "
         "clearance (doors), also the room the small steps need", None, 0.01, 0.15, 1.0, "Navigation"),
    ]

CHAT_VISION_BACKENDS = ["auto", "codex", "openai", "ollama"]
OPENAI_CHAT_MODELS = ["default", "gpt-4.1-mini", "gpt-4.1", "gpt-4o-mini", "gpt-4o"]
OPENAI_VISION_MODELS = ["default", "gpt-4.1-mini", "gpt-4.1", "gpt-4o-mini", "gpt-4o"]
ASR_MODELS = ["gpt-4o-mini-transcribe", "gpt-4o-transcribe", "whisper-1"]


def _ollama_vision_models() -> list[str]:
    try:
        import vision_backends
        found = list(vision_backends.ollama_vision_models())
    except Exception:
        found = []
    return found if OLLAMA_VISION_MODEL in found else [OLLAMA_VISION_MODEL] + found


def register_model_settings() -> None:
    """Which model does which part of the chat (Settings -> Voice & AI); the lists come from the installed tools."""
    defaults, fields = base.g1_cli.DEFAULT_SETTINGS, []
    try:
        import codex_chat
        codex_chat.register_settings(base, codex_chat.codex_models())
    except ImportError:
        pass
    defaults.setdefault("chat_vision_backend", "auto")
    defaults.setdefault("ollama_vision_model", OLLAMA_VISION_MODEL)
    defaults.setdefault("openai_chat_model", "default")
    defaults.setdefault("openai_vision_model", "default")
    defaults.setdefault("asr_openai_model", voice_input.ASR_MODEL if voice_input.ASR_MODEL in ASR_MODELS else ASR_MODELS[0])
    fields += [
        ("chat_vision_backend", "Camera questions in the chat, describe_view (auto: Codex, then OpenAI, then the local "
         "Ollama model, each one only if the one before fails)", CHAT_VISION_BACKENDS, None, None, None, "Voice & AI"),
        ("ollama_vision_model", "Local Ollama model for camera questions", _ollama_vision_models(), None, None, None, "Voice & AI"),
        ("openai_chat_model", "OpenAI model of the OpenAI chat (fallback when Codex fails; default: --model / "
         "OPENAI_CHAT_MODEL; needs API credits)", OPENAI_CHAT_MODELS, None, None, None, "Voice & AI"),
        ("openai_vision_model", "OpenAI model for camera questions (default: the agent's vision.openai_model)",
         OPENAI_VISION_MODELS, None, None, None, "Voice & AI"),
        ("asr_openai_model", "OpenAI speech-to-text model (the chat microphone's OpenAI engine; the Browser engine "
         "needs none)", ASR_MODELS, None, None, None, "Voice & AI"),
    ]
    existing = {f[0] for f in base.SETTINGS_FIELDS}
    base.SETTINGS_FIELDS += [f for f in fields if f[0] not in existing]


class SortSessionV4(v3.SortSessionV3):
    """SortSessionV3 with the object detector from the vision_backend setting (vision_backends.
    SwitchableVision: switched live; the slow model backends label depth boxes in the background)."""

    def pipeline(self) -> Any:
        before = self._pipeline
        pipeline = super().pipeline()
        if pipeline is not before and not self.dash.off_robot:
            self.apply_vision(pipeline)
        return pipeline

    def apply_vision(self, pipeline: Any = None) -> str:
        import dataclasses
        import vision_backends
        pipeline = pipeline or self._pipeline
        backend = str(self.dash.settings.get("vision_backend", "yolo"))
        if backend not in VISION_BACKENDS:
            backend = "yolo"
        model = VISION_MODELS[backend]
        if pipeline is None or self.dash.off_robot:
            return f"{backend} ({model}) is used when the sort pipeline starts"
        sv = getattr(pipeline, "vision", None)
        if isinstance(sv, vision_backends.SwitchableVision):
            detector = sv.switch(backend, model)  # raises and keeps the old detector if it cannot start
        else:
            sv = vision_backends.SwitchableVision(backend, model)
            with pipeline.lock:
                prompt = pipeline._vision_prompt
            classes = sv.set_prompt(prompt)
            with pipeline.lock:
                pipeline.vision, pipeline.vision_classes = sv, classes
            detector = sv.inner
        pipeline.vision_backend, pipeline.vision_model = backend, model
        pipeline.vision_status = f"on ({backend}: {model})" if detector.available else f"off ({detector.error})"
        pipeline.cfg.tuning = dataclasses.replace(pipeline.cfg.tuning, min_detection_score=VISION_MIN_SCORE[backend])
        if self.sorter is not None and self.sorter.cfg is not pipeline.cfg:
            self.sorter.cfg.tuning = dataclasses.replace(self.sorter.cfg.tuning, min_detection_score=VISION_MIN_SCORE[backend])
        return pipeline.vision_status


class DashboardV4(v3.DashboardV3):
    codex: Any = None  # codex_chat.CodexChat once installed

    def bind_nav_settings(self) -> None:
        """The planner starts with the saved clearance settings; the Path planner panel saves into them."""
        slam = getattr(self, "slam", None)
        if not isinstance(slam, SlamViewNav):
            return
        slam.set_nav_params({param: self.settings.get(key, base.g1_cli.DEFAULT_SETTINGS[key])
                             for key, param in NAV_SETTINGS.items()})

        def saved(params: dict[str, Any]) -> None:
            changed = False
            for key, param in NAV_SETTINGS.items():
                value = round(float(params[param]), 3)
                if self.settings.get(key) != value:
                    self.settings[key] = value
                    changed = True
            if changed:
                self._persist_settings()
        slam.on_params = saved

    def update_setting(self, key: str, value: Any) -> dict[str, Any]:
        out = super().update_setting(key, value)
        if key in NAV_SETTINGS and isinstance(getattr(self, "slam", None), SlamViewNav):
            self.slam.set_nav_params({NAV_SETTINGS[key]: self.settings[key]})
        if key == "chat_backend" and self.codex is not None:
            self.codex.enabled = self.settings.get("chat_backend") != "openai"
            self.say("system", f"Chat: {'Codex (' + self.codex.describe() + ')' if self.codex.enabled else 'previous OpenAI chat'}")
        if key in ("codex_chat_model", "codex_chat_effort") and self.codex is not None:
            self.say("system", f"Codex chat: {self.codex.describe()} from the next message"
                     + (" (a new conversation)" if key == "codex_chat_model" else ""))
        if key in ("openai_chat_model", "asr_openai_model"):
            self.apply_model_settings()
        if key == "vision_backend" and isinstance(getattr(self, "sort", None), SortSessionV4):
            try:
                self.say("system", f"Object detector: {self.sort.apply_vision()}")
            except Exception as exc:
                self.say("error", f"Object detector {value} could not start ({exc}); the previous one stays")
                raise ValueError(f"{value}: {exc}") from exc
        return out

    def slam_action(self, body: dict[str, Any]) -> dict[str, Any]:
        if body.get("action") == "nav_go":  # walks the robot, like pose_nav
            block = self._mocap_block()
            if block:
                raise ValueError(block)
        return super().slam_action(body)

    def clear(self) -> dict[str, Any]:
        out = super().clear()
        if self.codex is not None:
            self.codex.reset()  # a new Codex conversation too
        return out

    def enable_codex_chat(self) -> None:
        try:
            import codex_chat
        except ImportError as exc:
            # codex_chat.py is optional: without it the previous OpenAI chat stays active.
            self.say("system", f"Codex chat not available ({exc}); using the OpenAI chat.")
            return
        try:
            self.codex = codex_chat.install_codex_chat(self)
        except Exception as exc:
            self.say("error", f"Codex chat could not be installed: {type(exc).__name__}: {exc}")
            return
        if self.codex is not None:
            self.codex.enabled = self.settings.get("chat_backend", "codex") != "openai"
            self.say("system", "Chat: " + (f"Codex ({self.codex.describe()}; OpenAI chat and local commands as fallback)"
                                           if self.codex.enabled else "OpenAI chat (chat_backend = openai)"))
        self.apply_model_settings()

    def apply_model_settings(self) -> None:
        """The model settings that live in other objects: the OpenAI chat's model and the OpenAI ASR model."""
        voice_input.ASR_MODEL = str(self.settings.get("asr_openai_model") or voice_input.ASR_MODEL)
        llm = getattr(self.agent, "llm", None)
        if llm is not None and hasattr(llm, "model"):
            if not hasattr(self, "_openai_default_model"):
                self._openai_default_model = llm.model
            chosen = str(self.settings.get("openai_chat_model", "default"))
            llm.model = self._openai_default_model if chosen == "default" else chosen

    def enable_chat_vision(self) -> None:
        try:
            if install_chat_vision(self):
                self.say("system", "Chat vision uses the dashboard camera (vision.rgbd_enabled is on for this session).")
        except Exception as exc:
            self.say("error", f"Chat vision could not be connected to the dashboard camera: {type(exc).__name__}: {exc}")


class HandlerV4(v3.HandlerV3):
    """Adds the binary obstacle scan and local map downloads (both need a session)."""

    server_version = "G1DashboardV4/1.0"

    def _send_bytes(self, body: bytes, content_type: str, filename: str | None = None) -> None:
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if filename:
            self.send_header("Content-Disposition", f"attachment; filename*=UTF-8''{quote(filename)}")
        self.end_headers()
        self.wfile.write(body)

    def _dispatch(self, method: str) -> None:
        url = urlparse(self.path)
        if method == "GET" and url.path in ("/api/v4/obstacles", "/api/v4/slam/map-file"):
            if not self.auth.check(self._token(url)):
                self.close_connection = True
                return self._json({"error": "Please log in."}, 401)
            query = {k: v[-1] for k, v in parse_qs(url.query).items()}
            slam = self.dash.slam
            try:
                if url.path == "/api/v4/obstacles":
                    radius = float(query.get("range", 8.0))
                    if slam is None:
                        return self._json({"error": "The obstacle view needs the live robot."}, 409)
                    return self._send_bytes(slam.obstacle_packet(radius), "application/octet-stream")
                if slam is None:
                    return self._json({"error": "No SLAM on this dashboard."}, 409)
                path = slam.local_file(str(query.get("name", "")))
                return self._send_bytes(path.read_bytes(), "application/octet-stream", path.name)
            except ValueError as exc:
                return self._json({"error": str(exc)}, 400)
            except (BrokenPipeError, ConnectionResetError):
                return None
        return super()._dispatch(method)


# ---------------------------------------------------------------------------
# Page
# ---------------------------------------------------------------------------

def _patch(text: str, old: str, new: str, count: int = 1) -> str:
    found = text.count(old)
    if found != count:
        raise RuntimeError(f"V3 page changed; V4 expected {count} of {old[:70]!r}, found {found}")
    return text.replace(old, new)


V4_CSS = r"""
#obst{width:100%;height:100%;display:block;cursor:grab;touch-action:none}#obst.drag{cursor:grabbing}
.ob-hud{position:absolute;left:10px;top:10px;z-index:2;display:flex;flex-direction:column;gap:4px;pointer-events:none;font-size:12px}
.ob-hud span{background:rgba(0,0,0,.5);color:#fff;padding:3px 8px;border-radius:8px;width:max-content;max-width:calc(100vw - 60px)}
.ob-hud .near{font-weight:700}
.ob-tools{position:absolute;right:10px;top:10px;display:flex;gap:6px;z-index:2;align-items:center}
.ob-tools select{padding:4px 6px;font-size:12px}
.ob-layers{position:absolute;left:10px;bottom:10px;z-index:2;background:rgba(0,0,0,.45);color:#fff;padding:5px 9px;border-radius:9px;font-size:11.5px;display:flex;gap:10px;flex-wrap:wrap;align-items:center}
.ob-legend{position:absolute;right:10px;bottom:10px;z-index:2;font-size:11.5px;display:flex;align-items:center;gap:6px;background:rgba(0,0,0,.45);color:#fff;padding:5px 9px;border-radius:9px}
.ob-legend i{display:block;width:110px;height:8px;border-radius:5px}
.map-store .li{gap:6px}.map-store .li .grow{min-width:0;overflow-wrap:anywhere}
@media (max-width:900px){.ob-layers{right:10px;bottom:44px}.ob-legend{bottom:10px}}
"""

OBSTACLE_VIEW = r"""<div class="sview" data-v="obstacles"><canvas id="obst" aria-label="Obstacles around the robot"></canvas>
        <div class="ob-hud" id="ob-hud"><span>Obstacles · waiting for the LiDAR scan…</span></div>
        <div class="ob-tools"><select id="ob-range" aria-label="Range"><option value="2">2 m</option><option value="3">3 m</option><option value="5">5 m</option><option value="8">8 m</option><option value="12">12 m</option></select>
          <button class="btn sm" id="ob-mode" type="button">Top</button><button class="btn sm" id="ob-reset" type="button">Reset</button></div>
        <div class="ob-layers"><label><input type="checkbox" id="ob-floor"> floor points</label><label><input type="checkbox" id="ob-free" checked> free space</label><span>drag orbit · wheel zoom</span></div>
        <div class="ob-legend"><span id="ob-far">5 m</span><i id="ob-cbar"></i><span>near</span></div></div>
      <canvas id="ov"></canvas>"""

MAP_STORE = r"""<button class="btn sm" data-slam="relocate">Relocate</button></div>
        <div class="section-title">Where maps are saved</div><div id="map-store" class="map-store small"></div>"""

V4_JS = r"""
/* ---------- V4: saved maps in the SLAM section ---------- */
RISKY.relocate='Relocate against the saved map at the current pose? The map view is cleared and then shows only the saved map.';
RISKY.save_map='Save the map? It is stored on the robot\'s main board, and a copy is written on this computer.';
function fmtBytes(n){return n>1048576?(n/1048576).toFixed(1)+' MB':Math.max(1,Math.round(n/1024))+' kB';}
async function downloadMap(name){try{const r=await fetch('/api/v4/slam/map-file?name='+encodeURIComponent(name));
    if(!r.ok)throw new Error((await r.json().catch(()=>({}))).error||('HTTP '+r.status));
    const url=URL.createObjectURL(await r.blob());const a=h('a',{href:url,download:name});document.body.append(a);a.click();setTimeout(()=>{URL.revokeObjectURL(url);a.remove();},2000);}
  catch(e){toast(e.message,'err');}}
let mapStoreKey='';
function renderMapStore(s){const el=$('#map-store');if(!el)return;const maps=s.local_maps||[];
  const key=JSON.stringify([s.map_path,s.local_dir,s.local_copy,s.map_source_label,s.raw_points,maps.map(m=>m.file)]);if(key===mapStoreKey)return;mapStoreKey=key;el.innerHTML='';
  const kv=h('div',{class:'kv'});const row=(a,b)=>kv.append(h('div',{},a),h('div',{class:'mono',style:'overflow-wrap:anywhere'},b));
  row('robot main board',s.map_path||'—');row('this computer',s.local_dir||'—');row('copy of this map',s.local_copy||'none');row('map view',s.map_source_label||'—');
  if(s.mapping)row('mapping cloud',`${s.raw_points||0} points collected`);el.append(kv);
  el.append(h('p',{class:'muted',style:'margin:6px 0'},'Relocate loads the map from the main board path. The main board cannot be read from here, so the dashboard keeps its own PCD copy of each map you save.'));
  if(!maps.length){el.append(h('div',{class:'muted'},'No local copies yet. Save map writes one.'));return;}
  for(const m of maps)el.append(h('div',{class:'li'},h('span',{class:'grow'},h('b',{class:'mono'},m.file),h('div',{class:'muted'},`${m.saved} · ${m.points} points · ${fmtBytes(m.size)} · from ${m.mainboard_path}`)),
    h('button',{class:'btn sm ghost',type:'button',title:'Use this main board path for Relocate',onclick:()=>{$('#slam-path').value=m.mainboard_path;toast('Relocate will use '+m.mainboard_path,'ok');}},'Use'),
    h('button',{class:'btn sm',type:'button',onclick:()=>downloadMap(m.file)},'Download'),
    h('button',{class:'btn sm danger',type:'button',title:'Delete this local copy',onclick:()=>deleteMap(m)},'Delete')));}
async function deleteMap(m){
  if(!await confirmDialog('Delete saved map?',`Delete ${m.file} (${m.points} points, saved ${m.saved}) from this computer? This cannot be undone. The map on the robot's main board (${m.mainboard_path}) is not touched; Relocate then waits for the robot's own map cloud.`,'Delete'))return;
  try{const j=await api('/api/v4/slam/map-delete',{name:m.file});toast(j.message,'ok');mapStoreKey='';pollSlam();}catch(e){toast(e.message,'err');}}
const renderSlamV3=renderSlam;
renderSlam=s=>{renderSlamV3(s);if(!s.error)renderMapStore(s);};

/* ---------- V4: obstacle view, centred on the robot ---------- */
VIEWS.obstacles='obstacles';
const OB={data:null,msg:'',yaw:0,tilt:store.get('obst.tilt',0.95),zoom:store.get('obst.zoom',1),range:store.get('obst.range',5),dirty:true};
const obCanvas=$('#obst');
$('#ob-range').value=String(OB.range);$('#ob-floor').checked=store.get('obst.floor',false);$('#ob-free').checked=store.get('obst.free',true);
$('#ob-cbar').style.background='linear-gradient(90deg,'+TURBO.join(',')+')';
function obSyncTools(){$('#ob-mode').textContent=OB.tilt<0.05?'3D':'Top';$('#ob-far').textContent=OB.range+' m';}
obSyncTools();
async function pollObst(){let r;try{r=await fetch('/api/v4/obstacles?range='+OB.range);}catch(e){OB.msg='No connection';OB.dirty=true;return;}
  if(!r.ok){OB.msg=(await r.json().catch(()=>({}))).error||('HTTP '+r.status);OB.data=null;OB.dirty=true;return;}
  const buf=await r.arrayBuffer();if(buf.byteLength<28)return;const dv=new DataView(buf);
  const n=dv.getUint32(0,true),ns=dv.getUint32(4,true),floor=dv.getFloat32(8,true),clear=dv.getFloat32(12,true),maxh=dv.getFloat32(16,true),radius=dv.getFloat32(20,true),age=dv.getFloat32(24,true);
  if(buf.byteLength<28+n*7+ns*2)return;
  OB.data={n,ns,floor,clear,maxh,radius,age,pts:new Int16Array(buf,28,n*3),sec:new Uint16Array(buf,28+n*6,ns),flags:new Uint8Array(buf,28+n*6+ns*2,n)};OB.msg=age<0?'No LiDAR scan received yet':'';OB.dirty=true;}
every('obst',200,pollObst);
/* Body frame: x forward, y left, z up (from the floor).  Forward is up on the screen at yaw 0. */
function obCamera(w,hh){const D=2.2*OB.range+4,ct=Math.cos(OB.tilt),st=Math.sin(OB.tilt),cy=Math.cos(OB.yaw),sy=Math.sin(OB.yaw);
  const S=Math.min(w,hh)/(2.3*OB.range)*OB.zoom,ox=w/2,oy=hh*(0.5+0.1*st);
  return(x,y,z)=>{const xr=cy*x+sy*y,yr=-sy*x+cy*y,u=-yr,Y=xr*ct+z*st,Z=D+xr*st-z*ct;if(Z<0.5)return null;const k=S*D/Z;return[ox+u*k,oy-Y*k,k];};}
function obLine(x,P,pts,close){let started=false;x.beginPath();for(const p of pts){const q=P(...p);if(!q){started=false;continue;}if(started)x.lineTo(q[0],q[1]);else{x.moveTo(q[0],q[1]);started=true;}}if(close)x.closePath();x.stroke();}
function obDanger(d){return d<0.5?'#ef4444':d<1.0?'#f97316':d<2.0?'#facc15':'#4ade80';}
function drawObst(){const[x,w,hh]=setupCanvas(obCanvas);x.fillStyle='#000';x.fillRect(0,0,w,hh);const P=obCamera(w,hh),R=OB.range,D=OB.data;
  /* range rings and axes on the floor */
  x.lineWidth=1;const step=R<=3?0.5:1;
  for(let r=step;r<=R+1e-6;r+=step){x.strokeStyle=Math.abs(r-Math.round(r))<1e-6?'rgba(255,255,255,.22)':'rgba(255,255,255,.1)';obLine(x,P,Array.from({length:97},(_,i)=>{const a=i/96*2*Math.PI;return[r*Math.cos(a),r*Math.sin(a),0];}),false);
    if(Math.abs(r-Math.round(r))<1e-6){const q=P(r*Math.cos(-0.6),r*Math.sin(-0.6),0);if(q){x.fillStyle='rgba(255,255,255,.55)';x.font='11px system-ui';x.fillText(r+' m',q[0]+3,q[1]-3);}}}
  x.strokeStyle='rgba(255,255,255,.12)';for(let i=0;i<8;i++){const a=i*Math.PI/4;obLine(x,P,[[0.3*Math.cos(a),0.3*Math.sin(a),0],[R*Math.cos(a),R*Math.sin(a),0]],false);}
  let nearest=null;
  if(D&&D.ns){const ns=D.ns,da=2*Math.PI/ns,dist=i=>D.sec[i]===65535?Infinity:D.sec[i]/100;
    if($('#ob-free').checked){x.fillStyle='rgba(74,222,128,.07)';x.beginPath();let first=true;for(let i=0;i<=ns;i++){const k=i%ns,a=-Math.PI+(k+0.5)*da,d=Math.min(R,dist(k)),q=P(d*Math.cos(a),d*Math.sin(a),0);if(!q)continue;first?x.moveTo(q[0],q[1]):x.lineTo(q[0],q[1]);first=false;}x.closePath();x.fill();}
    x.lineWidth=3;x.lineCap='round';
    for(let i=0;i<ns;i++){const d=dist(i);if(!(d<=R))continue;if(!nearest||d<nearest.d)nearest={d,a:-Math.PI+(i+0.5)*da};x.strokeStyle=obDanger(d);
      const a0=-Math.PI+i*da,seg=[];for(let j=0;j<=4;j++){const a=a0+da*j/4;seg.push([d*Math.cos(a),d*Math.sin(a),0]);}obLine(x,P,seg,false);}
    x.lineCap='butt';
    /* points, bucketed by colour */
    const showFloor=$('#ob-floor').checked,buckets=Array.from({length:33},()=>[]);
    for(let i=0;i<D.n;i++){const px=D.pts[3*i]/100,py=D.pts[3*i+1]/100,pz=D.pts[3*i+2]/100-D.floor,obs=D.flags[i];if(!obs&&!showFloor)continue;
      const q=P(px,py,pz);if(!q)continue;const r=Math.hypot(px,py);buckets[obs?Math.round((1-Math.min(1,r/R))*31):32].push(q);}
    for(let b=0;b<33;b++){const list=buckets[b];if(!list.length)continue;x.fillStyle=b===32?'rgba(140,160,200,.35)':TURBO[b];
      for(const q of list){const s=Math.max(1.3,Math.min(4,0.03*q[2]));x.fillRect(q[0]-s/2,q[1]-s/2,s,s);}}}
  /* the robot */
  x.strokeStyle=css('--accent')||'#ec4899';x.lineWidth=2;obLine(x,P,Array.from({length:33},(_,i)=>{const a=i/32*2*Math.PI;return[0.12*Math.cos(a),0.24*Math.sin(a),0];}),true);
  x.lineWidth=3;obLine(x,P,[[0,0,0],[0,0,1.3]],false);const head=P(0,0,1.3);if(head){x.fillStyle=x.strokeStyle;x.beginPath();x.arc(head[0],head[1],Math.max(3,0.09*head[2]),0,7);x.fill();}
  x.lineWidth=2;obLine(x,P,[[0.15,0,0],[0.65,0,0]],false);obLine(x,P,[[0.5,0.09,0],[0.65,0,0],[0.5,-0.09,0]],false);
  /* HUD */
  const hud=$('#ob-hud');hud.innerHTML='';const line=(t,cls,col)=>hud.append(h('span',{class:cls||'',style:col?`color:${col}`:''},t));
  if(OB.msg)line(OB.msg);else if(D){if(nearest){const deg=Math.round(nearest.a*180/Math.PI);line(`nearest obstacle ${fmt(nearest.d)} m · ${deg===0?'ahead':Math.abs(deg)+'° '+(deg>0?'left':'right')}${Math.abs(deg)>90?' (behind)':''}`,'near',obDanger(nearest.d));}
    else line(`no obstacle within ${R} m`,'near','#4ade80');
    line(`${D.n} points · obstacle band ${fmt(D.clear,2)}–${fmt(D.maxh,1)} m above the floor · scan ${fmt(D.age,1)} s old`);}
}
(function obLoop(){if(VIEW==='obstacles'&&OB.dirty){OB.dirty=false;try{drawObst();}catch(e){console.error(e);}}requestAnimationFrame(obLoop);})();
new ResizeObserver(()=>{OB.dirty=true;}).observe(obCanvas);
obCanvas.addEventListener('pointerdown',e=>{e.preventDefault();obCanvas.setPointerCapture(e.pointerId);obCanvas.classList.add('drag');let lx=e.clientX,ly=e.clientY;
  const move=ev=>{OB.yaw+=(ev.clientX-lx)*0.008;OB.tilt=Math.max(0,Math.min(1.45,OB.tilt-(ev.clientY-ly)*0.006));lx=ev.clientX;ly=ev.clientY;obSyncTools();OB.dirty=true;};
  const up=()=>{obCanvas.classList.remove('drag');obCanvas.removeEventListener('pointermove',move);obCanvas.removeEventListener('pointerup',up);obCanvas.removeEventListener('pointercancel',up);store.set('obst.tilt',OB.tilt);};
  obCanvas.addEventListener('pointermove',move);obCanvas.addEventListener('pointerup',up);obCanvas.addEventListener('pointercancel',up);});
obCanvas.addEventListener('wheel',e=>{e.preventDefault();OB.zoom=Math.max(0.3,Math.min(8,OB.zoom*Math.exp(-e.deltaY*0.0015)));store.set('obst.zoom',OB.zoom);OB.dirty=true;},{passive:false});
obCanvas.addEventListener('dblclick',()=>$('#ob-reset').click());
$('#ob-reset').onclick=()=>{OB.yaw=0;OB.tilt=0.95;OB.zoom=1;store.set('obst.tilt',OB.tilt);store.set('obst.zoom',1);obSyncTools();OB.dirty=true;};
$('#ob-mode').onclick=()=>{OB.tilt=OB.tilt<0.05?0.95:0;if(OB.tilt===0)OB.yaw=0;store.set('obst.tilt',OB.tilt);obSyncTools();OB.dirty=true;};
$('#ob-range').onchange=e=>{OB.range=+e.target.value;store.set('obst.range',OB.range);obSyncTools();OB.dirty=true;pollObst();};
$('#ob-floor').onchange=e=>{store.set('obst.floor',e.target.checked);OB.dirty=true;};$('#ob-free').onchange=e=>{store.set('obst.free',e.target.checked);OB.dirty=true;};
const setViewV3=setView;
setView=name=>{setViewV3(name);const on=VIEW==='obstacles';LIVE[on?'add':'delete']('obst');if(on){OB.dirty=true;pollObst();}};
"""


VISION_SELECT = (
    '<div class="row" style="margin-bottom:6px"><label class="small">Detector <select id="vision-backend">'
    '<option value="yolo">YOLO-World (local)</option><option value="openai">OpenAI API</option>'
    '<option value="ollama">Ollama qwen2.5vl:7b (local)</option></select></label></div>')
VISION_JS = """
/* ---------- V4: object detector dropdown (setting vision_backend) ---------- */
(function(){const sel=document.getElementById('vision-backend');if(!sel)return;
  const sync=()=>{if(typeof META!=='undefined'&&META&&META.settings&&document.activeElement!==sel)sel.value=META.settings.vision_backend||'yolo';};
  setInterval(sync,1000);
  sel.onchange=async()=>{try{const j=await api('/api/settings',{key:'vision_backend',value:sel.value});META.settings=j.settings;toast('Detector: '+sel.value,'ok');}
    catch(e){toast(e.message,'err');sync();}};})();
"""


NAV_CSS = r"""
.nav-params{display:flex;gap:8px;flex-wrap:wrap;margin-top:4px}.nav-params input{width:62px;padding:3px 5px;font-size:12px}
#nav-status .badge{margin-right:4px}
.sview .map-layers{max-width:calc(100% - 210px)}
.sview .goalbar{bottom:72px;z-index:3;flex-wrap:wrap;justify-content:center;max-width:calc(100% - 24px);width:max-content}
#goal-text{white-space:normal;flex:1 1 220px;min-width:0;text-align:center}
"""

NAV_PANEL = r"""<div id="task-state" class="small" style="margin-top:6px"></div>
        <div class="section-title">Path planner</div>
        <div class="irow"><span class="lbl">Plan paths around mapped points<small>Goals, named points and the queue walk a path planned here, one short step per robot target. Sparse map points count as obstacles. Off: the goal goes straight to the robot's own planner.</small></span>
          <label class="switch sm"><input type="checkbox" id="nav-use"><span></span></label></div>
        <div class="nav-params">
          <label class="small" title="Robot half-width plus margin: obstacles are grown by this">clearance <input id="nav-clearance" type="number" min="0.15" max="1" step="0.05"> m</label>
          <label class="small" title="Longest distance sent to the robot as one target">step <input id="nav-step" type="number" min="0.3" max="5" step="0.1"> m</label>
          <label class="small" title="Gaps between sparse points narrower than about twice this are closed">gap fill <input id="nav-gap" type="number" min="0" max="0.8" step="0.05"> m</label>
          <label class="small" title="No path at the clearance (a narrow door): one more try with this">narrow <input id="nav-minclear" type="number" min="0.15" max="1" step="0.05"> m</label></div>
        <div class="irow"><span class="lbl">Small steps when blocked<small>The robot stops with "blocked" (a door) but the map has room: its navigation is cancelled, it walks slowly to the next path point, then navigation continues.</small></span>
          <label class="switch sm"><input type="checkbox" id="nav-nudge"><span></span></label></div>
        <div id="nav-status" class="small" style="margin-top:6px"></div>"""

NAV_JS = r"""
/* ---------- V4: path planner (planned path on the map, stepwise navigation) ---------- */
let NAV=null,NAVGRID=null,navGridImg=null,navGridRev=-1,navGridBusy=false,navDraftKey='';
function b64bits(s,n){const raw=atob(s),out=new Uint8Array(n);for(let i=0;i<n;i++)out[i]=(raw.charCodeAt(i>>3)>>(7-(i&7)))&1;return out;}
async function loadNavGrid(){if(navGridBusy)return;navGridBusy=true;try{const g=await api('/api/v4/nav/grid');navGridRev=g.rev;
    if(!g.w){NAVGRID=null;navGridImg=null;dirty=true;return;}
    const n=g.w*g.h,leth=b64bits(g.lethal,n),infl=b64bits(g.inflated,n),c=document.createElement('canvas');c.width=g.w;c.height=g.h;
    const cx=c.getContext('2d'),img=cx.createImageData(g.w,g.h),d=img.data;
    for(let i=0;i<n;i++){const o=4*i;if(leth[i]){d[o]=239;d[o+1]=68;d[o+2]=68;d[o+3]=110;}else if(infl[i]){d[o]=249;d[o+1]=146;d[o+2]=60;d[o+3]=48;}}
    cx.putImageData(img,0,0);NAVGRID=g;navGridImg=c;dirty=true;}catch(e){}finally{navGridBusy=false;}}
function drawNav(){const x=mapC.getContext('2d'),fl=V.floor;
  if(navGridImg&&$('#ly-plan').checked){const g=NAVGRID,p0=project(g.x0,g.y0,fl),px=project(g.x0+1,g.y0,fl),py=project(g.x0,g.y0+1,fl);
    x.save();x.imageSmoothingEnabled=false;x.transform((px[0]-p0[0])*g.res,(px[1]-p0[1])*g.res,(py[0]-p0[0])*g.res,(py[1]-p0[1])*g.res,p0[0],p0[1]);x.drawImage(navGridImg,0,0);x.restore();}
  const plan=NAV&&NAV.plan;if(!plan||!plan.path)return;
  for(const b of NAV.blocks||[]){const s=project(b[0],b[1],fl),e=project(b[0]+b[2],b[1],fl),r=Math.max(4,Math.hypot(e[0]-s[0],e[1]-s[1]));
    x.strokeStyle='#ef4444';x.lineWidth=2;x.setLineDash([4,3]);x.beginPath();x.arc(s[0],s[1],r,0,7);x.stroke();x.setLineDash([]);x.beginPath();x.moveTo(s[0]-r*.6,s[1]-r*.6);x.lineTo(s[0]+r*.6,s[1]+r*.6);x.moveTo(s[0]+r*.6,s[1]-r*.6);x.lineTo(s[0]-r*.6,s[1]+r*.6);x.stroke();}
  const pts=plan.path.map(p=>project(p[0],p[1],fl));x.lineJoin='round';
  x.strokeStyle='rgba(0,0,0,.55)';x.lineWidth=6;x.beginPath();pts.forEach((p,i)=>i?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]));x.stroke();
  x.strokeStyle='#22d3ee';x.lineWidth=3;x.beginPath();pts.forEach((p,i)=>i?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]));x.stroke();
  const act=NAV.active,walking=['walking','re-planning','small steps'].includes(NAV.status);
  plan.waypoints.forEach((w,i)=>{const s=project(w.x,w.y,fl),last=i===plan.waypoints.length-1,done=walking&&act!=null&&i<act,cur=walking&&i===act;
    x.beginPath();x.arc(s[0],s[1],cur?8:last?7:5,0,7);x.fillStyle=done?'#64748b':cur?'#facc15':'#22d3ee';x.fill();x.strokeStyle='#000';x.lineWidth=1.5;x.stroke();
    if(V.scale>25||cur||last){x.fillStyle='#fff';x.font='700 10px system-ui';x.fillText(String(i+1),s[0]+9,s[1]-7);}});
  if(plan.snapped&&plan.requested){const r=project(plan.requested.x,plan.requested.y,fl),g=project(plan.goal.x,plan.goal.y,fl);x.strokeStyle='#facc15';x.setLineDash([3,3]);x.lineWidth=1.5;x.beginPath();x.moveTo(r[0],r[1]);x.lineTo(g[0],g[1]);x.stroke();x.setLineDash([]);}
  $('#map-hud').append(h('span',{},`path ${fmt(plan.length,1)} m · ${plan.waypoints.length} steps${walking&&act!=null?` · step ${act+1}`:''}${NAV.replans?` · ${NAV.replans} re-plan(s)`:''}`));}
const drawMapV3=drawMap;
drawMap=function(){drawMapV3();try{drawNav();}catch(e){console.error(e);}};
$('#ly-plan').onchange=markDirty;
let navParamsBuilt=false;
function renderNav(){const N=NAV;if(!N)return;const P=N.params||{};
  const navKey=[P.clearance,P.min_clearance,P.max_step,P.gap_fill,P.use_planner,P.nudge].join();
  if(navKey!==navParamsBuilt&&!document.activeElement?.closest?.('.nav-params')){navParamsBuilt=navKey;$('#nav-use').checked=!!P.use_planner;$('#nav-clearance').value=P.clearance;$('#nav-step').value=P.max_step;$('#nav-gap').value=P.gap_fill;$('#nav-minclear').value=P.min_clearance;$('#nav-nudge').checked=!!P.nudge;}
  const cls={walking:'warn','re-planning':'warn','small steps':'warn',planned:'ok',arrived:'ok','no path':'err',blocked:'err',failed:'err',cancelled:''}[N.status]||'';
  const ts=(SLAM&&SLAM.task_state)||{};const step=ts.running&&ts.step?` · step ${ts.step}/${ts.steps}`:'';
  $('#nav-status').innerHTML='';$('#nav-status').append(h('span',{class:'badge '+cls},N.status),(N.message||'')+step);}
async function navParams(params){try{const j=await api('/api/slam/action',{action:'nav_params',params});if(NAV)NAV.params=j.nav_params;toast('Planner settings saved','ok');}catch(e){toast(e.message,'err');}}
$('#nav-use').onchange=e=>navParams({use_planner:e.target.checked});
$('#nav-clearance').onchange=e=>navParams({clearance:+e.target.value});
$('#nav-step').onchange=e=>navParams({max_step:+e.target.value});
$('#nav-gap').onchange=e=>navParams({gap_fill:+e.target.value});
$('#nav-minclear').onchange=e=>navParams({min_clearance:+e.target.value});
$('#nav-nudge').onchange=e=>navParams({nudge:e.target.checked});
const renderSlamNav=renderSlam;
renderSlam=s=>{renderSlamNav(s);if(s.error)return;NAV=s.nav||null;if(NAV&&NAV.grid_rev!==navGridRev)loadNavGrid();renderNav();dirty=true;};
/* placing a goal plans a path at once (nothing moves); Navigate walks it, Direct is the old pose_nav */
function goalLabel(g){return `x ${fmt(g.x)} · y ${fmt(g.y)} · ${fmt(g.yaw*180/Math.PI,0)}°`;}
async function planDraft(){const g={...goalDraft};$('#goal-text').textContent=goalLabel(g)+' · planning…';
  try{const j=await api('/api/slam/action',{action:'nav_plan',x:g.x,y:g.y,yaw:g.yaw});await pollSlam();if(!goalDraft)return;
    $('#goal-text').textContent=goalLabel(g)+' · '+(j.ok?`path ${fmt(j.plan.length,1)} m, ${j.plan.waypoints.length} steps${j.plan.snapped?' (target moved off an obstacle)':''}`:'no path: '+j.message);}
  catch(e){$('#goal-text').textContent=goalLabel(g)+' · '+e.message;}}
mapC.addEventListener('pointerup',()=>{if(!goalDraft||$('#goalbar').classList.contains('hidden'))return;const k=[goalDraft.x,goalDraft.y,goalDraft.yaw].map(v=>v.toFixed(2)).join();if(k===navDraftKey)return;navDraftKey=k;planDraft();});
$('#goal-nav').onclick=async()=>{const g=goalDraft;if(!g)return;const p=NAV&&NAV.plan,use=!NAV||NAV.params.use_planner;
  const text=!use?`The planner is off: pose_nav to x ${fmt(g.x)}, y ${fmt(g.y)} with the robot's own planner; if it stops with "blocked" where the map has room, small steps take it past. The robot will walk.`
    :p?`${p.waypoints.length} steps, ${fmt(p.length,1)} m. Each step is sent to the robot as its own target; a blocked step is marked and the rest re-planned. The robot will walk.`
    :'A path is planned first, then walked step by step. The robot will walk.';
  if(!await confirmDialog('Navigate along the planned path?',text,'Navigate'))return;
  await slamAction({action:'nav_go',x:g.x,y:g.y,yaw:g.yaw});goalDraft=null;navDraftKey='';$('#goalbar').classList.add('hidden');dirty=true;};
$('#goal-direct').onclick=async()=>{const g=goalDraft;if(!g)return;
  if(!await confirmDialog('Send the goal directly?',`pose_nav to x ${fmt(g.x)}, y ${fmt(g.y)}, yaw ${fmt(g.yaw*180/Math.PI,0)}° with the robot's own planner, without the dashboard path. It may route through sparsely mapped obstacles.`,'Send'))return;
  await slamAction({action:'pose_nav',...g});clearGoal();};
const clearGoalV3=clearGoal;
clearGoal=()=>{clearGoalV3();navDraftKey='';if(!(SLAM&&SLAM.task_state&&SLAM.task_state.running))api('/api/slam/action',{action:'nav_clear'}).then(pollSlam).catch(()=>{});};
$('#goal-cancel').onclick=()=>clearGoal();
RISKY.queue_run='Run the task queue? The robot walks to each target in order, along planned paths when the planner is on.';
"""


# -- voice input for the chat (voice_input.py: OpenAI speech-to-text, HTTPS for the browser microphone) --
VOICE_CSS = r"""
.chat-input .mic{min-width:44px;font-size:18px;line-height:1;padding:0 12px}
.chat-input .mic.rec{background:var(--err);color:#fff;border-color:var(--err);animation:micpulse 1.2s ease-in-out infinite}
.chat-input .mic.busy{opacity:.6;cursor:progress}
@keyframes micpulse{50%{box-shadow:0 0 0 6px color-mix(in srgb,var(--err) 30%,transparent)}}
.voice-bar{display:flex;flex-wrap:wrap;align-items:center;gap:6px 12px;margin-top:6px}
.voice-bar select{padding:3px 6px;border-radius:8px}
.voice-bar label{display:flex;align-items:center;gap:4px;white-space:nowrap}
.mic-state{flex:1 1 100%;min-height:1.2em;overflow-wrap:anywhere}
.mic-state.rec{color:var(--err)}.mic-state.ok{color:var(--ok)}.mic-state.warn{color:var(--warn)}.mic-state.err{color:var(--err)}
"""

VOICE_BUTTON = ('<button class="btn mic" id="mic-btn" type="button" title="Speak to the robot (English or German). '
                'Tap to start, tap again to stop - it also stops after a pause.">🎤</button>'
                '<button class="btn primary" type="submit">Send</button>')

VOICE_BAR = """</form>
    <div class="voice-bar small muted" id="voice-bar">
      <label title="Browser: the browser's own speech recognition (Chrome, Edge, Safari; free, live text, one language at a time; blocked on some phones). Robot: the recording is transcribed on the robot by a local Whisper model (EN/DE, no internet or credits). OpenAI: transcribed by OpenAI (needs API credits), else by the robot.">🎤 <select id="mic-engine"><option value="browser">Browser speech</option><option value="robot">Robot (local Whisper)</option><option value="openai">OpenAI (else the robot)</option></select></label>
      <label title="Language of the speech recognition. Auto: OpenAI detects English or German; the browser engine uses the browser's language.">🗣 <select id="mic-lang"><option value="auto">Auto (EN/DE)</option><option value="en">English</option><option value="de">Deutsch</option></select></label>
      <label title="Send the recognised text at once; off: it is put into the input to edit first"><input type="checkbox" id="mic-auto" checked> send at once</label>
      <label title="Stop recording after about 1.5 s of silence"><input type="checkbox" id="mic-vad" checked> stop on pause</label>
      <span class="mic-state small hidden" id="mic-state"></span>
    </div>"""

VOICE_JS = r"""
/* ---- voice input: the browser's SpeechRecognition, or record and /api/v4/transcribe (OpenAI); then the normal chat ---- */
const VOICE_KEY='g1-voice';
const voicePrefs=(()=>{try{return JSON.parse(localStorage.getItem(VOICE_KEY))||{};}catch(e){return{};}})();
function voiceSave(){try{localStorage.setItem(VOICE_KEY,JSON.stringify(voicePrefs));}catch(e){}}
const SpeechRec=window.SpeechRecognition||window.webkitSpeechRecognition;
const micEngine=$('#mic-engine'),micBtn=$('#mic-btn'),micLang=$('#mic-lang'),micAuto=$('#mic-auto'),micVad=$('#mic-vad'),micState=$('#mic-state');
micLang.value=voicePrefs.lang||'auto';micAuto.checked=voicePrefs.auto!==false;micVad.checked=voicePrefs.vad!==false;
if(!SpeechRec){micEngine.querySelector('[value=browser]').disabled=true;micEngine.querySelector('[value=browser]').textContent='Browser speech (not in this browser)';}
micEngine.value=SpeechRec?(voicePrefs.engine||'browser'):(voicePrefs.engine==='openai'?'openai':'robot');
micEngine.onchange=()=>{voicePrefs.engine=micEngine.value;voiceSave();};
micLang.onchange=()=>{voicePrefs.lang=micLang.value;voiceSave();};
micAuto.onchange=()=>{voicePrefs.auto=micAuto.checked;voiceSave();};
micVad.onchange=()=>{voicePrefs.vad=micVad.checked;voiceSave();};
let micRec=null,micBusy=false,micFade=null;
function micShow(text,cls){clearTimeout(micFade);micState.textContent=text||'';micState.className='mic-state small '+(cls||'');micState.classList.toggle('hidden',!text);}
function micButton(state){micBtn.classList.toggle('rec',state==='rec');micBtn.classList.toggle('busy',state==='busy');micBtn.textContent=state==='rec'?'■':'🎤';}
async function micNeedsHttps(){let port=null;try{port=(await api('/api/v4/voice')).https_port;}catch(e){}
  if(!port){toast('The microphone needs https:// - the dashboard has no HTTPS port (see the service log).','err');return;}
  const url=`https://${location.hostname}:${port}${location.pathname}`;
  if(await confirmDialog('Microphone needs HTTPS',`Browsers only allow the microphone on https:// pages. Open ${url} - the robot uses a self-signed certificate, so accept the browser warning once on this device, then log in again.`,'Open HTTPS page'))location.href=url;}
function micHeard(text,base){
  if(!text){micShow('Nothing understood - try again.','warn');chatInput.value=base;return;}
  micShow(`Heard: “${text}”`+(micAuto.checked?'':' - edit and press Send'),'ok');micFade=setTimeout(()=>micShow(''),12000);
  if(micAuto.checked){chatInput.value=text;sendChat();}else{chatInput.value=base+text;chatInput.focus();}}
const SR_ERRORS={'not-allowed':'microphone permission denied - allow it in the site settings','service-not-allowed':'this browser blocks speech recognition here',
  network:'the browser\'s speech service is not reachable (it needs internet)','audio-capture':'no microphone found','language-not-supported':'language not supported by this browser'};
function srLang(){const v=micLang.value;if(v==='de')return'de-DE';if(v==='en')return'en-US';
  return(navigator.language||'en').toLowerCase().startsWith('de')?'de-DE':'en-US';}
function srStart(){let sr;try{sr=new SpeechRec();}catch(e){toast('Speech recognition: '+e.message,'err');return;}
  sr.lang=srLang();sr.interimResults=true;sr.continuous=!micVad.checked;sr.maxAlternatives=1;
  const base=micAuto.checked||!chatInput.value.trim()?'':chatInput.value.trim()+' ';
  const r={engine:'browser',sr,final:'',interim:'',error:''};micRec=r;
  sr.onresult=e=>{r.interim='';for(let i=e.resultIndex;i<e.results.length;i++){const t=e.results[i][0].transcript;if(e.results[i].isFinal)r.final+=t;else r.interim+=t;}
    const now=(r.final+r.interim).trim();chatInput.value=base+now;micShow(`● ${sr.lang} · “${now}” · tap ■ when done`,'rec');};
  sr.onerror=e=>{r.error=e.error||'error';};
  sr.onend=()=>{clearTimeout(r.cap);if(micRec===r)micRec=null;micButton('');
    if(['not-allowed','service-not-allowed'].includes(r.error)){
      /* Phones block the browser's speech service even with the microphone allowed (Android: Chrome lacks the app
         permission or Google speech services are off; iPhone: Siri & Dictation off): record and use the robot. */
      chatInput.value=base;micEngine.value='robot';voicePrefs.engine='robot';voiceSave();
      micShow('The browser\'s speech recognition is blocked on this device - using the robot\'s speech recognition.','warn');
      setTimeout(()=>{if(!micRec&&!micBusy)micStart();},300);return;}
    if(r.error&&!['no-speech','aborted'].includes(r.error)){chatInput.value=base;micShow('Speech recognition: '+(SR_ERRORS[r.error]||r.error),'err');return;}
    micHeard((r.final||r.interim).trim(),base);};
  r.cap=setTimeout(()=>sr.stop(),45000);
  try{sr.start();}catch(e){micRec=null;toast('Speech recognition: '+e.message,'err');return;}
  micButton('rec');micShow(`● ${sr.lang} · speak now`,'rec');}
async function micStart(){
  if(!window.isSecureContext||!navigator.mediaDevices||!navigator.mediaDevices.getUserMedia){micNeedsHttps();return;}
  if(micEngine.value==='browser'&&SpeechRec)return srStart();
  if(!window.MediaRecorder){toast('This browser cannot record audio.','err');return;}
  let stream;try{stream=await navigator.mediaDevices.getUserMedia({audio:{echoCancellation:true,noiseSuppression:true,channelCount:1}});}
  catch(e){toast('Microphone: '+(e.name==='NotAllowedError'?'permission denied - allow it in the browser\'s site settings':e.message),'err');return;}
  const mime=['audio/webm;codecs=opus','audio/ogg;codecs=opus','audio/mp4','audio/webm'].find(t=>MediaRecorder.isTypeSupported&&MediaRecorder.isTypeSupported(t))||'';
  let mr;try{mr=new MediaRecorder(stream,mime?{mimeType:mime}:{});}catch(e){stream.getTracks().forEach(t=>t.stop());toast('Recording failed: '+e.message,'err');return;}
  const r={mr,stream,mime:mr.mimeType||mime,chunks:[],t0:Date.now(),heard:false,quiet:0,noise:null};micRec=r;
  mr.ondataavailable=e=>{if(e.data&&e.data.size)r.chunks.push(e.data);};
  mr.onstop=()=>micDone(r);
  mr.start(250);micButton('rec');
  let an=null,buf=null;
  try{const AC=window.AudioContext||window.webkitAudioContext;r.ctx=new AC();an=r.ctx.createAnalyser();an.fftSize=1024;
    r.ctx.createMediaStreamSource(stream).connect(an);buf=new Float32Array(an.fftSize);}catch(e){an=null;}
  let last=performance.now();
  r.timer=setInterval(()=>{const now=performance.now(),dt=now-last;last=now;const sec=(Date.now()-r.t0)/1000;
    if(an){an.getFloatTimeDomainData(buf);let s=0;for(const v of buf)s+=v*v;const rms=Math.sqrt(s/buf.length);
      r.noise=r.noise==null?rms:Math.min(r.noise*1.02+1e-5,rms);  /* slowly rising noise floor */
      if(rms>0.06||rms>Math.max(0.012,r.noise*3)){r.heard=true;r.quiet=0;}else if(r.heard)r.quiet+=dt;
      if(micVad.checked&&r.heard&&r.quiet>1500)return micStop();}
    if(sec>=45)return micStop();
    micShow(`● ${sec.toFixed(0)} s · ${r.heard?'listening…':'speak now'} · tap ■ to stop`,'rec');},100);
}
function micStop(){const r=micRec;if(!r)return;if(r.engine==='browser')r.sr.stop();else if(r.mr.state!=='inactive')r.mr.stop();}
function blobBase64(blob){return new Promise((res,rej)=>{const fr=new FileReader();fr.onload=()=>res(String(fr.result).split(',',2)[1]||'');fr.onerror=()=>rej(fr.error);fr.readAsDataURL(blob);});}
async function micDone(r){clearInterval(r.timer);if(r.ctx)r.ctx.close().catch(()=>{});r.stream.getTracks().forEach(t=>t.stop());
  if(micRec===r)micRec=null;
  const blob=new Blob(r.chunks,{type:r.mime||'audio/webm'});
  if(blob.size<800){micButton('');micShow('Nothing recorded - check the microphone.','err');return;}
  micBusy=true;micButton('busy');micShow('Transcribing…','');
  try{const j=await api('/api/v4/transcribe',{audio:await blobBase64(blob),mime:blob.type,lang:micLang.value,engine:micEngine.value});
    micHeard((j.text||'').trim(),micAuto.checked||!chatInput.value.trim()?'':chatInput.value.trim()+' ');
  }catch(e){micShow('Speech recognition failed: '+e.message,'err');}
  finally{micBusy=false;micButton('');}}
micBtn.onclick=async()=>{if(micBusy)return;if(micRec)return micStop();micBusy=true;try{await micStart();}finally{micBusy=false;}};  /* busy only while the permission prompt is open */
"""


def build_main_page(page: str) -> str:
    page = _patch(page, '<button class="btn primary" type="submit">Send</button>\n    </form>', VOICE_BUTTON + "\n    " + VOICE_BAR)
    page = _patch(page, '<div id="task-state" class="small" style="margin-top:6px"></div>', NAV_PANEL)
    page = _patch(page, '<button class="btn sm primary" id="goal-nav">Navigate</button>',
                  '<button class="btn sm primary" id="goal-nav" title="Walk the planned path step by step">Navigate</button>'
                  '<button class="btn sm" id="goal-direct" title="Send the goal straight to the robot\'s own planner">Direct</button>')
    page = _patch(page, '<label><input type="checkbox" id="ly-points" checked> named points</label>',
                  '<label><input type="checkbox" id="ly-points" checked> named points</label>'
                  '<label><input type="checkbox" id="ly-plan" checked> planner grid</label>')
    page = _patch(page, "press Set goal, then drag on the map to place it and its heading.",
                  "press Set goal, then drag on the map to place it and its heading. A path around every mapped point "
                  "is planned and drawn at once; Navigate walks it step by step, Direct sends the goal to the robot's own planner.")
    page = _patch(page, f"<title>{v3.TITLE}</title>", f"<title>{TITLE}</title>")
    page = _patch(page, "</style>", V4_CSS + NAV_CSS + VOICE_CSS + "</style>")
    page = _patch(page, '<button data-view="lidar3d">lidar3d</button>',
                  '<button data-view="lidar3d">lidar3d</button><button data-view="obstacles">obstacles</button>')
    page = _patch(page, '<canvas id="ov"></canvas>', OBSTACLE_VIEW)
    page = _patch(page, '<button class="btn sm" data-slam="relocate">Relocate</button></div>', MAP_STORE)
    page = _patch(page, "main, depth, recognition, reach, lidar2d, lidar3d.",
                  "main, depth, recognition, reach, lidar2d, lidar3d, obstacles (the live scan around the robot).")
    page = page.replace("python3 g1_dashboard_v3.py", "python3 g1_dashboard_v4.py")
    page = _patch(page, '<details class="sec" data-sec="objects" open><summary>Objects to recognize<span class="tag" id="obj-tag"></span></summary><div class="sec-body">',
                  '<details class="sec" data-sec="objects" open><summary>Objects to recognize<span class="tag" id="obj-tag"></span></summary><div class="sec-body">'
                  + VISION_SELECT)
    head, sep, tail = page.rpartition("bootAuth();\n</script>")
    if not sep:
        raise RuntimeError("V3 page changed; V4 cannot find the main script's bootAuth() call")
    return head + V4_JS + NAV_JS + VISION_JS + VOICE_JS + sep + tail


V4_ROUTES = {
    ("GET", "/api/v4/nav/grid"): lambda d, q, b: base._slam(d).nav_grid(),
    ("POST", "/api/v4/slam/map-delete"): lambda d, q, b: base._slam(d).delete_local(str(b.get("name", ""))),
    ("GET", "/api/v4/voice"): lambda d, q, b: voice_input.status(getattr(d, "args", None)),
    ("POST", "/api/v4/transcribe"): lambda d, q, b: voice_input.transcribe(b),
}


def _serve(dash: DashboardV4, args: argparse.Namespace, robot: Any) -> int:
    """V3's server, plus the same dashboard over HTTPS (port + 1) so browsers allow the chat microphone."""
    base.Handler.dash = dash
    dash.bind_nav_settings()
    httpsd = voice_input.start_https(base.Handler, args)
    voice_input.preload_local()  # the robot's own speech recognition, ready before the first recording
    try:
        return v3._serve(dash, args, robot)
    finally:
        if httpsd is not None:
            httpsd.shutdown()
            httpsd.server_close()


DELIVERY_USECASE = {"path": "/usecases/delivery", "title": "Delivery",
                    "description": "Map, pickup and drop-off points: the robot walks the planned path to the pickup, grasps "
                                   "the object with the Inspire hand, carries it and places it on the 6x6 ArUco board."}


def attach_delivery(dash: Any, args: argparse.Namespace) -> None:
    """delivery_app's mission as a use case page of this dashboard (its own sort session, built on first use)."""
    sys.modules.setdefault("g1_dashboard_v4", sys.modules[__name__])  # run as a script: one copy of this module
    try:
        import delivery_app
        delivery_app.attach(dash, args)
        HandlerV4.pages["/usecases/delivery"] = delivery_app.PAGE_EMBEDDED
    except Exception as exc:
        dash.say("error", f"Delivery use case unavailable: {type(exc).__name__}: {exc}")


def _install() -> None:
    register_model_settings()
    if not any(u["path"] == DELIVERY_USECASE["path"] for u in v3.USECASES):
        v3.USECASES.append(DELIVERY_USECASE)  # before v3 builds the /usecases cards
    v3._install()
    base.PAGE = build_main_page(base.PAGE)
    base.Handler = HandlerV4
    base.SlamView = SlamViewNav
    base.ROUTES.update(V4_ROUTES)


# ---------------------------------------------------------------------------
# Entry points (as V3, with the V4 classes)
# ---------------------------------------------------------------------------

def _main_off_robot(args: argparse.Namespace) -> int:
    temp = Path(tempfile.gettempdir())
    sim_settings = temp / "g1_dashboard_off_robot_settings.json"
    if not sim_settings.exists() and base.g1_cli.SETTINGS_PATH.exists():
        v3.shutil.copyfile(base.g1_cli.SETTINGS_PATH, sim_settings)
    base.g1_cli.SETTINGS_PATH = sim_settings
    sim = base.g1_dashboard_sim
    sim.BOXES.append((4.4, -1.4, 0.45, 0.3, 1.75, (60, 170, 120)))  # a standing person, for the recognition view
    robot = sim.SimRobot()
    dash = DashboardV4(robot, sim.SimAgent(robot), offline=False, args=args, store_path=temp / "g1_dashboard_v3_off_robot.json")
    dash.vision.sim = v3._sim_camera(robot)
    dash.perception.sim = dash.vision.sim
    dash.slam.points_path = temp / "g1_dashboard_off_robot_points.json"
    dash.slam.local_dir = Path(os.environ.get("G1_LOCAL_MAP_DIR") or temp / "g1_dashboard_off_robot_maps")
    dash.sort = SortSessionV4(dash, args)
    attach_delivery(dash, args)
    v2._install_chat(dash, v2._sim_chat_agent(dash, robot))
    dash.guard_agent()
    dash.enable_codex_chat()
    dash.say("system", "Off-robot simulator (V4): robot, SLAM, camera, recognition, agent and the sort scene are simulated. "
                       "The recognition results are the simulator's ground truth, not a detector.")
    return _serve(dash, args, robot)


def main() -> int:
    args = base.parse_args()
    _install()
    if args.off_robot:
        return _main_off_robot(args)
    import g1_agent
    # The chat's navigation points are the dashboard's (pickup, dropoff, the map view's points).
    os.environ.setdefault("G1_SLAM_POINTS_FILE", str(base.HERE / "slam_points.json"))

    try:
        robot = None if args.offline else base.sdk_wrapper.G1(iface=args.iface, domain_id=args.domain_id)
        host = None if robot is None else g1_agent.AgentHost(robot, args.rgbd)
        agent = g1_agent.build_agent(args, robot, host)
    except Exception as exc:
        print(f"Could not start g1_dashboard_v4: {exc}", file=sys.stderr)
        return 2
    dash = DashboardV4(robot, agent, offline=args.offline, args=args, store_path=base.HERE / "g1_dashboard_v3_settings.json")
    dash.sort = SortSessionV4(dash, args)
    attach_delivery(dash, args)
    if host is not None:
        host.bind(arm_conflict=lambda: dash.arm_conflict("agent"), grasp_pipeline=dash.sort.pipeline)
        v2._install_chat(dash, g1_agent.build_chat_agent(
            agent, robot, sorter=dash.sort.get, built_sorter=lambda: dash.sort.sorter,
            conflict=lambda: dash.arm_conflict("agent"), notify=dash.chat_report))
        dash.guard_agent()
        dash.enable_chat_vision()
        dash.enable_codex_chat()
    return _serve(dash, args, robot)


if __name__ == "__main__":
    raise SystemExit(main())
