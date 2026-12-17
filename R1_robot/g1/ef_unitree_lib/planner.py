"""2D path planning on the SLAM point cloud (ported from g1_dashboard_v4.py, standalone).

    obstacles = obstacle_points(map_xyz)               # floor removed (tilted map frames handled)
    plan = plan_path(obstacles[:, :2], start=(x, y), goal=(gx, gy, gyaw))
    plan["waypoints"]                                  # [{"x", "y", "yaw"}, ...] <= max_step apart
"""
from __future__ import annotations

import heapq
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

NAV_DEFAULTS: Dict[str, Any] = {
    "resolution": 0.10,    # grid cell (m)
    "clearance": 0.30,     # robot half-width + margin (m); doors of ~0.7 m need <= 0.30
    "min_clearance": 0.25, # second try for narrow passages (m)
    "gap_fill": 0.25,      # close gaps between sparse points narrower than ~2x this (m)
    "min_points": 1,       # points that make a cell an obstacle
    "soft_margin": 0.45,   # beyond the clearance the path is pushed away from obstacles (m)
    "max_step": 1.2,       # longest step sent to the robot as one target (m)
}
OBSTACLE_MIN_H, OBSTACLE_MAX_H = 0.10, 1.60   # height band above the floor that blocks the robot (m)
MAX_CELLS, MAX_EXPANSIONS, GOAL_SNAP = 1_500_000, 600_000, 1.0


class PlanError(RuntimeError):
    pass


# -- floor ------------------------------------------------------------------

def fit_floor_plane(pts: np.ndarray, cell: float = 0.5, iters: int = 250) -> Optional[Tuple[float, float, float]]:
    """RANSAC plane z = a*x + b*y + c through the lowest points per cell (the SLAM map frame may be tilted)."""
    if pts.shape[0] < 200:
        return None
    k = np.floor(pts[:, :2] / cell).astype(np.int64)
    key = k[:, 0] * 1_000_003 + k[:, 1]
    order = np.lexsort((pts[:, 2], key))
    _, start, count = np.unique(key[order], return_index=True, return_counts=True)
    ok = count >= 5
    lows = pts[order[start[ok] + (count[ok] * 0.1).astype(np.int64)], :3].astype(np.float64)
    n = lows.shape[0]
    if n < 40:
        return None
    A = np.column_stack([lows[:, 0], lows[:, 1], np.ones(n)])
    z = lows[:, 2]
    rng = np.random.default_rng(0)
    best = None
    for _ in range(iters):
        s = rng.choice(n, 3, replace=False)
        try:
            coef = np.linalg.solve(A[s], z[s])
        except np.linalg.LinAlgError:
            continue
        if abs(coef[0]) > 0.3 or abs(coef[1]) > 0.3:
            continue
        r = z - A @ coef
        score = int((np.abs(r) < 0.06).sum()) - 3 * int((r < -0.15).sum())
        if best is None or score > best[0]:
            best = (score, coef)
    if best is None:
        return None
    inl = np.abs(z - A @ best[1]) < 0.06
    if inl.sum() < max(40, 0.4 * n):
        return None
    a, b, c = np.linalg.lstsq(A[inl], z[inl], rcond=None)[0]
    return float(a), float(b), float(c)


def obstacle_points(pts: np.ndarray, floor: Optional[Tuple[float, float, float]] = None) -> np.ndarray:
    """Points between OBSTACLE_MIN_H and OBSTACLE_MAX_H above the floor (plane fit, else the 5th z percentile)."""
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    if not pts.shape[0]:
        return pts
    floor = floor or fit_floor_plane(pts)
    if floor is None:
        h = pts[:, 2] - float(np.percentile(pts[:, 2], 5))
    else:
        h = pts[:, 2] - (floor[0] * pts[:, 0] + floor[1] * pts[:, 1] + floor[2])
    return pts[(h > OBSTACLE_MIN_H) & (h < OBSTACLE_MAX_H)]


# -- grid -------------------------------------------------------------------

def _disk(r: int) -> List[Tuple[int, int]]:
    return [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r + r]


def _dilate(mask: np.ndarray, r: int) -> np.ndarray:
    if r <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, r)
    out = np.zeros_like(mask)
    for dx, dy in _disk(r):
        out |= padded[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def _erode(mask: np.ndarray, r: int) -> np.ndarray:
    return ~_dilate(~mask, r) if r > 0 else mask.copy()


class NavGrid:
    def __init__(self, x0, y0, res, lethal, dist, clear_c):
        self.x0, self.y0, self.res = x0, y0, res
        self.h, self.w = lethal.shape
        self.lethal, self.dist, self.clear_c = lethal, dist, clear_c
        self.free = dist > clear_c

    def cell(self, x: float, y: float) -> Tuple[int, int]:
        return (min(self.h - 1, max(0, int(math.floor((y - self.y0) / self.res)))),
                min(self.w - 1, max(0, int(math.floor((x - self.x0) / self.res)))))

    def centre(self, iy: int, ix: int) -> Tuple[float, float]:
        return self.x0 + (ix + 0.5) * self.res, self.y0 + (iy + 0.5) * self.res


def build_grid(pts_xy: np.ndarray, start, goal, p: Dict[str, Any], blocks: Sequence[Tuple[float, float, float]] = ()) -> NavGrid:
    res = float(p["resolution"])
    xs, ys = [start[0], goal[0]], [start[1], goal[1]]
    if pts_xy.shape[0]:
        xs += [float(pts_xy[:, 0].min()), float(pts_xy[:, 0].max())]
        ys += [float(pts_xy[:, 1].min()), float(pts_xy[:, 1].max())]
    x0, x1, y0, y1 = min(xs) - 2.0, max(xs) + 2.0, min(ys) - 2.0, max(ys) + 2.0
    while (x1 - x0) * (y1 - y0) / (res * res) > MAX_CELLS:
        res *= 1.5
    w, h = int(math.ceil((x1 - x0) / res)) + 1, int(math.ceil((y1 - y0) / res)) + 1
    ix = np.floor((pts_xy[:, 0] - x0) / res).astype(np.int64)
    iy = np.floor((pts_xy[:, 1] - y0) / res).astype(np.int64)
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    occupied = np.bincount(iy[inside] * w + ix[inside], minlength=w * h).reshape(h, w) >= int(p["min_points"])
    gap = int(round(float(p["gap_fill"]) / res))
    lethal = (_erode(_dilate(occupied, gap), gap) | occupied) if gap else occupied.copy()
    if blocks:
        yy, xx = np.mgrid[0:h, 0:w]
        cx, cy = x0 + (xx + 0.5) * res, y0 + (yy + 0.5) * res
        for bx, by, br in blocks:
            lethal |= (cx - bx) ** 2 + (cy - by) ** 2 <= br * br
    clear_c = float(p["clearance"]) / res
    k_max = int(math.ceil(clear_c + float(p["soft_margin"]) / res))
    dist = np.full((h, w), float(k_max + 1), dtype=np.float32)
    dist[lethal] = 0.0
    prev = lethal
    for k in range(1, k_max + 1):
        cur = _dilate(lethal, k)
        dist[cur & ~prev] = float(k)
        prev = cur
    return NavGrid(x0, y0, res, lethal, dist, clear_c)


def _los(free, a, b) -> bool:
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    return all(free[int(round(a[0] + (b[0] - a[0]) * k / n)), int(round(a[1] + (b[1] - a[1]) * k / n))] for k in range(n + 1))


def _astar(grid: NavGrid, free, s, g, soft_margin: float) -> List[Tuple[int, int]]:
    w, h = grid.w, grid.h
    soft_c = max(1e-6, soft_margin / grid.res)
    mult = (1.0 + 4.0 * np.clip((grid.clear_c + soft_c - grid.dist) / soft_c, 0.0, 1.0)).ravel().tolist()
    freel = free.ravel().tolist()
    start, target = s[0] * w + s[1], g[0] * w + g[1]
    sq2 = math.sqrt(2.0)

    def heur(n: int) -> float:
        dy, dx = abs(n // w - g[0]), abs(n % w - g[1])
        return (dx + dy) + (sq2 - 2.0) * min(dx, dy)

    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, sq2), (1, -1, sq2), (-1, 1, sq2), (-1, -1, sq2)]
    best, came, heap, expansions = {start: 0.0}, {}, [(heur(start), 0.0, start)], 0
    while heap:
        _f, cost, cur = heapq.heappop(heap)
        if cur == target:
            break
        if cost > best.get(cur, math.inf):
            continue
        expansions += 1
        if expansions > MAX_EXPANSIONS:
            raise PlanError("the search area is too large")
        cy, cx = divmod(cur, w)
        for dx, dy, c in moves:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            n = ny * w + nx
            if not freel[n] or (dx and dy and not (freel[cy * w + nx] and freel[ny * w + cx])):
                continue
            new = cost + c * mult[n]
            if new < best.get(n, math.inf):
                best[n], came[n] = new, cur
                heapq.heappush(heap, (new + heur(n), new, n))
    else:
        raise PlanError("no free path to the target (every route passes closer to obstacles than the clearance)")
    cells, cur = [target], target
    while cur != start:
        cur = came[cur]
        cells.append(cur)
    return [divmod(c, w) for c in reversed(cells)]


def _plan_once(pts_xy, start, goal, p, blocks) -> Dict[str, Any]:
    t0 = time.perf_counter()
    grid = build_grid(pts_xy, start, goal, p, blocks)
    res, free = grid.res, grid.free.copy()
    sy, sx = grid.cell(start[0], start[1])
    r0 = int(math.ceil(grid.clear_c)) + 1          # the robot stands where it is
    ys, xs = slice(max(0, sy - r0), sy + r0 + 1), slice(max(0, sx - r0), sx + r0 + 1)
    yy, xx = np.mgrid[ys, xs]
    free[ys, xs] |= ((yy - sy) ** 2 + (xx - sx) ** 2 <= r0 * r0) & ~grid.lethal[ys, xs]
    if grid.lethal[sy, sx]:
        own = int(math.ceil(0.3 / res))
        free[max(0, sy - own):sy + own + 1, max(0, sx - own):sx + own + 1] = True
    gy, gx = grid.cell(goal[0], goal[1])
    snapped = False
    if not free[gy, gx]:
        rs = int(math.ceil(GOAL_SNAP / res))
        wy, wx = slice(max(0, gy - rs), gy + rs + 1), slice(max(0, gx - rs), gx + rs + 1)
        cand = np.argwhere(free[wy, wx])
        if not cand.shape[0]:
            raise PlanError(f"the target is inside an obstacle (no free cell within {GOAL_SNAP:.1f} m)")
        cand += np.array([wy.start, wx.start])
        gy, gx = [int(v) for v in cand[np.argmin((cand[:, 0] - gy) ** 2 + (cand[:, 1] - gx) ** 2)]]
        snapped = True
    cells = _astar(grid, free, (sy, sx), (gy, gx), float(p["soft_margin"]))
    corners, i = [cells[0]], 0
    while i < len(cells) - 1:
        j = i + 1
        while j + 1 < len(cells) and _los(free, cells[i], cells[j + 1]):
            j += 1
        corners.append(cells[j])
        i = j
    goal_xy = grid.centre(gy, gx) if snapped else (float(goal[0]), float(goal[1]))
    pts = [(float(start[0]), float(start[1]))] + [grid.centre(*c) for c in corners[1:-1]] + [goal_xy]
    pts = [q for k, q in enumerate(pts) if k == 0 or math.dist(q, pts[k - 1]) > 0.05] or [goal_xy]
    if len(pts) == 1:
        pts.append(goal_xy)
    path, step = [pts[0]], float(p["max_step"])
    for a, b in zip(pts, pts[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        path += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    wps = []
    for k in range(1, len(path)):
        if k == len(path) - 1:
            yaw = float(goal[2]) if len(goal) > 2 and goal[2] is not None else math.atan2(path[k][1] - path[k - 1][1], path[k][0] - path[k - 1][0])
        else:
            yaw = math.atan2(path[k + 1][1] - path[k][1], path[k + 1][0] - path[k][0])
        wps.append({"x": path[k][0], "y": path[k][1], "yaw": yaw})
    return {"ok": True, "path": pts, "waypoints": wps, "snapped": snapped, "clearance": float(p["clearance"]),
            "length": sum(math.dist(a, b) for a, b in zip(path, path[1:])), "ms": (time.perf_counter() - t0) * 1000.0}


def plan_path(obstacles_xy: np.ndarray, start, goal, params: Optional[Dict[str, Any]] = None,
              blocks: Sequence[Tuple[float, float, float]] = ()) -> Dict[str, Any]:
    """A* path from start (x, y) to goal (x, y[, yaw]); retries once at min_clearance for narrow doors."""
    p = {**NAV_DEFAULTS, **(params or {})}
    pts = np.asarray(obstacles_xy, dtype=np.float64).reshape(-1, 2)
    tries = [float(p["clearance"])]
    if float(p["min_clearance"]) < tries[0] - 0.01:
        tries.append(float(p["min_clearance"]))
    for k, clear in enumerate(tries):
        try:
            plan = _plan_once(pts, start, goal, {**p, "clearance": clear}, blocks)
            plan["narrow"] = k > 0
            return plan
        except PlanError as exc:
            if k == len(tries) - 1:
                raise PlanError(f"{exc} (clearance {', '.join(f'{c:.2f}' for c in tries)} m)") from None
    raise PlanError("unreachable")
