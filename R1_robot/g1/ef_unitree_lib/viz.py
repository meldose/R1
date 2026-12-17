"""Small visualisation helpers that work in Jupyter, on a desktop and headless.

    show_image(bgr)                 # Jupyter: inline;  desktop: OpenCV window;  headless: saved PNG
    show_points(xyz)                # top-down scatter, coloured by height
    show_points(xyz, view="3d")
    colorize_depth(depth_m)         # depth image -> colour image
    draw_detections(bgr, dets)      # boxes + labels
"""
from __future__ import annotations

import os
import sys
import tempfile
import time
from typing import Any, Iterable, Optional

import numpy as np


def in_notebook() -> bool:
    return "ipykernel" in sys.modules


def _has_display() -> bool:
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def colorize_depth(depth_m: np.ndarray, max_m: float = 3.0) -> np.ndarray:
    import cv2

    d = np.nan_to_num(np.asarray(depth_m, dtype=np.float32), nan=0.0)
    img = cv2.applyColorMap((np.clip(d, 0.0, max_m) / max_m * 255.0).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[d <= 0] = 0
    return img


def draw_detections(bgr: np.ndarray, detections: Iterable[Any]) -> np.ndarray:
    """Copy of bgr with each detection's box, label, score and (if known) distance."""
    import cv2

    out = bgr.copy()
    for d in detections:
        x1, y1, x2, y2 = [int(v) for v in d.box]
        cv2.rectangle(out, (x1, y1), (x2, y2), (0, 220, 255), 2)
        text = f"{d.label} {d.score:.2f}"
        if getattr(d, "position", None) is not None:
            text += f"  {d.position[0]:.2f},{d.position[1]:.2f},{d.position[2]:.2f} m"
        cv2.putText(out, text, (x1, max(14, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (x1, max(14, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 255), 1, cv2.LINE_AA)
    return out


def show_image(bgr: np.ndarray, title: str = "G1", wait_ms: int = 1) -> Optional[str]:
    """Show a BGR (or single channel) image.  Returns the file path when it had to be saved instead."""
    import cv2

    if in_notebook():
        import matplotlib.pyplot as plt

        plt.figure(figsize=(8, 6))
        plt.imshow(bgr if bgr.ndim == 2 else cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), cmap="gray" if bgr.ndim == 2 else None)
        plt.title(title)
        plt.axis("off")
        plt.show()
        return None
    if _has_display():
        cv2.imshow(title, bgr)
        cv2.waitKey(wait_ms)
        return None
    path = os.path.join(tempfile.gettempdir(), f"g1_{title.replace(' ', '_')}_{int(time.time())}.png")
    cv2.imwrite(path, bgr)
    print(f"(no display) saved {path}")
    return path


def show_points(points: np.ndarray, view: str = "top", title: str = "point cloud", max_points: int = 40_000,
                robot_pose: Optional[Iterable[float]] = None, path: Optional[Iterable[Iterable[float]]] = None,
                save: Optional[str] = None) -> None:
    """Scatter a (N, 3) cloud: view="top" (x/y, colour = z), "side" (x/z) or "3d"."""
    import matplotlib

    if not in_notebook() and not _has_display():
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if pts.shape[0] > max_points:
        pts = pts[np.random.default_rng(0).choice(pts.shape[0], max_points, replace=False)]
    fig = plt.figure(figsize=(8, 8))
    if view == "3d":
        ax = fig.add_subplot(111, projection="3d")
        ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], s=0.5, cmap="viridis")
        ax.set_zlabel("z [m]")
    else:
        ax = fig.add_subplot(111)
        xi, yi = (0, 1) if view == "top" else (0, 2)
        ax.scatter(pts[:, xi], pts[:, yi], c=pts[:, 2], s=0.5, cmap="viridis")
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
    if path is not None:
        p = np.asarray(list(path), dtype=float)
        if p.size:
            ax.plot(p[:, 0], p[:, 1], "r.-", lw=1.5)
    if robot_pose is not None:
        x, y, yaw = list(robot_pose)[:3]
        ax.plot([x], [y], "ro")
        ax.arrow(x, y, 0.4 * np.cos(yaw), 0.4 * np.sin(yaw), color="r", width=0.03)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]" if view != "side" else "z [m]")
    ax.set_title(title)
    if save:
        fig.savefig(save, dpi=120)
    if in_notebook() or _has_display():
        plt.show()
    elif not save:
        out = os.path.join(tempfile.gettempdir(), f"g1_{title.replace(' ', '_')}_{int(time.time())}.png")
        fig.savefig(out, dpi=120)
        print(f"(no display) saved {out}")
    plt.close(fig)


def write_pcd(path: str, points: np.ndarray) -> str:
    """ASCII-free binary PCD (x y z float32), readable by CloudCompare / Open3D / PCL."""
    pts = np.ascontiguousarray(np.asarray(points)[:, :3], dtype="<f4")
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(pts.tobytes())
    return str(path)


def read_pcd(path: str) -> np.ndarray:
    """x, y, z of a binary or ASCII PCD file (as written by write_pcd or the dashboard)."""
    with open(path, "rb") as f:
        raw = f.read()
    end = raw.index(b"DATA")
    end = raw.index(b"\n", end) + 1
    header = raw[:end].decode("ascii", "replace").split("\n")
    meta = {line.split()[0]: line.split()[1:] for line in header if line and not line.startswith("#")}
    fields, sizes, n = meta["FIELDS"], [int(s) for s in meta["SIZE"]], int(meta["POINTS"][0])
    if meta["DATA"][0] == "ascii":
        data = np.loadtxt(raw[end:].decode().splitlines(), dtype=np.float32, ndmin=2)
        return data[:, [fields.index(c) for c in "xyz"]]
    step = sum(sizes)
    buf = np.frombuffer(raw[end:end + n * step], dtype=np.uint8).reshape(n, step)
    offs = np.cumsum([0] + sizes[:-1])
    cols = [buf[:, offs[fields.index(c)]:offs[fields.index(c)] + 4].copy().view("<f4").ravel() for c in "xyz"]
    return np.column_stack(cols)
