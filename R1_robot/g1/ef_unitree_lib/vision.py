"""Object detection with 3D positions, and questions about the camera image.

    dets = g1.detect_objects(["red cup", "banana"])     # -> [Detection, ...] (sorted by score)
    dets[0].position                                   # (x, y, z) metres, torso frame
    g1.vision.show(dets)                               # image with boxes
    g1.vision.describe("What is on the table?")        # vision-language model answer
    g1.vision.find("bottle")                           # best match or None

Detectors (`detector=` of G1, or g1.vision.set_detector()):
    "yolo"            YOLO-World, local, fast (~0.1-0.3 s), open vocabulary
    "ollama[:model]"  local VLM boxes (default qwen2.5vl:7b, ~5 s)
    "openai[:model]"  OpenAI VLM boxes (needs credits)
"""
from __future__ import annotations

import contextlib
import os
import time
from dataclasses import dataclass
from typing import Any, List, Optional, Sequence, Union

import numpy as np

from . import viz
from ._backend import ACADEMY_DIR
from .llm import LLM


@contextlib.contextmanager
def _in_academy_dir():
    """YOLO-World loads its CLIP text model from ./weights/clip: use the academy copy, not a fresh download."""
    old = os.getcwd()
    try:
        os.chdir(ACADEMY_DIR)
        yield
    finally:
        os.chdir(old)

MIN_SCORE = {"yolo": 0.15, "openai": 0.4, "ollama": 0.4}


@dataclass
class Detection:
    label: str
    score: float
    box: tuple                              # (x1, y1, x2, y2) pixels
    position: Optional[np.ndarray] = None   # torso frame (x fwd, y left, z up), metres
    camera_xyz: Optional[np.ndarray] = None
    distance: Optional[float] = None        # metres from the camera

    @property
    def center(self) -> tuple:
        x1, y1, x2, y2 = self.box
        return (x1 + x2) / 2.0, (y1 + y2) / 2.0

    def __repr__(self) -> str:
        pos = "?" if self.position is None else "(" + ", ".join(f"{v:.2f}" for v in self.position) + ") m"
        return f"<Detection {self.label!r} {self.score:.2f} at {pos}>"


class Vision:
    def __init__(self, rgbd: Any, vision_model: str = "auto", detector: str = "yolo") -> None:
        self.rgbd = rgbd
        self.vlm = LLM(vision_model, kind="vision", system="You describe what a robot's head camera sees. Be brief and concrete.")
        self._detector_spec = detector
        self._detector = None
        self._prompt: Any = None
        self.last_frame = None
        self.last_detections: List[Detection] = []

    # -- detector -----------------------------------------------------------
    def set_detector(self, spec: str) -> None:
        self._detector_spec, self._detector = spec, None

    def _get_detector(self):
        if self._detector is None:
            import vision_backends  # academy module (YOLO-World / OpenAI / Ollama detectors)

            backend, _, model = str(self._detector_spec).partition(":")
            with _in_academy_dir():
                self._detector = vision_backends.make_detector(backend.lower(), model or None)
            if not getattr(self._detector, "available", True):
                err = getattr(self._detector, "error", "unavailable")
                self._detector = None
                raise RuntimeError(f"detector {self._detector_spec!r}: {err}")
        return self._detector

    # -- detection ------------------------------------------------------------
    def detect(self, keywords: Union[str, Sequence[str]], frame: Any = None, min_score: Optional[float] = None) -> List[Detection]:
        """Find the keywords in the current camera image; each hit gets a 3D position from depth."""
        words = [keywords] if isinstance(keywords, str) else list(keywords)
        frame = frame or self.rgbd.data()
        det = self._get_detector()
        prompt = ", ".join(words)
        if (det, prompt) != self._prompt:       # YOLO-World re-encodes the classes (~9 s): only when they change
            with _in_academy_dir():
                det.set_prompt(prompt)
            self._prompt = (det, prompt)
        raw = det.detect(frame.rgb)
        backend = str(self._detector_spec).split(":")[0].lower()
        threshold = MIN_SCORE.get(backend, 0.2) if min_score is None else float(min_score)
        out = []
        for d in raw:
            if float(d.score) < threshold:
                continue
            x1, y1, x2, y2 = [int(v) for v in d.box_xyxy]
            hit = Detection(label=str(d.label), score=float(d.score), box=(x1, y1, x2, y2))
            z = self._box_depth(frame, hit.box)
            if z is not None:
                hit.camera_xyz = frame.deproject(*hit.center, depth_m=z)
                hit.position = frame.to_torso(hit.camera_xyz)
                hit.distance = float(np.linalg.norm(hit.camera_xyz))
            out.append(hit)
        out.sort(key=lambda h: -h.score)
        self.last_frame, self.last_detections = frame, out
        return out

    @staticmethod
    def _box_depth(frame: Any, box: tuple) -> Optional[float]:
        """Near-surface depth of the object: 30th percentile of the valid depth in the box's middle half."""
        if frame.depth is None:
            return None
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        patch = frame.depth[y1 + h // 4:y2 - h // 4 + 1, x1 + w // 4:x2 - w // 4 + 1]
        good = patch[(patch > 0.1) & (patch < 4.0)]
        return float(np.percentile(good, 30)) if good.size >= 5 else None

    def find(self, keyword: str, **kwargs: Any) -> Optional[Detection]:
        """The best detection of one keyword that has a 3D position, or None."""
        hits = [d for d in self.detect([keyword], **kwargs) if d.position is not None]
        return hits[0] if hits else None

    def show(self, detections: Optional[List[Detection]] = None, frame: Any = None) -> None:
        frame = frame or self.last_frame or self.rgbd.data()
        viz.show_image(viz.draw_detections(frame.rgb, self.last_detections if detections is None else detections), "detections")

    # -- vision-language model ----------------------------------------------
    def describe(self, question: str = "What do you see? List the objects.", frame: Any = None) -> str:
        frame = frame or self.rgbd.data()
        self.last_frame = frame
        return self.vlm.ask(question, image=frame)

    def watch(self, keywords: Sequence[str], seconds: float = 10.0, period_s: float = 0.5, show: bool = False):
        """Generator: detect repeatedly for `seconds`, yielding each list of detections."""
        end = time.time() + seconds
        while time.time() < end:
            dets = self.detect(keywords)
            if show:
                self.show(dets)
            yield dets
            time.sleep(period_s)
