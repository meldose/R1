#!/usr/bin/env python3
"""G1 delivery app: map, pickup / drop-off points and a pick-carry-place mission.

A spinoff of g1_dashboard_v3.py that reuses its components unchanged (login,
SlamView mapping / points / navigation, camera, the V2 sort pipeline) and adds
one mission:

   1. navigate to the "pickup" point            6. navigate to the "dropoff" point
   2. line up: walk until the object sits in    7. line up with the 6x6 board (Spot A), arms
      the arm's best reach (reach map), never      released; never closer than table_min_gap_m
      closer than table_min_gap_m to the table     to the table edge
   3. pick it up (SorterV2 grab logic, front    8. hold pose (arms taken back, carrying)
      approach, torso turn if needed)           9. place: lift, carry pose solved for this table
   4. hold pose ("stable_hold_inspire", config     (object in front, grip level), then the
      "hold_pose", ../WBC poses file)              SorterV2 drop-off logic
   5. release the arms; the hand keeps its     10. hold pose
      grip (the SLAM planner saw the held      11. release the arms
      arm as an obstacle)
   The torso is straightened before every hold pose, release, walk and navigation.

The right hand is the Inspire RH56 (inspire_grip.InspireGrip over serial by
default).  Any failed step stops the mission: walking stops and the arm holds
its pose (with the object, if it has one) for the operator.  The Stop button
is a software stop, not an emergency stop.

Run from academy/ (stop g1-dashboard-v3 first: both would drive the same arm and hand):

    sudo systemctl stop g1-dashboard-v3
    python3 delivery_app.py                 # http://<robot>:8770, same login as the dashboard
    python3 delivery_app.py --off-robot     # simulated robot, SLAM and sort scene

The full V3 dashboard stays reachable at /dashboard of the same server.
Tuning (all optional): delivery_config.json next to this file, e.g.
    {"step_m": 0.15, "step_speed_m_s": 0.2, "drop_zone": 0, "inspire_palm_offset_m": 0.14,
     "inspire": {"grip_force": 500, "close_s": 1.2}, "hand": {"capture_lateral_m": 0.04}, "tuning": {"lift_m": 0.08}}
Hand motion goes through sdk_wrapper.G1.move_inspire_hand: one target write per move, the
hand's own per-joint speed runs it (smooth), and the call waits until the fingers stop.
"""
from __future__ import annotations

import collections
import dataclasses
import importlib
import importlib.abc
import importlib.util
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import g1_dashboard_v4 as v4  # noqa: E402  (handles --off-robot stubbing before robot modules load)

v3 = v4.v3

base, v2 = v3.base, v3.v2
np = base.np
HERE = Path(__file__).resolve().parent
CONFIG_PATH = HERE / "delivery_config.json"
POINT_NAMES = ("pickup", "dropoff")

# The V2 sort modules import `sorting_v2`; the file is sorting_backup_v2.py since the 2026-11-02 merge.
# Resolved lazily (off-robot, V2 must first add its hand constants to the sdk_wrapper stub) and to the
# same module object, so its State enum compares equal everywhere.
class _SortingV2Alias(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name: str, path: Any = None, target: Any = None) -> Any:
        if name != "sorting_v2" or importlib.util.find_spec("sorting_backup_v2") is None:
            return None
        return importlib.util.spec_from_loader(name, self)

    def create_module(self, spec: Any) -> Any:
        return importlib.import_module("sorting_backup_v2")

    def exec_module(self, module: Any) -> None:
        pass


if not (HERE / "sorting_v2.py").exists():
    sys.meta_path.insert(0, _SortingV2Alias())


def load_config() -> Dict[str, Any]:
    cfg: Dict[str, Any] = {"step_m": 0.15, "step_speed_m_s": 0.2, "drop_zone": 0, "nav_timeout_s": 150.0,
                           "nav_tolerance_m": 0.10, "nav_yaw_tolerance_rad": 0.12, "nav_retries": 2, "settle_s": 1.0,
                           "align": True, "align_tolerance_m": 0.05, "align_gain": 0.8, "align_max_m": 1.0, "align_speed_m_s": 0.12,
                           "align_rounds": 6, "align_turn_max_deg": 45.0, "align_angle_tolerance_deg": 4.0, "grasp_spot_xy": None, "board_spot_xy": None,
                           "approach": "front", "front_clearance_m": 0.02, "fingertip_m": None, "front_object_x_m": [0.44, 0.47], "front_object_max_y_m": -0.03, "front_object_min_y_m": -0.13, "pick_fine_turn_deg": [-8.0, 4.0],
                           "hold_min_torso_clearance_m": 0.010, "hold_min_wrist_z_m": -0.15, "grasp_palm_lateral_m": 0.015, "hold_pose": "stable_hold_inspire", "adopt_hang_m": 0.10, "adopt_radius_m": 0.035, "carry_clearance_m": 0.10,
                           "hold_accept_rad": 0.25, "carry_accept_rad": 0.25,
                           "heading_tolerance_rad": 0.04, "reach_wait_s": 20.0,
                           "table_min_gap_m": 0.25, "board_align_walk": False, "object_align_walk": False, "board_waist_max_deg": 25.0, "board_reach_slack_m": 0.08, "reach_nav_rounds": 2, "pick_waist_max_deg": 25.0, "align_lateral_speed_m_s": 0.2, "vision_backend": "yolo", "vision_model": "yolov8s-world.pt",
                           "table_z_range_m": [-0.45, 0.25],
                           "retract_lift_m": 0.10, "retract_back_m": 0.10, "pick_attempts": 3,
                           "inspire_palm_offset_m": 0.14,
                           "inspire": {}, "hand": {}, "tuning": {}}
    try:
        user = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        if isinstance(user, dict):
            cfg.update(user)
    except FileNotFoundError:
        pass
    except (OSError, json.JSONDecodeError) as exc:
        print(f"delivery_config.json ignored: {exc}", file=sys.stderr)
    return cfg


def inspire_geometry(cfg: Any, config: Dict[str, Any]) -> List[str]:
    """Hand model for the Inspire RH56: the object is grasped at the palm,
    ``inspire_palm_offset_m`` (14 cm) ahead of the wrist along the fingers,
    where the V2 pipeline (Dex3) expects 8 cm.  The wrist-to-object distance
    lives in grasp_pipeline's module constants (read at call time) and in
    SortV2Config.hand (capture zone, furthest grasp, collision points);
    delivery_config.json "hand" entries override the derived values.
    Applied process-wide: the /dashboard sort page of this server uses it too."""
    import dataclasses as dc
    import grasp_pipeline as gp1
    palm = float(config.get("inspire_palm_offset_m", 0.14))
    gp1.DEFAULT_GRASP_STANDOFF_M = palm                  # object centre ahead of the wrist
    gp1._PALM_VISUAL_OFFSET_M = palm                     # palm point (object-at-palm checks, overlay)
    gp1.MAX_SURFACE_STANDOFF_M = max(gp1.MAX_SURFACE_STANDOFF_M, palm + 0.06)
    derived = {"palm_offset_m": palm,
               "capture_forward_m": (round(palm - 0.06, 3), round(palm + 0.06, 3)),
               "max_grasp_standoff_m": round(palm + 0.03, 3),
               "capture_lateral_m": round(float(config.get("grasp_palm_lateral_m", 0.06)) + 0.04, 3),
               "collision_offsets_m": tuple(round(v, 3) for v in (0.0, palm / 3, 2 * palm / 3, palm, palm + 0.06))}
    for key, value in (config.get("hand") or {}).items():
        if not hasattr(cfg.hand, key):
            raise ValueError(f"delivery_config.json: unknown hand.{key}")
        derived[key] = tuple(value) if isinstance(value, list) else type(getattr(cfg.hand, key))(value)
    cfg.hand = dc.replace(cfg.hand, **derived)
    # Detection: a thin bottle's depth position jitters more than the sort's 3 cm between passes.
    # Free moves before the hand reaches the object (clearance, pre-grasp) may deviate more in finger
    # direction: with the torso turned they run close to the body (19 deg seen); the approach onto
    # the object keeps grasp_yaw_tolerance_rad (8 deg).
    tuning = {"detection_passes": 5, "detection_consistency_m": 0.06, "detection_timeout_s": 12.0,
              "path_yaw_tolerance_rad": math.radians(25.0),
              "waist_assist": False,  # the torso turns only in the line-up steps (no sorter waist assists)
              **(config.get("tuning") or {})}
    for key, value in tuning.items():
        if not hasattr(cfg.tuning, key):
            raise ValueError(f"delivery_config.json: unknown tuning.{key}")
        cfg.tuning = dc.replace(cfg.tuning, **{key: tuple(value) if isinstance(value, list) else type(getattr(cfg.tuning, key))(value)})
    return [f"palm {palm * 100:.0f} cm", f"capture {derived['capture_forward_m'][0] * 100:.0f}-{derived['capture_forward_m'][1] * 100:.0f} cm",
            f"furthest grasp {derived['max_grasp_standoff_m'] * 100:.0f} cm"]


def install_table_band(config: Dict[str, Any]) -> None:
    """Table plane only from points at table height: the depth RANSAC fits the plane with
    the most inliers, and with more floor than table in view it took the floor (object
    "0.88 m above the table", an all-unreachable reach map).  The pelvis (base frame) is
    ~0.75 m above the floor, tables are near it: points outside table_z_range_m are not
    considered.  Replaces grasp_pipeline's estimate_table_plane (all its uses)."""
    import grasp_pipeline as gp1
    if getattr(gp1, "_delivery_table_band", False):
        return
    from hand_pose_navigation.table_estimator import TablePlane
    z_lo, z_hi = (float(v) for v in config.get("table_z_range_m", (-0.45, 0.25)))

    def estimate_table_plane(depth_m: Any, K: Any, T_base_camera: Any, *, stride: int = 8, min_depth_m: float = 0.2,
                             max_depth_m: float = 1.5, z_normal_tol: float = 0.25, min_inliers: int = 150,
                             ransac_iters: int = 120, dist_tol_m: float = 0.015) -> Any:
        if depth_m is None or depth_m.ndim < 2:
            return None
        h, w = depth_m.shape[:2]
        grid_x, grid_y = np.meshgrid(np.arange(0, w, max(1, stride)), np.arange(0, h, max(1, stride)))
        d = depth_m[grid_y, grid_x].astype(np.float64)
        valid = np.isfinite(d) & (d > min_depth_m) & (d < max_depth_m)
        if int(np.count_nonzero(valid)) < min_inliers:
            return None
        fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
        u, v, dz = grid_x[valid].astype(np.float64), grid_y[valid].astype(np.float64), d[valid]
        pts = np.stack([(u - cx) * dz / fx, (v - cy) * dz / fy, dz, np.ones_like(dz)], axis=1)
        pts = (np.asarray(T_base_camera) @ pts.T).T[:, :3]
        pts = pts[(pts[:, 2] >= z_lo) & (pts[:, 2] <= z_hi)]  # table height only: never the floor
        n = pts.shape[0]
        if n < min_inliers:
            return None
        rng = np.random.default_rng(0)
        best_count, best_mask = 0, None
        for _ in range(ransac_iters):
            p0, p1, p2 = pts[rng.choice(n, size=3, replace=False)]
            normal = np.cross(p1 - p0, p2 - p0)
            norm = float(np.linalg.norm(normal))
            if norm < 1e-9:
                continue
            normal /= norm
            if abs(normal[2]) < 1.0 - z_normal_tol:
                continue
            inliers = np.abs(pts @ normal - float(np.dot(normal, p0))) < dist_tol_m
            count = int(np.count_nonzero(inliers))
            if count > best_count:
                best_count, best_mask = count, inliers
        if best_mask is None or best_count < min_inliers:
            return None
        inl = pts[best_mask]
        return TablePlane(z_base_m=float(np.median(inl[:, 2])),
                          x_range_m=(float(inl[:, 0].min()), float(inl[:, 0].max())),
                          y_range_m=(float(inl[:, 1].min()), float(inl[:, 1].max())),
                          inlier_count=best_count, confidence=float(best_count) / float(n))

    gp1.estimate_table_plane = estimate_table_plane
    gp1._delivery_table_band = True


def install_swing_out_without_table(sorter: Any) -> None:
    """SorterV2._move_away_from_body swings the hanging hand outward (shoulder roll only), beside
    the leg at hip height, never over the table.  Standing close to the table (the robot does not
    step after the navigation) the table check's 12 cm footprint margin counted the hanging wrist
    as low over the table and refused it: this one move is validated without the table."""
    import types
    p = sorter.p
    base_away = sorter._move_away_from_body

    def away(self: Any, table: Any) -> Any:
        base_move = p.move_joint

        def move_joint(q: Any, ctx: Any, label: str, cancel: Any, **kw: Any) -> Any:
            if label == "move away from the body":
                ctx = dataclasses.replace(ctx, table=None)
            return base_move(q, ctx, label, cancel, **kw)

        p.move_joint = move_joint
        try:
            return base_away(table)
        finally:
            del p.move_joint

    sorter._move_away_from_body = types.MethodType(away, sorter)


def install_front_approach(sorter: Any, config: Dict[str, Any]) -> None:
    """Approach the object from the front (the side facing the robot) instead of from
    beside it: the hand comes down in front of the object with the fingertips clear of
    it, then moves straight along the finger direction onto the grasp; after the
    release it backs off the same way.  (The side approach swings the Inspire thumb
    into the object.)"""
    import types
    sv2 = importlib.import_module("sorting_v2")
    gpv2 = importlib.import_module("grasp_pipeline_v2")
    clearance = float(config["front_clearance_m"])

    def front_pregrasp(self: Any, T_grasp: Any, p_object: Any, radius: float) -> Tuple[Any, str]:
        fwd = T_grasp[:3, 0].copy()
        fwd[2] = 0.0
        fwd /= max(1e-9, float(np.linalg.norm(fwd)))
        # At the grasp the hand model reaches `tip` beyond the object centre (last collision point
        # minus the palm offset, plus the finger radius): pulled back by tip + radius + clearance
        # it stops short of the object's near side.
        h = self.cfg.hand
        tip = config.get("fingertip_m")
        if tip is None:
            tip = max(h.collision_offsets_m) - h.palm_offset_m + h.finger_radius_m
        palm = T_grasp[:3, 1].copy()
        palm[2] = 0.0
        palm /= max(1e-9, float(np.linalg.norm(palm)))
        beside = float(np.dot(np.asarray(p_object[:2]) - T_grasp[:2, 3], palm[:2])) - float(radius) - h.finger_radius_m
        if beside >= clearance:
            # The object sits beside the fingers (palm side): they pass it, a short back-off is enough.
            back = self.cfg.tuning.pregrasp_backoff_m
        else:
            back = max(self.cfg.tuning.pregrasp_backoff_m, float(tip) + float(radius) + clearance)
        T = T_grasp.copy()
        T[:3, 3] -= fwd * back
        return T, f"front approach from {back * 100:.0f} cm in front of the grasp"

    def front_slide(self: Any, plan: Any, table: Any, objects: Any, cancel: threading.Event) -> Any:
        p, t = self.p, self.cfg.tuning
        distance = max(t.release_slide_m, 0.0)
        if plan is not None and plan.T_pre is not None:
            distance = max(distance, float(np.linalg.norm(plan.T_grasp[:2, 3] - plan.T_pre[:2, 3])))
        if distance <= 0.0:
            return gpv2.MoveResult(True, None, "slide disabled")
        T_now = p.reference_hand_T()
        back = T_now[:3, 0].copy()
        back[2] = 0.0
        back /= max(1e-9, float(np.linalg.norm(back)))
        q, reach = p.controller.reference(), 0.0
        for k in range(1, int(math.ceil(distance / 0.01)) + 1):
            d = min(distance, k * 0.01)
            T_k = T_now.copy()
            T_k[:3, 3] -= back * d
            q_k = p.solve_pose(T_k, q)
            if q_k is None:
                break
            q, reach = q_k, d
        if reach < 0.02:
            self.sm.warn("cannot back the hand off the object here; lifting straight up")
            return gpv2.MoveResult(True, None, "back-off not reachable")
        T_away = T_now.copy()
        T_away[:3, 3] -= back * reach
        ctx = gpv2.MotionContext(table, objects, hand_mode="grasp", placing=True, label="back off the object")
        r = p.move_linear(T_away, ctx, t.approach_speed_m_s, "back off the object", cancel,
                          accept_short_m=t.short_move_accept_m)
        if not r.ok and r.failure != sv2.Failure.OPERATOR_STOP:
            self.sm.warn(f"could not back off the object first ({r.detail}); lifting straight up")
        return r

    lateral = float(config["grasp_palm_lateral_m"])
    base_grasp_pose = sorter.p.grasp_pose

    def palm_side_grasp_pose(det: Any, T_object: Any, table: Any) -> Any:
        """The level grasp holds the hand like a handshake: fingers stacked in a vertical plane
        along the wrist axis, palm facing hand +y.  An object on that axis is in the fingers'
        path (the index pushed the bottle): put its centre `lateral` toward the palm instead,
        so the fingers pass beside it and curl around it."""
        T = base_grasp_pose(det, T_object, table)
        palm = T[:3, 1].copy()
        palm[2] = 0.0
        palm /= max(1e-9, float(np.linalg.norm(palm)))
        now = float(np.dot(np.asarray(T_object[:2, 3]) - T[:2, 3], palm[:2]))
        T = T.copy()
        T[:3, 3] -= palm * (lateral - now)
        return T

    sorter.p.grasp_pose = palm_side_grasp_pose
    sorter._pregrasp_pose = types.MethodType(front_pregrasp, sorter)
    sorter._slide_away_from_object = types.MethodType(front_slide, sorter)


class DeliverySortSession(v2.SortSessionV2):  # noqa: E302
    """The V2 sort session with the Inspire hand geometry, and the Inspire hand on the live robot."""

    def __init__(self, dash: Any, args: Any, config: Dict[str, Any]) -> None:
        super().__init__(dash, args)
        self.config = config
        # Object detector: "ollama" (local), "openai" or "yolo"; switchable from the page.
        self.vision_choice = (str(config.get("vision_backend") or args.vision_backend),
                              config.get("vision_model") or None)
        self.vision_error = ""

    # The slow models run in the background (vision_backends.TrackedLabeler): after the first answer
    # (~6-20 s with Ollama) a detection exists on every frame, so normal passes, a longer first wait.
    # min_detection_score: the sort was tuned on OpenAI scores (0.4); YOLO-World scores open-vocabulary
    # objects lower and itself reports from 0.15, so a highlighted bottle was ignored.
    DETECTION_TUNING = {"ollama": {"detection_passes": 5, "detection_min_consistent": 2, "detection_timeout_s": 25.0,
                                   "min_detection_score": 0.4},
                        "openai": {"detection_passes": 5, "detection_min_consistent": 2, "detection_timeout_s": 12.0,
                                   "min_detection_score": 0.4},
                        "yolo": {"detection_passes": 5, "detection_min_consistent": 2, "detection_timeout_s": 12.0,
                                 "min_detection_score": 0.15}}

    def _apply_vision(self, pipeline: Any) -> None:
        """Install the switchable detector on a live pipeline (the perception loop uses pipeline.vision)."""
        import vision_backends
        backend, model = self.vision_choice
        try:
            sv = vision_backends.SwitchableVision(backend, model)
        except Exception as exc:
            self.vision_error = f"{backend}: {exc}"
            self.dash.say("error", f"Vision {backend} unavailable: {exc}; the pipeline's default detector stays")
            return
        with pipeline.lock:
            prompt = pipeline._vision_prompt
        classes = sv.set_prompt(prompt)
        with pipeline.lock:
            pipeline.vision = sv
            pipeline.vision_classes = classes
            pipeline.vision_backend, pipeline.vision_model = backend, str(model or "")
        pipeline.vision_status = f"on ({backend}: {model or 'default'})" if sv.available else f"off ({sv.error})"
        self.vision_error = "" if sv.available else sv.error
        self._detection_tuning(pipeline, backend)
        if sv.available and backend == "yolo":
            try:  # first inference sets up the GPU kernels: do it now, not on the first real frame
                sv.detect(np.zeros((480, 640, 3), dtype=np.uint8))
            except Exception:
                pass

    def _detection_tuning(self, pipeline: Any, backend: str) -> None:
        import dataclasses as dc
        values = {**self.DETECTION_TUNING.get(backend, {}), **(self.config.get("tuning") or {})}
        values = {k: v for k, v in values.items() if k.startswith("detection_") or k == "min_detection_score"}
        pipeline.cfg.tuning = dc.replace(pipeline.cfg.tuning, **values)
        if self.sorter is not None and self.sorter.cfg is not pipeline.cfg:
            self.sorter.cfg.tuning = dc.replace(self.sorter.cfg.tuning, **values)

    def vision_status(self) -> Dict[str, Any]:
        import vision_backends
        pipeline = self._pipeline
        sv = getattr(pipeline, "vision", None) if pipeline is not None else None
        backend, model = self.vision_choice
        return {"backend": backend, "model": model, "options": vision_backends.options(),
                "status": getattr(pipeline, "vision_status", "starts with the first pick / line-up") if pipeline else
                "starts with the first pick / line-up",
                "error": (sv.error if sv is not None and hasattr(sv, "error") else "") or self.vision_error,
                "simulated": bool(self.dash.off_robot)}

    def set_vision(self, body: Dict[str, Any]) -> Dict[str, Any]:
        import vision_backends
        backend = str(body.get("backend", "")).lower()
        if backend not in vision_backends.BACKENDS:
            raise ValueError(f"backend must be one of {', '.join(vision_backends.BACKENDS)}")
        model = str(body.get("model") or "") or None
        pipeline = self._pipeline
        sv = getattr(pipeline, "vision", None) if pipeline is not None else None
        if isinstance(sv, vision_backends.SwitchableVision):
            detector = sv.switch(backend, model)  # raises (keeping the old one) when it cannot be built
            if not detector.available:
                raise ValueError(f"{backend} {model or ''}: {detector.error}")
            pipeline.vision_status = f"on ({backend}: {model or 'default'})"
            self._detection_tuning(pipeline, backend)
        self.vision_choice = (backend, model)
        self.vision_error = ""
        if pipeline is not None and not isinstance(sv, vision_backends.SwitchableVision) and not self.dash.off_robot:
            self._apply_vision(pipeline)
        msg = f"Vision: {backend} {model or ''}".strip()
        self.dash.say("system", msg)
        return {"ok": True, "message": msg + (" (the simulator uses its own scene, not a detector)" if self.dash.off_robot else "")}

    def _sim_pipeline(self) -> Any:
        """sim_sort_v2 with the Inspire geometry (its simulated hand stays a Dex3)."""
        v2._ensure_stub_hand_constants()
        import sort_v2_config
        import sim_sort_v2
        cfg = sort_v2_config.default_config()
        notes = inspire_geometry(cfg, self.config)
        robot, scene, pipeline, sorter = sim_sort_v2.build_sim(cfg)
        if os.environ.get("DELIVERY_SIM_CUP"):  # simulator only: where the coffee cup stands
            cup = next(o for o in scene.objects if o.label == "coffee cup")
            cup.xy = np.array([float(v) for v in os.environ["DELIVERY_SIM_CUP"].split(",")])
        self.sim, self.sorter, self._pipeline = (robot, scene), sorter, pipeline
        self.dash.say("system", "Delivery sim pipeline: " + ", ".join(notes))
        return pipeline

    def pipeline(self) -> Any:
        self.dash._require_live()
        with self._lock:
            if self._pipeline is not None:
                return self._pipeline
            if self.dash.off_robot:
                return self._sim_pipeline()
            try:
                import sort_v2_config
                import inspire_grip
            except ImportError as exc:
                raise base.LiveRequired(f"The delivery pipeline could not load its modules: {exc}") from exc
            install_table_band(self.config)
            cfg = sort_v2_config.default_config()
            camera, notes = sort_v2_config.load_calibration(cfg, HERE / "sort_v2_calibration.json")
            notes = inspire_geometry(cfg, self.config) + notes  # after the calibration: it caps the Dex3 standoff
            transport = self.dash.settings.get("inspire_transport", "serial")
            tuning = inspire_grip.tuning_from({"transport": transport, **(self.config.get("inspire") or {})})
            inspire_grip.InspireGraspPipeline.grip_tuning = tuning
            openai_vision = self.args.vision_backend == "openai"
            self._pipeline = inspire_grip.InspireGraspPipeline(
                self.dash.robot, self.args.rgbd, cfg=cfg, vision_backend=self.args.vision_backend,
                vision_model=self.args.openai_vision_model if openai_vision else self.args.vision_model)
            if camera is not None:
                with self._pipeline.lock:
                    self._pipeline.camera_extrinsic = camera
            self._apply_vision(self._pipeline)
            self.dash.say("system", f"Delivery pipeline: Inspire hand over {transport}, vision "
                          f"{self.vision_choice[0]} {self.vision_choice[1] or ''}; " + "; ".join(notes))
        return self._pipeline

    def get(self) -> Any:
        """The sorter, with its reach map rebuilt for the Inspire grasp distances (SorterV2
        builds it for the Dex3: object 8 cm ahead of the wrist)."""
        sorter = super().get()
        if not getattr(sorter, "_inspire_reach", False):
            import grasp_pipeline as gp1
            import reach_map_v2
            arm = "right"
            sorter.reach = reach_map_v2.ReachMap(
                arm, [q for _name, q in gp1.extend_arm_forward_joint_waypoints(arm)],
                pick_height=sorter.cfg.grasp_wrist_floor_m() + 0.005, place_height=0.13,
                standoffs=(gp1.DEFAULT_GRASP_STANDOFF_M, sorter.cfg.hand.max_grasp_standoff_m))
            sorter._inspire_reach = True
            install_swing_out_without_table(sorter)
            if str(self.config.get("approach", "front")) == "front":
                install_front_approach(sorter, self.config)
        return sorter


STEPS = [
    ("nav_pickup", "Navigate to pickup"),
    ("align_pickup", "Line up with the object"),
    ("pick", "Pick up the object"),
    ("hold_carry", "Stable hold pose (carrying)"),
    ("release_carry", "Release the arms (the hand keeps its grip)"),
    ("nav_dropoff", "Navigate to drop-off"),
    ("align_dropoff", "Line up with the board"),
    ("hold_dropoff", "Stable hold pose (carrying)"),
    ("place", "Place on the 6x6 ArUco board"),
    ("hold_empty", "Stable hold pose"),
    ("release", "Release the arms"),
]


class StepFailed(RuntimeError):
    pass


class DeliveryMission:
    def __init__(self, dash: Any, config: Dict[str, Any], sort: Any = None) -> None:
        self.dash = dash
        self.config = config
        # The delivery's own sort session (Inspire geometry, front approach); standalone it is dash.sort,
        # inside g1_dashboard_v4 the dashboard's /sort keeps its own.
        self.sort = sort if sort is not None else dash.sort
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.thread: Optional[threading.Thread] = None
        self.steps = [{"id": i, "label": l, "status": "pending", "detail": ""} for i, l in STEPS]
        self.log: collections.deque = collections.deque(maxlen=200)
        self.message = "Ready."
        self.object_name = ""

    # -- helpers ------------------------------------------------------------
    def _say(self, line: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        with self.lock:
            self.log.append(f"{stamp} {line}")
            self.message = line

    def _set(self, step_id: str, status: str, detail: str = "") -> None:
        with self.lock:
            for s in self.steps:
                if s["id"] == step_id:
                    s["status"], s["detail"] = status, detail
                    s["t"] = time.time()

    def running(self) -> bool:
        return self.thread is not None and self.thread.is_alive()

    def _sorter(self) -> Any:
        return self.sort.get()

    def _check(self) -> None:
        if self.cancel.is_set():
            raise StepFailed("stopped by the operator")

    def objects(self) -> List[str]:
        sorter = self.sort.sorter
        if sorter is not None:
            with sorter.lock:
                return [o.name for o in sorter.objects]
        import sorting
        return [o.name for o in sorting.DEFAULT_OBJECTS]

    def patterns(self) -> List[str]:
        sorter = self.sort.sorter
        if sorter is not None:
            with sorter.lock:
                return [f"{p.name} ({p.dictionary})" for p in sorter.patterns]
        import sorting
        return [f"{p.name} ({p.dictionary})" for p in sorting.DEFAULT_PATTERNS]

    # -- API ----------------------------------------------------------------
    def status(self) -> Dict[str, Any]:
        sorter = self.sort.sorter
        phase, events = "", []
        if sorter is not None:
            try:
                phase = sorter.headline(sorter.p.diagnostics())
                events = sorter.sm.log.lines(40)
            except Exception:
                pass
        with self.lock:
            return {"running": self.running(), "message": self.message, "object": self.object_name,
                    "steps": [dict(s) for s in self.steps], "log": list(self.log)[-80:], "sorter_phase": phase,
                    "sorter_log": events, "objects": self.objects(), "patterns": self.patterns(),
                    "config": {k: self.config[k] for k in ("step_m", "step_speed_m_s", "drop_zone")},
                    "hand_type": self.dash.settings.get("hand_type"),
                    "inspire_transport": self.dash.settings.get("inspire_transport")}

    def start(self, body: Dict[str, Any]) -> Dict[str, Any]:
        self.dash._require_live()
        if self.running():
            raise ValueError("A delivery is already running")
        conflict = self.dash.arm_conflict("sort")
        if conflict:
            raise ValueError(conflict)
        points = self.dash.slam.load_points()
        missing = [n for n in POINT_NAMES if n not in points]
        if missing:
            raise ValueError(f"Set the {' and '.join(missing)} point(s) first")
        if self.dash.slam.pose() is None:
            raise ValueError("No SLAM pose: start mapping or relocate on a saved map first")
        names = self.objects()
        name = str(body.get("object") or names[0])
        if name not in names:
            raise ValueError(f"Unknown object {name!r}; configured: {', '.join(names)}")
        start_at = str(body.get("start_at") or STEPS[0][0])
        ids = [i for i, _l in STEPS]
        if start_at not in ids:
            raise ValueError(f"unknown step {start_at!r}")
        self.cancel = threading.Event()
        self.object_name = name
        self._pick_yaw = self._place_yaw = 0.0  # planned torso turns come from this run's line-ups only
        with self.lock:
            for s in self.steps:
                s["status"], s["detail"] = ("skipped" if ids.index(s["id"]) < ids.index(start_at) else "pending"), ""
            self.log.clear()
        self.thread = threading.Thread(target=self._run, args=(names.index(name), points, ids.index(start_at)),
                                       name="g1-delivery", daemon=True)
        self.thread.start()
        return {"ok": True, "message": f"Delivery of the {name} started"}

    def _waist_home(self) -> None:
        """Torso back to straight ahead before any walking (locomotion assumes it);
        with an object in the hand the sorter turns back carrying it."""
        self._located = None  # the base or the torso moves: the arm-down detection goes stale
        sorter = self.sort.sorter
        if sorter is None:
            return
        try:
            if not sorter._waist_turned():
                return
        except Exception:
            return
        with sorter.p.lock:
            holding = bool(sorter.p.holding_object)
        self._say("Turning the torso back to straight ahead before walking…")

        def straighten() -> Tuple[bool, str]:
            if holding:  # the object swings with the torso: clear of the table first
                with self._torso_margin(sorter, float(self.config["hold_min_torso_clearance_m"]),
                                        float(self.config["hold_min_wrist_z_m"])):  # may start at the hold pose
                    sorter.chat_move_hand("right", (0.0, 0.0, float(self.config["retract_lift_m"])), "lift before turning")
            if not holding:
                return (True, "torso straight") if sorter._waist_turn(0.0, "waist back to straight ahead") \
                    else (False, "turn refused (see the arm log)")
            # SorterV2._waist_turn insists on the preparation pose; carrying, turn like _turn_back_carrying.
            with sorter.lock:
                sorter.view_epoch += 1
                sorter.view_settle_until = float("inf")
            try:
                r = sorter.p.turn_waist(0.0, sorter.stop_event, "waist back to straight ahead (carrying)")
            finally:
                with sorter.lock:
                    sorter.view_settle_until = time.time() + 1.5
            sorter.pick_record.pop("carry_turn_from", None)
            return r.ok, ("torso straight" if r.ok else r.detail)

        if sorter.run_lock.locked():
            raise StepFailed("the arm is busy; the torso was not turned back, not walking")
        ok, msg = sorter.chat_run("waist back", straighten)
        if not ok or sorter._waist_turned():
            raise StepFailed(f"the torso could not turn back to straight ahead ({msg}); not walking")

    def _pick(self, name: str, obj_index: int) -> str:
        """Grab with the sorter's logic (front approach), a detection that falls back on the
        arm-down one from the line-up, and the torso turned when the grasp is out of reach.
        Retried when the object was not seen; other failures stop the mission."""
        attempts = max(1, int(self.config["pick_attempts"]))
        for attempt in range(1, attempts + 1):
            if getattr(self, "_located", None) is None:
                try:  # arm down, camera view clear: the line-up's measurement (again, if it went stale)
                    self._locate("pick", obj_index)
                except StepFailed as exc:
                    self._say(f"Arm-down detection: {exc}")
            try:
                msg = self._arm(f"grab {name}", lambda s: self._grab(s, obj_index))
                # The lifted grasp pose: the drop planner keeps the hand's orientation, so the
                # arm comes back to this pose (grip orientation, in front) before placing.
                self._carry_q = np.asarray(self._sorter().p.controller.reference(), dtype=np.float64).copy()
                return msg
            except StepFailed as exc:
                if "can't see" not in str(exc) or attempt == attempts or self.cancel.is_set():
                    raise
                self._say(f"Attempt {attempt}/{attempts}: {exc}; looking again")
                self._located = None
                self.cancel.wait(1.0)
        raise StepFailed("not reached")

    def _grab(self, sorter: Any, index: int) -> Tuple[bool, str]:
        """SorterV2.chat_grab with two additions: when the detection at the preparation pose
        (raised Inspire hand partly in the view) fails, the arm-down detection is used if the
        robot and torso have not moved since; an unreachable grasp turns the torso
        (SorterV2._waist_assist, 15 / 25 deg) and plans again."""
        sv2 = importlib.import_module("sorting_v2")
        S, Failure = sv2.S, sv2.Failure
        p = sorter.p
        with sorter.lock:
            objects = list(sorter.objects)
        obj = objects[index]
        with p.lock:
            if p.holding_object:
                return False, "the right hand is already holding something; open it first"
        n = len(objects)
        sorter.attempts, sorter.confirmed, sorter.unconfirmed = [0] * n, [0] * n, [0] * n
        sorter.finished = [i != index for i in range(n)]
        sorter.notes, sorter.blacklist, sorter.waist_tried = [], [], {}
        sorter.current, sorter.pick_record = None, {}
        p.clear_diag()
        sorter.sm.reset()
        sorter._enter(S.PREPARING, f"delivery: grab {obj.name}")
        result = sorter._prepare()
        if not result.ok:
            sorter._recover(S.PREPARING, result)
            return False, f"could not prepare the arm: {result.detail}"
        yaw = 0.0  # the line-up turned the torso already (the only place it turns)
        if abs(yaw) > 0.03 and not sorter._waist_turned():
            # The line-up planned this turn instead of side steps; the sorter's own waist assist
            # still follows if the plan fails.
            if sorter._waist_turn(yaw, f"torso toward the {obj.name}"):
                self._located = None  # the arm-down detection was in the straight frame
                sorter._enter(S.DETECTING, f"torso turned to {math.degrees(yaw):+.0f} deg toward the {obj.name}")
        for _turn in range(len(sorter.cfg.tuning.waist_assist_yaws_deg) + 1):
            if sorter.sm.state != S.DETECTING:  # _waist_assist has already entered it after a turn
                sorter._enter(S.DETECTING)
            found = sorter._detect(objects, any_zone=True)
            located = getattr(self, "_located", None)
            if not found.ok and found.failure != Failure.OPERATOR_STOP and located is not None \
                    and located["obj"] == index and not sorter._waist_turned() and time.time() - located["t"] < 120.0:
                e = located["entry"]
                target = sv2.Target(index, sv2.gp1.copy_detection(e["det"]), located["p_base"].copy(),
                                    float(e["det"].score), located["n"])
                sorter.sm.info(f"detection at the preparation pose failed ({found.detail}); using the arm-down "
                               f"detection ({located['n']} passes) from {time.time() - located['t']:.0f} s ago")
                found = sv2.PhaseResult.success("target found (arm-down detection)", target=target)
            if not found.ok:
                if found.failure == Failure.OPERATOR_STOP:
                    sorter._recover(S.DETECTING, found)
                    return False, "stopped"
                sorter.sm.fail(found)
                sorter._chat_conclude(found.detail)
                return False, f"I can't see the {obj.name}: {found.detail}"
            target = found.data["target"]
            sorter._enter(S.VALIDATING_TARGET, f"{obj.name} at ({target.p_base[0]:+.3f}, {target.p_base[1]:+.3f}, "
                          f"{target.p_base[2]:+.3f}) m")
            planned = sorter._validate(target, obj, pick_only=True)
            if not planned.ok and planned.failure != Failure.OPERATOR_STOP and "_pregrasp_pose" in sorter.__dict__:
                # No front-approach grasp from here: try the sorter's own side approach once.
                front = (sorter.__dict__.pop("_pregrasp_pose"), sorter.__dict__.pop("_slide_away_from_object", None))
                side = sorter._validate(target, obj, pick_only=True)
                if side.ok:
                    sorter.sm.warn(f"front approach not possible here ({planned.detail.split(' (finger directions')[0]}); "
                                   "using the side approach")
                    planned, self._side_pick = side, front
                else:
                    sorter._pregrasp_pose = front[0]
                    if front[1] is not None:
                        sorter._slide_away_from_object = front[1]
            if planned.ok:
                break
            if planned.failure == Failure.OPERATOR_STOP:
                sorter._recover(S.VALIDATING_TARGET, planned)
                return False, "stopped"
            sorter.sm.fail(planned)
            if not sorter._waist_assist(target, obj, planned):  # turns the torso and re-detects, or gives up
                sorter._enter(S.DETECTING, f"target rejected ({planned.failure.value})")
                sorter._chat_conclude(planned.detail)
                return False, f"the {obj.name} is not reachable from here: {planned.detail}"
            self._located = None  # the turned torso sees from another frame
        sorter.current = planned.data["plan"]
        try:
            state, result = sorter._pick_phase(sorter.current, obj)
        finally:
            front = getattr(self, "_side_pick", None)
            if front is not None:  # the front approach again for the next pick (and the place's back-off)
                self._side_pick = None
                sorter._pregrasp_pose = front[0]
                if front[1] is not None:
                    sorter._slide_away_from_object = front[1]
        if not result.ok:
            return sorter._chat_grab_failed(state, result, f"grabbing the {obj.name} failed")
        sorter._enter(S.HOLDING_OBJECT, f"holding {obj.name}")
        turned = math.degrees(float(p.waist_yaw())) if sorter._waist_turned() else 0.0
        return True, f"holding the {obj.name}, lifted {sorter.cfg.tuning.lift_m * 100:.0f} cm" + \
            (f" (torso turned {turned:+.0f}°; releasing the arms straightens it)" if turned else "")

    MANUAL = {
        "retract": "Retract the arm (lift, stable hold pose)",
        "open_hand": "Open the right hand",
        "close_hand": "Close the right hand",
        "release": "Release the arms",
    }

    def manual(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """Operator arm commands outside a mission, through the same validated sorter moves."""
        self.dash._require_live()
        action = str(body.get("action", ""))
        if action not in self.MANUAL:
            raise ValueError(f"action must be one of {', '.join(self.MANUAL)}")
        if self.running():
            raise ValueError("A delivery is running; stop it first")
        sorter = self._sorter()
        if sorter.run_lock.locked():
            raise ValueError("The arm is busy with another command")
        bodies = {"retract": self._retract, "open_hand": lambda s: s.chat_hand("right", "open"),
                  "close_hand": lambda s: s.chat_hand("right", "close"), "release": lambda s: s.chat_release_arms()}
        label = self.MANUAL[action]
        self.cancel = threading.Event()

        def run() -> None:
            self._say(f"{label}…")
            try:
                ok, message = sorter.chat_run(label, lambda: bodies[action](sorter))
            except Exception as exc:
                ok, message = False, f"{type(exc).__name__}: {exc}"
            self._say(f"{label}: {message}" if ok else f"{label} failed: {message}")

        self.thread = threading.Thread(target=run, name=f"g1-delivery-{action}", daemon=True)
        self.thread.start()
        return {"ok": True, "message": f"{label}…"}

    def stop(self) -> Dict[str, Any]:
        self.cancel.set()
        done = []
        for label, fn in (("navigation", lambda: self.dash.slam.action({"action": "cancel"})),
                          ("walking", self.dash.robot.loco_stop),
                          ("arm", lambda: self.sort.sorter and self.sort.sorter._request_stop())):
            try:
                fn()
                done.append(label)
            except Exception as exc:
                done.append(f"{label} failed: {exc}")
        self._say("Stop: " + ", ".join(done) + " (software stop; the arm holds where it is)")
        return {"ok": True, "message": self.message}

    # -- mission ------------------------------------------------------------
    def _run(self, obj_index: int, points: Dict[str, List[float]], first: int) -> None:
        name = self.object_name
        actions: Dict[str, Callable[[], str]] = {
            "nav_pickup": lambda: self._navigate("pickup", points["pickup"]),
            "align_pickup": lambda: self._align("pick", obj_index),
            "pick": lambda: self._pick(name, obj_index),
            # The torso is straightened before every hold pose and before the release: with the
            # arms released the waist command is lost, and re-engaging would resume a stale turn.
            "hold_carry": lambda: self._arm("stable hold (carrying)", self._retract),
            "release_carry": lambda: self._arm("release arms, keep the grip", self._release_keep_grip),
            "hold_dropoff": lambda: self._hold_dropoff(),
            "nav_dropoff": lambda: self._navigate("dropoff", points["dropoff"]),
            "align_dropoff": lambda: self._align("place", int(self.config["drop_zone"])),
            "place": lambda: self._arm("place on the board", lambda s: self._place(s, int(self.config["drop_zone"]))),
            "hold_empty": lambda: self._arm("stable hold (empty)", self._retract),
            "release": lambda: self._arm("release arms", lambda s: s.chat_release_arms()),
        }
        pipeline = None
        try:
            pipeline = self._sorter().p
            pipeline.keep_alive += 1  # perception stays on for the whole mission
        except Exception as exc:
            self._say(f"Cannot start the sort pipeline: {exc}")
            self._set(STEPS[first][0], "failed", str(exc))
            return
        self._say(f"Delivery of the {name}: pickup {self._fmt(points['pickup'])} -> dropoff {self._fmt(points['dropoff'])}")
        try:
            for step_id, label in STEPS[first:]:
                self._check()
                self._set(step_id, "running")
                self._say(f"{label}…")
                try:
                    detail = actions[step_id]()
                except StepFailed as exc:
                    self._set(step_id, "failed", str(exc))
                    self._say(f"{label} failed: {exc}. Mission stopped; the arm holds its pose.")
                    return
                except Exception as exc:
                    self._set(step_id, "failed", f"{type(exc).__name__}: {exc}")
                    self._say(f"{label}: {type(exc).__name__}: {exc}. Mission stopped; the arm holds its pose.")
                    return
                self._set(step_id, "done", detail)
                self._say(f"{label}: {detail}")
            self._say(f"Delivery of the {name} completed.")
        finally:
            try:
                self.dash.robot.loco_stop()
            except Exception:
                pass
            if pipeline is not None:
                pipeline.keep_alive -= 1

    @staticmethod
    def _fmt(p: List[float]) -> str:
        return f"({p[0]:+.2f}, {p[1]:+.2f}, {math.degrees(p[2]):+.0f}°)"

    def _hold_targets(self) -> Dict[str, Any]:
        from g1_agent.manipulation import load_stable_hold
        name = str(self.config.get("hold_pose") or "stable hold").strip().lower()  # ../WBC/saved_ik_pose_cli_v3_poses.json
        return {side: np.asarray(q, dtype=np.float64) for side, q in load_stable_hold(name=name).items()}

    def _joint_pose(self, sorter: Any, targets: Dict[str, Any], label: str, accept_rad: float) -> Tuple[bool, str]:
        """Each arm on its own to its joint target (SorterV2.chat_hold_pose stops at the first
        arm that misses, leaving the other one where it was).  An arm that stops within
        accept_rad of the goal (load and sag hold it a little short; the controller keeps
        commanding the goal) counts as there."""
        import re as _re
        notes = []
        for side, q in targets.items():
            if side == "left":
                # The left arm only moves beside the body here (never over the table); close to the table
                # the check's 12 cm footprint margin counted its hanging wrist as low over the table.
                orig = sorter._chat_table
                sorter._chat_table = lambda wait_s=2.5: None
                try:
                    ok, msg = sorter.chat_hold_pose({side: q}, label)
                finally:
                    sorter._chat_table = orig
            else:
                ok, msg = sorter.chat_hold_pose({side: q}, label)
            if ok:
                continue
            m = _re.search(r"stopped ([0-9.]+) rad from the goal", msg)
            if m and float(m.group(1)) <= accept_rad and not sorter.stop_event.is_set():
                notes.append(f"{side} {float(m.group(1)):.2f} rad short (load / sag)")
                continue
            return False, msg
        return True, f"{' and '.join(targets)} arm(s) at the {label} pose" + (f" ({'; '.join(notes)})" if notes else "")

    def _release_keep_grip(self, sorter: Any) -> Tuple[bool, str]:
        """Arms back to the walking controller while the Inspire keeps its grip: the SLAM
        planner saw the held arm as an obstacle.  SorterV2.chat_release_arms would also
        forget the held object (no place afterwards), so its state is kept here."""
        p = sorter.p
        with p.lock:
            saved = {k: getattr(p, k) for k in ("holding_object", "holding_arm", "lift_arm", "lift_unverified",
                                                 "lift_confirmation_pending")}
        p.controller.stop()
        p.run_release_arms()
        with p.lock:
            for k, v in saved.items():
                setattr(p, k, v)
        self.cancel.wait(1.0)  # the release ramps the arms out over ~3 s inside run_release_arms
        return True, "arms released to the walking controller; the hand keeps holding the object"

    def _hold_dropoff(self) -> str:
        # Keeps the torso as the board line-up turned it (the place works in that frame).
        return self._arm("stable hold (carrying)", self._hold_from_release)

    def _hold_from_release(self, sorter: Any) -> Tuple[bool, str]:
        """At the drop-off table, after the line-up: take the arms back from the walking
        controller into the hold pose (carrying the object).  Both arms go from beside the
        legs to the hold pose beside the body, never over the table, but the table check's
        12 cm footprint margin counts the hanging wrists as low over a table 20 cm away:
        this move is validated without the table (torso, joints, carried object stay)."""
        orig = sorter._chat_table
        sorter._chat_table = lambda wait_s=2.5: None
        try:
            with self._torso_margin(sorter, float(self.config["hold_min_torso_clearance_m"]), float(self.config["hold_min_wrist_z_m"])):
                return self._joint_pose(sorter, self._hold_targets(), "stable hold", float(self.config["hold_accept_rad"]))
        finally:
            sorter._chat_table = orig

    def _hand_path(self, sorter: Any, table: Any, T_goal: Any, label: str) -> Tuple[bool, str]:
        """Straight-line hand path (like the pick's moves), not a joint-space blend: a joint blend
        from the hold pose swung the arm up past the head.  Waypoints every ~3 cm, the hand
        orientation turning gradually to the goal's, each IK-solved (position-only if the blended
        orientation has no solution); the whole path is validated before it is streamed.  A stop
        within carry_accept_rad of the goal counts as there (load and sag; the place phase plans
        from the measured pose)."""
        import re as _re
        gpv2 = importlib.import_module("grasp_pipeline_v2")
        motion = sorter._chat_take_arm("right")
        ctx = sorter._chat_context("right", table, label)
        q = np.asarray(motion.controller.reference(), dtype=np.float64)
        T0 = motion.fk.compute_arm(q)
        n = max(6, int(math.ceil(float(np.linalg.norm(T_goal[:3, 3] - T0[:3, 3])) / 0.03)))
        path = []
        for k in range(1, n + 1):
            T = gpv2.interpolate_pose(T0, T_goal, k / n)
            qk = motion.solve_pose(T, q)
            if qk is None:
                qk, _info = motion.ik_position.solve(T, q_init=q)
            if qk is None:
                return False, f"{label}: no arm solution at {k}/{n} of the way ({T[0, 3]:+.2f}, {T[1, 3]:+.2f}, {T[2, 3]:+.2f}) m"
            path.append(np.asarray(qk, dtype=np.float64))
            q = path[-1]
        accept = float(self.config["carry_accept_rad"])
        r = motion.move_joint_path(path, ctx, label, sorter.stop_event, tolerance_rad=accept)
        if r.ok:
            return True, r.detail
        m = _re.search(r"stopped ([0-9.]+) rad from the goal", r.detail)
        if m and float(m.group(1)) <= accept and not sorter.stop_event.is_set():
            return True, f"{label}: {float(m.group(1)):.2f} rad short (load / sag)"
        found = [v for v in ((r.data or {}).get("violations") or []) if not str(v).startswith("...")]
        return False, (f"{label}: path rejected: {'; '.join(str(v) for v in found[:3])}" if found else r.detail)

    def _carry_pose(self, sorter: Any) -> Tuple[bool, str]:
        """At the drop-off table, from the hold pose to the pick's lifted grasp pose (object in
        front, grip level; the drop poses keep the hand's orientation), re-solved for THIS
        table: the replayed pickup joints put the object at the pickup table's height,
        which at a higher table pressed it onto the surface.  Wrist height: object bottom
        carry_clearance_m above the table; position and orientation as after the pick."""
        carry_q = getattr(self, "_carry_q", None)
        if carry_q is None:
            return False, "no carry pose recorded (the pick ran in another session); start at the pick"
        p = sorter.p
        target_q, note = carry_q, "pickup-table height (no table seen here)"
        table = sorter._chat_table(3.0)
        carried = sorter.pick_record.get("carried")
        if table is not None and carried is not None:
            T = p.fk.compute_arm(np.asarray(carry_q, dtype=np.float64))
            z = table.z_base_m + float(carried.hang_m) + float(self.config["carry_clearance_m"])
            T[2, 3] = max(float(T[2, 3]), z)
            q = p.solve_pose(T, np.asarray(carry_q, dtype=np.float64))
            if q is None:
                return False, (f"no arm solution for the carry pose {T[2, 3] - table.z_base_m:.2f} m above this table; "
                               "the arm holds")
            target_q, note = q, f"object bottom {float(self.config['carry_clearance_m']) * 100:.0f} cm above this table"
        # Leaving the recorded hold pose starts at its torso margin: same relaxation as going there.
        with self._torso_margin(sorter, float(self.config["hold_min_torso_clearance_m"]), float(self.config["hold_min_wrist_z_m"])):
            ok, msg = self._joint_pose(sorter, {"right": target_q}, "carry", float(self.config["carry_accept_rad"]))
        if not ok:
            return False, f"could not bring the object to the carry pose: {msg}"
        return True, f"object in front, grip level, {note}"

    def _retract(self, sorter: Any) -> Tuple[bool, str]:
        """Lift straight up (validated), then both arms (and nothing else) to the
        "stable hold" pose of ../WBC/ik_pose_cli_v3.py (saved_ik_pose_cli_v3_poses.json).
        That pose was recorded on the robot with the wrist 2.5 cm from the torso model,
        under the validator's fixed 3 cm: for this move only, down to
        hold_min_torso_clearance_m is accepted; table, object and joint checks stay."""
        ok, lift_msg = sorter.chat_move_hand("right", (0.0, 0.0, float(self.config["retract_lift_m"])), "lift clear of the table")
        if not ok and sorter.stop_event.is_set():
            return False, lift_msg
        with sorter.p.lock:
            carrying = bool(sorter.p.holding_object)
        with self._torso_margin(sorter, float(self.config["hold_min_torso_clearance_m"]), float(self.config["hold_min_wrist_z_m"])):
            ok, msg = self._joint_pose(sorter, self._hold_targets(), "stable hold", float(self.config["hold_accept_rad"]))
        if ok:
            return True, msg + ("" if carrying is False else " (carrying)")
        if sorter.stop_event.is_set():
            return False, msg
        return False, f"stable hold not reached: {msg}" + ("" if ok else f"; lift: {lift_msg}")

    @staticmethod
    def _torso_margin(sorter: Any, min_clearance: float, min_wrist_z: float) -> Any:
        """Validator wrapper for the recorded hold pose: accepts "too close to torso" (wrist or hand)
        down to min_clearance and "Wrist z below minimum" down to min_wrist_z (the hold pose
        keeps the hands low beside the body); every other check stays."""
        import contextlib
        import re as _re
        # Both torso rules: the workspace check ("Wrist ... (clearance=0.025 m)", 3 cm) and the
        # swept-path check ("hand ... (clearance=0.018m)", 2 cm).
        torso = _re.compile(r"too close to torso \(clearance=(-?[0-9.]+) ?m\)")
        low = _re.compile(r"Wrist z=(-?[0-9.]+) below minimum")

        def keep(reason: str) -> bool:
            m = torso.search(reason)
            if m is not None:
                return float(m.group(1)) < min_clearance
            m = low.search(reason)
            if m is not None:
                return float(m.group(1)) < min_wrist_z
            return True

        @contextlib.contextmanager
        def ctx():
            motions = [sorter.p] + list(getattr(sorter.p, "_other_arms", {}).values())
            for side in ("right", "left"):
                try:
                    motions.append(sorter.p.arm_motion(side))
                except Exception:
                    pass
            saved = []
            for motion in {id(m): m for m in motions}.values():
                val = motion.validator
                orig_q, orig_seg = val.check_q, val.check_segment

                def kept(reasons: List[str]) -> List[str]:
                    out = [r for r in reasons if keep(r)]
                    # The swept-path check lists 5 reasons plus "... N more": with every listed one
                    # accepted, the summary alone must not reject the path (the hidden ones are
                    # further samples of the same torso clearance).
                    if out and all(r.lstrip("[]alpha=0123456789. ").startswith("...") or r.startswith("...") for r in out):
                        return []
                    return out

                val.check_q = lambda *a, _f=orig_q, **k: kept(_f(*a, **k))
                val.check_segment = lambda *a, _f=orig_seg, **k: kept(_f(*a, **k))
                saved.append((val, orig_q, orig_seg))
            try:
                yield
            finally:
                for val, orig_q, orig_seg in saved:
                    val.check_q, val.check_segment = orig_q, orig_seg
        return ctx()

    @staticmethod
    def _pose_error(pose: Optional[List[float]], x: float, y: float, yaw: float) -> Tuple[float, float]:
        if pose is None:
            return float("inf"), float("inf")
        return math.hypot(pose[0] - x, pose[1] - y), abs(math.atan2(math.sin(pose[2] - yaw), math.cos(pose[2] - yaw)))

    def _navigate(self, name: str, point: List[float]) -> str:
        """pose_nav until within nav_tolerance_m / nav_yaw_tolerance_rad; the goal is sent
        again (nav_retries) when the planner reports arrival short of it."""
        slam, robot = self.dash.slam, self.dash.robot
        self._waist_home()
        x, y, yaw = point
        task = {"x": x, "y": y, "yaw": yaw, "name": name}
        tol, ytol = float(self.config["nav_tolerance_m"]), float(self.config["nav_yaw_tolerance_rad"])
        planned = ""
        if getattr(slam, "nav_params", {}).get("use_planner") and hasattr(slam, "_walk_planned"):
            # g1_dashboard_v4's navigation layer: a path planned on the map (every mapped point an
            # obstacle), drawn on the map, walked in short pose_nav steps with re-planning.
            self._say(f"{name}: planning a path on the map…")
            slam._run_tasks([task], self.cancel, tolerance=max(tol, 0.25), timeout=float(self.config["nav_timeout_s"]))
            if self.cancel.is_set():
                raise StepFailed("stopped by the operator")
            state = dict(slam.task_state)
            if state.get("phase") != "done":
                raise StepFailed(f"planned path to {name}: {state.get('message') or state.get('phase')}")
            plan = (slam.nav.get("plan") or {}) if hasattr(slam, "nav") else {}
            planned = (f"planned path {plan['length']:.1f} m in {len(plan.get('waypoints', []))} steps; "
                       if plan.get("length") is not None else "planned path; ")
        deadline = time.time() + float(self.config["nav_timeout_s"])
        tries = 1 + max(0, int(self.config["nav_retries"]))
        dist = turn = float("inf")
        try:
            for attempt in range(1, tries + 1):
                with slam.rpc_lock:
                    result = base._rpc_result("pose_nav", robot.pose_nav(x, y, yaw))
                slam._record(result)
                if not result["ok"]:
                    raise StepFailed(f"pose_nav refused: {result['message']}")
                slam.goal = {"x": x, "y": y, "yaw": yaw}
                sent = time.time()
                while True:
                    if self.cancel.is_set():
                        raise StepFailed("stopped by the operator")
                    if time.time() > deadline:
                        raise StepFailed(f"not at {name} after {self.config['nav_timeout_s']:.0f} s "
                                         f"({dist * 100:.0f} cm, {math.degrees(turn):.0f}° off)")
                    try:
                        notice = robot.get_slam_notice()
                    except Exception:
                        notice = None
                    fresh = bool(notice and notice.get("stamp", 0.0) >= sent)
                    dist, turn = self._pose_error(slam.pose(), x, y, yaw)
                    slam.task_state = {"running": True, "index": 0, "total": 1, "target": task, "elapsed": time.time() - sent,
                                       "phase": "blocked" if fresh and notice.get("obstacle_blocked") else "moving"}
                    if dist <= tol and turn <= ytol:
                        break
                    if fresh and notice.get("is_arrived") is True and time.time() - sent > 1.0:
                        break  # the planner says done; checked below
                    self.cancel.wait(0.2)
                self.cancel.wait(float(self.config["settle_s"]))
                dist, turn = self._pose_error(slam.pose(), x, y, yaw)
                if dist <= tol and turn <= ytol:
                    break
                if attempt < tries:
                    self._say(f"{name}: stopped {dist * 100:.0f} cm / {math.degrees(turn):.0f}° off; sending the goal again")
        finally:
            slam.task_state = {"running": False, "phase": "done", "message": f"at {name}"}
            slam.goal = None
        self._heading = yaw  # the line-up keeps this heading (side steps turn the robot a little)
        if dist <= tol and turn <= ytol:
            note = ""
        elif not self.config.get("board_align_walk" if name == "dropoff" else "object_align_walk", False):
            note = " — outside the tolerance; the robot does not step there, the torso turn covers a few degrees"
        else:
            note = " — outside the tolerance; the line-up step corrects the rest"
        return f"{planned}arrived at {name} ({dist * 100:.0f} cm, {math.degrees(turn):.0f}° off){note}"

    # -- line up with the object / board -------------------------------------------
    def _locate(self, kind: str, index: int, timeout_s: Optional[float] = None) -> Tuple[float, float]:
        """Base-frame xy of the object (pick) or of the board centre (place), from
        several fresh perception passes with the arm out of the view."""
        sorter = self._sorter()
        if timeout_s is None:  # a local vision model takes ~5 s per frame
            timeout_s = max(15.0, float(sorter.cfg.tuning.detection_timeout_s) + 5.0)
        p = sorter.p
        points: List[Any] = []
        entries: List[Any] = []
        weak = 0.0  # best score of the object below min_detection_score
        last_ts, deadline = 0.0, time.time() + timeout_s
        while len(points) < 6 and time.time() < deadline:
            self._check()
            sorter.touch()  # detection and the ArUco tracker run only while the sorter is in use
            if kind == "pick":
                snap = sorter._scene_snapshot()
                if snap["detection_ts"] <= last_ts:
                    time.sleep(0.1)
                    continue
                last_ts = snap["detection_ts"]
                for e in sorter._classify(snap):
                    if e["obj"] == index and float(e["det"].score) < sorter.cfg.tuning.min_detection_score:
                        weak = max(weak, float(e["det"].score))
                    if e["obj"] == index and np.all(np.isfinite(e["p_base"])) and \
                            float(e["det"].score) >= sorter.cfg.tuning.min_detection_score:
                        points.append(np.asarray(e["p_base"][:2], dtype=float))
                        entries.append(e)
                        break
            else:
                T = sorter._pattern_T_camera(index, require_current_epoch=True)
                if T is not None:
                    with sorter.lock:
                        pattern = sorter.patterns[index]
                    with p.lock:
                        cam = dict(p.camera_extrinsic)
                    centre, _normal = sorter._pattern_drop_geometry(pattern, T, cam)
                    points.append(np.asarray(centre[:2], dtype=float))
                time.sleep(0.25)
        if len(points) < 2:
            what = "the object" if kind == "pick" else "the board"
            raise StepFailed(f"{what} was seen {len(points)} time(s) in {timeout_s:.0f} s; check the camera view"
                             + (f" (seen with score up to {weak:.2f}, below the minimum "
                                f"{sorter.cfg.tuning.min_detection_score:.2f})" if weak else ""))
        pts = np.array(points)
        # Largest group of detections within 8 cm of each other (depth jitter on a thin object).
        groups = [np.linalg.norm(pts - pt, axis=1) <= 0.08 for pt in pts]
        best = max(groups, key=lambda g: int(g.sum()))
        if int(best.sum()) < 2:
            raise StepFailed(f"detections disagree by more than 8 cm ({len(pts)} seen)")
        xy = pts[best].mean(axis=0)
        if kind == "pick":
            members = [e for e, keep in zip(entries, best) if keep]
            e = max(members, key=lambda m: float(m["det"].score))
            p_base = np.array([xy[0], xy[1], float(np.median([m["p_base"][2] for m in members]))])
            self._located = {"t": time.time(), "obj": index, "entry": e, "p_base": p_base, "n": int(best.sum())}
        return float(xy[0]), float(xy[1])

    def _spot(self, kind: str, near_xy: Tuple[float, float]) -> Tuple[Tuple[float, float], str]:
        """Where the object (pick) or board centre (place) should be in the base
        frame: the reach map cell deepest inside the reachable area, among the
        deep ones the nearest to where it is now; a configured spot wins."""
        self._reach_cells = None
        key = "grasp_spot_xy" if kind == "pick" else "board_spot_xy"
        if self.config.get(key):
            x, y = self.config[key]
            return (float(x), float(y)), "configured spot"
        fallback = (0.33, -0.20) if kind == "place" else ((0.44, -0.15) if self.config.get("approach", "front") == "front"
                                                           else (0.32, -0.22))  # from the Inspire reach map
        sorter = self._sorter()
        table = sorter._chat_table(3.0)
        if table is None:
            return fallback, "default spot (no table plane for the reach map)"
        reach = sorter.reach
        reach.ensure(table.z_base_m)
        if reach.state == "computing":
            self._nearby_reach_map(reach, table.z_base_m)
        deadline, said = time.time() + float(self.config["reach_wait_s"]), False
        while reach.state == "computing" and time.time() < deadline:
            if not said:
                self._say("Reach map for this table height is being computed in the background (cached afterwards)…")
                said = True
            self._check()
            time.sleep(1.0)
        layer = "pick" if kind == "pick" else "place"
        spec, grids, how_map = reach.spec, reach.grids, "reach map"
        if reach.state != "ready" or spec is None:
            nearby = getattr(reach, "_nearby", None)
            if nearby is None:
                return fallback, f"default spot (reach map {reach.state})"
            spec, grids = nearby
            how_map = f"reach map of a {abs(spec.table_z - table.z_base_m) * 100:.0f} cm different table height"
        ok = grids[layer]["status"] == 0
        if not ok.any():
            return fallback, (f"default spot (the reach map for table z={reach.spec.table_z:+.2f} m has no reachable cell: "
                              "the table plane was probably measured wrong)")
        depth = np.zeros(ok.shape, dtype=int)
        cur = ok.copy()
        while cur.any():  # cells per erosion round = distance (in cells) to the unreachable area
            depth += cur
            nxt = cur.copy()
            nxt[1:, :] &= cur[:-1, :]
            nxt[:-1, :] &= cur[1:, :]
            nxt[:, 1:] &= cur[:, :-1]
            nxt[:, :-1] &= cur[:, 1:]
            nxt[0, :] = nxt[-1, :] = nxt[:, 0] = nxt[:, -1] = False
            cur = nxt
        xs, ys = spec.xs(), spec.ys()
        if kind == "pick" and self.config.get("approach", "front") == "front":
            # The front approach needs room between the robot and the object: keep it out in the band.
            lo, hi = self.config["front_object_x_m"]
            # ... and right of centre: the right hand's front pre-grasp clears the torso only there.
            band = ((xs >= float(lo)) & (xs <= float(hi)))[:, None] & \
                (ys <= float(self.config["front_object_max_y_m"]))[None, :] & np.ones_like(depth, dtype=bool)
            if (ok & band).any():
                depth = np.where(band, depth, 0)
        self._reach_cells = (xs, ys, ok, depth, how_map, spec.step)
        good = np.argwhere(depth >= max(1, int(round(0.6 * depth.max()))))
        i, j = min(good, key=lambda ij: math.hypot(xs[ij[0]] - near_xy[0], ys[ij[1]] - near_xy[1]))
        return (float(xs[i]), float(ys[j])), f"{how_map} ({depth[i, j] * spec.step * 100:.0f} cm inside the reachable area)"

    def _sim_shift(self, dx: float, dy: float) -> None:
        """Off-robot: the robot walking (dx forward, dy left) moves the simulated table scene the other way."""
        sim = getattr(self.sort, "sim", None)
        if not self.dash.off_robot or sim is None:
            return
        _robot, scene = sim
        for obj in scene.objects:
            if not obj.attached:  # a held object walks with the robot
                obj.xy = obj.xy - np.array([dx, dy])
        scene.spots = [sp - np.array([dx, dy, 0.0]) for sp in scene.spots]
        t = scene.table
        scene.table = dataclasses.replace(t, x_range_m=(t.x_range_m[0] - dx, t.x_range_m[1] - dx),
                                          y_range_m=(t.y_range_m[0] - dy, t.y_range_m[1] - dy))

    def _face(self) -> str:
        """Turn on the spot to the heading of the last navigation goal (SLAM yaw)."""
        yaw = getattr(self, "_heading", None)
        if yaw is None:
            return ""
        err = 0.0
        for _ in range(3):
            pose = self.dash.slam.pose()
            if pose is None:
                return " (no SLAM pose for the heading)"
            err = math.atan2(math.sin(yaw - pose[2]), math.cos(yaw - pose[2]))
            if abs(err) <= float(self.config["heading_tolerance_rad"]):
                break
            rate = 0.3
            self.dash.robot.loco_move(0.0, 0.0, math.copysign(rate, err), duration_s=abs(err) / rate)
            self.cancel.wait(0.6)
        return f" (heading {math.degrees(err):+.0f}° off)"

    @staticmethod
    def _nearby_reach_map(reach: Any, table_z: float) -> None:
        """While this table height's map computes, use a cached one from a table within 5 cm
        (the reach changes slowly with the table height); the new one replaces it when ready."""
        import dataclasses as dc
        if reach.spec is None:
            return
        for dz in (0.01, -0.01, 0.02, -0.02, 0.03, -0.03, 0.04, -0.04, 0.05, -0.05):
            spec = dc.replace(reach.spec, table_z=round(float(table_z) + dz, 2))
            if reach._cache_path(spec).exists():
                try:
                    data = np.load(reach._cache_path(spec))
                    grids = {layer: {k: data[f"{layer}_{k}"] for k in ("status", "residual", "limits", "standoff")}
                             for layer in ("pick", "place")}
                except Exception:
                    continue
                reach._nearby = (spec, grids)
                return

    def _walk(self, dx: float, dy: float) -> None:
        """Body-frame walk: forward dx, then sideways dy (left positive), heading held."""
        self._waist_home()
        v = max(0.05, float(self.config["align_speed_m_s"]))
        if abs(dx) >= 0.01:
            self.dash.robot.loco_move(math.copysign(v, dx), 0.0, 0.0, duration_s=abs(dx) / v)
            self._sim_shift(dx, 0.0)
            self.cancel.wait(0.6)
        if abs(dy) >= 0.01:
            vy = max(0.05, float(self.config["align_lateral_speed_m_s"]))  # slow side steps barely move the G1
            self.dash.robot.loco_move(0.0, math.copysign(vy, dy), 0.0, duration_s=abs(dy) / vy)
            self._sim_shift(0.0, dy)
            self.cancel.wait(0.6)
        self._face()

    def _align(self, kind: str, index: int) -> str:
        self._align_index = index
        return self._align_inner(kind, index)

    def _align_inner(self, kind: str, index: int) -> str:
        """Walk until the object / board centre is at the arm's best reach (the sorting
        approach then runs from a good stance: it assumes a table in front of the robot)."""
        if not self.config.get("align", True):
            return "skipped (align is off)"
        tol, limit = float(self.config["align_tolerance_m"]), float(self.config["align_max_m"])
        self._waist_home()
        board_still = not self.config.get("board_align_walk" if kind == "place" else "object_align_walk", False)
        # Face the point's heading first (a few degrees move the target centimetres); at the board
        # the robot does not step at all, so not even a turn on the spot.
        heading = "" if board_still else self._face()
        if heading:
            self._say("Line-up: facing the point's heading" + heading)
        where = self._locate(kind, index)
        self._last_where = where
        spot, how = self._spot(kind, where)
        if board_still:
            return self._align_waist(kind, where, spot, how)
        moved, at_gap, advance = 0.0, False, 0.0
        gap = float(self.config["table_min_gap_m"])
        # The table edge, measured now while it is in view: close up it drops out of the camera's
        # view (the nearest visible table point lies further out) and the feet walked into the desk.
        table0 = self._sorter()._chat_table(2.0)
        edge0 = float(table0.x_range_m[0]) if table0 is not None else None
        turned = 0.0  # base rotation so far (the edge was measured before it)
        rs, a_s = math.hypot(*spot), math.atan2(spot[1], spot[0])
        cells = getattr(self, "_reach_cells", None)
        if edge0 is not None and cells is not None:
            # Walking stops `gap` before the table edge: the target cannot come closer than this.
            r_need = math.hypot(*where) - max(0.0, edge0 - gap)
            if r_need > rs + tol:
                xs, ys, ok, depth, how_map, step = cells
                R = np.hypot(xs[:, None], ys[None, :])
                margin_cells = max(2, int(round(0.05 / step)))  # >= 5 cm inside the reachable area
                solid = ok & (depth >= margin_cells)
                band = solid & (R >= r_need) & (R <= r_need + 0.06)
                if band.any():
                    # The arm reaches further at some angles (the shoulder is beside the waist):
                    # the cell at that distance with the most margin, at whatever angle the turn gives.
                    i, j = max(np.argwhere(band), key=lambda ij: (depth[ij[0], ij[1]],
                                                                  -abs(math.atan2(ys[ij[1]], xs[ij[0]]) - a_s)))
                    spot = (float(xs[i]), float(ys[j]))
                    rs, a_s = math.hypot(*spot), math.atan2(spot[1], spot[0])
                    how = f"{how_map}, as far out as the table gap allows ({depth[i, j] * step * 100:.0f} cm inside)"
                else:
                    r_max = float(R[solid].max()) if solid.any() else 0.0
                    what = "board" if kind == "place" else "object"
                    raise StepFailed(f"the {what} would still be {r_need:.2f} m away when the robot stops "
                                     f"{gap * 100:.0f} cm before the table edge, the arm reaches {r_max:.2f} m (with 5 cm "
                                     f"margin) at this "
                                     f"table height: move the {what} {max(0.01, r_need - r_max) * 100:.0f} cm closer to "
                                     "the table edge")
        turn_max = math.radians(float(self.config["align_turn_max_deg"]))
        ang_tol = math.radians(float(self.config["align_angle_tolerance_deg"]))
        radius_done = False
        for rnd in range(1, int(self.config["align_rounds"]) + 1):
            # Face the target, walk straight at it (only its distance changes), then turn on the spot
            # to put it at the spot's angle (only its angle changes).  Side steps barely move the G1.
            rb, ab = math.hypot(*where), math.atan2(where[1], where[0])
            d_ang = math.atan2(math.sin(ab - a_s), math.cos(ab - a_s))
            d_rad = rb - rs
            radius_ok = radius_done or abs(d_rad) <= tol
            if radius_ok and abs(d_ang) <= ang_tol:
                return self._aligned(kind, 0.0, f"at ({where[0]:+.2f}, {where[1]:+.2f}) m, {abs(d_rad) * 100:.0f} cm / "
                                                f"{math.degrees(abs(d_ang)):.0f}° from the {how}"
                                                + (f", {gap * 100:.0f} cm from the table edge" if at_gap else "")
                                                + f"; turned {math.degrees(turned):+.0f}°, walked {moved * 100:.0f} cm")
            if not radius_ok and abs(ab) > ang_tol:
                dth, why = max(-turn_max, min(turn_max, ab)), "to face it"
            elif not radius_ok:
                f = d_rad
                if edge0 is not None and f > 0.0:
                    # Room to the edge measured at the start, along the turned heading (dead reckoning).
                    room = (edge0 - gap - advance) / max(0.3, math.cos(turned))
                    if f > room:
                        f, at_gap = max(0.0, room), True
                if abs(f) < 0.01:
                    radius_done = True  # at the table gap: as close as it gets
                    continue
                if moved + abs(f) > limit:
                    raise StepFailed(f"it is {abs(d_rad) * 100:.0f} cm from the spot ({how}); set the point closer "
                                     f"(at most {limit * 100:.0f} cm of line-up walking)")
                self._say(f"Line-up {rnd}: at ({where[0]:+.2f}, {where[1]:+.2f}) m, spot ({spot[0]:+.2f}, {spot[1]:+.2f}) m: "
                          f"walking {f * 100:+.0f} cm straight at it" + (f" (stopping {gap * 100:.0f} cm from the table edge)"
                                                                         if at_gap else ""))
                self._walk(f, 0.0)
                moved += abs(f)
                advance += f * math.cos(turned)
                radius_done = radius_done or at_gap
                self.cancel.wait(0.8)
                where = self._locate(kind, index)
                self._last_where = where
                continue
            else:
                dth, why = max(-turn_max, min(turn_max, d_ang)), "to bring it to the spot's angle"
            self._say(f"Line-up {rnd}: at ({where[0]:+.2f}, {where[1]:+.2f}) m, spot ({spot[0]:+.2f}, {spot[1]:+.2f}) m: "
                      f"turning {math.degrees(dth):+.0f}° on the spot {why}")
            self._turn(dth)
            turned += dth
            self.cancel.wait(0.8)
            where = self._locate(kind, index)
            self._last_where = where
        # Whatever angle is left goes to the torso at the grasp / place.
        rb, ab = math.hypot(*where), math.atan2(where[1], where[0])
        d_ang = math.atan2(math.sin(ab - a_s), math.cos(ab - a_s))
        yaw_max = math.radians(float(self.config["board_waist_max_deg" if kind == "place" else "pick_waist_max_deg"]))
        yaw = max(-yaw_max, min(yaw_max, d_ang)) if abs(d_ang) > ang_tol else 0.0
        return self._aligned(kind, yaw, f"at ({where[0]:+.2f}, {where[1]:+.2f}) m, {abs(rb - rs) * 100:.0f} cm / "
                                        f"{math.degrees(abs(d_ang)):.0f}° from the {how}"
                             + (f", {gap * 100:.0f} cm from the table edge" if at_gap else " after the line-up rounds")
                             + f"; turned {math.degrees(turned):+.0f}°, walked {moved * 100:.0f} cm")

    def _turn(self, angle: float) -> None:
        """Turn on the spot by `angle` (rad, left positive), closed loop on the SLAM yaw; the new
        heading is what the following walks keep."""
        self._waist_home()
        pose = self.dash.slam.pose()
        if pose is None:
            rate = 0.3
            self.dash.robot.loco_move(0.0, 0.0, math.copysign(rate, angle), duration_s=abs(angle) / rate)
            self._sim_turn(angle)
            self.cancel.wait(0.6)
            return
        self._heading = math.atan2(math.sin(pose[2] + angle), math.cos(pose[2] + angle))
        if self.dash.off_robot:
            self._sim_turn(angle)
        self._face()

    def _sim_turn(self, angle: float) -> None:
        """Off-robot: turning the robot by `angle` rotates the simulated table scene the other way."""
        sim = getattr(self.sort, "sim", None)
        if not self.dash.off_robot or sim is None:
            return
        _robot, scene = sim
        c, s_ = math.cos(-angle), math.sin(-angle)
        R = np.array([[c, -s_], [s_, c]])
        for obj in scene.objects:
            if not obj.attached:
                obj.xy = R @ obj.xy
        scene.spots = [np.array([*(R @ sp[:2]), sp[2]]) for sp in scene.spots]

    def _align_waist(self, kind: str, where: Tuple[float, float], spot: Tuple[float, float], how: str) -> str:
        """After the navigation the robot does not step: the torso turn alone (applied when grasping /
        placing) brings the object / board toward the arm.  The yaw puts it at the reach spot's
        angle (+/- *_waist_max_deg); _aligned then checks the reach from the turned torso."""
        yaw_max = math.radians(float(self.config["board_waist_max_deg" if kind == "place" else "pick_waist_max_deg"]))
        a_s = math.atan2(spot[1], spot[0])
        d_ang = math.atan2(where[1], where[0]) - a_s
        d_ang = math.atan2(math.sin(d_ang), math.cos(d_ang))
        yaw = max(-yaw_max, min(yaw_max, d_ang))
        rb, rs = math.hypot(*where), math.hypot(*spot)
        if kind == "place":
            self._spot_xy = spot
            return self._align_board_by_reach(where, yaw, yaw_max, rb, rs, how)
        if kind == "pick":
            # Waist only: turn the torso (up to pick_waist_max_deg) toward the middle of the area where the
            # front approach works best; no position is rejected for being outside it (the reach check
            # in _aligned and the grasp planner decide; the pick falls back to the side approach).
            lo, hi = (float(v) for v in self.config["front_object_x_m"])
            y_lo, y_hi = float(self.config["front_object_min_y_m"]), float(self.config["front_object_max_y_m"])
            centre = math.atan2((y_lo + y_hi) / 2.0, (lo + hi) / 2.0)
            a_o = math.atan2(where[1], where[0])
            d_ang = math.atan2(math.sin(a_o - centre), math.cos(a_o - centre))
            yaw = max(-yaw_max, min(yaw_max, d_ang))
            xt, yt = rb * math.cos(a_o - yaw), rb * math.sin(a_o - yaw)
            text = f"object at ({where[0]:+.2f}, {where[1]:+.2f}) m; no stepping"
            beyond = math.degrees(abs(d_ang) - yaw_max)
            if beyond > 5.0:
                side = "left" if d_ang > 0 else "right"
                raise StepFailed(f"{text}; it needs a {math.degrees(abs(d_ang)):.0f}° torso turn, {beyond:.0f}° more than "
                                 f"the torso's {math.degrees(yaw_max):.0f}°: set the pickup point's heading about "
                                 f"{beyond + 5:.0f}° further to the {side}")
            if not (lo - 0.02 <= xt <= hi + 0.02 and y_lo - 0.03 <= yt <= y_hi + 0.03):
                text += (f"; from the turned torso at ({xt:+.2f}, {yt:+.2f}) m, outside the front approach's best area "
                         f"({lo:.2f}-{hi:.2f} m ahead, {-y_hi * 100:.0f}-{-y_lo * 100:.0f} cm right): the grasp planner decides")
            return self._aligned(kind, yaw, text)
        what = "board" if kind == "place" else "object"
        text = (f"{what} at ({where[0]:+.2f}, {where[1]:+.2f}) m, {rb:.2f} m away (the {how} is at {rs:.2f} m); no stepping")
        beyond = math.degrees(abs(d_ang) - yaw_max)
        if beyond > 5.0:
            point = "drop-off" if kind == "place" else "pickup"
            side = "left" if d_ang > 0 else "right"
            raise StepFailed(f"{text}; it needs a {math.degrees(abs(d_ang)):.0f}° torso turn, {beyond:.0f}° more than "
                             f"the torso's {math.degrees(yaw_max):.0f}°: set the {point} point's heading about "
                             f"{beyond + 5:.0f}° further to the {side} (toward the {what})")
        if beyond > 0.0:
            text += f"; {beyond:.0f}° beyond the torso's {math.degrees(yaw_max):.0f}° turn"
        return self._aligned(kind, yaw, text)

    def _best_board_turn(self, where: Tuple[float, float], yaw_aligned: float, yaw_max: float) -> Optional[Tuple[float, float, Any]]:
        """(shortfall m, yaw, reach info) of the best torso turn for the board centre, or None."""
        reach = self._sorter().reach
        best = None
        for yaw in sorted(set([yaw_aligned] + list(np.linspace(-yaw_max, yaw_max, 21)))):
            c, s_ = math.cos(-yaw), math.sin(-yaw)
            bx, by = c * where[0] - s_ * where[1], s_ * where[0] + c * where[1]
            info = reach.lookup("place", bx, by)
            if info is None:
                continue
            short = 0.0 if info["status"] == 0 else float(info.get("residual_m") or 1.0)
            if best is None or (short, abs(yaw - yaw_aligned)) < (best[0], abs(best[1] - yaw_aligned)):
                best = (short, float(yaw), info)
        return best

    def _align_board_by_reach(self, where: Tuple[float, float], yaw_aligned: float, yaw_max: float, rb: float,
                              rs: float, how: str) -> str:
        """The torso turn for the board, chosen by reach: turning swings the right shoulder (it is
        beside the waist), so for a board far ahead some turns reach further than the angle-aligned
        one (reach map, place layer, board centre from the turned torso).  If even the best turn
        leaves the centre out of reach, a short pose_nav goal on the map brings the robot closer
        (the robot's own navigation, no stepping commands; never closer than table_min_gap_m to the
        table edge measured before), then the board is measured again."""
        reach = self._sorter().reach
        if reach.state != "ready":
            self._last_where = None  # no reach map yet: the place step decides
            text = f"board at ({where[0]:+.2f}, {where[1]:+.2f}) m; no stepping"
            return self._aligned("place", yaw_aligned, text + f"; reach map {reach.state}")
        gap = float(self.config["table_min_gap_m"])
        table0 = self._sorter()._chat_table(2.0)
        edge0 = float(table0.x_range_m[0]) if table0 is not None else None
        moved = 0.0
        for rnd in range(int(self.config["reach_nav_rounds"]) + 1):
            rb = math.hypot(*where)
            d_ang = math.atan2(math.sin(math.atan2(where[1], where[0]) - math.atan2(*reversed(self._spot_xy))),
                               math.cos(math.atan2(where[1], where[0]) - math.atan2(*reversed(self._spot_xy))))
            yaw_aligned = max(-yaw_max, min(yaw_max, d_ang))
            best = self._best_board_turn(where, yaw_aligned, yaw_max)
            text = (f"board at ({where[0]:+.2f}, {where[1]:+.2f}) m, {rb:.2f} m away; no stepping"
                    + (f"; navigated {moved * 100:.0f} cm closer" if moved else ""))
            if best is None:
                self._last_where = None
                return self._aligned("place", yaw_aligned, text)
            short, yaw, info = best
            if short <= 0.0:
                self._last_where = None
                return self._aligned("place", yaw, text)
            room = None if edge0 is None else edge0 - moved - gap
            step = short + 0.03
            if rnd < int(self.config["reach_nav_rounds"]) and (room is None or room >= 0.03):
                step = step if room is None else min(step, room)
                self._say(f"Board centre {short * 100:.0f} cm beyond reach with the best torso turn: navigating "
                          f"{step * 100:.0f} cm closer on the map")
                self._nav_forward(step)
                moved += step
                where = self._locate("place", int(self.config["drop_zone"]))
                continue
            slack = float(self.config["board_reach_slack_m"])
            if short > slack:
                raise StepFailed(f"{text}; even with the best torso turn ({math.degrees(yaw):+.0f}°) the board centre is "
                                 f"{short * 100:.0f} cm beyond the arm's reach ({info['text']})"
                                 + (f", and the robot is at the {gap * 100:.0f} cm table gap" if room is not None and room < 0.03 else "")
                                 + f": move the board about {(short - slack) * 100 + 3:.0f} cm toward the table edge")
            self._last_where = None
            return self._aligned("place", yaw, text + f"; centre {short * 100:.0f} cm beyond reach, the drop planner "
                                                      "uses the board's nearer part")
        self._last_where = None
        return self._aligned("place", yaw_aligned, f"board at ({where[0]:+.2f}, {where[1]:+.2f}) m")

    def _nav_forward(self, distance: float) -> None:
        """A short pose_nav goal on the map, `distance` straight ahead of the current pose (same
        heading): the robot's own navigation moves it, no stepping commands."""
        slam, robot = self.dash.slam, self.dash.robot
        pose = slam.pose()
        if pose is None:
            raise StepFailed("no SLAM pose for the short navigation toward the board")
        x, y, yaw = pose
        gx, gy = x + distance * math.cos(yaw), y + distance * math.sin(yaw)
        with slam.rpc_lock:
            result = base._rpc_result("pose_nav", robot.pose_nav(gx, gy, yaw))
        if not result["ok"]:
            raise StepFailed(f"pose_nav toward the board refused: {result['message']}")
        if self.dash.off_robot:
            self._sim_shift(distance, 0.0)  # the simulated table scene moves with the robot
        deadline, sent = time.time() + 20.0, time.time()
        while time.time() < deadline:
            self._check()
            p = slam.pose()
            if p is not None and math.hypot(p[0] - gx, p[1] - gy) <= 0.03:
                break
            try:
                notice = robot.get_slam_notice()
            except Exception:
                notice = None
            if notice and notice.get("stamp", 0.0) >= sent and notice.get("is_arrived") is True and time.time() - sent > 1.0:
                break
            self.cancel.wait(0.2)
        self.cancel.wait(float(self.config["settle_s"]))

    def _aligned(self, kind: str, yaw: float, text: str) -> str:
        """Remember the torso turn the line-up planned for (applied by the grasp / place); for the
        board, stop here (before any arm motion) when the reach map says it is out of reach."""
        reach = self._sorter().reach
        where = getattr(self, "_last_where", None)
        if where is not None and reach.state == "ready":
            c, s_ = math.cos(-yaw), math.sin(-yaw)  # as seen from the turned torso
            bx, by = c * where[0] - s_ * where[1], s_ * where[0] + c * where[1]
            info = reach.lookup("place" if kind == "place" else "pick", bx, by)
            if info is not None and info["status"] != 0:
                what, point = ("board centre", "drop-off") if kind == "place" else ("object", "pickup")
                raise StepFailed(f"{text}; the {what} would be at ({bx:+.2f}, {by:+.2f}) m from the turned torso: "
                                 f"{info['text']}. Move it (or set the {point} point) so it lies in front of the "
                                 "robot's right arm, within about 45 cm")
        if kind == "place":
            self._place_yaw = yaw
        else:
            self._pick_yaw = yaw
        turned = self._turn_torso(yaw)  # the only place the torso turns
        if turned and kind == "pick":
            try:  # the arm-down detection again, from the turned torso (the grasp falls back on it)
                self._locate("pick", int(getattr(self, "_align_index", 0)))
            except StepFailed:
                self._located = None
        verb = "placing" if kind == "place" else "grasping"
        return text + (f"; torso turned {math.degrees(yaw):+.0f}° for {verb}" if abs(yaw) > 0.03 else "")

    def _turn_torso(self, yaw: float) -> bool:
        """Both arms under the arm controller holding their current pose (the waist is commanded with
        the arms), then the torso to `yaw`; the grasp / place keep it.  Releasing the arms later hands
        the waist back to the walking controller (straight)."""
        sorter = self._sorter()
        p = sorter.p
        try:
            current = float(p.waist_yaw())
        except Exception:
            current = 0.0
        if abs(yaw) <= 0.03 and abs(current) <= 0.03 and not p.controller.running:
            return False  # nothing to turn, and no reason to take the arms

        def body() -> Tuple[bool, str]:
            for side in ("right", "left"):
                sorter._chat_take_arm(side)  # holds the arm where it is
            with sorter.lock:
                sorter.view_epoch += 1
                sorter.view_settle_until = float("inf")
            try:
                r = p.turn_waist(yaw, sorter.stop_event, "torso turn for the line-up")
            finally:
                with sorter.lock:
                    sorter.view_settle_until = time.time() + 1.5
            return r.ok, r.detail

        self._fresh_controller(sorter)
        ok, msg = sorter.chat_run("torso turn", body)
        if not ok:
            raise StepFailed(f"the torso could not turn to {math.degrees(yaw):+.0f}°: {msg}")
        self.cancel.wait(1.5)  # the camera turned with the torso: let the views settle
        return True

    @staticmethod
    def _fresh_controller(sorter: Any) -> None:
        """ArmController.start keeps the last waist command; after a release that resumed an old turn
        when the arms were taken back.  A stopped controller starts without one (the walking
        controller keeps the waist until a line-up turns it)."""
        c = sorter.p.controller
        if not c.running:
            with c._lock:
                c._waist_cmd = None
                c._waist_target = None

    def _step(self, direction: int) -> str:
        step, speed = float(self.config["step_m"]), max(0.05, float(self.config["step_speed_m_s"]))
        self._check()
        self._waist_home()
        self.dash.robot.loco_move(direction * speed, 0.0, 0.0, duration_s=step / speed)
        self._sim_shift(direction * step, 0.0)
        self.cancel.wait(0.8)  # let the gait settle before the arm or the planner act
        return f"{'forward' if direction > 0 else 'backward'} {step * 100:.0f} cm"

    def _arm(self, label: str, body: Callable[[Any], Tuple[bool, str]]) -> str:
        self._check()
        sorter = self._sorter()
        self._fresh_controller(sorter)
        ok, message = sorter.chat_run(label, lambda: body(sorter))
        if not ok:
            raise StepFailed(message)
        return message

    def _adopt_held(self, sorter: Any) -> Tuple[bool, str]:
        """An object already in the Inspire hand without a grasp record (the app was restarted while
        holding it): rebuild what placing needs - the held state, the object in the hand (palm offset
        ahead of the wrist, hang below it, radius) and a minimal grasp plan - from the hand's angles."""
        import inspire_grip as ig
        sv2 = importlib.import_module("sorting_v2")
        gpv2 = importlib.import_module("grasp_pipeline_v2")
        p, grip = sorter.p, sorter.p.grip
        snap = grip.snapshot() if hasattr(grip, "snapshot") else None
        if snap is None or "q" not in snap:
            return False, "not holding the picked object (no hand state to check the hand)"
        t = getattr(grip, "t", ig.InspireGripTuning())
        blocked = [j for j in (*ig.FINGERS, ig.THUMB_BEND) if snap["q"][j] - ig.CLOSED[j] >= t.block_min_angle]
        if self.dash.off_robot:  # the simulated hand is a Dex3: its angles are not Inspire counts
            blocked = list(ig.FINGERS)
        if len(blocked) < t.min_blocked:
            return False, ("the hand does not hold an object (fewer than "
                           f"{t.min_blocked} fingers stopped short of closed: angles {[int(v) for v in snap['q']]})")
        with sorter.lock:
            names = [o.name for o in sorter.objects]
        index = names.index(self.object_name) if self.object_name in names else 0
        h = sorter.cfg.hand
        offset = np.array([float(h.palm_offset_m), float(self.config["grasp_palm_lateral_m"]), 0.0])
        hang, radius = float(self.config["adopt_hang_m"]), float(self.config["adopt_radius_m"])
        T_hand = p.measured_hand_T()
        p_obj = T_hand[:3, :3] @ offset + T_hand[:3, 3]
        target = sv2.Target(index, None, p_obj, 1.0, 0)
        sorter.current = sv2.GraspPlan(target=target, T_object=np.eye(4), T_grasp=T_hand.copy(), T_pre=T_hand.copy(),
                                       T_clear=T_hand.copy(), objects=[], table=sorter._chat_table(2.0),
                                       carried_radius_m=radius, data={})
        sorter.pick_record = {"carried": gpv2.CarriedObject(offset, hang, radius), "adopted": True}
        with p.lock:
            p.held_object = {"offset_hand": offset, "hang_m": hang}
            p.holding_object, p.holding_arm = True, "right"
        # The retention check (object slipping) works from the blocked fingers, as after a grasp.
        grip.last_grip = gpv2.GripResult("kinematic", True, blocked=[ig.INSPIRE_JOINT_NAMES[j] for j in blocked],
                                         detail="adopted: object already in the hand")
        grip._blocked = list(blocked)
        grip._blocked_q = {j: snap["q"][j] for j in blocked}
        grip._holding = True
        sorter.sm.reset()
        with sorter.sm._lock:  # no lift in this session: VERIFYING_LIFT -> HOLDING_OBJECT cannot be replayed
            sorter.sm.state = sv2.S.HOLDING_OBJECT
        sorter.sm.info(f"adopted the {names[index] if names else 'object'} already in the hand "
                       f"(blocked: {', '.join(ig.INSPIRE_JOINT_NAMES[j] for j in blocked)})")
        self._say(f"The {names[index] if names else 'object'} is already in the hand: adopted it for placing "
                  "(no grasp record from this session)")
        return True, "adopted"

    def _place(self, sorter: Any, zone: int) -> Tuple[bool, str]:
        """SorterV2.chat_place on the drop-off table, but a failure holds the arm
        (the sorter's recovery would carry the object back to the pick pose,
        which is on another table now)."""
        S = importlib.import_module("sorting_v2").S  # the sorter's own module
        p = sorter.p
        with p.lock:
            holding = p.holding_object
        plan = sorter.current
        if not holding or plan is None or "carried" not in sorter.pick_record or sorter.sm.state != S.HOLDING_OBJECT:
            # No grasp from this session (the app was restarted with the object in the hand): adopt it.
            ok, why = self._adopt_held(sorter)
            if not ok:
                return False, why
            plan = sorter.current
        with sorter.lock:
            if not 0 <= zone < len(sorter.patterns):
                return False, f"drop zone {zone} is not configured"
            pattern = sorter.patterns[zone]
            obj = dataclasses.replace(sorter.objects[plan.target.obj_index], zone=zone)
        yaw = 0.0  # the board line-up turned the torso already (the only place it turns)
        if abs(yaw) > 0.03:  # the board line-up left the sideways part to the torso
            with sorter.lock:
                sorter.view_epoch += 1
                sorter.view_settle_until = float("inf")
            try:
                r = p.turn_waist(yaw, sorter.stop_event, "torso toward the board (carrying)")
            finally:
                with sorter.lock:
                    sorter.view_settle_until = time.time() + 1.5
            if not r.ok:
                return False, f"the torso could not turn toward the board: {r.detail}"
            time.sleep(1.5)  # board, table and obstacles below are measured from the turned torso
        deadline = time.time() + 6.0
        while sorter._pattern_T_camera(zone, require_current_epoch=True) is None and time.time() < deadline:
            if sorter.stop_event.is_set():
                return False, "stopped"
            sorter.touch()
            time.sleep(0.1)
        if sorter._pattern_T_camera(zone, require_current_epoch=True) is None:
            return False, f"{pattern.name} is not in view; the object stays in the hand"
        table = sorter._chat_table(4.0)
        if table is None:
            return False, "no table seen at the drop-off; the object stays in the hand"
        # Every table object is an obstacle except the one in the hand (seen by the camera too).
        T_hand = p.measured_hand_T()
        carried_at = np.eye(4)
        carried_at[:3, 3] = T_hand[:3, :3] @ np.asarray(sorter.pick_record["carried"].offset_hand) + T_hand[:3, 3]
        try:
            objects = p.obstacle_objects(carried_at, time.time() - 0.5)
        except Exception:
            objects = []
        sorter.current = plan = dataclasses.replace(plan, table=table, objects=objects)
        # Plan like the pick: first WHERE the object goes (drop point on the board for the grip
        # orientation of the pick, reach checked from a forward arm, not from the hold pose by the
        # hip), then lift out of the hold pose and go straight above that drop point; the sorter's
        # place phase lowers, releases and rises from there.
        carried = sorter.pick_record["carried"]
        carry_q = getattr(self, "_carry_q", None)
        seed = np.asarray(carry_q if carry_q is not None else p.controller.reference(), dtype=np.float64)
        R_grip = p.fk.compute_arm(seed)[:3, :3]
        # Fingers pointing from the shoulder at the board: with the pick's finger direction the wrist
        # (14 cm behind the object) ended 49.5 cm from the shoulder for a far board, beyond the arm.
        # The hand turns about the vertical only (the object stays upright).
        try:
            sv2 = importlib.import_module("sorting_v2")
            import grasp_pipeline as gp1
            T_pat = sorter._pattern_T_camera(zone, require_current_epoch=True)
            if T_pat is not None:
                with p.lock:
                    cam = dict(p.camera_extrinsic)
                centre, _normal = sorter._pattern_drop_geometry(pattern, T_pat, cam)
                sh = np.asarray(sv2.SHOULDER_IN_BASE["right"], dtype=np.float64)
                want = math.atan2(float(centre[1] - sh[1]), float(centre[0] - sh[0]))
                R0 = gp1.level_rotation(R_grip)
                off = np.asarray(carried.offset_hand, dtype=np.float64)
                now = math.atan2(float(R0[1, 0]), float(R0[0, 0])) + math.atan2(float(off[1]), float(off[0]))
                d = math.atan2(math.sin(want - now), math.cos(want - now))
                Rz = np.array([[math.cos(d), -math.sin(d), 0.0], [math.sin(d), math.cos(d), 0.0], [0.0, 0.0, 1.0]])
                R_grip = Rz @ R0
                sorter.sm.info(f"drop grip turned {math.degrees(d):+.0f} deg about the vertical: fingers from the "
                               "shoulder toward the board")
        except Exception as exc:  # keep the pick's orientation
            sorter.sm.warn(f"drop grip orientation unchanged ({type(exc).__name__}: {exc})")
        base_residual = p.reach_residual_m
        # Several IK seeds, as the reach map uses: from the carry pose alone the solver did not
        # converge for drop points at the far edge of the reach ("reach map: reachable", no drop point).
        import grasp_pipeline as gp1
        seeds = [seed] + [np.asarray(q, dtype=np.float64) for _n, q in gp1.extend_arm_forward_joint_waypoints("right")]
        p.reach_residual_m = lambda point, q_seed, _f=base_residual: min(_f(point, sd) for sd in seeds)  # planning only
        try:
            pre, detail = sorter._drop_pose_for(obj, R_grip, carried)
        finally:
            del p.reach_residual_m
        if pre is None:
            return False, (f"{detail}; the object stays in the hand. Move {pattern.name} closer to the table edge "
                           "(the robot keeps its feet off the table)")
        T_above = pre[0].copy()
        T_above[2, 3] = max(float(T_above[2, 3]), table.z_base_m + float(carried.hang_m) + float(self.config["carry_clearance_m"]))
        q_above = next((q for q in (p.solve_pose(T_above, sd) for sd in seeds) if q is not None), None)
        if q_above is None:
            return False, f"no arm solution above the drop point ({detail}); the object stays in the hand"
        margin = (float(self.config["hold_min_torso_clearance_m"]), float(self.config["hold_min_wrist_z_m"]))
        with self._torso_margin(sorter, *margin):  # straight from the hold pose (no lift toward the head)
            ok, msg = self._hand_path(sorter, table, T_above, "to above the drop point")
        if not ok:
            return False, f"could not bring the object above the drop point: {msg}; the arm holds"
        sorter.sm.info(f"above the drop point at ({T_above[0, 3]:+.2f}, {T_above[1, 3]:+.2f}, {T_above[2, 3]:+.2f}) m: {detail}")
        # Obstacles again now the arm is out of the way (at the hold pose the camera saw the hand and the
        # held object in front of the body); anything at the hand or the held object is not an obstacle.
        T_hand = p.measured_hand_T()
        held_xy = (T_hand[:3, :3] @ np.asarray(carried.offset_hand) + T_hand[:3, 3])[:2]
        carried_at = np.eye(4)
        carried_at[:3, 3] = T_hand[:3, :3] @ np.asarray(carried.offset_hand) + T_hand[:3, 3]
        try:
            fresh = p.obstacle_objects(carried_at, time.time() - 0.3)
        except Exception:
            fresh = []
        keep = [o for o in fresh if float(np.linalg.norm(o.center_xy - held_xy)) > o.radius_m + carried.radius_m + 0.06
                and float(np.linalg.norm(o.center_xy - T_hand[:2, 3])) > o.radius_m + 0.10]
        sorter.current = plan = dataclasses.replace(plan, objects=keep, table=sorter._chat_table(2.0) or plan.table)
        drop, detail = sorter._drop_pose_for(obj, p.measured_hand_T()[:3, :3], sorter.pick_record["carried"])
        if drop is None:
            return False, f"{detail}; the object stays in the hand"
        if not sorter._acquire_arm():
            return False, "the arm controller is busy"
        p.v2_active = True
        p.ensure_arm_authority(duration_s=0.5)
        p.controller.start()
        state, result = sorter._place_phase(plan, obj)
        if not result.ok:
            sorter._hold_error(f"placing on {pattern.name} failed: {result.detail}")
            return False, f"placing on {pattern.name} failed: {result.detail}; the arm holds its pose"
        sorter.current = None
        sorter._chat_conclude(f"{obj.name} placed on {pattern.name}: {result.detail}")
        return True, f"the {obj.name} is on {pattern.name}" + ("" if result.detail == "confirmed" else
                                                               f" (camera: {result.detail})")

    # -- points ---------------------------------------------------------------
    def set_point(self, body: Dict[str, Any]) -> Dict[str, Any]:
        self.dash._require_live()
        name = str(body.get("name", ""))
        if name not in POINT_NAMES:
            raise ValueError("name must be pickup or dropoff")
        slam = self.dash.slam
        if body.get("mode") == "current":
            return slam.action({"action": "add_point", "name": name})
        x, y, yaw = float(body["x"]), float(body["y"]), float(body.get("yaw", 0.0))
        with slam.lock:
            try:
                raw = json.loads(slam.points_path.read_text())
            except (OSError, json.JSONDecodeError):
                raw = {}
            raw = raw if isinstance(raw, dict) else {}
            raw[name] = [x, y, yaw]
            slam.points_path.write_text(json.dumps(raw, indent=2))
        return {"ok": True, "message": f"{name} set to {self._fmt([x, y, yaw])}"}

    def goto(self, body: Dict[str, Any]) -> Dict[str, Any]:
        self.dash._require_live()
        if self.running():
            raise ValueError("A delivery is running")
        return self.dash.slam.action({"action": "goto_point", "name": str(body.get("name"))})


def install_routes(mission: DeliveryMission) -> None:
    base.ROUTES.update({
        ("GET", "/api/delivery"): lambda d, q, b: mission.status(),
        ("POST", "/api/delivery/start"): lambda d, q, b: mission.start(b),
        ("POST", "/api/delivery/stop"): lambda d, q, b: mission.stop(),
        ("POST", "/api/delivery/point"): lambda d, q, b: mission.set_point(b),
        ("POST", "/api/delivery/goto"): lambda d, q, b: mission.goto(b),
        ("POST", "/api/delivery/manual"): lambda d, q, b: mission.manual(b),
        ("GET", "/api/delivery/vision"): lambda d, q, b: mission.sort.vision_status(),
        ("POST", "/api/delivery/vision"): lambda d, q, b: mission.sort.set_vision(b),
    })


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G1 Delivery</title>
<style>
:root{--bg:#0f1720;--panel:#17212c;--line:#263445;--text:#e6edf3;--muted:#8b9bb0;--accent:#38bdf8;--ok:#34d399;--warn:#fbbf24;--err:#f87171;--pick:#f59e0b;--drop:#a78bfa}
@media (prefers-color-scheme: light){:root:not([data-theme="dark"]){--bg:#f4f6f9;--panel:#fff;--line:#d9e0e8;--text:#17212c;--muted:#5b6b7f;--accent:#0284c7}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:14px/1.4 system-ui,sans-serif}
header{display:flex;align-items:center;gap:12px;padding:10px 16px;border-bottom:1px solid var(--line);flex-wrap:wrap}
header h1{font-size:17px;margin:0}header .grow{flex:1}a{color:var(--accent)}
main{display:grid;grid-template-columns:minmax(0,1.4fr) minmax(0,1fr);gap:12px;padding:12px 16px}
@media (max-width:900px){main{grid-template-columns:minmax(0,1fr)}}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px;min-width:0}
.panel h2{font-size:14px;margin:0 0 8px;text-transform:uppercase;letter-spacing:.04em;color:var(--muted)}
.row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin:6px 0}
button{background:transparent;color:var(--text);border:1px solid var(--line);border-radius:7px;padding:6px 10px;font:inherit;cursor:pointer}
button:hover{border-color:var(--accent)}button.primary{background:var(--accent);color:#04121c;border-color:var(--accent);font-weight:600}
button.danger{border-color:var(--err);color:var(--err)}button.stop{background:var(--err);color:#fff;border-color:var(--err);font-weight:700}
button.on{outline:2px solid var(--accent)}button:disabled{opacity:.45;cursor:default}
select,input{background:var(--bg);color:var(--text);border:1px solid var(--line);border-radius:7px;padding:5px 7px;font:inherit}
canvas{width:100%;height:420px;background:var(--bg);border:1px solid var(--line);border-radius:8px;display:block;touch-action:none}
img.cam{width:100%;border-radius:8px;border:1px solid var(--line);background:#000;min-height:120px;display:block}
.muted{color:var(--muted)}.small{font-size:12px}.mono{font-family:ui-monospace,monospace}
ol.steps{margin:0;padding-left:22px}ol.steps li{margin:3px 0}
.st{display:inline-block;min-width:62px;font-size:11px;padding:1px 6px;border-radius:9px;margin-right:6px;text-align:center;border:1px solid var(--line)}
.st.running{color:var(--accent);border-color:var(--accent)}.st.done{color:var(--ok);border-color:var(--ok)}.st.failed{color:var(--err);border-color:var(--err)}.st.skipped{opacity:.5}
pre.log{max-height:200px;overflow:auto;background:var(--bg);border:1px solid var(--line);border-radius:8px;padding:8px;margin:6px 0 0;font-size:12px;white-space:pre-wrap}
.kv{display:grid;grid-template-columns:max-content 1fr;gap:2px 10px;font-size:13px}
#login{position:fixed;inset:0;background:var(--bg);display:flex;align-items:center;justify-content:center;z-index:9}
#login form{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:20px;display:grid;gap:8px;width:min(320px,90vw)}
.hidden{display:none!important}#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:8px 14px;z-index:10}
</style></head><body>
<div id="login"><form id="login-form"><b>G1 Delivery</b><input id="lu" placeholder="user" value="admin" autocomplete="username">
<input id="lp" type="password" placeholder="password" autocomplete="current-password"><button class="primary">Log in</button><span class="small muted" id="lmsg"></span>
<span class="small muted">The password is G1_DASHBOARD_PASSWORD from the app's environment; without it, the app prints a generated one at startup ("Dashboard login: admin / …").</span></form></div>
<header><h1>G1 Delivery</h1><span class="small muted" id="hdr"></span><span class="grow"></span>
<a href="/dashboard" target="_blank" class="small">Full dashboard</a><button class="stop" id="stop">Stop</button></header>
<main>
<section class="panel"><h2>Map</h2>
 <div class="row"><select id="slam-type"><option value="indoor">indoor</option><option value="outdoor">outdoor</option></select>
  <button data-slam="start_mapping">Start mapping</button><button data-slam="save_map">Save map</button>
  <button data-slam="relocate">Relocate on saved map</button><button class="danger" data-slam="close_slam">Close SLAM</button></div>
 <canvas id="map"></canvas>
 <div class="small muted" id="map-hint">Drag to pan, wheel to zoom. To place a point: choose "on map", then press where it goes and drag toward the table.</div>
 <div class="row" style="margin-top:8px"><b style="color:var(--pick)">Pickup</b>
  <button data-point="pickup" data-mode="current">At robot pose</button><button data-point="pickup" data-mode="map">On map</button><button data-goto="pickup">Go there</button>
  <span class="small mono" id="pt-pickup">not set</span></div>
 <div class="row"><b style="color:var(--drop)">Drop-off</b>
  <button data-point="dropoff" data-mode="current">At robot pose</button><button data-point="dropoff" data-mode="map">On map</button><button data-goto="dropoff">Go there</button>
  <span class="small mono" id="pt-dropoff">not set</span></div>
 <div class="kv small" id="slam-kv" style="margin-top:6px"></div>
</section>
<section class="panel"><h2>Delivery</h2>
 <div class="row"><label>Object <select id="obj"></select></label><label>Start at <select id="start-at"></select></label></div>
 <div class="row"><button class="primary" id="go">Start delivery</button><span class="small muted" id="cfg"></span></div>
 <div class="row"><label>Vision <select id="vision"></select></label><span class="small muted" id="vision-status"></span></div>
 <div class="row"><span class="small muted">Arm:</span><button data-manual="retract">Retract arm</button><button data-manual="open_hand">Open hand</button>
  <button data-manual="close_hand">Close hand</button><button class="danger" data-manual="release">Release arms</button></div>
 <ol class="steps" id="steps"></ol>
 <div class="small" id="phase" style="margin-top:6px"></div>
 <pre class="log" id="log"></pre>
 <h2 style="margin-top:12px">Camera</h2>
 <div class="row"><button class="on" data-cam="rgb">Camera</button><button data-cam="sort">Detections</button></div>
 <img class="cam" id="cam" alt="robot camera">
 <p class="small muted">Checklist: the robot stands in walk mode, the map is relocated, both points face their table at about one step away, the 6x6 board (Spot A) lies on the drop-off table, and the e-stop is at hand. Stop is a software stop, not an e-stop.</p>
</section>
</main><div id="toast" class="hidden"></div>
<script>
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
let TOKEN=null;try{TOKEN=sessionStorage.getItem('g1-delivery-token')||(JSON.parse(sessionStorage.getItem('g1.dashboard.session'))||{}).token||null;}catch(e){}
function toast(m,err){const t=$('#toast');t.textContent=m;t.style.borderColor=err?'var(--err)':'var(--line)';t.classList.remove('hidden');clearTimeout(toast.t);toast.t=setTimeout(()=>t.classList.add('hidden'),4000);}
async function api(path,body){const o={headers:{'Content-Type':'application/json'}};if(TOKEN)o.headers.Authorization='Bearer '+TOKEN;
  if(body!==undefined){o.method='POST';o.body=JSON.stringify(body);}const r=await fetch(path,o);
  if(r.status===401&&path!=='/api/login'){TOKEN=null;$('#login').classList.remove('hidden');throw new Error('Please log in.');}
  if(path==='/api/slam/cloud')return r.arrayBuffer();const j=await r.json().catch(()=>({}));if(!r.ok)throw new Error(j.error||r.statusText);return j;}
const authUrl=p=>p+(p.includes('?')?'&':'?')+'t='+encodeURIComponent(TOKEN||'')+'&_='+Date.now();
$('#login-form').onsubmit=async e=>{e.preventDefault();try{const j=await api('/api/login',{user:$('#lu').value,password:$('#lp').value});
  TOKEN=j.token;try{sessionStorage.setItem('g1-delivery-token',TOKEN);sessionStorage.setItem('g1.dashboard.session',JSON.stringify({token:TOKEN,user:j.user}));}catch(e){}$('#login').classList.add('hidden');start();}catch(err){$('#lmsg').textContent=err.message;}};

/* ---- map ---- */
const cv=$('#map'),ctx=cv.getContext('2d');let MAP={pts:new Int16Array(0),nmap:0,nlive:0},SLAM={},VIEW={cx:0,cy:0,scale:40,fit:true},PLACE=null,drag=null;
function css(n){return getComputedStyle(document.documentElement).getPropertyValue(n).trim();}
function toScreen(x,y){return[cv.width/2+(-(y-VIEW.cy))*VIEW.scale,cv.height/2-(x-VIEW.cx)*VIEW.scale];}   // robot x up, y left
function toWorld(sx,sy){return[VIEW.cx+(cv.height/2-sy)/VIEW.scale,VIEW.cy-(sx-cv.width/2)/VIEW.scale];}
function fitView(){const xs=[],ys=[];for(let i=0;i<MAP.nmap;i+=7){xs.push(MAP.pts[i*3]/100);ys.push(MAP.pts[i*3+1]/100);}
  const P=SLAM.points||{};for(const k in P){xs.push(P[k][0]);ys.push(P[k][1]);}if(SLAM.pose){xs.push(SLAM.pose[0]);ys.push(SLAM.pose[1]);}
  if(!xs.length)return;const minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys);
  VIEW.cx=(minx+maxx)/2;VIEW.cy=(miny+maxy)/2;VIEW.scale=Math.max(5,Math.min(200,0.9*Math.min(cv.height/Math.max(1,maxx-minx),cv.width/Math.max(1,maxy-miny))));}
function arrow(x,y,yaw,color,label,r){const[sx,sy]=toScreen(x,y);const a=-yaw-Math.PI/2;ctx.fillStyle=color;ctx.strokeStyle=color;ctx.beginPath();ctx.arc(sx,sy,r,0,7);ctx.fill();
  ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(sx,sy);ctx.lineTo(sx+Math.cos(a)*r*3,sy+Math.sin(a)*r*3);ctx.stroke();
  if(label){ctx.font='12px system-ui';ctx.fillText(label,sx+r+4,sy-r-2);}}
function draw(){const dpr=window.devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;if(cv.width!==w*dpr){cv.width=w*dpr;cv.height=h*dpr;}
  ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,cv.width,cv.height);if(VIEW.fit)fitView();
  ctx.fillStyle=css('--muted');const n=MAP.nmap+MAP.nlive;for(let i=0;i<n;i++){if(i===MAP.nmap)ctx.fillStyle=css('--accent');
    const[sx,sy]=toScreen(MAP.pts[i*3]/100,MAP.pts[i*3+1]/100);ctx.fillRect(sx,sy,2,2);}
  const P=SLAM.points||{};for(const k in P){const c=k==='pickup'?css('--pick'):k==='dropoff'?css('--drop'):css('--muted');arrow(P[k][0],P[k][1],P[k][2],c,k,6);}
  const plan=SLAM.nav&&SLAM.nav.plan;if(plan&&plan.path&&plan.path.length>1){ctx.strokeStyle=css('--warn');ctx.lineWidth=3;ctx.setLineDash([8,6]);ctx.beginPath();
    plan.path.forEach(([px,py],i)=>{const[a,b]=toScreen(px,py);if(i)ctx.lineTo(a,b);else ctx.moveTo(a,b);});ctx.stroke();ctx.setLineDash([]);
    ctx.fillStyle=css('--warn');for(const w of plan.waypoints||[]){const[a,b]=toScreen(w.x,w.y);ctx.fillRect(a-3,b-3,6,6);}}
  if(SLAM.goal)arrow(SLAM.goal.x,SLAM.goal.y,SLAM.goal.yaw,css('--warn'),'goal',4);
  if(SLAM.pose)arrow(SLAM.pose[0],SLAM.pose[1],SLAM.pose[2],css('--ok'),'robot',7);
  if(drag&&drag.place){const[a,b]=toScreen(drag.x,drag.y);ctx.strokeStyle=css('--warn');ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(drag.sx,drag.sy);ctx.stroke();}}
function evXY(e){const r=cv.getBoundingClientRect(),d=window.devicePixelRatio||1;return[(e.clientX-r.left)*d,(e.clientY-r.top)*d];}
cv.onpointerdown=e=>{const[sx,sy]=evXY(e);const[x,y]=toWorld(sx,sy);drag={sx,sy,x,y,place:!!PLACE,cx:VIEW.cx,cy:VIEW.cy,ox:sx,oy:sy};cv.setPointerCapture(e.pointerId);};
cv.onpointermove=e=>{if(!drag)return;const[sx,sy]=evXY(e);if(drag.place){drag.sx=sx;drag.sy=sy;draw();return;}
  VIEW.fit=false;VIEW.cx=drag.cx+(sy-drag.oy)/VIEW.scale;VIEW.cy=drag.cy+(sx-drag.ox)/VIEW.scale;draw();};
cv.onpointerup=async e=>{if(!drag)return;const d=drag;drag=null;if(!d.place)return;const[sx,sy]=evXY(e);const[x2,y2]=toWorld(sx,sy);
  const yaw=Math.hypot(x2-d.x,y2-d.y)>0.05?Math.atan2(y2-d.y,x2-d.x):(SLAM.pose?SLAM.pose[2]:0);const name=PLACE;PLACE=null;syncPlace();
  try{toast((await api('/api/delivery/point',{name,mode:'map',x:d.x,y:d.y,yaw})).message);pollSlam();}catch(err){toast(err.message,1);}};
cv.onwheel=e=>{e.preventDefault();VIEW.fit=false;VIEW.scale*=e.deltaY<0?1.15:1/1.15;draw();};
cv.ondblclick=()=>{VIEW.fit=true;draw();};
function syncPlace(){$$('[data-point][data-mode="map"]').forEach(b=>b.classList.toggle('on',b.dataset.point===PLACE));$('#map-hint').textContent=PLACE?`Press where the ${PLACE} point goes and drag toward the table it faces.`:'Drag to pan, wheel to zoom, double-click to fit. To place a point: choose "on map", then press where it goes and drag toward the table.';}
$$('[data-point]').forEach(b=>b.onclick=async()=>{if(b.dataset.mode==='map'){PLACE=PLACE===b.dataset.point?null:b.dataset.point;syncPlace();return;}
  try{toast((await api('/api/delivery/point',{name:b.dataset.point,mode:'current'})).message);pollSlam();}catch(e){toast(e.message,1);}});
$$('[data-goto]').forEach(b=>b.onclick=async()=>{try{toast((await api('/api/delivery/goto',{name:b.dataset.goto})).message);}catch(e){toast(e.message,1);}});
$$('[data-slam]').forEach(b=>b.onclick=async()=>{const a=b.dataset.slam;if(a==='close_slam'&&!confirm('Close SLAM? Unsaved mapping is lost.'))return;
  try{const j=await api('/api/slam/action',{action:a,slam_type:$('#slam-type').value});toast(j.message||a,!j.ok);}catch(e){toast(e.message,1);}});
async function pollSlam(){try{SLAM=await api('/api/slam');const P=SLAM.points||{},f=p=>p?`(${p[0].toFixed(2)}, ${p[1].toFixed(2)}, ${(p[2]*180/Math.PI).toFixed(0)}°)`:'not set';
  $('#pt-pickup').textContent=f(P.pickup);$('#pt-dropoff').textContent=f(P.dropoff);const ts=SLAM.task_state||{};
  $('#slam-kv').innerHTML='';for(const[k,v]of[['pose',SLAM.pose?f(SLAM.pose):'none'],['mapping',SLAM.mapping?'yes':'no'],['relocated',SLAM.relocated?'yes':'no'],['map file',SLAM.map_path||'—'],
    ['navigation',ts.running?`${ts.phase} ${(ts.elapsed||0).toFixed(0)} s`:(ts.message||'idle')],
    ['path planner',SLAM.nav?`${SLAM.nav.status||'idle'}${SLAM.nav.message?' · '+SLAM.nav.message:''}`:'—'],['last action',(SLAM.last_action||{}).message||'']]){const a=document.createElement('span');a.className='muted';a.textContent=k;const b=document.createElement('span');b.className='mono';b.textContent=v;$('#slam-kv').append(a,b);}
  $('#hdr').textContent=SLAM.pose?`pose ${f(SLAM.pose)}`:'no SLAM pose';draw();}catch(e){}}
async function pollCloud(){try{const buf=await api('/api/slam/cloud');const dv=new DataView(buf);const nmap=dv.getUint32(0,true),nlive=dv.getUint32(4,true);
  MAP={pts:new Int16Array(buf,20,(nmap+nlive)*3),nmap,nlive};draw();}catch(e){}}

/* ---- delivery ---- */
let DEL={},stepsFilled=false;
async function pollDelivery(){try{DEL=await api('/api/delivery');
  const sel=$('#obj');if(sel.options.length!==DEL.objects.length){const keep=sel.value;sel.innerHTML='';DEL.objects.forEach(o=>sel.add(new Option(o,o)));if(DEL.objects.includes(keep))sel.value=keep;}
  if(!stepsFilled){DEL.steps.forEach(s=>$('#start-at').add(new Option(s.label,s.id)));stepsFilled=true;}
  const ol=$('#steps');ol.innerHTML='';for(const s of DEL.steps){const li=document.createElement('li');const st=document.createElement('span');st.className='st '+s.status;st.textContent=s.status;
    li.append(st,s.label);if(s.detail){const d=document.createElement('div');d.className='small muted';d.textContent=s.detail;li.append(d);}ol.append(li);}
  $('#go').disabled=DEL.running;$$('[data-manual]').forEach(b=>b.disabled=DEL.running);$('#phase').textContent=DEL.sorter_phase?('Arm: '+DEL.sorter_phase):'';
  $('#cfg').textContent=`step ${(DEL.config.step_m*100).toFixed(0)} cm · drop on ${DEL.patterns[DEL.config.drop_zone]||'?'} · hand ${DEL.hand_type}${DEL.hand_type==='inspire'?' / '+DEL.inspire_transport:''}`;
  const log=$('#log'),stick=log.scrollTop+log.clientHeight>=log.scrollHeight-4;log.textContent=DEL.log.join('\n')+(DEL.sorter_log.length?'\n— arm —\n'+DEL.sorter_log.slice(-15).join('\n'):'');if(stick)log.scrollTop=log.scrollHeight;}catch(e){}}
$('#go').onclick=async()=>{if(DEL.hand_type!=='inspire'&&!confirm('The dashboard setting "Hands built in" is not inspire. Start anyway?'))return;
  if(!confirm(`Deliver the ${$('#obj').value}? The robot walks and moves its right arm. Keep the e-stop at hand.`))return;
  try{toast((await api('/api/delivery/start',{object:$('#obj').value,start_at:$('#start-at').value})).message);}catch(e){toast(e.message,1);}};
const MANUAL_ASK={retract:'Lift the hand 10 cm, then both arms to the stable hold pose? Step back from the table first.',open_hand:'Open the right hand? Anything it holds will drop.',
  close_hand:'Close the right hand (empty fist)?',release:'Release the arms? They return to the walking controller; anything in the hand stays gripped.'};
$$('[data-manual]').forEach(b=>b.onclick=async()=>{if(!confirm(MANUAL_ASK[b.dataset.manual]))return;
  try{toast((await api('/api/delivery/manual',{action:b.dataset.manual})).message);}catch(e){toast(e.message,1);}});
async function loadVision(){try{const v=await api('/api/delivery/vision');const sel=$('#vision'),cur=v.backend+'|'+(v.model||'');
  const opts=[];for(const b of ['ollama','openai','yolo'])for(const m of (v.options[b]||[]))opts.push([b+'|'+m,`${b}: ${m}`]);
  if(!opts.some(o=>o[0]===cur))opts.unshift([cur,`${v.backend}: ${v.model||'default'} (not available)`]);
  const sig=opts.map(o=>o[0]).join();if(sel.dataset.sig!==sig){sel.innerHTML='';opts.forEach(([val,txt])=>sel.add(new Option(txt,val)));sel.dataset.sig=sig;}
  if(document.activeElement!==sel)sel.value=cur;$('#vision-status').textContent=(v.error?('⚠ '+v.error):v.status)+(v.simulated?' (sim: not used)':'');}catch(e){}}
$('#vision').onchange=async e=>{const[backend,model]=e.target.value.split('|');$('#vision-status').textContent='switching…';
  try{toast((await api('/api/delivery/vision',{backend,model})).message);}catch(err){toast(err.message,1);}loadVision();};
$('#stop').onclick=async()=>{try{toast((await api('/api/delivery/stop',{})).message);}catch(e){toast(e.message,1);}};

/* ---- camera ---- */
let CAM='rgb';function cam(){$('#cam').src=authUrl(CAM==='rgb'?'/stream/rgb':'/stream/sort');}
$$('[data-cam]').forEach(b=>b.onclick=()=>{CAM=b.dataset.cam;$$('[data-cam]').forEach(x=>x.classList.toggle('on',x===b));cam();});

let started=false;function start(){if(started)return;started=true;cam();pollSlam();pollCloud();pollDelivery();loadVision();setInterval(loadVision,5000);
  setInterval(pollSlam,700);setInterval(pollCloud,1500);setInterval(pollDelivery,800);window.addEventListener('resize',draw);}
(async()=>{if(!TOKEN)return;try{await api('/api/session');$('#login').classList.add('hidden');start();}catch(e){}})();
</script></body></html>
"""


def _dashboard_active() -> bool:
    try:
        return subprocess.run(["systemctl", "is-active", "--quiet", "g1-dashboard-v3"], timeout=3).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def _install(config: Dict[str, Any]) -> None:
    v4._install()                                   # V4 page, routes, login and the path-planning SLAM view
    v3.HandlerV3.pages["/dashboard"] = base.PAGE    # the full dashboard on the same server
    base.PAGE = PAGE


def attach(dash: Any, args: Any) -> "DeliveryMission":
    """The delivery mission inside another dashboard (g1_dashboard_v4's /usecases/delivery): its own sort
    session, built when the delivery is first used; the /api/delivery routes on the dashboard's server."""
    config = load_config()
    if dash.off_robot:
        v2._ensure_stub_hand_constants()  # the sort modules import Dex3 constants from the stub sdk_wrapper
    mission = DeliveryMission(dash, config, DeliverySortSession(dash, args, config))
    install_routes(mission)
    return mission


def main() -> int:
    os.environ.setdefault("G1_DASHBOARD_PORT", "8770")
    args = base.parse_args()
    config = load_config()
    _install(config)
    if args.off_robot:
        temp = Path(v3.tempfile.gettempdir())
        sim_settings = temp / "g1_dashboard_off_robot_settings.json"
        if not sim_settings.exists() and base.g1_cli.SETTINGS_PATH.exists():
            v3.shutil.copyfile(base.g1_cli.SETTINGS_PATH, sim_settings)
        base.g1_cli.SETTINGS_PATH = sim_settings
        v2._ensure_stub_hand_constants()  # the sort modules import Dex3 constants from sdk_wrapper
        sim = base.g1_dashboard_sim
        robot = sim.SimRobot()
        dash = v4.DashboardV4(robot, sim.SimAgent(robot), offline=False, args=args, store_path=temp / "g1_delivery_off_robot.json")
        dash.vision.sim = v3._sim_camera(robot)
        dash.perception.sim = dash.vision.sim
        dash.slam.points_path = temp / "g1_delivery_off_robot_points.json"
        dash.sort = DeliverySortSession(dash, args, config)
        dash.say("system", "Off-robot delivery simulator: robot, SLAM and the sort scene are simulated (Dex3 sim hand).")
    else:
        if _dashboard_active():
            print("WARNING: g1-dashboard-v3 is running. Both programs would drive the same arm and Inspire ports: "
                  "sudo systemctl stop g1-dashboard-v3", file=sys.stderr, flush=True)
        import g1_agent
        # The chat's navigation points are the dashboard's (pickup, dropoff, the map view's points).
        os.environ.setdefault("G1_SLAM_POINTS_FILE", str(base.HERE / "slam_points.json"))
        try:
            robot = None if args.offline else base.sdk_wrapper.G1(iface=args.iface, domain_id=args.domain_id)
            host = None if robot is None else g1_agent.AgentHost(robot, args.rgbd)
            agent = g1_agent.build_agent(args, robot, host)
        except Exception as exc:
            print(f"Could not start delivery_app: {exc}", file=sys.stderr)
            return 2
        dash = v4.DashboardV4(robot, agent, offline=args.offline, args=args, store_path=base.HERE / "g1_dashboard_v3_settings.json")
        dash.sort = DeliverySortSession(dash, args, config)
    install_routes(DeliveryMission(dash, config))
    if not args.offline:
        threading.Thread(target=_preload, args=(dash,), name="delivery-preload", daemon=True).start()
    return v3._serve(dash, args, robot)


def _preload(dash: Any) -> None:
    """Build the grasp pipeline, the object detector (YOLO-World by default) and the sorter at
    startup, so the first line-up / pick does not wait for the model to load."""
    t0 = time.time()
    print("Loading the grasp pipeline and the object detector…", flush=True)
    try:
        dash.sort.get()
        backend, model = dash.sort.vision_choice
        status = "simulated scene, no detector" if dash.off_robot else getattr(dash.sort._pipeline, "vision_status", "")
        msg = f"Delivery ready in {time.time() - t0:.0f} s: vision {backend} {model or ''} — {status}"
    except Exception as exc:
        msg = f"Preloading the pipeline failed ({type(exc).__name__}: {exc}); it is retried on the first pick"
    print(msg, flush=True)
    dash.say("system", msg)


if __name__ == "__main__":
    raise SystemExit(main())


# The page as a g1_dashboard_v4 use case: same login (the dashboard's session), links back to it.
PAGE_EMBEDDED = PAGE.replace('<a href="/dashboard" target="_blank" class="small">Full dashboard</a>',
                             '<a href="/usecases" class="small">Usecases</a> · <a href="/" class="small">Dashboard</a>')
