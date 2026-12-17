"""Input and output tray model.

Each tray (600 x 400 mm, up to 40 positions) has a configurable layout.  The real matrix
(rows / columns / pitch / origin) is not known yet, so the default layout is *uncalibrated*:
slots are numbered 1..40 and have no coordinates until a layout is configured.  Two layout
kinds are supported: ``grid`` (rows, cols, pitch, origin offset of slot 1, numbering order)
and ``explicit`` (a coordinate per slot, e.g. taught).
"""
from __future__ import annotations

import time
from typing import Any

from .config import uncalibrated
from .state import SLOT_TRANSITIONS, SlotState, check_transition

CAPACITY = 40
TRAY_SIZE_MM = (600.0, 400.0)
VARIANTS = ("left", "right")


def default_layout() -> dict[str, Any]:
    return {"kind": "grid", "rows": None, "cols": None, "order": "row_major",
            "pitch_x_mm": uncalibrated("mm", "slot spacing along the tray x axis"),
            "pitch_y_mm": uncalibrated("mm", "slot spacing along the tray y axis"),
            "origin_x_mm": uncalibrated("mm", "slot 1 centre in the tray frame, x"),
            "origin_y_mm": uncalibrated("mm", "slot 1 centre in the tray frame, y"),
            "slot_z_mm": uncalibrated("mm", "grasp height above the tray frame"),
            "explicit": {}}


class Slot:
    def __init__(self, index: int) -> None:
        self.index = index
        self.state = SlotState.UNKNOWN
        self.variant: str | None = None
        self.component_id: str | None = None
        self.result: str | None = None          # OK / NIO for input slots whose component was tested
        self.output_slot: int | None = None     # where the component went
        self.verified_by: str | None = None
        self.verified_at: float | None = None
        self.note = ""

    def to_dict(self) -> dict[str, Any]:
        return {"index": self.index, "state": self.state.value, "variant": self.variant, "component": self.component_id,
                "result": self.result, "output_slot": self.output_slot, "verified_by": self.verified_by,
                "verified_at": self.verified_at, "note": self.note}


class Tray:
    def __init__(self, tray_id: str, role: str, capacity: int = CAPACITY) -> None:
        if role not in ("input", "output"):
            raise ValueError("role must be input or output")
        self.id = tray_id
        self.role = role
        self.capacity = capacity
        self.layout = default_layout()
        self.slots = [Slot(i) for i in range(1, capacity + 1)]
        self.pose_frame = f"{role}_tray"   # calibration frame of this tray

    # -- slots ---------------------------------------------------------------
    def slot(self, index: Any) -> Slot:
        try:
            i = int(index)
        except (TypeError, ValueError):
            raise ValueError(f"slot must be a number 1..{self.capacity}") from None
        if not 1 <= i <= self.capacity:
            raise ValueError(f"slot {i} does not exist (1..{self.capacity})")
        return self.slots[i - 1]

    def set_slot(self, index: Any, state: SlotState, by: str, variant: str | None = None, force: bool = False,
                 note: str = "") -> Slot:
        slot = self.slot(index)
        if not force:
            check_transition(SLOT_TRANSITIONS, slot.state, state, f"{self.role} slot {slot.index}")
        slot.state = state
        if variant is not None:
            if variant not in VARIANTS + ("unknown",):
                raise ValueError(f"variant must be one of {VARIANTS}")
            slot.variant = None if variant == "unknown" else variant
        if state == SlotState.EMPTY:
            slot.variant, slot.component_id = None, None
        slot.verified_by, slot.verified_at = by, time.time()
        if note:
            slot.note = note
        return slot

    def count(self, state: SlotState) -> int:
        return sum(1 for s in self.slots if s.state == state)

    def next_input(self) -> Slot | None:
        """The next connector to process: the first verified OCCUPIED slot, in numbering order."""
        return next((s for s in self.slots if s.state == SlotState.OCCUPIED), None)

    def next_output(self) -> Slot | None:
        return next((s for s in self.slots if s.state == SlotState.EMPTY), None)

    def reset(self, state: SlotState, by: str, variants: list[str | None] | None = None) -> None:
        for i, slot in enumerate(self.slots):
            slot.state, slot.component_id, slot.result, slot.output_slot, slot.note = state, None, None, None, ""
            slot.variant = (variants[i] if variants and i < len(variants) else None) if state == SlotState.OCCUPIED else None
            slot.verified_by, slot.verified_at = by, time.time()

    # -- geometry -------------------------------------------------------------
    def layout_calibrated(self) -> bool:
        lay = self.layout
        if lay.get("kind") == "explicit":
            return len(lay.get("explicit") or {}) >= 1
        params = ("pitch_x_mm", "pitch_y_mm", "origin_x_mm", "origin_y_mm", "slot_z_mm")
        return bool(lay.get("rows")) and bool(lay.get("cols")) and all(
            isinstance(lay.get(p), dict) and lay[p].get("calibrated") for p in params)

    def slot_offset_mm(self, index: Any) -> tuple[float, float, float] | None:
        """Slot centre in the tray frame (mm), or None while the layout is uncalibrated."""
        slot = self.slot(index)
        lay = self.layout
        if lay.get("kind") == "explicit":
            xyz = (lay.get("explicit") or {}).get(str(slot.index))
            return tuple(float(v) for v in xyz) if xyz else None  # type: ignore[return-value]
        if not self.layout_calibrated():
            return None
        rows, cols = int(lay["rows"]), int(lay["cols"])
        if rows * cols < slot.index:
            return None
        k = slot.index - 1
        r, c = (k // cols, k % cols) if lay.get("order", "row_major") == "row_major" else (k % rows, k // rows)
        return (lay["origin_x_mm"]["value"] + c * lay["pitch_x_mm"]["value"],
                lay["origin_y_mm"]["value"] + r * lay["pitch_y_mm"]["value"], lay["slot_z_mm"]["value"])

    def set_layout(self, body: dict[str, Any]) -> None:
        from .config import set_param
        kind = str(body.get("kind", self.layout.get("kind", "grid")))
        if kind not in ("grid", "explicit"):
            raise ValueError("layout kind must be grid or explicit")
        lay = dict(self.layout)
        lay["kind"] = kind
        for key in ("rows", "cols"):
            if key in body:
                value = body[key]
                lay[key] = None if value in (None, "") else int(value)
                if lay[key] is not None and not 1 <= lay[key] <= self.capacity:
                    raise ValueError(f"{key} must be 1..{self.capacity}")
        if lay.get("rows") and lay.get("cols") and lay["rows"] * lay["cols"] < self.capacity:
            raise ValueError(f"rows x cols must hold {self.capacity} slots")
        if "order" in body:
            if body["order"] not in ("row_major", "column_major"):
                raise ValueError("order must be row_major or column_major")
            lay["order"] = body["order"]
        for key in ("pitch_x_mm", "pitch_y_mm", "origin_x_mm", "origin_y_mm", "slot_z_mm"):
            if key in body:
                value = body[key]
                lay[key] = set_param(lay[key], None if value in (None, "") else float(value), str(body.get("source", "operator")))
        if "explicit" in body:
            explicit = {}
            for k, v in (body["explicit"] or {}).items():
                self.slot(k)
                if not (isinstance(v, (list, tuple)) and len(v) == 3):
                    raise ValueError("explicit slot coordinates are [x, y, z] in mm")
                explicit[str(int(k))] = [float(x) for x in v]
            lay["explicit"] = explicit
        self.layout = lay

    # -- persistence ------------------------------------------------------------
    def to_dict(self) -> dict[str, Any]:
        return {"id": self.id, "role": self.role, "capacity": self.capacity, "layout": self.layout,
                "layout_calibrated": self.layout_calibrated(), "frame": self.pose_frame,
                "counts": {s.value: self.count(s) for s in SlotState}, "slots": [s.to_dict() for s in self.slots]}

    def load(self, data: dict[str, Any], uncertain: bool) -> None:
        """Restores layout and slot states.  ``uncertain``: slots that were RESERVED / IN_PROCESS
        when the state was saved become UNKNOWN (the process was interrupted there)."""
        if isinstance(data.get("layout"), dict):
            lay = default_layout()
            lay.update(data["layout"])
            self.layout = lay
        for entry in data.get("slots") or []:
            try:
                slot = self.slot(entry.get("index"))
                state = SlotState(entry.get("state", "UNKNOWN"))
            except (ValueError, KeyError):
                continue
            if uncertain and state in (SlotState.RESERVED, SlotState.IN_PROCESS):
                state = SlotState.UNKNOWN
            slot.state = state
            slot.variant = entry.get("variant")
            slot.component_id = entry.get("component")
            slot.result = entry.get("result")
            slot.output_slot = entry.get("output_slot")
            slot.verified_by = entry.get("verified_by")
            slot.verified_at = entry.get("verified_at")
            slot.note = entry.get("note") or ""
