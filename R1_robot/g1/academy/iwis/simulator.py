"""Simulated workstation: the ground truth the simulated skills act on and "sense".

The simulator keeps what is physically where (input tray, hands, fixture, output tray) and
lets the operator inject faults.  Simulated sensing reads this truth, so simulated
verifications behave like perfect sensors - except where a fault is injected.

Nothing here talks to the robot.  Results are labelled as simulated everywhere.
"""
from __future__ import annotations

import random
import threading
import time
from typing import Any, Callable

from .trays import CAPACITY, VARIANTS

FAULT_KEYS = ("grasp_fail", "insert_fail", "drop_in_transport", "place_fail", "button_miss", "orient_fail")


class IwisWorldSim:
    def __init__(self, time_scale: Callable[[], float], seed: int | None = None) -> None:
        self.lock = threading.RLock()
        self.time_scale = time_scale
        self.rng = random.Random(seed)
        self.input: dict[int, str | None] = {}
        self.output: dict[int, str | None] = {}
        self.hands: dict[str, dict[str, Any] | None] = {"left": None, "right": None}
        self.fixture: dict[str, Any] | None = None
        self.hand_in_machine = False
        # Faults: counters of how many of the next operations fail; missing slots are empty
        # in reality although the tray state may say otherwise.
        self.faults: dict[str, int] = {k: 0 for k in FAULT_KEYS}
        self.missing_slots: set[int] = set()
        self.unreadable_variant_slots: set[int] = set()
        self.reset()

    def reset(self, pattern: str = "alternate") -> None:
        with self.lock:
            if pattern == "left":
                variants = ["left"] * CAPACITY
            elif pattern == "right":
                variants = ["right"] * CAPACITY
            elif pattern == "random":
                variants = [self.rng.choice(VARIANTS) for _ in range(CAPACITY)]
            else:
                variants = [VARIANTS[i % 2] for i in range(CAPACITY)]
            self.input = {i + 1: variants[i] for i in range(CAPACITY)}
            self.output = {i + 1: None for i in range(CAPACITY)}
            self.hands = {"left": None, "right": None}
            self.fixture = None
            self.hand_in_machine = False
            self.faults = {k: 0 for k in FAULT_KEYS}
            self.missing_slots = set()
            self.unreadable_variant_slots = set()

    def sleep(self, seconds: float, cancel: threading.Event | None = None) -> bool:
        """Simulated motion time; False if cancelled meanwhile."""
        duration = max(0.0, float(seconds) * float(self.time_scale()))
        if cancel is None:
            time.sleep(duration)
            return True
        return not cancel.wait(duration)

    def take_fault(self, key: str) -> bool:
        with self.lock:
            if self.faults.get(key, 0) > 0:
                self.faults[key] -= 1
                return True
            return False

    def inject(self, body: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            for key in FAULT_KEYS:
                if key in body:
                    self.faults[key] = max(0, min(100, int(body[key])))
            if "missing_slots" in body:
                self.missing_slots = {int(s) for s in body["missing_slots"] or [] if 1 <= int(s) <= CAPACITY}
                for s in self.missing_slots:
                    self.input[s] = None
            if "unreadable_variant_slots" in body:
                self.unreadable_variant_slots = {int(s) for s in body["unreadable_variant_slots"] or [] if 1 <= int(s) <= CAPACITY}
            return self.describe()

    # -- sensing ----------------------------------------------------------------
    def slot_content(self, tray: str, slot: int) -> str | None:
        with self.lock:
            return (self.input if tray == "input" else self.output).get(int(slot))

    def hand_content(self, hand: str) -> dict[str, Any] | None:
        with self.lock:
            return self.hands[hand]

    # -- physics ----------------------------------------------------------------
    def pick(self, slot: int, hand: str, component_id: str) -> tuple[bool, str]:
        with self.lock:
            if self.hands[hand] is not None:
                return False, f"the {hand} hand already holds something"
            variant = self.input.get(int(slot))
            if variant is None:
                return False, f"no connector at input slot {slot}"
        if self.take_fault("grasp_fail"):
            return False, "fingers closed but missed the connector (injected grasp failure)"
        with self.lock:
            self.input[int(slot)] = None
            self.hands[hand] = {"id": component_id, "variant": variant, "pins_up": False}
        return True, "connector between the fingers"

    def orient(self, hand: str) -> tuple[bool, str]:
        if self.take_fault("drop_in_transport"):
            with self.lock:
                self.hands[hand] = None
            return False, "the connector slipped out while turning (injected drop)"
        if self.take_fault("orient_fail"):
            return False, "pins did not reach the upright orientation (injected)"
        with self.lock:
            if self.hands[hand] is None:
                return False, "nothing in the hand"
            self.hands[hand]["pins_up"] = True
        return True, "pins point up"

    def insert(self, hand: str) -> tuple[bool, str]:
        with self.lock:
            held = self.hands[hand]
            if held is None:
                return False, "nothing in the hand"
            if self.fixture is not None:
                return False, "the fixture is occupied"
            self.hand_in_machine = True
        if self.take_fault("insert_fail"):
            return False, "the connector did not seat in the keyed fixture (injected)"
        with self.lock:
            if not held.get("pins_up"):
                return False, "the connector is not oriented with the pins up; the keyed fixture does not accept it"
            self.fixture = dict(held)
            self.fixture["seated"] = True
        return True, "connector seated in the fixture"

    def release(self, hand: str) -> tuple[bool, str]:
        with self.lock:
            held = self.hands[hand]
            if held is None:
                return True, "hand opened (it was empty)"
            if self.fixture is not None and self.fixture.get("id") == held.get("id"):
                self.hands[hand] = None
                return True, "released; the connector stays in the fixture"
            if not self.hand_in_machine:
                # Opening over nothing: in this simulation the connector falls back / is lost.
                self.hands[hand] = None
                return True, "released outside the fixture: the connector is lost"
            self.hands[hand] = None
            return True, "released"

    def retract(self) -> None:
        with self.lock:
            self.hand_in_machine = False

    def remove(self, hand: str) -> tuple[bool, str]:
        with self.lock:
            if self.fixture is None:
                return False, "the fixture is empty"
            if self.hands[hand] is not None:
                return False, f"the {hand} hand is not empty"
            self.hand_in_machine = True
        if self.take_fault("grasp_fail"):
            return False, "missed the connector in the fixture (injected grasp failure)"
        with self.lock:
            self.hands[hand] = {k: v for k, v in self.fixture.items() if k != "seated"}
            self.fixture = None
        return True, "connector taken out of the fixture"

    def place(self, slot: int, hand: str) -> tuple[bool, str]:
        with self.lock:
            held = self.hands[hand]
            if held is None:
                return False, "nothing in the hand"
            if self.output.get(int(slot)) is not None:
                return False, f"output slot {slot} is occupied"
        if self.take_fault("place_fail"):
            return False, "the connector did not go into the output slot (injected)"
        with self.lock:
            self.output[int(slot)] = held.get("variant") or "unknown"
            self.hands[hand] = None
        return True, f"connector in output slot {slot}"

    def machine_ejected(self) -> None:
        with self.lock:
            self.fixture = None

    def describe(self) -> dict[str, Any]:
        with self.lock:
            return {"faults": dict(self.faults), "missing_slots": sorted(self.missing_slots),
                    "unreadable_variant_slots": sorted(self.unreadable_variant_slots),
                    "hands": {h: (dict(c) if c else None) for h, c in self.hands.items()},
                    "fixture": dict(self.fixture) if self.fixture else None, "hand_in_machine": self.hand_in_machine,
                    "input_occupied": sum(1 for v in self.input.values() if v), "output_occupied": sum(1 for v in self.output.values() if v)}
