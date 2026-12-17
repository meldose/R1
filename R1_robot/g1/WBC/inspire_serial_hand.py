"""Inspire RH56 hand over USB-RS485 serial, with the grip-percent interface of
the WBC tools (ik_pose_cli_v3.py --hand-type inspire).

Grip percent (0 = open, 100 = closed) maps to the six DOFs (little, ring,
middle, index, thumb bend, thumb rotation; 1000 = open/straight) so the thumb
never collides with the fingers on the way:
  * thumb rotation turns across during the first 30 %,
  * the four fingers curl over 0..100 %,
  * the thumb bends over them during the last 50 %.
Each new grip value is ONE target write; the hand's own speed control runs the
motion (streaming small setpoints made the fingers stutter).  Nothing is
written while the grip does not change.

Ports: /dev/inspire_left, /dev/inspire_right (udev rule 99-inspire-hands.rules,
ch341 driver, user in the dialout group).  Only one program may use a port at
a time: stop the dashboard / delivery app first.
"""
from __future__ import annotations

import os
import threading
import time
from typing import List, Optional

OPEN = [1000, 1000, 1000, 1000, 1000, 0]
CLOSED = [0, 0, 0, 0, 0, 1000]
DEFAULT_PORTS = {"left": "/dev/inspire_left", "right": "/dev/inspire_right"}
REG_CLEAR_ERROR, REG_ANGLE_SET, REG_FORCE_SET, REG_SPEED_SET, REG_ANGLE_ACT = 1004, 1486, 1498, 1522, 1546


def _ramp(p: float, start: float, end: float) -> float:
    return min(1.0, max(0.0, (p - start) / (end - start)))


def grip_angles(percent: float) -> List[int]:
    p = min(100.0, max(0.0, float(percent))) / 100.0
    fingers = _ramp(p, 0.0, 1.0)
    rot = _ramp(p, 0.0, 0.3)
    bend = _ramp(p, 0.5, 1.0)
    frac = [fingers] * 4 + [bend, rot]
    return [int(round(o + f * (c - o))) for o, c, f in zip(OPEN, CLOSED, frac)]


class InspireSerialHandController:
    def __init__(self, hand: str, port: Optional[str] = None, baudrate: int = 115200, hand_id: int = 1,
                 speed: int = 300, force: int = 300, timeout_s: float = 0.3) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial is not installed (sudo apt-get install python3-serial)") from exc
        self.hand = hand
        self.port = port or DEFAULT_PORTS[hand]
        if not os.path.exists(self.port):
            raise RuntimeError(f"{self.port} missing (hand unplugged / ch341 driver / udev rule)")
        try:
            self._ser = serial.Serial(self.port, baudrate, timeout=0.05, write_timeout=timeout_s)
        except serial.SerialException as exc:
            hint = " (add the user to dialout and log in again)" if "Permission" in str(exc) else ""
            raise RuntimeError(f"cannot open {self.port}: {exc}{hint}") from exc
        self.hand_id, self.timeout_s = int(hand_id), float(timeout_s)
        self.speed, self.force = int(speed), int(force)
        self._lock = threading.Lock()
        self._last: Optional[List[int]] = None
        if self.read_angles() is None:
            self._ser.close()
            raise RuntimeError(f"no reply from the hand on {self.port}")
        self._write(REG_CLEAR_ERROR, [1])
        self._write(REG_SPEED_SET, [self.speed] * 6)
        self._write(REG_FORCE_SET, [self.force] * 6)

    # -- protocol --------------------------------------------------------------
    def _frame(self, cmd: int, address: int, payload: List[int]) -> bytes:
        frame = [0xEB, 0x90, self.hand_id, len(payload) + 3, cmd, address & 0xFF, (address >> 8) & 0xFF, *payload]
        frame.append(sum(frame[2:]) & 0xFF)
        return bytes(frame)

    def _exchange(self, frame: bytes, reply_len: int) -> bytes:
        self._ser.reset_input_buffer()
        self._ser.write(frame)
        self._ser.flush()
        reply, deadline = b"", time.monotonic() + self.timeout_s
        while len(reply) < reply_len and time.monotonic() < deadline:
            reply += self._ser.read(reply_len - len(reply))
        return reply

    def _write(self, address: int, values: List[int]) -> bool:
        payload: List[int] = []
        for v in values:
            w = int(v) & 0xFFFF
            payload += [w & 0xFF, w >> 8]
        with self._lock:
            reply = self._exchange(self._frame(0x12, address, payload), 9)
        return len(reply) == 9 and reply[:2] == b"\x90\xeb"

    def read_angles(self) -> Optional[List[int]]:
        with self._lock:
            r = self._exchange(self._frame(0x11, REG_ANGLE_ACT, [12]), 20)
        if len(r) != 20 or r[:2] != b"\x90\xeb" or sum(r[2:-1]) & 0xFF != r[-1]:
            return None
        d = r[7:-1]
        return [int.from_bytes(d[i:i + 2], "little", signed=True) for i in range(0, 12, 2)]

    # -- grip interface ----------------------------------------------------------
    def set_grip(self, percent: float) -> bool:
        """One target write for this grip; True if the hand acknowledged (or nothing changed)."""
        target = grip_angles(percent)
        if self._last is not None and max(abs(a - b) for a, b in zip(target, self._last)) <= 2:
            return True
        ok = self._write(REG_ANGLE_SET, target)
        if ok:
            self._last = target
        return ok

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass
