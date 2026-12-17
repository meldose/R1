"""MotionStudio Raw UDP JSON -> Inspire RH56DFX hand bridge.

The program is deliberately dry-run by default.  Add --execute only after
calibration has been checked and the hand is mechanically safe.

MotionStudio should broadcast Raw device stream JSON to UDP port 9999.
The RH56 is connected at 115200 baud, hand ID 1.  The default port is COM8
on Windows and /dev/ttyUSB0 on Linux/WSL.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import statistics
import sys
import time
from pathlib import Path
from typing import Any


FINGER_NAMES = ("little", "ring", "middle", "index", "thumb1", "thumb2")
# Closed pose measured in InspireHand: Act Angle [0, 0, 0, 0, 1, 989].
# Use endpoint targets with a small readback tolerance.
RH56_CLOSED_TARGET = [0, 0, 0, 0, 0, 1000]
RH56_OPEN_TARGET = [1000, 1000, 1000, 1000, 1000, 0]
DEFAULT_SERIAL_PORT = "COM8" if os.name == "nt" else "/dev/ttyUSB0"

def finger_parts_for_side(side: str) -> dict[str, tuple[str, str, str]]:
    """Return MotionStudio Raw-device field names for one glove side."""
    prefix = side.lower()
    return {
        "little": (f"{prefix}LittleFingerUnder", f"{prefix}LittleFingerMid", f"{prefix}LittleFingerUp"),
        "ring": (f"{prefix}RingFingerUnder", f"{prefix}RingFingerMid", f"{prefix}RingFingerUp"),
        "middle": (f"{prefix}MiddleFingerUnder", f"{prefix}MiddleFingerMid", f"{prefix}MiddleFingerUp"),
        "index": (f"{prefix}ForeFingerUnder", f"{prefix}ForeFingerMid", f"{prefix}ForeFingerUp"),
        "thumb": (f"{prefix}ThumbUnder", f"{prefix}ThumbMid", f"{prefix}ThumbUp"),
    }


def device_side(device: dict[str, Any]) -> str | None:
    """Best-effort left/right label lookup used for dual-glove packets."""
    for key in ("handType", "handSide", "side", "hand"):
        value = device.get(key)
        if isinstance(value, str):
            value = value.lower()
            if "left" in value:
                return "left"
            if "right" in value:
                return "right"
    for key in ("deviceName", "device_name", "actorName", "name"):
        value = device.get(key)
        if isinstance(value, str):
            value = value.lower()
            if "left" in value:
                return "left"
            if "right" in value:
                return "right"
    return None


def _vec(value: Any) -> tuple[float, float, float]:
    if not isinstance(value, list) or len(value) < 3:
        return (0.0, 0.0, 0.0)
    return tuple(float(value[i]) for i in range(3))


def _finger_features(device: dict[str, Any], finger_parts: dict[str, tuple[str, str, str]]) -> list[float]:
    """Return monotonic-ish curl features from the observed Euler data.

    The four long-finger curl features use the Z rotation of all three
    phalanges.  Thumb bend uses the total rotation magnitude.  Thumb tip
    motion uses the distal-thumb Y rotation relative to the middle-thumb Y
    rotation, which avoids treating wrist orientation as thumb motion.
    Calibration removes the remaining sign and scale ambiguity.
    """

    result: list[float] = []
    for name in ("little", "ring", "middle", "index"):
        result.append(sum(abs(_vec(device.get(part))[2]) for part in finger_parts[name]))

    thumb_parts = [_vec(device.get(part)) for part in finger_parts["thumb"]]
    # Use the same flexion-axis measure as the long fingers. Total 3-D
    # magnitude is affected by wrist orientation and was nearly constant in
    # the captured calibration, leaving the RH56 thumb-bend channel inactive.
    thumb_bend = sum(abs(part[2]) for part in thumb_parts)
    # RH56 channel 5 is the thumb base/rotation actuator and channel 6 is the
    # thumb tip/flexion actuator. Keep the glove thumb-rotation and thumb-bend
    # features in that physical actuator order.
    thumb_rotation = thumb_parts[1][1]
    result.extend((thumb_rotation, thumb_bend))
    return result


class Rh56Serial:
    HEADER = (0xEB, 0x90)
    CMD_WRITE = 0x12
    ANGLE_SET = 1486
    SPEED_SET = 1522
    FORCE_SET = 1498
    ANGLE_ACTUAL = 1546
    CMD_READ = 0x11

    def __init__(self, port: str, baudrate: int, hand_id: int, debug: bool = False,
                 rs485: bool = False, rs485_invert: bool = False) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pyserial is required: python -m pip install pyserial") from exc
        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.2,
            write_timeout=0.2,
        )
        if rs485:
            try:
                from serial.rs485 import RS485Settings  # type: ignore
            except ImportError as exc:
                self._serial.close()
                raise RuntimeError("This pyserial installation does not support RS485 mode") from exc
            self._serial.rs485_mode = RS485Settings(
                rts_level_for_tx=not rs485_invert,
                rts_level_for_rx=rs485_invert,
                # Windows serial drivers commonly accept only None here.
                delay_before_rx=None,
            )
        self.hand_id = hand_id
        self.debug = debug

    def close(self) -> None:
        self._serial.close()

    def _write_register(self, address: int, values: list[int]) -> bytes:
        data: list[int] = []
        for value in values:
            value = max(0, min(1000, int(value)))
            data.extend((value & 0xFF, (value >> 8) & 0xFF))
        frame = [*self.HEADER, self.hand_id, len(data) + 3, self.CMD_WRITE,
                 address & 0xFF, (address >> 8) & 0xFF, *data]
        frame.append(sum(frame[2:]) & 0xFF)
        if self.debug:
            print("RH56 TX:", bytes(frame).hex(" "), flush=True)
        self._serial.write(bytes(frame))
        self._serial.flush()
        # Motion writes do not need the long readback wait. Keeping this
        # short prevents the command loop from becoming a 20 Hz staircase.
        time.sleep(0.01)
        response = bytes(self._serial.read_all())
        if self.debug:
            print("RH56 RX:", response.hex(" ") or "<no response>", flush=True)
        return response

    def set_angles(self, angles: list[int]) -> bytes:
        return self._write_register(self.ANGLE_SET, angles)

    def set_speed_and_force(self, speed: int, force: int) -> None:
        self._write_register(self.SPEED_SET, [speed] * 6)
        self._write_register(self.FORCE_SET, [force] * 6)

    def read_register(self, address: int, num_bytes: int) -> list[int] | None:
        frame = [*self.HEADER, self.hand_id, 0x04, self.CMD_READ,
                 address & 0xFF, (address >> 8) & 0xFF, num_bytes]
        frame.append(sum(frame[2:]) & 0xFF)
        # Drain stale bytes, then wait for a complete RH56 response.  The
        # Windows USB-RS485 driver may deliver the response in several
        # chunks, and read_all() alone is timing-sensitive.
        self._serial.reset_input_buffer()
        if self.debug:
            print("RH56 TX:", bytes(frame).hex(" "), flush=True)
        self._serial.write(bytes(frame))
        self._serial.flush()
        deadline = time.monotonic() + 0.75
        response = bytearray()
        while time.monotonic() < deadline:
            chunk = self._serial.read(1)
            if chunk:
                response.extend(chunk)
                # Resynchronize if the adapter returned a stray byte.
                while len(response) >= 2 and bytes(response[:2]) not in (
                    bytes(self.HEADER), bytes(reversed(self.HEADER))
                ):
                    del response[0]
                # A response with a valid length byte is complete.
                if len(response) >= 4 and len(response) >= 4 + response[3]:
                    break
        response = bytes(response)
        if self.debug:
            print("RH56 RX:", response.hex(" ") or "<no response>", flush=True)
        # RH56 firmware commonly returns the response header as 90 EB,
        # while requests use EB 90. Accept both byte orders.
        valid_headers = (bytes(self.HEADER), bytes(reversed(self.HEADER)))
        if len(response) < 8 or response[0:2] not in valid_headers:
            return None
        payload_length = int(response[3]) - 3
        if payload_length < num_bytes or len(response) < 7 + payload_length:
            return None
        return list(response[7:7 + num_bytes])

    def read_angles(self) -> list[int] | None:
        data = self.read_register(self.ANGLE_ACTUAL, 12)
        if data is None or len(data) < 12:
            return None
        return [data[2 * i] | (data[2 * i + 1] << 8) for i in range(6)]


class RawReceiver:
    def __init__(self, bind_ip: str, port: int) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, port))

    def receive_devices(self, timeout: float | None = None) -> list[dict[str, Any]]:
        self.sock.settimeout(timeout)
        data, _ = self.sock.recvfrom(65535)
        # If the producer is faster than the serial consumer, discard queued
        # stale frames and keep only the newest valid hand packet.
        latest = data
        self.sock.setblocking(False)
        try:
            while True:
                try:
                    latest, _ = self.sock.recvfrom(65535)
                except BlockingIOError:
                    break
        finally:
            self.sock.settimeout(timeout)
        packet = json.loads(latest)
        return [device for device in packet.get("deviceList", [])
                if device.get("deviceType") == "hand"]

    def receive_device(self, timeout: float | None = None, side: str | None = None) -> dict[str, Any] | None:
        devices = self.receive_devices(timeout)
        for device in devices:
            if side is None or device_side(device) == side:
                return device
        return None


def capture(receiver: RawReceiver, label: str, seconds: float,
            finger_parts: dict[str, tuple[str, str, str]]) -> list[float]:
    print(f"{label}: hold the requested pose for {seconds:.1f} seconds...")
    samples: list[list[float]] = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            device = receiver.receive_device(timeout=0.5)
        except (TimeoutError, socket.timeout, json.JSONDecodeError):
            continue
        if device is not None:
            samples.append(_finger_features(device, finger_parts))
    if not samples:
        raise RuntimeError("No hand packets received during calibration")
    lows = [min(row[i] for row in samples) for i in range(6)]
    highs = [max(row[i] for row in samples) for i in range(6)]
    print("%s samples:" % label, len(samples))
    print("%s min:" % label, [round(x, 2) for x in lows])
    print("%s max:" % label, [round(x, 2) for x in highs])
    print("%s span:" % label, [round(highs[i] - lows[i], 2) for i in range(6)])
    return [statistics.median(row[i] for row in samples) for i in range(6)]


def save_calibration(path: Path, opened: list[float], closed: list[float]) -> None:
    path.write_text(json.dumps({"open": opened, "closed": closed}, indent=2), encoding="utf-8")


def load_calibration(path: Path) -> tuple[list[float], list[float]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    return list(map(float, data["open"])), list(map(float, data["closed"]))


def startup_reset_hand(hand: Rh56Serial, args: argparse.Namespace,
                       label: str, initial_actual: list[int]) -> list[int]:
    """Open, then safely close one hand in finger-first/thumb-last phases."""
    if not args.startup_close:
        return initial_actual
    if args.startup_close_seconds <= 0 or args.startup_open_seconds <= 0:
        raise ValueError("startup ramp durations must be positive")
    open_target = [max(0, min(1000, value)) for value in args.startup_open_target]
    close_target = [max(0, min(1000, value)) for value in args.startup_close_target]
    open_steps = max(1, round(args.startup_open_seconds * max(1.0, args.send_hz)))
    print(f"{label} startup phase 1: opening to {open_target}")
    for step in range(1, open_steps + 1):
        alpha = step / open_steps
        command = [round(a + (b - a) * alpha) for a, b in zip(initial_actual, open_target)]
        hand.set_angles(command)
        time.sleep(args.startup_open_seconds / open_steps)

    steps = max(1, round(args.startup_close_seconds * max(1.0, args.send_hz)))
    finger_target = close_target[:4] + open_target[4:6]
    print(f"{label} startup phase 2: closing fingers; thumb held open")
    for step in range(1, steps + 1):
        alpha = step / steps
        command = [round(a + (b - a) * alpha) for a, b in zip(open_target, finger_target)]
        hand.set_angles(command)
        time.sleep(args.startup_close_seconds / steps)

    deadline = time.monotonic() + args.startup_close_timeout
    actual = initial_actual
    while time.monotonic() < deadline:
        measured = hand.read_angles()
        if measured is not None:
            actual = measured
            if all(abs(a - b) <= args.startup_close_threshold
                   for a, b in zip(measured[:4], close_target[:4])):
                break
        hand.set_angles(finger_target)
        time.sleep(1.0 / max(1.0, args.send_hz))
    else:
        raise RuntimeError(f"{label} startup finger close timed out; last actual angles: {actual}")

    print(f"{label} startup phase 3: closing thumb")
    for step in range(1, steps + 1):
        alpha = step / steps
        command = [round(a + (b - a) * alpha) for a, b in zip(actual, close_target)]
        hand.set_angles(command)
        time.sleep(args.startup_close_seconds / steps)

    # A closing thumb lands on the curled fingers, so its channels can stop short
    # of the target (thumb bend ~80-95 instead of 0 on the G1's RH56).  Accept a
    # thumb that has stopped moving once the fingers are closed.
    deadline = time.monotonic() + args.startup_close_timeout
    previous, still_since = None, None
    while time.monotonic() < deadline:
        measured = hand.read_angles()
        if measured is not None:
            actual = measured
            now = time.monotonic()
            if all(abs(a - b) <= args.startup_close_threshold
                   for a, b in zip(measured, close_target)):
                print(f"{label} startup close complete: {actual}")
                return actual
            moving = previous is None or any(abs(a - b) > 5 for a, b in zip(measured, previous))
            previous = measured
            still_since = None if moving else (still_since or now)
            fingers_closed = all(abs(a - b) <= args.startup_close_threshold
                                 for a, b in zip(measured[:4], close_target[:4]))
            if fingers_closed and still_since is not None and now - still_since >= 0.5:
                print(f"{label} startup close complete: {actual} (thumb stopped on the fingers)")
                return actual
        hand.set_angles(close_target)
        time.sleep(1.0 / max(1.0, args.send_hz))
    raise RuntimeError(f"{label} startup thumb close timed out; last actual angles: {actual}")


def main_both(args: argparse.Namespace, receiver: RawReceiver) -> int:
    if not args.serial_port_left or not args.serial_port_right:
        raise ValueError("--side both requires --serial-port-left and --serial-port-right")
    if args.recalibrate:
        raise ValueError("Calibrate each hand separately first with --side left and --side right")

    configs: dict[str, tuple[str, Path]] = {
        "left": (args.serial_port_left, Path("rh56_left_glove_calibration.json")),
        "right": (args.serial_port_right, Path("rh56_right_glove_calibration.json")),
    }
    calibrations: dict[str, tuple[list[float], list[float]]] = {}
    for side, (_, path) in configs.items():
        if not path.exists():
            raise FileNotFoundError(f"Missing {path}; calibrate it separately with --side {side}")
        calibrations[side] = load_calibration(path)
        print(f"Loaded {side} calibration from {path}")

    hands: dict[str, Rh56Serial] = {}
    actuals: dict[str, list[int]] = {}
    try:
        for side, (port, _) in configs.items():
            hand = Rh56Serial(port, args.baudrate, args.hand_id,
                              args.debug_serial, args.rs485, args.rs485_invert)
            hand.set_speed_and_force(args.speed, args.force)
            hands[side] = hand
            actual = hand.read_angles()
            if actual is None:
                raise RuntimeError(f"{side} RH56 angle readback failed on {port}")
            print(f"Initial {side} RH56 actual angles: {actual}")
            actuals[side] = startup_reset_hand(hand, args, side.capitalize(), actual)

        if args.startup_close:
            input("Check both physical hands. Press ENTER to start dual-hand teleoperation, or Ctrl+C to abort. ")

        previous = {side: [0] * 6 for side in configs}
        smoothed: dict[str, list[float] | None] = {side: None for side in configs}
        next_send = {side: time.monotonic() for side in configs}
        last_motion = {side: time.monotonic() for side in configs}
        last_packet = time.monotonic()
        last_verify = time.monotonic()
        while True:
            try:
                devices = receiver.receive_devices(timeout=0.5)
            except (TimeoutError, socket.timeout):
                if time.monotonic() - last_packet > args.timeout:
                    print("UDP timeout: no new hand command", flush=True)
                continue
            if not devices:
                continue
            last_packet = time.monotonic()
            for device in devices:
                side = device_side(device)
                if side not in configs:
                    continue
                opened, closed = calibrations[side]
                features = _finger_features(device, finger_parts_for_side(side))
                target = to_angles(features, opened, closed)
                now = time.monotonic()
                if args.smooth_time <= 0:
                    raise ValueError("--smooth-time must be positive")
                if smoothed[side] is None:
                    smoothed[side] = [float(value) for value in target]
                else:
                    alpha = 1.0 - math.exp(-max(0.0, now - last_motion[side]) / args.smooth_time)
                    smoothed[side] = [old + alpha * (float(new) - old)
                                      for old, new in zip(smoothed[side], target)]
                last_motion[side] = now
                if now < next_send[side]:
                    continue
                next_send[side] = now + 1.0 / max(0.1, args.send_hz)
                command = rate_limit([round(value) for value in smoothed[side]],
                                     previous[side], args.max_step)
                previous[side] = command
                if hands[side] is not None:
                    hands[side].set_angles(command)
                print(f"{side} angles:", command, flush=True)
                if (args.verify or args.debug_motion) and now - last_verify >= 1.0:
                    for verify_side, verify_hand in hands.items():
                        measured = verify_hand.read_angles()
                        if measured is None:
                            raise RuntimeError(f"{verify_side} RH56 angle readback failed; stopping motion output")
                        print(f"{verify_side} actual:", measured, flush=True)
                    last_verify = now
    except KeyboardInterrupt:
        print("\nStopping dual-hand bridge")
    finally:
        for hand in hands.values():
            hand.close()
    return 0


def to_angles(features: list[float], opened: list[float], closed: list[float]) -> list[int]:
    angles: list[int] = []
    for channel, (value, open_value, close_value) in enumerate(zip(features, opened, closed)):
        span = close_value - open_value
        if abs(span) < 1e-3:
            # Open/close does not calibrate thumb rotation.  Keep it neutral.
            angles.append(500)
            continue
        ratio = (value - open_value) / span
        # Direction is explicitly defined per actuator. The four finger-bend
        # channels and thumb-base rotation are inverted; thumb-tip bend keeps
        # its calibrated direction. Feature-to-joint mapping is unchanged.
        if channel in (0, 1, 2, 3, 4):
            ratio = 1.0 - ratio
        angles.append(round(max(0.0, min(1.0, ratio)) * 1000.0))
    return angles


def rate_limit(target: list[int], previous: list[int], max_step: int) -> list[int]:
    return [max(p - max_step, min(p + max_step, t)) for t, p in zip(target, previous)]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Direct glove -> Inspire RH56DFX bridge")
    parser.add_argument("--side", choices=("left", "right", "both"), default="left",
                        help="Glove side to read, or both for dual-hand operation")
    parser.add_argument("--bind-ip", default="0.0.0.0")
    parser.add_argument("--udp-port", type=int, default=9999)
    parser.add_argument("--serial-port", default=DEFAULT_SERIAL_PORT,
                        help=f"RH56 serial port (default: {DEFAULT_SERIAL_PORT})")
    parser.add_argument("--serial-port-left", default=None,
                        help="Left RH56 serial port; required with --side both")
    parser.add_argument("--serial-port-right", default=None,
                        help="Right RH56 serial port; required with --side both")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--hand-id", type=int, default=1)
    parser.add_argument("--rs485", action="store_true",
                        help="Use pyserial RS485 half-duplex direction control")
    parser.add_argument("--rs485-invert", action="store_true",
                        help="Invert RS485 RTS direction polarity")
    parser.add_argument("--calibration", type=Path, default=None,
                        help="Calibration file; defaults to rh56_<side>_glove_calibration.json")
    parser.add_argument("--calibration-seconds", type=float, default=2.0)
    parser.add_argument("--max-step", type=int, default=100,
                        help="Maximum RH56 angle units per received packet")
    # RH56 speed and force registers use a 0..1000 scale.  Very small values
    # can make a free hand stutter and fail the verified startup reset.
    parser.add_argument("--speed", type=int, default=200,
                        help="RH56 speed, 0-1000 (default: 200)")
    parser.add_argument("--force", type=int, default=150,
                        help="RH56 force threshold, 0-1000 (default: 150)")
    parser.add_argument("--timeout", type=float, default=0.25,
                        help="Stop sending after this many seconds without UDP")
    parser.add_argument("--send-hz", type=float, default=10.0,
                        help="Maximum RH56 command rate; keep low for initial tests")
    parser.add_argument("--smooth-time", type=float, default=0.12,
                        help="Target smoothing time constant in seconds")
    parser.add_argument("--verify", action="store_true",
                        help="Read back RH56 actual angles once per second; stop on failure")
    parser.add_argument("--debug-serial", action="store_true",
                        help="Print raw RH56 serial request/response frames")
    parser.add_argument("--debug-motion", action="store_true",
                        help="Print glove features, mapped commands, and RH56 actual angles")
    parser.add_argument("--startup-close", dest="startup_close", action="store_true", default=True,
                        help="Safely ramp the RH56 to the fully closed target before teleoperation (default)")
    parser.add_argument("--no-startup-close", dest="startup_close", action="store_false",
                        help="Skip the startup close ramp (use only when the hand is already safe)")
    parser.add_argument("--startup-close-seconds", type=float, default=4.0,
                        help="Duration of the startup close ramp")
    parser.add_argument("--startup-close-timeout", type=float, default=60.0,
                        help="Maximum time to wait for the RH56 to reach closed")
    parser.add_argument("--startup-open-seconds", type=float, default=2.0,
                        help="Duration of the startup open ramp before closing")
    parser.add_argument("--startup-open-target", nargs=6, type=int,
                        default=RH56_OPEN_TARGET, metavar=("L", "R", "M", "I", "T1", "T2"),
                        help="Six RH56 target angles used to open the hand before reset")
    parser.add_argument("--startup-close-threshold", type=int, default=25,
                        help="Maximum readback angle accepted as fully closed")
    parser.add_argument("--startup-close-target", nargs=6, type=int,
                        default=RH56_CLOSED_TARGET, metavar=("L", "R", "M", "I", "T1", "T2"),
                        help="Six RH56 target angles for the startup pose")
    parser.add_argument("--execute", action="store_true",
                        help=f"Actually open {DEFAULT_SERIAL_PORT} and command the hand")
    parser.add_argument("--recalibrate", action="store_true")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    receiver = RawReceiver(args.bind_ip, args.udp_port)
    print(f"Listening for Raw device JSON on UDP {args.udp_port}")
    if args.side == "both":
        return main_both(args, receiver)

    finger_parts = finger_parts_for_side(args.side)
    calibration_path = args.calibration or Path(f"rh56_{args.side}_glove_calibration.json")
    side_label = args.side

    if args.recalibrate or not calibration_path.exists():
        input(f"Open your {side_label} hand, then press ENTER. ")
        opened = capture(receiver, "OPEN", args.calibration_seconds, finger_parts)
        print("Open features:", [round(x, 2) for x in opened])
        input(f"Close your {side_label} hand gently, then press ENTER. ")
        closed = capture(receiver, "CLOSED", args.calibration_seconds, finger_parts)
        print("Closed features:", [round(x, 2) for x in closed])

        # Whole-hand open/closed poses couple the two thumb degrees of
        # freedom. Capture them independently so thumb bend and thumb-base
        # rotation each get their own usable endpoints.
        input("Keep the thumb base neutral and extend only the thumb tip, then press ENTER. ")
        thumb_tip_open = capture(receiver, "THUMB TIP EXTENDED", args.calibration_seconds, finger_parts)
        input("Keep the thumb base neutral and bend only the thumb tip, then press ENTER. ")
        thumb_tip_closed = capture(receiver, "THUMB TIP BENT", args.calibration_seconds, finger_parts)
        input("Keep the thumb tip extended and hold the thumb base neutral, then press ENTER. ")
        thumb_rotation_open = capture(receiver, "THUMB BASE NEUTRAL", args.calibration_seconds, finger_parts)
        input("Keep the thumb tip extended and rotate the thumb base to its other endpoint, then press ENTER. ")
        thumb_rotation_closed = capture(receiver, "THUMB BASE ROTATED", args.calibration_seconds, finger_parts)

        # Feature order is [four fingers, thumb rotation, thumb bend].
        opened[4] = thumb_rotation_open[4]
        closed[4] = thumb_rotation_closed[4]
        opened[5] = thumb_tip_open[5]
        closed[5] = thumb_tip_closed[5]
        print("Thumb-specific calibration open:", [round(opened[4], 2), round(opened[5], 2)])
        print("Thumb-specific calibration closed:", [round(closed[4], 2), round(closed[5], 2)])
        save_calibration(calibration_path, opened, closed)
        print(f"Saved calibration to {calibration_path}")
    else:
        opened, closed = load_calibration(calibration_path)
        print(f"Loaded calibration from {calibration_path}")

    if args.debug_motion:
        print("Calibration open:", [round(x, 2) for x in opened])
        print("Calibration closed:", [round(x, 2) for x in closed])
        print("Calibration spans:", [round(c - o, 2) for o, c in zip(opened, closed)])

    if any(abs(c - o) < 1e-3 for o, c in zip(opened, closed)):
        print("Warning: one or more channels did not change during open/close calibration.")
        print("Thumb rotation is normally not calibrated by open/close and will remain at 500.")

    hand: Rh56Serial | None = None
    initial_actual: list[int] | None = None
    startup_closed = False
    if args.execute:
        hand = Rh56Serial(args.serial_port, args.baudrate, args.hand_id,
                          args.debug_serial, args.rs485, args.rs485_invert)
        hand.set_speed_and_force(args.speed, args.force)
        print(f"EXECUTE enabled: controlling RH56 on {args.serial_port}")
        if args.verify or args.startup_close:
            actual = hand.read_angles()
            if actual is None:
                raise RuntimeError("RH56 angle readback failed; refusing to send motion commands")
            print("Initial RH56 actual angles:", actual)
            initial_actual = actual
        if args.startup_close:
            if args.startup_close_seconds <= 0:
                raise ValueError("--startup-close-seconds must be positive")
            if args.startup_open_seconds <= 0:
                raise ValueError("--startup-open-seconds must be positive")
            open_target = [max(0, min(1000, value)) for value in args.startup_open_target]
            close_target = [max(0, min(1000, value)) for value in args.startup_close_target]
            open_steps = max(1, round(args.startup_open_seconds * max(1.0, args.send_hz)))
            print(f"Startup reset phase 1: opening to {open_target} in {args.startup_open_seconds:.2f}s")
            start = initial_actual or [0] * 6
            for step in range(1, open_steps + 1):
                alpha = step / open_steps
                command = [round(a + (b - a) * alpha) for a, b in zip(start, open_target)]
                hand.set_angles(command)
                time.sleep(args.startup_open_seconds / open_steps)

            # Keep the thumb open while the four long fingers close. This
            # avoids the thumb/index mechanism fighting during the reset.
            steps = max(1, round(args.startup_close_seconds * max(1.0, args.send_hz)))
            finger_target = close_target[:4] + open_target[4:6]
            print(f"Startup reset phase 2: closing fingers while holding thumb open at {open_target[4:6]}")
            for step in range(1, steps + 1):
                alpha = step / steps
                command = [round(a + (b - a) * alpha) for a, b in zip(open_target, finger_target)]
                hand.set_angles(command)
                time.sleep(args.startup_close_seconds / steps)

            close_deadline = time.monotonic() + args.startup_close_timeout
            last_close_actual: list[int] | None = None
            while time.monotonic() < close_deadline:
                actual = hand.read_angles()
                last_close_actual = actual
                if actual is not None and all(
                    abs(angle - target) <= args.startup_close_threshold
                    for angle, target in zip(actual[:4], close_target[:4])
                ):
                    break
                hand.set_angles(finger_target)
                time.sleep(1.0 / max(1.0, args.send_hz))
            else:
                raise RuntimeError(
                    "RH56 startup finger close timed out; last actual angles: "
                    f"{last_close_actual}. Target: {finger_target}"
                )

            # Only after the fingers are closed, ramp the thumb to its final
            # closed pose and verify all six joints.
            print("Startup reset phase 3: closing thumb")
            current = last_close_actual or finger_target
            for step in range(1, steps + 1):
                alpha = step / steps
                command = [round(a + (b - a) * alpha) for a, b in zip(current, close_target)]
                hand.set_angles(command)
                time.sleep(args.startup_close_seconds / steps)
            close_deadline = time.monotonic() + args.startup_close_timeout
            while time.monotonic() < close_deadline:
                actual = hand.read_angles()
                last_close_actual = actual
                if actual is not None and all(
                    abs(angle - target) <= args.startup_close_threshold
                    for angle, target in zip(actual, close_target)
                ):
                    break
                hand.set_angles(close_target)
                time.sleep(1.0 / max(1.0, args.send_hz))
            else:
                raise RuntimeError(
                    "RH56 startup thumb close timed out; last actual angles: "
                    f"{last_close_actual}. Target: {close_target}"
                )
            startup_closed = True
            print(f"Startup close complete; final actual angles: {last_close_actual}")
            input("Check the physical hand. Press ENTER to start glove teleoperation, or Ctrl+C to abort. ")
    else:
        print("DRY RUN: no serial port opened. Use --execute only for a safe hand test.")

    # Start rate limiting from the measured hand position. Starting from zero
    # can create an unnecessary jump or a long artificial ramp at startup.
    previous = ([0] * 6 if startup_closed else
                (list(initial_actual) if initial_actual is not None else [0] * 6))
    last_packet = time.monotonic()
    last_command = None
    next_send_time = time.monotonic()
    last_verify_time = time.monotonic()
    smoothed_target: list[float] | None = None
    last_motion_time = time.monotonic()
    try:
        while True:
            try:
                device = receiver.receive_device(timeout=0.5)
            except (TimeoutError, socket.timeout):
                if time.monotonic() - last_packet > args.timeout:
                    print("UDP timeout: no new hand command", flush=True)
                continue
            except (json.JSONDecodeError, UnicodeDecodeError) as exc:
                print(f"Ignoring malformed UDP packet: {exc}", file=sys.stderr)
                continue
            if device is None:
                continue
            last_packet = time.monotonic()
            features = _finger_features(device, finger_parts)
            target = to_angles(features, opened, closed)
            now = time.monotonic()
            if args.smooth_time <= 0:
                raise ValueError("--smooth-time must be positive")
            # Low-pass the glove-derived target before applying the safety
            # slew limit. This removes sensor jitter without adding a large
            # fixed delay.
            if smoothed_target is None:
                smoothed_target = [float(value) for value in target]
            else:
                alpha = 1.0 - math.exp(-max(0.0, now - last_motion_time) / args.smooth_time)
                smoothed_target = [
                    old + alpha * (float(new) - old)
                    for old, new in zip(smoothed_target, target)
                ]
            last_motion_time = now
            smooth_target_int = [round(value) for value in smoothed_target]
            command = rate_limit(smooth_target_int, previous, args.max_step)
            if now < next_send_time:
                continue
            next_send_time = now + 1.0 / max(0.1, args.send_hz)
            previous = command
            if command == last_command:
                continue
            if args.debug_motion:
                print("motion raw:", [round(x, 2) for x in features],
                      "target:", target, "command:", command, flush=True)
            if hand is not None:
                hand.set_angles(command)
                verify_interval = 0.25 if args.debug_motion else 1.0
                if (args.verify or args.debug_motion) and now - last_verify_time >= verify_interval:
                    actual = hand.read_angles()
                    last_verify_time = now
                    if actual is None:
                        raise RuntimeError("RH56 angle readback failed; stopping motion output")
                    print("actual:", actual, flush=True)
            last_command = command
            print("angles:", command, flush=True)
    except KeyboardInterrupt:
        print("\nStopping bridge")
    finally:
        if hand is not None:
            hand.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
