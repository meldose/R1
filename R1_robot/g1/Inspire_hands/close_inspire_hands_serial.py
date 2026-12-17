#!/usr/bin/env python3
"""Slowly close one or both Inspire hands over RS485 (USB serial).

The ramp starts from each hand's *measured* finger angles, so the hand does not
jump if it is not fully open. Both hands are ramped together.

Examples:
    python3 close_inspire_hands_serial.py                 # both hands, 4 s
    python3 close_inspire_hands_serial.py --hand left
    python3 close_inspire_hands_serial.py --duration-s 8 --force 200
    python3 close_inspire_hands_serial.py --dry-run
"""
from __future__ import annotations

import argparse
import time
from contextlib import ExitStack

from inspire_serial_common import (
    ANGLE_SET_REGISTER,
    CLEAR_ERROR_REGISTER,
    FORCE_SET_REGISTER,
    HAND_CLOSE_TARGET,
    HAND_OPEN_TARGET,
    SPEED_SET_REGISTER,
    SerialHand,
    _nonnegative_float,
    _nonnegative_int,
    _positive_int,
    clamp_register,
    interpolate,
    normalize_hands,
)

ANGLE_ACT_REGISTER = 1546  # measured angles, 6 x int16 (little, ring, middle, index, thumb bend, thumb rotation)

DEFAULT_PORTS = {"right": "/dev/inspire_right", "left": "/dev/inspire_left"}


def read_registers(hand: SerialHand, address: int, count: int) -> list[int] | None:
    """Read `count` int16 registers. Returns None if the hand does not answer."""
    if hand.ser is None:
        raise RuntimeError("Serial port is not connected")
    nbytes = count * 2
    frame = [0xEB, 0x90, hand.hand_id, 0x04, 0x11, address & 0xFF, (address >> 8) & 0xFF, nbytes]
    frame.append(sum(frame[2:]) & 0xFF)

    hand.ser.reset_input_buffer()
    hand.ser.write(bytes(frame))
    hand.ser.flush()
    reply = b""
    deadline = time.monotonic() + 0.3
    while len(reply) < 8 + nbytes and time.monotonic() < deadline:
        reply += hand.ser.read(8 + nbytes - len(reply))  # 90 EB id len 11 addrL addrH data... sum
    if len(reply) < 8 + nbytes or reply[:2] != b"\x90\xeb":
        return None
    data = reply[7 : 7 + nbytes]
    return [int.from_bytes(data[i : i + 2], "little", signed=True) for i in range(0, nbytes, 2)]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Slowly close Inspire hands over serial (RS485).")
    parser.add_argument("--hand", choices=("left", "right", "both"), default="both")
    parser.add_argument("--right-port", default=DEFAULT_PORTS["right"], help="TTY device for the right hand.")
    parser.add_argument("--left-port", default=DEFAULT_PORTS["left"], help="TTY device for the left hand.")
    parser.add_argument("--right-id", type=_nonnegative_int, default=1)
    parser.add_argument("--left-id", type=_nonnegative_int, default=1)
    parser.add_argument("--baudrate", type=_positive_int, default=115200)
    parser.add_argument("--duration-s", type=_nonnegative_float, default=4.0, help="Time for the full close ramp.")
    parser.add_argument("--rate-hz", type=_positive_int, default=20, help="Setpoint update rate during the ramp.")
    parser.add_argument("--speed", type=_nonnegative_int, default=300, help="Hand speed limit, 0-1000.")
    parser.add_argument("--force", type=_nonnegative_int, default=300, help="Hand force limit, 0-1000.")
    parser.add_argument("--dry-run", action="store_true", help="Print setpoints without opening the serial ports.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    sides = normalize_hands(args.hand)
    ports = {"right": args.right_port, "left": args.left_port}
    ids = {"right": args.right_id, "left": args.left_id}
    target = list(HAND_CLOSE_TARGET)

    with ExitStack() as stack:
        hands: dict[str, SerialHand] = {}
        start: dict[str, list[int]] = {}

        for side in sides:
            if args.dry_run:
                start[side] = list(HAND_OPEN_TARGET)
                continue
            hand = stack.enter_context(
                SerialHand(ports[side], baudrate=args.baudrate, hand_id=ids[side], timeout_s=0.1)
            )
            measured = None
            for _attempt in range(5):  # the hand can be briefly busy; retry before giving up
                measured = read_registers(hand, ANGLE_ACT_REGISTER, 6)
                if measured is not None:
                    break
                time.sleep(0.2)
            if measured is None:
                print(f"{side}: no reply on {ports[side]} (id {ids[side]}), skipping this hand")
                continue
            hand.write_single_register(CLEAR_ERROR_REGISTER, 1)
            hand.write_registers(SPEED_SET_REGISTER, [clamp_register(args.speed)] * 6)
            hand.write_registers(FORCE_SET_REGISTER, [clamp_register(args.force)] * 6)
            hands[side] = hand
            start[side] = [clamp_register(v) for v in measured]

        if not start:
            raise SystemExit("No hand responded; nothing to do.")

        for side, angles in start.items():
            print(f"{side}: closing {angles} -> {target} over {args.duration_s:.1f} s")

        steps = max(1, round(args.duration_s * args.rate_hz))
        period = args.duration_s / steps
        t_next = time.monotonic()
        try:
            for step in range(1, steps + 1):
                alpha = step / steps
                for side in start:
                    setpoint = interpolate(start[side], target, alpha)
                    if args.dry_run:
                        print(f"{side}: step {step}/{steps} target={setpoint}")
                    else:
                        hands[side].write_registers(ANGLE_SET_REGISTER, setpoint)
                t_next += period
                time.sleep(max(0.0, t_next - time.monotonic()))
        except KeyboardInterrupt:
            print("\nInterrupted: hands hold their last setpoint.")
            return

        if not args.dry_run:
            time.sleep(0.5)
            for side, hand in hands.items():
                print(f"{side}: measured {read_registers(hand, ANGLE_ACT_REGISTER, 6)}")
        print("Done.")


if __name__ == "__main__":
    main()
