"""Read-only RH56 force/current/status monitor.

This program only sends register-read frames. It never writes angle, speed,
force, calibration, or gesture registers.

Examples:
    py rh56_tactile_monitor.py --serial-port COM7
    py rh56_tactile_monitor.py --side both --serial-port-left COM7 --serial-port-right COM8
"""

from __future__ import annotations

import argparse
import json
import sys
import time


class RH56ReadOnly:
    HEADER = (0xEB, 0x90)
    CMD_READ = 0x11

    REGISTERS = {
        "angle": (1546, 12),
        "force": (1582, 12),
        "current": (1594, 12),
        "error": (1606, 6),
        "status": (1612, 6),
        "temperature": (1618, 6),
    }

    def __init__(self, port: str, baudrate: int, hand_id: int, timeout: float) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pyserial is required: python -m pip install pyserial") from exc
        self.serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=timeout,
            write_timeout=timeout,
        )
        self.hand_id = hand_id

    def close(self) -> None:
        self.serial.close()

    def read_register(self, address: int, length: int) -> list[int]:
        frame = [*self.HEADER, self.hand_id, 0x04, self.CMD_READ,
                 address & 0xFF, (address >> 8) & 0xFF, length]
        frame.append(sum(frame[2:]) & 0xFF)
        self.serial.reset_input_buffer()
        self.serial.write(bytes(frame))
        self.serial.flush()

        response = bytearray()
        deadline = time.monotonic() + 0.75
        valid_headers = (bytes(self.HEADER), bytes(reversed(self.HEADER)))
        while time.monotonic() < deadline:
            chunk = self.serial.read(1)
            if not chunk:
                continue
            response.extend(chunk)
            while len(response) >= 2 and bytes(response[:2]) not in valid_headers:
                del response[0]
            if len(response) >= 4 and len(response) >= 4 + response[3]:
                break

        if len(response) < 8 or bytes(response[:2]) not in valid_headers:
            raise RuntimeError(f"invalid/no response from RH56 on {self.serial.port}")
        payload_length = response[3] - 3
        if payload_length < length or len(response) < 7 + payload_length:
            raise RuntimeError(f"short RH56 response from {self.serial.port}: {response.hex(' ')}")
        return list(response[7:7 + length])

    def snapshot(self) -> dict[str, list[int]]:
        result: dict[str, list[int]] = {}
        for name, (address, length) in self.REGISTERS.items():
            raw = self.read_register(address, length)
            if name in {"angle", "force", "current"}:
                result[name] = [
                    int.from_bytes(bytes(raw[2 * i:2 * i + 2]), "little", signed=(name == "force"))
                    for i in range(6)
                ]
            else:
                result[name] = raw
        return result


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Read-only RH56 force/tactile-related monitor")
    p.add_argument("--side", choices=("left", "right", "both"), default="left")
    p.add_argument("--serial-port", default="COM7")
    p.add_argument("--serial-port-left")
    p.add_argument("--serial-port-right")
    p.add_argument("--baudrate", type=int, default=115200)
    p.add_argument("--hand-id", type=int, default=1)
    p.add_argument("--interval", type=float, default=0.2,
                   help="Seconds between snapshots; default 0.2 (5 Hz)")
    p.add_argument("--contact-threshold", type=int, default=50,
                   help="Force above this value is shown as contact/red; default 50 g")
    p.add_argument("--json", action="store_true", dest="json_output",
                   help="Print one JSON object per line")
    return p


def clear_screen() -> None:
    # ANSI clear-screen works in current Windows PowerShell/Terminal and
    # avoids launching cls on every update.
    sys.stdout.write("\x1b[2J\x1b[H")


def print_snapshot(label: str, snapshot: dict[str, list[int]],
                   threshold: int, json_output: bool) -> None:
    if json_output:
        print(json.dumps({"hand": label, **snapshot}, separators=(",", ":")), flush=True)
        return
    green = "\x1b[32m"
    red = "\x1b[31m"
    reset = "\x1b[0m"
    names = ("Little", "Ring", "Middle", "Index", "Thumb bend", "Thumb rotation")
    print(f"RH56 {label} force monitor | contact threshold: > {threshold} g\n")
    for name, value in zip(names, snapshot["force"]):
        colour = red if value > threshold else green
        state = "CONTACT" if value > threshold else "clear"
        print(f"{name:<14} {colour}{value:>6} g  {state}{reset}")


def main() -> int:
    args = parser().parse_args()
    if args.interval <= 0:
        raise ValueError("--interval must be positive")

    if args.side == "both":
        if not args.serial_port_left or not args.serial_port_right:
            raise ValueError("--side both requires --serial-port-left and --serial-port-right")
        ports = {"left": args.serial_port_left, "right": args.serial_port_right}
    else:
        ports = {args.side: args.serial_port}

        hands: dict[str, RH56ReadOnly] = {}
    try:
        for side, port in ports.items():
            hands[side] = RH56ReadOnly(port, args.baudrate, args.hand_id, timeout=0.2)
        print("Read-only RH56 monitor started. Press Ctrl+C to stop.", flush=True)
        while True:
            started = time.monotonic()
            snapshots: dict[str, dict[str, list[int]]] = {}
            for side, hand in hands.items():
                try:
                    snapshots[side] = hand.snapshot()
                except Exception as exc:
                    snapshots[side] = {"force": []}
                    print(f"{side}: ERROR: {exc}", file=sys.stderr, flush=True)
            if not args.json_output:
                clear_screen()
                print("Read-only RH56 force monitor | Ctrl+C to stop\n", flush=True)
            for side, snapshot in snapshots.items():
                if snapshot["force"]:
                    print_snapshot(side, snapshot, args.contact_threshold, args.json_output)
            time.sleep(max(0.0, args.interval - (time.monotonic() - started)))
    except KeyboardInterrupt:
        print("\nMonitor stopped.", flush=True)
    finally:
        for hand in hands.values():
            hand.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
