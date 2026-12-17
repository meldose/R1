#!/usr/bin/env python3
"""Whole-robot teleop: mocap body -> SONIC, mocap gloves -> both Inspire RH56 hands.

Everything comes from one operator machine, --host:

  * Teleop Studio / GMR on --host retargets the body suit and publishes the
    SONIC Protocol v1 ``pose`` stream on tcp://<host>:--zmq-port (5556).
    SONIC (../sonic/run_onboard.sh) subscribes to it directly.
  * MotionStudio on --host sends the Raw device JSON (gloves) to this robot on
    UDP --udp-port (9999).  Packets from any other machine are ignored.

Unlike the Dex3 hands, SONIC never writes to the Inspire hands, so no relay is
needed: this process drives them itself while SONIC runs as a child process.

    host pose stream --ZMQ--------------------------------> SONIC -> body
    host glove UDP  --> rh56_glove_bridge mapping --serial (or Modbus TCP)--> RH56

The glove-to-hand mapping is rh56_glove_bridge's: the same calibration files
(rh56_<side>_glove_calibration.json), feature extraction, per-channel
direction, smoothing, per-command step limit and startup open/close check.

Hands are reached over USB-RS485 with academy/sdk_wrapper.py's serial link, on
its udev ports (/dev/inspire_left, /dev/inspire_right) by default, or over the
legacy Modbus TCP adapters with --transport modbus (../../Inspire_hands
addresses: right 192.168.123.210, left 192.168.123.211).  A hand that does not
answer is skipped.

Example:
    python3 run_sonic_with_rh56.py --host 10.34.0.135
    python3 run_sonic_with_rh56.py --host 10.34.0.135 --recalibrate --hands right
    python3 run_sonic_with_rh56.py --host 10.34.0.135 --transport modbus
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import dex3_glove_bridge  # HostReceiver: UDP from one host only, newest packet
import rh56_glove_bridge as bridge

SIDES = ("left", "right")
HERE = Path(__file__).resolve().parent
RUN_ONBOARD = HERE.parent / "sonic" / "run_onboard.sh"
sys.path.insert(0, str(HERE.parents[1] / "Inspire_hands"))
sys.path.insert(0, str(HERE.parents[1] / "academy"))
import inspire_sdk  # noqa: E402  (ModbusTcp and the hand addresses)
import sdk_wrapper  # noqa: E402  (Inspire serial link and udev port names; no robot connection on import)

ANGLE_ACTUAL_REGISTER = bridge.Rh56Serial.ANGLE_ACTUAL
CLEAR_ERROR_REGISTER = 1004


class Rh56Modbus:
    """RH56 over Modbus TCP with the same interface as rh56_glove_bridge.Rh56Serial."""

    def __init__(self, host: str, port: int, unit_id: int, timeout: float = 0.5) -> None:
        self.client = inspire_sdk.ModbusTcp(host, port, unit_id, timeout)
        self.client.connect()
        self.client.write_single_register(CLEAR_ERROR_REGISTER, 1)

    def set_angles(self, angles: list[int]) -> None:
        self.client.write_registers(bridge.Rh56Serial.ANGLE_SET, [max(0, min(1000, int(a))) for a in angles])

    def set_speed_and_force(self, speed: int, force: int) -> None:
        self.client.write_registers(bridge.Rh56Serial.SPEED_SET, [speed] * 6)
        self.client.write_registers(bridge.Rh56Serial.FORCE_SET, [force] * 6)

    def read_angles(self) -> list[int] | None:
        try:
            return self.client.read_holding_registers(ANGLE_ACTUAL_REGISTER, 6)
        except (OSError, RuntimeError):
            return None

    def close(self) -> None:
        self.client.close()


class Rh56SdkSerial:
    """RH56 over USB-RS485 through sdk_wrapper's link, with rh56_glove_bridge.Rh56Serial's interface."""

    REG = sdk_wrapper.INSPIRE_REG

    def __init__(self, port: str, baudrate: int, hand_id: int) -> None:
        self.link = sdk_wrapper._InspireSerialLink(port, hand_id=hand_id, baudrate=baudrate)
        self.link.write_words(self.REG["clear_error"], [1])

    def set_angles(self, angles: list[int]) -> None:
        self.link.write_words(self.REG["angle_set"], [max(0, min(1000, int(a))) for a in angles])

    def set_speed_and_force(self, speed: int, force: int) -> None:
        self.link.write_words(self.REG["speed_set"], [speed] * 6)
        self.link.write_words(self.REG["force_set"], [force] * 6)

    def read_angles(self) -> list[int] | None:
        try:
            return sdk_wrapper._int16s(self.link.read_bytes(self.REG["angle_act"], 12))
        except (OSError, TimeoutError, ValueError):
            return None

    def close(self) -> None:
        self.link.close()


def open_hand(side: str, args: argparse.Namespace) -> tuple[Any, str]:
    """Connect to one RH56; raises when it does not answer."""
    if args.transport == "serial":
        port = (args.serial_port_left if side == "left" else args.serial_port_right) \
            or sdk_wrapper.INSPIRE_SERIAL_PORTS[side]
        hand = Rh56SdkSerial(port, args.baudrate, args.hand_id)
        where = port
    else:
        config = inspire_sdk.HAND_CONFIGS[side]
        host = (args.left_ip if side == "left" else args.right_ip) or config.ip
        hand = Rh56Modbus(host, config.port, config.unit_id)
        where = f"{host}:{config.port}"
    try:
        hand.set_speed_and_force(args.speed, args.force)
        if hand.read_angles() is None:
            raise RuntimeError("angle readback failed")
    except BaseException:
        hand.close()
        raise
    return hand, where


class SideReceiver:
    """rh56_glove_bridge.capture() reads through receive_device(); pick one glove."""

    def __init__(self, gloves: "GloveReader", side: str) -> None:
        self.gloves, self.side = gloves, side

    def receive_device(self, timeout: float | None = None) -> dict[str, Any] | None:
        deadline = time.monotonic() + (timeout or 0.5)
        while time.monotonic() < deadline:
            device = self.gloves.read_device(self.side)
            if device is not None:
                return device
            time.sleep(0.005)
        return None


class GloveReader:
    """The one reader of the glove socket; hands take the newest device per side."""

    def __init__(self, host: str, port: int) -> None:
        self.receiver = dex3_glove_bridge.HostReceiver(host, port)
        self.host_ip = self.receiver.host_ip
        self.warned_unlabelled = False

    def read_devices(self) -> dict[str, dict[str, Any]]:
        packet = self.receiver.poll_packet()
        if not isinstance(packet, dict):
            return {}
        devices = [d for d in packet.get("deviceList", []) or []
                   if isinstance(d, dict) and d.get("deviceType") == "hand"]
        out: dict[str, dict[str, Any]] = {}
        for device in devices:
            side = bridge.device_side(device)
            if side is not None:
                out.setdefault(side, device)
        if not out and len(devices) == 1:
            # A single glove without a side label serves whichever side asks.
            if not self.warned_unlabelled:
                print("[rh56] glove packet has no left/right label; using it for every driven hand", flush=True)
                self.warned_unlabelled = True
            out = {side: devices[0] for side in SIDES}
        return out

    def read_device(self, side: str) -> dict[str, Any] | None:
        return self.read_devices().get(side)


def load_or_calibrate(gloves: GloveReader, glove_side: str, args: argparse.Namespace) -> tuple[list[float], list[float]]:
    """rh56_glove_bridge's calibration file, or its interactive six-pose calibration."""
    path = HERE / f"rh56_{glove_side}_glove_calibration.json"
    if not args.recalibrate and path.exists():
        opened, closed = bridge.load_calibration(path)
        print(f"Loaded {glove_side} glove calibration from {path}")
    else:
        print(f"\n=== Calibrating the {glove_side} glove ({path.name}) ===")
        receiver = SideReceiver(gloves, glove_side)
        parts = bridge.finger_parts_for_side(glove_side)
        seconds = args.calibration_seconds
        input(f"Open your {glove_side} hand, then press ENTER. ")
        opened = bridge.capture(receiver, "OPEN", seconds, parts)
        input(f"Close your {glove_side} hand gently, then press ENTER. ")
        closed = bridge.capture(receiver, "CLOSED", seconds, parts)
        input("Keep the thumb base neutral and extend only the thumb tip, then press ENTER. ")
        tip_open = bridge.capture(receiver, "THUMB TIP EXTENDED", seconds, parts)
        input("Keep the thumb base neutral and bend only the thumb tip, then press ENTER. ")
        tip_closed = bridge.capture(receiver, "THUMB TIP BENT", seconds, parts)
        input("Keep the thumb tip extended and hold the thumb base neutral, then press ENTER. ")
        rot_open = bridge.capture(receiver, "THUMB BASE NEUTRAL", seconds, parts)
        input("Keep the thumb tip extended and rotate the thumb base to its other endpoint, then press ENTER. ")
        rot_closed = bridge.capture(receiver, "THUMB BASE ROTATED", seconds, parts)
        # Feature order is [four fingers, thumb rotation, thumb bend], as in the bridge.
        opened[4], closed[4] = rot_open[4], rot_closed[4]
        opened[5], closed[5] = tip_open[5], tip_closed[5]
        bridge.save_calibration(path, opened, closed)
        print(f"Saved calibration to {path}")
    flat = [bridge.FINGER_NAMES[i] for i, (o, c) in enumerate(zip(opened, closed)) if abs(c - o) < 1e-3]
    if flat:
        print(f"WARNING: {glove_side} glove channels {flat} did not change during calibration; they stay at 500")
    return opened, closed


class Hand:
    """Glove -> RH56 angles for one wrist, following rh56_glove_bridge's single-hand loop."""

    def __init__(self, side: str, device: Any, where: str, args: argparse.Namespace) -> None:
        self.side, self.device, self.where, self.args = side, device, where, args
        self.glove_side = side if not args.swap_gloves else ("right" if side == "left" else "left")
        self.calibration: tuple[list[float], list[float]] | None = None  # None: hold position
        self.previous: list[int] = device.read_angles() or [0] * 6
        self.smoothed: list[float] | None = None
        self.glove: dict[str, Any] | None = None
        self.glove_time = 0.0
        self.lock = threading.Lock()
        self.error: BaseException | None = None

    def feed(self, device: dict[str, Any], now: float) -> None:
        with self.lock:
            self.glove, self.glove_time = device, now

    def run(self, stop: threading.Event) -> None:
        try:
            self._loop(stop)
        except BaseException as exc:  # the other hand and SONIC keep running
            self.error = exc
            print(f"[rh56] {self.side} hand stopped: {exc!r}; it holds its last position", file=sys.stderr, flush=True)

    def _loop(self, stop: threading.Event) -> None:
        args = self.args
        opened, closed = self.calibration
        period = 1.0 / max(0.1, args.send_hz)
        streaming = False
        last_motion = time.monotonic()
        last_command: list[int] | None = None
        last_verify = time.monotonic()
        while not stop.wait(period):
            now = time.monotonic()
            with self.lock:
                device, seen = self.glove, self.glove_time
            if device is None or now - seen > args.timeout:
                if streaming:
                    print(f"[rh56] {self.glove_side} glove timeout: holding the {self.side} hand", flush=True)
                    streaming = False
                    self.smoothed = None  # restart from the live glove, not the old sample
                continue
            if not streaming:
                print(f"[rh56] {self.glove_side} glove data received -> {self.side} hand", flush=True)
                streaming = True
            target = bridge.to_angles(bridge._finger_features(device, bridge.finger_parts_for_side(self.glove_side)),
                                      opened, closed)
            if self.smoothed is None:
                self.smoothed = [float(v) for v in target]
            else:
                alpha = 1.0 - math.exp(-max(0.0, now - last_motion) / args.smooth_time)
                self.smoothed = [old + alpha * (float(new) - old) for old, new in zip(self.smoothed, target)]
            last_motion = now
            command = bridge.rate_limit([round(v) for v in self.smoothed], self.previous, args.max_step)
            self.previous = command
            if command == last_command:
                continue
            self.device.set_angles(command)
            last_command = command
            if args.debug_motion:
                print(f"[rh56] {self.side} target={target} command={command}", flush=True)
            if args.verify and now - last_verify >= 1.0:
                last_verify = now
                actual = self.device.read_angles()
                if actual is None:
                    raise RuntimeError("angle readback failed; stopping this hand")
                print(f"[rh56] {self.side} actual={actual}", flush=True)


class Gloves(threading.Thread):
    """Distribute glove packets to the hands, then let each hand send at its own rate."""

    def __init__(self, reader: GloveReader, hands: list[Hand]) -> None:
        super().__init__(daemon=True)
        self.reader, self.hands = reader, hands
        self.stop_event = threading.Event()
        self.threads = [threading.Thread(target=h.run, args=(self.stop_event,), daemon=True)
                        for h in hands if h.calibration is not None]

    def run(self) -> None:
        for thread in self.threads:
            thread.start()
        while not self.stop_event.wait(0.005):
            devices = self.reader.read_devices()
            if devices:
                now = time.monotonic()
                for hand in self.hands:
                    device = devices.get(hand.glove_side)
                    if device is not None:
                        hand.feed(device, now)

    def close(self) -> None:
        self.stop_event.set()
        self.join(timeout=1.0)
        for thread in self.threads:
            thread.join(timeout=1.0)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Mocap body + gloves from --host -> SONIC + both Inspire RH56 hands")
    p.add_argument("--host", required=True, help="Operator machine running MotionStudio and Teleop Studio")
    p.add_argument("--iface", default="eth0", help="Robot DDS interface (lo for sim)")
    p.add_argument("--zmq-port", type=int, default=5556, help="Teleop Studio pose publisher port on --host")
    p.add_argument("--glove-host", default=None,
                   help="MotionStudio machine sending the glove UDP, when it is not --host")
    p.add_argument("--udp-port", type=int, default=9999, help="UDP port MotionStudio sends the gloves to")
    p.add_argument("--model", choices=("release", "low_latency"), default="release")
    p.add_argument("--target", choices=("real", "sim"), default="real")
    p.add_argument("--zmq-conflate", action="store_true", help="Pass --zmq-conflate to SONIC")
    p.add_argument("--domain-id", type=int, default=0, help="Accepted for the dashboard; SONIC uses its own")
    p.add_argument("--hands", choices=("both", "left", "right", "none"), default="both",
                   help="Hands driven by the gloves; the others are not commanded")
    p.add_argument("--swap-gloves", action="store_true", help="Drive each hand from the opposite glove (mirror mode)")
    p.add_argument("--transport", choices=("serial", "modbus"), default="serial",
                   help="serial: USB-RS485 via academy/sdk_wrapper.py (default); modbus: legacy Ethernet adapters")
    p.add_argument("--left-ip", default=None, help=f"Left hand Modbus address (default {inspire_sdk.HAND_CONFIGS['left'].ip})")
    p.add_argument("--right-ip", default=None, help=f"Right hand Modbus address (default {inspire_sdk.HAND_CONFIGS['right'].ip})")
    p.add_argument("--serial-port-left", default=None,
                   help=f"default {sdk_wrapper.INSPIRE_SERIAL_PORTS['left']} (udev name)")
    p.add_argument("--serial-port-right", default=None,
                   help=f"default {sdk_wrapper.INSPIRE_SERIAL_PORTS['right']} (udev name)")
    p.add_argument("--baudrate", type=int, default=sdk_wrapper.INSPIRE_SERIAL_BAUD)
    p.add_argument("--hand-id", type=int, default=sdk_wrapper.INSPIRE_SERIAL_ID)
    p.add_argument("--recalibrate", action="store_true", help="Recalibrate the driving gloves before starting")
    p.add_argument("--calibration-seconds", type=float, default=2.0)
    p.add_argument("--max-step", type=int, default=100, help="Maximum RH56 angle units per command")
    p.add_argument("--speed", type=int, default=200,
                   help="RH56 speed register (0..1000; ~8 angle units/s per unit, so 200 = full stroke in ~0.6 s)")
    p.add_argument("--force", type=int, default=150, help="RH56 force limit register (0..1000)")
    p.add_argument("--timeout", type=float, default=0.25, help="Hold a hand after this long without glove data")
    p.add_argument("--send-hz", type=float, default=10.0, help="RH56 command rate per hand")
    p.add_argument("--smooth-time", type=float, default=0.12, help="Target smoothing time constant, s")
    p.add_argument("--verify", action="store_true", help="Read back the angles once per second; stop a hand on failure")
    p.add_argument("--debug-motion", action="store_true")
    # rh56_glove_bridge.startup_reset_hand reads these.
    p.add_argument("--no-startup-close", dest="startup_close", action="store_false", default=True,
                   help="Skip the startup open/close check of each hand")
    p.add_argument("--startup-close-seconds", type=float, default=4.0)
    p.add_argument("--startup-close-timeout", type=float, default=15.0)
    p.add_argument("--startup-open-seconds", type=float, default=2.0)
    p.add_argument("--startup-open-target", nargs=6, type=int, default=bridge.RH56_OPEN_TARGET)
    p.add_argument("--startup-close-threshold", type=int, default=25)
    p.add_argument("--startup-close-target", nargs=6, type=int, default=bridge.RH56_CLOSED_TARGET)
    return p


def main() -> int:
    args = build_parser().parse_args()
    if not RUN_ONBOARD.exists():
        raise SystemExit(f"{RUN_ONBOARD} not found")
    if args.smooth_time <= 0:
        raise SystemExit("--smooth-time must be positive")

    gloves = GloveReader(args.glove_host or args.host, args.udp_port)
    print(f"Listening for glove Raw JSON from {gloves.host_ip} on UDP {args.udp_port}")

    driven = SIDES if args.hands == "both" else () if args.hands == "none" else (args.hands,)
    hands: list[Hand] = []
    try:
        for side in SIDES:
            if side not in driven:
                continue
            try:
                device, where = open_hand(side, args)
            except Exception as exc:  # noqa: BLE001 - a missing hand is skipped, not fatal
                print(f"WARNING: no RH56 {side} hand ({exc}); ignoring that hand", flush=True)
                continue
            hands.append(Hand(side, device, where, args))
        for hand in hands:
            hand.calibration = load_or_calibrate(gloves, hand.glove_side, args)
        if not hands:
            print("WARNING: no RH56 hand connected; running SONIC body control only", flush=True)
        for hand in hands:
            print(f"{hand.side} hand ({hand.where}): {hand.glove_side} glove, start angles {hand.previous}")

        env = os.environ.copy()
        if args.target == "real" and env.get("G1_DEPLOY_CONFIRMED") != "1":
            print("\nREAL ROBOT CONTROL: keep the G1 suspended and keep an emergency stop operator present.")
            if input("Type RUN (then ENTER) to launch the controller: ").strip() != "RUN":
                print("Cancelled.")
                return 0
            env["G1_DEPLOY_CONFIRMED"] = "1"

        if args.startup_close and hands:
            for hand in hands:
                hand.previous = bridge.startup_reset_hand(hand.device, args, f"{hand.side.capitalize()} RH56", hand.previous)
            input("Check the physical hands. Press ENTER to start the controller and glove teleoperation, or Ctrl+C to abort. ")

        workers = Gloves(gloves, hands)
        workers.start()
        cmd = [str(RUN_ONBOARD), args.iface, args.host, str(args.zmq_port), args.model, args.target]
        if args.zmq_conflate:
            cmd.append("--zmq-conflate")
        print("Starting SONIC:", " ".join(cmd), flush=True)

        # Ctrl+C reaches SONIC through the shared process group; let it shut down
        # itself (damping) while the hands keep following until it exits.  A
        # no-op handler, not SIG_IGN: an ignored signal would be inherited by SONIC.
        signal.signal(signal.SIGINT, lambda *_: None)
        try:
            code = subprocess.call(cmd, env=env)
        finally:
            workers.close()
        for hand in hands:
            if hand.error is not None:
                print(f"The {hand.side} hand failed during the run: {hand.error!r}", file=sys.stderr)
        return code
    except KeyboardInterrupt:
        print("\nStopped before SONIC started.")
        return 130
    finally:
        for hand in hands:
            hand.device.close()


if __name__ == "__main__":
    raise SystemExit(main())
