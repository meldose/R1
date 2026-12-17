#!/usr/bin/env python3
"""Whole-robot teleop: mocap body -> SONIC, mocap gloves -> both Dex3 hands.

Everything comes from one operator machine, --host:

  * Teleop Studio / GMR on --host retargets the body suit and publishes the
    SONIC Protocol v1 ``pose`` stream on tcp://<host>:--zmq-port (5556).
  * MotionStudio on --host sends the Raw device JSON (gloves) to this robot on
    UDP --udp-port (9999).  Packets from any other machine are ignored.

SONIC (../sonic/run_onboard.sh) already publishes rt/dex3/*/cmd itself every
control cycle, so a second Dex3 publisher would fight it for the fingers.
Instead this script sits between the host and SONIC as a relay:

    host pose stream --ZMQ--> relay (adds left/right_hand_joints) --ZMQ--> SONIC
    host glove UDP  -------->/

The hand targets use dex3_glove_bridge's calibration, open/closed mapping,
rate limit and grip-force cap (each finger stays within --max-error of its
measured position).  SONIC applies them as the only Dex3 writer.

The Dex3 units are mounted on the opposite wrists.  sdk_wrapper.HAND_CMD_TOPICS
owns that swap, and the relay follows it: the anatomical-left glove fills the
field for the unit whose topic sdk_wrapper names for the left wrist.

Example:
    python3 run_sonic_with_dex3.py --host 10.34.0.135              # real robot, eth0
    python3 run_sonic_with_dex3.py --host 10.34.0.135 --recalibrate
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import zmq

import dex3_glove_bridge as bridge

SIDES = ("left", "right")
HEADER_SIZE = 1280  # SONIC packed-message JSON header size
POSE_TOPIC = b"pose"
SONIC_DEBUG_PORT = 5557  # g1_deploy_onnx_ref binds tcp://*:5557 (--zmq-out-port default)
RUN_ONBOARD = Path(__file__).resolve().parents[1] / "sonic" / "run_onboard.sh"


def sonic_field(sdk_wrapper: Any, side: str) -> str:
    """SONIC hand field that reaches the given anatomical wrist.

    SONIC writes ``left_hand_joints`` to rt/dex3/left/cmd; sdk_wrapper says
    which of those topics drives each wrist.
    """
    unit = sdk_wrapper.HAND_CMD_TOPICS[side].split("/")[2]
    return f"{unit}_hand_joints"


def add_hand_fields(message: bytes, hands: dict[str, list[float]]) -> bytes:
    """Append 7-DOF f64 hand fields to a SONIC ``pose`` message.

    The message is topic + 1280-byte null-padded JSON header + field payloads
    in header order, so new fields go at the end of both.
    """
    body = message[len(POSE_TOPIC):]
    header = json.loads(body[:HEADER_SIZE].rstrip(b"\x00"))
    payload = body[HEADER_SIZE:]
    fields = [f for f in header["fields"] if f["name"] not in hands]
    if len(fields) != len(header["fields"]):
        return message  # the host already sends hand joints; do not mix sources
    extra = b""
    for name, q in hands.items():
        fields.append({"name": name, "dtype": "f64", "shape": [7]})
        extra += struct.pack("<7d", *q)
    header["fields"] = fields
    header_json = json.dumps(header, separators=(",", ":")).encode()
    if len(header_json) > HEADER_SIZE:
        raise ValueError(f"pose header too large with hand fields: {len(header_json)} bytes")
    return POSE_TOPIC + header_json.ljust(HEADER_SIZE, b"\x00") + payload + extra


class Hand:
    """Glove -> Dex3 target for one anatomical wrist, following dex3_glove_bridge."""

    def __init__(self, sdk_wrapper: Any, side: str, channels: list[dict[str, Any]] | None,
                 args: argparse.Namespace) -> None:
        self.side = side
        self.glove_side = side if not args.swap_gloves else ("right" if side == "left" else "left")
        self.channels = channels  # None: this wrist only holds its position
        self.field = sonic_field(sdk_wrapper, side)
        self.state = sdk_wrapper._Dex3(side)  # state subscriber only; never publishes
        self.opened, self.closed = bridge.hand_poses(sdk_wrapper, side, args.thumb0_range, args.thumb0_invert)
        self.args = args
        self.command: list[float] | None = None
        self.closure: list[float] | None = None
        self.last_packet = 0.0
        self.streaming = False

    def wait_for_state(self) -> bool:
        """Start from the measured position; False when this Dex3 is not connected."""
        self.command = self.state.wait_for_current_positions(timeout_s=2.0)
        return self.command is not None

    def update_glove(self, packet: Any, now: float) -> None:
        if self.channels is None:
            return
        signals = None
        if packet is not None:
            try:
                signals = bridge.read_signals(packet, self.glove_side, hands_only=False)
            except (TypeError, AttributeError):
                signals = None
        if signals is not None:
            if not self.streaming:
                print(f"[dex3] {self.glove_side} glove data received -> {self.side} wrist", flush=True)
            self.streaming = True
            self.last_packet = now
            raw = bridge.to_closure(signals, self.channels)
            a = self.args.filter_alpha
            self.closure = raw if self.closure is None else [c + a * (r - c) for c, r in zip(self.closure, raw)]
        elif self.streaming and now - self.last_packet > self.args.timeout:
            print(f"[dex3] {self.glove_side} glove timeout: holding the {self.side} hand", flush=True)
            self.streaming = False
            self.closure = None  # restart from the live glove, not the old sample

    def step(self, dt: float) -> list[float]:
        """Advance and return the command; holds when the glove or state is missing."""
        if self.streaming and self.closure is not None:
            actual = self.state._current_positions(max_age=0.25)
            if actual is not None:
                target = bridge.to_targets(self.closure, self.opened, self.closed)
                self.command = bridge.next_command(self.command, target, actual,
                                                   self.args.max_speed * dt, self.args.max_error)
        return self.command


class Relay(threading.Thread):
    """Forward the host's pose stream to SONIC with the glove hand joints added."""

    def __init__(self, args: argparse.Namespace, receiver: bridge.HostReceiver, hands: list[Hand]) -> None:
        super().__init__(daemon=True)
        self.args = args
        self.receiver = receiver
        self.hands = hands
        self.stop_event = threading.Event()
        ctx = zmq.Context.instance()
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.LINGER, 0)
        self.sub.setsockopt(zmq.SUBSCRIBE, POSE_TOPIC)
        self.sub.connect(f"tcp://{args.host}:{args.zmq_port}")
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.bind(f"tcp://127.0.0.1:{args.relay_port}")
        self.error: BaseException | None = None

    def run(self) -> None:
        try:
            self._loop()
        except BaseException as exc:  # surface relay faults in the main thread
            self.error = exc
            print(f"[relay] stopped: {exc!r}", file=sys.stderr, flush=True)

    def _loop(self) -> None:
        poller = zmq.Poller()
        poller.register(self.sub, zmq.POLLIN)
        last = time.monotonic()
        last_pose = 0.0
        body_streaming = False
        while not self.stop_event.is_set():
            ready = dict(poller.poll(5))
            now = time.monotonic()
            packet = self.receiver.poll_packet()
            for hand in self.hands:
                hand.update_glove(packet, now)

            if self.sub in ready:
                message = self.sub.recv()
                # Drain to the newest pose so the relay never adds lag.
                while self.sub.poll(0):
                    message = self.sub.recv()
                if not body_streaming:
                    print(f"[relay] body pose stream received from {self.args.host}:{self.args.zmq_port}", flush=True)
                    body_streaming = True
                last_pose = now
                dt = min(0.1, max(1e-3, now - last))
                last = now
                hand_q = {hand.field: hand.step(dt) for hand in self.hands}
                self.pub.send(add_hand_fields(message, hand_q) if hand_q else message)
            elif body_streaming and now - last_pose > 1.0:
                print("[relay] no body pose from the host for 1 s", flush=True)
                body_streaming = False

    def close(self) -> None:
        self.stop_event.set()
        self.join(timeout=1.0)
        self.sub.close()
        self.pub.close()


def load_or_calibrate(receiver: bridge.HostReceiver, glove_side: str, args: argparse.Namespace) -> list[dict[str, Any]]:
    path = Path(__file__).with_name(f"dex3_{glove_side}_glove_calibration.json")
    if args.recalibrate or not path.exists():
        print(f"\n=== Calibrating the {glove_side} glove ({path.name}) ===")
        channels = bridge.calibrate(receiver, glove_side, args.calibration_seconds, path, strict=False)
    else:
        channels = bridge.load_calibration(path)
        print(f"Loaded {glove_side} glove calibration from {path}")
    # A weak calibration warns instead of stopping, so the run still starts.
    return bridge.widen_flat_channels(channels)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Mocap body + gloves from --host -> SONIC + both Dex3 hands")
    p.add_argument("--host", required=True, help="Operator machine running MotionStudio and Teleop Studio")
    p.add_argument("--iface", default="eth0", help="Robot DDS interface (lo for sim)")
    p.add_argument("--zmq-port", type=int, default=5556, help="Teleop Studio pose publisher port on --host")
    p.add_argument("--relay-port", type=int, default=5558,
                   help="Local port SONIC subscribes to (not 5557: SONIC binds its debug output there)")
    p.add_argument("--udp-port", type=int, default=9999, help="UDP port MotionStudio sends the gloves to")
    p.add_argument("--model", choices=("release", "low_latency"), default="release")
    p.add_argument("--target", choices=("real", "sim"), default="real")
    p.add_argument("--zmq-conflate", action="store_true", help="Pass --zmq-conflate to SONIC")
    p.add_argument("--domain-id", type=int, default=0)
    p.add_argument("--hands", choices=("both", "left", "right", "none"), default="both",
                   help="Wrists driven by the gloves; the others hold their measured position")
    p.add_argument("--swap-gloves", action="store_true",
                   help="Drive each wrist from the opposite glove (mirror mode)")
    p.add_argument("--recalibrate", action="store_true", help="Recalibrate the driving gloves before starting")
    p.add_argument("--calibration-seconds", type=float, default=2.0)
    p.add_argument("--timeout", type=float, default=0.25, help="Hold a hand after this long without glove data")
    p.add_argument("--filter-alpha", type=float, default=0.25)
    p.add_argument("--max-speed", type=float, default=3.0, help="Dex3 target speed limit, rad/s")
    p.add_argument("--max-error", type=float, default=0.15,
                   help="Max commanded distance from the measured finger position, rad "
                        "(keep below sdk_wrapper.DEX3_STALL_ERROR_RAD)")
    p.add_argument("--thumb0-range", type=float, default=0.3)
    p.add_argument("--thumb0-invert", action="store_true")
    return p


def main() -> int:
    args = build_parser().parse_args()
    if not RUN_ONBOARD.exists():
        raise SystemExit(f"{RUN_ONBOARD} not found")
    if args.relay_port == SONIC_DEBUG_PORT:
        raise SystemExit(f"--relay-port {SONIC_DEBUG_PORT} is taken by SONIC's debug output (--zmq-out-port)")
    if args.relay_port == args.zmq_port and args.host in ("localhost", "127.0.0.1"):
        raise SystemExit("--relay-port must differ from --zmq-port when the host is local")

    receiver = bridge.HostReceiver(args.host, args.udp_port)
    print(f"Listening for glove Raw JSON from {receiver.host_ip} on UDP {args.udp_port}")

    sdk_wrapper = bridge.import_sdk_wrapper()
    if args.max_error >= sdk_wrapper.DEX3_STALL_ERROR_RAD:
        raise SystemExit(f"--max-error must stay below {sdk_wrapper.DEX3_STALL_ERROR_RAD} rad")
    sdk_wrapper.ensure_channel_factory(args.domain_id, args.iface)

    driven = SIDES if args.hands == "both" else () if args.hands == "none" else (args.hands,)
    # A wrist whose Dex3 sends no state is left out entirely: no glove
    # calibration and no hand field in the relayed stream.
    hands = []
    for side in SIDES:
        hand = Hand(sdk_wrapper, side, None, args)
        if hand.wait_for_state():
            hands.append(hand)
        else:
            print(f"WARNING: no Dex3 state for the {side} wrist ({sdk_wrapper.HAND_STATE_TOPICS[side]}); "
                  "ignoring that hand", flush=True)
    for hand in hands:
        if hand.side in driven:
            hand.channels = load_or_calibrate(receiver, hand.glove_side, args)
    if not hands:
        print("WARNING: no Dex3 hand connected; running SONIC body control only", flush=True)
    for hand in hands:
        role = f"{hand.glove_side} glove" if hand.channels else "hold"
        print(f"{hand.side} wrist: {role} -> SONIC {hand.field} "
              f"(start q={[round(q, 3) for q in hand.command]})")

    # Ask for run_onboard.sh's confirmation here, before the relay thread
    # starts printing over the prompt, and tell it the operator already agreed.
    env = os.environ.copy()
    if args.target == "real" and env.get("G1_DEPLOY_CONFIRMED") != "1":
        print("\nREAL ROBOT CONTROL: keep the G1 suspended and keep an emergency stop operator present.")
        if input("Type RUN (then ENTER) to launch the controller: ").strip() != "RUN":
            print("Cancelled.")
            return 0
        env["G1_DEPLOY_CONFIRMED"] = "1"

    relay = Relay(args, receiver, hands)
    relay.start()
    print(f"Relay: tcp://{args.host}:{args.zmq_port} + gloves -> tcp://127.0.0.1:{args.relay_port}")

    cmd = [str(RUN_ONBOARD), args.iface, "127.0.0.1", str(args.relay_port), args.model, args.target]
    if args.zmq_conflate:
        cmd.append("--zmq-conflate")
    print("Starting SONIC:", " ".join(cmd), flush=True)

    # Ctrl+C reaches SONIC through the shared process group; let it shut down
    # itself (damping) while this process keeps relaying until it exits.  A
    # no-op handler, not SIG_IGN: an ignored signal would be inherited by SONIC.
    signal.signal(signal.SIGINT, lambda *_: None)
    try:
        code = subprocess.call(cmd, env=env)
    finally:
        relay.close()
    if relay.error is not None:
        print(f"Relay failed during the run: {relay.error!r}", file=sys.stderr)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
