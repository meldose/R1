"""MotionStudio Raw UDP JSON -> Unitree Dex3 hand bridge.

The program is deliberately dry-run by default.  Add --execute only after
calibration has been checked and the hand is mechanically safe.

MotionStudio should send Raw device stream JSON to UDP port 9999.  Packets from
any machine other than --host are ignored.

Only the glove's thumb, index and middle fingers are used.  Thumb bend and
rotation are separate channels; calibration measures which signed glove axis
follows each one.  --side is the
anatomical robot wrist: sdk_wrapper owns the left<->right Dex3 swap (topics and
joint limits), so it is deliberately not repeated here.
"""

from __future__ import annotations

import argparse
import json
import socket
import statistics
import sys
import time
from pathlib import Path
from typing import Any

from rh56_glove_bridge import _vec


CHANNEL_NAMES = ("thumb", "index", "middle", "thumb_rotation")
FINGER_PARTS = {
    "thumb": ("ThumbUnder", "ThumbMid", "ThumbUp"),
    "index": ("ForeFingerUnder", "ForeFingerMid", "ForeFingerUp"),
    "middle": ("MiddleFingerUnder", "MiddleFingerMid", "MiddleFingerUp"),
}
# Channel driving each joint of sdk_wrapper.HAND_JOINT_NAMES (thumb_0, thumb_1,
# thumb_2, middle_0, middle_1, index_0, index_1).  Middle comes before index.
JOINT_CHANNELS = (3, 0, 0, 2, 2, 1, 1)
# The smallest open-to-closed change, in degrees, accepted as a real
# calibration.  Below this the mapping would amplify glove noise into motion.
MIN_CALIBRATION_SPAN = 15.0


def read_signals(packet: Any, glove_side: str, hands_only: bool = True) -> dict[str, float] | None:
    """Return the curl of the long fingers and each thumb axis from the first live hand.

    Index and middle curl are the summed Z rotation of their three phalanges.
    Thumb axes stay signed and separate: they cross zero as the thumb moves, so
    an absolute sum would fold back on itself.  A glove that is absent or not
    tracking reports all zeros, which returns None instead of an open hand.
    With hands_only=False, finger data inside a body-suit device is accepted too.
    """

    for device in packet.get("deviceList", []):
        if hands_only and device.get("deviceType", "hand") != "hand":
            continue
        bones = {
            part: _vec(device.get(glove_side + part))
            for parts in FINGER_PARTS.values()
            for part in parts
        }
        if any(value != 0.0 for bone in bones.values() for value in bone):
            signals = {
                name: sum(abs(bones[part][2]) for part in FINGER_PARTS[name])
                for name in ("index", "middle")
            }
            for part in FINGER_PARTS["thumb"]:
                for axis, value in zip("xyz", bones[part]):
                    signals[f"{part}.{axis}"] = value
            return signals
    return None


class HostReceiver:
    """Non-blocking receiver for UDP packets sent by a single host."""

    def __init__(self, host: str, port: int) -> None:
        self.host_ip = socket.gethostbyname(host)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("", port))
        self.sock.setblocking(False)

    def poll(self) -> bytes | None:
        """Return the newest queued packet from the host, discarding stale ones."""
        latest = None
        while True:
            try:
                data, address = self.sock.recvfrom(65535)
            except BlockingIOError:
                return latest
            if address[0] == self.host_ip:
                latest = data

    def poll_packet(self) -> Any | None:
        """Return the newest packet from the host as parsed JSON."""
        data = self.poll()
        if data is None:
            return None
        try:
            return json.loads(data)
        except ValueError as exc:
            print(f"Ignoring malformed UDP packet: {exc}", file=sys.stderr)
            return None

    def poll_signals(self, glove_side: str) -> dict[str, float] | None:
        packet = self.poll_packet()
        if packet is None:
            return None
        try:
            return read_signals(packet, glove_side)
        except (TypeError, AttributeError) as exc:
            print(f"Ignoring malformed UDP packet: {exc}", file=sys.stderr)
            return None


def capture(receiver: HostReceiver, glove_side: str, label: str, seconds: float) -> dict[str, float]:
    print(f"{label}: hold the requested pose for {seconds:.1f} seconds...")
    samples: list[dict[str, float]] = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        signals = receiver.poll_signals(glove_side)
        if signals is None:
            time.sleep(0.002)
        else:
            samples.append(signals)
    if not samples:
        raise RuntimeError(f"No {glove_side} hand packets received from {receiver.host_ip} during calibration")
    return {key: statistics.median(row[key] for row in samples) for key in samples[0]}


def strongest_thumb_signal(start: dict[str, float], stop: dict[str, float], exclude: str | None = None) -> str:
    """Return the thumb axis that changes most between two poses."""
    keys = [key for key in start if key.startswith("Thumb") and key != exclude]
    return max(keys, key=lambda key: abs(stop[key] - start[key]))


def build_channels(
    opened: dict[str, float],
    closed: dict[str, float],
    thumb: dict[str, float],
) -> list[dict[str, Any]]:
    """Map each channel from the three calibration poses.

    Index and middle come from open -> fist.  Both thumb channels come from
    open -> thumb folded across the palm, a motion that bends and rotates the
    thumb together: the axis that moves most drives the bend and the next
    one drives the rotation.
    """
    bend = strongest_thumb_signal(opened, thumb)
    rotation = strongest_thumb_signal(opened, thumb, exclude=bend)
    sources = {
        "thumb": (bend, thumb),
        "index": ("index", closed),
        "middle": ("middle", closed),
        "thumb_rotation": (rotation, thumb),
    }
    return [
        {"name": name, "signal": signal, "open": opened[signal], "closed": stop[signal]}
        for name in CHANNEL_NAMES
        for signal, stop in [sources[name]]
    ]


def print_thumb_changes(label: str, start: dict[str, float], stop: dict[str, float]) -> None:
    changes = {key: round(stop[key] - start[key], 1) for key in start if key.startswith("Thumb")}
    print(f"{label} change per thumb axis:", changes)


def flat_channels(channels: list[dict[str, Any]]) -> list[str]:
    return [c["name"] for c in channels if abs(c["closed"] - c["open"]) < MIN_CALIBRATION_SPAN]


def check_calibration(channels: list[dict[str, Any]]) -> None:
    flat = flat_channels(channels)
    if flat:
        raise RuntimeError(f"Calibration changed less than {MIN_CALIBRATION_SPAN:.0f} degrees for {flat}; "
                           "rerun with --recalibrate")


def widen_flat_channels(channels: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Return channels with every flat span stretched to MIN_CALIBRATION_SPAN.

    A flat channel still follows the glove in the measured direction, just
    less sensitively, instead of amplifying noise or stopping the run.
    """
    flat = flat_channels(channels)
    if flat:
        print(f"WARNING: calibration changed less than {MIN_CALIBRATION_SPAN:.0f} degrees for {flat}; "
              "using a reduced-sensitivity mapping for them. Recalibrate with a larger motion.", flush=True)
    result = []
    for c in channels:
        c = dict(c)
        if c["name"] in flat:
            direction = 1.0 if c["closed"] >= c["open"] else -1.0
            c["closed"] = c["open"] + direction * MIN_CALIBRATION_SPAN
        result.append(c)
    return result


def save_calibration(path: Path, channels: list[dict[str, Any]]) -> None:
    path.write_text(json.dumps({"channels": channels}, indent=2), encoding="utf-8")


def load_calibration(path: Path) -> list[dict[str, Any]]:
    channels = json.loads(path.read_text(encoding="utf-8")).get("channels")
    if channels is None or [c.get("name") for c in channels] != list(CHANNEL_NAMES):
        raise RuntimeError(f"{path} uses an older calibration format; rerun with --recalibrate")
    return channels


def calibrate(receiver: HostReceiver, glove_side: str, seconds: float, path: Path,
              strict: bool = True) -> list[dict[str, Any]]:
    """Capture the three calibration poses and save the result.

    strict=False saves and returns a calibration with flat channels instead of
    raising; callers pass it through widen_flat_channels() before use.
    """
    poses = {}
    for key, prompt, label in (
        ("opened", f"OPEN: {glove_side} hand flat, fingers and thumb straight", "OPEN"),
        ("closed", "FIST: curl index and middle fully, keep the thumb straight", "FIST"),
        ("thumb", "THUMB: fingers straight, fold the thumb across the palm to the little finger", "THUMB"),
    ):
        input(f"{prompt}. Press ENTER and hold. ")
        poses[key] = capture(receiver, glove_side, label, seconds)
    print_thumb_changes("Thumb", poses["opened"], poses["thumb"])
    channels = build_channels(**poses)
    for channel in channels:
        print(f"{channel['name']}: {channel['signal']} {channel['open']:.1f} -> {channel['closed']:.1f}")
    if strict:
        check_calibration(channels)
    save_calibration(path, channels)
    print(f"Saved calibration to {path}")
    return channels


def to_closure(signals: dict[str, float], channels: list[dict[str, Any]]) -> list[float]:
    """Map each channel to 0 (open) .. 1 (closed)."""
    return [
        max(0.0, min(1.0, (signals[c["signal"]] - c["open"]) / (c["closed"] - c["open"])))
        for c in channels
    ]


def to_targets(closure: list[float], opened: list[float], closed: list[float]) -> list[float]:
    """Interpolate the 7 Dex3 joint targets between open and closed poses."""
    return [
        start + (stop - start) * closure[channel]
        for channel, start, stop in zip(JOINT_CHANNELS, opened, closed)
    ]


def next_command(
    previous: list[float],
    target: list[float],
    actual: list[float],
    max_step: float,
    max_error: float,
) -> list[float]:
    """Rate limit toward target, keeping each joint near its measured position.

    Capping the position error bounds the force on a blocked finger, so closing
    the glove past an object keeps a grip without tripping the motor protection.
    """
    command = []
    for p, t, a in zip(previous, target, actual):
        q = max(p - max_step, min(p + max_step, t))
        command.append(max(a - max_error, min(a + max_error, q)))
    return command


def import_sdk_wrapper():
    """Import academy/sdk_wrapper, which owns the Dex3 topics and side swap."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "academy"))
    import sdk_wrapper

    return sdk_wrapper


def hand_poses(sdk_wrapper: Any, side: str, thumb0_range: float, thumb0_invert: bool) -> tuple[list[float], list[float]]:
    """Return the open and closed Dex3 joint targets for one anatomical wrist.

    sdk_wrapper keeps thumb_0 at one neutral angle for open and closed, so the
    glove's rotation channel swings it around that angle here.
    """
    neutral = sdk_wrapper.HAND_THUMB0[side]
    swing = -thumb0_range if thumb0_invert else thumb0_range
    opened = [neutral - swing] + list(sdk_wrapper.HAND_SAFE_OPEN[side][1:])
    closed = [neutral + swing] + list(sdk_wrapper.HAND_CLOSED[side][1:])
    return opened, closed


class Dex3Output:
    def __init__(self, side: str, iface: str, domain_id: int, kp: float, kd: float, tau: float,
                 thumb0_range: float, thumb0_invert: bool) -> None:
        # Imported only with --execute so calibration and dry runs do not need
        # the Unitree SDK.
        sdk_wrapper = import_sdk_wrapper()
        sdk_wrapper.ensure_channel_factory(domain_id, iface)
        self.hand = sdk_wrapper._Dex3(side)
        self.opened, self.closed = hand_poses(sdk_wrapper, side, thumb0_range, thumb0_invert)
        self.cmd_topic = sdk_wrapper.HAND_CMD_TOPICS[side]
        self.gains = {"kp": kp, "kd": kd, "tau": tau}

    def write(self, command: list[float]) -> None:
        self.hand._write(command, **self.gains)
        self.hand._last_targets = list(command)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Direct glove -> Unitree Dex3 bridge (thumb, index, middle)")
    parser.add_argument("--host", required=True, help="Host sending the motion data; other senders are ignored")
    parser.add_argument("--udp-port", type=int, default=9999)
    parser.add_argument("--side", choices=("left", "right"), default="left", help="Anatomical robot wrist to drive")
    parser.add_argument("--glove-side", choices=("left", "right"), default=None,
                        help="Glove to read; defaults to --side")
    parser.add_argument("--iface", default="eth0", help="DDS network interface")
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--calibration", type=Path, default=None,
                        help="Defaults to dex3_<glove-side>_glove_calibration.json next to this script")
    parser.add_argument("--calibration-seconds", type=float, default=2.0)
    parser.add_argument("--recalibrate", action="store_true")
    parser.add_argument("--rate-hz", type=float, default=50.0, help="Dex3 command rate")
    parser.add_argument("--timeout", type=float, default=0.25,
                        help="Hold the hand after this many seconds without motion data")
    parser.add_argument("--filter-alpha", type=float, default=0.25,
                        help="Low-pass weight of each new sample per command, 0-1")
    parser.add_argument("--max-speed", type=float, default=3.0, help="Maximum joint target speed in rad/s")
    parser.add_argument("--max-error", type=float, default=0.15,
                        help="Maximum commanded distance from the measured joint position in rad; "
                             "keep below sdk_wrapper.DEX3_STALL_ERROR_RAD")
    parser.add_argument("--kp", type=float, default=1.2)
    parser.add_argument("--kd", type=float, default=0.05)
    parser.add_argument("--tau", type=float, default=0.05)
    parser.add_argument("--thumb0-range", type=float, default=0.3,
                        help="thumb_0 travel either side of neutral in rad; sdk_wrapper clamps it to the joint limits")
    parser.add_argument("--thumb0-invert", action="store_true",
                        help="Reverse the thumb_0 direction if it rotates opposite to the glove")
    parser.add_argument("--execute", action="store_true", help="Actually publish commands to the Dex3 hand")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.rate_hz <= 0.0:
        raise ValueError("--rate-hz must be positive")
    glove_side = args.glove_side or args.side
    calibration = args.calibration or Path(__file__).with_name(f"dex3_{glove_side}_glove_calibration.json")

    receiver = HostReceiver(args.host, args.udp_port)
    print(f"Listening for Raw device JSON from {receiver.host_ip} on UDP {args.udp_port}")

    if args.recalibrate or not calibration.exists():
        channels = calibrate(receiver, glove_side, args.calibration_seconds, calibration)
    else:
        channels = load_calibration(calibration)
        check_calibration(channels)
        print(f"Loaded calibration from {calibration}")

    output: Dex3Output | None = None
    command: list[float] | None = None
    if args.execute:
        output = Dex3Output(args.side, args.iface, args.domain_id, args.kp, args.kd, args.tau,
                            args.thumb0_range, args.thumb0_invert)
        # Start from the measured hand position so the first command cannot jump.
        command = output.hand.wait_for_current_positions(timeout_s=2.0)
        if command is None:
            raise RuntimeError(f"No Dex3 state for the {args.side} wrist; refusing to send motion commands")
        print(f"EXECUTE enabled: {glove_side} glove -> {args.side} wrist on {output.cmd_topic}")
        print("Initial Dex3 actual angles:", [round(q, 3) for q in command])
    else:
        print("DRY RUN: nothing is published. Use --execute only for a safe hand test.")

    interval = 1.0 / args.rate_hz
    max_step = args.max_speed * interval
    alpha = max(0.0, min(1.0, args.filter_alpha))
    closure: list[float] | None = None
    last_packet = time.monotonic()
    streaming = False
    next_print = 0.0
    next_tick = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            signals = receiver.poll_signals(glove_side)
            if signals is not None:
                if not streaming:
                    print("Motion data received", flush=True)
                last_packet = now
                streaming = True
                raw = to_closure(signals, channels)
                closure = raw if closure is None else [c + alpha * (r - c) for c, r in zip(closure, raw)]
            elif streaming and now - last_packet > args.timeout:
                print("UDP timeout: holding the hand", flush=True)
                streaming = False
                # Forget the old sample so the hand restarts from the live glove.
                closure = None

            if output is not None and command is not None:
                if streaming and closure is not None:
                    actual = output.hand._current_positions(max_age=0.25)
                    if actual is None:
                        print("Dex3 state is stale: holding the hand", file=sys.stderr, flush=True)
                    else:
                        target = to_targets(closure, output.opened, output.closed)
                        command = next_command(command, target, actual, max_step, args.max_error)
                # Keep publishing while holding, like sdk_wrapper's replay keepalive.
                output.write(command)

            if streaming and closure is not None and now >= next_print:
                next_print = now + 0.2
                line = " ".join(f"{name}={value:.2f}" for name, value in zip(CHANNEL_NAMES, closure))
                if command is not None:
                    line += " q=" + str([round(q, 3) for q in command])
                print(line, flush=True)

            next_tick += interval
            time.sleep(max(0.0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        print("\nStopping bridge")
    finally:
        if output is not None:
            # Leave the fingers backdrivable instead of holding the last command.
            output.hand.release_fingers(hold_s=0.3)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
