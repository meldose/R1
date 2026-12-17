#!/usr/bin/env python3
"""Record Moretion full-body + glove mocap takes and turn them into G1 motions.

The recorder stores every packet it receives, unmodified, with a host
timestamp.  Nothing is dropped or retargeted while recording, so a take can be
re-converted later with other settings (human height, fps, calibration).

    record   Receive the mocap streams and save takes interactively.
    convert  Raw take -> G1 motion .pkl (GMR retargeting) + Inspire hand values.
    list     Show the recorded takes.

Sources (MotionStudio):
  * body:   skeleton JSON from the mocap server, TCP (default, port 9999) or UDP
  * gloves: Raw device JSON (deviceType "hand"), UDP broadcast (port 9999)
  Packets are classified by content, so body and gloves may share one stream.

Examples:
    # record takes; SPACE starts/stops a take, d discards the last one, q quits
    python3 mocap_record.py record --task squat_basket --server-ip 10.34.0.135

    # body over UDP on the same port the gloves use
    python3 mocap_record.py record --task squat_basket --body-udp --glove-port 9999

    # fixed-length takes without a keyboard
    python3 mocap_record.py record --task squat_basket --server-ip 10.34.0.135 \
        --duration 8 --countdown 3 --takes 5

    # convert (retargeting needs the GMR python env with mink + mujoco)
    python3 mocap_record.py convert dataset/squat_basket --fps 50
    python3 mocap_record.py convert dataset/squat_basket/take_003 --no-retarget

Take layout:
    <out>/<task>/take_NNN/stream.jsonl.gz   {"t": s, "src": "tcp"|"udp", "pkt": {...}}
    <out>/<task>/take_NNN/meta.json
    <out>/<task>/take_NNN/motion.pkl         (written by convert)
"""

from __future__ import annotations

import argparse
import datetime as dt
import gzip
import json
import os
import pickle
import queue
import shutil
import socket
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Iterator

import numpy as np

WINDOWS = os.name == "nt"
if WINDOWS:
    import msvcrt
    os.system("")  # enable ANSI escape handling in the Windows console
else:
    import select
    import termios
    import tty

HERE = Path(__file__).resolve().parent
# Works from the Jetson tree (mocap/teleop/gmr) and from a Teleop Studio folder (gmr/).
TELEOP_DIR = next((d for d in (HERE / "teleop", HERE) if (d / "rh56_glove_bridge.py").exists()), HERE / "teleop")
GMR_CANDIDATES = [Path(os.environ["MOCAP_GMR_DIR"])] if os.environ.get("MOCAP_GMR_DIR") else []
GMR_CANDIDATES += [HERE / "teleop" / "gmr", HERE / "gmr", HERE.parent / "gmr"]
sys.path.insert(0, str(TELEOP_DIR))


def _vendored_glove() -> SimpleNamespace:
    """The parts of teleop/rh56_glove_bridge.py used here, for machines without it."""

    def finger_parts_for_side(side: str) -> dict[str, tuple[str, str, str]]:
        p = side.lower()
        return {
            "little": (f"{p}LittleFingerUnder", f"{p}LittleFingerMid", f"{p}LittleFingerUp"),
            "ring": (f"{p}RingFingerUnder", f"{p}RingFingerMid", f"{p}RingFingerUp"),
            "middle": (f"{p}MiddleFingerUnder", f"{p}MiddleFingerMid", f"{p}MiddleFingerUp"),
            "index": (f"{p}ForeFingerUnder", f"{p}ForeFingerMid", f"{p}ForeFingerUp"),
            "thumb": (f"{p}ThumbUnder", f"{p}ThumbMid", f"{p}ThumbUp"),
        }

    def device_side(device: dict[str, Any]) -> str | None:
        for key in ("handType", "handSide", "side", "hand", "deviceName", "device_name", "actorName", "name"):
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

    def _finger_features(device: dict[str, Any], parts: dict[str, tuple[str, str, str]]) -> list[float]:
        result = [sum(abs(_vec(device.get(part))[2]) for part in parts[name])
                  for name in ("little", "ring", "middle", "index")]
        thumb = [_vec(device.get(part)) for part in parts["thumb"]]
        result.extend((thumb[1][1], sum(abs(part[2]) for part in thumb)))
        return result

    def to_angles(features: list[float], opened: list[float], closed: list[float]) -> list[int]:
        angles = []
        for channel, (value, lo, hi) in enumerate(zip(features, opened, closed)):
            span = hi - lo
            if abs(span) < 1e-3:
                angles.append(500)
                continue
            ratio = (value - lo) / span
            if channel in (0, 1, 2, 3, 4):
                ratio = 1.0 - ratio
            angles.append(round(max(0.0, min(1.0, ratio)) * 1000.0))
        return angles

    def load_calibration(path: Path) -> tuple[list[float], list[float]]:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return list(map(float, data["open"])), list(map(float, data["closed"]))

    return SimpleNamespace(finger_parts_for_side=finger_parts_for_side, device_side=device_side,
                           _finger_features=_finger_features, to_angles=to_angles,
                           load_calibration=load_calibration, RH56_CLOSED_TARGET=[0, 0, 0, 0, 0, 1000])


try:
    import rh56_glove_bridge as glove  # noqa: E402  (pure python; serial is imported lazily)
except ImportError:
    glove = _vendored_glove()

SIDES = ("left", "right")
STREAM_FILE = "stream.jsonl.gz"
META_FILE = "meta.json"
MOTION_FILE = "motion.pkl"
# rh56_glove_bridge channel order and the RH56 command for a fully closed hand
RH56_CHANNELS = ("little", "ring", "middle", "index", "thumb_rotation", "thumb_bend")
RH56_CLOSED = np.array(glove.RH56_CLOSED_TARGET, dtype=float)


# ---------------------------------------------------------------------------
# Packet classification (shared by record and convert)
# ---------------------------------------------------------------------------

def body_device(pkt: Any) -> dict | None:
    """The skeleton device of a packet: the one carrying the root bone."""
    if not isinstance(pkt, dict):
        return None
    for dev in pkt.get("deviceList") or []:
        if isinstance(dev, dict) and "crotch" in dev:
            return dev
    return None


def hand_devices(pkt: Any) -> dict[str, dict]:
    """Glove devices of a packet keyed by side.

    Raw glove packets carry deviceType "hand" plus an optional side label.  A
    body device that also has finger fields serves both sides as a fallback.
    """
    out: dict[str, dict] = {}
    if not isinstance(pkt, dict):
        return out
    devices = [d for d in pkt.get("deviceList") or [] if isinstance(d, dict)]
    hands = [d for d in devices if d.get("deviceType") == "hand"]
    for dev in hands:
        side = glove.device_side(dev)
        if side is not None:
            out.setdefault(side, dev)
    if not out and len(hands) == 1:
        out = {side: hands[0] for side in SIDES}
    if not out:
        # The skeleton stream carries all-zero finger fields when no glove is
        # fused into it; only treat it as glove data when the fingers move.
        for dev in devices:
            fingers = [v for k, v in dev.items() if "Finger" in k or "Thumb" in k]
            if any(isinstance(v, list) and any(abs(float(x)) > 1e-6 for x in v[:3]) for v in fingers):
                out = {side: dev for side in SIDES}
                break
    return out


def finger_features(dev: dict, side: str) -> list[float] | None:
    """rh56_glove_bridge features for one side, or None when the side has no finger fields."""
    for prefix in (side, *[s for s in SIDES if s != side]):
        parts = glove.finger_parts_for_side(prefix)
        if parts["index"][0] in dev:
            return glove._finger_features(dev, parts)
    return None


def load_calibrations(directory: Path) -> dict[str, tuple[list[float], list[float]]]:
    """rh56_<side>_glove_calibration.json from directory, else from next to this script."""
    cal = {}
    for side in SIDES:
        for folder in (Path(directory), HERE):
            path = folder / f"rh56_{side}_glove_calibration.json"
            if path.exists():
                cal[side] = glove.load_calibration(path)
                break
    return cal


def closure(angles: list[int] | np.ndarray) -> np.ndarray:
    """RH56 command (0..1000) -> per-channel closure, 0 = open, 1 = closed."""
    a = np.asarray(angles, dtype=float) / 1000.0
    return np.where(RH56_CLOSED > 0, a, 1.0 - a)


# ---------------------------------------------------------------------------
# Receivers: each runs in its own thread and keeps every packet
# ---------------------------------------------------------------------------

class TcpReader(threading.Thread):
    """Raw TCP JSON stream (what the GMR scripts read via zmq.STREAM); reconnects."""

    def __init__(self, host: str, port: int, out: queue.Queue, stop: threading.Event):
        super().__init__(daemon=True)
        self.host, self.port, self.out, self.stop = host, port, out, stop
        self.connected = False
        self.error = ""

    def run(self) -> None:
        decoder = json.JSONDecoder()
        while not self.stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
            except OSError as exc:
                self.connected, self.error = False, str(exc)
                self.stop.wait(1.0)
                continue
            self.connected, self.error = True, ""
            sock.settimeout(0.5)
            buf = ""
            raw = b""
            try:
                while not self.stop.is_set():
                    try:
                        chunk = sock.recv(1 << 16)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError("server closed the connection")
                    now = time.monotonic()
                    raw += chunk
                    try:
                        buf += raw.decode("utf-8")
                        raw = b""
                    except UnicodeDecodeError:
                        continue  # a multi-byte character is split; wait for the rest
                    while True:
                        text = buf.lstrip()
                        if not text:
                            buf = ""
                            break
                        try:
                            obj, end = decoder.raw_decode(text)
                        except json.JSONDecodeError:
                            if not text.startswith("{"):  # resync on garbage
                                nxt = text.find("{", 1)
                                buf = text[nxt:] if nxt > 0 else ""
                                continue
                            buf = text
                            break
                        buf = text[end:]
                        self.out.put((now, "tcp", obj))
            except (OSError, ConnectionError) as exc:
                self.error = str(exc)
            finally:
                self.connected = False
                sock.close()


class UdpReader(threading.Thread):
    """Receives every datagram on a port, optionally re-sending it to --forward targets.

    Two programs cannot both reliably receive one UDP port, so to teleoperate
    while recording, the recorder owns the MotionStudio port and forwards each
    packet unchanged to the GMR streamer on another port.
    """

    def __init__(self, port: int, host_filter: str | None, out: queue.Queue, stop: threading.Event,
                 forward: list[tuple[str, int]] | None = None):
        super().__init__(daemon=True)
        self.out, self.stop = out, stop
        self.host_ip = socket.gethostbyname(host_filter) if host_filter else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if WINDOWS:  # fail loudly instead of silently sharing the port with another program
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.sock.bind(("", port))
        self.sock.settimeout(0.5)
        self.forward = forward or []
        self.fwd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if self.forward else None
        self.bad = 0

    def run(self) -> None:
        while not self.stop.is_set():
            try:
                data, addr = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.monotonic()
            if self.host_ip and addr[0] != self.host_ip:
                continue
            for target in self.forward:
                try:
                    self.fwd_sock.sendto(data, target)
                except OSError:
                    pass
            try:
                self.out.put((now, "udp", json.loads(data)))
            except ValueError:
                self.bad += 1


# ---------------------------------------------------------------------------
# record
# ---------------------------------------------------------------------------

class Take:
    def __init__(self, directory: Path, meta: dict):
        self.dir = directory
        self.dir.mkdir(parents=True)
        self.meta = meta
        self.fh = gzip.open(self.dir / STREAM_FILE, "wt", encoding="utf-8", compresslevel=3)
        self.t0 = time.monotonic()
        self.start_wall = time.time()
        self.counts = {"body": 0, "glove": 0, "packets": 0}

    def write(self, t: float, src: str, pkt: dict) -> None:
        self.fh.write(json.dumps({"t": round(t - self.t0, 6), "src": src, "pkt": pkt},
                                 separators=(",", ":")))
        self.fh.write("\n")
        self.counts["packets"] += 1
        if body_device(pkt) is not None:
            self.counts["body"] += 1
        if hand_devices(pkt):
            self.counts["glove"] += 1

    def elapsed(self) -> float:
        return time.monotonic() - self.t0

    def close(self) -> dict:
        self.fh.close()
        duration = self.elapsed()
        self.meta.update(
            start=dt.datetime.fromtimestamp(self.start_wall).isoformat(timespec="milliseconds"),
            duration_s=round(duration, 3),
            body_frames=self.counts["body"],
            glove_frames=self.counts["glove"],
            packets=self.counts["packets"],
            body_hz=round(self.counts["body"] / duration, 1) if duration > 0 else 0.0,
            glove_hz=round(self.counts["glove"] / duration, 1) if duration > 0 else 0.0,
        )
        (self.dir / META_FILE).write_text(json.dumps(self.meta, indent=2), encoding="utf-8")
        return self.meta


def next_take_dir(task_dir: Path) -> Path:
    numbers = [int(p.name[5:]) for p in task_dir.glob("take_*") if p.name[5:].isdigit()]
    return task_dir / f"take_{(max(numbers) + 1 if numbers else 1):03d}"


class Keys:
    """Single-key reads from a terminal; inert when stdin is not a tty."""

    def __init__(self) -> None:
        self.tty = sys.stdin.isatty()
        self.saved = None

    def __enter__(self) -> "Keys":
        if self.tty and not WINDOWS:
            self.saved = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *exc: Any) -> None:
        if self.saved is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.saved)

    def get(self) -> str | None:
        if not self.tty:
            return None
        if WINDOWS:
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):  # arrow/function key prefix: drop the second code
                msvcrt.getwch()
                return None
            return ch
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


class Rate:
    """Packets per second over a sliding window, by stream kind."""

    def __init__(self, window: float = 1.0):
        self.window = window
        self.stamps: dict[str, list[float]] = {"body": [], "glove": []}

    def add(self, kind: str, t: float) -> None:
        self.stamps[kind].append(t)

    def hz(self, kind: str) -> float:
        now = time.monotonic()
        s = [t for t in self.stamps[kind] if now - t <= self.window]
        self.stamps[kind] = s
        return len(s) / self.window


def cmd_record(args: argparse.Namespace) -> int:
    task_dir = Path(args.out) / args.task
    task_dir.mkdir(parents=True, exist_ok=True)
    calibrations = load_calibrations(TELEOP_DIR)

    packets: queue.Queue = queue.Queue()
    stop = threading.Event()
    readers: list[threading.Thread] = []
    tcp = None
    udp_ports = set()
    if args.body_udp:
        udp_ports.add(args.body_port)
    elif args.server_ip:
        tcp = TcpReader(args.server_ip, args.body_port, packets, stop)
        readers.append(tcp)
    if args.glove_port:
        udp_ports.add(args.glove_port)
    if not readers and not udp_ports:
        print("No source: give --server-ip (TCP body), --body-udp and/or --glove-port.", file=sys.stderr)
        return 2
    forward = []
    for spec in args.forward or []:
        host, _, port_text = spec.rpartition(":")
        forward.append((host or "127.0.0.1", int(port_text)))
    udps = []
    for port in sorted(udp_ports):
        try:
            udps.append(UdpReader(port, args.mocap_host, packets, stop, forward))
        except OSError as exc:
            print(f"Cannot bind UDP {port}: {exc}\n"
                  "Another program (moretion_stream_to_sonic.py, a glove bridge, teleop) owns this port.\n"
                  "Stop it, or start it on another port and pass --forward 127.0.0.1:<that port>.",
                  file=sys.stderr)
            return 1
    readers += udps
    for r in readers:
        r.start()

    sources = []
    if tcp:
        sources.append(f"body tcp {args.server_ip}:{args.body_port}")
    for port in sorted(udp_ports):
        sources.append(f"udp :{port}" + (f" from {args.mocap_host}" if args.mocap_host else "")
                       + (" -> " + ", ".join(f"{h}:{p}" for h, p in forward) if forward else ""))
    print(f"Task folder: {task_dir}")
    print("Sources: " + ", ".join(sources))
    print("Glove calibration: " + (", ".join(sorted(calibrations)) or "none (live hand preview off)"))
    interactive = args.duration is None
    if interactive:
        print("Keys: SPACE/ENTER start/stop take | d discard last take | q quit\n")
    else:
        print(f"Recording {args.takes} take(s) of {args.duration:.1f} s, {args.countdown:.0f} s countdown each\n")

    rate = Rate()
    take: Take | None = None
    last_saved: Path | None = None
    countdown_end: float | None = None
    takes_done = 0
    last_status = 0.0
    hand_preview = {s: "-" for s in SIDES}
    got_body = got_glove = False

    def start_countdown() -> None:
        nonlocal countdown_end
        countdown_end = time.monotonic() + args.countdown

    def stop_take(reason: str) -> None:
        nonlocal take, last_saved, takes_done
        meta = take.close()
        last_saved = take.dir
        takes_done += 1
        sys.stdout.write("\r\033[K")
        print(f"saved {take.dir.name}: {meta['duration_s']:.1f} s, body {meta['body_frames']} "
              f"({meta['body_hz']} Hz), gloves {meta['glove_frames']} ({meta['glove_hz']} Hz)  [{reason}]")
        if meta["body_frames"] == 0:
            print("  warning: no body frames in this take")
        take = None

    if not interactive:
        start_countdown()

    try:
        with Keys() as keys:
            while True:
                key = keys.get()
                if key in ("q", "Q", "\x1b"):
                    break
                if key in (" ", "\n", "\r"):
                    if take is not None:
                        stop_take("key")
                    elif countdown_end is not None:
                        countdown_end = None
                        sys.stdout.write("\r\033[Kcountdown cancelled\n")
                    else:
                        start_countdown()
                elif key in ("d", "D") and take is None and last_saved is not None:
                    shutil.rmtree(last_saved)
                    sys.stdout.write("\r\033[K")
                    print(f"discarded {last_saved.name}")
                    last_saved = None
                    takes_done = max(0, takes_done - 1)

                now = time.monotonic()
                if countdown_end is not None and now >= countdown_end:
                    countdown_end = None
                    meta = {"task": args.task, "sources": sources, "notes": args.notes,
                            "calibration": {s: {"open": o, "closed": c}
                                            for s, (o, c) in calibrations.items()}}
                    take = Take(next_take_dir(task_dir), meta)
                    sys.stdout.write("\a")
                if take is not None and args.duration is not None and take.elapsed() >= args.duration:
                    stop_take("duration")
                    if takes_done >= args.takes:
                        break
                    start_countdown()

                try:
                    item = packets.get(timeout=0.02)
                except queue.Empty:
                    item = None
                while item is not None:
                    t, src, pkt = item
                    if take is not None:
                        take.write(t, src, pkt)
                    if body_device(pkt) is not None:
                        rate.add("body", t)
                        got_body = True
                    hands = hand_devices(pkt)
                    if hands:
                        rate.add("glove", t)
                        got_glove = True
                        for side, dev in hands.items():
                            feats = finger_features(dev, side)
                            if feats is not None and side in calibrations:
                                hand_preview[side] = f"{closure(glove.to_angles(feats, *calibrations[side])).mean():.2f}"
                    try:
                        item = packets.get_nowait()
                    except queue.Empty:
                        item = None

                if now - last_status >= 0.25:
                    last_status = now
                    if take is not None:
                        state = f"\033[31m● REC {take.dir.name} {take.elapsed():5.1f}s\033[0m"
                    elif countdown_end is not None:
                        state = f"\033[33mstarting in {countdown_end - now:3.1f}s\033[0m"
                    else:
                        state = "ready"
                    link = ""
                    if tcp is not None and not tcp.connected:
                        link = f" | TCP not connected ({tcp.error or 'connecting'})"
                    sys.stdout.write(
                        f"\r\033[K{state} | body {rate.hz('body'):5.1f} Hz | gloves {rate.hz('glove'):5.1f} Hz"
                        f" | close L {hand_preview['left']} R {hand_preview['right']} | takes {takes_done}{link}")
                    sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if take is not None:
            stop_take("exit")
        stop.set()
        print()
    if not got_body:
        print("note: no body frames were received during the session")
    if args.glove_port and not got_glove:
        print("note: no glove frames were received during the session")
    print(f"{takes_done} take(s) in {task_dir}")
    return 0


# ---------------------------------------------------------------------------
# convert
# ---------------------------------------------------------------------------

def read_stream(take_dir: Path) -> Iterator[tuple[float, dict]]:
    with gzip.open(take_dir / STREAM_FILE, "rt", encoding="utf-8") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except ValueError:
                continue  # truncated last line after a crash
            yield float(rec["t"]), rec["pkt"]


def take_dirs(path: Path) -> list[Path]:
    if (path / STREAM_FILE).exists():
        return [path]
    return sorted(p.parent for p in path.glob(f"**/{STREAM_FILE}"))


def resample(t_src: np.ndarray, values: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    flat = values.reshape(len(values), -1)
    out = np.stack([np.interp(t_dst, t_src, flat[:, i]) for i in range(flat.shape[1])], axis=1)
    return out.reshape((len(t_dst),) + values.shape[1:])


def convert_take(take_dir: Path, args: argparse.Namespace, gmr: Any) -> None:
    meta_path = take_dir / META_FILE
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    calibrations = load_calibrations(Path(args.calibration_dir))
    if not calibrations and meta.get("calibration"):
        calibrations = {s: (v["open"], v["closed"]) for s, v in meta["calibration"].items()}

    body: list[tuple[float, dict]] = []
    hands: dict[str, list[tuple[float, list[int]]]] = {s: [] for s in SIDES}
    for t, pkt in read_stream(take_dir):
        dev = body_device(pkt)
        if dev is not None:
            body.append((t, dev))
        for side, hdev in hand_devices(pkt).items():
            feats = finger_features(hdev, side)
            if feats is not None and side in calibrations:
                hands[side].append((t, glove.to_angles(feats, *calibrations[side])))

    if not body:
        print(f"{take_dir}: no body frames, skipped")
        return
    t_body = np.array([t for t, _ in body])
    if args.assume_source_fps:  # TCP can deliver frames in bursts; lay them out evenly
        t_body = t_body[0] + np.arange(len(body)) / args.assume_source_fps
    start, end = t_body[0], t_body[-1]
    t_out = np.arange(start, end + 1e-9, 1.0 / args.fps)
    motion: dict[str, Any] = {"fps": args.fps, "source_take": str(take_dir), "task": meta.get("task")}

    if gmr is not None:
        GMR, Converter, Rotation, Slerp = gmr
        converter = Converter(verbose=False)
        frames = [converter.convert_frame({"deviceList": [dev]}) for _, dev in body]
        height = args.human_height or converter.get_human_height(frames[0])
        retargeter = GMR(src_human="bvh_moretion", tgt_robot=args.robot, actual_human_height=height,
                         solver="daqp", damping=1.0, use_velocity_limit=True)
        qpos = np.array([retargeter.retarget(f) for f in frames])
        root_rot = Rotation.from_quat(qpos[:, [4, 5, 6, 3]])  # wxyz -> xyzw
        motion.update(
            root_pos=resample(t_body, qpos[:, :3], t_out),
            root_rot=Slerp(t_body, root_rot)(np.clip(t_out, start, end)).as_quat(),  # xyzw like GMR
            dof_pos=resample(t_body, qpos[:, 7:], t_out),
            local_body_pos=None,
            link_body_list=None,
            human_height=height,
        )

    for side in SIDES:
        if len(hands[side]) >= 2:
            th = np.array([t for t, _ in hands[side]])
            angles = resample(th, np.array([a for _, a in hands[side]], dtype=float), t_out)
            motion[f"hand_rh56_{side}"] = np.rint(angles).astype(np.int16)  # RH56 command 0..1000
            motion[f"hand_close_{side}"] = closure(angles).astype(np.float32)  # 0 open .. 1 closed
    motion["hand_channels"] = RH56_CHANNELS

    out = take_dir / args.output
    with open(out, "wb") as fh:
        pickle.dump(motion, fh)
    parts = [f"{len(t_out)} frames @ {args.fps:g} Hz ({end - start:.1f} s)"]
    parts.append("body retargeted" if gmr is not None else "body not retargeted")
    parts.append("hands " + (", ".join(s for s in SIDES if f"hand_rh56_{s}" in motion) or "none"))
    print(f"{out}: " + ", ".join(parts))


def load_gmr(gmr_dir: str | None = None) -> Any:
    candidates = ([Path(gmr_dir)] if gmr_dir else []) + GMR_CANDIDATES
    found = next((d for d in candidates if (d / "general_motion_retargeting").is_dir()), None)
    if found is None:
        raise ImportError("GMR folder not found; pass --gmr-dir (the folder containing general_motion_retargeting)")
    sys.path.insert(0, str(found))
    from scipy.spatial.transform import Rotation, Slerp
    from general_motion_retargeting import GeneralMotionRetargeting
    from general_motion_retargeting.utils.moretion_stream import MoretionStreamToGMR
    return GeneralMotionRetargeting, MoretionStreamToGMR, Rotation, Slerp


def cmd_convert(args: argparse.Namespace) -> int:
    dirs = [d for p in args.paths for d in take_dirs(Path(p))]
    if not dirs:
        print("No takes found.", file=sys.stderr)
        return 1
    gmr = None
    if not args.no_retarget:
        try:
            gmr = load_gmr(args.gmr_dir)
        except ImportError as exc:
            print(f"GMR retargeting unavailable ({exc}).\n"
                  "Run convert with the GMR python env (e.g. Teleop Studio's env\\python.exe), "
                  "or pass --no-retarget to export hands only.", file=sys.stderr)
            return 1
    for d in dirs:
        try:
            convert_take(d, args, gmr)
        except Exception as exc:  # keep going through a batch
            print(f"{d}: failed: {exc}", file=sys.stderr)
    return 0


def cmd_list(args: argparse.Namespace) -> int:
    for d in take_dirs(Path(args.path)):
        meta_path = d / META_FILE
        meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
        done = "converted" if (d / MOTION_FILE).exists() else ""
        print(f"{d}  {meta.get('duration_s', '?'):>6} s  body {meta.get('body_frames', '?'):>5}  "
              f"gloves {meta.get('glove_frames', '?'):>5}  {meta.get('start', '')}  {done}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("record", help="record takes from the mocap streams")
    r.add_argument("--task", required=True, help="task name, used as the folder name")
    r.add_argument("--out", default=str(HERE / "dataset"), help="dataset root (default: mocap/dataset)")
    r.add_argument("--server-ip", help="MotionStudio host for the TCP body stream")
    r.add_argument("--body-port", type=int, default=9999, help="body stream port (TCP, or UDP with --body-udp)")
    r.add_argument("--body-udp", action="store_true", help="receive the body stream over UDP instead of TCP")
    r.add_argument("--glove-port", type=int, default=9999,
                   help="UDP port of the Raw glove stream; 0 disables gloves")
    r.add_argument("--mocap-host", help="only accept UDP packets from this host")
    r.add_argument("--forward", action="append", metavar="HOST:PORT",
                   help="re-send every UDP packet here, e.g. 127.0.0.1:9998 for moretion_stream_to_sonic.py "
                        "--use_udp --port 9998 (repeatable)")
    r.add_argument("--duration", type=float, help="fixed take length in s (non-interactive mode)")
    r.add_argument("--takes", type=int, default=1, help="number of takes with --duration")
    r.add_argument("--countdown", type=float, default=3.0, help="seconds between start and recording")
    r.add_argument("--notes", default="", help="free text stored in every take's meta.json")
    r.set_defaults(func=cmd_record)

    c = sub.add_parser("convert", help="raw takes -> motion.pkl (G1 qpos + Inspire hand values)")
    c.add_argument("paths", nargs="+", help="take folders or folders containing takes")
    c.add_argument("--fps", type=float, default=50.0, help="output rate (SONIC runs at 50 Hz)")
    c.add_argument("--robot", default="unitree_g1")
    c.add_argument("--human-height", type=float, help="metres; default: estimated from the first frame")
    c.add_argument("--assume-source-fps", type=float,
                   help="ignore receive times and space body frames at this rate")
    c.add_argument("--calibration-dir", default=str(TELEOP_DIR),
                   help="folder with rh56_<side>_glove_calibration.json (fallback: copy in meta.json)")
    c.add_argument("--no-retarget", action="store_true", help="skip GMR, export hand values only")
    c.add_argument("--gmr-dir", help="folder containing general_motion_retargeting (default: found next to this script)")
    c.add_argument("--output", default=MOTION_FILE)
    c.set_defaults(func=cmd_convert)

    ls = sub.add_parser("list", help="list recorded takes")
    ls.add_argument("path", nargs="?", default=str(HERE / "dataset"))
    ls.set_defaults(func=cmd_list)
    return p


def main() -> int:
    args = build_parser().parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
