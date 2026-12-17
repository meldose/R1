#!/usr/bin/env python3
"""Replay a recorded G1 motion (mocap_record.py convert) through SONIC, with live control.

This takes the place of Teleop Studio / moretion_stream_to_sonic.py: it publishes the
same SONIC Protocol v1 ``pose`` stream on ZMQ, but from a motion.pkl, and
drives both Inspire RH56 hands from the recorded glove tracks (over the same
serial links as academy/sdk_wrapper.py: /dev/inspire_left, /dev/inspire_right).

Because the whole clip is known, every packet carries the true upcoming motion
(SONIC's preview window) instead of a held pose.

Live controls (keys in this terminal):
    SPACE  play / pause (pausing keeps streaming the held pose)
    + -    speed up / slow down (0.1 .. 1.5)
    [ ]    turn the body reference -5 / +5 deg (slow ramp, SONIC limits root rate)
    g      continue past the grasp point without waiting for hand contact
    r      blend back to the standing start pose and wait
    q      blend back to standing, then quit (press again to quit at once)

Grasp gate: the clip pauses where the recorded hands close (or at --grasp-time).
The Inspire hands then close to the recorded grasp and the body only continues
once each grasping hand has at least --contact-fingers fingers on the object
(stopped short of their command, or pushing above the open-hand force
baseline), or when you press g.

SONIC ignores root position, so the clip cannot be shifted in place.  Stand the
robot at the right spot before playing; only the heading can be adjusted.

Run (SONIC on the same machine; operator at SONIC's terminal and the e-stop):
    # 1. SONIC, subscribing to this machine
    sonic/deploy.sh --input-type zmq --zmq-host localhost --zmq-port 5556 real   # or sim
    # 2. replay
    python3 mocap_replay.py dataset/squat_basket/take_003/motion.pkl --speed 0.5
    # without hands / without a robot (inspect the stream)
    python3 mocap_replay.py motion.pkl --hands none
"""

from __future__ import annotations

import argparse
import json
import math
import pickle
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import zmq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "teleop"))

sys.path.insert(0, str(HERE.parent / "academy"))

import rh56_glove_bridge as glove  # noqa: E402
import sdk_wrapper as sdk  # noqa: E402  (Inspire serial/Modbus links; no robot connection on import)
from mocap_record import Keys, closure  # noqa: E402

RATE_HZ = 50.0
DT = 1.0 / RATE_HZ
NUM_JOINTS = 29
HEADER_SIZE = 1280
SIDES = ("left", "right")
# SONIC encoder horizon per model profile (moretion_stream_to_sonic._reference_timing)
FUTURE_FRAMES = {"release": 46, "low_latency": 10}
# Standing pose in hardware (= GMR) order and the hardware index of each IsaacLab joint
# (sonic/tools/fake_mocap_streamer.py, from policy_parameters.hpp).
DEFAULT_ANGLES_HW = np.array([
    -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
    -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
    0.0, 0.0, 0.0,
    0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
    0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
])
HW_OF_ISAAC = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
                        16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])


# ---------------------------------------------------------------------------
# Small math helpers (quaternions are w, x, y, z)
# ---------------------------------------------------------------------------

def smoothstep(a: float) -> float:
    a = min(1.0, max(0.0, a))
    return a * a * (3.0 - 2.0 * a)


def nlerp(q1: np.ndarray, q2: np.ndarray, a: float) -> np.ndarray:
    if np.dot(q1, q2) < 0.0:
        q2 = -q2
    q = (1.0 - a) * q1 + a * q2
    return q / np.linalg.norm(q)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def yaw_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def approach(value: float, target: float, step: float) -> float:
    return target if abs(target - value) <= step else value + math.copysign(step, target - value)


def more_closed(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Per channel, the RH56 command of a or b that closes the hand further."""
    return np.where(closure(a) >= closure(b), a, b)


# ---------------------------------------------------------------------------
# Clip
# ---------------------------------------------------------------------------

class Clip:
    """motion.pkl resampled to 50 Hz, joints in IsaacLab order, body quat wxyz."""

    def __init__(self, path: Path, lead_s: float, end: str):
        with open(path, "rb") as fh:
            m = pickle.load(fh)
        if m.get("dof_pos") is None:
            raise SystemExit(f"{path} has no body motion (converted with --no-retarget?)")
        dof = np.asarray(m["dof_pos"], dtype=float)
        rot = np.asarray(m["root_rot"], dtype=float)[:, [3, 0, 1, 2]]  # xyzw -> wxyz
        if dof.ndim != 2 or dof.shape[1] != NUM_JOINTS:
            raise SystemExit(f"dof_pos must be (T, 29), got {dof.shape}")
        fps = float(m.get("fps", RATE_HZ))
        n_src = len(dof)
        t_src = np.arange(n_src) / fps
        t = np.arange(0.0, t_src[-1] + 1e-9, DT)
        self.joints = np.stack([np.interp(t, t_src, dof[:, j]) for j in range(NUM_JOINTS)], 1)[:, HW_OF_ISAAC]
        for i in range(1, len(rot)):  # sign continuity before interpolating
            if np.dot(rot[i], rot[i - 1]) < 0:
                rot[i] = -rot[i]
        quat = np.stack([np.interp(t, t_src, rot[:, k]) for k in range(4)], 1)
        self.quat = quat / np.linalg.norm(quat, axis=1, keepdims=True)
        if not np.all(np.isfinite(self.joints)) or not np.all(np.isfinite(self.quat)):
            raise SystemExit(f"{path} contains NaN/inf")
        self.hands: dict[str, np.ndarray] = {}
        for side in SIDES:
            track = m.get(f"hand_rh56_{side}")
            if track is not None and len(track) >= 2:
                track = np.asarray(track, dtype=float)
                th = np.arange(len(track)) / fps
                self.hands[side] = np.stack([np.interp(t, th, track[:, c]) for c in range(6)], 1)
        self.n = len(t)
        self.duration = (self.n - 1) * DT
        self.lead = lead_s
        self.end = end
        self.end_time = self.duration + (lead_s if end == "stand" else 0.0)
        self.stand_joints = DEFAULT_ANGLES_HW[HW_OF_ISAAC]
        self.stand_quat = np.array([1.0, 0.0, 0.0, 0.0])

    def _sample(self, tau: float) -> tuple[np.ndarray, np.ndarray]:
        x = min(max(tau, 0.0), self.duration) * RATE_HZ
        i = min(int(x), self.n - 2) if self.n > 1 else 0
        a = x - i if self.n > 1 else 0.0
        j = min(i + 1, self.n - 1)
        return (1 - a) * self.joints[i] + a * self.joints[j], nlerp(self.quat[i], self.quat[j], a)

    def pose(self, tau: float) -> tuple[np.ndarray, np.ndarray]:
        """Reference at timeline time tau: lead-in blend (tau < 0), clip, end."""
        if tau < 0.0:  # stand -> first frame
            a = smoothstep((tau + self.lead) / self.lead) if self.lead > 0 else 1.0
            j0, q0 = self._sample(0.0)
            return (1 - a) * self.stand_joints + a * j0, nlerp(self.stand_quat, q0, a)
        if tau <= self.duration or self.end == "hold":
            return self._sample(tau)
        a = smoothstep((tau - self.duration) / self.lead) if self.lead > 0 else 1.0
        j1, q1 = self._sample(self.duration)
        return (1 - a) * j1 + a * self.stand_joints, nlerp(q1, self.stand_quat, a)

    def hand(self, side: str, tau: float) -> np.ndarray | None:
        track = self.hands.get(side)
        if track is None:
            return None
        x = min(max(tau, 0.0), self.duration) * RATE_HZ
        i = min(int(x), self.n - 2) if self.n > 1 else 0
        a = x - i if self.n > 1 else 0.0
        return (1 - a) * track[i] + a * track[min(i + 1, self.n - 1)]

    def finger_closure(self, side: str, tau: float) -> float:
        h = self.hand(side, tau)
        return float(closure(h)[:4].mean()) if h is not None else 0.0

    def find_grasp(self, threshold: float) -> tuple[float, list[str]] | None:
        """First time a recorded hand closes past threshold, and the sides that close."""
        best = None
        sides = []
        for side in self.hands:
            c = closure(self.hands[side])[:, :4].mean(1)
            idx = np.nonzero((c[1:] >= threshold) & (c[:-1] < threshold))[0]
            if len(idx):
                sides.append(side)
                t = (idx[0] + 1) * DT
                best = t if best is None else min(best, t)
        return (best, sides) if best is not None else None

    def grasp_pose(self, side: str, t_gate: float, window_s: float = 1.5) -> np.ndarray | None:
        """The most-closed recorded hand command within window_s after the gate."""
        track = self.hands.get(side)
        if track is None:
            return None
        i0 = int(round(t_gate * RATE_HZ))
        seg = track[i0:min(self.n, i0 + int(window_s * RATE_HZ) + 1)]
        return seg[np.argmax(closure(seg)[:, :4].mean(1))]


# ---------------------------------------------------------------------------
# SONIC Protocol v1 publisher (wire format of moretion_stream_to_sonic.py)
# ---------------------------------------------------------------------------

def _header(fields: list[dict], count: int) -> bytes:
    raw = json.dumps({"v": 1, "endian": "le", "count": count, "fields": fields}, separators=(",", ":")).encode()
    if len(raw) > HEADER_SIZE:
        raise ValueError("header too large")
    return raw.ljust(HEADER_SIZE, b"\0")


class SonicPublisher:
    def __init__(self, bind: str):
        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.PUB)
        self.sock.setsockopt(zmq.SNDHWM, 3)
        self.sock.setsockopt(zmq.IMMEDIATE, 1)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.bind(bind)

    def command(self, start: bool, stop: bool) -> None:
        fields = [{"name": n, "dtype": "u8", "shape": [1]} for n in ("start", "stop", "planner")]
        self.sock.send(b"command" + _header(fields, 1) + struct.pack("BBB", start, stop, 0))

    def pose(self, joint_pos: np.ndarray, joint_vel: np.ndarray, body_quat: np.ndarray,
             frame_index: np.ndarray, live_frame_index: int) -> None:
        n = len(joint_pos)
        fields = [
            {"name": "joint_pos", "dtype": "f64", "shape": [n, NUM_JOINTS]},
            {"name": "joint_vel", "dtype": "f64", "shape": [n, NUM_JOINTS]},
            {"name": "body_quat_w", "dtype": "f64", "shape": [n, 4]},
            {"name": "frame_index", "dtype": "i64", "shape": [n]},
            {"name": "catch_up", "dtype": "u8", "shape": [1]},
            {"name": "live_frame_index", "dtype": "i64", "shape": [1]},
        ]
        payload = b"".join((
            np.ascontiguousarray(joint_pos, dtype="<f8").tobytes(),
            np.ascontiguousarray(joint_vel, dtype="<f8").tobytes(),
            np.ascontiguousarray(body_quat, dtype="<f8").tobytes(),
            np.ascontiguousarray(frame_index, dtype="<i8").tobytes(),
            struct.pack("B", 1),
            struct.pack("<q", live_frame_index),
        ))
        self.sock.send(b"pose" + _header(fields, n) + payload)

    def close(self) -> None:
        self.sock.close()
        self.ctx.term()


# ---------------------------------------------------------------------------
# Inspire RH56 hands
# ---------------------------------------------------------------------------

def open_inspire(side: str, args: argparse.Namespace) -> tuple[Any, str]:
    """An open sdk_wrapper Inspire link, configured like G1.move_inspire_hand does."""
    if args.transport == "serial":
        port = (args.left_port if side == "left" else args.right_port) or sdk.INSPIRE_SERIAL_PORTS[side]
        link, where = sdk._InspireSerialLink(port), port
    else:
        link = sdk._inspire_link(side, "modbus")
        host, port, _ = sdk.INSPIRE_CONFIGS[side]
        where = f"{host}:{port}"
    try:
        link.write_words(sdk.INSPIRE_REG["clear_error"], [1])
        link.write_words(sdk.INSPIRE_REG["speed_set"], [args.hand_speed] * 6)
        link.write_words(sdk.INSPIRE_REG["force_set"], [args.hand_force] * 6)
    except BaseException:
        link.close()
        raise
    return link, where


class Hands(threading.Thread):
    """Sends each hand's target at --send-hz and reads its force sensors for contact.

    Uses the Inspire links of academy/sdk_wrapper.py: USB-RS485 on
    /dev/inspire_left and /dev/inspire_right (udev names) by default, or the
    legacy Modbus TCP adapters.  Each link stays open for the whole replay.
    """

    def __init__(self, args: argparse.Namespace, sides: list[str]):
        super().__init__(daemon=True)
        self.args = args
        self.devices: dict[str, Any] = {}
        self.previous: dict[str, list[int] | None] = {}
        for side in sides:
            try:
                link, where = open_inspire(side, args)
                start = sdk._int16s(link.read_bytes(sdk.INSPIRE_REG["angle_act"], 12))
            except Exception as exc:
                print(f"[hands] {side} hand not available ({exc}); not driven")
                continue
            print(f"[hands] {side} hand on {where}, at {start}")
            self.devices[side] = link
            self.previous[side] = [max(0, min(1000, v)) for v in start]  # ramp from where it is
        self.lock = threading.Lock()
        self.targets: dict[str, np.ndarray] = {}
        self.forces: dict[str, list[int]] = {}
        self.contact: dict[str, bool] = {side: False for side in self.devices}
        self.baseline_samples: dict[str, list[list[int]]] = {side: [] for side in self.devices}
        self.baseline: dict[str, np.ndarray] = {}
        self.last_angles: dict[str, list[int]] = {}
        self.started = time.monotonic()
        self.stop_event = threading.Event()

    def set_target(self, side: str, angles: np.ndarray | None) -> None:
        if angles is not None:
            with self.lock:
                self.targets[side] = angles

    def read_force(self, link: Any) -> list[int] | None:
        try:
            return sdk._int16s(link.read_bytes(sdk.INSPIRE_REG["force_act"], 12))
        except Exception:
            return None

    def run(self) -> None:
        self.started = time.monotonic()
        period = 1.0 / max(1.0, self.args.send_hz)
        last_force = 0.0
        while not self.stop_event.wait(period):
            with self.lock:
                targets = dict(self.targets)
            for side, link in self.devices.items():
                target = targets.get(side)
                if target is None:
                    continue
                cmd = glove.rate_limit([int(round(v)) for v in target], self.previous[side], self.args.max_step)
                cmd = [max(0, min(1000, v)) for v in cmd]
                if cmd != self.previous[side]:
                    try:
                        link.write_words(sdk.INSPIRE_REG["angle_set"], cmd)
                    except Exception as exc:
                        print(f"\n[hands] {side} write failed: {exc}")
                    self.previous[side] = cmd
            now = time.monotonic()
            if now - last_force >= 0.2:
                last_force = now
                for side, link in self.devices.items():
                    self._update_contact(side, link, now)

    def _update_contact(self, side: str, link: Any, now: float) -> None:
        """A finger touches when it stopped short of its command, or pushes well above baseline.

        The RH56 force readings carry large per-finger offsets and a closed fist
        presses its own fingers (100+ g with nothing held), so raw force alone is
        not a contact signal.  The baseline is taken while the hand is still open
        during the first second.
        """
        force = self.read_force(link)
        try:
            angles = sdk._int16s(link.read_bytes(sdk.INSPIRE_REG["angle_act"], 12))
        except Exception:
            angles = None
        if force is None or angles is None:
            return
        if now - self.started < 1.0:
            self.baseline_samples[side].append(force)
            return
        if side not in self.baseline:
            samples = self.baseline_samples[side] or [force]
            self.baseline[side] = np.median(np.array(samples), axis=0)
        command = self.previous[side]
        last = self.last_angles.get(side, angles)
        self.last_angles[side] = angles
        touching = 0
        for ch in range(4):  # little, ring, middle, index (0 = closed)
            blocked = (angles[ch] - command[ch] > self.args.contact_block_units
                       and abs(angles[ch] - last[ch]) < 15)
            pushing = force[ch] - self.baseline[side][ch] > self.args.contact_grams
            touching += blocked or pushing
        with self.lock:
            self.forces[side] = force
            self.contact[side] = touching >= self.args.contact_fingers

    def has_contact(self, side: str) -> bool | None:
        """True/False from the force sensors, None when unknown."""
        with self.lock:
            return self.contact.get(side) if side in self.forces else None

    def close(self) -> None:
        self.stop_event.set()
        self.join(timeout=1.0)
        for link in self.devices.values():
            try:
                link.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Player
# ---------------------------------------------------------------------------

class Player:
    def __init__(self, clip: Clip, args: argparse.Namespace):
        self.clip, self.args = clip, args
        self.tau = -clip.lead            # timeline time, s
        self.playing = False
        self.speed = args.speed
        self.yaw = 0.0
        self.yaw_target = 0.0
        self.tick = 0
        self.prev: tuple[np.ndarray, np.ndarray] | None = None
        self.override: tuple[np.ndarray, np.ndarray, int, int] | None = None  # blend to stand
        self.quit_after_override = False
        self.done = False
        # grasp gate
        self.gate: float | None = None
        self.gate_sides: list[str] = []
        self.gate_pending = False
        self.waiting = False
        self.latched: dict[str, np.ndarray] = {}
        if not args.no_grasp_gate:
            found = clip.find_grasp(args.grasp_threshold)
            if args.grasp_time is not None:
                self.gate = args.grasp_time
                self.gate_sides = list(clip.hands)
            elif found:
                self.gate, self.gate_sides = found
        self.gate_pending = self.gate is not None

    # -- timeline ---------------------------------------------------------
    def limit(self) -> float:
        if self.gate_pending and self.tau <= self.gate:
            return self.gate
        return self.clip.end_time

    def velocity(self) -> float:
        return self.speed if self.playing and not self.waiting and self.override is None else 0.0

    def frame_at(self, k: int) -> tuple[np.ndarray, np.ndarray]:
        """Reference k ticks ahead, assuming the current controls stay as they are."""
        tau = min(self.tau + k * DT * self.velocity(), self.limit())
        joints, quat = self.clip.pose(tau)
        if self.override is not None:
            from_j, from_q, start, length = self.override
            a = smoothstep((self.tick + k - start) / length)
            stand_j, stand_q = self.clip.pose(-self.clip.lead)
            joints, quat = (1 - a) * from_j + a * stand_j, nlerp(from_q, stand_q, a)
        yaw = approach(self.yaw, self.yaw_target, k * DT * self.args.yaw_rate)
        return joints, quat_mul(yaw_quat(yaw), quat)

    def window(self, future: int) -> tuple[np.ndarray, ...]:
        frames = [self.frame_at(k) for k in range(future + 1)]
        current = frames[0]
        past = self.prev if self.prev is not None else current
        frames = [past] + frames
        joints = np.stack([f[0] for f in frames])
        quats = np.stack([f[1] for f in frames])
        vel = np.zeros_like(joints)
        vel[:-1] = (joints[1:] - joints[:-1]) / DT
        vel[-1] = vel[-2]
        index = np.arange(self.tick - 1, self.tick + future + 1, dtype=np.int64)
        self.prev = current
        return joints, vel, quats, index

    def advance(self) -> None:
        if self.override is not None:
            _, _, start, length = self.override
            if self.tick - start >= length:
                self.override = None
                self.tau, self.playing = -self.clip.lead, False
                self.gate_pending, self.waiting = self.gate is not None, False
                self.latched.clear()
                if self.quit_after_override:
                    self.done = True
        else:
            new = self.tau + DT * self.velocity()
            if self.gate_pending and self.tau < self.gate <= new:
                new = self.gate
                self.waiting = True
            self.tau = min(new, self.clip.end_time)
        self.yaw = approach(self.yaw, self.yaw_target, DT * self.args.yaw_rate)
        self.tick += 1

    def blend_to_stand(self, then_quit: bool = False) -> None:
        current = self.prev if self.prev is not None else self.frame_at(0)
        yaw_inv = yaw_quat(-self.yaw)
        self.override = (current[0].copy(), quat_mul(yaw_inv, current[1]), self.tick,
                         max(1, int(self.args.lead_in * RATE_HZ)))
        self.playing = False
        self.quit_after_override = then_quit

    def release_gate(self, reason: str) -> None:
        self.waiting = False
        self.gate_pending = False
        for side in self.gate_sides:
            pose = self.clip.grasp_pose(side, self.gate)
            if pose is not None:
                self.latched[side] = pose
        print(f"\r\033[Kgrasp: continuing ({reason})")

    # -- hands --------------------------------------------------------------
    def hand_target(self, side: str) -> np.ndarray | None:
        if self.override is not None or self.tau < 0:
            return self.clip.hand(side, 0.0)
        base = self.clip.hand(side, self.tau)
        if base is None:
            return None
        if self.waiting and side in self.gate_sides:
            return self.clip.grasp_pose(side, self.gate)
        held = self.latched.get(side)
        if held is not None:
            if self.clip.finger_closure(side, self.tau) < self.args.grasp_threshold - 0.1:
                del self.latched[side]  # the recording releases: follow it again
            else:
                return more_closed(base, held)
        return base

    def state(self) -> str:
        if self.override is not None:
            return "returning to stand"
        if self.waiting:
            return "GRASP: waiting for contact"
        if self.tau >= self.clip.end_time:
            return "finished"
        if self.tau < 0:
            return "lead-in" if self.playing else "ready"
        return "playing" if self.playing else "paused"


def run(args: argparse.Namespace) -> int:
    clip = Clip(Path(args.motion), args.lead_in, args.end)
    player = Player(clip, args)
    future = FUTURE_FRAMES[args.model]
    print(f"Clip: {args.motion} | {clip.duration:.1f} s | hands recorded: {', '.join(clip.hands) or 'none'}")
    if player.gate is not None:
        print(f"Grasp gate at {player.gate:.2f} s (hands: {', '.join(player.gate_sides) or 'none'})")
    else:
        print("Grasp gate: off")

    hands = None
    if args.hands != "none" and clip.hands:
        sides = [s for s in SIDES if s in clip.hands and args.hands in (s, "both")]
        hands = Hands(args, sides)
        if hands.devices:
            for side in hands.devices:
                hands.set_target(side, player.hand_target(side))
            hands.start()
        else:
            hands = None

    pub = SonicPublisher(args.bind)
    print(f"Publishing SONIC poses on {args.bind} (model {args.model}, preview {future} frames)")
    time.sleep(0.5)
    for _ in range(5):  # SONIC needs start=True to leave WAIT_FOR_CONTROL; PUB may drop the first
        pub.command(start=True, stop=False)
        time.sleep(0.2)
    print("In SONIC: press ] (motor control), Enter (enable streaming) and hold the dead-man key.")
    print("Keys: SPACE play/pause | +/- speed | [ ] turn | g pass grasp | r restart | q quit\n")
    if args.autoplay:
        player.playing = True

    next_t = time.monotonic()
    last_status = 0.0
    quit_requests = 0
    try:
        with Keys() as keys:
            while not player.done:
                key = keys.get()
                if key == " ":
                    if player.tau >= clip.end_time:
                        player.blend_to_stand()
                    elif player.override is None:
                        player.playing = not player.playing
                elif key in ("+", "="):
                    player.speed = min(1.5, round(player.speed + 0.1, 2))
                elif key in ("-", "_"):
                    player.speed = max(0.1, round(player.speed - 0.1, 2))
                elif key == "[":
                    player.yaw_target -= math.radians(5)
                elif key == "]":
                    player.yaw_target += math.radians(5)
                elif key in ("g", "G") and player.waiting:
                    player.release_gate("key")
                elif key in ("r", "R"):
                    player.blend_to_stand()
                elif key in ("q", "Q", "\x1b"):
                    quit_requests += 1
                    if quit_requests >= 2:
                        break
                    player.blend_to_stand(then_quit=True)

                if player.waiting:
                    contacts = [hands.has_contact(s) if hands and s in hands.devices else None
                                for s in player.gate_sides]
                    known = [c for c in contacts if c is not None]
                    if known and all(known) and len(known) == len(contacts):
                        player.release_gate("contact")  # without force data only g continues

                joints, vel, quats, index = player.window(future)
                pub.pose(joints, vel, quats, index, int(index[1]))
                if hands is not None:
                    for side in hands.devices:
                        hands.set_target(side, player.hand_target(side))
                player.advance()
                if args.exit_at_end and player.tau >= clip.end_time and player.override is None:
                    break

                now = time.monotonic()
                if now - last_status >= 0.25:
                    last_status = now
                    contact = ""
                    if hands is not None:
                        contact = " | contact " + " ".join(
                            f"{s[0].upper()}:{'-' if hands.has_contact(s) is None else ('yes' if hands.has_contact(s) else 'no')}"
                            for s in hands.devices)
                    sys.stdout.write(
                        f"\r\033[K{player.state():26s} t {max(0.0, min(player.tau, clip.duration)):5.2f}/"
                        f"{clip.duration:.2f}s | speed {player.speed:.1f} | yaw {math.degrees(player.yaw):+5.1f} deg{contact}")
                    sys.stdout.flush()

                next_t += DT
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()  # fell behind; do not burst
    except KeyboardInterrupt:
        pass
    finally:
        print()
        pub.close()
        if hands is not None:
            hands.close()
    print("Stopped streaming; SONIC holds its pose after its mocap timeout.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("motion", help="motion.pkl written by mocap_record.py convert")
    p.add_argument("--bind", default="tcp://*:5556", help="ZMQ PUB address SONIC subscribes to")
    p.add_argument("--model", choices=tuple(FUTURE_FRAMES), default="release",
                   help="SONIC model profile in use (sets the preview length)")
    p.add_argument("--speed", type=float, default=1.0, help="initial playback speed")
    p.add_argument("--lead-in", type=float, default=2.0, help="seconds to blend from standing into the clip")
    p.add_argument("--end", choices=("hold", "stand"), default="hold",
                   help="at the end: hold the last frame, or blend back to standing")
    p.add_argument("--yaw-rate", type=float, default=0.3, help="heading adjustment rate, rad/s")
    p.add_argument("--autoplay", action="store_true", help="start playing without SPACE")
    p.add_argument("--exit-at-end", action="store_true", help="quit when the clip has finished")
    g = p.add_argument_group("grasp gate")
    g.add_argument("--no-grasp-gate", action="store_true", help="never pause for the grasp")
    g.add_argument("--grasp-time", type=float, help="gate time in s (default: where the recorded hands close)")
    g.add_argument("--grasp-threshold", type=float, default=0.5, help="recorded finger closure that marks the grasp")
    g.add_argument("--contact-grams", type=int, default=200,
                   help="finger force rise above the open-hand baseline counted as contact")
    g.add_argument("--contact-block-units", type=int, default=100,
                   help="a finger stopped this far short of its command (0..1000) counts as contact")
    g.add_argument("--contact-fingers", type=int, default=2, help="long fingers in contact needed per hand")
    h = p.add_argument_group("Inspire RH56 hands (links of academy/sdk_wrapper.py)")
    h.add_argument("--hands", choices=("both", "left", "right", "none"), default="both")
    h.add_argument("--transport", choices=("serial", "modbus"), default=sdk.INSPIRE_TRANSPORT,
                   help="serial: USB-RS485 (default, or G1_INSPIRE_TRANSPORT); modbus: legacy TCP adapters")
    h.add_argument("--left-port", default=None, help=f"default {sdk.INSPIRE_SERIAL_PORTS['left']}")
    h.add_argument("--right-port", default=None, help=f"default {sdk.INSPIRE_SERIAL_PORTS['right']}")
    h.add_argument("--hand-speed", type=int, default=200, help="RH56 speed register (0..1000)")
    h.add_argument("--hand-force", type=int, default=150, help="RH56 force limit register (0..1000)")
    h.add_argument("--max-step", type=int, default=100, help="max RH56 units per command")
    h.add_argument("--send-hz", type=float, default=20.0, help="RH56 command rate")
    return p


def main() -> int:
    return run(build_parser().parse_args())


if __name__ == "__main__":
    sys.exit(main())
