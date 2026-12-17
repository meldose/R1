#!/usr/bin/env python3
"""Step-by-step check of the Inspire RH56 hands over USB-RS485 serial.

Checks, per hand, and stops at the first failing layer so the cause is clear:
  1. device      /dev/inspire_left|right exists (ch341 driver + udev rule)
  2. permission  the port can be opened (dialout group, pyserial installed)
  3. link        the hand answers an angle read (wiring, power, baud, hand id)
  4. sensors     force / angle / current / temperature / error registers
  5. sdk         the same through sdk_wrapper.G1.get_inspire_tactile (what the dashboard uses)
  6. motion      ONLY with --move: open, check the angles, close, check, open again

Read-only by default.  Examples:
    python3 debug_inspire_serial.py                   # both hands, no motion
    python3 debug_inspire_serial.py --hand left
    python3 debug_inspire_serial.py --move            # also open/close test (fingers move!)
    python3 debug_inspire_serial.py --move --via-sdk  # motion test through sdk_wrapper.G1
    python3 debug_inspire_serial.py --watch           # live force readout, Ctrl-C to stop
    python3 debug_inspire_serial.py --dashboard       # also test the running dashboard's Inspire API
    python3 debug_inspire_serial.py --dashboard --move --skip-sdk   # open/close through the dashboard
"""
from __future__ import annotations

import argparse
import grp
import os
import pwd
import sys
import time
from pathlib import Path

PORTS = {"right": "/dev/inspire_right", "left": "/dev/inspire_left"}
BAUD = 115200
HAND_ID = 1
REG = {"clear_error": 1004, "angle_set": 1486, "force_set": 1498, "speed_set": 1522, "angle_act": 1546,
       "force_act": 1582, "current": 1594, "error": 1606, "status": 1612, "temperature": 1618, "tactile_probe": 3000}
OPEN = [1000, 1000, 1000, 1000, 1000, 0]
CLOSE = [0, 0, 0, 0, 0, 1000]
FINGERS = ["little", "ring", "middle", "index", "thumb", "thumb_rot"]
ERROR_BITS = {0: "stall", 1: "over-temp", 2: "over-current", 3: "motor fault", 4: "comm"}
ACADEMY_DIR = Path(__file__).resolve().parent.parent / "academy"

GREEN, RED, YELLOW, DIM, RESET = ("\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m") if sys.stdout.isatty() else ("",) * 5
failures: list[str] = []


def ok(msg: str, _hint: str = "") -> None:
    print(f"  {GREEN}OK{RESET}    {msg}")


def bad(msg: str, hint: str = "") -> None:
    failures.append(msg)
    print(f"  {RED}FAIL{RESET}  {msg}")
    if hint:
        print(f"        {YELLOW}-> {hint}{RESET}")


def info(msg: str) -> None:
    print(f"        {DIM}{msg}{RESET}")


class Link:
    """Minimal Inspire serial protocol (same framing as sdk_wrapper._InspireSerialLink)."""

    def __init__(self, ser, hand_id: int = HAND_ID, timeout: float = 0.3) -> None:
        self.ser, self.hand_id, self.timeout = ser, hand_id, timeout
        self.last_tx = self.last_rx = b""

    def _frame(self, cmd: int, address: int, payload: list[int]) -> bytes:
        frame = [0xEB, 0x90, self.hand_id, len(payload) + 3, cmd, address & 0xFF, (address >> 8) & 0xFF, *payload]
        frame.append(sum(frame[2:]) & 0xFF)
        return bytes(frame)

    def _exchange(self, frame: bytes, reply_len: int) -> bytes:
        self.ser.reset_input_buffer()
        self.ser.write(frame)
        self.ser.flush()
        reply, deadline = b"", time.monotonic() + self.timeout
        while len(reply) < reply_len and time.monotonic() < deadline:
            reply += self.ser.read(reply_len - len(reply))
        self.last_tx, self.last_rx = frame, reply
        return reply

    def read(self, address: int, nbytes: int, retries: int = 2) -> bytes | None:
        for _ in range(retries + 1):
            r = self._exchange(self._frame(0x11, address, [nbytes]), 8 + nbytes)
            if (len(r) == 8 + nbytes and r[:2] == b"\x90\xeb" and r[5] | (r[6] << 8) == address
                    and sum(r[2:-1]) & 0xFF == r[-1]):
                return r[7:-1]
            time.sleep(0.05)
        return None

    def write(self, address: int, values: list[int]) -> bool:
        payload: list[int] = []
        for v in values:
            w = int(v) & 0xFFFF
            payload += [w & 0xFF, w >> 8]
        r = self._exchange(self._frame(0x12, address, payload), 9)
        return len(r) == 9 and r[:2] == b"\x90\xeb"


def i16(data: bytes) -> list[int]:
    return [int.from_bytes(data[i:i + 2], "little", signed=True) for i in range(0, len(data) - 1, 2)]


def row(label: str, values: list) -> str:
    return f"{label:<12}" + "".join(f"{v:>10}" for v in values)


def check_environment() -> object | None:
    print("Environment")
    user = pwd.getpwuid(os.getuid()).pw_name
    groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    if "dialout" in groups or os.getuid() == 0:
        ok(f"user {user} has the dialout group in this session")
    else:
        listed = user in grp.getgrnam("dialout").gr_mem
        bad(f"user {user} lacks the dialout group in this session",
            "log out and in again (already a member)" if listed else f"sudo usermod -aG dialout {user}, then log in again")
    try:
        import serial
        ok(f"pyserial {serial.__version__}")
    except ImportError:
        bad("pyserial is not installed", "sudo apt-get install python3-serial")
        return None
    if os.path.exists("/sys/bus/usb-serial/drivers/ch341-uart"):
        ok("ch341 driver loaded")
    else:
        bad("ch341 driver not loaded", "sudo modprobe ch341")
    if Path("/etc/udev/rules.d/99-inspire-hands.rules").exists():
        ok("udev rule 99-inspire-hands.rules installed")
    else:
        bad("udev rule /etc/udev/rules.d/99-inspire-hands.rules missing")
    if Path("/usr/bin/brltty").exists():
        bad("brltty is installed and can steal the CH340 ports", "sudo apt-get remove brltty")
    return serial


def check_hand(serial_mod, side: str, port: str, args: argparse.Namespace) -> None:
    print(f"\n{side.upper()} hand ({port})")
    # 1. device
    if not os.path.exists(port):
        bad(f"{port} does not exist", "hand unplugged/unpowered, or the dock moved to another USB port (udev rule is per port)")
        return
    ok(f"{port} -> {os.path.realpath(port)}")
    # 2. permission
    try:
        ser = serial_mod.Serial(port, BAUD, timeout=0.05, write_timeout=0.5)
    except serial_mod.SerialException as exc:
        hint = "dialout group (see above)" if "Permission" in str(exc) else "another program may hold the port (fuser -v " + port + ")"
        bad(f"cannot open {port}: {exc}", hint)
        return
    ok("port opened")
    with ser:
        link = Link(ser, args.hand_id)
        # 3. link
        angles = link.read(REG["angle_act"], 12)
        if angles is None:
            bad("no valid reply to an angle read", "check hand power and the RS485 A/B wires; hand id/baud (try --hand-id)")
            info(f"tx {link.last_tx.hex(' ')}   rx {link.last_rx.hex(' ') or '(nothing)'}")
            return
        ok("hand answers (id %d, %d baud)" % (args.hand_id, BAUD))
        # 4. sensors
        regs = {name: link.read(REG[name], n) for name, n in
                (("force_act", 12), ("angle_act", 12), ("current", 12), ("temperature", 6), ("error", 6), ("status", 6))}
        missing = [n for n, v in regs.items() if v is None]
        if missing:
            bad(f"no reply for registers: {', '.join(missing)}")
        else:
            ok("all sensor registers readable")
        print("        " + row("", FINGERS))
        if regs["force_act"]:
            print("        " + row("force (g)", i16(regs["force_act"])))
        if regs["angle_act"]:
            print("        " + row("angle", i16(regs["angle_act"])))
        if regs["current"]:
            print("        " + row("current mA", i16(regs["current"])))
        if regs["temperature"]:
            print("        " + row("temp C", list(regs["temperature"])))
        if regs["error"]:
            errs = [", ".join(n for b, n in ERROR_BITS.items() if c >> b & 1) or "-" for c in regs["error"]]
            print("        " + row("errors", errs))
            if any(regs["error"]):
                bad("hand reports finger errors (see row above)", "they are cleared before each move; a stall means the finger is blocked")
        skin = link.read(REG["tactile_probe"], 2)
        info("tactile skin: " + ("present (RH56DFTP)" if skin and skin != b"\xff\xff" else "not fitted (force sensors only)"))
        # 6. motion (raw protocol)
        if args.move and not args.via_sdk:
            motion_test(link, side, args)


def wait_angles(link: Link, target: list[int], timeout: float) -> list[int] | None:
    deadline, last = time.monotonic() + timeout, None
    while time.monotonic() < deadline:
        data = link.read(REG["angle_act"], 12)
        if data:
            last = i16(data)
            if all(abs(a - t) <= 60 for a, t in zip(last, target)):
                return last
        time.sleep(0.1)
    return last


def motion_test(link: Link, side: str, args: argparse.Namespace) -> None:
    print(f"  motion test ({side}): open -> close -> open, speed {args.speed}, force {args.force}")
    if not all(link.write(REG[r], v) for r, v in (("clear_error", [1]), ("speed_set", [args.speed] * 6),
                                                    ("force_set", [args.force] * 6))):
        bad("hand did not acknowledge the speed/force writes")
        info(f"tx {link.last_tx.hex(' ')}   rx {link.last_rx.hex(' ') or '(nothing)'}")
        return
    for name, target in (("open", OPEN), ("close", CLOSE), ("open", OPEN)):
        if not link.write(REG["angle_set"], target):
            bad(f"{name}: angle command not acknowledged")
            return
        reached = wait_angles(link, target, args.move_timeout)
        if reached and all(abs(a - t) <= 60 for a, t in zip(reached, target)):
            ok(f"{name:<5} reached {reached}")
        else:
            forces = link.read(REG["force_act"], 12)
            bad(f"{name}: angles {reached} did not reach {target} within {args.move_timeout:.0f}s",
                "a finger is blocked (an object, the other fingers) or the force limit is too low"
                + (f"; forces {i16(forces)}" if forces else ""))


def check_sdk(args: argparse.Namespace, sides: tuple[str, ...]) -> None:
    print("\nsdk_wrapper.G1 (what the dashboard calls)")
    sys.path.insert(0, str(ACADEMY_DIR))
    try:
        import sdk_wrapper as w
    except Exception as exc:
        bad(f"cannot import sdk_wrapper: {type(exc).__name__}: {exc}",
            "source /opt/ros/humble/setup.bash and ~/unitree_ros2/setup_humble_eth0.sh first, or use --skip-sdk")
        return
    info(f"sdk_wrapper.INSPIRE_TRANSPORT = {w.INSPIRE_TRANSPORT!r}, ports {w.INSPIRE_SERIAL_PORTS}")
    g = w.G1.__new__(w.G1)  # no DDS/robot connection needed for the hand methods
    hand = sides[0] if len(sides) == 1 else "both"
    data = g.get_inspire_tactile(hand, transport="serial")
    data = {data["hand"]: data} if "hand" in data else data
    for side, d in data.items():
        if d.get("ok"):
            ok(f"{side}: get_inspire_tactile forces {d['forces']} angles {d['angles']}")
        else:
            bad(f"{side}: get_inspire_tactile failed: {d.get('detail') or d.get('error')}")
    if args.move and args.via_sdk:
        for name, fn in (("open", g.open_inspire_hand), ("close", g.close_inspire_hand), ("open", g.open_inspire_hand)):
            res = fn(hand, duration_s=1.5, speed=args.speed, force=args.force, transport="serial")
            res = {res["hand"]: res} if "hand" in res else res
            time.sleep(1.0)
            after = g.get_inspire_tactile(hand, transport="serial")
            after = {after["hand"]: after} if "hand" in after else after
            for side, r in res.items():
                if r.get("ok"):
                    ok(f"{side}: {name}_inspire_hand -> angles {after.get(side, {}).get('angles')}")
                else:
                    bad(f"{side}: {name}_inspire_hand failed: {r.get('detail') or r.get('error')}")


def check_dashboard(args: argparse.Namespace) -> None:
    """Call the running G1 dashboard's Inspire endpoints exactly like its buttons do."""
    import getpass
    import json
    import urllib.error
    import urllib.request

    base_url = args.dashboard.rstrip("/")
    print(f"\nRunning dashboard ({base_url})")

    def call(path: str, body: dict | None = None, token: str | None = None) -> tuple[int, dict]:
        req = urllib.request.Request(base_url + path, data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json",
                                              **({"Authorization": f"Bearer {token}"} if token else {})})
        try:
            with urllib.request.urlopen(req, timeout=30) as resp:
                return resp.status, json.loads(resp.read() or b"{}")
        except urllib.error.HTTPError as exc:
            try:
                return exc.code, json.loads(exc.read() or b"{}")
            except ValueError:
                return exc.code, {}

    password = os.environ.get("G1_DASHBOARD_PASSWORD") or getpass.getpass(f"Dashboard password for {args.dashboard_user}: ")
    try:
        code, j = call("/api/login", {"user": args.dashboard_user, "password": password})
    except (urllib.error.URLError, OSError) as exc:
        bad(f"dashboard not reachable: {exc}", "is g1-dashboard-v3.service running? (systemctl status g1-dashboard-v3)")
        return
    token = j.get("token")
    if not token:
        bad(f"login failed ({code}): {j.get('error')}")
        return
    ok("logged in")
    code, meta = call("/api/meta", token=token)
    settings = meta.get("settings", {})
    keys = {f.get("key") for f in meta.get("settings_fields", [])}
    if "hand_type" not in keys:
        bad("the running dashboard has no hand_type setting: it runs old code",
            "sudo systemctl restart g1-dashboard-v3, then reload the browser page")
        return
    msg = f"settings: hand_type={settings.get('hand_type')!r}, inspire_transport={settings.get('inspire_transport')!r}"
    (ok if settings.get("hand_type") == "inspire" and settings.get("inspire_transport") == "serial" else bad)(
        msg, "" if settings.get("hand_type") == "inspire" else "Settings -> Arms & hands -> Hands built in: inspire")
    code, j = call("/api/v3/inspire", token=token)
    if code != 200:
        bad(f"GET /api/v3/inspire -> {code}: {j.get('error')}")
    else:
        for side, d in (j.get("hands") or {}).items():
            (ok if d.get("ok") else bad)(f"dashboard tactile {side}: " + (f"forces {d.get('forces')}" if d.get("ok")
                                                                           else str(d.get("detail") or d.get("error"))))
        if j.get("message"):
            info(j["message"])
    if args.move:
        for action in ("open", "close", "open"):
            code, j = call("/api/v3/inspire/move", {"action": action, "hand": args.hand, "duration_s": 1.5, "force": args.force},
                           token=token)
            (ok if code == 200 and j.get("ok") else bad)(f"dashboard {action}: {code} {j.get('message') or j.get('error')}")
            time.sleep(1.0)
    print("        If these pass but the browser buttons do nothing: reload the page (Ctrl+Shift+R) so it runs the new script.")


def watch(serial_mod, sides: tuple[str, ...], args: argparse.Namespace) -> None:
    sers = {s: serial_mod.Serial(PORTS[s], BAUD, timeout=0.05) for s in sides}
    links = {s: Link(ser, args.hand_id) for s, ser in sers.items()}
    print("Live finger forces (g). Press on a finger to see it change. Ctrl-C to stop.")
    print(row("", FINGERS))
    try:
        while True:
            for s, link in links.items():
                f = link.read(REG["force_act"], 12)
                print(row(s, i16(f) if f else ["--"] * 6))
            time.sleep(0.3)
            print(f"\033[{len(links)}A", end="")
    except KeyboardInterrupt:
        print("\n" * len(links))
    finally:
        for ser in sers.values():
            ser.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="Debug the Inspire hands over serial (read-only unless --move).")
    parser.add_argument("--hand", choices=("left", "right", "both"), default="both")
    parser.add_argument("--hand-id", type=int, default=HAND_ID)
    parser.add_argument("--move", action="store_true", help="run the open/close motion test (fingers move!)")
    parser.add_argument("--via-sdk", action="store_true", help="do the motion test through sdk_wrapper.G1 instead of raw frames")
    parser.add_argument("--skip-sdk", action="store_true", help="skip the sdk_wrapper checks")
    parser.add_argument("--watch", action="store_true", help="live force readout")
    parser.add_argument("--speed", type=int, default=300)
    parser.add_argument("--force", type=int, default=300)
    parser.add_argument("--move-timeout", type=float, default=4.0)
    parser.add_argument("--dashboard", nargs="?", const="http://127.0.0.1:8765", default=None,
                        help="also test the running dashboard's Inspire endpoints (default URL http://127.0.0.1:8765); "
                             "asks for the password unless G1_DASHBOARD_PASSWORD is set")
    parser.add_argument("--dashboard-user", default=os.environ.get("G1_DASHBOARD_USER", "admin"))
    args = parser.parse_args()
    sides = ("left", "right") if args.hand == "both" else (args.hand,)

    serial_mod = check_environment()
    if serial_mod is None:
        return 1
    if args.watch:
        watch(serial_mod, sides, args)
        return 0
    if args.move:
        print(f"\n{YELLOW}--move: the fingers of {args.hand} hand(s) will open and close. Keep the hands clear.{RESET}")
        time.sleep(2.0)
    for side in sides:
        check_hand(serial_mod, side, PORTS[side], args)
    if not args.skip_sdk:
        check_sdk(args, sides)
    if args.dashboard:
        check_dashboard(args)

    print()
    if failures:
        print(f"{RED}{len(failures)} problem(s):{RESET}")
        for f in failures:
            print(f"  - {f}")
        return 1
    print(f"{GREEN}All checks passed.{RESET}" + ("" if args.move else " (motion not tested; add --move)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
