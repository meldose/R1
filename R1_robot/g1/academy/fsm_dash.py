#!/usr/bin/env python3
"""G1 FSM-Zustände anzeigen und umschalten (Plotly Dash).

Liest/setzt die Locomotion-FSM über sdk_wrapper.G1:
    zero_torque_mode()  -> FSM 0
    damp_mode()         -> FSM 1
    squat_mode()        -> FSM 2
    prepare_mode()      -> FSM 4
    walk_mode(True)     -> FSM 500 (Hüfte gesperrt)
    walk_mode(False)    -> FSM 501 (3-DOF-Hüfte frei)
    run_mode()          -> FSM 802
    get_fsm()           -> {"id", "mode"}

Jeder Button zeigt einen humanoiden Roboter in der Pose des jeweiligen
Zustands (SVG, aus einfacher 2D-Kinematik erzeugt).

Bewegen (nur im Gehen-Zustand 500/501/802) über sdk_wrapper.G1.loco_move:
    Vorwärts / Rückwärts / Links / Rechts / Drehen ↺ / Drehen ↻
Der Roboter bewegt sich nur, solange der Button gedrückt gehalten wird;
loslassen = stehen bleiben.

Zweite Seite „G1 Joint Control“ (/joint-control, joint_control_page.py):
alle 29 Achsen mit Original- und deutschem Namen, Schieberegler + Eingabefelder
für q/dq/kp/kd/tau, Roboter-Grafik mit Drehachsen, „Ursprungsposition“.

Dritte Seite „G1 Inspire Hands“ (/inspire-hands, inspire_page.py): beide
Inspire-RH56-Hände, Finger einzeln stellen (Regler/Eingabe/Ziehen in der Grafik),
taktile Fingerkräfte als Farbe + Verlauf, Handposen speichern.

Vierte Seite „G1 Vision“ (/vision, vision_page.py): Kopfkamera RealSense D435i
(Livebild, Tiefe, Messen per Klick, 3D-Bild) und LiDAR MID-360 (Punktewolke),
Downloads und HTTP-API.

Fünfte Seite „G1 Coding“ (/coding, coding_page.py): Bewegungsabläufe per Drag & Drop aus
sdk_wrapper-Funktionen und den gespeicherten Positionen/Handposen, Sequenzen speichern und
wiederverwenden, Beschreibung + Parameter jeder Funktion, Python-Export.

Sechste Seite „G1 Chat“ (/chat, chat_page.py): Chatbot nach Wahl verknüpfen (Claude API,
Claude Code, Codex, ChatGPT/OpenAI, Copilot/GitHub Models, Gemini, Ollama, eigener Endpunkt,
eingebettete Weboberfläche).

Start:
    python3 fsm_dash.py                 # echter Roboter auf eth0
    python3 fsm_dash.py --offline       # ohne Roboter (Simulation)
    -> http://<jetson-ip>:8050   (Passwort bei jedem Öffnen: --password / FSM_DASH_PASSWORD,
                                  Standard „iwis“; falsches Passwort -> Roboter sagt „Wrong Password …“)
"""
import argparse
import base64
import os
# NumPy/OpenBLAS: kleine Matrixoperationen (IK, Punktewolken) laufen schneller in einem Thread;
# der Threadpool wartet sonst aktiv und belegt mehrere Kerne (muss vor dem numpy-Import stehen).
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import math
import threading
import time
from pathlib import Path

from dash import Dash, Input, Output, State, ALL, ctx, dcc, html, no_update

import joint_control_page as jcp
import inspire_page as ihp
import vision_page as vip
import coding_page as cdp
import chat_page as chp
import teach_page as tcp
import agent_bridge as agb
import robot_page as rbp
import mapping_page as mpp
import safety

# --------------------------------------------------------------------------
# Zustände
# --------------------------------------------------------------------------
STATES = [
    # key, fsm id, Titel, Untertitel, Akzentfarbe, Bestätigung nötig?
    ("damp", 1, "Dämpfung", "Damp", "#e0a32e", False),
    ("prepare", 4, "Bereit / Stehen", "Prepare", "#3b82f6", False),
    ("walk_locked", 500, "Gehen · Hüfte fest", "Walk 500", "#22a06b", False),
    ("walk_free", 501, "Gehen · Hüfte frei", "Walk 501", "#14b8a6", False),
    ("run", 802, "Laufen", "Run 802", "#ef6c3a", True),
    ("squat", 2, "Hocke", "Squat", "#8b5cf6", False),
    ("zero_torque", 0, "Null-Drehmoment", "Zero Torque", "#d64545", True),
]
STATE_BY_KEY = {s[0]: s for s in STATES}
STATE_BY_ID = {s[1]: s for s in STATES}
# Weitere FSM-IDs, die der Roboter melden kann (nur Anzeige)
EXTRA_FSM_NAMES = {3: "Sitzen", 200: "Start", 702: "Aufstehen (Liegen)",
                   706: "Aufstehen (Hocke)", 801: "Laufen (regulär)"}

# --------------------------------------------------------------------------
# Humanoid-SVG (Seitenansicht, blickt nach rechts)
# Winkel in Grad. Gliedmaßen: 0 = senkrecht nach unten, + = nach vorne.
# torso: 0 = aufrecht, + = nach vorne gelehnt. knee: Beugung (>=0).
# --------------------------------------------------------------------------
POSES = {
    "zero_torque": dict(torso=28, head=45, hip=(18, 10), knee=(55, 45), shoulder=(8, -4), elbow=(4, 2),
                        hang=True, hip_y=112, foot=(25, 20)),
    "damp": dict(torso=10, head=18, hip=(10, 4), knee=(26, 18), shoulder=(4, -3), elbow=(10, 6),
                 hang=True, hip_y=108, foot=(8, 6)),
    "squat": dict(torso=38, head=-20, hip=(105, 95), knee=(125, 118), shoulder=(70, 62), elbow=(12, 10)),
    "prepare": dict(torso=0, head=0, hip=(2, -2), knee=(2, 2), shoulder=(10, -8), elbow=(8, 6)),
    "walk_locked": dict(torso=3, head=0, hip=(24, -18), knee=(6, 22), shoulder=(-22, 20), elbow=(30, 35),
                        badge="lock"),
    "walk_free": dict(torso=5, head=0, hip=(-20, 26), knee=(28, 4), shoulder=(26, -24), elbow=(35, 28),
                      badge="free"),
    "run": dict(torso=16, head=-10, hip=(55, -30), knee=(70, 95), shoulder=(-45, 55), elbow=(85, 90),
                foot=(10, -25), airborne=True),
    # Bewegen: Seitenansicht, blickt nach rechts
    "move_forward": dict(torso=6, head=0, hip=(24, -16), knee=(6, 20), shoulder=(-20, 18), elbow=(30, 32)),
    "move_back": dict(torso=-2, head=0, hip=(-14, 20), knee=(22, 4), shoulder=(16, -16), elbow=(26, 30)),
}

L_THIGH, L_SHIN, L_FOOT, L_TORSO, L_UARM, L_FARM, HEAD_R = 34, 33, 13, 42, 25, 24, 11
W, H, GROUND = 160, 190, 178


def _pt(origin, length, angle_deg, up=False):
    a = math.radians(angle_deg)
    dx, dy = length * math.sin(a), length * math.cos(a)
    return (origin[0] + dx, origin[1] + (dy if up else -dy))


def _limb_chain(p):
    """Gelenkpositionen in mathematischen Koordinaten (y nach oben, Hüfte=(0,0))."""
    hip = (0.0, 0.0)
    legs = []
    for i in range(2):
        knee = _pt(hip, L_THIGH, p["hip"][i])
        shin_a = p["hip"][i] - p["knee"][i]
        ankle = _pt(knee, L_SHIN, shin_a)
        fa = math.radians(90 + p.get("foot", (0, 0))[i])
        heel = (ankle[0] - 4 * math.sin(fa), ankle[1] - 4 * math.cos(fa))
        toe = (ankle[0] + L_FOOT * math.sin(fa), ankle[1] + L_FOOT * math.cos(fa))
        legs.append((hip, knee, ankle, heel, toe))
    shoulder = _pt(hip, L_TORSO, p["torso"], up=True)
    shoulder = (shoulder[0], shoulder[1])
    arms = []
    for i in range(2):
        elbow = _pt(shoulder, L_UARM, p["shoulder"][i])
        hand = _pt(elbow, L_FARM, p["shoulder"][i] + p["elbow"][i])
        arms.append((shoulder, elbow, hand))
    head = _pt(shoulder, 6 + HEAD_R, p["torso"] + p["head"] * 0.6, up=True)
    return legs, arms, shoulder, head


def robot_svg(key, accent, size=150, overlay=""):
    p = POSES[key]
    legs, arms, shoulder, head = _limb_chain(p)
    pts = [q for leg in legs for q in leg] + [q for arm in arms for q in arm] + [shoulder, head]
    min_x = min(q[0] for q in pts) - 14
    max_x = max(q[0] for q in pts) + 14
    lowest = min(min(leg[3][1], leg[4][1], leg[2][1] - 4) for leg in legs)
    if p.get("hang"):
        oy = p["hip_y"]
    else:
        oy = GROUND - 3 + lowest - (14 if p.get("airborne") else 0)
    ox = W / 2 - (min_x + max_x) / 2

    def s(q):  # math -> svg
        return (round(ox + q[0], 1), round(oy - q[1], 1))

    def line(a, b, w, c):
        (x1, y1), (x2, y2) = s(a), s(b)
        return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" '
                f'stroke-width="{w}" stroke-linecap="round"/>')

    def dot(q, r, c):
        x, y = s(q)
        return f'<circle cx="{x}" cy="{y}" r="{r}" fill="{c}"/>'

    near, far, dark = "#e6eaf0", "#8d97a5", "#1e2530"
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{size}" height="{size * H / W:.0f}">']
    # Boden + Schatten
    out.append(f'<line x1="12" y1="{GROUND}" x2="{W - 12}" y2="{GROUND}" stroke="#5b6574" stroke-width="2" stroke-dasharray="4 5"/>')
    if not p.get("hang"):
        sw = 34 if not p.get("airborne") else 22
        out.append(f'<ellipse cx="{W / 2}" cy="{GROUND}" rx="{sw}" ry="4" fill="#000" opacity="0.25"/>')
    # Aufhängung (Gantry) bei schlaffen Zuständen
    if p.get("hang"):
        sx, sy = s(shoulder)
        out.append(f'<line x1="{W / 2 - 40}" y1="4" x2="{W / 2 + 40}" y2="4" stroke="#5b6574" stroke-width="4" stroke-linecap="round"/>')
        out.append(f'<line x1="{W / 2}" y1="4" x2="{sx}" y2="{sy - 4}" stroke="{accent}" stroke-width="2.5" stroke-dasharray="3 3"/>')
    # hintere Gliedmaßen
    hip0, knee, ankle, heel, toe = legs[1]
    out += [line(hip0, knee, 10, far), line(knee, ankle, 9, far), line(heel, toe, 6, far)]
    sh, el, hd = arms[1]
    out += [line(sh, el, 8, far), line(el, hd, 7, far), dot(hd, 4.5, far)]
    # Rumpf
    out.append(line((0, 0), shoulder, 20, near))
    out.append(line((0, 0), _pt((0, 0), L_TORSO * 0.55, p["torso"], up=True), 12, accent))
    out.append(dot((0, 0), 9, near))
    # Kopf mit Visier
    hx, hy = s(head)
    face_a = math.radians(p["torso"] + p["head"])
    vx, vy = hx + 6 * math.cos(face_a), hy + 6 * math.sin(face_a)
    out.append(line(shoulder, head, 6, far))
    out.append(f'<circle cx="{hx}" cy="{hy}" r="{HEAD_R}" fill="{near}"/>')
    out.append(f'<circle cx="{vx:.1f}" cy="{vy:.1f}" r="{HEAD_R * 0.55:.1f}" fill="{dark}"/>')
    out.append(f'<circle cx="{vx + 1.5:.1f}" cy="{vy:.1f}" r="2" fill="{accent}"/>')
    # vordere Gliedmaßen
    hip0, knee, ankle, heel, toe = legs[0]
    out += [line(hip0, knee, 11, near), line(knee, ankle, 10, near), line(heel, toe, 6.5, near),
            dot(knee, 3.5, accent)]
    sh, el, hd = arms[0]
    out += [line(sh, el, 9, near), line(el, hd, 8, near), dot(hd, 5, near), dot(sh, 4, accent), dot(el, 3, accent)]
    # Abzeichen
    badge = p.get("badge")
    if badge == "lock":
        out.append(f'<g transform="translate({W - 34},14)"><rect x="0" y="9" width="20" height="15" rx="3" fill="{accent}"/>'
                   f'<path d="M4 9 V6 a6 6 0 0 1 12 0 V9" fill="none" stroke="{accent}" stroke-width="3"/></g>')
    elif badge == "free":
        out.append(f'<g transform="translate({W - 36},14)" fill="none" stroke="{accent}" stroke-width="3" stroke-linecap="round">'
                   f'<path d="M4 14 a10 6 0 1 0 8 -6"/><path d="M12 2 l0 6 l6 0"/></g>')
    if key == "run":
        for i, y in enumerate((48, 66, 84)):
            out.append(f'<line x1="{14 + i * 4}" y1="{y}" x2="{38 + i * 4}" y2="{y}" stroke="{accent}" stroke-width="3" stroke-linecap="round" opacity="0.7"/>')
    if key == "zero_torque":
        out.append(f'<text x="{W - 12}" y="{GROUND - 8}" text-anchor="end" font-family="sans-serif" font-size="15" font-weight="700" fill="{accent}">0 Nm</text>')
    if key == "damp":
        for i in range(3):
            y = 120 + i * 10
            out.append(f'<path d="M{W - 40} {y} q5 -5 10 0 t10 0 t10 0" fill="none" stroke="{accent}" stroke-width="2.2" opacity="{0.9 - i * 0.25}"/>')
    out.append(overlay)
    out.append("</svg>")
    return "data:image/svg+xml;base64," + base64.b64encode("".join(out).encode()).decode()


# --------------------------------------------------------------------------
# Bewegen: Bilder im selben Stil (160x190, Boden, Schatten, Richtungspfeil oben)
# --------------------------------------------------------------------------
# key, Titel, Untertitel, (vx, vy, vyaw) bei 100 %, Akzentfarbe
# vy > 0 = nach links, vyaw > 0 = gegen den Uhrzeigersinn (von oben gesehen)
MOVES = [
    ("ccw", "Drehen links", "gegen Uhrzeigersinn ↺", (0.0, 0.0, 0.8), "#8b5cf6"),
    ("forward", "Vorwärts", "nach vorne ↑", (0.5, 0.0, 0.0), "#22a06b"),
    ("cw", "Drehen rechts", "im Uhrzeigersinn ↻", (0.0, 0.0, -0.8), "#8b5cf6"),
    ("left", "Links", "seitlich nach links ←", (0.0, 0.3, 0.0), "#3b82f6"),
    ("back", "Rückwärts", "nach hinten ↓", (-0.3, 0.0, 0.0), "#e0a32e"),
    ("right", "Rechts", "seitlich nach rechts →", (0.0, -0.3, 0.0), "#3b82f6"),
]
MOVE_BY_KEY = {m[0]: m for m in MOVES}
WALK_FSM_IDS = (500, 501, 801, 802)
ARROW_Y = 20  # Höhe des Richtungspfeils in allen Bildern


def _arrow(x1, x2, y, c):
    """Gerader Pfeil von x1 nach x2 (Spitze bei x2)."""
    d = 1 if x2 > x1 else -1
    return (f'<line x1="{x1}" y1="{y}" x2="{x2 - d * 8}" y2="{y}" stroke="{c}" stroke-width="5" stroke-linecap="round"/>'
            f'<path d="M{x2} {y} L{x2 - d * 13} {y - 9} L{x2 - d * 13} {y + 9} Z" fill="{c}"/>')


def _turn_arrow(ccw, c):
    """Halbe Ellipse über dem Kopf (Draufsicht-Drehung) mit Pfeilspitze links (↺) bzw. rechts (↻)."""
    cx, rx, ry, y = W / 2, 50, 13, ARROW_Y + 12
    x_from, x_to = (cx + rx, cx - rx) if ccw else (cx - rx, cx + rx)
    sweep = 0 if ccw else 1
    d = -1 if ccw else 1
    return (f'<path d="M{x_from} {y} A{rx} {ry} 0 0 {sweep} {x_to} {y}" fill="none" stroke="{c}" stroke-width="5" stroke-linecap="round"/>'
            f'<path d="M{x_to - d * 1} {y + 11} L{x_to - d * 10} {y - 4} L{x_to + d * 8} {y - 3} Z" fill="{c}"/>')


def _trail(x, y0, d, c):
    """Bewegungsstriche hinter dem Roboter (d = Bewegungsrichtung)."""
    return "".join(f'<line x1="{x - d * i * 4}" y1="{y0 + i * 18}" x2="{x - d * (i * 4 + 22)}" y2="{y0 + i * 18}" '
                   f'stroke="{c}" stroke-width="3" stroke-linecap="round" opacity="0.6"/>' for i in range(3))


def _back_view_svg(key, accent, size=150):
    """Roboter von hinten (wie ihn die bedienende Person sieht: links = links)."""
    near, far, dark = "#e6eaf0", "#8d97a5", "#1e2530"
    cx = W / 2
    spread = {"left": (-24, 0), "right": (0, 24)}.get(key, (0, 0))   # Fußversatz links/rechts
    lean = {"left": -5, "right": 5}.get(key, 0)
    twist = {"ccw": -1, "cw": 1}.get(key, 0)                          # Schultern leicht verdreht

    def line(x1, y1, x2, y2, w, c):
        return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="{w}" stroke-linecap="round"/>'

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{size}" height="{size * H / W:.0f}">',
           f'<line x1="12" y1="{GROUND}" x2="{W - 12}" y2="{GROUND}" stroke="#5b6574" stroke-width="2" stroke-dasharray="4 5"/>',
           f'<ellipse cx="{cx + (spread[0] + spread[1]) / 2}" cy="{GROUND}" rx="{34 + abs(spread[0] + spread[1]) / 2}" ry="4" fill="#000" opacity="0.25"/>']
    hip_y, sh_y, head_y = 108, 68, 46
    # Beine (Hüfte -> Knie -> Knöchel), Füße als kurze Balken
    for side, off in ((-1, spread[0]), (1, spread[1])):
        hx = cx + side * 10 + lean
        ax = cx + side * 12 + off
        kx = (hx + ax) / 2 + side * 2
        out += [line(hx, hip_y, kx, 142, 11, near), line(kx, 142, ax, GROUND - 6, 10, near),
                line(ax - 6, GROUND - 3, ax + 6, GROUND - 3, 6.5, far), f'<circle cx="{kx}" cy="142" r="3.5" fill="{accent}"/>']
    # Becken + Rumpf (Rückenplatte)
    out.append(line(cx - 12 + lean, hip_y, cx + 12 + lean, hip_y, 12, near))
    out.append(f'<rect x="{cx - 16 + lean}" y="{sh_y - 2}" width="32" height="{hip_y - sh_y}" rx="9" fill="{near}"/>')
    out.append(line(cx + lean, sh_y + 8, cx + lean, hip_y - 12, 6, accent))
    # Arme (bei Drehung eine Schulter höher / vorne)
    for side in (-1, 1):
        sx, sy = cx + side * 20 + lean, sh_y + 4 + side * twist * 3
        ex, ey = sx + side * 8, sy + 26
        hx2, hy2 = ex + side * 3 - twist * 4, ey + 24
        col = far if side * twist > 0 else near
        out += [line(sx, sy, ex, ey, 9, col), line(ex, ey, hx2, hy2, 8, col), f'<circle cx="{hx2}" cy="{hy2}" r="5" fill="{col}"/>',
                f'<circle cx="{sx}" cy="{sy}" r="4" fill="{accent}"/>']
    # Hals + Kopf (Hinterkopf, kein Visier)
    out.append(line(cx + lean, sh_y, cx + lean + twist * 2, head_y, 6, far))
    out.append(f'<circle cx="{cx + lean + twist * 3}" cy="{head_y}" r="{HEAD_R}" fill="{near}"/>')
    out.append(f'<circle cx="{cx + lean + twist * 3}" cy="{head_y + 3}" r="3" fill="{dark}"/>')
    # Richtung
    if key == "left":
        out += [_arrow(cx + 36, cx - 44, ARROW_Y, accent), _trail(W - 40, 84, -1, accent)]
    elif key == "right":
        out += [_arrow(cx - 36, cx + 44, ARROW_Y, accent), _trail(40, 84, 1, accent)]
    else:
        out.append(_turn_arrow(key == "ccw", accent))
    out.append("</svg>")
    return "data:image/svg+xml;base64," + base64.b64encode("".join(out).encode()).decode()


def move_svg(key, accent, size=150):
    """Vorwärts/Rückwärts in Seitenansicht (blickt nach rechts), sonst Rückansicht."""
    cx = W / 2
    if key == "forward":
        return robot_svg("move_forward", accent, size, _arrow(cx - 40, cx + 44, ARROW_Y, accent) + _trail(30, 84, 1, accent))
    if key == "back":
        return robot_svg("move_back", accent, size, _arrow(cx + 40, cx - 44, ARROW_Y, accent) + _trail(W - 30, 84, -1, accent))
    return _back_view_svg(key, accent, size)


# --------------------------------------------------------------------------
# Roboter-Backend
# --------------------------------------------------------------------------
class FakeRobot:
    def __init__(self):
        self.fsm = 1

    def _set(self, fsm_id):
        time.sleep(0.3)
        self.fsm = fsm_id
        return 0

    def zero_torque_mode(self): return self._set(0)
    def damp_mode(self): return self._set(1)
    def squat_mode(self): return self._set(2)
    def prepare_mode(self): return self._set(4)
    def walk_mode(self, waist_locked=None): return self._set(500 if waist_locked else 501)
    def run_mode(self): return self._set(802)
    def loco_stop(self): return 0
    def loco_move(self, vx, vy, vyaw, duration_s=None, continuous=True): return 0
    def get_fsm(self): return {"id": self.fsm, "mode": 0}
    def get_battery(self):
        return {"bms": {"soc": 80, "bmsvoltage": [50100], "current": -1800, "temperature": [36], "soh": 100, "cycle": 12}}


class Backend:
    def __init__(self, robot, poll_s=0.7):
        self.robot = robot
        self.cmd_lock = threading.Lock()
        self.status = {"id": None, "mode": None, "ok": False, "error": "Verbinde …", "t": 0.0}
        self.battery = None        # {soc, v, a, temp, t}
        self.log = []
        self.move_lock = threading.Lock()
        self.moving = None         # key der Bewegung, deren Button gerade gedrückt ist
        self.move_cmd = (0.0, 0.0, 0.0)
        self.last_hold = 0.0
        self.speed = 0.5           # Tempo-Regler (Anteil der Höchstgeschwindigkeit)
        threading.Thread(target=self._poll, args=(poll_s,), daemon=True).start()
        threading.Thread(target=self._watchdog, daemon=True).start()

    def _poll(self, poll_s):
        while True:
            try:
                fsm = self.robot.get_fsm()
                ok = fsm.get("id") is not None
                self.status = {**fsm, "ok": ok, "error": None if ok else "FSM-RPC ohne Antwort", "t": time.time()}
            except Exception as exc:  # noqa: BLE001
                self.status = {"id": None, "mode": None, "ok": False, "error": str(exc), "t": time.time()}
            self._poll_battery()
            time.sleep(poll_s)

    def _poll_battery(self):
        try:
            b = self.robot.get_battery() if hasattr(self.robot, "get_battery") else None
            bms = (b or {}).get("bms") or {}
            if bms.get("soc") is None:
                return
            volts = [v for v in (bms.get("bmsvoltage") or []) if v]
            temps = [t for t in (bms.get("temperature") or []) if t]
            self.battery = {"soc": int(bms["soc"]), "v": volts[0] / 1000.0 if volts else None,
                            "a": None if bms.get("current") is None else bms["current"] / 1000.0,
                            "temp": max(temps) if temps else None, "soh": bms.get("soh"),
                            "cycle": bms.get("cycle"), "t": time.time()}
        except Exception:  # noqa: BLE001
            pass

    def _add_log(self, text, ok):
        self.log.insert(0, (time.strftime("%H:%M:%S"), text, ok))
        del self.log[12:]

    def set_state(self, key):
        title = STATE_BY_KEY[key][2]
        calls = {
            "zero_torque": lambda r: r.zero_torque_mode(),
            "damp": lambda r: r.damp_mode(),
            "squat": lambda r: r.squat_mode(),
            "prepare": lambda r: r.prepare_mode(),
            "walk_locked": lambda r: r.walk_mode(waist_locked=True),
            "walk_free": lambda r: r.walk_mode(waist_locked=False),
            "run": lambda r: r.run_mode(),
        }
        if not self.cmd_lock.acquire(timeout=0.5):
            self._add_log(f"{title}: anderer Befehl läuft noch", False)
            return
        try:
            res = calls[key](self.robot)
            code = int(res[0] if isinstance(res, tuple) else (res or 0))
            self._add_log(f"{title} → Code {code}" + ("" if code == 0 else " (abgelehnt)"), code == 0)
        except Exception as exc:  # noqa: BLE001
            self._add_log(f"{title}: Fehler {exc}", False)
        finally:
            self.cmd_lock.release()

    HOLD_TIMEOUT_S = 0.5   # so lange ohne Signal vom gedrückten Button -> Stopp

    def hold(self, key):
        """Ein Signal vom gedrückten Button (der Browser sendet alle 0,2 s eines).
        Jeder Move()-Befehl gilt nur ~1 s (continuous=False); zusätzlich stoppt der
        Wächter-Thread, sobald 0,5 s lang kein Signal mehr kommt."""
        if key not in MOVE_BY_KEY:
            return {"ok": False, "error": "unbekannte Bewegung"}
        _, title, _, unit, _ = MOVE_BY_KEY[key]
        fsm_id = self.status.get("id")
        if fsm_id not in WALK_FSM_IDS:
            if self.moving != "__refused__":
                self._add_log(f"{title}: erst „Gehen“ aktivieren (aktuell FSM {fsm_id})", False)
            return {"ok": False, "error": f"erst „Gehen“ aktivieren (FSM {fsm_id})"}
        with self.move_lock:
            cmd = tuple(round(u * self.speed, 3) for u in unit)
            try:
                code = int(self.robot.loco_move(*cmd, duration_s=None, continuous=False) or 0)
            except Exception as exc:  # noqa: BLE001
                self._add_log(f"{title}: Fehler {exc}", False)
                return {"ok": False, "error": str(exc)}
            if code != 0:
                self._add_log(f"{title} → Code {code} (abgelehnt)", False)
                return {"ok": False, "error": f"Code {code}"}
            if self.moving != key:
                self._add_log(f"{title}: vx {cmd[0]:.2f} · vy {cmd[1]:.2f} m/s · yaw {cmd[2]:.2f} rad/s (gedrückt)", True)
            self.moving, self.move_cmd, self.last_hold = key, cmd, time.monotonic()
        return {"ok": True, "cmd": cmd}

    def release(self):
        """Button losgelassen."""
        with self.move_lock:
            was = self.moving
            self.moving, self.move_cmd = None, (0.0, 0.0, 0.0)
            try:
                self.robot.loco_stop()
            except Exception as exc:  # noqa: BLE001
                self._add_log(f"Stopp: Fehler {exc}", False)
                return {"ok": False}
        if was in MOVE_BY_KEY:
            self._add_log(f"{MOVE_BY_KEY[was][1]}: losgelassen → Stopp", True)
        return {"ok": True}

    def _watchdog(self):
        while True:
            time.sleep(0.1)
            if self.moving and time.monotonic() - self.last_hold > self.HOLD_TIMEOUT_S:
                self._add_log("Kein Signal vom Button → Stopp", False)
                self.release()

    def stop(self):
        self.moving, self.move_cmd = None, (0.0, 0.0, 0.0)
        try:
            self.robot.loco_stop()
            self._add_log("Bewegung gestoppt (loco_stop)", True)
        except Exception as exc:  # noqa: BLE001
            self._add_log(f"Stopp: Fehler {exc}", False)


# --------------------------------------------------------------------------
# Dash-App
# --------------------------------------------------------------------------
CSS = """
:root{--bg:#0f141b;--panel:#171e28;--panel2:#1d2633;--line:#2a3544;--text:#e8edf3;--muted:#8d99a8}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
/* Kopfleiste (bleibt oben stehen -> Stopp/Notfall immer erreichbar) */
.bar{position:sticky;top:0;z-index:20;background:color-mix(in srgb,var(--bg) 88%,transparent);backdrop-filter:blur(10px);
     -webkit-backdrop-filter:blur(10px);border-bottom:1px solid var(--line)}
.bar-in{padding:10px 20px;display:flex;gap:12px 18px;align-items:center;flex-wrap:wrap}
.logo{background:#fff;border-radius:10px;padding:4px 10px;display:flex;align-items:center;flex:none}
.logo img{height:60px;width:auto;display:block}
.brand h1{font-size:18px;margin:0;line-height:1.2;display:flex;align-items:baseline;gap:8px}
.brand h1 .g1{background:#3b82f6;color:#fff;font-size:15px;font-weight:800;letter-spacing:.04em;padding:1px 8px;border-radius:7px}
/* Batterie in der Kopfleiste */
.batt{display:flex;align-items:center;gap:8px;background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:5px 12px;font-size:12px;color:var(--muted)}
.batt .cell{position:relative;width:34px;height:16px;border:2px solid #8d99a8;border-radius:4px;padding:1px}
.batt .cell:after{content:"";position:absolute;right:-5px;top:3px;width:3px;height:6px;background:#8d99a8;border-radius:0 2px 2px 0}
.batt .cell i{display:block;height:100%;border-radius:2px;background:#4cd97b}
.batt.mid .cell i{background:#f5b84b}.batt.low .cell i{background:#ff6b6b}.batt.low{border-color:#7a2f2b}
.batt b{font-size:15px;color:var(--text);font-family:ui-monospace,monospace}
.batt .chg{color:#7fb5ff;font-weight:700}
.batt .tmp{font-family:ui-monospace,monospace;color:var(--text)}.batt .tmp.warm{color:#f5b84b}.batt .tmp.hot{color:#ff6b6b;font-weight:700}
.brand .sub{color:var(--muted);font-size:12px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
/* feste Breiten: beim Reiterwechsel verschiebt sich nichts (Titel/Untertitel unterschiedlich lang) */
html{scrollbar-gutter:stable;overflow-y:scroll}
.brand{flex:none;width:clamp(230px,21vw,330px);min-width:0}
.brand h1{white-space:nowrap}
.now{flex:none;width:230px}.now .name{white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.batt{flex:none;min-width:190px}
.clock{flex:none;display:flex;flex-direction:column;align-items:flex-end;background:var(--panel);border:1px solid var(--line);border-radius:12px;
  padding:4px 12px;min-width:150px;line-height:1.25}
.clock b{font:700 17px ui-monospace,Menlo,monospace;color:var(--text);letter-spacing:.02em}
.clock span{font-size:11.5px;color:var(--muted);white-space:nowrap}
.now{display:flex;align-items:center;gap:10px;background:var(--panel);border:1px solid var(--line);border-radius:12px;
     padding:3px 14px 3px 4px;min-width:200px}
.now img{width:40px;height:auto;display:block}
.now .lbl{font-size:10px;letter-spacing:.08em;text-transform:uppercase;color:var(--muted)}
.now .name{font-size:15px;font-weight:700;line-height:1.2}
.chips{display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.chip{font-size:12px;padding:4px 10px;border-radius:999px;background:var(--panel2);color:var(--muted);white-space:nowrap}
.chip b{color:var(--text);font-weight:600}
.chip.ok{background:#173d2b;color:#5ee0a0}.chip.bad{background:#46201f;color:#ff8f87}
.chip.run{background:color-mix(in srgb,#22a06b 25%,var(--panel2));color:#7ff0b8}
.actions{display:flex;gap:8px;margin-left:auto}
.btn{border:0;border-radius:10px;padding:10px 16px;font-weight:700;font-size:14px;cursor:pointer;font-family:inherit;white-space:nowrap}
.btn.stop{background:#d64545;color:#fff}.btn.damp{background:#e0a32e;color:#1a1200}
.btn:hover{filter:brightness(1.1)}
/* Hauptbereich über die volle Breite: links Zustände + Protokoll, rechts Bewegen.
   4fr:3fr -> Zustands- und Bewegen-Karten sind gleich breit. */
.wrap{padding:16px 20px 20px}
.main{display:grid;grid-template-columns:minmax(0,4fr) minmax(0,3fr);grid-template-rows:auto 1fr;
      grid-template-areas:"states moves" "log moves";gap:16px;min-height:calc(100vh - 100px)}
.a-states{grid-area:states}.a-moves{grid-area:moves}.a-log{grid-area:log}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:16px 18px;min-width:0}
.a-moves{display:flex;flex-direction:column}
.a-moves .move-grid{flex:1;align-content:center}
.a-log{display:flex;flex-direction:column}
.phead{display:flex;flex-wrap:wrap;gap:6px 20px;align-items:center;justify-content:space-between;margin-bottom:14px}
h2{font-size:20px;margin:0}
h2 code{font-size:13px;font-weight:500;color:var(--muted);margin-left:8px}
.hint{color:var(--muted);font-size:14px;line-height:1.45}
.foot{margin-top:14px}
.grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:14px}
.st{background:var(--panel2);border:2px solid transparent;border-radius:16px;padding:12px 8px 14px;color:var(--text);
    cursor:pointer;display:flex;flex-direction:column;align-items:center;gap:4px;transition:transform .12s,border-color .12s,background .12s;font:inherit;min-width:0}
.st:hover{transform:translateY(-2px);border-color:var(--line)}
.st:active{transform:translateY(0)}
.st img{height:clamp(110px,21vh,260px);width:auto;max-width:100%;object-fit:contain}
.st .t{font-weight:700;font-size:clamp(15px,1.15vw,20px);text-align:center;line-height:1.25}
.st .o{font-size:clamp(12px,.85vw,15px);color:var(--text);opacity:.75;font-style:italic;text-align:center}
.st .s{font-size:clamp(12px,.8vw,14px);color:var(--muted);text-align:center}
.fn{font-family:ui-monospace,"SF Mono",Menlo,monospace;font-size:clamp(11.5px,.8vw,14px);background:#0b1016;border:1px solid var(--line);
    color:color-mix(in srgb,var(--acc,#8d99a8) 70%,#fff);border-radius:7px;padding:2px 8px;margin-top:4px;max-width:100%;
    overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.st.warn .s{color:#e8a08a}
.st.active{border-color:var(--acc);background:color-mix(in srgb,var(--acc) 12%,var(--panel2));box-shadow:0 0 0 3px color-mix(in srgb,var(--acc) 25%,transparent)}
.st.active .s::after{content:" · aktiv";color:var(--acc);font-weight:700}
.speed{display:flex;align-items:center;gap:12px;font-size:14px;color:var(--muted);min-width:260px;flex:1;max-width:420px}
.speed>div{flex:1}
.move-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px}
.st.mv{touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
.st.mv img{pointer-events:none;-webkit-user-drag:none}
.st.mv.held{border-color:var(--acc);background:color-mix(in srgb,var(--acc) 14%,var(--panel2));transform:scale(.97);box-shadow:0 0 0 3px color-mix(in srgb,var(--acc) 30%,transparent)}
.st.mv.active .s::after{content:" · läuft"}
.st.dis,.st:disabled{opacity:.32;filter:grayscale(.9);cursor:not-allowed;transform:none!important;pointer-events:none}
.st.dis .fn{text-decoration:line-through}
.btn .fn{display:block;margin:3px auto 0;width:max-content;background:rgba(0,0,0,.25);border-color:transparent;color:inherit;font-weight:500}
.log{font-family:ui-monospace,monospace;font-size:14px;line-height:1.7;overflow-y:auto;flex:1;min-height:120px;max-height:32vh}
.log .e{color:#ff8f87}.log .k{color:#5ee0a0}
@media(max-width:1080px){.main{grid-template-columns:1fr;grid-template-areas:"states" "moves" "log";min-height:0}}
@media(max-width:640px){
  .bar-in{gap:8px 10px;padding:8px 12px}.brand{display:none}.logo{padding:3px 7px}.logo img{height:40px}.now{min-width:0;width:auto;flex:1}.clock{min-width:0}
  .chips .chip.x{display:none}.actions{margin-left:0;width:100%}.actions .btn{flex:1;padding:10px 8px}
  .wrap{padding:12px 12px 24px}.grid{grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}.move-grid{gap:8px}
  .panel{padding:12px}.st img{height:clamp(80px,14vh,140px)}.st .t{font-size:13px}.st .o,.st .s{font-size:11px}
  .fn{font-size:10.5px;padding:1px 5px}.speed{max-width:none}}
"""


def state_button(key):
    _, fsm_id, title, sub, acc, confirm = STATE_BY_KEY[key]
    return html.Button(
        [html.Img(src=robot_svg(key, acc), alt=title), html.Div(title, className="t"), html.Div(sub, className="o"),
         html.Div(f"FSM {fsm_id}" + (" · ⚠ Bestätigung" if confirm else ""), className="s"),
         html.Code(STATE_FUNCS[key], className="fn")],
        id={"type": "fsm", "key": key}, className=state_class(key, False), n_clicks=0, style={"--acc": acc},
        title=f"{title} ({sub}, FSM {fsm_id})")


STATE_FUNCS = {
    "damp": "damp_mode()", "prepare": "prepare_mode()", "walk_locked": "walk_mode(waist_locked=True)",
    "walk_free": "walk_mode(waist_locked=False)", "run": "run_mode()", "squat": "squat_mode()",
    "zero_torque": "zero_torque_mode()",
}
MOVE_FUNCS = {
    "ccw": "loco_move(0, 0, +vyaw)", "forward": "loco_move(+vx, 0, 0)", "cw": "loco_move(0, 0, −vyaw)",
    "left": "loco_move(0, +vy, 0)", "back": "loco_move(−vx, 0, 0)", "right": "loco_move(0, −vy, 0)",
}
MOVE_ORIG = {"ccw": "Turn left (CCW)", "forward": "Move forward", "cw": "Turn right (CW)",
             "left": "Strafe left", "back": "Move backward", "right": "Strafe right"}


def state_class(key, active):
    return "st" + (" warn" if STATE_BY_KEY[key][5] else "") + (" active" if active else "")


HOLD_JS = r"""
(()=>{const of=window.fetch.bind(window);let shown=false;
  window.fetch=async(...a)=>{const r=await of(...a);
    if(r.status===401&&!shown){shown=true;const d=document.createElement('div');d.className='relogin';
      d.innerHTML='<div><b style="font-size:18px">Sitzung abgelaufen</b><span>Das Dashboard wurde neu gestartet oder die Anmeldung ist abgelaufen. Ohne neue Anmeldung werden keine Befehle mehr ausgeführt.</span>'+
        '<button class="btn home">Neu anmelden</button><small style="color:var(--muted)">Weiterleitung in 4 s … (Coding-Programm bleibt erhalten)</small></div>';
      document.body.appendChild(d);const go=()=>location.href='/login?next='+encodeURIComponent(location.pathname);
      d.querySelector('button').onclick=go;setTimeout(go,4000);}
    return r;};})();
(()=>{const upd=()=>{const el=document.getElementById('clock-time');if(!el)return;const d=new Date();
    el.textContent=d.toLocaleTimeString('de-DE');el.title=d.toLocaleDateString('de-DE',{weekday:'long',day:'2-digit',month:'long',year:'numeric'});};
  setInterval(upd,1000);upd();})();
(()=>{let key=null,btn=null,timer=null,inflight=null;
  const post=(u,b)=>fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{}),keepalive:true});
  async function tick(){if(!key||inflight)return;const k=key;
    try{inflight=post('/api/move/hold',{key:k});const j=await(await inflight).json();if(!j.ok&&key===k)end();}
    catch(e){end();}finally{inflight=null;}}
  function start(k,b){if(key)end();key=k;btn=b;b.classList.add('held');tick();timer=setInterval(tick,200);}
  async function end(){if(!key)return;clearInterval(timer);timer=null;key=null;if(btn)btn.classList.remove('held');btn=null;
    post('/api/move/release').catch(()=>{});
    if(inflight){try{await inflight;}catch(e){}post('/api/move/release').catch(()=>{});}}  // ein Befehl unterwegs darf das Loslassen nicht überleben
  document.addEventListener('pointerdown',e=>{const b=e.target.closest('[data-move]');if(!b||e.button!==0)return;
    e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(_){}start(b.dataset.move,b);});
  ['pointerup','pointercancel'].forEach(t=>document.addEventListener(t,()=>end()));
  document.addEventListener('lostpointercapture',e=>{if(e.target.closest&&e.target.closest('[data-move]'))end();});
  document.addEventListener('contextmenu',e=>{if(e.target.closest('[data-move]'))e.preventDefault();});
  document.addEventListener('keydown',e=>{const b=e.target.closest&&e.target.closest('[data-move]');if(b&&(e.key===' '||e.key==='Enter')){e.preventDefault();if(!e.repeat)start(b.dataset.move,b);}});
  document.addEventListener('keyup',e=>{if(key&&(e.key===' '||e.key==='Enter')){e.preventDefault();end();}});
  window.addEventListener('blur',()=>end());
  document.addEventListener('visibilitychange',()=>{if(document.hidden)end();});
  window.addEventListener('pagehide',()=>end());
})();
"""


def move_button(key):
    _, title, sub, _, acc = MOVE_BY_KEY[key]
    return html.Button(
        [html.Img(src=move_svg(key, acc), alt=title), html.Div(title, className="t"), html.Div(MOVE_ORIG[key], className="o"),
         html.Div(sub, className="s"), html.Code(MOVE_FUNCS[key], className="fn")],
        id={"type": "move", "key": key}, className="st mv", style={"--acc": acc}, title=f"{title} – gedrückt halten",
        **{"data-move": key})


LOGO_PATH = Path(__file__).resolve().parent / "assets" / "iwis-logo.svg"


def logo_src():
    try:
        return "data:image/svg+xml;base64," + base64.b64encode(LOGO_PATH.read_bytes()).decode()
    except OSError:
        return None


PAGES = {"/": "Transitions", "/joint-control": "Joint", "/inspire-hands": "Hands",
         "/teach": "Teaching", "/vision": "Vision", "/coding": "Coding", "/mapping": "Mapping",
         "/robot": "Robot"}
PAGE_KEYS = ("/", "/joint-control", "/inspire-hands", "/teach", "/vision", "/coding", "/mapping", "/robot")
UI_STATE_FILE = Path(__file__).resolve().parent / "ui_state.json"
PAGE_SUBS = {"/": "Locomotion-FSM · sdk_wrapper.G1", "/joint-control": "29 Achsen · rt/arm_sdk · rt/lowcmd",
             "/inspire-hands": "2 × 6 Fingerachsen · RH56 · USB-RS485",
             "/vision": "RealSense D435i · Livox MID-360 · Livebild · Tiefe · Punktewolke",
             "/teach": "Von Hand führen · alle Achsen + Finger speichern · für Coding",
             "/coding": "Abläufe per Drag & Drop · sdk_wrapper · Sequenzen",
             "/mapping": "SLAM · Karte aufnehmen · Relokalisieren · Kartenpunkte · Navigation",
             "/robot": "Daten zum Roboter · Wiki zu allen Funktionen"}


DASH_START = time.time()


def _dur(sec):
    sec = int(max(0, sec))
    d, r = divmod(sec, 86400)
    h, r = divmod(r, 3600)
    m = r // 60
    return (f"{d} d " if d else "") + (f"{h} h {m:02d} min" if (d or h) else f"{m} min")


def runtime_view():
    """Laufzeit = seit dem Einschalten (Jetson-Uptime, startet mit dem Roboter); Tooltip mit Details."""
    try:
        up = float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        up = None
    now = time.time()
    txt = "Laufzeit " + (_dur(up) if up is not None else "–")
    tip = []
    if up is not None:
        tip.append(f"Roboter-PC (Jetson) eingeschaltet seit {time.strftime('%d.%m. %H:%M', time.localtime(now - up))} ({_dur(up)})")
    tip.append(f"Dashboard läuft seit {time.strftime('%d.%m. %H:%M', time.localtime(DASH_START))} ({_dur(now - DASH_START)})")
    return txt, " · ".join(tip)


def battery_view(b):
    """Kopfleiste: Batteriesymbol + Ladestand; Tooltip mit Spannung/Strom/Temperatur."""
    if not b or time.time() - b["t"] > 10:
        return [html.Span(className="cell", children=html.I(style={"width": "0%"})), html.Span("Akku –")], "batt", \
            "Batterie: keine Daten (rt/lf/bmsstate)"
    soc = max(0, min(100, b["soc"]))
    cls = "batt" + (" low" if soc < 20 else (" mid" if soc < 50 else ""))
    charging = b["a"] is not None and b["a"] > 0.2
    kids = [html.Span(className="cell", children=html.I(style={"width": f"{soc}%"})), html.B(f"{soc} %")]
    stack = []
    if charging:
        stack.append(html.Span("⚡ lädt", className="chg"))
    elif b["v"] is not None:
        stack.append(html.Span(f"{b['v']:.1f} V"))
    if b["temp"] is not None:
        t = b["temp"]
        stack.append(html.Span(f"🌡 {t} °C", className="tmp" + (" hot" if t >= 50 else (" warm" if t >= 42 else ""))))
    if stack:
        kids.append(html.Span(stack, className="vt"))     # Spannung und Temperatur übereinander
    tip = " · ".join(x for x in [
        f"Batterie {soc} %", None if b["v"] is None else f"{b['v']:.2f} V",
        None if b["a"] is None else f"{b['a']:+.2f} A ({'Laden' if charging else 'Entladen'})",
        None if b["temp"] is None else f"Temperatur max. {b['temp']} °C (Zellen/BMS)",
        None if b.get("soh") is None else f"Zustand {b['soh']} %",
        None if b.get("cycle") is None else f"{b['cycle']} Ladezyklen"] if x)
    return kids, cls, tip


SAFETY_CSS = """
.now{transition:background .3s,border-color .3s,box-shadow .3s}
.now.on{border-color:var(--acc);background:color-mix(in srgb,var(--acc) 20%,var(--panel));box-shadow:0 0 0 1px var(--acc),0 0 16px color-mix(in srgb,var(--acc) 45%,transparent)}
.now.on .name{color:color-mix(in srgb,var(--acc) 55%,#fff)}
.now.off{border-color:#7a2f2b;background:#2a1716}.now.off .name{color:#ff8f87}
.now .nsub{font-size:11px;color:var(--muted);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:170px}
.now .nsub b{color:#4cd97b}
.sc-ok{font-size:14px;color:#9be2b0}
.relogin{position:fixed;inset:0;background:#000c;z-index:400;display:flex;align-items:center;justify-content:center}
.relogin>div{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:22px 26px;max-width:420px;text-align:center;display:flex;flex-direction:column;gap:12px}
.sc-modal{position:fixed;inset:0;background:#000b;z-index:300;display:flex;align-items:center;justify-content:center;padding:16px}
.sc-box{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:18px 20px;width:min(640px,96vw);max-height:92vh;overflow:auto;
  display:flex;flex-direction:column;gap:12px;box-shadow:0 20px 60px #000a}
.sc-box h2{margin:0;font-size:19px;display:flex;gap:10px;align-items:center}
.sc-box h2 small{font-size:13px;color:var(--muted);font-weight:500}
.sc-items{display:flex;flex-direction:column;gap:5px}
.sc-it{font-size:14px;padding:6px 10px;border-radius:8px;border:1px solid var(--line);background:var(--panel2)}
.sc-it.ok{border-color:#1f6b43;color:#9be2b0}.sc-it.warn{border-color:#7a5a1f;color:#ffd48a;background:#2d2412}
.sc-it.block{border-color:#7a2f2b;color:#ffb3ad;background:#46201f;font-weight:600}
.sc-lbl{font-size:11px;letter-spacing:.08em;text-transform:uppercase;color:var(--muted)}
.sc-check label{display:flex!important;gap:10px;align-items:flex-start;font-size:14.5px;padding:8px 10px;border:1px solid var(--line);border-radius:9px;
  margin-bottom:6px;cursor:pointer;background:#0b1016;line-height:1.35}
.sc-check input{width:18px;height:18px;margin-top:1px;flex:none}
.sc-btns{display:flex;gap:10px;justify-content:flex-end;flex-wrap:wrap}
.sc-btns .btn:disabled{opacity:.4;cursor:not-allowed}
.sc-q{font-size:16px;font-weight:700;margin-top:2px}
.sc-ask{font-size:14.5px;padding:8px 10px;border:1px solid #7a5a1f;border-radius:9px;background:#2d2412;color:#ffd48a}
.sc-btns .btn{min-width:110px;font-size:15px}
/* einklappbare Bereiche */
.phead .clp{margin-left:auto;order:99;background:none;border:1px solid var(--line);color:var(--muted);border-radius:8px;width:28px;height:26px;
  cursor:pointer;font-size:13px;line-height:1;flex:none;display:inline-flex;align-items:center;justify-content:center}
.phead .clp:hover{color:var(--text);border-color:#3b82f6}
.phead.clph{cursor:pointer}
.panel.collapsed{align-self:start!important;height:auto!important;min-height:0!important}
.panel.collapsed>:not(.phead){display:none!important}
.panel.collapsed>.phead{margin-bottom:0!important;border-bottom:none!important}
.panel.collapsed .clp{transform:rotate(-90deg)}
/* Chat als Pop-up */
.chfab{position:fixed;right:18px;bottom:18px;z-index:250;border-radius:999px;padding:12px 18px;font-size:15px;font-weight:700;border:1px solid #2c5491;
  background:#1e3a66;color:#fff;cursor:pointer;box-shadow:0 8px 24px #0008;display:flex;gap:8px;align-items:center}
.chfab:hover{background:#25497f}
.chpop.moved{right:auto;bottom:auto}
.chpop.dragging{opacity:.92;user-select:none}
.chpop{position:fixed;right:18px;bottom:76px;z-index:260;width:min(560px,calc(100vw - 24px));height:min(720px,calc(100vh - 110px));
  background:var(--bg,#0d131b);border:1px solid var(--line);border-radius:16px;box-shadow:0 20px 60px #000c;display:none;flex-direction:column;
  resize:both;overflow:hidden;min-width:340px;min-height:360px;max-width:calc(100vw - 24px);max-height:calc(100vh - 90px)}
.chpop.open{display:flex}
.chpop.wide{width:min(1100px,calc(100vw - 24px))}
.chpop-h{display:flex;align-items:center;gap:8px;padding:8px 12px;border-bottom:1px solid var(--line);font-weight:700;cursor:move;user-select:none}
.chpop-h .sp{flex:1}
.chpop-h button{background:none;border:1px solid var(--line);color:var(--muted);border-radius:8px;padding:3px 9px;cursor:pointer;font:inherit;font-size:13px}
.chpop-h button:hover{color:var(--text)}
.chpop-b{flex:1;overflow:auto;padding:10px;min-height:0}
.chpop-b>.wrap,.chpop #ch-root,.chpop .ch-main{height:100%}
.chpop .wrap{padding:0!important;max-width:none!important;margin:0!important}
.chpop .ch-main{grid-template-columns:1fr!important;grid-template-rows:100% auto}
.chpop.wide .ch-main{grid-template-columns:minmax(0,1fr) minmax(260px,340px)!important;grid-template-rows:100%}
.chpop.wide .ch-form{max-height:100%;overflow:auto}
.chpop .ch-chat{height:100%!important;min-height:0!important}
"""


def safety_items_view(res):
    """Nur Probleme anzeigen; ist alles in Ordnung, eine grüne Zeile."""
    icon = {"ok": "✓", "warn": "⚠", "block": "⛔"}
    bad = [i for i in res["items"] if i["level"] != "ok"]
    if not bad:
        return [html.Div("✓ Automatische Prüfung in Ordnung (Verbindung, Übergang, Akku)", className="sc-ok")]
    return [html.Div(f"{icon[i['level']]} {i['text']}", className="sc-it " + i["level"]) for i in bad]


# ---------------------------------------------------------------------------
# Tag-Modus: helle Variante aller Seiten-Styles automatisch erzeugen
# ---------------------------------------------------------------------------
import colorsys as _cs
import re as _re

_HEX = _re.compile(r"#([0-9a-fA-F]{8}|[0-9a-fA-F]{6}|[0-9a-fA-F]{4}|[0-9a-fA-F]{3})\b")
LIGHT_VARS = ("html.light{--bg:#eef2f6;--panel:#ffffff;--panel2:#f3f6f9;--line:#d3dbe5;--text:#17202b;--muted:#5a6878;"
              "color-scheme:light}\nhtml.light body{background:var(--bg);color:var(--text)}\n")


def _light_hex(m):
    h = m.group(1)
    if len(h) in (3, 4):
        rgb, a = "".join(c * 2 for c in h[:3]), "".join(c * 2 for c in h[3:])
    else:
        rgb, a = h[:6], h[6:]
    r, g, b = (int(rgb[i:i + 2], 16) / 255 for i in (0, 2, 4))
    if (r, g, b) in ((1.0, 1.0, 1.0), (0.0, 0.0, 0.0)):
        return m.group(0)                       # Weiß auf Akzenten / Schatten bleiben
    hh, l, sat = _cs.rgb_to_hls(r, g, b)
    if sat > 0.45 and 0.3 <= l <= 0.68:
        l2 = l * 0.82                           # Akzentfarbe: etwas dunkler für hellen Grund
    elif l < 0.25:
        l2 = 1 - l * 0.5                        # dunkle Flächen -> fast weiß (Farbton bleibt)
    else:
        l2 = 1 - l                              # helle Schrift -> dunkel, mittlere Töne spiegeln
    r2, g2, b2 = _cs.hls_to_rgb(hh, max(0.0, min(1.0, l2)), sat)
    return "#%02x%02x%02x%s" % (round(r2 * 255), round(g2 * 255), round(b2 * 255), a)


def _prefix(sel):
    out, depth, cur = [], 0, ""
    for ch in sel:
        depth += ch == "("
        depth -= ch == ")"
        if ch == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += ch
    out.append(cur)
    res = []
    for x in (y.strip() for y in out):
        if x.startswith(":root"):
            res.append("html.light" + x[5:])
        elif x.startswith("html"):
            res.append("html.light" + x[4:])
        else:
            res.append("html.light " + x)
    return ",".join(res)


def light_css(css):
    """Nur die Deklarationen mit Farben, unter html.light, mit umgerechneten Farben."""
    css = _re.sub(r"/\*.*?\*/", "", css, flags=_re.S)
    out, i, n = [], 0, len(css)

    def rules(block):
        res = []
        for sel, body in _re.findall(r"([^{}]+)\{([^{}]*)\}", block):
            decls = [d for d in body.split(";") if _HEX.search(d)]
            if decls and sel.strip():
                res.append(_prefix(sel.strip()) + "{" + ";".join(_HEX.sub(_light_hex, d) for d in decls) + "}")
        return res

    while i < n:
        at = css.find("@", i)
        if at < 0:
            out += rules(css[i:])
            break
        out += rules(css[i:at])
        br = css.find("{", at)
        depth, j = 1, br + 1
        while j < n and depth:
            depth += {"{": 1, "}": -1}.get(css[j], 0)
            j += 1
        inner = rules(css[br + 1:j - 1])
        if inner and css[at:br].strip().startswith("@media"):
            out.append(css[at:br].strip() + "{" + "".join(inner) + "}")
        i = j
    return "\n".join(out)


THEME_CSS = """
.topright{position:absolute;top:8px;right:12px;z-index:30;display:flex;gap:6px;align-items:center}
.themebtn{display:inline-flex;align-items:center;gap:6px;padding:5px 11px;border-radius:999px;
  border:1px solid var(--line);background:var(--panel);color:var(--text);font:600 12.5px system-ui,sans-serif;cursor:pointer;
  box-shadow:0 2px 8px #0003}
.themebtn:hover{border-color:#3b82f6}
.themebtn .ic{font-size:15px;line-height:1}
/* ---------- Kopfzeile: Logo | Reiter + Status darunter | Notfall-Knöpfe | Tag/Nacht ---------- */
.bar-in{padding:8px 18px;gap:10px 22px;flex-wrap:nowrap;justify-content:space-between}
.logo{padding:5px 12px}.logo img{height:74px}
.brand{display:none}
.hmid{flex:1 1 auto;min-width:0;max-width:1100px;display:flex;flex-direction:column;gap:7px}
.navtabs{display:flex}.navtabs a{flex:1;text-align:center;padding:7px 10px}
.hstat{display:flex;gap:8px;align-items:stretch;justify-content:space-between}
.hstat>*{flex:1 1 0;min-width:0;justify-content:center}
.now{width:auto;max-width:none;padding:2px 12px 2px 4px;flex-grow:1.5}.now img{width:32px}.now .lbl{display:none}
.now .name{font-size:14px}.now .nsub{font-size:10.5px}
.batt{min-width:0;padding:3px 10px;white-space:nowrap}
.batt .vt{display:flex;flex-direction:column;line-height:1.15;font-size:11px;gap:1px}
.clock{flex-direction:row;align-items:center;gap:8px;min-width:0;padding:4px 10px}.clock b{font-size:15px}
.chips{flex-wrap:nowrap;overflow:hidden;gap:4px}.chips .chip{font-size:11.5px;padding:3px 8px}.chip.x{display:none}
.cpuw{display:flex;align-items:center;gap:8px;background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:4px 10px;
  font-size:12px;color:var(--muted);white-space:nowrap}
.cpuw b{font:700 14px ui-monospace,monospace;color:var(--text)}
.cpuw .bar2{width:42px;height:8px;border-radius:4px;background:var(--panel2);overflow:hidden;flex:none}
.cpuw .bar2 i{display:block;height:100%;background:#4cd97b;border-radius:4px}
.cpuw.mid .bar2 i{background:#f5b84b}.cpuw.hi .bar2 i{background:#ff6b6b}.cpuw.hi b{color:#ff8f87}
.cpuw .tmp.warm{color:#f5b84b}.cpuw .tmp.hot{color:#ff6b6b;font-weight:700}
.actions{flex:none;margin-left:0;gap:8px;align-self:stretch;align-items:stretch}
.actions .btn{display:flex;flex-direction:column;justify-content:center;align-items:center;padding:8px 14px;line-height:1.25}
/* Tag/Nacht als Schalter in der Statuszeile (gleiche Kachel-Optik wie Akku/CPU) */
.hstat>.themebtn{flex:0 0 auto;display:flex;align-items:center;justify-content:center;gap:7px;padding:4px 11px;border-radius:12px;
  box-shadow:none;background:var(--panel);border:1px solid var(--line);cursor:pointer}
.themebtn .sun,.themebtn .moon{font-size:14px;line-height:1;opacity:.45;transition:opacity .2s}
html:not(.light) .themebtn .moon,html.light .themebtn .sun{opacity:1}
.themebtn .track{position:relative;width:34px;height:18px;border-radius:999px;background:#2a3a55;border:1px solid var(--line);flex:none}
.themebtn .track i{position:absolute;top:2px;left:18px;width:12px;height:12px;border-radius:50%;background:#7fb5ff;transition:left .2s,background .2s}
html.light .themebtn .track{background:#fde7a6}html.light .themebtn .track i{left:2px;background:#f59e0b}
/* Status-Chips: „verbunden“/FSM ausgeblendet – nur Warnungen (keine Verbindung) und laufende Bewegung bleiben sichtbar */
.hstat>.chips{flex:0 0 auto}.chips .chip{display:none}.chips .chip.bad,.chips .chip.run{display:inline-block}
.chips:not(:has(.chip.bad,.chip.run)){display:none}
@media(max-width:1600px){.clock span{display:none}.now .nsub{display:none}.actions .btn{white-space:normal;max-width:130px;text-align:center}}
@media(max-width:1250px){.bar-in{flex-wrap:wrap}.hmid{order:5;flex-basis:100%;max-width:none}.logo img{height:56px}.actions{margin-left:auto}}
@media(max-width:760px){.hstat{flex-wrap:wrap}.hstat>*{flex:1 1 40%}.cpuw .bar2{display:none}}
@media(max-width:640px){.logo img{height:40px}.actions{order:9;width:100%}.navtabs{overflow-x:auto}.navtabs a{flex:none}}
html.light .logo{box-shadow:0 0 0 1px var(--line)}
html.light .sc-modal,html.light .relogin{background:#1b263399}
html.light .bar{background:color-mix(in srgb,var(--bg) 90%,transparent)}
html.light .chfab{background:#2563eb;border-color:#1d4ed8}
html.light .chpop{background:var(--bg)}
html.light img#vi-img,html.light canvas{color-scheme:dark}
"""
THEME_HEAD = ("<script>try{var u=JSON.parse(localStorage.getItem('g1-ui')||'{}');"
              "if(u.theme==='light')document.documentElement.classList.add('light');}catch(e){}</script>")


def state_check(guard, key):
    """Kurzfassung der Sicherheitsprüfung für Zustandsknöpfe in JS-Seiten."""
    if guard is None:
        return {"ok": True, "blockers": [], "manual": []}
    res = guard.check(key)
    return {"ok": res["ok"], "blockers": safety.blockers(res), "manual": res["manual"], "active": res["current"] == res["fsm"]}


def register_state_api(app, backend, guard, teach_link=None):
    """Zustandswechsel für JS-Seiten (Teachen): Prüfung + Ja/Nein-Abfrage, danach umschalten.
    Außerdem die gespeicherte Ansicht (eingeklappte Bereiche, letzte Seite, Chat-Fenster)."""
    import json as _json
    from flask import jsonify, request
    server = app.server
    ui_lock = threading.Lock()

    @server.post("/api/state/set")
    def st_set():
        b = request.get_json(silent=True) or {}
        key = b.get("target")
        if key not in safety.TARGETS:
            return jsonify({"ok": False, "msg": "Unbekannter Zustand"})
        title = safety.TARGETS[key][1]
        res = guard.check(key) if guard else {"ok": True, "items": [], "manual": [], "current_name": "–", "current": None, "fsm": None}
        if not res["ok"]:
            return jsonify({"ok": False, "msg": "🛡 " + "; ".join(safety.blockers(res))})
        if res.get("current") == res.get("fsm"):
            return jsonify({"ok": True, "msg": f"„{title}“ ist bereits aktiv"})
        if guard and guard.needs_dialog(res) and not b.get("confirm"):
            lines = [f"Aktuell: {res['current_name']}"] + ["⚠ " + i["text"] for i in res["items"] if i["level"] == "warn"] \
                + ["👉 " + m for m in res["manual"]]
            return jsonify({"ok": False, "confirm": {"title": f"Zu „{title}“ wechseln?", "lines": lines}})
        if teach_link is not None and teach_link.phase != "off":
            return jsonify({"ok": False, "msg": "Erst Teachen beenden"})
        if guard:
            guard.prepare_switch()
        if b.get("confirm"):
            backend._add_log("🛡 Sicherheitsabfrage mit Ja bestätigt", True)
        backend.set_state(key)
        last = backend.log[0] if backend.log else ("", title, True)
        return jsonify({"ok": bool(last[2]), "msg": last[1]})

    cpu_state = {"top": [], "t": 0.0}

    @server.get("/api/sys")
    def api_sys():
        import psutil
        now = time.time()
        if now - cpu_state["t"] > 5:                 # Prozessliste nur alle 5 s
            cpu_state["t"] = now
            procs = []
            for p in psutil.process_iter(["name", "cmdline", "cpu_percent"]):
                try:
                    cl = p.info["cmdline"] or []
                    name = next((os.path.basename(c) for c in cl[1:] if c.endswith(".py")), None) or p.info["name"]
                    procs.append((name, p.info["cpu_percent"] or 0.0))
                except (psutil.Error, IndexError):
                    pass
            cpu_state["top"] = sorted(procs, key=lambda x: -x[1])[:4]
        temp = None
        try:
            for z in Path("/sys/devices/virtual/thermal").glob("thermal_zone*"):
                if (z / "type").read_text().strip() in ("cpu-thermal", "CPU-therm"):
                    temp = int((z / "temp").read_text()) / 1000
        except (OSError, ValueError):
            pass
        return jsonify({"cpu": psutil.cpu_percent(None), "cores": psutil.cpu_count(), "load": list(os.getloadavg()),
                        "ram": psutil.virtual_memory().percent, "temp": temp, "top": cpu_state["top"]})

    @server.get("/api/ui/state")
    def ui_get():
        try:
            return jsonify(_json.loads(UI_STATE_FILE.read_text(encoding="utf-8")))
        except (OSError, ValueError):
            return jsonify({})

    @server.post("/api/ui/state")
    def ui_set():
        b = request.get_json(silent=True) or {}
        with ui_lock:
            try:
                cur = _json.loads(UI_STATE_FILE.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                cur = {}
            for k in ("collapsed", "page", "chat", "theme", "ts"):
                if k in b:
                    cur[k] = b[k]
            tmp = UI_STATE_FILE.with_suffix(".tmp")
            tmp.write_text(_json.dumps(cur, ensure_ascii=False), encoding="utf-8")
            tmp.replace(UI_STATE_FILE)
        return jsonify({"ok": True})


UI_JS = r"""
(()=>{
/* ---------- Ja/Nein-Abfrage (für alle Seiten) ---------- */
const esc=s=>String(s==null?'':s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
window.g1Confirm=function(title,lines,yes,blocked){return new Promise(res=>{
  const m=document.createElement('div');m.className='sc-modal';
  m.innerHTML=`<div class="sc-box"><h2><span>🛡 ${esc(title)}</span></h2>`+
    ((lines||[]).length?`<div class="sc-items">${lines.map(l=>{const c=/^⛔/.test(l)?'block':(/^⚠/.test(l)?'warn':(/^👉/.test(l)?'ask':'plain'));
      return c==='ask'?`<div class="sc-ask">${esc(l)}</div>`:(c==='plain'?`<div class="hint">${esc(l)}</div>`:`<div class="sc-it ${c}">${esc(l)}</div>`);}).join('')}</div>`:'')+
    `<div class="sc-btns">${blocked?'<button class="btn sec" data-x="0">Schließen</button>':`<button class="btn sec" data-x="0">Nein</button><button class="btn home" data-x="1">${esc(yes||'Ja')}</button>`}</div></div>`;
  document.body.appendChild(m);const y=m.querySelector('[data-x="1"]');if(y)y.focus();
  const done=v=>{m.remove();document.removeEventListener('keydown',kd,true);res(v);};
  const kd=e=>{if(e.key==='Escape'){e.preventDefault();done(false);}};document.addEventListener('keydown',kd,true);
  m.addEventListener('click',e=>{const b=e.target.closest('[data-x]');if(b)done(b.dataset.x==='1');else if(e.target===m)done(false);});});};

/* ---------- gespeicherte Ansicht ---------- */
let UIS={collapsed:{},page:'/',chat:{open:false,wide:false},ts:0};
try{Object.assign(UIS,JSON.parse(localStorage.getItem('g1-ui')||'{}'));}catch(e){}
let saveT=null;
function saveUI(){UIS.ts=Date.now();try{localStorage.setItem('g1-ui',JSON.stringify(UIS));}catch(e){}
  clearTimeout(saveT);saveT=setTimeout(()=>fetch('/api/ui/state',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(UIS)}).catch(()=>{}),400);}
let serverLoaded=false;
fetch('/api/ui/state').then(r=>r.ok?r.json():{}).then(s=>{if(s&&s.ts&&s.ts>(UIS.ts||0)){Object.assign(UIS,s);try{localStorage.setItem('g1-ui',JSON.stringify(UIS));}catch(e){}
  document.querySelectorAll('.panel[data-clk]').forEach(applyClp);applyChat();applyTheme();}serverLoaded=true;restorePage();}).catch(()=>{serverLoaded=true;restorePage();});

/* ---------- Tag / Nacht ---------- */
function applyTheme(){const light=UIS.theme==='light';document.documentElement.classList.toggle('light',light);
  const b=document.getElementById('themebtn');if(!b)return;
  b.setAttribute('aria-pressed',light?'true':'false');
  b.title=light?'Zur dunklen Darstellung (Nacht) wechseln':'Zur hellen Darstellung (Tag) wechseln';}
document.addEventListener('click',e=>{if(!e.target.closest('#themebtn'))return;UIS.theme=UIS.theme==='light'?'dark':'light';applyTheme();saveUI();});
applyTheme();setTimeout(applyTheme,300);setTimeout(applyTheme,1500);

/* ---------- einklappbare Bereiche ---------- */
function clpKey(p){const h=p.querySelector(':scope>.phead h2, :scope>.phead h3');const t=h?(h.childNodes[0]&&h.childNodes[0].textContent||h.textContent):'';
  const pg=p.closest('#chpop')?'chat':location.pathname;return pg+'|'+t.trim().slice(0,40);}
function applyClp(p){const c=!!UIS.collapsed[p.dataset.clk];p.classList.toggle('collapsed',c);const b=p.querySelector(':scope>.phead>.clp');if(b)b.title=c?'Bereich aufklappen':'Bereich einklappen';}
function scanPanels(){document.querySelectorAll('.panel').forEach(p=>{const h=p.querySelector(':scope>.phead');if(!h)return;
  const k=clpKey(p);if(p.dataset.clk===k&&h.querySelector(':scope>.clp'))return;
  p.dataset.clk=k;if(!h.querySelector(':scope>.clp')){const b=document.createElement('button');b.type='button';b.className='clp';b.textContent='▾';h.appendChild(b);h.classList.add('clph');}
  if(UIS.collapsed[k]===undefined&&p.classList.contains('ch-form')&&p.closest('#chpop'))UIS.collapsed[k]=true;
  applyClp(p);});}
document.addEventListener('click',e=>{const h=e.target.closest('.phead.clph');if(!h)return;
  if(!e.target.closest('.clp')&&e.target.closest('button,a,input,select,textarea,label,code'))return;
  const p=h.parentElement;if(!p||!p.dataset.clk)return;UIS.collapsed[p.dataset.clk]=!UIS.collapsed[p.dataset.clk];applyClp(p);saveUI();});

/* ---------- letzte Seite ---------- */
let restored=false;
function restorePage(){if(restored)return;restored=true;
  if(sessionStorage.getItem('g1-restored'))return;sessionStorage.setItem('g1-restored','1');
  if(location.pathname==='/chat'){UIS.chat.open=true;applyChat();}
  if((location.pathname==='/'||location.pathname==='/chat')&&UIS.page&&UIS.page!=='/'){
    const tryNav=n=>{const a=[...document.querySelectorAll('.navtabs a')].find(x=>x.getAttribute('href')===UIS.page);
      if(a)a.click();else if(n<40)setTimeout(()=>tryNav(n+1),150);};tryNav(0);}}
let lastPath=null;
setInterval(()=>{const p=location.pathname;if(p!==lastPath){lastPath=p;
  if(p==='/chat'){UIS.chat.open=true;applyChat();const a=document.querySelector('.navtabs a[href="/"]');if(a)a.click();return;}
  if(restored&&UIS.page!==p){UIS.page=p;saveUI();}}
  scanPanels();},400);

/* ---------- CPU in der Kopfzeile ---------- */
(function(){let busy=false;
  async function cpu(){const el=document.getElementById('cpu');if(!el||busy||document.hidden)return;busy=true;
    try{const d=await (await fetch('/api/sys')).json();const p=Math.round(d.cpu);
      el.className='cpuw'+(p>=85?' hi':(p>=65?' mid':''));
      const t=d.temp;
      el.innerHTML=`<span>CPU</span><span class="bar2"><i style="width:${Math.min(100,p)}%"></i></span><b>${p} %</b>`+
        (t!=null?`<span class="tmp${t>=80?' hot':(t>=70?' warm':'')}">🌡 ${Math.round(t)} °C</span>`:'');
      el.title=`CPU ${p} % (${d.cores} Kerne) · Last ${d.load.map(x=>x.toFixed(1)).join(' / ')} · RAM ${d.ram} %`+(t!=null?` · ${t.toFixed(1)} °C`:'')+
        (d.top&&d.top.length?'\nMeiste CPU: '+d.top.map(x=>x[0]+' '+Math.round(x[1])+' %').join(', '):'');
    }catch(e){}finally{busy=false;}}
  setInterval(cpu,2000);setTimeout(cpu,500);})();

/* ---------- Chat-Pop-up ---------- */
function clampChat(p){if(!p.classList.contains('moved'))return;const r=p.getBoundingClientRect(),W=window.innerWidth,H=window.innerHeight;
  let x=parseFloat(p.style.left)||0,y=parseFloat(p.style.top)||0;
  x=Math.max(Math.min(x,W-Math.min(r.width,120)),Math.min(0,W-r.width));x=Math.max(-r.width+120,x);   // mind. 120 px sichtbar
  y=Math.max(0,Math.min(y,H-40));                                                                  // Kopf bleibt erreichbar
  p.style.left=x+'px';p.style.top=y+'px';return [x,y];}
function applyChat(){const p=document.getElementById('chpop'),f=document.getElementById('chfab');if(!p)return;
  p.classList.toggle('open',!!UIS.chat.open);p.classList.toggle('wide',!!UIS.chat.wide);if(f)f.style.display=UIS.chat.open?'none':'';
  if(UIS.chat.w&&UIS.chat.h){p.style.width=UIS.chat.w+'px';p.style.height=UIS.chat.h+'px';}
  if(UIS.chat.x!=null&&UIS.chat.y!=null){p.classList.add('moved');p.style.left=UIS.chat.x+'px';p.style.top=UIS.chat.y+'px';if(UIS.chat.open)clampChat(p);}
  else{p.classList.remove('moved');p.style.left='';p.style.top='';}}
// frei verschieben: am Kopf des Chatfensters ziehen (Maus/Touch); Doppelklick = zurück nach unten rechts
(function(){let d=null;
  document.addEventListener('pointerdown',e=>{const h=e.target.closest('#chpop-h');if(!h||e.target.closest('button')||e.button>0)return;
    const p=document.getElementById('chpop'),r=p.getBoundingClientRect();
    d={p:p,dx:e.clientX-r.left,dy:e.clientY-r.top,id:e.pointerId};p.classList.add('moved','dragging');p.style.left=r.left+'px';p.style.top=r.top+'px';
    try{h.setPointerCapture(e.pointerId);}catch(_){}e.preventDefault();});
  document.addEventListener('pointermove',e=>{if(!d||e.pointerId!==d.id)return;d.p.style.left=(e.clientX-d.dx)+'px';d.p.style.top=(e.clientY-d.dy)+'px';clampChat(d.p);});
  const end=e=>{if(!d||e.pointerId!==d.id)return;const xy=clampChat(d.p);d.p.classList.remove('dragging');
    UIS.chat.x=Math.round(xy[0]);UIS.chat.y=Math.round(xy[1]);saveUI();d=null;};
  document.addEventListener('pointerup',end);document.addEventListener('pointercancel',end);
  document.addEventListener('dblclick',e=>{if(!e.target.closest('#chpop-h')||e.target.closest('button'))return;delete UIS.chat.x;delete UIS.chat.y;applyChat();saveUI();});
  window.addEventListener('resize',()=>{const p=document.getElementById('chpop');if(p&&p.classList.contains('open')&&p.classList.contains('moved')){const xy=clampChat(p);if(xy){UIS.chat.x=Math.round(xy[0]);UIS.chat.y=Math.round(xy[1]);}}});
})();
document.addEventListener('click',e=>{
  if(e.target.closest('#chfab')){UIS.chat.open=true;applyChat();saveUI();setTimeout(()=>{const t=document.getElementById('ch-in');if(t)t.focus();},300);return;}
  if(e.target.closest('#chpop-x')){UIS.chat.open=false;applyChat();saveUI();return;}
  if(e.target.closest('#chpop-wide')){UIS.chat.wide=!UIS.chat.wide;delete UIS.chat.w;delete UIS.chat.h;const p=document.getElementById('chpop');p.style.width='';p.style.height='';applyChat();saveUI();}});
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&UIS.chat.open&&!document.querySelector('.sc-modal')){const p=document.getElementById('chpop');
  if(p&&p.contains(document.activeElement)){UIS.chat.open=false;applyChat();saveUI();}}});
// Größe merken (CSS resize)
let ro=null;const watchSize=()=>{const p=document.getElementById('chpop');if(!p||ro||!window.ResizeObserver){if(!p)setTimeout(watchSize,300);return;}
  let t=null;ro=new ResizeObserver(()=>{if(!p.classList.contains('open'))return;clearTimeout(t);t=setTimeout(()=>{
    const w=Math.round(p.offsetWidth),h=Math.round(p.offsetHeight);if(Math.abs((UIS.chat.w||0)-w)>4||Math.abs((UIS.chat.h||0)-h)>4){UIS.chat.w=w;UIS.chat.h=h;saveUI();}},500);});ro.observe(p);applyChat();};
watchSize();
})();
"""


def build_app(backend, joint_link, hand_link, vision_link, coding_runner, guard=None, teach_link=None, agent=None,
              mapping=None):
    app = Dash(__name__, title="G1 · Transitions", update_title=None)
    app.index_string = (app.index_string.replace("{%css%}", "{%css%}<style>" + CSS + SAFETY_CSS + jcp.CSS + ihp.CSS + vip.CSS + cdp.CSS + chp.CSS + tcp.CSS + agb.CSS + rbp.CSS + mpp.CSS + "</style><style id=\"light-css\">"
                        + light_css(CSS + SAFETY_CSS + jcp.CSS + ihp.CSS + vip.CSS + cdp.CSS + chp.CSS + tcp.CSS + agb.CSS + rbp.CSS + mpp.CSS)
                        + "\n" + LIGHT_VARS + THEME_CSS + "</style>" + THEME_HEAD)
                        .replace("{%renderer%}", "{%renderer%}<script>" + HOLD_JS + jcp.JS + ihp.JS + vip.JS + UI_JS + cdp.JS + chp.JS + tcp.JS + agb.JS + rbp.JS + mpp.JS + "</script>"))
    jcp.register(app, joint_link)

    def motor_temps():
        rob = getattr(joint_link, "robot", None)
        msg = rob._lowstate_msg() if rob is not None and not joint_link.offline else None
        if msg is None:
            return None
        out = []
        for i in range(29):
            t = getattr(msg.motor_state[i], "temperature", None)
            try:
                out.append(int(max(t)) if hasattr(t, "__len__") else int(t))
            except (TypeError, ValueError):
                out.append(None)
        return out
    rbp.register(app, backend, joint_link, STATES, motor_temps)
    if mapping is not None:
        mpp.register(app, mapping)
    ihp.register(app, hand_link)
    vip.register(app, vision_link)
    cdp.register(app, coding_runner)
    chp.register(app, coding_runner)
    register_state_api(app, backend, guard, teach_link)
    if getattr(coding_runner, "objnav", None) is not None:
        import object_nav
        object_nav.register(app, coding_runner.objnav)
        object_nav.register_auto(app, coding_runner.objnav)
    if agent is not None:
        agb.register(app, agent, current_role)
    if teach_link is not None:
        tcp.register(app, teach_link, lambda k: state_check(guard, k))

    @app.server.post("/api/move/hold")
    def api_hold():
        from flask import jsonify, request
        return jsonify(backend.hold(str((request.get_json(silent=True) or {}).get("key", ""))))

    @app.server.post("/api/move/release")
    def api_release():
        from flask import jsonify
        return jsonify(backend.release())

    app.layout = html.Div([
        # ---- Kopfleiste: Zustand, Status, Stopp/Notfall (sticky) ----
        html.Div(className="bar", children=[
          html.Div(className="bar-in", children=[
            *([html.Div(className="logo", children=[html.Img(src=logo_src(), alt="iwis")])] if logo_src() else []),
            html.Div(className="brand", children=[
                html.H1([html.Span("G1", className="g1"), html.Span("Transitions", id="page-title")]),
                html.Div("Locomotion-FSM · sdk_wrapper.G1", className="sub", id="page-sub"),
            ]),
            html.Div(className="hmid", children=[
            html.Nav(className="navtabs", children=[
                dcc.Link("Transitions", href="/", id="nav-fsm", className="on"),
                dcc.Link("Joint", href="/joint-control", id="nav-joints"),
                dcc.Link("Hands", href="/inspire-hands", id="nav-hands"),
                dcc.Link("Vision", href="/vision", id="nav-vision"),
                dcc.Link("Teaching", href="/teach", id="nav-teach"),
                dcc.Link("Coding", href="/coding", id="nav-coding"),
                dcc.Link("Mapping", href="/mapping", id="nav-mapping"),
                dcc.Link("Robot", href="/robot", id="nav-robot"),
            ]),
            html.Div(className="hstat", children=[
            html.Div(id="now-box", className="now", children=[
                html.Img(id="now-img"),
                html.Div([html.Div("Aktueller Zustand", className="lbl"), html.Div(id="now-name", className="name"),
                          html.Div(id="now-sub", className="nsub")]),
            ]),
            html.Div(className="clock", children=[html.B("--:--:--", id="clock-time"),
                                                  html.Span("Laufzeit –", id="runtime")]),
            html.Div(id="battery", className="batt", title="Batterie (rt/lf/bmsstate)"),
            html.Div(id="cpu", className="cpuw", title="CPU-Auslastung des Roboter-PCs (Jetson)"),
            html.Div(id="status-kv", className="chips"),
            html.Button([html.Span("☀️", className="sun"), html.Span(html.I(), className="track"), html.Span("🌙", className="moon")],
                        id="themebtn", className="themebtn", title="Zwischen heller (Tag) und dunkler (Nacht) Darstellung wechseln"),
            ])]),
            html.Div(className="actions", children=[
                html.Button(["⟲ Ursprungsposition", html.Code("Achsen → Startpose", className="fn")],
                            className="btn home", title="Ursprungsposition: alle übernommenen Achsen in die Startpose zurückfahren",
                            **{"data-jhome": "1"}),
                html.Button(["■ Bewegung stoppen", html.Code("loco_stop()", className="fn")],
                            id="btn-stop", className="btn stop", n_clicks=0, title="Bewegung stoppen – loco_stop()"),
                html.Button(["Dämpfung (Notfall)", html.Code("damp_mode()", className="fn")],
                            id="btn-damp", className="btn damp", n_clicks=0, title="Notfall: Dämpfung – damp_mode()"),
            ]),
        ])]),
        html.Div(id="page-fsm", children=html.Div(className="wrap", children=[html.Div(className="main", children=[
            # ---- links oben: Zustände ----
            html.Div(className="panel a-states", children=[
                html.Div(className="phead", children=[
                    html.H2(["Zustand wählen", html.Code("Locomotion FSM")]),
                    html.Div("Reihenfolge: Dämpfung → Bereit/Stehen → Gehen", className="hint"),
                ]),
                html.Div(className="grid", children=[state_button(s[0]) for s in STATES]),
                html.Div("Null-Drehmoment nur, wenn der Roboter im Gestell hängt – die Gelenke werden sofort kraftlos.",
                         className="hint foot"),
            ]),
            # ---- rechts: Bewegen (volle Höhe) ----
            html.Div(className="panel a-moves", children=[
                html.Div(className="phead", children=[
                    html.H2(["Bewegen", html.Code("loco_move(vx, vy, vyaw)")]),
                    html.Div(className="speed", children=[
                        html.Span("Tempo"),
                        dcc.Slider(id="move-speed", min=0.2, max=1.0, step=0.1, value=0.5,
                                   marks={0.2: "20 %", 0.5: "50 %", 1.0: "100 %"}),
                    ]),
                ]),
                html.Div(className="move-grid", children=[move_button(m[0]) for m in MOVES]),
                html.Div("Nur im Zustand „Gehen“. Gedrückt halten = Roboter bewegt sich, loslassen = er bleibt stehen "
                         "(loco_stop()).", className="hint foot"),
            ]),
            # ---- links unten: Protokoll ----
            html.Div(className="panel a-log", children=[
                html.Div(className="phead", children=[html.H2("Befehlsprotokoll")]),
                html.Div(id="log", className="log"),
            ]),
        ])])),
        html.Div(id="page-joints", style={"display": "none"}, children=jcp.layout()),
        html.Div(id="page-hands", style={"display": "none"}, children=ihp.layout()),
        html.Div(id="page-vision", style={"display": "none"}, children=vip.layout()),
        html.Div(id="page-coding", style={"display": "none"}, children=cdp.layout()),
        html.Div(id="page-teach", style={"display": "none"}, children=tcp.layout()),
        html.Div(id="page-mapping", style={"display": "none"}, children=mpp.layout()),
        html.Div(id="page-robot", style={"display": "none"}, children=rbp.layout()),
        html.Button(["💬", html.Span("Chat")], id="chfab", className="chfab", title="Chat öffnen (Roboter, Claude, Codex, …)"),
        html.Div(id="chpop", className="chpop", children=[
            html.Div(className="chpop-h", id="chpop-h", children=[
                html.Span("💬 Chat", title="Zum Verschieben hier ziehen · Doppelklick = zurück nach unten rechts"), html.Span(className="sp"),
                html.Button("⇔", id="chpop-wide", title="Breit (mit Einstellungen daneben)"),
                html.Button("✕", id="chpop-x", title="Schließen")]),
            html.Div(className="chpop-b", children=chp.layout())]),
        dcc.Location(id="url"),
        html.Div(id="speed-sink", style={"display": "none"}),
        html.Div(id="sc-modal", className="sc-modal", style={"display": "none"}, children=html.Div(className="sc-box", children=[
            html.H2([html.Span("🛡 Sicherheitsüberprüfung"), html.Small(id="sc-title")]),
            html.Div(id="sc-items", className="sc-items"),
            html.Div("", className="sc-lbl", id="sc-mlbl", style={"display": "none"}),
            dcc.Checklist(id="sc-manual", options=[], value=[], className="sc-check", style={"display": "none"}),
            html.Div(className="sc-btns", children=[
                html.Button("Nein", id="sc-cancel", className="btn sec", n_clicks=0),
                html.Button("Ja, umschalten", id="sc-go", className="btn home", n_clicks=0, disabled=True)]),
        ])),
        dcc.Store(id="pending"),
        dcc.Interval(id="tick", interval=700),
    ])

    @app.callback(Output("page-fsm", "style"), Output("page-joints", "style"), Output("page-hands", "style"),
                  Output("page-teach", "style"), Output("page-vision", "style"), Output("page-coding", "style"),
                  Output("page-mapping", "style"), Output("page-robot", "style"),
                  Output("page-title", "children"), Output("page-sub", "children"),
                  Output("nav-fsm", "className"), Output("nav-joints", "className"), Output("nav-hands", "className"),
                  Output("nav-teach", "className"), Output("nav-vision", "className"), Output("nav-coding", "className"),
                  Output("nav-mapping", "className"), Output("nav-robot", "className"),
                  Input("url", "pathname"))
    def on_page(path):
        key = path if path in PAGES else "/"
        keys = PAGE_KEYS
        styles = [{} if k == key else {"display": "none"} for k in keys]
        classes = ["on" if k == key else "" for k in keys]
        return (*styles, PAGES[key], PAGE_SUBS[key], *classes)

    app.clientside_callback(
        "function(p){const n={'/joint-control':'Joint','/inspire-hands':'Hands','/vision':'Vision',"
        "'/coding':'Coding','/teach':'Teaching','/mapping':'Mapping','/robot':'Robot'}; document.title = 'G1 · ' + (n[p] || 'Transitions'); return '';}",
        Output("speed-sink", "title"), Input("url", "pathname"))

    MODAL_SHOW, MODAL_HIDE = {}, {"display": "none"}

    def open_check(key):
        res = guard.check(key) if guard else {"ok": True, "items": [], "manual": [], "title": STATE_BY_KEY[key][2]}
        sub = f"{STATE_BY_KEY[key][2]} (FSM {STATE_BY_KEY[key][1]}) · aktuell {res.get('current_name', '–')}"
        items = safety_items_view(res) + [html.Div("👉 " + m, className="sc-ask") for m in res["manual"]]
        if res["ok"]:
            items.append(html.Div(f"Jetzt zu „{STATE_BY_KEY[key][2]}“ wechseln?", className="sc-q"))
        return MODAL_SHOW, sub, items, [], [], {"key": key, "ok": res["ok"], "n": 0}, {"display": "none"}

    @app.callback(Output("sc-modal", "style"), Output("sc-title", "children"), Output("sc-items", "children"),
                  Output("sc-manual", "options"), Output("sc-manual", "value"), Output("pending", "data"),
                  Output("sc-mlbl", "style"), Output("log", "children", allow_duplicate=True),
                  Input({"type": "fsm", "key": ALL}, "n_clicks"), Input("btn-damp", "n_clicks"), Input("btn-stop", "n_clicks"),
                  prevent_initial_call=True)
    def on_click(_clicks, _damp, _stop):
        trig = ctx.triggered_id
        nu = (no_update,) * 7
        if not ctx.triggered or not ctx.triggered[0]["value"]:
            return (*nu, no_update)
        if trig == "btn-stop":
            backend.stop()
            return (*nu, render_log())
        if trig == "btn-damp":       # Notfall: ohne Rückfrage
            backend._add_log("Notfall-Dämpfung (ohne Sicherheitsdialog)", True)
            backend.set_state("damp")
            return (MODAL_HIDE, *(no_update,) * 6, render_log())
        key = trig["key"]
        if guard:
            res = guard.check(key)
            if not guard.needs_dialog(res):          # harmloser Wechsel: direkt, ohne Dialog
                warn = [i["text"] for i in res["items"] if i["level"] == "warn"]
                if warn:
                    backend._add_log("🛡 Hinweis: " + "; ".join(warn), True)
                guard.prepare_switch()
                backend.set_state(key)
                return (MODAL_HIDE, *(no_update,) * 6, render_log())
        return (*open_check(key), no_update)

    @app.callback(Output("sc-go", "disabled"), Input("sc-manual", "value"), Input("pending", "data"))
    def on_manual(val, pend):
        if not pend:
            return True
        return not pend.get("ok")

    @app.callback(Output("sc-modal", "style", allow_duplicate=True), Output("log", "children", allow_duplicate=True),
                  Output("pending", "data", allow_duplicate=True),
                  Input("sc-go", "n_clicks"), Input("sc-cancel", "n_clicks"), State("pending", "data"),
                  State("sc-manual", "value"), prevent_initial_call=True)
    def on_confirm(_go, _cancel, pend, val):
        if ctx.triggered_id == "sc-cancel" or not pend:
            if pend:
                backend._add_log(f"{STATE_BY_KEY[pend['key']][2]}: abgebrochen (Sicherheitsdialog)", False)
            return MODAL_HIDE, render_log(), None
        key = pend["key"]
        res = guard.check(key) if guard else {"ok": True, "manual": []}
        if not res["ok"]:                     # Lage hat sich geändert
            backend._add_log(f"{STATE_BY_KEY[key][2]}: Sicherheitsprüfung blockiert – " + "; ".join(safety.blockers(res)), False)
            return MODAL_HIDE, render_log(), None
        if guard:
            guard.prepare_switch()
        backend._add_log("🛡 Sicherheitsabfrage mit Ja bestätigt", True)
        backend.set_state(key)
        return MODAL_HIDE, render_log(), None

    def render_log():
        if not backend.log:
            return html.Div("Noch keine Befehle.", className="hint")
        return [html.Div([f"{t}  ", html.Span(txt, className="k" if ok else "e")]) for t, txt, ok in backend.log]

    @app.callback(Output("now-box", "className"), Output("now-box", "style"), Output("now-sub", "children"),
                  Output("now-img", "src"), Output("now-name", "children"), Output("status-kv", "children"),
                  Output("battery", "children"), Output("battery", "className"), Output("battery", "title"),
                  Output("runtime", "children"), Output("runtime", "title"),
                  Output({"type": "fsm", "key": ALL}, "className"), Output({"type": "move", "key": ALL}, "className"),
                  Output({"type": "fsm", "key": ALL}, "disabled"), Output({"type": "move", "key": ALL}, "disabled"),
                  Output({"type": "fsm", "key": ALL}, "title"), Output({"type": "move", "key": ALL}, "title"),
                  Output("log", "children"), Input("tick", "n_intervals"))
    def on_tick(_n):
        st = backend.status
        fsm_id = st.get("id")
        known = STATE_BY_ID.get(fsm_id)
        if known:
            img, name = robot_svg(known[0], known[4]), f"{known[2]}"
        else:
            img = robot_svg("damp", "#5b6574")
            name = EXTRA_FSM_NAMES.get(fsm_id, "Unbekannt" if fsm_id is None else f"FSM {fsm_id}")
        age = time.time() - st.get("t", 0)
        connected = st["ok"] and age < 5
        conn = html.Span("● verbunden" if connected else f"● {st.get('error') or 'keine Daten'}",
                         className="chip " + ("ok" if connected else "bad"))
        kv = [conn,
              html.Span(["FSM ", html.B("–" if fsm_id is None else str(fsm_id)),
                         " · Modus ", html.B("–" if st.get("mode") is None else str(st["mode"]))], className="chip"),
              html.Span(["vor ", html.B(f"{age:.1f} s" if st.get("t") else "–")], className="chip x"),
              html.Span(["Bewegung: ", html.B(MOVE_BY_KEY[backend.moving][1])], className="chip run") if backend.moving
              else html.Span(["Bewegung: ", html.B("–")], className="chip x")]
        # ausgrauen, was im aktuellen Zustand nicht geht (Regeln aus safety.py)
        fsm_dis, fsm_tip = [], []
        for s_ in STATES:
            key, fid_, title_ = s_[0], s_[1], s_[2]
            res = guard.check(key) if guard else {"ok": True, "items": []}
            blk = [i["text"] for i in res["items"] if i["level"] == "block"]
            is_active = bool(known and key == known[0])
            fsm_dis.append(bool(blk) and not is_active)
            fsm_tip.append(f"{title_} (FSM {fid_}) – gesperrt: " + "; ".join(blk) if blk and not is_active
                           else f"{title_} (FSM {fid_})" + (" – aktiv" if is_active else ""))
        walk_ok = connected and fsm_id in WALK_FSM_IDS
        mv_dis = [not walk_ok] * len(MOVES)
        mv_tip = [f"{m[1]} – gedrückt halten" if walk_ok else
                  f"{m[1]} – gesperrt: nur im Zustand „Gehen“ (aktuell {safety.fsm_name(fsm_id)})" for m in MOVES]
        classes = [state_class(s[0], bool(known and s[0] == known[0])) + (" dis" if d else "")
                   for s, d in zip(STATES, fsm_dis)]
        mv_classes = [("st mv active held" if backend.moving == m[0] else "st mv") + ("" if walk_ok else " dis") for m in MOVES]
        # farbige Zustandsanzeige in der Kopfzeile
        acc = known[4] if known else {3: "#8b5cf6", 702: "#3b82f6", 706: "#3b82f6", 801: "#ef6c3a"}.get(fsm_id, "#5b6574")
        cr = coding_runner.state if coding_runner else {}
        sub = []
        if not connected:
            sub.append("keine Verbindung")
        else:
            sub.append(f"FSM {fsm_id}")
        if cr.get("running"):
            sub += [" · ", html.B(f"▶ {cr.get('name')} {cr.get('i')}/{cr.get('n')}")]
        elif backend.moving:
            sub += [" · ", html.B("bewegt sich")]
        if getattr(joint_link, "mode", None) in ("arm", "dev"):
            sub.append(" · Arme: Joint" if joint_link.mode == "arm" else " · Dev-Modus")
        box_cls = "now " + ("on" if connected else "off")
        return (box_cls, {"--acc": acc}, sub, img, name, kv, *battery_view(backend.battery), *runtime_view(), classes, mv_classes,
                fsm_dis, mv_dis, fsm_tip, mv_tip, render_log())

    return app


# --------------------------------------------------------------------------
# Passwortschutz: Passwort bei JEDEM Öffnen der Oberfläche (jedes Gerät, jeder
# Tab, jedes Neuladen). Ablauf:
#   POST /login (richtig) -> Einmal-Ticket (Cookie, 60 s) -> Umleitung zur Seite
#   GET <Seite> verbraucht das Ticket und erhält eine Sitzung (Cookie ohne Ablauf-
#   datum, nur im Server-Speicher gültig, 8 h ohne Aktivität)
#   Dash-Anfragen / APIs brauchen eine gültige Sitzung; die Seite selbst immer ein
#   neues Ticket -> Neuladen oder neuer Tab = erneut anmelden.
# Innerhalb der Oberfläche (Reiter Transitions / Joint / Hands / Vision / Coding / Chat) wird
# nicht neu geladen, dort bleibt man angemeldet.
# --------------------------------------------------------------------------
SID_COOKIE, TICKET_COOKIE = "fsm_dash_sid", "fsm_dash_ticket"
SESSION_IDLE_S, TICKET_S = 8 * 3600, 60
NO_AUTH_PATHS = ("/login", "/logout", "/inspire")   # /inspire leitet nur weiter
WRONG_PW_TEXT = "Wrong Password. 10 seconds until self destruction."
WRONG_PW_COOLDOWN_S = 20.0


def wrong_password_speech(robot, joint_link, text=WRONG_PW_TEXT):
    """Falsches Passwort: der Roboter sagt `text` (Piper-TTS, englisch, über den
    G1-Lautsprecher). Keine Bewegung. Läuft im Hintergrund-Thread."""
    if robot is None or not hasattr(robot, "say"):
        joint_link._log(f"Falsches Passwort (offline): „{text}“", True)
        return False, "offline – keine Sprachausgabe"
    code = robot.say(text, language="EN", volume=100)
    joint_link._log(f"Falsches Passwort: Roboter sagt „{text}“", code == 0)
    return code == 0, f"Sprachausgabe (Code {code})"


AGENT_TOKEN = {"v": None}                # setzt main() (interner Schlüssel für Claude Code)


def current_role():
    """„agent“ für Anfragen von Claude Code (interner Schlüssel), sonst „admin“ (angemeldet)."""
    from flask import g, has_request_context
    if not has_request_context():
        return "admin"
    return getattr(g, "role", "admin")


def install_password(server, password, on_wrong=None):
    import secrets
    import threading as _th
    from flask import Response, g, redirect, request
    from markupsafe import escape

    sessions: dict[str, float] = {}     # sid -> letzte Aktivität
    tickets: dict[str, float] = {}      # ticket -> Ablauf
    lock = _th.Lock()
    last_wrong = [0.0]
    logo = logo_src()

    def page(err="", nxt="/"):
        img = f'<div class="logo"><img src="{logo}" alt="iwis"></div>' if logo else ""
        msg = f'<p class="e">{escape(err)}</p>' if err else ""
        return f"""<!doctype html><html lang="de"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Anmelden · G1 Dashboard</title><style>
body{{margin:0;min-height:100vh;display:grid;place-items:center;background:#0f141b;color:#e8edf3;font-family:system-ui,sans-serif}}
form{{background:#171e28;border:1px solid #2a3544;border-radius:18px;padding:30px 32px;width:min(420px,92vw);display:flex;flex-direction:column;gap:14px}}
.logo{{background:#fff;border-radius:14px;padding:14px 22px;align-self:stretch;display:flex;justify-content:center}}
.logo img{{height:clamp(90px,22vw,130px);max-width:100%;display:block}}
.hint{{font-size:12.5px;color:#8d99a8;text-align:center;margin:0}}
h1{{font-size:19px;margin:0;text-align:center}}input{{background:#0b1016;color:#e8edf3;border:1px solid #2a3544;border-radius:9px;padding:11px 12px;font:inherit}}
button{{border:0;border-radius:10px;padding:11px;font:700 15px system-ui;background:#3b82f6;color:#fff;cursor:pointer}}.e{{color:#ff8f87;margin:0;text-align:center;font-size:14px}}
</style><form method="post" action="/login">{img}<h1>G1 Dashboard</h1>{msg}
<input type="password" name="password" placeholder="Passwort" autofocus autocomplete="off">
<input type="hidden" name="next" value="{escape(nxt)}"><button>Anmelden</button></form></html>"""

    def safe_next(n):
        return n if isinstance(n, str) and n.startswith("/") and not n.startswith("//") and n != "/login" else "/"

    def nocache(resp):
        resp.headers["Cache-Control"] = "no-store"
        return resp

    def is_page(path):
        return not path.startswith(("/_dash", "/api/", "/assets/", "/_favicon", "/_reload-hash"))

    @server.before_request
    def _check():
        path = request.path
        if path in NO_AUTH_PATHS:
            return None
        now = time.time()
        tok = request.headers.get("X-G1-Agent", "")
        if tok and AGENT_TOKEN["v"] and request.remote_addr in ("127.0.0.1", "::1") and \
                secrets.compare_digest(tok.encode(), AGENT_TOKEN["v"].encode()):
            g.role = "agent"                 # Claude Code (lokal, interner Schlüssel)
            return None
        if request.method == "GET" and is_page(path):
            t = request.cookies.get(TICKET_COOKIE, "")
            with lock:
                for k in [k for k, exp in tickets.items() if exp < now]:
                    del tickets[k]
                valid = bool(t) and tickets.pop(t, None) is not None
            if not valid:
                return nocache(redirect("/login?next=" + request.full_path.rstrip("?")))
            g.new_session = True
            return None                      # Sitzung wird in _after gesetzt
        sid = request.cookies.get(SID_COOKIE, "")
        with lock:
            for k in [k for k, ts in sessions.items() if now - ts > SESSION_IDLE_S]:
                del sessions[k]
            ok = sid in sessions
            if ok:
                sessions[sid] = now
        if ok:
            return None
        return Response('{"ok":false,"msg":"Nicht angemeldet – Seite neu laden"}', 401, mimetype="application/json")

    @server.after_request
    def _after(resp):
        path = request.path
        if request.method == "GET" and is_page(path) and path not in NO_AUTH_PATHS and resp.status_code < 300 \
                and getattr(g, "new_session", False):       # nur nach gültigem Anmelde-Ticket
            sid = secrets.token_urlsafe(24)
            with lock:
                sessions[sid] = time.time()
            resp.set_cookie(SID_COOKIE, sid, httponly=True, samesite="Strict")   # ohne Ablauf = Sitzungs-Cookie
            resp.delete_cookie(TICKET_COOKIE)
            nocache(resp)
        return resp

    @server.route("/login", methods=["GET", "POST"])
    def _login():
        if request.method == "POST":
            nxt = safe_next(request.form.get("next"))
            given = request.form.get("password", "")
            if secrets.compare_digest(given.encode(), password.encode()):
                t = secrets.token_urlsafe(24)
                with lock:
                    tickets[t] = time.time() + TICKET_S
                resp = redirect(nxt)
                resp.set_cookie(TICKET_COOKIE, t, max_age=TICKET_S, httponly=True, samesite="Lax")
                return nocache(resp)
            if given and on_wrong and time.time() - last_wrong[0] > WRONG_PW_COOLDOWN_S:
                last_wrong[0] = time.time()

                def run():
                    try:
                        done, msg = on_wrong()
                    except Exception as exc:  # noqa: BLE001
                        done, msg = False, f"Fehler {exc}"
                    print(f"[login] falsches Passwort von {request_ip}: {msg}", flush=True)
                request_ip = request.remote_addr
                _th.Thread(target=run, daemon=True).start()
            time.sleep(1.0)   # Raten bremsen
            return nocache(Response(page("Falsches Passwort", nxt), 401, mimetype="text/html"))
        return nocache(Response(page("", safe_next(request.args.get("next"))), mimetype="text/html"))

    @server.get("/logout")
    def _logout():
        resp = redirect("/login")
        resp.delete_cookie(SID_COOKIE)
        resp.delete_cookie(TICKET_COOKIE)
        return nocache(resp)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--domain-id", type=int, default=0)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8050)
    ap.add_argument("--offline", action="store_true", help="ohne Roboter (simulierte FSM)")
    ap.add_argument("--password", default=os.environ.get("FSM_DASH_PASSWORD", "iwis"),
                    help="Passwort der Weboberfläche (Standard: iwis, leer = kein Schutz)")
    args = ap.parse_args()
    if args.offline:
        robot = FakeRobot()
    else:
        import sdk_wrapper
        robot = sdk_wrapper.G1(iface=args.iface, domain_id=args.domain_id)
    real = None if args.offline else robot
    backend = Backend(robot)
    joint_link = jcp.JointLink(real, offline=args.offline)
    hand_link = ihp.HandLink(real, offline=args.offline)
    vision_link = vip.VisionLink(real, offline=args.offline)
    vision_link.q_source = lambda: (list(joint_link.ist_q) if joint_link.ist_ts and time.time() - joint_link.ist_ts < 1.0
                                    else None)
    coding_runner = cdp.CodingRunner(robot, joint_link, hand_link, fsm_status=lambda: backend.status,
                                     offline=args.offline)
    guard = safety.SafetyGuard(backend, joint_link, coding_runner)
    guard.offline = args.offline
    coding_runner.guard = guard
    coding_runner.vision = vision_link
    import object_nav
    coding_runner.objnav = object_nav.ObjectNav(vision_link, offline=args.offline)
    if args.offline:                      # Offline-Tests dürfen die Live-Dateien nicht anfassen
        global UI_STATE_FILE
        UI_STATE_FILE = UI_STATE_FILE.with_name("ui_state.offline.json")
        tcp.TEACH_FILE = tcp.TEACH_FILE.with_name("teach_poses.offline.json")
    teach_link = tcp.TeachLink(joint_link, hand_link, backend, coding_runner, offline=args.offline)
    agent = agb.AgentBridge(port=args.port, offline=args.offline)
    AGENT_TOKEN["v"] = agent.token
    if args.offline:                      # Offline-Tests verändern keine echten Karten/Punkte
        mpp.POINTS_FILE = cdp.POINTS_FILE = mpp.HERE / "slam_points.offline.json"
        mpp.MAP_DIR = mpp.HERE / "slam_maps_offline"
    mapping = mpp.MappingLink(None if args.offline else real, coding_runner, offline=args.offline)
    app = build_app(backend, joint_link, hand_link, vision_link, coding_runner, guard, teach_link, agent, mapping)
    if args.password:
        install_password(app.server, args.password,
                         on_wrong=lambda: wrong_password_speech(real, joint_link))
    app.run(host=args.host, port=args.port, debug=False)


if __name__ == "__main__":
    main()
