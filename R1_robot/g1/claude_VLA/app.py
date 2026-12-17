#!/usr/bin/env python3
"""Claude VLA: chat with a Claude model that sees through the G1's camera and controls it with tools.

    export ANTHROPIC_API_KEY=sk-ant-...
    python3 app.py                         # real robot (ef_unitree_lib, eth0), http://127.0.0.1:8770
    python3 app.py --sim                   # simulated room, no robot needed
    CLAUDE_VLA_PASSWORD=... python3 app.py --host 0.0.0.0     # reachable from the LAN (basic auth)

The page: chat on the left, the LiDAR obstacle view and the camera recognition
view side by side on the right, a STOP button (and the Esc key) that stops the
robot and cancels Claude's turn.
"""
from __future__ import annotations

import argparse
import base64
import hmac
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import robot_io  # noqa: E402
from agent import MODEL, Agent, _jsonable  # noqa: E402

PASSWORD = os.environ.get("CLAUDE_VLA_PASSWORD", "")


class EventLog:
    """Append-only event list for the browser (Server-Sent Events, resumable by id)."""

    def __init__(self, keep: int = 4000) -> None:
        self.events: List[Dict[str, Any]] = []
        self.next_id = 1
        self.keep = keep
        self.cond = threading.Condition()

    def emit(self, event: Dict[str, Any]) -> None:
        with self.cond:
            event = {**event, "id": self.next_id, "t": time.time()}
            self.next_id += 1
            self.events.append(event)
            if len(self.events) > self.keep:
                del self.events[: len(self.events) - self.keep]
            self.cond.notify_all()

    def since(self, last_id: int, timeout: float) -> List[Dict[str, Any]]:
        with self.cond:
            self.cond.wait_for(lambda: self.next_id - 1 > last_id, timeout=timeout)
            return [e for e in self.events if e["id"] > last_id]


class App:
    def __init__(self, robot: robot_io.BaseRobot, effort: str, speak: bool) -> None:
        self.robot = robot
        self.log = EventLog()
        self.agent = Agent(robot, self._on_event, effort=effort)
        self.speak = speak

    def _on_event(self, event: Dict[str, Any]) -> None:
        self.log.emit(event)
        if event["type"] == "turn_end" and self.speak and event.get("text") and not self.robot.cancel.is_set():
            text = event["text"]
            threading.Thread(target=self._say, args=(text,), daemon=True).start()

    def _say(self, text: str) -> None:
        try:
            self.robot.say(text[:600])
        except Exception as exc:
            self.log.emit({"type": "notice", "text": f"Speech failed: {exc}"})

    def settings(self) -> Dict[str, Any]:
        return {"approve_motion": self.agent.approve_motion, "speak": self.speak, "effort": self.agent.effort,
                "model": MODEL, "simulated": self.robot.simulated, "busy": self.agent.busy,
                "keywords": self.robot.perception.keywords, "api_ready": self.agent.client is not None and not self.agent.client_error,
                "api_error": self.agent.client_error}


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args: Any) -> None:  # quiet
            pass

        def _authorized(self) -> bool:
            if not PASSWORD:
                return True
            header = self.headers.get("Authorization", "")
            if header.startswith("Basic "):
                try:
                    _user, _, pw = base64.b64decode(header[6:]).decode().partition(":")
                    if hmac.compare_digest(pw, PASSWORD):
                        return True
                except Exception:
                    pass
            self.send_response(401)
            self.send_header("WWW-Authenticate", 'Basic realm="Claude VLA"')
            self.send_header("Content-Length", "0")
            self.end_headers()
            return False

        def _send(self, body: bytes, ctype: str, code: int = 200) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj: Any, code: int = 200) -> None:
            self._send(json.dumps(obj).encode(), "application/json", code)

        def _body(self) -> Dict[str, Any]:
            n = int(self.headers.get("Content-Length") or 0)
            if not n:
                return {}
            return json.loads(self.rfile.read(n) or b"{}")

        # -- GET ------------------------------------------------------------
        def do_GET(self) -> None:
            if not self._authorized():
                return
            url = urlparse(self.path)
            q = parse_qs(url.query)
            try:
                if url.path == "/":
                    return self._send((HERE / "static" / "index.html").read_bytes(), "text/html; charset=utf-8")
                if url.path == "/api/settings":
                    return self._json(app.settings())
                if url.path == "/api/obstacles":
                    pts, stamp = app.robot.lidar()
                    return self._send(robot_io.obstacle_packet(pts, stamp, float(q.get("range", ["5"])[0])),
                                      "application/octet-stream")
                if url.path == "/api/recognition":
                    return self._json(app.robot.perception.status())
                if url.path == "/api/state":
                    return self._json(_safe_state(app))
                if url.path == "/api/camera.jpg":
                    frame = app.robot.hub.latest()
                    return self._send(frame.jpeg, "image/jpeg")
                if url.path == "/api/camera.mjpg":
                    return self._mjpeg()
                if url.path == "/api/events":
                    return self._sse(int(q.get("since", ["0"])[0]))
                return self._json({"error": "not found"}, 404)
            except (BrokenPipeError, ConnectionResetError):
                return
            except Exception as exc:
                return self._json({"error": f"{type(exc).__name__}: {exc}"}, 503)

        def _mjpeg(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            seq = -1
            while True:
                seq, frame = app.robot.hub.wait_next(seq, timeout=2.0)
                if frame is None:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(frame.jpeg)).encode() + b"\r\n\r\n" + frame.jpeg + b"\r\n")
                self.wfile.flush()

        def _sse(self, since: int) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            last = int(self.headers.get("Last-Event-ID") or since)
            while True:
                events = app.log.since(last, timeout=15.0)
                if not events:
                    self.wfile.write(b": ping\n\n")
                for e in events:
                    self.wfile.write(f"id: {e['id']}\ndata: {json.dumps(e)}\n\n".encode())
                    last = e["id"]
                self.wfile.flush()

        # -- POST -----------------------------------------------------------
        def do_POST(self) -> None:
            if not self._authorized():
                return
            url = urlparse(self.path)
            try:
                body = self._body()
                if url.path == "/api/stop":
                    app.agent.cancel()
                    app.robot.stop()
                    app.log.emit({"type": "notice", "text": "STOP pressed: robot stopped, Claude's turn cancelled."})
                    return self._json({"ok": True})
                if url.path == "/api/chat":
                    text = str(body.get("text", "")).strip()
                    if not text:
                        return self._json({"error": "empty message"}, 400)
                    app.log.emit({"type": "user", "text": text, "image": bool(body.get("image"))})
                    app.agent.send(text, attach_image=bool(body.get("image")))
                    return self._json({"ok": True})
                if url.path == "/api/approve":
                    ok = app.agent.answer_approval(str(body.get("id")), bool(body.get("ok")))
                    return self._json({"ok": ok})
                if url.path == "/api/reset":
                    app.agent.reset()
                    app.log.emit({"type": "reset"})
                    return self._json({"ok": True})
                if url.path == "/api/settings":
                    if "approve_motion" in body:
                        app.agent.approve_motion = bool(body["approve_motion"])
                    if "speak" in body:
                        app.speak = bool(body["speak"])
                    if body.get("effort") in ("low", "medium", "high", "xhigh", "max"):
                        app.agent.effort = body["effort"]
                    if isinstance(body.get("keywords"), list):
                        app.robot.perception.set_keywords([str(k) for k in body["keywords"]])
                    return self._json(app.settings())
                return self._json({"error": "not found"}, 404)
            except RuntimeError as exc:
                return self._json({"error": str(exc)}, 409)
            except Exception as exc:
                return self._json({"error": f"{type(exc).__name__}: {exc}"}, 500)

    return Handler


_state_cache: Dict[str, Any] = {"t": 0.0, "v": None}


def _safe_state(app: App) -> Dict[str, Any]:
    """Robot state for the header, at most every 2 s (some of it is RPC)."""
    if time.time() - _state_cache["t"] > 2.0:
        try:
            _state_cache["v"] = _jsonable(app.robot.state())
        except Exception as exc:
            _state_cache["v"] = {"error": str(exc)}
        _state_cache["t"] = time.time()
    return _state_cache["v"]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="simulated robot (no hardware)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--hand-type", default="auto", help="auto | inspire | dex3 | none")
    ap.add_argument("--effort", default="medium", choices=["low", "medium", "high", "xhigh", "max"])
    ap.add_argument("--speak", action="store_true", help="the robot speaks Claude's final replies")
    args = ap.parse_args()
    if args.host not in ("127.0.0.1", "localhost") and not PASSWORD:
        sys.exit("Refusing to listen on the network without CLAUDE_VLA_PASSWORD (this page moves the robot).")
    robot = robot_io.SimRobot() if args.sim else robot_io.Robot(args.iface, hand_type=args.hand_type)
    app = App(robot, effort=args.effort, speak=args.speak)
    if app.agent.client is None or app.agent.client_error:
        print(f"WARNING: no Anthropic credentials ({app.agent.client_error}). Set ANTHROPIC_API_KEY.")
    server = ThreadingHTTPServer((args.host, args.port), make_handler(app))
    server.daemon_threads = True
    print(f"Claude VLA ({'simulated robot' if args.sim else 'G1 on ' + args.iface}, {MODEL}) on http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()


if __name__ == "__main__":
    main()
