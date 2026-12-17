"""Claude as the G1's brain: language, vision (camera images) and tools (robot actions).

One conversation, one turn at a time.  The loop is the Messages API tool-use
loop, streamed so the web UI sees text and progress notes as they arrive:

    user text -> Claude -> tool_use blocks -> (approval) -> robot -> tool_result -> Claude -> ...

Motion tools can require the user's approval in the UI; STOP cancels the turn,
pending approvals and any running walk.
"""
from __future__ import annotations

import base64
import json
import math
import os
import threading
import time
import traceback
import uuid
from typing import Any, Callable, Dict, List, Optional

import anthropic
import numpy as np

import robot_io

MODEL = os.environ.get("CLAUDE_VLA_MODEL", "claude-opus-5-5")
BETAS = ["server-side-fallback-2026-07-01", "thinking-display-updates-2026-08-18"]
MAX_TOOL_ROUNDS = 25
APPROVAL_TIMEOUT_S = 180

# Limits enforced here, whatever the model asks for
MAX_STEP_M = 2.0
MAX_TURN_DEG = 180.0
WALK_SPEED = 0.3          # m/s for move()
SIDE_SPEED = 0.2
TURN_SPEED = 0.6          # rad/s
MAX_HAND_STEP_M = 0.15

SYSTEM_PROMPT = """You are the mind of a Unitree G1 humanoid robot (1.3 m tall, two arms with dexterous hands, \
a head RGB-D camera and a 360° LiDAR). You talk with people through a chat window next to two live views: \
the LiDAR obstacle view and the camera recognition view. You act in the physical world only through your tools.

How to work:
- Before you move, look. Use look() to see the camera image and check_surroundings() for obstacles. \
The camera only sees in front (about 70° wide, tilted down); the LiDAR sees all around.
- Frames: body/torso frame is x forward, y left, z up, in metres. Positive turn degrees = to the left.
- Move in small steps (≤ 1 m at a time) and re-check after each step when near obstacles or people. \
move() refuses steps into obstacles and stops by itself if something comes within 0.45 m.
- Grasping: the object must be about 0.25–0.45 m in front of the shoulder. Use grab_object(dry_run=true) \
first to check the reach, walk closer if told to, then grab. Prefer the hand on the object's side.
- If a tool fails, read the error and adapt (look again, move closer, try another approach) or explain \
the problem. Never pretend that an action succeeded.
- The user may decline an action in the approval dialog; respect it and ask what they want instead.
- Safety first: never walk toward people closer than 1 m, never move fast, stop if unsure.

Replies: short, friendly and concrete, in the user's language (often German or English). \
Say in one sentence what you are about to do before a series of actions, and give a short recap at the end. \
Your final reply may be spoken aloud by the robot, so avoid markdown tables and long lists in it."""


def _obj(props: Dict[str, Any], required: List[str]) -> Dict[str, Any]:
    return {"type": "object", "properties": props, "required": required, "additionalProperties": False}


SIDE = {"type": "string", "enum": ["left", "right"], "description": "Which hand/arm."}

TOOLS: List[Dict[str, Any]] = [
    {"name": "look",
     "description": "Get the current head-camera image (640x480, looking forward and down) plus the objects "
                    "the recognition view currently detects. Use this whenever you need to see.",
     "input_schema": _obj({}, [])},
    {"name": "detect_objects",
     "description": "Run the open-vocabulary detector (YOLO-World) for the given object names on the newest "
                    "camera frame. Returns boxes, distance and 3D position in the torso frame (x fwd, y left, "
                    "z up, metres) where depth is available. Also makes the recognition view show these names.",
     "input_schema": _obj({"objects": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 8,
                                       "description": "Short English nouns, e.g. ['red cup', 'bottle']."}},
                          ["objects"])},
    {"name": "check_surroundings",
     "description": "LiDAR summary: nearest obstacle in 8 directions and the free straight-line corridor "
                    "(robot width) forward, backward, left and right.",
     "input_schema": _obj({}, [])},
    {"name": "get_robot_state",
     "description": "Battery, locomotion mode, SLAM pose, IMU attitude and which hands are fitted.",
     "input_schema": _obj({}, [])},
    {"name": "say",
     "description": "Speak a sentence out loud through the robot's loudspeaker.",
     "input_schema": _obj({"text": {"type": "string", "description": "What to say (one or two sentences)."}},
                          ["text"])},
    {"name": "move",
     "description": f"Walk a short distance in the body frame at slow speed. forward_m > 0 is forward, "
                    f"left_m > 0 is sideways to the left. Each at most {MAX_STEP_M} m. Refused if the LiDAR "
                    f"corridor in that direction is not free; stops early near obstacles.",
     "input_schema": _obj({"forward_m": {"type": "number"}, "left_m": {"type": "number"}}, [])},
    {"name": "turn",
     "description": f"Turn in place. degrees > 0 turns left (counter-clockwise), at most {MAX_TURN_DEG:.0f}.",
     "input_schema": _obj({"degrees": {"type": "number"}}, ["degrees"])},
    {"name": "stop",
     "description": "Stop walking and navigation immediately.",
     "input_schema": _obj({}, [])},
    {"name": "gesture",
     "description": "Play one of the robot's built-in arm gestures (e.g. 'high wave', 'clap', 'heart', "
                    "'shake hand', 'high five', 'hug', 'hands up', 'face wave'). 'release arm' ends a held gesture.",
     "input_schema": _obj({"name": {"type": "string"}}, ["name"])},
    {"name": "hand",
     "description": "Open, close or partly close a hand. grip percent: 0 = open, 100 = closed.",
     "input_schema": _obj({"side": SIDE, "action": {"type": "string", "enum": ["open", "close", "grip"]},
                           "percent": {"type": "number", "minimum": 0, "maximum": 100}}, ["side", "action"])},
    {"name": "move_hand",
     "description": f"Move a palm by an offset in the torso frame (x fwd, y left, z up), each at most "
                    f"{MAX_HAND_STEP_M} m, using arm IK. Returns the new palm position.",
     "input_schema": _obj({"side": SIDE, "dx": {"type": "number"}, "dy": {"type": "number"},
                           "dz": {"type": "number"}}, ["side"])},
    {"name": "grab_object",
     "description": "Find an object with the camera and grasp it: open, approach, close, lift. "
                    "dry_run=true only detects it and reports the reach without moving (no approval needed). "
                    "Fails with a hint to walk closer when the object is out of reach.",
     "input_schema": _obj({"side": SIDE, "object": {"type": "string"},
                           "hold_pose": {"type": "string", "description": "Optional saved pose after lifting, e.g. 'stable_hold'."},
                           "dry_run": {"type": "boolean"}}, ["side", "object"])},
    {"name": "give_object",
     "description": "Hand an object over: reach forward a little and open the hand.",
     "input_schema": _obj({"side": SIDE}, ["side"])},
    {"name": "arm_pose",
     "description": "Move an arm (or both) to a saved pose by name. Call with name='list' to get the names. "
                    "name='release' gives the arms back to the robot's own controller.",
     "input_schema": _obj({"name": {"type": "string"},
                           "side": {"type": "string", "enum": ["left", "right", "both"]}}, ["name"])},
    {"name": "list_places",
     "description": "The current SLAM pose (x, y, yaw in the map frame) and the saved named places.",
     "input_schema": _obj({}, [])},
    {"name": "go_to_place",
     "description": "Navigate to a saved named place with the SLAM planner (needs a localised map).",
     "input_schema": _obj({"name": {"type": "string"}}, ["name"])},
    {"name": "go_to_position",
     "description": "Navigate to (x, y) in the SLAM map frame, optionally ending at yaw_deg.",
     "input_schema": _obj({"x": {"type": "number"}, "y": {"type": "number"}, "yaw_deg": {"type": "number"}},
                          ["x", "y"])},
    {"name": "set_light",
     "description": "Set the head light colour: a name like 'blue' or '#RRGGBB'.",
     "input_schema": _obj({"color": {"type": "string"}}, ["color"])},
]
for _t in TOOLS:
    _t["eager_input_streaming"] = True   # stream tool inputs; validated below before anything runs

TOOL_BY_NAME = {t["name"]: t for t in TOOLS}
NEEDS_APPROVAL = {"move", "turn", "gesture", "hand", "move_hand", "grab_object", "give_object", "arm_pose",
                  "go_to_place", "go_to_position"}
TYPES = {"number": (int, float), "integer": (int,), "string": (str,), "boolean": (bool,), "array": (list,)}


def validate(name: str, args: Any) -> Optional[str]:
    """Checks a tool input against its schema (types, required, enums, ranges); returns an error or None."""
    tool = TOOL_BY_NAME.get(name)
    if tool is None:
        return f"unknown tool {name!r}"
    if not isinstance(args, dict):
        return "input must be a JSON object"
    schema = tool["input_schema"]
    for key in schema["required"]:
        if key not in args:
            return f"missing required field {key!r}"
    for key, value in args.items():
        spec = schema["properties"].get(key)
        if spec is None:
            return f"unexpected field {key!r}"
        ok_types = TYPES[spec["type"]]
        if isinstance(value, bool) and spec["type"] in ("number", "integer"):
            return f"{key} must be a {spec['type']}"
        if not isinstance(value, ok_types):
            return f"{key} must be a {spec['type']}"
        if spec["type"] == "number" and not math.isfinite(value):
            return f"{key} must be finite"
        if "enum" in spec and value not in spec["enum"]:
            return f"{key} must be one of {spec['enum']}"
        if "minimum" in spec and value < spec["minimum"] or "maximum" in spec and value > spec["maximum"]:
            return f"{key} out of range"
        if spec["type"] == "array" and not all(isinstance(v, str) for v in value):
            return f"{key} must be a list of strings"
    return None


def needs_approval(name: str, args: Dict[str, Any]) -> bool:
    if name == "grab_object" and args.get("dry_run"):
        return False
    if name == "arm_pose" and args.get("name") == "list":
        return False
    return name in NEEDS_APPROVAL


class ToolError(Exception):
    pass


def _jsonable(x: Any) -> Any:
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return np.round(x.astype(float), 3).tolist()
    if isinstance(x, (np.floating, float)):
        return round(float(x), 3)
    if isinstance(x, np.integer):
        return int(x)
    if x is None or isinstance(x, (str, int, bool)):
        return x
    return repr(x)


class Agent:
    """The conversation with Claude and the robot tools it can call."""

    def __init__(self, robot: robot_io.BaseRobot, emit: Callable[[Dict[str, Any]], None],
                 effort: str = "medium") -> None:
        self.robot = robot
        self.emit = emit
        self.effort = effort
        self.messages: List[Dict[str, Any]] = []
        self.approve_motion = True
        self.busy = False
        self._approvals: Dict[str, Dict[str, Any]] = {}
        self._lock = threading.Lock()
        self.client: Optional[anthropic.Anthropic] = None
        self.client_error = ""
        try:
            self.client = anthropic.Anthropic()
            if not (self.client.api_key or self.client.auth_token or getattr(self.client, "credentials", None)):
                self.client_error = "no API key found (ANTHROPIC_API_KEY)"
        except Exception as exc:  # no credentials yet: the UI shows the message
            self.client_error = f"{type(exc).__name__}: {exc}"
        self.usage = {"input": 0, "output": 0, "cache_read": 0, "cache_write": 0}

    # -- public -------------------------------------------------------------------
    def reset(self) -> None:
        if self.busy:
            raise RuntimeError("a turn is running; press Stop first")
        self.messages = []

    def send(self, text: str, attach_image: bool = False) -> None:
        with self._lock:
            if self.busy:
                raise RuntimeError("Claude is still working on the last message (press Stop to cancel it)")
            self.busy = True
        self.robot.cancel.clear()
        threading.Thread(target=self._turn, args=(text, attach_image), name="agent-turn", daemon=True).start()

    def answer_approval(self, approval_id: str, ok: bool) -> bool:
        pending = self._approvals.get(approval_id)
        if pending is None:
            return False
        pending["ok"] = bool(ok)
        pending["event"].set()
        return True

    def cancel(self) -> None:
        for pending in list(self._approvals.values()):
            pending["ok"] = False
            pending["event"].set()

    # -- the loop -------------------------------------------------------------
    def _turn(self, text: str, attach_image: bool) -> None:
        turn_id = uuid.uuid4().hex[:8]
        self.emit({"type": "turn_start", "turn": turn_id})
        final_text = ""
        try:
            if self.client is None:
                self.client = anthropic.Anthropic()   # raises again with a clear message if still no key
            content: List[Dict[str, Any]] = []
            if attach_image:
                content += self._image_blocks()
            content.append({"type": "text", "text": text})
            self.messages.append({"role": "user", "content": content})
            for _round in range(MAX_TOOL_ROUNDS):
                response = self._stream_once()
                if response is None:      # stopped mid-stream: the partial answer is dropped
                    self.emit({"type": "notice", "text": "Stopped."})
                    break
                self.messages.append({"role": "assistant", "content": response.content})
                self._account(response)
                texts = [b.text for b in response.content if b.type == "text"]
                if texts:
                    final_text = "\n".join(texts).strip()
                if response.stop_reason == "refusal":
                    details = getattr(response, "stop_details", None)
                    self.emit({"type": "error", "text": "Claude declined this request"
                               + (f" ({details.category})" if details and details.category else "") + "."})
                    break
                if response.stop_reason == "pause_turn":
                    continue
                tool_uses = [b for b in response.content if b.type == "tool_use"]
                if not tool_uses:
                    break
                if response.stop_reason == "max_tokens":
                    self.emit({"type": "error", "text": "The answer was cut off (max_tokens); tools not run."})
                    self.messages.append({"role": "user", "content": [
                        {"type": "tool_result", "tool_use_id": b.id, "is_error": True,
                         "content": "Not run: the request was cut off."} for b in tool_uses]})
                    break
                results = [self._run_tool(b) for b in tool_uses]
                self.messages.append({"role": "user", "content": results})
                if self.robot.cancel.is_set():
                    self.emit({"type": "notice", "text": "Stopped."})
                    break
            else:
                self.emit({"type": "notice", "text": f"Stopped after {MAX_TOOL_ROUNDS} tool rounds."})
        except (anthropic.AuthenticationError, TypeError) as exc:
            if isinstance(exc, TypeError) and "authentication" not in str(exc):
                self._drop_dangling_user()
                traceback.print_exc()
                self.emit({"type": "error", "text": f"{type(exc).__name__}: {exc}"})
                return
            self._drop_dangling_user()
            self.emit({"type": "error", "text": "Anthropic API key missing or invalid. Set ANTHROPIC_API_KEY and restart."})
        except anthropic.RateLimitError:
            self._drop_dangling_user()
            self.emit({"type": "error", "text": "Rate limited by the Anthropic API; try again in a moment."})
        except anthropic.APIConnectionError:
            self._drop_dangling_user()
            self.emit({"type": "error", "text": "No connection to the Anthropic API (network?)."})
        except anthropic.APIStatusError as exc:
            self._drop_dangling_user()
            self.emit({"type": "error", "text": f"API error {exc.status_code}: {exc.message}"})
        except Exception as exc:
            self._drop_dangling_user()
            traceback.print_exc()
            self.emit({"type": "error", "text": f"{type(exc).__name__}: {exc}"})
        finally:
            self.busy = False
            self.emit({"type": "turn_end", "turn": turn_id, "text": final_text, "usage": dict(self.usage)})

    def _drop_dangling_user(self) -> None:
        """After an API error the history may end in our user message; keep it valid for the next turn."""
        if self.messages and self.messages[-1]["role"] == "user":
            last = self.messages[-1]["content"]
            if not any(isinstance(b, dict) and b.get("type") == "tool_result" for b in last):
                self.messages.pop()

    def _account(self, response: Any) -> None:
        u = response.usage
        self.usage["input"] += u.input_tokens or 0
        self.usage["output"] += u.output_tokens or 0
        self.usage["cache_read"] += getattr(u, "cache_read_input_tokens", 0) or 0
        self.usage["cache_write"] += getattr(u, "cache_creation_input_tokens", 0) or 0

    def _stream_once(self) -> Any:
        """One streamed model call; text and progress notes go to the UI as they arrive."""
        json_retries = 0
        while True:
            block_kinds: Dict[int, str] = {}
            try:
                with self.client.beta.messages.stream(
                    model=MODEL,
                    max_tokens=32000,
                    system=SYSTEM_PROMPT,
                    tools=TOOLS,
                    messages=self.messages,
                    thinking={"type": "adaptive", "display": "updates"},
                    output_config={"effort": self.effort},
                    cache_control={"type": "ephemeral"},
                    betas=BETAS,
                    fallbacks="default",
                ) as stream:
                    for event in stream:
                        if self.robot.cancel.is_set():
                            return None
                        if event.type == "content_block_start":
                            kind = event.content_block.type
                            block_kinds[event.index] = kind
                            if kind == "tool_use":
                                self.emit({"type": "tool_pending", "name": event.content_block.name})
                            elif kind == "text":
                                self.emit({"type": "text_start"})
                            elif kind == "thinking":
                                self.emit({"type": "note_start"})
                            elif kind == "fallback":
                                self.emit({"type": "notice", "text": "Answered by the fallback model."})
                        elif event.type == "content_block_delta":
                            d = event.delta
                            if d.type == "text_delta":
                                self.emit({"type": "text", "text": d.text})
                            elif d.type == "thinking_delta" and d.thinking:
                                self.emit({"type": "note", "text": d.thinking})
                    return stream.get_final_message()
            except ValueError:
                # Tool-input JSON the SDK could not parse at all (eager streaming): re-issue the call.
                json_retries += 1
                if json_retries > 2:
                    raise
                self.emit({"type": "notice", "text": "Retrying (malformed tool call)…"})

    # -- tools ----------------------------------------------------------------
    def _run_tool(self, block: Any) -> Dict[str, Any]:
        name, args = block.name, block.input
        call_id = block.id
        self.emit({"type": "tool_call", "id": call_id, "name": name, "input": _jsonable(args)})
        result: Dict[str, Any] = {"type": "tool_result", "tool_use_id": call_id}
        if self.robot.cancel.is_set():
            return {**result, "is_error": True, "content": "Not run: the user pressed STOP."}
        error = validate(name, args)
        if error:
            self.emit({"type": "tool_result", "id": call_id, "ok": False, "text": f"invalid input: {error}"})
            return {**result, "is_error": True, "content": json.dumps({"INVALID_INPUT": error})}
        if self.approve_motion and needs_approval(name, args):
            if not self._ask_approval(call_id, name, args):
                msg = "Not run: the user pressed STOP." if self.robot.cancel.is_set() else "The user declined this action."
                self.emit({"type": "tool_result", "id": call_id, "ok": False, "text": msg})
                return {**result, "is_error": True, "content": msg}
        t0 = time.monotonic()
        try:
            out = getattr(self, "_t_" + name)(**args)
            ok = True
        except Exception as exc:
            out, ok = f"{type(exc).__name__}: {exc}", False
        elapsed = round(time.monotonic() - t0, 1)
        if isinstance(out, list) and out and isinstance(out[0], dict) and out[0].get("type") == "image":
            summary = next((b["text"] for b in out if b.get("type") == "text"), "image")
            self.emit({"type": "tool_result", "id": call_id, "ok": True, "text": summary, "image": True, "s": elapsed})
            return {**result, "content": out}
        text = out if isinstance(out, str) else json.dumps(_jsonable(out), ensure_ascii=False)
        self.emit({"type": "tool_result", "id": call_id, "ok": ok, "text": text[:2000], "s": elapsed})
        return {**result, "content": text, **({} if ok else {"is_error": True})}

    def _ask_approval(self, call_id: str, name: str, args: Dict[str, Any]) -> bool:
        pending = {"event": threading.Event(), "ok": False}
        self._approvals[call_id] = pending
        self.emit({"type": "approval", "id": call_id, "name": name, "input": _jsonable(args)})
        try:
            deadline = time.monotonic() + APPROVAL_TIMEOUT_S
            while not pending["event"].wait(0.2):
                if self.robot.cancel.is_set() or time.monotonic() > deadline:
                    return False
            return bool(pending["ok"]) and not self.robot.cancel.is_set()
        finally:
            self._approvals.pop(call_id, None)
            self.emit({"type": "approval_done", "id": call_id})

    def _image_blocks(self) -> List[Dict[str, Any]]:
        frame = self.robot.hub.latest()
        return [{"type": "image", "source": {"type": "base64", "media_type": "image/jpeg",
                                             "data": base64.standard_b64encode(frame.jpeg).decode("ascii")}}]

    # Each _t_<name> implements a tool and returns a JSON-able result (or image blocks).
    def _t_look(self) -> Any:
        blocks = self._image_blocks()
        p = self.robot.perception
        dets = [{k: d[k] for k in ("label", "score", "distance_m", "position_torso_m")} for d in p.detections]
        note = (f"Head camera image. Recognition view (looking for {', '.join(p.keywords)}): "
                f"{json.dumps(dets) if dets else 'nothing detected'}.")
        return blocks + [{"type": "text", "text": note}]

    def _t_detect_objects(self, objects: List[str]) -> Any:
        self.robot.perception.set_keywords(objects)
        dets = self.robot.detect(objects)
        self.robot.perception.detections = dets
        if not dets:
            return {"detections": [], "note": "nothing found; try other words, or look/turn toward it"}
        return {"detections": dets, "frame": "torso (x fwd, y left, z up), metres"}

    def _t_check_surroundings(self) -> Any:
        pts, stamp = self.robot.lidar()
        return robot_io.obstacle_summary(pts, stamp)

    def _t_get_robot_state(self) -> Any:
        return self.robot.state()

    def _t_say(self, text: str) -> Any:
        self.robot.say(text)
        return "spoken"

    def _t_move(self, forward_m: float = 0.0, left_m: float = 0.0) -> Any:
        if abs(forward_m) > MAX_STEP_M or abs(left_m) > MAX_STEP_M:
            raise ToolError(f"steps are limited to {MAX_STEP_M} m; split the way into steps")
        dist = math.hypot(forward_m, left_m)
        if dist < 0.02:
            return "nothing to do"
        heading = math.atan2(left_m, forward_m)
        pts, stamp = self.robot.lidar()
        if pts is None or time.time() - stamp > 1.5:
            raise ToolError("no fresh LiDAR scan: refusing to walk blind")
        free = robot_io.corridor_clearance(pts, heading)
        if free is not None and free < dist + robot_io.STOP_DISTANCE:
            raise ToolError(f"obstacle {free:.2f} m away in that direction; at most "
                            f"{max(0.0, free - robot_io.STOP_DISTANCE):.2f} m is free")
        speed_x = WALK_SPEED if abs(forward_m) >= abs(left_m) else SIDE_SPEED
        duration = dist / speed_x
        vx, vy = forward_m / duration, left_m / duration
        out = self.robot.walk(vx, vy, 0.0, duration)
        out["requested_m"] = round(dist, 2)
        out["note"] = "open-loop dead reckoning: the real distance may differ by ~20%"
        return out

    def _t_turn(self, degrees: float) -> Any:
        if abs(degrees) > MAX_TURN_DEG:
            raise ToolError(f"turn at most {MAX_TURN_DEG:.0f} degrees per call")
        duration = math.radians(abs(degrees)) / TURN_SPEED
        return self.robot.walk(0.0, 0.0, math.copysign(TURN_SPEED, degrees), duration, guard=False)

    def _t_stop(self) -> Any:
        self.robot._halt()
        return "stopped"

    def _t_gesture(self, name: str) -> Any:
        if name not in self.robot.gestures():
            raise ToolError(f"unknown gesture; available: {', '.join(self.robot.gestures())}")
        return self.robot.gesture(name)

    def _t_hand(self, side: str, action: str, percent: Optional[float] = None) -> Any:
        return self.robot.hand(side, action, percent)

    def _t_move_hand(self, side: str, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> Any:
        if max(abs(dx), abs(dy), abs(dz)) > MAX_HAND_STEP_M:
            raise ToolError(f"each offset is limited to {MAX_HAND_STEP_M} m")
        out = self.robot.move_hand(side, dx, dy, dz)
        return {"result": _jsonable(out), "palm_now": self.robot.palm_position(side)}

    def _t_grab_object(self, side: str, object: str, hold_pose: Optional[str] = None, dry_run: bool = False) -> Any:
        return self.robot.grab(side, object, hold_pose, dry_run)

    def _t_give_object(self, side: str) -> Any:
        return self.robot.give(side)

    def _t_arm_pose(self, name: str, side: str = "both") -> Any:
        if name == "list":
            return {"poses": self.robot.poses()}
        if name == "release":
            return self.robot.release_arms()
        return self.robot.pose(name, side)

    def _t_list_places(self) -> Any:
        return self.robot.places()

    def _t_go_to_place(self, name: str) -> Any:
        return self.robot.goto_place(name)

    def _t_go_to_position(self, x: float, y: float, yaw_deg: Optional[float] = None) -> Any:
        return self.robot.goto_xy(x, y, None if yaw_deg is None else math.radians(yaw_deg))

    def _t_set_light(self, color: str) -> Any:
        return self.robot.light(color)
