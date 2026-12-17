"""The G1 class: one object, everything reachable from it.

    from ef_unitree_lib import G1
    g1 = G1()                                  # eth0, hands auto-detected, models on "auto"
    g1 = G1("eth0", hand_type="inspire", hand_iface="serial", chat_model="ollama:gemma3:1b")

    g1.say("Hello")                            g1.reply("Who are you?", speak=True)
    g1.detect_objects(["cup", "banana"])       g1.describe("What is on the table?")
    g1.right_hand.grab_object("cup")           g1.right_hand.open() / close() / grip(50)
    g1.right_hand.move_ik(0.3, -0.2, 0.1)      g1.right_arm.move_by(dz=0.05)
    g1.saved_poses.stable_hold()               g1.arms.clap()
    g1.loco.walk(0.3, 0, 0, 2)                 g1.slam.goto_point("kitchen")
    g1.sensors.lidar.data()                    g1.sensors.rgbd.data().show()
    g1.do("wave and then say hello")           # the LLM plans robot actions
    g1.stop()
"""
from __future__ import annotations

import json
from typing import Any, Dict, List, Optional, Sequence, Union

from ._backend import RobotError, sdk
from .arms import Arm, Arms, SavedPoses
from .hands import Hand, make_hand
from .llm import DEFAULT_SYSTEM, LLM
from .loco import Loco
from .sensors import RGBD_ENDPOINT, Sensors
from .slam import Slam
from .vision import Detection, Vision


class Services:
    """Robot services (ai_sport, unitree_slam, vui_service, ...)."""

    def __init__(self, robot: Any) -> None:
        self._robot = robot

    def list(self) -> List[Dict[str, Any]]:
        return self._robot.get_service()

    def enable(self, name: str) -> Any:
        return self._robot.set_service(name, True)

    def disable(self, name: str) -> Any:
        return self._robot.set_service(name, False)


class G1:
    """A Unitree G1.

    iface         network interface to the robot (eth0 on the Jetson)
    hand_type     "auto" (Inspire if /dev/inspire_* exists, else Dex3), "dex3", "inspire" or "none" (both wrists the same; use left_hand_type= / right_hand_type= to mix)
    hand_iface    Inspire transport: "serial" (USB-RS485, default) or "modbus" (TCP)
    chat_model    "auto", "codex[:model]", "openai[:model]", "ollama[:model]"  (see llm.py)
    vision_model  the same, for questions about the camera image
    detector      object detector for detect_objects(): "yolo", "ollama[:model]", "openai[:model]"
    language      default speech language for say(): "EN", "DE", ...
    """

    def __init__(self, iface: str = "eth0", hand_type: str = "auto", hand_iface: Optional[str] = None,
                 chat_model: str = "auto", vision_model: str = "auto", detector: str = "yolo",
                 domain_id: int = 0, language: str = "EN", system_prompt: str = DEFAULT_SYSTEM,
                 rgbd_endpoint: str = RGBD_ENDPOINT, left_hand_type: Optional[str] = None,
                 right_hand_type: Optional[str] = None) -> None:
        self.iface, self.hand_type, self.hand_iface, self.language = iface, hand_type, hand_iface, language
        self.robot = sdk().G1(iface, domain_id=domain_id)     # the academy sdk_wrapper.G1 (all raw calls)

        self.left_arm, self.right_arm = Arm(self.robot, "left"), Arm(self.robot, "right")
        self.arms = Arms(self.robot, self.left_arm, self.right_arm)
        self.left_hand: Hand = make_hand(left_hand_type or hand_type, self.robot, "left", self.left_arm, hand_iface)
        self.right_hand: Hand = make_hand(right_hand_type or hand_type, self.robot, "right", self.right_arm, hand_iface)
        for hand in (self.left_hand, self.right_hand):
            hand._g1 = self
        self.saved_poses = SavedPoses(self.robot)
        self.loco = Loco(self.robot)
        self.sensors = Sensors(self.robot, rgbd_endpoint=rgbd_endpoint)
        self.vision = Vision(self.sensors.rgbd, vision_model=vision_model, detector=detector)
        self.chat = LLM(chat_model, system=system_prompt)
        self.slam = Slam(self.robot)
        self.services = Services(self.robot)

    def __repr__(self) -> str:
        return (f"<G1 {self.iface} hands={self.left_hand.kind}/{self.right_hand.kind} chat={self.chat.backend} "
                f"vision={self.vision.vlm.backend} detector={self.vision._detector_spec}>")

    def hand(self, side: str) -> Hand:
        return self.left_hand if str(side).lower().startswith("l") else self.right_hand

    # -- talking -------------------------------------------------------------
    def say(self, text: str, language: Optional[str] = None, volume: int = 100) -> int:
        """Speak through the robot's loudspeaker (Piper text-to-speech)."""
        return self.robot.say(str(text), language=language or self.language, volume=volume)

    def reply(self, text: str, speak: bool = False, with_image: bool = False) -> str:
        """Ask the chat model (conversation history is kept: g1.chat.reset()).
        speak=True also says the answer; with_image=True sends the current camera image along."""
        image = self.sensors.rgbd.data() if with_image else None
        answer = self.chat.reply(text, image=image)
        if speak:
            self.say(answer)
        return answer

    def listen(self, seconds: float = 5.0) -> str:
        """What the robot's own speech recognition heard in the next `seconds` (joined)."""
        return " ".join(self.sensors.mic.data(seconds))

    def light(self, color: str = "green", intensity: int = 100, duration_s: float = 3.0) -> int:
        """Head light: a colour name, '#RRGGBB' or 'R,G,B'."""
        return self.robot.set_headlight(color, intensity=intensity, duration_s=duration_s)

    # -- seeing ----------------------------------------------------------------
    def detect_objects(self, keywords: Union[str, Sequence[str]], show: bool = False,
                       min_score: Optional[float] = None) -> List[Detection]:
        """Detect the keywords in the camera image; each Detection has .position (torso frame, m)."""
        dets = self.vision.detect(keywords, min_score=min_score)
        if show:
            self.vision.show(dets)
        return dets

    def describe(self, question: str = "What do you see? List the objects.") -> str:
        """Ask the vision model about the current camera image."""
        return self.vision.describe(question)

    # -- state / safety ----------------------------------------------------------
    def state(self) -> Dict[str, Any]:
        """Mode, battery, IMU and SLAM pose in one dict."""
        return {"mode": self.loco.mode(), "battery": self.sensors.battery.data(),
                "imu": self.sensors.imu.data(), "slam_pose": self.slam.pose()}

    def stop(self) -> None:
        """Stop walking and navigation (arms and hands keep their pose)."""
        try:
            self.slam.stop()
        except Exception:
            self.robot.loco_stop()

    # -- language -> actions -------------------------------------------------------
    ACTIONS = {
        "say": "say(text): speak a sentence",
        "walk": "walk(vx, vy, vyaw, duration_s): velocity walk, vx<=0.5 m/s, vyaw<=1 rad/s",
        "forward": "forward(metres)", "turn": "turn(degrees): + = left",
        "goto_point": "goto_point(name): walk to a saved SLAM point",
        "gesture": "gesture(name): one of clap, high wave, face wave, shake hand, hug, heart, high five, hands up",
        "hand_open": "hand_open(side)", "hand_close": "hand_close(side)", "grip": "grip(side, percent)",
        "grab": "grab(side, object): find and grasp an object", "pose": "pose(name): move the arms to a saved pose",
        "move_hand": "move_hand(side, dx, dy, dz): palm offset in metres (x fwd, y left, z up), each <= 0.15",
        "light": "light(color)",
    }

    def _run_action(self, name: str, a: Dict[str, Any]) -> Any:
        side = a.get("side", "right")
        table = {
            "say": lambda: self.say(a["text"]),
            "walk": lambda: self.loco.walk(a.get("vx", 0), a.get("vy", 0), a.get("vyaw", 0), a.get("duration_s", 1)),
            "forward": lambda: self.loco.forward(a["metres"]),
            "turn": lambda: self.loco.turn(a["degrees"]),
            "goto_point": lambda: self.slam.goto_point(a["name"]),
            "gesture": lambda: self.arms.action(a["name"]),
            "hand_open": lambda: self.hand(side).open(),
            "hand_close": lambda: self.hand(side).close(),
            "grip": lambda: self.hand(side).grip(a["percent"]),
            "grab": lambda: self.hand(side).grab_object(a["object"]),
            "pose": lambda: self.saved_poses.go(a["name"]),
            "move_hand": lambda: self.hand(side).move_by(a.get("dx", 0), a.get("dy", 0), a.get("dz", 0)),
            "light": lambda: self.light(a.get("color", "green")),
        }
        if name not in table:
            raise RobotError(f"unknown action {name!r}")
        return table[name]()

    def plan_actions(self, instruction: str) -> List[Dict[str, Any]]:
        """Let the chat model turn an instruction into a list of {"action", "args"} (nothing is executed)."""
        catalog = "\n".join(f"- {v}" for v in self.ACTIONS.values())
        extra = f"Saved SLAM points: {', '.join(self.slam.points()) or 'none'}. Saved poses: {', '.join(self.saved_poses.names()) or 'none'}."
        system = ("You translate instructions for a Unitree G1 humanoid robot into robot actions.\n"
                  f"Available actions:\n{catalog}\n{extra}\n"
                  'Answer only with JSON: {"actions": [{"action": "<name>", "args": {...}}]}. '
                  "Use only the actions listed; an empty list if nothing fits.")
        plan = self.chat.ask_json(instruction, system=system)
        actions = plan.get("actions", []) if isinstance(plan, dict) else plan
        return [x for x in actions if isinstance(x, dict) and x.get("action") in self.ACTIONS]

    def do(self, instruction: str, confirm: bool = True) -> List[Dict[str, Any]]:
        """Plan with the chat model, show the plan, (confirm,) execute it step by step."""
        actions = self.plan_actions(instruction)
        for i, x in enumerate(actions, 1):
            print(f"  {i}. {x['action']} {json.dumps(x.get('args', {}))}")
        if not actions:
            print("  (no actions)")
            return []
        if confirm and input("Execute? [y/N] ").strip().lower() not in ("y", "yes", "j", "ja"):
            return []
        results = []
        for x in actions:
            try:
                results.append({**x, "ok": True, "result": self._run_action(x["action"], x.get("args", {}))})
            except Exception as exc:
                results.append({**x, "ok": False, "error": str(exc)})
                print(f"  stopped at {x['action']}: {exc}")
                break
        return results
