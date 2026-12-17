"""Interactive Unitree G1 CLI for the robot's Wi-Fi access-point mode.

Install:
    python -m pip install unitree_webrtc_connect

Run:
    python g1_ap_cli.py
    python g1_ap_cli.py --aes-key <32-hex-character-key>

The AES key is required by G1 firmware >= 1.5.1. It can also be supplied as
UNITREE_AES_128_KEY. Keep the key out of source control.
"""

from __future__ import annotations

import argparse
import asyncio
import inspect
import json
import os
from typing import Any

from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod


ARM_ACTIONS = {
    "handshake": 27,
    "highfive": 18,
    "hug": 19,
    "wave": 26,
    "clap": 17,
    "facewave": 25,
    "leftkiss": 12,
    "armheart": 20,
    "rightheart": 21,
    "handsup": 15,
    "xray": 24,
    "righthandup": 23,
    "reject": 22,
    "cancel": 99,
}

MODES = {"walk": 500, "walk-waist": 501, "run": 801}


async def maybe_await(value: Any) -> Any:
    """Support both synchronous and asynchronous package methods."""
    if inspect.isawaitable(value):
        return await value
    return value


class G1CLI:
    def __init__(self, aes_key: str | None) -> None:
        self.conn = UnitreeWebRTCConnection(
            WebRTCConnectionMethod.LocalAP,
            aes_128_key=aes_key,
        )
        self.video_task: asyncio.Task[None] | None = None
        self.video_queue: asyncio.Queue[Any] = asyncio.Queue(maxsize=2)

    @property
    def pubsub(self):
        return self.conn.datachannel.pub_sub

    async def connect(self) -> None:
        print("Connecting in LocalAP mode...")
        await self.conn.connect()
        print("Connected. Type 'help' for commands.")

    async def request(self, topic: str, payload: dict[str, Any]) -> Any:
        return await self.pubsub.publish_request_new(topic, payload)

    async def arm(self, action: str) -> None:
        action_id = ARM_ACTIONS.get(action.lower())
        if action_id is None:
            raise ValueError("Unknown arm action. Use: " + ", ".join(ARM_ACTIONS))
        result = await self.request(
            "rt/api/arm/request",
            {"api_id": 7106, "parameter": {"data": action_id}},
        )
        print(f"Arm action sent: {action} ({action_id})", result or "")

    async def mode(self, mode: str) -> None:
        try:
            mode_id = int(mode)
        except ValueError:
            mode_id = MODES.get(mode.lower(), -1)
        if mode_id < 0:
            raise ValueError("Use walk, walk-waist, run, or a numeric FSM mode")
        result = await self.request(
            "rt/api/sport/request",
            {"api_id": 7101, "parameter": {"data": mode_id}},
        )
        print(f"Mode request sent: {mode_id}", result or "")

    async def move(self, args: list[str]) -> None:
        if len(args) not in (4, 5):
            raise ValueError("Usage: move <lx> <ly> <rx> <ry> [keys]")
        values = [float(x) for x in args[:4]]
        keys = int(args[4]) if len(args) == 5 else 0
        payload = {
            "lx": values[0],
            "ly": values[1],
            "rx": values[2],
            "ry": values[3],
            "keys": keys,
        }
        await maybe_await(self.pubsub.publish_without_callback("rt/wirelesscontroller", payload))
        print("Movement command sent:", payload)

    async def raw_request(self, args: list[str]) -> None:
        if len(args) < 2:
            raise ValueError("Usage: request <topic> <json-object>")
        payload = json.loads(" ".join(args[1:]))
        if not isinstance(payload, dict):
            raise ValueError("The JSON payload must be an object")
        result = await self.request(args[0], payload)
        print(json.dumps(result, indent=2, default=str))

    async def raw_publish(self, args: list[str]) -> None:
        if len(args) < 2:
            raise ValueError("Usage: publish <topic> <json-object>")
        payload = json.loads(" ".join(args[1:]))
        if not isinstance(payload, dict):
            raise ValueError("The JSON payload must be an object")
        await maybe_await(self.pubsub.publish_without_callback(args[0], payload))
        print("Published")

    async def start_video(self) -> None:
        if self.video_task and not self.video_task.done():
            print("Video is already running")
            return
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("Video requires: python -m pip install opencv-python numpy") from exc

        async def receive(track: Any) -> None:
            while True:
                frame = await track.recv()
                image = frame.to_ndarray(format="bgr24")
                if self.video_queue.full():
                    self.video_queue.get_nowait()
                await self.video_queue.put(image)

        self.conn.video.add_track_callback(receive)
        self.conn.video.switchVideoChannel(True)

        async def display() -> None:
            print("Video started. Type 'video off' or press q in the video window.")
            while True:
                image = await self.video_queue.get()
                cv2.imshow("Unitree G1", image)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                await asyncio.sleep(0)
            cv2.destroyAllWindows()

        self.video_task = asyncio.create_task(display())

    async def stop_video(self) -> None:
        if self.video_task:
            self.video_task.cancel()
            await asyncio.gather(self.video_task, return_exceptions=True)
            self.video_task = None
        try:
            self.conn.video.switchVideoChannel(False)
        except Exception:
            pass
        print("Video stopped")

    async def command(self, line: str) -> bool:
        parts = line.split()
        if not parts:
            return True
        command, args = parts[0].lower(), parts[1:]
        if command in {"quit", "exit"}:
            return False
        if command == "help":
            print(HELP)
        elif command == "arm":
            await self.arm(args[0] if args else "")
        elif command == "mode":
            await self.mode(args[0] if args else "")
        elif command == "move":
            await self.move(args)
        elif command == "stop":
            await self.move(["0", "0", "0", "0"])
        elif command == "video":
            if not args or args[0].lower() == "on":
                await self.start_video()
            else:
                await self.stop_video()
        elif command == "request":
            await self.raw_request(args)
        elif command == "publish":
            await self.raw_publish(args)
        else:
            raise ValueError("Unknown command; type 'help'")
        return True

    async def run(self) -> None:
        await self.connect()
        try:
            while True:
                try:
                    line = await asyncio.to_thread(input, "g1> ")
                except EOFError:
                    break
                try:
                    if not await self.command(line):
                        break
                except Exception as exc:
                    print(f"Error: {exc}")
        finally:
            await self.stop_video()


HELP = """Commands:
  arm <name>                 Arm gesture; e.g. wave, handshake, hug, cancel
  mode <name-or-id>           walk, walk-waist, run, or numeric FSM id
  move <lx> <ly> <rx> <ry>   Continuous movement command; values usually -1..1
  stop                        Send zero movement command
  video [on|off]              Show the G1 camera stream in an OpenCV window
  request <topic> <json>      Raw request/RPC for another supported robot API
  publish <topic> <json>     Raw fire-and-forget data-channel publish
  help                        Show this help
  quit                        Disconnect and exit

Examples:
  arm wave
  mode walk
  move 0.3 0 0 0
  stop
  request rt/api/sport/request {"api_id":7101,"parameter":{"data":500}}
"""


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive Unitree G1 LocalAP CLI")
    parser.add_argument(
        "--aes-key",
        default=os.getenv("UNITREE_AES_128_KEY"),
        help="32-hex-character key; defaults to UNITREE_AES_128_KEY",
    )
    return parser.parse_args()


if __name__ == "__main__":
    try:
        asyncio.run(G1CLI(parse_args().aes_key).run())
    except KeyboardInterrupt:
        print("\nDisconnected")
