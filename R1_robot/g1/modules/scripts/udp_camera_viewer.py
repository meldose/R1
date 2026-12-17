#!/usr/bin/env python3
"""Display RGB/depth RTP-H.264 camera streams received over UDP.

The expected stream format is the one used by the existing dashboards:
RGB:   RTP/H.264, payload type 96
Depth: RTP/H.264, payload type 97

Example:
    python udp_camera_viewer.py --rgb-port 9000 --depth-port 9001

Press q or Esc in the image window to stop.
"""

from __future__ import annotations

import argparse
import threading
import time
from dataclasses import dataclass


@dataclass
class FrameState:
    name: str
    port: int
    payload: int
    frame = None
    frame_count: int = 0
    last_frame: float = 0.0
    error: str | None = None


def make_pipeline(port: int, payload: int, name: str):
    import gi

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst

    # The caps are intentionally explicit: without RTP caps GStreamer cannot
    # reliably identify the UDP payload as H.264 video.
    return Gst.parse_launch(
        f"udpsrc port={port} caps=application/x-rtp,media=video,"
        f"encoding-name=H264,payload={payload} ! "
        "rtph264depay ! avdec_h264 ! videoconvert ! "
        "video/x-raw,format=BGR ! appsink name=sink "
        "emit-signals=true sync=false drop=true max-buffers=1"
    )


def receive_stream(state: FrameState, stop: threading.Event) -> None:
    try:
        import numpy as np
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst

        pipeline = make_pipeline(state.port, state.payload, state.name)
        sink = pipeline.get_by_name("sink")
        if sink is None:
            raise RuntimeError("GStreamer appsink konnte nicht erstellt werden")

        pipeline.set_state(Gst.State.PLAYING)
        while not stop.is_set():
            sample = sink.emit("try-pull-sample", 250 * Gst.MSECOND)
            if sample is None:
                continue
            buffer = sample.get_buffer()
            caps = sample.get_caps()
            if buffer is None or caps is None:
                continue
            structure = caps.get_structure(0)
            width = int(structure.get_value("width"))
            height = int(structure.get_value("height"))
            raw = np.frombuffer(
                buffer.extract_dup(0, buffer.get_size()), dtype=np.uint8
            )
            expected = width * height * 3
            if raw.size != expected:
                state.error = (
                    f"unerwartete Frame-Größe: {raw.size} statt {expected} Bytes"
                )
                continue
            state.frame = raw.reshape((height, width, 3)).copy()
            state.frame_count += 1
            state.last_frame = time.monotonic()
            state.error = None
    except Exception as exc:
        state.error = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            pipeline.set_state(Gst.State.NULL)  # type: ignore[name-defined]
        except Exception:
            pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rgb-port", type=int, default=9000,
                        help="UDP-Port für RGB (Standard: 9000)")
    parser.add_argument("--depth-port", type=int, default=9001,
                        help="UDP-Port für Tiefe; 0 deaktiviert ihn (Standard: 9001)")
    parser.add_argument("--rgb-payload", type=int, default=96,
                        help="RTP payload type RGB (Standard: 96)")
    parser.add_argument("--depth-payload", type=int, default=97,
                        help="RTP payload type Tiefe (Standard: 97)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        import cv2
        import gi
        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
    except Exception as exc:
        print("Fehlende Abhängigkeit:", exc)
        print("Benötigt werden OpenCV, PyGObject und GStreamer mit avdec_h264.")
        return 2

    Gst.init(None)
    stop = threading.Event()
    states = [FrameState("RGB", args.rgb_port, args.rgb_payload)]
    if args.depth_port > 0:
        states.append(FrameState("Tiefe", args.depth_port, args.depth_payload))

    threads = [threading.Thread(target=receive_stream, args=(s, stop), daemon=True)
               for s in states]
    for thread in threads:
        thread.start()

    print("Empfang gestartet. q oder Esc beendet das Programm.")
    print("Ports:", ", ".join(f"{s.name}={s.port}/UDP" for s in states))
    try:
        while not stop.is_set():
            images = []
            now = time.monotonic()
            for state in states:
                if state.frame is None:
                    image = __import__("numpy").zeros((360, 640, 3), dtype="uint8")
                    cv2.putText(image, f"{state.name}: warte auf UDP/{state.port}",
                                (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                                (0, 220, 255), 2)
                else:
                    image = state.frame.copy()
                    age = now - state.last_frame
                    cv2.putText(image, f"{state.name} UDP/{state.port} "
                                f"frames={state.frame_count} age={age:.1f}s",
                                (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                                (0, 255, 0) if age < 2 else (0, 0, 255), 2)
                if state.error:
                    cv2.putText(image, state.error[:100], (12, 58),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                images.append(image)

            height = max(image.shape[0] for image in images)
            normalized = []
            for image in images:
                if image.shape[0] != height:
                    scale = height / image.shape[0]
                    image = cv2.resize(image, (int(image.shape[1] * scale), height))
                normalized.append(image)
            cv2.imshow("Raspberry Pi RGB-D UDP", cv2.hconcat(normalized))
            key = cv2.waitKey(30) & 0xFF
            if key in (27, ord("q")):
                break
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=1.5)
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
