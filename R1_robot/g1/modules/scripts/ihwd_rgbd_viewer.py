#!/usr/bin/env python3
"""Receive and display fragmented IHWD RGB-D frames over UDP.

The receiver binds to 0.0.0.0:9000 by default.  Each datagram is expected to
start with the ASCII magic ``IHWD`` and contain stream id, frame id, fragment
index and fragment count.  The parser accepts both common layouts used by
small Python/C senders:

  compact:  !4sB I H H       (13-byte header)
  aligned:  !4sB3xIIHH       (16-byte header)

The RGB payload is a JPEG.  The depth payload is little-endian uint16 data;
its dimensions can be set with --depth-width/--depth-height.
"""

from __future__ import annotations

import argparse
import socket
import struct
import threading
import time
from dataclasses import dataclass


MAGIC = b"IHWD"
MAX_DATAGRAM = 65535


@dataclass(frozen=True)
class Fragment:
    stream: int
    frame: int
    index: int
    count: int
    payload: bytes


def parse_header(datagram: bytes, profile: str) -> Fragment | None:
    if len(datagram) < 13 or datagram[:4] != MAGIC:
        return None

    formats = {
        "compact": ("!4sBIHH", 13),
        "aligned": ("!4sB3xIIHH", 16),
    }
    candidates = [formats[profile]] if profile != "auto" else formats.values()
    for fmt, header_size in candidates:
        if len(datagram) < header_size:
            continue
        try:
            fields = struct.unpack_from(fmt, datagram)
        except struct.error:
            continue
        # Both layouts unpack to magic, stream, frame, index, count.
        _, stream, frame, index, count = fields
        if 0 <= stream <= 255 and 1 <= count <= 100000 and 0 <= index < count:
            return Fragment(stream, frame, index, count, datagram[header_size:])
    return None


class Reassembler:
    def __init__(self, max_age: float = 2.0) -> None:
        self.max_age = max_age
        self.frames: dict[tuple[int, int], tuple[int, dict[int, bytes], float]] = {}

    def add(self, fragment: Fragment) -> tuple[int, bytes] | None:
        now = time.monotonic()
        for key, value in list(self.frames.items()):
            if now - value[2] > self.max_age:
                del self.frames[key]
        key = (fragment.stream, fragment.frame)
        entry = self.frames.get(key)
        if entry is None or entry[0] != fragment.count:
            entry = (fragment.count, {}, now)
            self.frames[key] = entry
        count, parts, _ = entry
        parts[fragment.index] = fragment.payload
        self.frames[key] = (count, parts, now)
        if len(parts) != count:
            return None
        payload = b"".join(parts[i] for i in range(count))
        del self.frames[key]
        return fragment.stream, payload


def normalize_depth(depth, cv2):
    import numpy as np

    valid = depth > 0
    if not valid.any():
        return np.zeros((*depth.shape, 3), dtype=np.uint8)
    low, high = np.percentile(depth[valid], (2, 98))
    if high <= low:
        high = low + 1
    scaled = np.zeros(depth.shape, dtype=np.uint8)
    scaled[valid] = np.clip(
        (depth[valid].astype(np.float32) - low) * 255 / (high - low), 0, 255
    ).astype(np.uint8)
    image = cv2.applyColorMap(255 - scaled, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    return image


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9000)
    parser.add_argument("--header", choices=("auto", "compact", "aligned"), default="auto")
    parser.add_argument("--rgb-stream", type=int, default=0)
    parser.add_argument("--depth-stream", type=int, default=1)
    parser.add_argument("--depth-width", type=int, default=640)
    parser.add_argument("--depth-height", type=int, default=480)
    parser.add_argument("--source", help="optional source IP filter")
    args = parser.parse_args()

    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        print(f"Fehlende Python-Abhängigkeit: {exc}; installiere opencv-python und numpy.")
        return 2

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
    sock.bind((args.bind, args.port))
    sock.settimeout(0.5)
    stop = threading.Event()
    reassembler = Reassembler()
    stats = {"datagrams": 0, "bad": 0, "frames": 0, "rgb": 0, "depth": 0}
    rgb_image = None
    depth_image = None
    print(f"IHWD-Empfänger aktiv auf {args.bind}:{args.port}/UDP")
    print(f"RGB stream={args.rgb_stream}, Tiefe stream={args.depth_stream}")
    print("q oder Esc beendet das Programm.")

    try:
        while True:
            try:
                datagram, address = sock.recvfrom(MAX_DATAGRAM)
            except socket.timeout:
                datagram = None
                address = None
            if datagram is not None:
                stats["datagrams"] += 1
                if args.source and address[0] != args.source:
                    continue
                fragment = parse_header(datagram, args.header)
                if fragment is None:
                    stats["bad"] += 1
                else:
                    result = reassembler.add(fragment)
                    if result is not None:
                        stream, payload = result
                        stats["frames"] += 1
                        if stream == args.rgb_stream:
                            decoded = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
                            if decoded is not None:
                                rgb_image = decoded
                                stats["rgb"] += 1
                        elif stream == args.depth_stream:
                            expected = args.depth_width * args.depth_height * 2
                            if len(payload) == expected:
                                depth = np.frombuffer(payload, dtype="<u2").reshape(
                                    (args.depth_height, args.depth_width)
                                )
                                depth_image = normalize_depth(depth, cv2)
                                stats["depth"] += 1
                            else:
                                print(f"Tiefe: {len(payload)} Bytes, erwartet {expected}; "
                                      "Auflösung mit --depth-width/--depth-height anpassen.")

            if rgb_image is None:
                rgb = np.zeros((360, 640, 3), dtype=np.uint8)
            else:
                rgb = rgb_image.copy()
            if depth_image is None:
                depth = np.zeros_like(rgb)
            else:
                depth = depth_image.copy()
            cv2.putText(rgb, f"RGB frames={stats['rgb']}", (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
            cv2.putText(depth, f"Tiefe frames={stats['depth']}", (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
            height = max(rgb.shape[0], depth.shape[0])
            if rgb.shape[0] != height:
                rgb = cv2.resize(rgb, (int(rgb.shape[1] * height / rgb.shape[0]), height))
            if depth.shape[0] != height:
                depth = cv2.resize(depth, (int(depth.shape[1] * height / depth.shape[0]), height))
            cv2.imshow("IHWD RGB-D UDP", cv2.hconcat((rgb, depth)))
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
    finally:
        sock.close()
        cv2.destroyAllWindows()
        print("Statistik:", stats)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
