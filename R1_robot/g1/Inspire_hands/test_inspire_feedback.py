#!/usr/bin/env python3
"""Read Inspire hand position targets and feedback over Modbus TCP."""

import argparse
import sys

from inspire_sdk import ANGLE_SET_REGISTER, HAND_CONFIGS, ModbusTcp


ANGLE_ACT_REGISTER = 1546
CHANNELS = ("little", "ring", "middle", "index", "thumb bend", "thumb rotation")


def signed_word(word):
    return word - 65536 if word >= 32768 else word


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", choices=("left", "right", "both"), default="both")
    args = parser.parse_args()
    hands = ("left", "right") if args.hand == "both" else (args.hand,)
    failed = False

    for hand in hands:
        config = HAND_CONFIGS[hand]
        try:
            with ModbusTcp(config.ip, config.port, config.unit_id) as client:
                targets = client.read_holding_registers(ANGLE_SET_REGISTER, len(CHANNELS))
                measured = client.read_holding_registers(ANGLE_ACT_REGISTER, len(CHANNELS))
        except (OSError, RuntimeError) as exc:
            print(f"FAIL {hand} ({config.ip}:{config.port}): {exc}", file=sys.stderr)
            failed = True
            continue

        print(f"PASS {hand} ({config.ip}:{config.port}): position registers read")
        print(f"  {'channel':<16} {'target':>7} {'measured':>9}")
        for channel, target, position in zip(CHANNELS, targets, measured):
            print(f"  {channel:<16} {signed_word(target):>7} {signed_word(position):>9}")

    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
