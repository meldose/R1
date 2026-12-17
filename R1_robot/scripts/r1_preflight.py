#!/usr/bin/env python3
"""Run repeatable read-only R1 low-state checks; sends no robot commands."""
import argparse
import math
from pathlib import Path
import subprocess
import sys
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--interface', required=True)
    p.add_argument('--runs', type=int, default=1)
    p.add_argument('--seconds', type=float, default=5)
    p.add_argument('--pause', type=float, default=1)
    args = p.parse_args()
    if not 1 <= args.runs <= 20 or not math.isfinite(args.seconds) or not 0 < args.seconds <= 60 or not math.isfinite(args.pause) or not 0 <= args.pause <= 60:
        p.error('runs must be 1–20, seconds > 0–60, and pause 0–60')
    script = Path(__file__).with_name('r1_state_check.py')
    results = []
    for number in range(1, args.runs + 1):
        print(f'\nRead-only check {number}/{args.runs}', flush=True)
        result = subprocess.run([sys.executable, str(script), '--interface', args.interface,
                                 '--seconds', str(args.seconds)], check=False)
        results.append(result.returncode)
        if number < args.runs:
            time.sleep(args.pause)
    print(f'\nCompleted: {len(results)}; checks with messages and finite values: {sum(code == 0 for code in results)}; failed: {sum(code != 0 for code in results)}')
    print('This does not establish robot readiness or verify motion, peripherals, or safety.')
    return 0 if all(code == 0 for code in results) else 1


if __name__ == '__main__':
    sys.exit(main())
