#!/usr/bin/env python3
"""Run repeatable read-only R1 low-state checks; sends no robot commands."""
import argparse
import json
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
    p.add_argument('--json', action='store_true', help='emit machine-readable results')
    args = p.parse_args()
    if not 1 <= args.runs <= 20 or not math.isfinite(args.seconds) or not 0 < args.seconds <= 60 or not math.isfinite(args.pause) or not 0 <= args.pause <= 60:
        p.error('runs must be 1–20, seconds > 0–60, and pause 0–60')
    script = Path(__file__).with_name('r1_state_check.py')
    results = []
    for number in range(1, args.runs + 1):
        if not args.json:
            print(f'\nRead-only check {number}/{args.runs}', flush=True)
        command = [sys.executable, str(script), '--interface', args.interface, '--seconds', str(args.seconds)]
        if args.json:
            command.append('--json')
        try:
            result = subprocess.run(command, check=False, capture_output=args.json,
                                    text=args.json, timeout=args.seconds + 30)
        except subprocess.TimeoutExpired:
            message = 'State check timed out during initialization or cleanup.'
            results.append({'returncode': 1, **({'data': None, 'error': message} if args.json else {})})
            if not args.json:
                print(message, file=sys.stderr)
            if number < args.runs:
                time.sleep(args.pause)
            continue
        if args.json:
            try:
                data = json.loads(result.stdout) if result.stdout else None
            except json.JSONDecodeError:
                data = None
            error = result.stderr.strip() or None
            code = result.returncode
            if code == 0 and not isinstance(data, dict):
                code = 1
                error = 'State check returned invalid JSON.'
            results.append({'returncode': code, 'data': data, 'error': error})
        else:
            results.append({'returncode': result.returncode})
        if number < args.runs:
            time.sleep(args.pause)
    passed = sum(result['returncode'] == 0 for result in results)
    if args.json:
        print(json.dumps({'completed': len(results), 'passed': passed, 'failed': len(results) - passed, 'runs': results}))
        return 0 if passed == len(results) else 1
    print(f'\nCompleted: {len(results)}; checks with messages and finite values: {passed}; failed: {len(results) - passed}')
    print('This does not establish robot readiness or verify motion, peripherals, or safety.')
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
