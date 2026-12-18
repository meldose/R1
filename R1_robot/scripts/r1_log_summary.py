#!/usr/bin/env python3
"""Summarize a CSV captured by state_diagnostics.py without robot access."""
import argparse
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path


def summarize(path):
    slots = defaultdict(lambda: {'samples': 0, 'q_min': math.inf, 'q_max': -math.inf, 'max_abs_dq': 0.0})
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        required = {'slot', 'name', 'q_rad', 'dq_rad_s'}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError('CSV does not have the expected state_diagnostics columns')
        for row in reader:
            values = {}
            for field, converter in (('slot', int), ('q_rad', float), ('dq_rad_s', float)):
                try:
                    value = converter(row[field])
                    if field != 'slot' and not math.isfinite(value):
                        raise ValueError('must be finite')
                except (ValueError, TypeError) as exc:
                    raise ValueError(f'line {reader.line_num}, field {field}: {exc}') from exc
                values[field] = value
            slot, q, dq = values['slot'], values['q_rad'], values['dq_rad_s']
            s = slots[slot]
            s['name'] = row['name']
            s['samples'] += 1
            s['q_min'] = min(s['q_min'], q)
            s['q_max'] = max(s['q_max'], q)
            s['max_abs_dq'] = max(s['max_abs_dq'], abs(dq))
    return slots


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', type=Path)
    args = p.parse_args()
    try:
        slots = summarize(args.csv)
        if not slots:
            raise ValueError('CSV contains no samples')
        for slot, s in sorted(slots.items()):
            print(f"slot={slot} {s['name']}: samples={s['samples']} q=[{s['q_min']:.3f}, {s['q_max']:.3f}] rad max |dq|={s['max_abs_dq']:.3f} rad/s")
        print('Observed ranges are not joint limits or a safety assessment.')
        return 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'Could not summarize log: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
