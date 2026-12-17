#!/usr/bin/env python3
"""Record operator observations and summarize real R1 test sessions."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

CATEGORIES = ('connection', 'state', 'joint-feedback', 'imu', 'stance', 'start',
              'stop', 'forward', 'lateral', 'turn', 'arm-action', 'audio-input',
              'audio-output', 'camera', 'joint-motion', 'other')
RESULTS = ('pass', 'fail', 'inconclusive', 'skipped')


def append_result(path, category, result, note, model, interface):
    entry = {'time_utc': datetime.now(timezone.utc).isoformat(), 'category': category,
             'result': result, 'note': note, 'model': model, 'interface': interface}
    with path.open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(entry, ensure_ascii=False) + '\n')
    return entry


def read_results(path):
    entries = []
    with path.open(encoding='utf-8') as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                item = json.loads(line)
                if not isinstance(item, dict) or item.get('category') not in CATEGORIES or item.get('result') not in RESULTS:
                    raise ValueError('invalid category or result')
            except (ValueError, json.JSONDecodeError) as exc:
                raise ValueError(f'line {number}: {exc}') from exc
            entries.append(item)
    return entries


def summary(entries):
    counts = {}
    for item in entries:
        counts.setdefault(item['category'], Counter())[item['result']] += 1
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='command', required=True)
    record = subs.add_parser('record', help='record an operator-observed result; does not run a test')
    record.add_argument('--file', type=Path, required=True)
    record.add_argument('--category', choices=CATEGORIES, required=True)
    record.add_argument('--result', choices=RESULTS, required=True)
    record.add_argument('--note', required=True, help='observations, configuration, and any response code')
    record.add_argument('--model', choices=('A5', 'A7', 'unknown'), default='unknown')
    record.add_argument('--interface', default='unknown')
    view = subs.add_parser('summary', help='count outcomes by category')
    view.add_argument('--file', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == 'record':
            if not args.note.strip():
                parser.error('note must not be empty')
            append_result(args.file, args.category, args.result, args.note, args.model, args.interface)
            print('Operator result recorded; this does not verify robot behavior.')
        else:
            entries = read_results(args.file)
            if not entries:
                print('No results recorded.')
            for category, counts in sorted(summary(entries).items()):
                print(category + ': ' + ', '.join(f'{name}={counts[name]}' for name in RESULTS))
            print('Results are operator observations, not an automated safety assessment.')
        return 0
    except (OSError, ValueError) as exc:
        print(f'Session error: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
