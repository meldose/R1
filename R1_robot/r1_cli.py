#!/usr/bin/env python3
"""R1 state, model IK and stereo diagnostics."""
import argparse
import json
import sys

from r1_sdk_wrapper import R1


def camera_source(value):
    return int(value) if value.isdecimal() else value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    mapping = sub.add_parser('joints', help='show joint-to-DDS slot mapping')
    mapping.add_argument('--model', required=True, choices=('A5', 'A7'))
    mapping.add_argument('--full-body', action='store_true', help='include generic R1 A5 body slots')
    state = sub.add_parser('state', help='read one fresh lowstate snapshot')
    state.add_argument('--model', required=True, choices=('A5', 'A7'))
    state.add_argument('--interface', required=True)
    state.add_argument('--full-body', action='store_true', help='include generic R1 A5 body slots')
    state.add_argument('--timeout', type=float, default=5.0)
    ik = sub.add_parser('ik', help='solve offline A5 wrist-position IK')
    ik.add_argument('--side', required=True, choices=('left', 'right'))
    ik.add_argument('xyz', nargs=3, type=float, metavar=('X', 'Y', 'Z'))
    stereo = sub.add_parser('stereo', help='test two OpenCV camera sources')
    stereo.add_argument('--left', required=True, type=camera_source)
    stereo.add_argument('--right', required=True, type=camera_source)
    stereo.add_argument('--frames', type=int, default=10)
    binocular = sub.add_parser('binocular', help='test a single side-by-side stereo stream')
    binocular.add_argument('--source', required=True, type=camera_source)
    binocular.add_argument('--frames', type=int, default=10)
    args = parser.parse_args(argv)
    try:
        if args.command == 'joints':
            result = R1(model=args.model, full_body=args.full_body).joints
        elif args.command == 'state':
            with R1(interface=args.interface, model=args.model, full_body=args.full_body) as robot:
                result = robot.get_lowstate(timeout=args.timeout)
        elif args.command == 'ik':
            result = R1(model='A5').arm_ik(args.side, args.xyz)
        elif args.command == 'stereo':
            result = R1.stereo_test(args.left, args.right, args.frames)
        else:
            result = R1.stereo_side_by_side_test(args.source, args.frames)
        print(json.dumps(result, indent=2))
        return 1 if args.command == 'ik' and not result['converged'] else 0
    except (ValueError, RuntimeError, TimeoutError, ImportError, OSError) as exc:
        print(f'Error: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
