#!/usr/bin/env python3
"""Small, explicit interface to the Unitree R1 high-level SDK."""
import argparse
import math
import sys
import time

ACTIONS = {'damp': ('fsm', 1), 'stance': ('fsm', 4), 'start': ('fsm', 811),
           'lie-to-stand': ('fsm', 701), 'stand-to-lie': ('fsm', 702),
           'zero-torque': ('fsm', 0), 'wave': ('task', 0),
           'wave-turn': ('task', 1), 'shake-start': ('task', 2),
           'shake-end': ('task', 3)}


def finite_number(value):
    n = float(value)
    if not math.isfinite(n):
        raise argparse.ArgumentTypeError('must be finite')
    return n


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--interface', required=True, help='network interface connected to R1')
    sub = p.add_subparsers(dest='command', required=True)
    s = sub.add_parser('state', help='read rt/lowstate; sends no commands')
    s.add_argument('--seconds', type=finite_number, default=10)
    a = sub.add_parser('action', help='send one high-level action')
    a.add_argument('name', choices=ACTIONS)
    m = sub.add_parser('move', help='send a time-limited velocity command')
    m.add_argument('--vx', type=finite_number, default=0, help='forward velocity (m/s)')
    m.add_argument('--vy', type=finite_number, default=0, help='lateral velocity (m/s)')
    m.add_argument('--yaw', type=finite_number, default=0, help='yaw rate (rad/s)')
    m.add_argument('--seconds', type=finite_number, default=1)
    sub.add_parser('stop', help='send zero velocity')
    return p


def main():
    p = parser()
    args = p.parse_args()
    if args.command == 'state' and not 0 < args.seconds <= 3600:
        p.error('state seconds must be > 0 and <= 3600')
    if args.command == 'move':
        if abs(args.vx) > 0.3 or abs(args.vy) > 0.3 or abs(args.yaw) > 0.5:
            p.error('limits: |vx| and |vy| <= 0.3 m/s, |yaw| <= 0.5 rad/s')
        if not 0 < args.seconds <= 2:
            p.error('move seconds must be > 0 and <= 2')
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        ChannelFactoryInitialize(0, args.interface)
        if args.command == 'state':
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
            latest = [None]
            def on_state(msg):
                latest[0] = msg
            subscriber = ChannelSubscriber('rt/lowstate', LowState_)
            subscriber.Init(on_state, 10)
            deadline = time.monotonic() + args.seconds
            try:
                while time.monotonic() < deadline:
                    msg = latest[0]
                    if msg is None:
                        print('Waiting for rt/lowstate...', flush=True)
                    else:
                        print('tick={} mode_machine={} rpy(rad)={} gyro(rad/s)={}'.format(
                            msg.tick, msg.mode_machine,
                            [round(x, 3) for x in msg.imu_state.rpy],
                            [round(x, 3) for x in msg.imu_state.gyroscope]), flush=True)
                    time.sleep(min(1, max(0, deadline - time.monotonic())))
                if latest[0] is None:
                    print('No state received; check interface, network and robot.', file=sys.stderr)
                    return 1
            finally:
                subscriber.Close()
            return 0
        from unitree_sdk2py.r1.loco.r1_loco_client import LocoClient
        client = LocoClient()
        client.SetTimeout(5.0)
        client.Init()
        if args.command == 'action':
            kind, value = ACTIONS[args.name]
            code = client.SetFsmId(value) if kind == 'fsm' else client.SetTaskId(value)
        elif args.command == 'stop':
            code = client.SetVelocity(0, 0, 0, 1.0)
        else:
            try:
                code = client.SetVelocity(args.vx, args.vy, args.yaw, args.seconds)
                print('Velocity request result:', code, flush=True)
                if code != 0:
                    return 1
                time.sleep(args.seconds)
            finally:
                print('Sending zero velocity (best effort).', flush=True)
                stop_code = client.SetVelocity(0, 0, 0, 1.0)
                print('Stop request result:', stop_code, flush=True)
            return 0 if stop_code == 0 else 1
        print('Request result:', code, '(0 means the request was accepted)')
        return 0 if code == 0 else 1
    except KeyboardInterrupt:
        print('\nInterrupted.', file=sys.stderr)
        return 130
    except Exception as exc:
        print('Error:', exc, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
