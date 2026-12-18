#!/usr/bin/env python3
"""Read-only R1 low-state stream timing, motor and IMU diagnostics."""
import argparse
import json
import math
import socket
import sys
import threading
import time


def summarize(messages):
    """Summarize locally received samples; timing is not a DDS loss measurement."""
    times = [entry[0] for entry in messages]
    ticks = [entry[1] for entry in messages]
    gaps = [b - a for a, b in zip(times, times[1:])]
    return {'samples': len(times), 'duration': times[-1] - times[0] if len(times) > 1 else 0,
            'rate': (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else None,
            'max_gap': max(gaps) if gaps else None,
            'duplicate_ticks': sum(a == b for a, b in zip(ticks, ticks[1:]))}


def finite_fields(msg):
    issues = []
    for name in ('rpy', 'gyroscope', 'accelerometer', 'quaternion'):
        if not all(math.isfinite(x) for x in getattr(msg.imu_state, name)):
            issues.append('IMU ' + name)
    for i, motor in enumerate(msg.motor_state):
        if not all(math.isfinite(getattr(motor, name)) for name in ('q', 'dq', 'ddq', 'tau_est', 'vol')):
            issues.append(f'motor slot {i}')
    return issues


class StateSamples:
    """Collect timing and invalid fields across every received sample."""

    def __init__(self):
        self.lock = threading.Lock()
        self.records = []
        self.latest = None
        self.invalid_fields = set()

    def receive(self, msg):
        issues = finite_fields(msg)
        with self.lock:
            self.records.append((time.monotonic(), msg.tick))
            self.latest = msg
            self.invalid_fields.update(issues)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', required=True)
    parser.add_argument('--seconds', type=float, default=5)
    parser.add_argument('--slot', type=int, action='append', help='motor slot to display, repeat as needed; default all')
    parser.add_argument('--json', action='store_true', help='emit a machine-readable summary')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        parser.error('--seconds must be greater than 0 and at most 60')
    if args.slot and any(not 0 <= i < 35 for i in args.slot):
        parser.error('motor slots must be between 0 and 34')
    if args.interface not in {name for _, name in socket.if_nameindex()}:
        parser.error('network interface not found')
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    except ImportError as exc:
        print(f'Unitree SDK unavailable: {exc}', file=sys.stderr)
        return 1
    samples = StateSamples()
    subscriber = None
    try:
        ChannelFactoryInitialize(0, args.interface)
        subscriber = ChannelSubscriber('rt/lowstate', LowState_)
        subscriber.Init(samples.receive, 10)
        if not args.json:
            print(f'Listening on rt/lowstate for {args.seconds:g} seconds...', flush=True)
        time.sleep(args.seconds)
    except Exception as exc:
        print(f'State check failed: {exc}', file=sys.stderr)
        return 1
    finally:
        if subscriber is not None:
            subscriber.Close()
    with samples.lock:
        if not samples.records:
            print('No state messages received.', file=sys.stderr)
            return 1
        summary = summarize(samples.records)
        msg = samples.latest
        issues = sorted(samples.invalid_fields)
    if args.slot and max(args.slot) >= len(msg.motor_state):
        print(f'Received state has only {len(msg.motor_state)} motor slots.', file=sys.stderr)
        return 1
    if args.json:
        # JSON has no standard representation for NaN or infinity.
        def clean(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, (list, tuple)):
                return [clean(item) for item in value]
            return value
        imu = msg.imu_state
        selected = args.slot if args.slot else range(len(msg.motor_state))
        motors = []
        for i in selected:
            motor = msg.motor_state[i]
            motors.append({'slot': i, **{name: clean(getattr(motor, name)) for name in
                           ('q', 'dq', 'ddq', 'tau_est', 'vol', 'mode', 'motorstate')},
                           'temperature': clean(list(motor.temperature))})
        print(json.dumps({'summary': summary, 'invalid_fields': issues,
                          'latest': {'tick': msg.tick, 'mode_machine': msg.mode_machine,
                                     'mode_pr': msg.mode_pr, 'version': list(msg.version),
                                     'imu': {**{name: clean(list(getattr(imu, name))) for name in
                                                ('rpy', 'gyroscope', 'accelerometer', 'quaternion')},
                                             'temperature': clean(imu.temperature)},
                                     'motors': motors}}, allow_nan=False))
        return 1 if issues else 0
    print(f"Samples: {summary['samples']}; observed rate: {summary['rate']}; maximum gap: {summary['max_gap']}; repeated ticks: {summary['duplicate_ticks']}")
    print(f'Latest tick={msg.tick}, mode_machine={msg.mode_machine}, mode_pr={msg.mode_pr}, version={list(msg.version)}')
    imu = msg.imu_state
    print(f'IMU rpy={list(imu.rpy)} gyro={list(imu.gyroscope)} acceleration={list(imu.accelerometer)} quaternion={list(imu.quaternion)} temperature={imu.temperature}')
    for i in args.slot if args.slot else range(len(msg.motor_state)):
        motor = msg.motor_state[i]
        print(f'slot={i} q={motor.q:.4f} dq={motor.dq:.4f} tau_est={motor.tau_est:.4f} voltage={motor.vol:.2f} temperature={list(motor.temperature)} mode={motor.mode} motorstate={motor.motorstate}')
    print('Non-finite values across received samples: ' + (', '.join(issues) if issues else 'none'))
    print('Raw motor states, voltage and temperatures are not interpreted as faults or readiness.')
    return 1 if issues else 0


if __name__ == '__main__':
    sys.exit(main())
