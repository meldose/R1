#!/usr/bin/env python3
"""Read R1 low-state data without sending robot commands."""
import argparse
import csv
import math
import socket
import sys
import time
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--interface', required=True)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--interval', type=float, default=1)
    p.add_argument('--model', choices=('A5', 'A7'), help='label arm/head slots from vendor R1 examples')
    p.add_argument('--csv', type=Path, help='write motor and IMU samples; existing files are not overwritten')
    p.add_argument('view', choices=('connection', 'joints', 'imu', 'all'))
    a = p.parse_args()
    if not all(math.isfinite(x) and x > 0 for x in (a.seconds, a.interval)):
        p.error('seconds and interval must be finite and positive')
    if a.interface not in {name for _, name in socket.if_nameindex()}:
        p.error('network interface not found')
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    except ImportError as e:
        print(f'SDK unavailable: {e}; install the adjacent Unitree SDK first.', file=sys.stderr)
        return 1
    names = {}
    if a.model:
        arm = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll']
        if a.model == 'A7':
            arm += ['wrist_pitch', 'wrist_yaw']
        for side, base in (('left', 15), ('right', 22)):
            names.update({base + i: side + '_' + name for i, name in enumerate(arm)})
        names.update({29: 'head_pitch', 30: 'head_yaw'})
    file = None
    subscriber = None
    try:
        if a.csv:
            file = a.csv.open('x', newline='')
            writer = csv.writer(file)
            writer.writerow(['unix_time', 'tick', 'slot', 'name', 'q_rad', 'dq_rad_s', 'tau_est', 'temperature', 'rpy_rad', 'gyro_rad_s', 'accel_m_s2'])
        ChannelFactoryInitialize(0, a.interface)
        latest = [None]
        subscriber = ChannelSubscriber('rt/lowstate', LowState_)
        subscriber.Init(lambda msg: latest.__setitem__(0, msg), 10)
        deadline = time.monotonic() + a.seconds
        seen = False
        last_message = None
        while time.monotonic() < deadline:
            msg = latest[0]
            if msg is not None and msg is not last_message:
                seen = True
                last_message = msg
                imu = msg.imu_state
                print(f'tick={msg.tick} mode_machine={msg.mode_machine}', flush=True)
                if a.view in ('imu', 'all'):
                    print(f'  rpy={list(imu.rpy)} gyro={list(imu.gyroscope)} accel={list(imu.accelerometer)}')
                for i, motor in enumerate(msg.motor_state):
                    label = names.get(i, f'slot_{i}')
                    if a.view in ('joints', 'all'):
                        print(f'  {i:02} {label}: q={motor.q:.3f} dq={motor.dq:.3f} tau={motor.tau_est:.3f} temp={list(motor.temperature)}')
                    if file:
                        writer.writerow([time.time(), msg.tick, i, label, motor.q, motor.dq, motor.tau_est, list(motor.temperature), list(imu.rpy), list(imu.gyroscope), list(imu.accelerometer)])
                if file:
                    file.flush()
            elif not seen:
                print('Waiting for rt/lowstate...', flush=True)
            time.sleep(min(a.interval, max(0, deadline - time.monotonic())))
        if not seen:
            print('No state received; check SDK, interface, network and robot.', file=sys.stderr)
            return 1
        return 0
    except (OSError, Exception) as e:
        print(f'Diagnostic error: {e}', file=sys.stderr)
        return 1
    finally:
        if subscriber is not None:
            subscriber.Close()
        if file:
            file.close()


if __name__ == '__main__':
    sys.exit(main())
