#!/usr/bin/env python3
"""Read-only Go2 joint and IMU visualizer; never publishes robot commands."""
import argparse
import math
from pathlib import Path
import threading
import time

import mujoco
import mujoco.viewer
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_

ROOT = Path(__file__).resolve().parents[1]
JOINTS = [f'{leg}_{joint}_joint' for leg in ('FR', 'FL', 'RR', 'RL')
          for joint in ('hip', 'thigh', 'calf')]
lock = threading.Lock()
latest = None
position = None
origin = None

def receive_position(msg):
    global position, origin
    coords = [float(x) for x in msg.position]
    if not all(math.isfinite(x) for x in coords):
        return
    with lock:
        if origin is None:
            origin = coords
        position = (time.monotonic(), [a - b for a, b in zip(coords, origin)])

def receive(msg):
    global latest
    with lock:
        latest = (time.monotonic(), [float(m.q) for m in msg.motor_state[:12]],
                  list(msg.imu_state.quaternion))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='eth4')
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--check', action='store_true', help='check reception without opening a window')
    parser.add_argument('--timeout', type=float, default=10)
    args = parser.parse_args()
    ChannelFactoryInitialize(args.domain, args.interface)
    subscriber = ChannelSubscriber('rt/lowstate', LowState_)
    subscriber.Init(receive, 10)
    position_subscriber = ChannelSubscriber('rt/sportmodestate', SportModeState_)
    position_subscriber.Init(receive_position, 10)
    print(f'Listening for Go2 rt/lowstate on {args.interface}, DDS domain {args.domain}...', flush=True)
    deadline = time.monotonic() + args.timeout
    while latest is None and time.monotonic() < deadline:
        time.sleep(0.1)
    if latest is None:
        print('No state received. Check robot power, cable, interface and DDS domain.', flush=True)
        return 1
    print('Receiving Go2 state.', flush=True)
    position_deadline = time.monotonic() + 3
    while position is None and time.monotonic() < position_deadline:
        time.sleep(0.1)
    print('Receiving position estimates.' if position is not None else
          'No position estimates received; the body will stay in place.', flush=True)
    if args.check:
        return 0
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'unitree_robots/go2/scene.xml'))
    data = mujoco.MjData(model)
    addresses = [model.jnt_qposadr[model.joint(name).id] for name in JOINTS]
    data.qpos[:3] = [0, 0, 0.35]
    with mujoco.viewer.launch_passive(model, data) as viewer:
        warned = False
        position_warned = False
        while viewer.is_running():
            with lock:
                sample = latest
                position_sample = position
            age = time.monotonic() - sample[0]
            if age > 1 and not warned:
                print('State is stale; holding last pose.', flush=True)
                warned = True
            elif age <= 1:
                warned = False
            if position_sample is not None:
                if time.monotonic() - position_sample[0] <= 1:
                    data.qpos[:3] = [position_sample[1][0], position_sample[1][1],
                                     0.35 + position_sample[1][2]]
                    position_warned = False
                elif not position_warned:
                    print('Position estimate is stale; holding last position.', flush=True)
                    position_warned = True
            for address, q in zip(addresses, sample[1]):
                if math.isfinite(q):
                    data.qpos[address] = q
            quat = sample[2]
            norm = math.sqrt(sum(x*x for x in quat))
            if math.isfinite(norm) and norm > 1e-6:
                data.qpos[3:7] = [x / norm for x in quat]
            mujoco.mj_forward(model, data)
            viewer.sync()
            time.sleep(0.02)
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
