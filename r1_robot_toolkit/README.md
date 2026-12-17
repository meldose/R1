# Unitree R1 robot testing toolkit

This toolkit uses the R1 code in the adjacent `unitree_sdk2_python` checkout. It sends high-level commands through the SDK's `sport` service and can read `rt/lowstate`. It has not been tested on a robot; available actions and behavior depend on the robot firmware and operating mode.

## Safety and preparation

Have a trained operator at the robot, use a clear area, secure the robot against falling, and have the robot's physical emergency stop ready. Start with state monitoring. The vendor R1 example says the robot must be **hung up and in stance mode before `start`**. Confirm the correct setup with your robot documentation. Commands can make the robot move immediately. `zero-torque` removes motor torque and `damp` changes control mode: either may cause collapse. The software stop is best effort, not an emergency stop; network loss or process termination can prevent it from being sent. Do not run competing control programs.

## Installation and connection

Python 3.8+ is required. Install the SDK and its dependencies following `../unitree_sdk2_python/README.md`, for example in your existing environment:

```bash
cd ../unitree_sdk2_python
pip3 install -e .
cd ../r1_robot_toolkit
ip -brief addr
python3 r1_tool.py --interface YOUR_INTERFACE state --seconds 10
```

Replace `YOUR_INTERFACE` with the network interface connected to the robot (not the IP address). Configure the network according to Unitree's robot documentation. A missing state message indicates that communication was not established; it does not prove which part of the connection failed.

## Commands

Run `python3 r1_tool.py --help` and `python3 r1_tool.py --interface YOUR_INTERFACE move --help` for options. Each command is a separate invocation:

```bash
python3 r1_tool.py --interface YOUR_INTERFACE action stance
# After the robot is hung up and in stance, per the vendor example:
python3 r1_tool.py --interface YOUR_INTERFACE action start
python3 r1_tool.py --interface YOUR_INTERFACE move --vx 0.1 --seconds 1
python3 r1_tool.py --interface YOUR_INTERFACE move --vy 0.1 --seconds 1
python3 r1_tool.py --interface YOUR_INTERFACE move --yaw 0.2 --seconds 1
python3 r1_tool.py --interface YOUR_INTERFACE stop
python3 r1_tool.py --interface YOUR_INTERFACE action wave
```

Other actions: `damp`, `zero-torque`, `lie-to-stand`, `stand-to-lie`, `wave-turn`, `shake-start`, and `shake-end`. The vendor example calls stance, waits three seconds, then calls lie-to-stand; stage the actions deliberately. `wave-turn` includes turning. Use `shake-start` and `shake-end` as separate stages. Confirm sufficient clearance and appropriate posture for every action.

Move velocities are limited by this toolkit to 0.3 m/s per translation axis and 0.5 rad/s yaw, for at most 2 seconds. These are toolkit limits, not verified safe limits or robot specifications. The command carries its own duration, waits, and then sends zero velocity. A result code of 0 indicates the RPC request was accepted; it does not verify physical completion. Check the robot and state separately. The `state` command prints the latest received tick, machine mode, IMU roll/pitch/yaw and gyroscope; it does not determine readiness or report battery.

## SDK coverage

The checkout contains `example/r1/high_level/r1_loco_client_example.py` and the R1 locomotion client `unitree_sdk2py/r1/loco/r1_loco_client.py`. The toolkit covers its exposed FSM, velocity and arm-task operations. The checkout also contains `example/r1/low_level/r1_low_level_example.py`, `r1_A5_low_level_example.py`, and `r1_A7_low_level_example.py`. These publish direct motor commands and switch motion modes; they are hardware-specific and can move joints. Review the correct model, support and vendor instructions before using them. Generic SDK examples for cameras and other robots are not assumed to be compatible with R1.
