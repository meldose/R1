# R1 wrapper and diagnostics

The wrapper is `r1_sdk_wrapper.py`; `r1_cli.py` provides read-only diagnostics and offline IK. Select the actual A5 or A7 arm configuration. The maps come from the bundled Unitree examples and have not been verified on this robot.

```bash
python3 r1_cli.py joints --model A5
python3 r1_cli.py state --model A5 --interface YOUR_INTERFACE
.venv/bin/python r1_cli.py ik --side left 0.16 0.14 0.77
python3 r1_cli.py stereo --left 0 --right 1 --frames 10
```

The state command needs the Unitree SDK and CycloneDDS. IK requires MuJoCo and NumPy; stereo needs OpenCV and configured camera devices or stream URLs. Stereo checks frame acquisition and dimensions, not calibration, synchronization or depth. Use the `binocular` command for one side-by-side stream.

Python usage:

```python
from r1_sdk_wrapper import R1

with R1(interface='YOUR_INTERFACE', model='A5') as robot:
    print(robot.get_lowstate())
    print(robot.get_joint_positions(['left_elbow']))
    # These send commands and can move the robot:
    # print(robot.execute_arm_action('wave'))
    # print(robot.loco_move(0.1, 0, 0, duration_s=1))
```

`set_fsm`, `execute_arm_action`, `loco_move` and `loco_stop` use the R1 high-level SDK. A zero return code means a request was accepted, not that motion completed. Movement is limited to two seconds and the limits used by `scripts/r1_tool.py`; these are not verified safe limits. The stop request is best effort. Follow the vendor setup, use physical fall protection and an accessible emergency stop, and avoid competing controllers. See `README.md` and `REAL_ROBOT_TESTS.md`.

IK is offline, position-only, and targets the A5 wrist-roll body origin in the MuJoCo world frame in metres, with the default base and other joint positions. It does not account for a tool tip, target orientation or collisions. Model limits are not validated physical limits. The included model does not contain an A7 arm kinematic chain. The wrapper does not issue direct joint or IK commands.

`R1.gripper_test(adapter)` calls the supplied adapter's `read_state()`. Gripper type and protocol are not established in this workspace; the adapter must match the installed hardware. Direct joint motion, gripper control, and camera-specific depth/calibration need the physical configuration and cannot be inferred from the G1 wrapper.

Run the wrapper checks with `.venv/bin/python -m unittest discover -s tests -p 'test_r1_wrapper.py' -v`. The MuJoCo test is skipped if its optional dependencies are unavailable. These tests do not operate the robot.

## Official Unitree references and model selection

Checked 17 December 2026 against Unitree's public repositories:

- [R1 A5 SDK example](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/r1/low_level/r1_A5_low_level_example.py) and [A7 SDK example](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/r1/low_level/r1_A7_low_level_example.py) specify arm and head slots only. These are the default wrapper mappings (12 and 16 slots). The separate [generic R1 example](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/r1/low_level/r1_low_level_example.py) includes legs and waist with A5 arms; `full_body=True` or `--full-body` opts into that 26-slot map. A7 full-body mapping is not inferred.
- Unitree's [XR teleoperation project](https://github.com/unitreerobotics/xr_teleoperate) supports R1 A5 and A7 arm controllers and IK as well as selectable end effectors. It does not establish which arm or end effector is fitted to a particular robot. Its IK is distinct from this wrapper's A5-only MuJoCo calculation.
- Unitree's teleoperation code supports a [side-by-side binocular head image](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/teleop_hand_and_arm.py). To test an OpenCV-accessible combined stream, use `python3 r1_cli.py binocular --source 0`. This assumes the supplied stream is side by side; dimensions alone do not prove camera identity, calibration, or depth.
- Unitree's [teleimager](https://github.com/unitreerobotics/teleimager) offers camera streaming; the XR project documents a version-specific dependency. The wrapper's OpenCV camera tests do not automatically connect to teleimager.
- The [R1-7A serial arm SDK](https://github.com/unitreerobotics/r1-7a_sdk) and [R1-7A teleoperation project](https://github.com/unitreerobotics/R1-7A) describe separate serial arm and optional Dex1 hardware. They must not be assumed to describe the installed humanoid's gripper or DDS interface.

The full-body option changes which DDS slots are labelled; it does not detect installed motors. Validate the specific R1 model and firmware before interpreting readings or sending commands.
