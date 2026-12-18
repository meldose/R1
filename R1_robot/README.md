# Unitree R1 workspace

This workspace contains R1-specific control and state-monitoring scripts and vendor R1 examples. These scripts have not been verified on this robot; compatibility depends on its model, firmware, operating mode, and network setup.

## Setup

Install the adjacent Unitree Python SDK and its dependencies according to `../unitree_sdk2_python/README.md`. For example, in a suitable Python environment:

```bash
cd ../unitree_sdk2_python
pip3 install -e .
cd ../R1_robot
python3 scripts/r1_tool.py --interface YOUR_INTERFACE state --seconds 10
```

Replace `YOUR_INTERFACE` with the network interface connected to the robot. The state command only listens to `rt/lowstate`; no messages means communication was not established. See `python3 scripts/r1_tool.py --help` for the available high-level commands.

The bundled SDK declares Python 3.8 or newer and requires CycloneDDS 0.10.2, NumPy and OpenCV; follow its installation instructions for the native CycloneDDS dependency. Offline unit tests use the standard library and were run with Python 3.12. Optional simulation, camera and audio features need their respective dependencies described below and in the simulation README.

## Contents

- `scripts/r1_tool.py`: high-level actions, limited-duration velocity commands, stop, and read-only state monitoring.
- `examples/high_level/`: the vendor R1 locomotion example.
- `examples/low_level/`: vendor R1 generic, A5, and A7 direct motor-control examples. Select and review the example appropriate to the exact hardware.

There are currently no verified R1 audio, microphone, speaker, camera, or other peripheral test scripts in this workspace. The presence of an SDK example does not verify functionality on this robot.

## Operating precautions

Use a trained operator, clear space, physical fall protection, and an accessible emergency stop. Start with state monitoring. The vendor example requires the robot to be hung up and in stance mode before `start`; check the vendor instructions for the actual robot. Direct motor examples can move joints and switch control modes. `damp` and `zero-torque` may cause collapse. The software stop is best effort, not an emergency stop. Do not run competing control programs.

For movement commands, the tool limits duration to two seconds and sends a best-effort zero velocity afterwards. These limits are not verified safe limits. A successful return code means a request was accepted, not that physical motion completed.

## Diagnostic tests

These tools have not been tested with the physical R1. Start with read-only checks:

```bash
python3 scripts/state_diagnostics.py --interface YOUR_INTERFACE connection
python3 scripts/state_diagnostics.py --interface YOUR_INTERFACE --model A5 joints
python3 scripts/state_diagnostics.py --interface YOUR_INTERFACE imu
python3 scripts/state_diagnostics.py --interface YOUR_INTERFACE --model A7 --csv state.csv all
```

Choose `A5` or `A7` only after confirming the robot model. Joint labels follow the corresponding vendor example and cover its arm and head slots; remaining slots are shown by number. Values are samples, not a readiness or safety assessment. CSV output refuses to overwrite an existing file.

For locally accessible camera and audio devices, install the optional dependencies in the environment where the device is connected (`opencv-python` for camera; `sounddevice` and `numpy` plus a working PortAudio installation for audio). These tools use local device or stream interfaces; they do not establish that the R1 exposes its peripherals that way.

```bash
python3 scripts/camera_test.py --device 0 --show
python3 scripts/camera_test.py --device 0 --save frame.jpg
python3 scripts/audio_test.py list
python3 scripts/audio_test.py tone --device DEVICE
python3 scripts/audio_test.py record --device DEVICE --file recording.wav
python3 scripts/audio_test.py play --device DEVICE --file recording.wav
```

Camera snapshots may overwrite the selected image path. Audio recordings refuse to overwrite a file. Choose the correct input or output device for each audio action. For high-level movement, `scripts/r1_tool.py` already provides individual commands and prints response codes. No new direct-joint motion controller is provided: the correct model, joint limits and control procedure must be confirmed before adapting the vendor low-level examples.

Additional R1 checks:

```bash
# Read-only stream rate, IMU and raw motor feedback; no commands are sent.
python3 scripts/r1_state_check.py --interface YOUR_INTERFACE --seconds 5
# Show only selected motor slots in the snapshot.
python3 scripts/r1_state_check.py --interface YOUR_INTERFACE --slot 15 --slot 22
# Inspect the vendor example's arm/head slot mapping before selecting a model.
python3 scripts/r1_joint_map.py --model A5
python3 scripts/r1_joint_map.py --model A7
# Summarize a CSV recorded with state_diagnostics.py.
python3 scripts/r1_log_summary.py state.csv
```

Stream timing reflects messages received by this process; it does not prove DDS delivery rate or identify packet loss. Motor-state codes, voltages and temperatures are printed as raw values and do not determine health. The log summary reports observed positions, not permitted joint limits. None of these checks sends motion commands.

`r1_state_check.py` reports non-finite IMU and motor values found in any received sample, while the detailed snapshot shows the latest sample only. Run the offline tests from the `R1_robot` directory with `python3 -m unittest discover -s tests`.

For automation, add `--json` to `r1_state_check.py` or `r1_preflight.py`. State output includes stream statistics, invalid field names and the latest snapshot; non-finite values in the snapshot are represented as `null`. Preflight JSON includes each check's result and error, and both commands return a nonzero status on failure. Audio recordings are finalized only after successful capture and do not overwrite existing files.

Each preflight check has an additional 30 seconds beyond the requested listening time for initialization and cleanup. A check that exceeds this limit is stopped and reported as failed.

For an ordered real-robot workflow, repeated read-only preflight checks, and recording observed outcomes, see [REAL_ROBOT_TESTS.md](REAL_ROBOT_TESTS.md). `scripts/r1_preflight.py` never sends motion commands; `scripts/r1_test_session.py` records observations and summarizes repeat results without operating the robot.

## MuJoCo simulation

A standalone R1 simulation using Unitree's model is available in [mujoco_r1](mujoco_r1/README.md), with graphical and headless launch instructions. It does not control the physical robot.
