# Progress

## Phase 1 — environment and compatibility

Completed on 2026-12-15:

- audited the Windows host, Python, CPU/RAM, GPU visibility, interfaces and neighboring repositories;
- inspected the existing `../academy/sdk_wrapper.py` and local G1 MuJoCo assets;
- verified current LeRobot G1 embodiment/controller boundaries and the referenced Pi0.5/dataset contracts against upstream sources;
- recorded the unknown physical inventory and deferred Jetson/SONIC setup steps.

## Phase 2 — initial implementation

Completed:

- safety supervisor, single-owner arbitration and bounded task orchestration;
- dry-run locomotion/manipulation backends;
- lazy LeRobot and MuJoCo boundaries;
- timestamped action buffer and contract validation;
- CLI diagnostics and simulation-only task planning;
- dependency-light unit tests (not executed because pytest is absent on this host).
- documented checkpoint locations, GR00T low-level-control boundaries, Pi0.5 zero-demonstration limitations and the Jetson deployment split.

## Blockers / next validation

- install a Python 3.12 conda environment with LeRobot, MuJoCo and Pinocchio on a Linux/GPU machine;
- obtain hardware inventory for G1-23/G1-29, hand, sensors and Jetson software;
- select and validate Holosoma/GR00T/SONIC checkpoint/controller contracts before implementing a hardware backend;
- add actual camera and LeRobot dataset adapters after feature schemas are measured.
