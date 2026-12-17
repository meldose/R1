# G1 Embodied AI

Simulation-first orchestration and safety interfaces for Unitree G1 with Hugging Face LeRobot as the policy integration point.

## Current status

This repository is deliberately safe by default: it has no hardware actuation path enabled, and the default backend is a deterministic dry-run simulation. The initial implementation provides:

- validated task state machine and bounded recovery;
- locomotion/manipulation ownership arbitration;
- stale-observation, deadline, queue and action-limit safety checks;
- a MuJoCo/LeRobot adapter boundary (optional dependencies);
- an optional adapter for the existing `../academy/sdk_wrapper.py`;
- diagnostics and hardware bring-up documentation.

The host audit is recorded in [`docs/compatibility.md`](docs/compatibility.md). Hardware-specific work remains gated until the G1 embodiment, hand, sensors and Jetson network details are confirmed.

Checkpoint roles, GR00T/Pi0.5 limitations and the Jetson deployment split are documented in [`docs/weights-and-models.md`](docs/weights-and-models.md).

## Quick start

```powershell
python -m g1_embodied_ai.cli diagnostics
python -m pytest -q
python -m g1_embodied_ai.cli task "pick up the red cup" --simulation
```

For a real LeRobot installation, use the pinned guidance in [`docs/install.md`](docs/install.md). Do not enable motors from this workstation.

## Layout

`src/g1_embodied_ai` contains the custom layer; upstream LeRobot remains an external dependency. Configuration templates are under `configs/`, deployment notes under `deployment/`, and validation tests under `tests/`.

## Safety

The package refuses hardware actuation unless an explicit operator authorization token is supplied to a future hardware launcher. A high-level language model only selects validated skills; it cannot publish motor commands. See [`docs/hardware-bringup.md`](docs/hardware-bringup.md).
