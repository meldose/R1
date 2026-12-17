# Compatibility report

## Audited workstation (2026-12-15)

- Windows, HP ProBook 445 14 inch G10, 16 GB RAM.
- Python 3.13.14 system interpreter.
- `nvidia-smi` unavailable; no NVIDIA driver/GPU was detected.
- No conda, mamba, uv or pip command was exposed as a standalone executable in the initial PATH audit (the Python module `pip` is present).
- The current `lerobot` directory was empty and is being created as the custom project layer. The Git repository root is the parent `ef_ws`; pre-existing parent changes were not modified.
- Existing neighboring resources include `../academy/sdk_wrapper.py`, G1 MuJoCo XML/assets under `../sim/walk_sim`, WBC code under `../WBC`, and `../ef_unitree_lib`.

## Upstream facts verified

The current LeRobot Unitree G1 documentation states that G1-29 and G1-23 are supported, but native MuJoCo simulation is currently G1-29-only and SONIC requires G1-29. Both embodiments use a sparse 29-slot DDS layout; G1-23 has inactive slots. The documented installation uses Python 3.12, `unitree_sdk2py==1.0.1`, `cyclonedds==0.10.2`, conda-forge Pinocchio 3.x with CasADi, and `lerobot[unitree_g1]`.

Pi0.5 is a continuous-action VLA with multi-view images, proprioception and optional language, intended for fine-tuning; the upstream model card does not establish a ready-made G1 manipulation checkpoint. The referenced box dataset is G1-29, 550 episodes, 30 fps, one 640x480 camera, 29-D proprioception and an 18-D action containing arm joints plus remote inputs. It therefore requires an explicit feature/action adapter before being used as a manipulation policy.

The detailed checkpoint assessment, including the GR00T 32-D output contract and JetPack 6/Orin NX caveat, is maintained in [`docs/weights-and-models.md`](weights-and-models.md).

## Unknowns requiring the robot

The G1 variant, hand (Dex1/Dex3/other), cameras, depth/LiDAR, IMU, Jetson IP/DDS domain, motor firmware and installed `g1-sonic-moretion` package are not discoverable from this Windows workstation. Record them in `deployment/hardware-inventory.yaml` before any hardware launcher is implemented.
