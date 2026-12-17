# Weights, policy contracts and deployment boundaries

This document records what the publicly available checkpoints provide. None of these weights are currently downloaded into this repository.

## Walking and whole-body control

### SONIC

The recommended first walking path for G1-29 is:

- Policy: [`nepyope/sonic_walk`](https://huggingface.co/nepyope/sonic_walk)
- Decoder: [`lerobot/sonic_decoder`](https://huggingface.co/lerobot/sonic_decoder)

The policy emits 64-dimensional latent motion tokens. The SONIC decoder converts those tokens plus proprioceptive history into whole-body joint-position targets. This is not a torque policy, but it is the closest currently documented end-to-end whole-body walking path in LeRobot.

SONIC is supported for G1-29 only. It is not supported for native G1-23 MuJoCo simulation. The decoder and its deployment constants must remain matched to the policy checkpoint.

### GR00T G1 loco-manipulation checkpoint

[`nvidia/g1_locomanip_finetune`](https://huggingface.co/nvidia/g1_locomanip_finetune) is a GR00T N1.5 checkpoint fine-tuned for a synthetic G1 pick-place-with-navigation task. Its documented output is 32 dimensions:

- left and right end-effector pose targets: 7 + 7;
- left and right finger joint targets: 7 + 7;
- base velocity: `vx`, `vy`, `yaw_rate`: 3;
- base-height target: 1.

It therefore does not directly output motor torques or a complete low-level joint-control loop. A downstream IK/whole-body/balance controller and real-time motor interface are still required.

The model card describes it as an Isaac Lab demonstration artifact, not a production physical-robot checkpoint. Current LeRobot releases support GR00T N1.7 and do not accept N1.5 checkpoints without using the older compatible LeRobot release. This checkpoint must not be connected directly to the Unitree SDK without validating its embodiment, action ordering, controller, normalization and stopping behavior.

Current GR00T documentation is here: [`LeRobot GR00T policy`](https://github.com/huggingface/lerobot/blob/main/docs/source/groot.mdx).

## Pi0.5 VLA

[`lerobot/pi05_base`](https://huggingface.co/lerobot/pi05_base) is a pretrained vision-language-action foundation model. Without G1 demonstrations it provides a useful prior for:

- language instruction understanding;
- visual scene and object semantics;
- multi-view image processing;
- proprioceptive/state conditioning;
- continuous action prediction;
- cross-embodiment and open-world generalization learned from heterogeneous data.

Without G1 demonstrations, it does not know the correct mapping for:

- G1 joint ordering and action dimensions;
- Dex1, Dex3 or another installed hand;
- the robot's camera viewpoints and calibration;
- the selected G1 controller's coordinate frames;
- G1-specific joint, velocity and collision limits;
- the deployment-time action and observation normalization.

Consequently, Pi0.5 without G1 demonstrations is a fine-tuning starting point, not a safe ready-to-run G1 manipulation controller. Its action output is only meaningful after the feature contract and action adapter match the training embodiment.

## Jetson Orin NX assessment

NVIDIA documents GR00T deployment on Jetson Orin, but the currently published deployment guidance targets JetPack 7.2 and does not establish support for this project's JetPack 6 Orin NX environment. Full GR00T inference on an Orin NX should therefore be treated as unvalidated until memory use, TensorRT/ONNX execution, latency and thermal behavior are measured with the exact installed software stack.

Recommended split:

```text
External GPU workstation
  GR00T or Pi0.5 inference
  perception and task planning

Jetson Orin NX
  camera acquisition
  Unitree DDS bridge
  SONIC/WBC decoder
  real-time motor loop
  safety supervisor and watchdog
```

The Jetson must retain safety-critical control locally. A remote inference timeout must not be handled by blindly retaining an arbitrary policy action; the stopping behavior must follow the selected controller's contract.

## Recommended implementation order

1. Validate `sonic_walk` plus `sonic_decoder` in G1-29 MuJoCo.
2. Record G1 demonstrations with the actual cameras, embodiment and end effector.
3. Use Pi0.5 as the initial manipulation fine-tuning base.
4. Validate the resulting action schema in simulation.
5. Test external-GPU inference with the Jetson running only the real-time bridge, decoder and safety components.
6. Attempt coordinated locomotion and manipulation only after stationary manipulation and walking have passed independent safety tests.
