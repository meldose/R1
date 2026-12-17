# R1 MuJoCo simulation

This standalone simulation uses Unitree's R1 model and scene from [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/r1), commit `1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d`. The model and meshes are included in `model/`; the upstream license is in `UNITREE_LICENSE`. The scene has been modified to add a virtual support for the standing pose.

From the repository root, create a Python environment and launch the viewer:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r mujoco_r1/requirements.txt
python mujoco_r1/simulate.py
```

A graphical desktop and working OpenGL are required for the viewer. To check the physics without a display:

```bash
python mujoco_r1/simulate.py --headless --seconds 2
```

The robot starts in a standing pose. A virtual support holds its pelvis upright while a simple joint controller holds the pose. This is a supported stance, not an autonomous balance or walking controller. This simulation does not connect to the physical robot or the Unitree SDK. The upstream model has not been validated against your particular R1 variant, firmware, or hardware, and simulation behavior should not be treated as evidence of real-world safety.
