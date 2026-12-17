# R1 simulation

Run the included Unitree R1 model with a graphical desktop:

```bash
./run_r1.sh
```

For a display-free physics check:

```bash
./run_r1.sh --headless --seconds 2
```

The launcher uses the repository's `.venv` and requires its `mujoco` Python
package. If needed, create the environment with `python3 -m venv .venv` and
install MuJoCo using `.venv/bin/pip install mujoco`.

The scene uses a virtual weld to support the pelvis and a simulated joint PD
controller to hold the initial pose. This is a supported stance, not a balance
or walking controller. It does not communicate with a physical robot or the
Unitree SDK. The supplied model has not been verified against a particular R1
hardware variant. The existing G1 and other simulator configurations are not
changed.
