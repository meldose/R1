# R1 workspace status

This folder contains a copy of the complete `ef_ws` working tree, including
G1, Go2, shared tools, tests, simulation assets and the existing install tree.
Only the source repository's top-level `.git` history was omitted. The copied
README and other documentation describe the original workspace, not R1
compatibility. Generated `install` files may contain paths from the original
machine and must be rebuilt before use.

The R1-specific entry point is `scripts/r1_tool.py`, copied from the adjacent
`r1_robot_toolkit`. Install the adjacent `unitree_sdk2_python` checkout and
follow `../r1_robot_toolkit/README.md` for setup and operating precautions.
For example, start with read-only state monitoring:

```bash
python3 scripts/r1_tool.py --interface YOUR_INTERFACE state --seconds 10
```

The other copied scripts and assets have **not** been adapted or tested for
R1. In particular, G1 and Go2 motor commands, trajectories, robot models,
policies, ROS configurations and hardware interfaces cannot be assumed to
work on R1. Adapting them requires the R1 hardware configuration, SDK and
feature-by-feature testing. The vendor SDK provides distinct A5 and A7
low-level examples. Do not execute copied robot control scripts on the R1
until they have been reviewed and adapted for the actual robot.

Run `python3 scripts/inventory.py` to see an inventory of source files in the
original workspace; counts do not indicate compatibility.
