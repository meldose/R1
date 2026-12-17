#!/usr/bin/env python3
"""Run Unitree's R1 scene locally, without connecting to a robot."""
import argparse
import math
from pathlib import Path
import time

import mujoco

SCENE = Path(__file__).resolve().parent / "unitree_robots" / "r1" / "scene_supported.xml"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="step without a graphical viewer")
    parser.add_argument("--seconds", type=float, default=2.0, help="simulation duration for --headless (default: 2)")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be a positive finite number")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    # Simple simulated joint-space PD holding the model's zero pose. The weld in
    # scene.xml supports the base; this is not an autonomous balance controller.
    def step():
        for i in range(model.nu):
            joint_id = model.actuator_trnid[i, 0]
            qpos = model.jnt_qposadr[joint_id]
            dof = model.jnt_dofadr[joint_id]
            torque = -40.0 * data.qpos[qpos] - 3.0 * data.qvel[dof]
            if model.actuator_ctrllimited[i]:
                torque = max(model.actuator_ctrlrange[i, 0], min(model.actuator_ctrlrange[i, 1], torque))
            data.ctrl[i] = torque
        mujoco.mj_step(model, data)

    if args.headless:
        for _ in range(math.ceil(args.seconds / model.opt.timestep)):
            step()
            if not all(math.isfinite(x) for x in data.qpos):
                raise RuntimeError("Simulation produced non-finite positions")
        print(f"Simulated {data.time:.3f}s; {model.nq} positions, {model.nu} actuators")
    else:
        from mujoco import viewer as mj_viewer
        with mj_viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                started = time.monotonic()
                step()
                viewer.sync()
                time.sleep(max(0, model.opt.timestep - (time.monotonic() - started)))


if __name__ == "__main__":
    main()
