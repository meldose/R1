#!/usr/bin/env python3
"""Read-only tour of ef_unitree_lib: nothing here moves the robot.

    python3 ef_unitree_lib/examples/quickstart.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # the folder that holds ef_unitree_lib/

from ef_unitree_lib import G1

g1 = G1()
print(g1)
print("battery  ", g1.sensors.battery.percent(), "%")
print("imu rpy  ", g1.sensors.imu.rpy_deg())
print("palm R   ", g1.right_hand.position())
print("hand R   ", g1.right_hand.positions())
scan = g1.sensors.lidar.data()
print("lidar    ", len(scan) if scan else None, "points, nearest", scan.nearest() if scan else None)
frame = g1.sensors.rgbd.data()
print("camera   ", frame.size, "saved", frame.save("quickstart.jpg"))
print("slam pose", g1.slam.pose())
print("poses    ", g1.saved_poses.names())
print("objects  ", g1.detect_objects(["person", "chair", "bottle", "cup"]))
print("vision   ", g1.describe("Describe the scene in one sentence."))
print("chat     ", g1.reply("Introduce yourself in one sentence."))
