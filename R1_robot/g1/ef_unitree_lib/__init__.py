"""ef_unitree_lib -- simple Python access to the Unitree G1 (EF Robotics Academy).

    import sys; sys.path.insert(0, "/home/unitree/EF/ef_ws/g1")
    from ef_unitree_lib import G1

    g1 = G1()                                 # iface="eth0", hand_type="dex3", models "auto"
    g1.right_hand.open()
    g1.right_hand.move_ik(0.30, -0.20, 0.10)
    g1.sensors.rgbd.data().show()
    g1.detect_objects(["cup"])
    g1.reply("Hello, who are you?", speak=True)

Hardware access goes through academy/sdk_wrapper.py (imported on first G1()).
The LLM, planner and visualisation helpers also work without a robot.
"""
from ._backend import RobotError
from .llm import LLM
from .planner import PlanError, plan_path
from .robot import G1
from .sensors import LidarScan, RGBDFrame
from .vision import Detection

__all__ = ["G1", "LLM", "RobotError", "PlanError", "plan_path", "Detection", "LidarScan", "RGBDFrame"]
__version__ = "0.1.0"
