# ef_unitree_lib

Simple Python access to the Unitree G1: sensors, hands, arm IK, walking, SLAM navigation,
LLM chat and vision, all on one `G1` object.

```python
import sys; sys.path.insert(0, "/home/unitree/EF/ef_ws/g1")
from ef_unitree_lib import G1

g1 = G1()   # = G1(iface="eth0", hand_type="auto", hand_iface=None, chat_model="auto",
            #      vision_model="auto", detector="yolo", domain_id=0, language="EN")
```

Hardware I/O goes through the tested `academy/sdk_wrapper.py` (the dashboard uses the same code).
Point `EF_ACADEMY_DIR` elsewhere if needed. The planner, LLM and plotting helpers also work without a robot.

## Constructor

| argument | values |
|---|---|
| `iface` | network interface to the robot (`eth0`) |
| `hand_type` | `"auto"` (Inspire if `/dev/inspire_*` exists, else Dex3), `"dex3"`, `"inspire"`, `"none"`; mix with `left_hand_type=` / `right_hand_type=` |
| `hand_iface` | Inspire transport: `"serial"` (default) or `"modbus"` |
| `chat_model` | `"auto"` (codex → openai → ollama), `"codex[:model]"`, `"openai:gpt-4.1-mini"`, `"ollama:gemma3:1b"` |
| `vision_model` | same, for camera questions (`"ollama:qwen2.5vl:7b"` runs locally) |
| `detector` | `"yolo"` (YOLO-World, local), `"ollama[:model]"`, `"openai[:model]"` |

## High level

```python
g1.say("Hello!")                                   # Piper TTS on the robot speaker
g1.reply("Who are you?", speak=True)               # chat with history (g1.chat.reset())
g1.reply("What do you see?", with_image=True)
g1.describe("What is on the table?")               # vision model on the current camera frame
g1.detect_objects(["cup", "banana"], show=True)    # [Detection(label, score, box, position (torso m), distance)]
g1.right_hand.grab_object("cup")                   # detect -> open -> approach -> close -> lift
g1.right_hand.grab_object("cup", hold_pose="stable hold")
g1.right_hand.grab_object("cup", dry_run=True)     # only detect and show the planned palm targets
g1.right_hand.give()                               # reach forward and open
g1.saved_poses.stable_hold()                       # any saved pose by name, as a method
g1.do("wave, then say hello in German")            # LLM plans actions, asks before executing
g1.listen(5)                                       # robot's own speech recognition
g1.light("blue")
g1.state()
g1.stop()                                          # stop walking / navigation
```

## Hands (`g1.left_hand`, `g1.right_hand`)

```python
h = g1.right_hand
h.open(); h.close(); h.grip(40)                    # 0 open ... 100 closed
h.pose(index=0.3)                                  # by finger name (Dex3: rad, Inspire: 0..1000, 1000 = open)
h.state(); h.positions(); h.tactile()              # Dex3: 9 pressure pads; Inspire: force per finger
h.release(persistent=True); h.hold()               # Dex3 only: limp fingers
h.stream(60)                                       # Dex3: one non-blocking grip command (own loops)
h.move_ik(0.30, -0.20, 0.10)                       # palm to a point (torso frame, x fwd, y LEFT, z up)
h.move_by(dz=0.05); h.position()
```

## Arms

```python
g1.right_arm.move_ik(0.30, -0.20, 0.10)            # iterated IK steps, raises if out of reach
g1.right_arm.move_by(dx=0.05)
g1.right_arm.joints(); g1.right_arm.move_joints(elbow=0.9)
g1.arms.engage(); g1.arms.release()                # take over / give back arm control
g1.arms.clap(); g1.arms.wave(); g1.arms.action("heart"); g1.arms.actions()
g1.saved_poses.names(); g1.saved_poses.save("my pose"); g1.saved_poses.go("my pose", side="right")
```

Saved poses come from `../WBC/saved_ik_pose_cli_v3_poses.json` (for example `stable hold`) and
`~/.config/ef_unitree_lib/poses.json` (`save()`). Arm poses move only the arm joints.

## Walking

```python
g1.loco.stand(); g1.loco.walk(0.3, 0, 0, duration_s=2); g1.loco.forward(0.5); g1.loco.turn(90)
g1.loco.stop(); g1.loco.mode(); g1.loco.damp()     # damp only when supported!
```

## Sensors (`.data()` and `.show()`)

```python
f = g1.sensors.rgbd.data()      # RGBDFrame: .rgb (BGR), .depth (m), .K, .pixel_to_torso(u, v), .point_cloud()
f.show(); f.save("frame.jpg"); g1.sensors.rgbd.live(30)
s = g1.sensors.lidar.data()     # LidarScan: .points (N x 3, LiDAR frame), .nearest(), .crop(), .save("x.pcd")
s.show(); s.show(view="3d"); g1.sensors.lidar.map()   # SLAM cloud in the map frame
g1.sensors.imu.data(); g1.sensors.imu.rpy_deg()
g1.sensors.joints.data(); g1.sensors.joints.full(); g1.sensors.joints.show()
g1.sensors.battery.data(); g1.sensors.odom.data(); g1.sensors.mic.data(5); g1.sensors.all()
```

In Jupyter, `show()` draws inline. On a desktop it opens a window. Headless, it saves a PNG and prints the path.

## SLAM & navigation

```python
g1.services.enable("unitree_slam")
g1.slam.start_mapping(); ...; g1.slam.stop_mapping()   # saves on the robot + local PCD in ~/ef_maps
g1.slam.relocate()                                       # localise in the saved map
g1.slam.pose(); g1.slam.status(); g1.slam.show()
g1.slam.save_point("kitchen"); g1.slam.points(); g1.slam.goto_point("kitchen")
g1.slam.goto(2.0, 0.5)               # A* on the map (floor plane fitted: tilted maps ok), short steps, re-plans
g1.slam.goto(2.0, 0.5, plan=False)   # one target for the robot's own planner
g1.slam.plan(2.0, 0.5)               # path only, no motion
g1.slam.nav_params["clearance"] = 0.28
g1.slam.stop()
```

## Without a robot

```python
from ef_unitree_lib import LLM, plan_path
LLM("ollama:gemma3:1b").reply("Hi")
LLM("ollama:qwen2.5vl:7b", kind="vision").ask("What is this?", image=open("x.jpg", "rb").read())
```

## Notes

* Everything raw is still there: `g1.robot` is the `sdk_wrapper.G1`.
* Camera pose and intrinsics are the nominal values used by the grasp pipeline
  (`g1.sensors.rgbd.extrinsic` to change). `grab_object` is an open-loop grasp:
  it refuses targets more than ~0.55 m from the shoulder before moving. The dashboard's
  `/sort` pipeline (table-aware, closed-loop) is more accurate.
* YOLO-World runs on the CPU here: the first detection takes ~25 s (model load), and a
  new keyword list takes ~9 s (class re-encoding).
* Only one DDS participant config per process: don't create a second `G1` with another iface.
