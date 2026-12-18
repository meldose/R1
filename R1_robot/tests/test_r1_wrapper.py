import time
import unittest
import sys
from types import ModuleType
from types import SimpleNamespace
from unittest.mock import patch

from r1_sdk_wrapper import R1, joint_map


class WrapperTests(unittest.TestCase):
    def test_failed_connection_closes_partial_subscriber(self):
        class Subscriber:
            closed = False
            def __init__(self, *args):
                pass
            def Init(self, callback, size):
                callback(object())
                raise RuntimeError('init failed')
            def Close(self):
                Subscriber.closed = True
        channel = ModuleType('unitree_sdk2py.core.channel')
        channel.ChannelFactoryInitialize = lambda *args: None
        channel.ChannelSubscriber = Subscriber
        dds = ModuleType('unitree_sdk2py.idl.unitree_hg.msg.dds_')
        dds.LowState_ = object
        modules = {'unitree_sdk2py.core.channel': channel, 'unitree_sdk2py.idl.unitree_hg.msg.dds_': dds}
        robot = R1(interface='test')
        with patch.dict(sys.modules, modules), self.assertRaisesRegex(RuntimeError, 'init failed'):
            robot.connect()
        self.assertTrue(Subscriber.closed)
        self.assertIsNone(robot._subscriber)
        self.assertIsNone(robot._sample)

    def test_close_clears_state_even_if_subscriber_close_fails(self):
        robot = R1(interface='test')
        robot._subscriber = SimpleNamespace(Close=lambda: (_ for _ in ()).throw(RuntimeError('close failed')))
        robot._sample = (object(), time.monotonic())
        with self.assertRaisesRegex(RuntimeError, 'close failed'):
            robot.close()
        self.assertIsNone(robot._subscriber)
        self.assertIsNone(robot._sample)

    def test_variant_maps(self):
        self.assertEqual(len(joint_map('A5')), 12)
        self.assertEqual(len(joint_map('A7')), 16)
        self.assertEqual(len(joint_map('A5', full_body=True)), 26)
        with self.assertRaises(ValueError):
            joint_map('A7', full_body=True)
        self.assertEqual(joint_map('A7')['right_wrist_yaw'], 28)
        self.assertNotIn('right_wrist_yaw', joint_map('A5'))
        with self.assertRaises(ValueError):
            joint_map('unknown')

    def test_fresh_state_and_timeout(self):
        robot = R1(model='A5')
        robot._subscriber = object()
        motors = [SimpleNamespace(q=i, dq=0, tau_est=0) for i in range(31)]
        imu = SimpleNamespace(rpy=[1, 2, 3], gyroscope=[0]*3, accelerometer=[0]*3)
        robot._on_state(SimpleNamespace(motor_state=motors, imu_state=imu, tick=42, mode_machine=1))
        state = robot.get_lowstate(timeout=0)
        self.assertEqual(state['joints']['left_elbow']['q'], 18)
        self.assertEqual(state['tick'], 42)
        robot._sample = (robot._sample[0], time.monotonic() - 10)
        with self.assertRaises(TimeoutError):
            robot.joint_state(timeout=0)

    def test_move_stops_even_when_request_fails(self):
        calls = []
        class Client:
            def SetVelocity(self, *args):
                calls.append(args)
                if len(calls) == 1:
                    raise RuntimeError('failure')
                return 0
        robot = R1()
        robot._subscriber = object()
        robot._loco = Client()
        with self.assertRaisesRegex(RuntimeError, 'failure'):
            robot.loco_move(0.1, 0, 0)
        self.assertEqual(calls[-1], (0.0, 0.0, 0.0, 1.0))
        with self.assertRaises(ValueError):
            robot.loco_move(float('nan'), 0, 0)

    def test_binocular_stream_dimensions_and_release(self):
        class Capture:
            released = False
            def isOpened(self): return True
            def read(self): return True, SimpleNamespace(shape=(480, 1280, 3))
            def release(self): self.released = True
        capture = Capture()
        with patch.dict(sys.modules, {'cv2': SimpleNamespace(VideoCapture=lambda _: capture)}):
            result = R1.stereo_side_by_side_test(0, frames=2)
        self.assertEqual(result['left_shape'], (480, 640, 3))
        self.assertEqual(result['right_shape'], (480, 640, 3))
        self.assertTrue(capture.released)

    def test_ik_reaches_model_pose(self):
        try:
            import mujoco
            import numpy as np
        except ImportError:
            self.skipTest('MuJoCo and NumPy are optional')
        from r1_sdk_wrapper import MODEL_PATH
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        for name, value in [('left_shoulder_pitch_joint', 0.3), ('left_elbow_joint', 0.5)]:
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            data.qpos[model.jnt_qposadr[joint]] = value
        mujoco.mj_forward(model, data)
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'left_wrist_roll_link')
        result = R1().arm_ik('left', np.copy(data.xpos[body]))
        self.assertTrue(result['converged'], result)
        self.assertLessEqual(result['error_m'], 0.005)
        with self.assertRaises(ValueError):
            R1(model='A7').arm_ik('left', [0, 0, 0])


if __name__ == '__main__':
    unittest.main()
