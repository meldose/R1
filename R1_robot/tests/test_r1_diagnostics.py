import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]

def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'scripts' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

check = load('r1_state_check')
joints = load('r1_joint_map')

class DiagnosticsTests(unittest.TestCase):
    def test_stream_statistics(self):
        result = check.summarize([(1.0, 4), (1.1, 4), (1.5, 6)])
        self.assertAlmostEqual(result['rate'], 4)
        self.assertAlmostEqual(result['max_gap'], .4)
        self.assertEqual(result['duplicate_ticks'], 1)

    def test_single_sample_has_no_rate(self):
        self.assertIsNone(check.summarize([(1.0, 7)])['rate'])

    def test_nonfinite_motor_and_imu(self):
        imu = SimpleNamespace(rpy=[0, math.nan, 0], gyroscope=[0]*3, accelerometer=[0]*3, quaternion=[1, 0, 0, 0])
        motor = SimpleNamespace(q=0, dq=0, ddq=0, tau_est=math.inf, vol=0)
        self.assertEqual(check.finite_fields(SimpleNamespace(imu_state=imu, motor_state=[motor])), ['IMU rpy', 'motor slot 0'])

    def test_invalid_earlier_sample_is_retained(self):
        imu = SimpleNamespace(rpy=[math.nan, 0, 0], gyroscope=[0]*3, accelerometer=[0]*3, quaternion=[1, 0, 0, 0])
        motor = SimpleNamespace(q=0, dq=0, ddq=0, tau_est=0, vol=0)
        samples = check.StateSamples()
        samples.receive(SimpleNamespace(tick=1, imu_state=imu, motor_state=[motor]))
        imu.rpy = [0, 0, 0]
        samples.receive(SimpleNamespace(tick=2, imu_state=imu, motor_state=[motor]))
        self.assertEqual(samples.invalid_fields, {'IMU rpy'})
        self.assertEqual(samples.latest.tick, 2)

    def test_vendor_model_slot_differences(self):
        a5, a7 = dict(joints.joint_map('A5')), dict(joints.joint_map('A7'))
        self.assertNotIn(20, a5)
        self.assertEqual(a7[20], 'left_wrist_pitch')
        self.assertEqual(a5[29], 'head_pitch')
        self.assertEqual(a7[30], 'head_yaw')

if __name__ == '__main__':
    unittest.main()
