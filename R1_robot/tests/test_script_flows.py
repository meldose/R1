import contextlib
import importlib.util
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch
import wave

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


check = load('r1_state_check')
preflight = load('r1_preflight')
audio = load('audio_test')
logs = load('r1_log_summary')
tool = load('r1_tool')


class ScriptFlowTests(unittest.TestCase):
    def test_log_error_identifies_line_and_field(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'state.csv'
            path.write_text('slot,name,q_rad,dq_rad_s\n0,joint,0,1\n1,joint,nan,0\n')
            with self.assertRaisesRegex(ValueError, 'line 3, field q_rad'):
                logs.summarize(path)

    def test_audio_success_failure_and_existing_file(self):
        class FakeAudio:
            def __init__(self, fail=False):
                self.fail = fail

            def rec(self, *args, **kwargs):
                if self.fail:
                    raise RuntimeError('device failed')
                return SimpleNamespace(tobytes=lambda: b'\x00\x00' * 8)

            def wait(self):
                pass

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'capture.wav'
            with self.assertRaises(RuntimeError):
                audio.record_audio(path, 1, 8, None, FakeAudio(fail=True))
            self.assertEqual(list(Path(directory).iterdir()), [])
            audio.record_audio(path, 1, 8, None, FakeAudio())
            with wave.open(str(path), 'rb') as recording:
                self.assertEqual(recording.getnframes(), 8)
            original = path.read_bytes()
            with self.assertRaises(FileExistsError):
                audio.record_audio(path, 1, 8, None, FakeAudio())
            self.assertEqual(path.read_bytes(), original)
            self.assertEqual(list(Path(directory).iterdir()), [path])

    def test_state_json_reports_earlier_invalid_sample_and_closes(self):
        imu = SimpleNamespace(rpy=[math.nan, 0, 0], gyroscope=[0]*3, accelerometer=[0]*3,
                              quaternion=[1, 0, 0, 0], temperature=20)
        motor = SimpleNamespace(q=0., dq=0., ddq=0., tau_est=0., vol=1., temperature=[20, 20], mode=0, motorstate=0)
        msg = SimpleNamespace(tick=1, imu_state=imu, motor_state=[motor], mode_machine=0, mode_pr=0, version=[1])
        class Subscriber:
            closed = False
            def __init__(self, *args):
                pass
            def Init(self, callback, size):
                callback(msg)
                imu.rpy = [0, 0, 0]
                callback(msg)
            def Close(self):
                Subscriber.closed = True
        channel = ModuleType('unitree_sdk2py.core.channel')
        channel.ChannelFactoryInitialize = lambda *args: None
        channel.ChannelSubscriber = Subscriber
        dds = ModuleType('unitree_sdk2py.idl.unitree_hg.msg.dds_')
        dds.LowState_ = object
        modules = {'unitree_sdk2py.core.channel': channel, 'unitree_sdk2py.idl.unitree_hg.msg.dds_': dds}
        output = io.StringIO()
        with patch.dict(sys.modules, modules), patch.object(sys, 'argv', ['check', '--interface', 'test', '--seconds', '1', '--json']), \
             patch.object(check.socket, 'if_nameindex', return_value=[(1, 'test')]), patch.object(check.time, 'sleep'), \
             contextlib.redirect_stdout(output):
            self.assertEqual(check.main(), 1)
        self.assertTrue(Subscriber.closed)
        self.assertEqual(json.loads(output.getvalue())['invalid_fields'], ['IMU rpy'])

    def test_preflight_json_preserves_child_errors(self):
        response = SimpleNamespace(returncode=1, stdout='', stderr='No state messages received.\n')
        output = io.StringIO()
        with patch.object(sys, 'argv', ['preflight', '--interface', 'test', '--json']), \
             patch.object(preflight.subprocess, 'run', return_value=response), contextlib.redirect_stdout(output):
            self.assertEqual(preflight.main(), 1)
        result = json.loads(output.getvalue())
        self.assertEqual(result['failed'], 1)
        self.assertEqual(result['runs'][0]['error'], 'No state messages received.')

    def test_preflight_times_out_stuck_child(self):
        output = io.StringIO()
        with patch.object(sys, 'argv', ['preflight', '--interface', 'test', '--seconds', '2', '--json']), \
             patch.object(preflight.subprocess, 'run', side_effect=preflight.subprocess.TimeoutExpired('check', 32)) as run, \
             contextlib.redirect_stdout(output):
            self.assertEqual(preflight.main(), 1)
        self.assertEqual(run.call_args.kwargs['timeout'], 32)
        self.assertIn('timed out', json.loads(output.getvalue())['runs'][0]['error'])

    def test_move_failure_still_requests_stop(self):
        calls = []
        class Client:
            def SetTimeout(self, timeout):
                pass
            def Init(self):
                pass
            def SetVelocity(self, *args):
                calls.append(args)
                return 1 if len(calls) == 1 else 0
        channel = ModuleType('unitree_sdk2py.core.channel')
        channel.ChannelFactoryInitialize = lambda *args: None
        loco = ModuleType('unitree_sdk2py.r1.loco.r1_loco_client')
        loco.LocoClient = Client
        modules = {'unitree_sdk2py.core.channel': channel, 'unitree_sdk2py.r1.loco.r1_loco_client': loco}
        with patch.dict(sys.modules, modules), patch.object(sys, 'argv',
             ['tool', '--interface', 'test', 'move', '--vx', '0.1']), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(tool.main(), 1)
        self.assertEqual(calls, [(0.1, 0, 0, 1), (0, 0, 0, 1.0)])

    def test_state_without_messages_closes_subscriber(self):
        class Subscriber:
            closed = False
            def __init__(self, *args):
                pass
            def Init(self, callback, size):
                pass
            def Close(self):
                Subscriber.closed = True
        channel = ModuleType('unitree_sdk2py.core.channel')
        channel.ChannelFactoryInitialize = lambda *args: None
        channel.ChannelSubscriber = Subscriber
        dds = ModuleType('unitree_sdk2py.idl.unitree_hg.msg.dds_')
        dds.LowState_ = object
        modules = {'unitree_sdk2py.core.channel': channel, 'unitree_sdk2py.idl.unitree_hg.msg.dds_': dds}
        with patch.dict(sys.modules, modules), patch.object(sys, 'argv', ['check', '--interface', 'test']), \
             patch.object(check.socket, 'if_nameindex', return_value=[(1, 'test')]), patch.object(check.time, 'sleep'), \
             contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(check.main(), 1)
        self.assertTrue(Subscriber.closed)


if __name__ == '__main__':
    unittest.main()
