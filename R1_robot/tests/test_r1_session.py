import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('r1_test_session', Path(__file__).resolve().parents[1] / 'scripts/r1_test_session.py')
session = importlib.util.module_from_spec(spec)
spec.loader.exec_module(session)

class SessionTests(unittest.TestCase):
    def test_round_trip_and_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'session.jsonl'
            session.append_result(path, 'camera', 'pass', 'frame received', 'A5', 'eth0')
            session.append_result(path, 'camera', 'fail', 'stream stopped', 'A5', 'eth0')
            records = session.read_results(path)
            self.assertEqual(records[0]['note'], 'frame received')
            self.assertEqual(session.summary(records)['camera']['pass'], 1)
            self.assertEqual(session.summary(records)['camera']['fail'], 1)

    def test_bad_record_reports_line(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.jsonl'
            path.write_text('{bad json}\n')
            with self.assertRaisesRegex(ValueError, 'line 1'):
                session.read_results(path)

if __name__ == '__main__':
    unittest.main()
