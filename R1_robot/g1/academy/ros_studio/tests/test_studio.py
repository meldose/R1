import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from http.server import ThreadingHTTPServer
from unittest.mock import patch

from ros_studio.model import Workspace, sample, validate
from ros_studio.server import Application, make_handler
from ros_studio.processes import Processes


class GraphTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.w = Workspace(self.temp.name, initial_graph=sample())

    def tearDown(self):
        self.temp.cleanup()

    def test_serialized_wiring_and_parameter_contract(self):
        g = self.w.read()
        g['blocks'][0]['parameters']['period']['value'] = 0.2
        self.w.save(g)
        contract = json.loads((self.w.component_dir('talker') / 'contract.json').read_text())
        self.assertEqual(contract['ports'][0]['channel']['name'], '/chatter')
        self.assertEqual(contract['parameters']['period']['value'], 0.2)
        self.assertEqual(contract['revision'], 1)
        with self.assertRaisesRegex(ValueError, 'changed elsewhere'):
            self.w.save(g)

    def test_incompatible_connections(self):
        g = sample()
        g['blocks'][1]['type'] = 'std_msgs/msg/Int32'
        with self.assertRaisesRegex(ValueError, 'type mismatch'):
            validate(g)
        g = sample()
        g['edges'].append({'id': 'extra', 'node': 'talker', 'port': 'out', 'channel': 'chatter'})
        with self.assertRaisesRegex(ValueError, 'Each port'):
            validate(g)

    def test_service_contract_and_single_server(self):
        g = sample()
        for b in g['blocks']:
            if b['kind'] == 'topic':
                b.update(kind='service', type='std_srvs/srv/Trigger')
            else:
                b['ports'][0].update(type='std_srvs/srv/Trigger', role='server')
        with self.assertRaisesRegex(ValueError, 'one server'):
            validate(g)
        g['blocks'][2]['ports'][0]['role'] = 'client'
        self.w.save(g)
        self.assertEqual(json.loads((self.w.component_dir('listener') / 'contract.json').read_text())['ports'][0]['channel']['kind'], 'service')

    def test_parameter_validation_and_path_escape(self):
        g = sample()
        g['blocks'][0]['parameters']['period']['value'] = -1
        with self.assertRaisesRegex(ValueError, 'minimum'):
            validate(g)
        for name in ('../oops', 'a-b', 'class'):
            with self.assertRaises(ValueError):
                self.w.dependency(name, 'x = 1')
        with self.assertRaises(SyntaxError):
            self.w.dependency('bad', 'def')
        with self.assertRaises(ValueError):
            self.w.component_dir('../outside')

    def test_dependencies_no_execution_and_custom_code_preserved(self):
        self.w.dependency('shared', "raise RuntimeError('must not execute')")
        self.assertEqual(self.w.dependencies()[0]['name'], 'shared')
        impl = self.w.component_dir('talker') / 'implementation.py'
        impl.write_text('# custom implementation\n')
        self.w.sync()
        self.assertEqual(impl.read_text(), '# custom implementation\n')
        self.w.dependency('shared')
        self.assertEqual(self.w.dependencies(), [])

    def test_export_is_installable_and_contains_contracts(self):
        self.w.dependency('shared', 'ANSWER = 42\n')
        target = Path(self.w.export())
        proc = subprocess.run([sys.executable, 'setup.py', 'build', '--build-base', str(target / 'build')], cwd=target, capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        package = target / 'build/lib/robot_system'
        self.assertTrue((package / 'components/talker/contract.json').exists())
        self.assertTrue((package / 'components/listener/implementation.py').exists())
        self.assertTrue((package / 'dependencies/shared.py').exists())
        compile((target / 'launch/system.launch.py').read_text(), 'launch', 'exec')


class ProcessTests(unittest.TestCase):
    def test_start_stop_failure_and_bounded_log(self):
        p = Processes()
        try:
            p.start('test', [sys.executable, '-u', '-c', "import time; print('ready'); time.sleep(20)"])
            for _ in range(50):
                if p.status('test')['lines']:
                    break
                time.sleep(.02)
            self.assertIn('ready', p.status('test')['lines'])
            pid = p.status('test')['pid']
            p.start('test', [sys.executable, '-c', 'pass'])
            self.assertEqual(p.status('test')['pid'], pid)
            self.assertEqual(p.stop('test')['state'], 'stopped')
            p.start('failure', [sys.executable, '-c', 'raise RuntimeError("bad")'])
            for _ in range(50):
                if p.status('failure')['state'] != 'running':
                    break
                time.sleep(.02)
            self.assertEqual(p.status('failure')['state'], 'failed')
        finally:
            p.close()


class HTTPTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.app = Application(self.temp.name, initial_graph=sample())
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(self.app))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.server.server_port}'

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.app.close()
        self.temp.cleanup()

    def test_html_and_api_authorization(self):
        with urllib.request.urlopen(self.base) as r:
            self.assertIn(self.app.token, r.read().decode())
            self.assertIn("frame-ancestors 'none'", r.headers['Content-Security-Policy'])
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(self.base + '/api/state')
        req = urllib.request.Request(self.base + '/api/state', headers={'X-Studio-Token': self.app.token})
        with urllib.request.urlopen(req) as r:
            self.assertEqual(json.load(r)['graph']['version'], 1)
        req.add_header('Origin', 'https://evil.example')
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(req)

    def test_save_and_run_route_rejects_channels(self):
        with self.assertRaisesRegex(ValueError, 'Only nodes'):
            self.app.api('POST', '/api/run', {'component': 'chatter', 'action': 'start'}, {})
        g = self.app.workspace.read()
        self.assertEqual(self.app.api('POST', '/api/graph', g, {})['revision'], 1)
        self.assertEqual(self.app.api('POST', '/api/run', {'action': 'stop'}, {})['talker']['state'], 'stopped')


class CodexTests(unittest.TestCase):
    def test_history_falls_back_and_paginates(self):
        with tempfile.TemporaryDirectory() as root:
            app = Application(root, initial_graph=sample())
            app.sessions['talker'] = {'thread_id': 'test-thread'}
            items = [{'id': str(i), 'type': 'agentMessage', 'text': str(i)} for i in range(60)]
            def rpc(method, params):
                if method == 'thread/items/list':
                    raise RuntimeError('thread/items/list is not supported yet')
                self.assertEqual(method, 'thread/read')
                return {'thread': {'turns': [{'items': items}]}}
            with patch.object(app.codex, 'rpc', side_effect=rpc):
                first = app.api('GET', '/api/chat/history', {}, {'component': ['talker']})
                second = app.api('GET', '/api/chat/history', {}, {'component': ['talker'], 'cursor': [first['nextCursor']]})
            self.assertEqual(first['data'][0]['id'], '59')
            self.assertEqual(len(first['data']), 50)
            self.assertEqual(len(second['data']), 10)
            self.assertIsNone(second['nextCursor'])
            app.close()

    def test_link_requires_component_working_directory(self):
        with tempfile.TemporaryDirectory() as root:
            app = Application(root, initial_graph=sample())
            with patch.object(app.codex, 'rpc', return_value={'thread': {'cwd': '/tmp'}}):
                with self.assertRaisesRegex(ValueError, 'working directory'):
                    app.api('POST', '/api/session/link', {'component': 'talker', 'thread_id': 'test'}, {})
            app.close()


class DefaultDesignTests(unittest.TestCase):
    def test_default_nodes_dependencies_and_bound_interfaces(self):
        import ast
        from ros_studio.presets import SDK_SOURCE
        expected = {'headlight_control', 'voice_control', 'realsense_processing',
                    'lidar_processing', 'slam_operation', 'lococlient',
                    'mode_switching', 'service_toggling', 'ik_ee_control', 'main_chatbot'}
        with tempfile.TemporaryDirectory() as root:
            workspace = Workspace(root)
            graph = validate(workspace.read())
            nodes = [b for b in graph['blocks'] if b['kind'] == 'node']
            self.assertEqual({b['id'] for b in nodes}, expected)
            self.assertEqual((Path(root) / 'dependencies/sdk_wrapper.py').read_bytes(), SDK_SOURCE.read_bytes())
            sdk = ast.parse(SDK_SOURCE.read_text())
            g1 = next(n for n in sdk.body if isinstance(n, ast.ClassDef) and n.name == 'G1')
            methods = {n.name for n in g1.body if isinstance(n, ast.FunctionDef)}
            for b in nodes:
                self.assertTrue(set(b['sdk_methods']).issubset(methods))
                folder = workspace.component_dir(b['id'])
                contract = json.loads((folder / 'contract.json').read_text())
                self.assertTrue(all(p['channel'] for p in contract['ports']))
                self.assertIn(b['implementation_notes'], (folder / 'AGENTS.md').read_text())
                if b.get('design_scaffold'):
                    self.assertIn('raise NotImplementedError', (folder / 'implementation.py').read_text())
                else:
                    self.assertTrue((folder / 'tools.json').is_file())
                    self.assertIn('def run_turn', (folder / 'implementation.py').read_text())
            self.assertEqual(len(graph['edges']), sum(len(n['ports']) for n in nodes))

    def test_reopen_preserves_saved_design_and_dependency_edits(self):
        with tempfile.TemporaryDirectory() as root:
            workspace = Workspace(root)
            graph = workspace.read()
            graph['name'] = 'my_g1'
            workspace.save(graph)
            module = Path(root) / 'dependencies/sdk_wrapper.py'
            module.write_text('# locally customized copy\n')
            reopened = Workspace(root)
            self.assertEqual(reopened.read()['name'], 'my_g1')
            self.assertEqual(module.read_text(), '# locally customized copy\n')

    def test_default_export_includes_sdk_and_ten_nodes(self):
        with tempfile.TemporaryDirectory() as root:
            workspace = Workspace(root)
            target = Path(workspace.export())
            self.assertTrue((target / 'g1_control_system/dependencies/sdk_wrapper.py').is_file())
            launch = (target / 'launch/system.launch.py').read_text()
            self.assertEqual(launch.count('Node(package='), 10)
            compile(launch, 'launch', 'exec')


if __name__ == '__main__':
    unittest.main()
