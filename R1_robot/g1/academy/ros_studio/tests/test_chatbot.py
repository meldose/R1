"""Offline tests: fake API transport and ROS boundaries; never command real hardware."""
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from ros_studio.chatbot_design import add_chatbot
from ros_studio.model import Workspace, validate
from ros_studio.templates.main_chatbot import Component, validate_arguments


class ChatbotTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.workspace = Workspace(self.temp.name)
        self.path = self.workspace.component_dir('main_chatbot') / 'contract.json'
        self.contract = json.loads(self.path.read_text())
        values = {k: v['value'] for k, v in self.contract['parameters'].items()}
        self.node = Mock()
        self.node.get_parameter.side_effect = lambda k: SimpleNamespace(value=values[k])
        self.transport = Mock()
        self.component = Component(self.node, {}, self.path, transport=self.transport)
        self.component._emit = Mock()
        self.component._publish = Mock(return_value={'status': 'submitted'})
        self.component._service = Mock(return_value={'status': 'completed', 'success': True, 'message': 'ok'})

    def tearDown(self):
        self.component.close()
        self.temp.cleanup()

    def test_connects_every_node_and_is_idempotent(self):
        graph = self.workspace.read()
        main_edges = [e for e in graph['edges'] if e['node'] == 'main_chatbot']
        for b in graph['blocks']:
            if b['kind'] == 'node' and b['id'] != 'main_chatbot':
                for p in b['ports']:
                    edge = next(e for e in graph['edges'] if e['node'] == b['id'] and e['port'] == p['id'])
                    self.assertTrue(any(e['channel'] == edge['channel'] for e in main_edges))
        self.assertEqual(add_chatbot(graph), graph)
        validate(graph)
        self.assertNotIn('sdk_wrapper.G1', (self.path.parent / 'implementation.py').read_text())

    def test_schema_rejects_injection_nonfinite_and_out_of_bounds(self):
        for name, args in [('set_mode', {'mode': '__import__("os")'}), ('set_headlight', {'r': float('nan'), 'g': 0, 'b': 0}),
                           ('move', {'vx': 5, 'vy': 0, 'yaw_rate': 0, 'duration_s': 1}),
                           ('enable_headlight', {'enabled': 'true'}), ('stop', {'extra': True}), ('shell', {})]:
            self.assertEqual(self.component.execute_tool(name, args)['status'], 'error')
        self.component._publish.assert_not_called()
        self.component._service.assert_not_called()

    def test_tool_result_loop_preserves_reasoning_and_call_id(self):
        self.transport.side_effect = [
            {'status': 'completed', 'output': [
                {'type': 'reasoning', 'id': 'reason1', 'encrypted_content': 'opaque', 'summary': []},
                {'type': 'function_call', 'id': 'item1', 'call_id': 'call1', 'name': 'enable_headlight', 'arguments': '{"enabled": true}'}]},
            {'status': 'completed', 'output': [{'type': 'message', 'role': 'assistant', 'content': [{'type': 'output_text', 'text': 'The headlight service confirmed success.'}]}]},
        ]
        result = self.component.run_turn('Turn on the headlight')
        self.assertIn('confirmed', result)
        self.component._service.assert_called_once_with('headlight_control_enabled', True)
        payload = self.transport.call_args_list[1].args[0]
        self.assertFalse(payload['parallel_tool_calls'])
        self.assertFalse(payload['store'])
        self.assertTrue(any(i.get('type') == 'reasoning' for i in payload['input']))
        outputs = [i for i in payload['input'] if i.get('type') == 'function_call_output']
        self.assertEqual(outputs[0]['call_id'], 'call1')
        self.assertTrue(json.loads(outputs[0]['output'])['success'])
        self.assertEqual(len(self.component.history), 1)

    def test_invalid_model_arguments_return_error_without_execution(self):
        self.transport.side_effect = [
            {'status': 'completed', 'output': [{'type': 'function_call', 'call_id': 'bad', 'name': 'say', 'arguments': 'not-json'}]},
            {'status': 'completed', 'output': [{'type': 'message', 'content': [{'type': 'output_text', 'text': 'No command sent.'}]}]},
        ]
        self.assertEqual(self.component.run_turn('test'), 'No command sent.')
        self.component._publish.assert_not_called()
        output = self.transport.call_args_list[1].args[0]['input'][-1]
        self.assertEqual(json.loads(output['output'])['status'], 'error')

    def test_topic_publication_does_not_claim_completion(self):
        result = self.component.execute_tool('move_end_effector', dict(dx=.01, dy=0, dz=0, droll=0, dpitch=0, dyaw=0))
        self.assertEqual(result['status'], 'submitted')
        self.component._publish.assert_called_once_with('ik_ee_control_increment', {'data': [.01, 0., 0., 0., 0., 0.]})

    def test_base_ownership_and_stop_fallback(self):
        self.component._service.return_value = {'status': 'failed', 'success': False, 'message': 'pause failed'}
        result = self.component.execute_tool('move', dict(vx=.1, vy=0, yaw_rate=0, duration_s=.05))
        self.assertEqual(result['status'], 'error')
        self.component._publish.assert_not_called()
        self.component._service.side_effect = RuntimeError('unavailable')
        result = self.component.execute_tool('stop', {})
        self.assertEqual(result['zero_velocity']['status'], 'submitted')
        self.assertEqual(result['slam_operation_pause_nav']['status'], 'error')
        self.assertEqual(result['lococlient_stop']['status'], 'error')

    def test_stale_observations_not_returned_as_current(self):
        self.assertEqual(self.component.execute_tool('read_state', {'source': 'mode'})['status'], 'unavailable')
        self.component.observations['mode_switching_state'] = (time.monotonic() - 100, SimpleNamespace(data='walk'))
        self.assertEqual(self.component.execute_tool('read_state', {'source': 'mode'})['status'], 'stale')
        self.component._observe('mode_switching_state', SimpleNamespace(data='damp'))
        self.assertEqual(self.component.execute_tool('read_state', {'source': 'mode'})['value'], 'damp')

    def test_microphone_does_not_auto_execute_by_default(self):
        self.component.on_voice_control_mic_text(SimpleNamespace(data='walk forward'))
        self.assertTrue(self.component.pending.empty())
        self.assertIn('voice_control_mic_text', self.component.observations)

    def test_no_automatic_retries_on_api_failure(self):
        self.transport.side_effect = RuntimeError('HTTP failure')
        with self.assertRaisesRegex(RuntimeError, 'HTTP failure'):
            self.component.run_turn('Hello')
        self.assertEqual(self.transport.call_count, 1)
        self.component._publish.assert_not_called()
