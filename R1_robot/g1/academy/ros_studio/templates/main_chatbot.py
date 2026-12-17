"""OpenAI Responses chatbot. ROS ports are the only robot-control boundary.

Copied into the component workspace once; subsequent edits belong to its Codex session.
Imports have no network or hardware side effects. The HTTP transport uses the standard library.
"""
import collections
import json
import math
import os
from pathlib import Path
import queue
import struct
import threading
import time
import urllib.error
import urllib.request


def validate_arguments(schema, args):
    if not isinstance(args, dict) or set(args) != set(schema['required']):
        raise ValueError('Tool arguments must match the declared fields exactly')
    for key, spec in schema['properties'].items():
        value = args[key]
        kind = spec['type']
        if kind == 'number':
            if type(value) not in (float, int) or not math.isfinite(value):
                raise ValueError(key + ' must be a finite number')
            if value < spec.get('minimum', -math.inf) or value > spec.get('maximum', math.inf):
                raise ValueError(key + ' is outside the tool bounds')
        elif kind == 'boolean' and type(value) is not bool:
            raise ValueError(key + ' must be a boolean')
        elif kind == 'string':
            if not isinstance(value, str) or len(value) > spec.get('maxLength', 4096):
                raise ValueError(key + ' must be a bounded string')
        if 'enum' in spec and value not in spec['enum']:
            raise ValueError(key + ' is not an allowed value')


class Component:
    def __init__(self, node, ports, contract_path=None, transport=None):
        self.node, self.ports = node, ports
        self.contract = json.loads(Path(contract_path or Path(__file__).with_name('contract.json')).read_text())
        self.port_specs = {p['id']: p for p in self.contract['ports']}
        self.schemas = {t['name']: t for t in self.contract['tools']}
        self.transport = transport or self._request
        self.pending = queue.Queue(maxsize=8)
        self.closed = threading.Event()
        self.lock = threading.RLock()
        self.observations = {}
        self.history = collections.deque()
        self.worker = None
        self.moving = False

    def setting(self, key):
        return self.node.get_parameter(key).value

    def start(self):
        env_name = self.setting('api_key_env')
        if self.transport == self._request and not os.environ.get(env_name):
            raise RuntimeError(f'Set {env_name} in the server environment; never store an API key in the graph')
        self.worker = threading.Thread(target=self._work, name='g1-chatbot', daemon=True)
        self.worker.start()
        self.node.get_logger().info('API chatbot ready; no request is sent until a chat message arrives')

    def __getattr__(self, name):
        if name.startswith('on_'):
            port = name[3:]
            if port in self.port_specs and self.port_specs[port]['role'] == 'subscriber':
                return lambda message: self._observe(port, message)
        raise AttributeError(name)

    def on_chat_input(self, message):
        text = message.data.strip()
        if self.closed.is_set() or not text:
            return
        if len(text) > 16000:
            self._emit('chat_output', 'Message rejected: maximum 16000 characters.')
            return
        try:
            self.pending.put_nowait(text)
        except queue.Full:
            self._emit('chat_output', 'Chat queue is full; wait for the current requests to finish.')

    def on_voice_control_mic_text(self, message):
        self._observe('voice_control_mic_text', message)
        if self.setting('voice_input_enabled'):
            self.on_chat_input(message)

    def _observe(self, port, message):
        with self.lock:
            self.observations[port] = (time.monotonic(), message)

    def _publish(self, port, fields):
        from rosidl_runtime_py.utilities import get_message
        from rosidl_runtime_py.set_message import set_message_fields
        pub = self.ports.get(port)
        if pub is None:
            raise RuntimeError(f'Port {port} is not connected')
        if pub.get_subscription_count() == 0:
            raise RuntimeError(f'No subscriber for {port}; start and implement the destination node')
        msg = get_message(self.port_specs[port]['type'])()
        set_message_fields(msg, fields)
        pub.publish(msg)
        return {'status': 'submitted', 'port': port, 'detail': 'Published; physical completion is not confirmed'}

    def _emit(self, port, text):
        # Diagnostic/chat output should not fail just because nobody is watching yet.
        from std_msgs.msg import String
        pub = self.ports.get(port)
        if pub:
            pub.publish(String(data=text))

    def _service(self, port, enabled=None):
        from rosidl_runtime_py.utilities import get_service
        client = self.ports.get(port)
        if client is None:
            raise RuntimeError(f'Service port {port} is not connected')
        timeout = float(self.setting('service_timeout_s'))
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Service {port} unavailable; no command was submitted')
        request = get_service(self.port_specs[port]['type']).Request()
        if enabled is not None:
            request.data = enabled
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel()
            raise RuntimeError(f'Service {port} timed out after submission; execution outcome is unknown, do not blindly retry')
        response = future.result()
        if response is None:
            raise RuntimeError(f'Service {port} returned no result')
        return {'status': 'completed' if response.success else 'failed', 'success': bool(response.success),
                'message': response.message, 'port': port}

    def _require_service(self, port, enabled=None):
        result = self._service(port, enabled)
        if not result['success']:
            raise RuntimeError(f"{port} failed: {result['message']}")
        return result

    def _read_state(self, source):
        mapping = {'camera': 'realsense_processing_rgb', 'depth': 'realsense_processing_depth',
                   'depth_scale': 'realsense_processing_depth_scale', 'lidar': 'lidar_processing_points',
                   'slam_pose': 'slam_operation_pose', 'odom': 'lococlient_odom', 'mode': 'mode_switching_state',
                   'service': 'service_toggling_state', 'palm': 'ik_ee_control_palm', 'mic_text': 'voice_control_mic_text'}
        with self.lock:
            observation = self.observations.get(mapping[source])
        if observation is None:
            return {'status': 'unavailable', 'source': source, 'detail': 'No message received'}
        received, msg = observation
        age = time.monotonic() - received
        if age > float(self.setting('max_observation_age_s')):
            return {'status': 'stale', 'source': source, 'age_s': round(age, 3)}
        if source in ('camera', 'depth'):
            value = {'format': msg.format, 'bytes': len(msg.data), 'frame_id': msg.header.frame_id,
                     'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
                     'detail': 'Image metadata only; pixels have not been supplied to the model'}
        elif source == 'lidar':
            value = self._cloud_summary(msg)
        elif hasattr(msg, 'data'):
            value = msg.data[:4000] if isinstance(msg.data, str) else msg.data
        else:
            from rosidl_runtime_py.convert import message_to_ordereddict
            value = message_to_ordereddict(msg)
        return {'status': 'observed', 'source': source, 'age_s': round(age, 3), 'value': value}

    @staticmethod
    def _cloud_summary(msg):
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields and fields[k].datatype in (7, 8) for k in ('x', 'y', 'z')):
            return {'error': 'Expected float32/float64 XYZ fields'}
        count = msg.width * msg.height
        if msg.point_step <= 0 or count == 0 or msg.row_step < msg.width * msg.point_step:
            return {'count': count, 'sampled': 0, 'nearest_range_m': None}
        raw = memoryview(msg.data)
        if any(fields[k].offset < 0 or fields[k].offset + (4 if fields[k].datatype == 7 else 8) > msg.point_step for k in ('x', 'y', 'z')):
            return {'error': 'Invalid point field layout'}
        if len(raw) < msg.row_step * msg.height:
            return {'error': 'Truncated point cloud data'}
        distances = []
        for i in range(0, count, max(1, math.ceil(count / 512))):
            base = (i // msg.width) * msg.row_step + (i % msg.width) * msg.point_step
            xyz = [struct.unpack_from(('>' if msg.is_bigendian else '<') + ('f' if fields[k].datatype == 7 else 'd'), raw, base + fields[k].offset)[0] for k in ('x', 'y', 'z')]
            if all(math.isfinite(v) for v in xyz):
                distances.append(math.sqrt(sum(v * v for v in xyz)))
        return {'frame_id': msg.header.frame_id, 'count': count, 'sampled': len(distances),
                'nearest_range_m': min(distances) if distances else None,
                'detail': 'Sparse sample summary, not a collision-avoidance guarantee'}

    def _move(self, args):
        # Stop onboard navigation before direct velocity ownership is acquired.
        self._require_service('slam_operation_pause_nav')
        deadline = time.monotonic() + args['duration_s']
        self.moving = True
        result = None
        try:
            while not self.closed.is_set() and time.monotonic() < deadline:
                result = self._publish('lococlient_cmd_vel', {'linear': {'x': float(args['vx']), 'y': float(args['vy'])}, 'angular': {'z': float(args['yaw_rate'])}})
                self.closed.wait(min(0.1, max(0, deadline - time.monotonic())))
        finally:
            self.moving = False
            try:
                self._publish('lococlient_cmd_vel', {'linear': {'x': 0.0, 'y': 0.0}, 'angular': {'z': 0.0}})
            except Exception as exc:
                self.node.get_logger().error('Final velocity stop could not be delivered: ' + str(exc))
        stopped = self._service('lococlient_stop')
        return {'status': 'interrupted' if self.closed.is_set() else 'submitted', 'velocity_stream': result, 'stop': stopped,
                'detail': 'Bounded velocity stream sent; traveled distance is not confirmed'}

    def execute_tool(self, name, arguments):
        if self.closed.is_set():
            return {'status': 'cancelled'}
        try:
            if name not in self.schemas:
                raise ValueError('Unknown tool: ' + name)
            validate_arguments(self.schemas[name]['parameters'], arguments)
            a = arguments
            if name == 'read_state':
                return self._read_state(a['source'])
            if name == 'set_headlight':
                return self._publish('headlight_control_color', {**{k: float(a[k]) for k in ('r', 'g', 'b')}, 'a': 1.0})
            if name == 'enable_headlight':
                return self._service('headlight_control_enabled', a['enabled'])
            if name == 'say':
                return self._publish('voice_control_say', {'data': a['text']})
            if name in ('start_mapping', 'stop_mapping', 'relocate'):
                return self._service('slam_operation_' + name)
            if name in ('pause_navigation', 'resume_navigation'):
                return self._service('slam_operation_' + ('pause_nav' if name == 'pause_navigation' else 'resume_nav'))
            if name == 'navigate':
                self._require_service('lococlient_stop')
                return self._publish('slam_operation_goal', {'x': float(a['x']), 'y': float(a['y']), 'theta': float(a['yaw'])})
            if name == 'move':
                return self._move(a)
            if name == 'stop':
                outcomes = {}
                try:
                    outcomes['zero_velocity'] = self._publish('lococlient_cmd_vel', {'linear': {'x': 0.0, 'y': 0.0}, 'angular': {'z': 0.0}})
                except Exception as exc:
                    outcomes['zero_velocity'] = {'status': 'error', 'error': str(exc)}
                for port in ('lococlient_stop', 'slam_operation_pause_nav'):
                    try:
                        outcomes[port] = self._service(port)
                    except Exception as exc:
                        outcomes[port] = {'status': 'error', 'error': str(exc)}
                return outcomes
            if name == 'set_mode':
                return self._publish('mode_switching_request', {'data': a['mode']})
            if name == 'set_robot_service':
                return self._service('service_toggling_set_enabled', a['enabled'])
            if name == 'toggle_robot_service':
                return self._service('service_toggling_toggle')
            if name == 'move_end_effector':
                return self._publish('ik_ee_control_increment', {'data': [float(a[k]) for k in ('dx', 'dy', 'dz', 'droll', 'dpitch', 'dyaw')]})
            raise ValueError('Tool dispatcher is missing: ' + name)
        except Exception as exc:
            return {'status': 'error', 'error': str(exc)}

    def _request(self, payload):
        key = os.environ.get(self.setting('api_key_env'))
        if not key:
            raise RuntimeError('OpenAI API key environment variable is not set')
        request = urllib.request.Request('https://api.openai.com/v1/responses',
            data=json.dumps(payload, allow_nan=False).encode(),
            headers={'Authorization': 'Bearer ' + key, 'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=float(self.setting('api_timeout_s'))) as response:
                raw = response.read(4_000_001)
        except urllib.error.HTTPError as exc:
            # Do not log credentials or request headers; no automatic retry after tools.
            raise RuntimeError(f'OpenAI HTTP {exc.code}; check the model, account access and API settings') from None
        if len(raw) > 4_000_000:
            raise RuntimeError('OpenAI response exceeded the local size limit')
        return json.loads(raw)

    def run_turn(self, text):
        turn = [{'role': 'user', 'content': text}]
        previous = [item for group in self.history for item in group]
        for _ in range(int(self.setting('max_tool_rounds'))):
            if self.closed.is_set():
                return 'Conversation interrupted.'
            response = self.transport({'model': self.setting('model'), 'instructions': self.setting('system_prompt'),
                'input': previous + turn, 'tools': list(self.schemas.values()), 'parallel_tool_calls': False,
                'store': False, 'include': ['reasoning.encrypted_content']})
            if response.get('status') != 'completed':
                raise RuntimeError('OpenAI response was not completed: ' + str(response.get('status')))
            output = response.get('output', [])
            turn.extend(output)  # Preserve reasoning items alongside function calls.
            calls = [item for item in output if item.get('type') == 'function_call']
            if not calls:
                reply = '\n'.join(part['text'] for item in output if item.get('type') == 'message'
                                  for part in item.get('content', []) if part.get('type') == 'output_text')
                self.history.append(turn)
                while len(self.history) > int(self.setting('history_turns')):
                    self.history.popleft()
                return reply or 'No text response returned.'
            for call in calls:
                try:
                    arguments = json.loads(call['arguments'])
                    result = self.execute_tool(call['name'], arguments)
                except (ValueError, KeyError, TypeError) as exc:
                    result = {'status': 'error', 'error': str(exc)}
                self._emit('tool_events', json.dumps({'tool': call.get('name'), 'call_id': call.get('call_id'), 'result': result}, allow_nan=False))
                turn.append({'type': 'function_call_output', 'call_id': call['call_id'], 'output': json.dumps(result, allow_nan=False)})
        return 'Tool-round limit reached. Review tool events before continuing; some commands may already have been submitted.'

    def _work(self):
        while not self.closed.is_set():
            try:
                text = self.pending.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                reply = self.run_turn(text)
                if not self.closed.is_set():
                    self._emit('chat_output', reply)
                    if self.setting('speak_replies'):
                        self._publish('voice_control_say', {'data': reply})
            except Exception as exc:
                self.node.get_logger().error('Chatbot turn failed: ' + str(exc))
                self._emit('chat_output', 'Chatbot error: ' + str(exc))
            finally:
                self.pending.task_done()

    def close(self):
        self.closed.set()
        if self.moving:
            try:
                self._publish('lococlient_cmd_vel', {'linear': {'x': 0.0, 'y': 0.0}, 'angular': {'z': 0.0}})
            except Exception as exc:
                self.node.get_logger().error('Shutdown stop could not be delivered: ' + str(exc))
        if self.worker:
            self.worker.join(timeout=float(self.setting('api_timeout_s')) + 2 * float(self.setting('service_timeout_s')) + 1)
