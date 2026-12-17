"""Versioned graph contract, validation, and workspace generation."""
import ast
import copy
import json
import keyword
import re
import shutil
import threading
from pathlib import Path

from .presets import SDK_SOURCE, component_brief, g1_system

IDENT = re.compile(r'^[a-zA-Z_][a-zA-Z0-9_]*$')
ROS_NAME = re.compile(r'^/(?:[a-zA-Z_][a-zA-Z0-9_]*)(?:/[a-zA-Z_][a-zA-Z0-9_]*)*$')
TYPES = {'bool': bool, 'int': int, 'float': (int, float), 'string': str}
ROLES = {'publisher', 'subscriber', 'client', 'server'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def identifier(value):
    return isinstance(value, str) and bool(IDENT.fullmatch(value)) and not keyword.iskeyword(value)


def validate(graph):
    require(isinstance(graph, dict) and graph.get('version') == 1, 'Expected graph version 1')
    require(identifier(graph.get('name')), 'Package name must be a Python identifier')
    require(graph['name'].islower(), 'Package name must be lowercase')
    require(isinstance(graph.get('edges'), list), 'Connections must be an array')
    blocks = graph.get('blocks', [])
    require(isinstance(blocks, list) and len(blocks) <= 500, 'Maximum 500 blocks')
    ids, nodes, names = {}, set(), set()
    for b in blocks:
        require(isinstance(b, dict) and identifier(b.get('id')), 'Invalid block id')
        require(b['id'] not in ids, 'Duplicate block id')
        require(b['id'] not in ('runtime_node', 'dependencies', '__init__', 'components'), 'Reserved component id')
        ids[b['id']] = b
        require(b.get('kind') in ('node', 'topic', 'service'), 'Invalid block kind')
        require(isinstance(b.get('x', 0), (int, float)) and isinstance(b.get('y', 0), (int, float)), 'Invalid position')
        if b['kind'] == 'node':
            require(identifier(b.get('name')), 'Node name must be an identifier')
            require(b['name'] not in nodes, 'Duplicate node name')
            nodes.add(b['name'])
            require(isinstance(b.get('ports'), list), 'Node ports must be an array')
            require(isinstance(b.get('parameters'), dict), 'Node parameters must be an object')
            ports = set()
            for p in b.get('ports', []):
                require(identifier(p.get('id')) and p['id'] not in ports, 'Port identifiers must be unique')
                ports.add(p['id'])
                require(p.get('role') in ROLES, 'Unknown port role')
                validate_type(p.get('type'), 'srv' if p['role'] in ('client', 'server') else 'msg')
            for key, p in b.get('parameters', {}).items():
                require(identifier(key), 'Invalid parameter name')
                require(p.get('type') in TYPES, 'Parameter type must be bool, int, float or string')
                val = p.get('value')
                require(isinstance(val, TYPES[p['type']]) and (p['type'] == 'bool' or not isinstance(val, bool)), f'Invalid value for {key}')
                if p['type'] in ('float', 'int'):
                    for limit in ('min', 'max'):
                        require(limit not in p or isinstance(p[limit], (float, int)), 'Parameter bound must be numeric')
                    require('min' not in p or val >= p['min'], f'{key} below minimum')
                    require('max' not in p or val <= p['max'], f'{key} above maximum')
                require('choices' not in p or val in p['choices'], f'{key} is not an allowed choice')
        else:
            require(isinstance(b.get('name'), str) and ROS_NAME.fullmatch(b['name']), 'Use an absolute ROS name, e.g. /camera/image')
            require((b['kind'], b['name']) not in names, 'Duplicate topic/service name')
            names.add((b['kind'], b['name']))
            validate_type(b.get('type'), 'msg' if b['kind'] == 'topic' else 'srv')
            if b['kind'] == 'topic':
                q = b.get('qos', {})
                require(q.get('reliability', 'reliable') in ('reliable', 'best_effort'), 'Invalid reliability')
                require(q.get('durability', 'volatile') in ('volatile', 'transient_local'), 'Invalid durability')
                require(type(q.get('depth', 10)) is int and 1 <= q.get('depth', 10) <= 10000, 'QoS depth must be 1–10000')
    used, servers, edge_ids = set(), set(), set()
    for e in graph.get('edges', []):
        require(identifier(e.get('id')) and e['id'] not in edge_ids, 'Invalid/duplicate connection id')
        edge_ids.add(e['id'])
        node, channel = ids.get(e.get('node')), ids.get(e.get('channel'))
        require(node and node['kind'] == 'node' and channel and channel['kind'] in ('topic', 'service'), 'Connection needs a node and topic/service')
        port = next((p for p in node.get('ports', []) if p['id'] == e.get('port')), None)
        require(port is not None, 'Unknown port')
        require(port['type'] == channel['type'], 'Connection type mismatch')
        require((port['role'] in ('client', 'server')) == (channel['kind'] == 'service'), 'Port/channel kind mismatch')
        key = (node['id'], port['id'])
        require(key not in used, 'Each port connects to one channel; fan out through the topic')
        used.add(key)
        if port['role'] == 'server':
            require(channel['id'] not in servers, 'A service can have only one server in this graph')
            servers.add(channel['id'])
    return graph


def validate_type(value, kind):
    require(isinstance(value, str) and re.fullmatch(r'[a-z][a-z0-9_]*/' + kind + r'/[A-Za-z][A-Za-z0-9_]*', value), f'Expected package/{kind}/Type')


def sample():
    return {'version': 1, 'name': 'robot_system', 'revision': 0, 'blocks': [
        {'id': 'talker', 'kind': 'node', 'name': 'talker', 'x': 100, 'y': 120,
         'parameters': {'period': {'type': 'float', 'value': 1.0, 'min': 0.05, 'description': 'Publish interval in seconds'}},
         'ports': [{'id': 'out', 'role': 'publisher', 'type': 'std_msgs/msg/String'}]},
        {'id': 'chatter', 'kind': 'topic', 'name': '/chatter', 'type': 'std_msgs/msg/String', 'x': 430, 'y': 180,
         'qos': {'depth': 10, 'reliability': 'reliable', 'durability': 'volatile'}},
        {'id': 'listener', 'kind': 'node', 'name': 'listener', 'x': 760, 'y': 120, 'parameters': {},
         'ports': [{'id': 'input', 'role': 'subscriber', 'type': 'std_msgs/msg/String'}]}],
        'edges': [{'id': 'e1', 'node': 'talker', 'port': 'out', 'channel': 'chatter'},
                  {'id': 'e2', 'node': 'listener', 'port': 'input', 'channel': 'chatter'}]}


CONTRACT_GUIDE = '''# Component development contract
Read contract.json and ../../system.json before EVERY turn; wiring can change while a session is open.
Implement only this component's implementation.py. Do not edit generated contract.json or system.json.
The studio owns those files. Propose interface changes to the user in the studio inspector.
Export class Component with __init__(self, node, ports) and optional close(self).
`node` is an rclpy Node with declared typed ROS parameters; use node.get_parameter(name).value.
`ports` maps connected publisher/client port IDs to rclpy publishers/clients.
Implement on_<port_id>(self, message) for each subscription and on_<port_id>(self, request, response)
for each service server (return the response). The runtime creates subscriptions/services from the contract.
Use exact ROS message/service types in contract.json. Topic fanout and QoS are handled by the runtime.
Use node.create_timer for periodic work; avoid blocking callbacks. The runtime uses a MultiThreadedExecutor
and a ReentrantCallbackGroup; protect shared state appropriately. Do not spin a second executor.
All tunable values belong in contract parameters (bool/int/float/string with optional min/max/choices).
No import-time side effects. Do not launch nodes or command hardware while implementing.
Additional modules are in ../../dependencies and on PYTHONPATH at runtime. Read dependencies.json for
available modules and their source paths. Dependencies are shared; do not change them without instruction.
Unconnected ports are absent from ports and do not get subscriptions/services. Handle them gracefully.
Read ../../runtime_node.py to understand the actual adapter. Preserve serializability and compatibility.
'''

STUB = '''"""Custom component. See contract.json and AGENTS.md before editing."""
class Component:
    def __init__(self, node, ports):
        self.node = node
        self.ports = ports

    def close(self):
        pass
'''


class Workspace:
    def __init__(self, root, initial_graph=None):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.path = self.root / 'system.json'
        if not self.path.exists():
            graph = copy.deepcopy(initial_graph) if initial_graph is not None else g1_system()
            validate(graph)
            if initial_graph is None:
                folder = self.root / 'dependencies'
                folder.mkdir(exist_ok=True)
                require(SDK_SOURCE.is_file(), f'Default SDK dependency missing: {SDK_SOURCE}')
                if not (folder / 'sdk_wrapper.py').exists():
                    shutil.copyfile(SDK_SOURCE, folder / 'sdk_wrapper.py')
            self.write_json(self.path, graph)
        validate(self.read())
        self.sync()

    @staticmethod
    def write_json(path, value):
        temp = path.with_suffix(path.suffix + '.tmp')
        temp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
        temp.replace(path)

    def read(self):
        with self.lock:
            return json.loads(self.path.read_text())

    def save(self, graph):
        with self.lock:
            validate(graph)
            current = self.read()
            require(graph.get('revision') == current['revision'], 'Graph changed elsewhere; reload before saving')
            graph = copy.deepcopy(graph)
            graph['revision'] += 1
            self.write_json(self.path, graph)
            self.sync()
            return graph

    def block(self, block_id):
        b = next((b for b in self.read()['blocks'] if b['id'] == block_id), None)
        require(b is not None, 'Component not found')
        return b

    def component_dir(self, block_id):
        require(self.block(block_id)['kind'] == 'node', 'Select a node')
        return self.root / 'components' / block_id

    def dependencies(self):
        folder = self.root / 'dependencies'
        folder.mkdir(exist_ok=True)
        return [{'name': p.stem, 'path': str(p), 'bytes': p.stat().st_size} for p in sorted(folder.glob('*.py')) if p.name != '__init__.py']

    def dependency(self, name, source=None):
        require(identifier(name), 'Module name must be a Python identifier')
        path = self.root / 'dependencies' / (name + '.py')
        if source is None:
            path.unlink(missing_ok=True)
        else:
            require(len(source) <= 2_000_000, 'Module exceeds 2 MB')
            ast.parse(source)
            path.write_text(source)
        self.sync()

    def sync(self):
        g = self.read()
        shutil.copyfile(Path(__file__).with_name('runtime_node.py'), self.root / 'runtime_node.py')
        self.write_json(self.root / 'dependencies.json', self.dependencies())
        channels = {b['id']: b for b in g['blocks'] if b['kind'] != 'node'}
        for b in g['blocks']:
            if b['kind'] != 'node':
                continue
            folder = self.root / 'components' / b['id']
            folder.mkdir(parents=True, exist_ok=True)
            contract = copy.deepcopy(b)
            contract['revision'] = g['revision']
            for p in contract['ports']:
                edge = next((e for e in g['edges'] if e['node'] == b['id'] and e['port'] == p['id']), None)
                p['channel'] = channels[edge['channel']] if edge else None
            self.write_json(folder / 'contract.json', contract)
            (folder / 'AGENTS.md').write_text(CONTRACT_GUIDE + component_brief(b))
            impl = folder / 'implementation.py'
            if b.get('implementation_template') == 'openai_chatbot':
                self.write_json(folder / 'tools.json', b['tools'])
                if not impl.exists():
                    shutil.copyfile(Path(__file__).parent / 'templates' / 'main_chatbot.py', impl)
            if not impl.exists():
                text = STUB
                if b.get('design_scaffold'):
                    text += '\n    def start(self):\n        raise NotImplementedError(\n            "Design scaffold: implement this node using AGENTS.md and sdk_wrapper.py before running it.")\n'
                if b['id'] == 'talker':
                    text += '''\n    def start(self):
        from std_msgs.msg import String
        def tick():
            if 'out' in self.ports:
                msg = String()
                msg.data = 'Hello from ROS Studio'
                self.ports['out'].publish(msg)
        self.timer = self.node.create_timer(self.node.get_parameter('period').value, tick)
'''
                for p in b['ports']:
                    if p['role'] == 'subscriber':
                        text += f"\n    def on_{p['id']}(self, message):\n        self.node.get_logger().info(str(message))\n"
                    elif p['role'] == 'server':
                        text += f"\n    def on_{p['id']}(self, request, response):\n        return response\n"
                impl.write_text(text)

    def export(self):
        """Export an installable ament_python package without overwriting custom source."""
        self.sync()
        graph = self.read()
        name = graph['name']
        target = self.root / 'export' / name
        target.mkdir(parents=True, exist_ok=True)
        bundle = target / name
        if bundle.exists():
            shutil.rmtree(bundle)
        bundle.mkdir()
        (bundle / '__init__.py').write_text('')
        shutil.copyfile(self.root / 'runtime_node.py', bundle / 'runtime_node.py')
        shutil.copyfile(self.path, bundle / 'system.json')
        self.write_json(bundle / 'dependencies.json', self.dependencies())
        shutil.copytree(self.root / 'dependencies', bundle / 'dependencies')
        (bundle / 'dependencies' / '__init__.py').touch()
        entries, launch = [], []
        for b in graph['blocks']:
            if b['kind'] != 'node':
                continue
            dest = bundle / 'components' / b['id']
            shutil.copytree(self.component_dir(b['id']), dest, ignore=shutil.ignore_patterns('__pycache__'))
            wrapper = f"from pathlib import Path\nfrom .runtime_node import run\ndef main():\n    run(Path(__file__).parent / 'components' / {b['id']!r} / 'contract.json')\n"
            (bundle / (b['id'] + '.py')).write_text(wrapper)
            entries.append(f"{b['name']} = {name}.{b['id']}:main")
            launch.append(f"        Node(package={name!r}, executable={b['name']!r}, output='screen'),")
        (target / 'resource').mkdir(exist_ok=True)
        (target / 'resource' / name).touch()
        (target / 'launch').mkdir(exist_ok=True)
        (target / 'launch' / 'system.launch.py').write_text('from launch import LaunchDescription\nfrom launch_ros.actions import Node\n\ndef generate_launch_description():\n    return LaunchDescription([\n' + '\n'.join(launch) + '\n    ])\n')
        packages = {'rclpy', 'launch', 'launch_ros', 'rosidl_runtime_py', 'rcl_interfaces'}
        for b in graph['blocks']:
            if b['kind'] != 'node':
                packages.add(b['type'].split('/')[0])
            else:
                packages.update(p['type'].split('/')[0] for p in b['ports'])
        (target / 'package.xml').write_text(f'<?xml version="1.0"?>\n<package format="3"><name>{name}</name><version>0.1.0</version><description>ROS Studio system</description><maintainer email="user@example.com">User</maintainer><license>Apache-2.0</license><buildtool_depend>ament_python</buildtool_depend>' + ''.join(f'<exec_depend>{p}</exec_depend>' for p in sorted(packages)) + '<export><build_type>ament_python</build_type></export></package>')
        (target / 'setup.cfg').write_text(f'[develop]\nscript_dir=$base/lib/{name}\n[install]\ninstall_scripts=$base/lib/{name}\n')
        (target / 'setup.py').write_text(f"from setuptools import setup, find_packages\nfrom glob import glob\nsetup(name={name!r}, version='0.1.0', packages=find_packages(), package_data={{{name!r}: ['*.json', 'components/*/*.json', 'components/*/*.py', 'components/*/*.md']}}, data_files=[('share/ament_index/resource_index/packages', ['resource/{name}']), ('share/{name}', ['package.xml']), ('share/{name}/launch', glob('launch/*.py'))], entry_points={{'console_scripts': {entries!r}}})\n")
        return str(target)
