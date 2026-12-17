"""ROS adapter shared by local execution and exported ament packages."""
import importlib.util
import json
import sys
from pathlib import Path


def run(contract_path):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message, get_service
    from rcl_interfaces.msg import ParameterDescriptor, FloatingPointRange, IntegerRange, SetParametersResult

    path = Path(contract_path).resolve()
    contract = json.loads(path.read_text())
    root = path.parents[2]
    sys.path.insert(0, str(root / 'dependencies'))
    sys.path.insert(0, str(path.parent))
    rclpy.init()
    node = Node(contract['name'])
    executor = MultiThreadedExecutor()
    component = None
    try:
        for key, p in contract['parameters'].items():
            descriptor = ParameterDescriptor(description=p.get('description', ''))
            if p['type'] in ('float', 'int') and ('min' in p or 'max' in p):
                if p['type'] == 'float':
                    descriptor.floating_point_range = [FloatingPointRange(from_value=float(p.get('min', -1e308)), to_value=float(p.get('max', 1e308))) ]
                else:
                    descriptor.integer_range = [IntegerRange(from_value=p.get('min', -(2**63)), to_value=p.get('max', 2**63 - 1))]
            value = float(p['value']) if p['type'] == 'float' else p['value']
            node.declare_parameter(key, value, descriptor)
        def validate_choices(params):
            for param in params:
                spec = contract['parameters'].get(param.name, {})
                if 'choices' in spec and param.value not in spec['choices']:
                    return SetParametersResult(successful=False, reason=f'{param.name}: invalid choice')
            return SetParametersResult(successful=True)
        node.add_on_set_parameters_callback(validate_choices)
        group = ReentrantCallbackGroup()
        ports, bindings = {}, []
        for p in contract['ports']:
            channel = p.get('channel')
            if not channel:
                continue
            if p['role'] in ('publisher', 'subscriber'):
                q = channel.get('qos', {})
                qos = QoSProfile(depth=q.get('depth', 10),
                    reliability=ReliabilityPolicy.RELIABLE if q.get('reliability', 'reliable') == 'reliable' else ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL if q.get('durability') == 'transient_local' else DurabilityPolicy.VOLATILE)
                typ = get_message(p['type'])
                if p['role'] == 'publisher':
                    ports[p['id']] = node.create_publisher(typ, channel['name'], qos)
                else:
                    bindings.append((p, channel, typ, qos))
            elif p['role'] == 'client':
                ports[p['id']] = node.create_client(get_service(p['type']), channel['name'], callback_group=group)
            else:
                bindings.append((p, channel, get_service(p['type']), None))
        spec = importlib.util.spec_from_file_location('component_implementation', path.parent / 'implementation.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        component = module.Component(node, ports)
        for p, channel, typ, qos in bindings:
            callback = getattr(component, 'on_' + p['id'])
            if p['role'] == 'subscriber':
                node.create_subscription(typ, channel['name'], callback, qos, callback_group=group)
            else:
                node.create_service(typ, channel['name'], callback, callback_group=group)
        if hasattr(component, 'start'):
            component.start()
        executor.add_node(node)
        node.get_logger().info('ROS Studio component ready')
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if component and hasattr(component, 'close'):
            component.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    run(sys.argv.pop(1))
