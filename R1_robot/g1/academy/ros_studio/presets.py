"""Default G1 package design. This module never imports or initializes the robot SDK."""
from pathlib import Path

SDK_SOURCE = Path(__file__).resolve().parent.parent / 'sdk_wrapper.py'


def parameter(kind, value, description, **bounds):
    return dict(type=kind, value=value, description=description, **bounds)


def g1_system():
    graph = {'version': 1, 'name': 'g1_control_system', 'revision': 0,
             'preset': 'g1_sdk_design_v1', 'blocks': [], 'edges': []}

    def node(name, col, row, description, methods, params, interfaces, notes):
        x, y = col * 1080 + 350, row * 720 + 80
        block = {'id': name, 'kind': 'node', 'name': name, 'x': x, 'y': y,
                 'description': description, 'design_scaffold': True,
                 'dependencies': ['sdk_wrapper'], 'sdk_methods': methods,
                 'implementation_notes': notes,
                 'parameters': {
                     'interface': parameter('string', 'eth0', 'Robot network interface; configure for this machine'),
                     'domain_id': parameter('int', 0, 'SDK DDS domain; distinct from the ROS_DOMAIN_ID process environment', min=0, max=232),
                     **params}, 'ports': []}
        graph['blocks'].append(block)
        inputs, outputs = 0, 0
        for port_id, role, typ, ros_name, purpose in interfaces:
            block['ports'].append({'id': port_id, 'role': role, 'type': typ, 'description': purpose})
            output = role == 'publisher'
            slot = outputs if output else inputs
            if output:
                outputs += 1
            else:
                inputs += 1
            channel_id = name + '_' + port_id
            kind = 'service' if role in ('server', 'client') else 'topic'
            channel = {'id': channel_id, 'kind': kind, 'name': ros_name, 'type': typ,
                       'x': x + (350 if output else -320), 'y': y + slot * 120,
                       'description': purpose}
            if kind == 'topic':
                sensor = typ.startswith('sensor_msgs/')
                channel['qos'] = {'depth': 5 if sensor else 10,
                                  'reliability': 'best_effort' if sensor else 'reliable', 'durability': 'volatile'}
            graph['blocks'].append(channel)
            graph['edges'].append({'id': 'wire_' + channel_id, 'node': name, 'port': port_id, 'channel': channel_id})

    node('headlight_control', 0, 0, 'Control the headlight color, intensity and hold duration.',
         ['set_headlight'], {
             'color': parameter('string', 'green', 'Default color for the enable service'),
             'intensity': parameter('int', 50, 'Brightness percent', min=0, max=100),
             'duration_s': parameter('float', 3.0, 'LED hold duration', min=0.0)}, [
             ('color', 'subscriber', 'std_msgs/msg/ColorRGBA', '/g1/headlight/color', 'RGB channels in [0,1]; ignore alpha. Convert to SDK 0–255 RGB, with intensity from parameters.'),
             ('enabled', 'server', 'std_srvs/srv/SetBool', '/g1/headlight/enabled', 'Enable configured color or set intensity to zero; report the actual SDK result.')],
         'set_headlight returns a code and may start a hold thread. Use the SDK acceptance semantics, serialize concurrent updates, and stop owned hold activity during cleanup. Do not change lights on initialization.')

    node('voice_control', 1, 0, 'Speak requested text and publish microphone message text.',
         ['say', 'get_mic_input'], {
             'language': parameter('string', 'EN', 'Piper voice language; verify installed SDK voice mapping'),
             'volume': parameter('int', 70, 'Playback volume percent', min=0, max=100),
             'poll_hz': parameter('float', 5.0, 'Microphone message polling rate', min=0.1, max=50.0)}, [
             ('say', 'subscriber', 'std_msgs/msg/String', '/g1/voice/say', 'Text to speak; enqueue bounded playback work.'),
             ('mic_text', 'publisher', 'std_msgs/msg/String', '/g1/voice/mic_text', 'Deduplicated text fields from get_mic_input records; not a new speech recognizer.')],
         'say uses Piper and installed voice models, converts audio to 16kHz PCM and calls SDK audio playback. It blocks: use a worker. get_mic_input(duration_s=0) returns records with timestamp/raw/payload/text; deduplicate across polls. Never interpret microphone text as motion commands automatically.')

    node('realsense_processing', 2, 0, 'Bridge the existing RealSense RGB-D stream into ROS compressed images.',
         ['get_rgbd'], {
             'poll_hz': parameter('float', 10.0, 'Requested acquisition rate', min=0.1, max=60.0),
             'frame_id': parameter('string', 'camera_color_optical_frame', 'RGB frame; confirm against actual camera calibration'),
             'depth_frame_id': parameter('string', 'camera_depth_optical_frame', 'Depth frame; do not assume depth is aligned to RGB')}, [
             ('rgb', 'publisher', 'sensor_msgs/msg/CompressedImage', '/g1/realsense/color/compressed', 'JPEG bytes from rgb_jpeg, format jpeg.'),
             ('depth', 'publisher', 'sensor_msgs/msg/CompressedImage', '/g1/realsense/depth/compressed', 'Raw PNG bytes from depth_png, format png; not ROS compressedDepth transport framing.'),
             ('depth_scale', 'publisher', 'std_msgs/msg/Float32', '/g1/realsense/depth_scale', 'Meters per stored depth unit when the source supplies depth_scale.')],
         'get_rgbd subscribes to the existing ZMQ stream on port 5555; it does not launch a RealSense driver. Returns endpoint, rgb_jpeg, optional depth_png and optional depth_scale. Acquisition may block for seconds: use a worker, preserve matching frame stamps, and never fabricate calibration or missing depth.')

    node('lidar_processing', 0, 1, 'Convert SDK point samples into a ROS XYZ point cloud.',
         ['get_point_cloud'], {
             'poll_hz': parameter('float', 10.0, 'Cloud polling rate', min=0.1, max=50.0),
             'frame_id': parameter('string', 'lidar', 'Placeholder: verify the selected SDK cloud frame before implementation'),
             'max_range_m': parameter('float', 30.0, 'Point filtering distance', min=0.1)}, [
             ('points', 'publisher', 'sensor_msgs/msg/PointCloud2', '/g1/lidar/points', 'Finite XYZ points converted from the SDK list of {x,y,z} records.')],
         'get_point_cloud selects available SDK clouds and returns up to approximately 20000 XYZ samples; it does not expose original frame/stamp/intensity metadata. Inspect SLAM_POINT_TOPICS and _latest_cloud_msg; resolve the frame and source before labeling output. No invented transforms. Do not claim this topic feeds onboard SLAM.')

    node('slam_operation', 1, 1, 'Operate onboard mapping, localization and navigation.',
         ['start_mapping', 'stop_mapping', 'relocate', 'pose_nav', 'get_slam_pose', 'get_slam_notice'], {
             'slam_type': parameter('string', 'indoor', 'Mapping mode passed to the SDK'),
             'map_path': parameter('string', '/home/unitree/test.pcd', 'Path on the robot mainboard, not this workstation'),
             'initial_x': parameter('float', 0.0, 'Explicit relocation x in map frame'),
             'initial_y': parameter('float', 0.0, 'Explicit relocation y in map frame'),
             'initial_yaw': parameter('float', 0.0, 'Explicit relocation yaw in radians'),
             'poll_hz': parameter('float', 5.0, 'SLAM pose update rate', min=0.1, max=50.0)}, [
             ('start_mapping', 'server', 'std_srvs/srv/Trigger', '/g1/slam/start_mapping', 'Start onboard mapping with configured slam_type.'),
             ('stop_mapping', 'server', 'std_srvs/srv/Trigger', '/g1/slam/stop_mapping', 'Stop and save mapping to configured mainboard map_path.'),
             ('relocate', 'server', 'std_srvs/srv/Trigger', '/g1/slam/relocate', 'Relocate using configured map_path and explicit initial pose.'),
             ('goal', 'subscriber', 'geometry_msgs/msg/Pose2D', '/g1/slam/goal', 'Onboard navigation goal: x, y and theta in the map frame.'),
             ('pose', 'publisher', 'geometry_msgs/msg/Pose2D', '/g1/slam/pose', 'Available SDK SLAM x/y/yaw mapped to x/y/theta; no synthetic pose on missing data.')],
         'This is an operator for onboard SLAM, not a new ROS SLAM algorithm. The wrapper offers no ROS image/cloud input injection API. Keep navigation exclusive with direct lococlient commands, and add an explicit ownership policy before using both. Map paths are robot-side. Serialize state-changing RPCs; preserve SDK errors in Trigger responses.')

    node('lococlient', 2, 1, 'Bridge planar velocity commands and robot odometry.',
         ['loco_move', 'loco_stop', 'get_odom'], {
             'command_timeout_s': parameter('float', 0.5, 'Stop if velocity commands become stale', min=0.05),
             'max_linear_mps': parameter('float', 0.3, 'Absolute commanded planar speed limit', min=0.0),
             'max_yaw_rps': parameter('float', 0.5, 'Absolute commanded yaw rate limit', min=0.0),
             'odom_frame': parameter('string', 'odom', 'Confirm frame against actual SDK odometry source'),
             'base_frame': parameter('string', 'base_link', 'Robot body frame')}, [
             ('cmd_vel', 'subscriber', 'geometry_msgs/msg/Twist', '/g1/cmd_vel', 'linear.x, linear.y and angular.z; reject non-finite values and unsupported axes.'),
             ('stop', 'server', 'std_srvs/srv/Trigger', '/g1/loco/stop', 'Explicit stop via loco_stop; report actual result.'),
             ('odom', 'publisher', 'nav_msgs/msg/Odometry', '/g1/loco/odom', 'Convert the selected get_odom variant; preserve frame/source distinctions.')],
         'Use loco_move(duration_s=None, continuous=False) for nonblocking leased commands, plus a local stale-command stop. Do not enter a motion mode on startup. get_odom can return sport/body, odom or SLAM variants; do not relabel them as equivalent. Coordinate ownership with onboard navigation. Stop owned movement during shutdown.')

    node('mode_switching', 0, 2, 'Expose explicit motion mode requests and current FSM.',
         ['zero_torque_mode', 'damp_mode', 'prepare_mode', 'walk_mode', 'run_mode', 'squat_mode', 'get_fsm'], {
             'waist_locked': parameter('bool', True, 'Academy G1 uses locked-waist walking FSM 500'),
             'poll_hz': parameter('float', 2.0, 'FSM polling rate', min=0.1, max=20.0)}, [
             ('request', 'subscriber', 'std_msgs/msg/String', '/g1/mode/request', 'Exact allowed values: zero_torque, damp, prepare, walk, run, squat.'),
             ('state', 'publisher', 'std_msgs/msg/String', '/g1/mode/state', 'JSON-serializable observed FSM state from get_fsm, not the last requested mode.')],
         'Whitelist explicit mode names; do not eval or dynamically dispatch arbitrary incoming strings. Never switch mode on startup. Preserve locked-waist hardware constraints from sdk_wrapper.py. Mode switching and low-level IK ownership must be coordinated by the caller.')

    node('service_toggling', 1, 2, 'Set or toggle one configured robot service and inspect service state.',
         ['get_service', 'set_service', 'toggle_service'], {
             'service_name': parameter('string', 'vui_service', 'Exact SDK service name; query runtime catalog for availability'),
             'timeout_s': parameter('float', 10.0, 'Service switch RPC timeout', min=0.1),
             'poll_hz': parameter('float', 1.0, 'Service status polling rate', min=0.1, max=10.0)}, [
             ('set_enabled', 'server', 'std_srvs/srv/SetBool', '/g1/service/set_enabled', 'Set the configured service to request.data, using set_service.'),
             ('toggle', 'server', 'std_srvs/srv/Trigger', '/g1/service/toggle', 'Explicitly toggle the configured service using the SDK status semantics.'),
             ('state', 'publisher', 'std_msgs/msg/String', '/g1/service/state', 'JSON object from get_service(service_name), retaining unknown/protected status.')],
         'SDK service statuses are not plain booleans: follow set_service/toggle_service semantics. Do not toggle services during initialization. Report actual RPC success/failure, respect protected/unavailable services, and keep service control separate from the studio process start/stop buttons.')

    node('ik_ee_control', 2, 2, 'Accept incremental end-effector pose requests and publish palm position.',
         ['ik_move_ee', 'current_palm_xyz'], {
             'hand': parameter('string', 'right', 'Controlled hand', choices=['left', 'right']),
             'max_speed': parameter('float', 0.25, 'SDK joint motion speed bound', min=0.01),
             'max_dq': parameter('float', 0.15, 'SDK joint increment bound', min=0.01),
             'rate_hz': parameter('float', 50.0, 'SDK interpolation rate', min=1.0, max=200.0),
             'position_only': parameter('bool', False, 'Ignore orientation target when enabled'),
             'kp': parameter('float', 30.0, 'SDK position gain', min=0.0),
             'kd': parameter('float', 1.5, 'SDK damping gain', min=0.0, max=10.0)}, [
             ('increment', 'subscriber', 'std_msgs/msg/Float64MultiArray', '/g1/ik/ee_increment', 'Exactly six finite values: [dx,dy,dz,droll,dpitch,dyaw], meters/radians in SDK mirrored-hand increment convention.'),
             ('palm', 'publisher', 'geometry_msgs/msg/Point', '/g1/ik/palm_xyz', 'Current palm XYZ in the SDK kinematics frame; not a calibrated world pose.')],
         'ik_move_ee blocks and accepts stop_event: use one cancellable worker, reject overlapping motion and join it in close(). Preserve SDK mirrored-hand increment signs, clamping and joint limits. Do not engage/release arms or switch modes on startup. Coordinate ownership with other arm writers; no assumed world-frame mapping.')
    from .chatbot_design import add_chatbot
    return add_chatbot(graph)


def component_brief(block):
    if block.get('implementation_template') == 'openai_chatbot':
        return ('\n## Main chatbot implementation\n' + block['implementation_notes'] + '\n\nRead tools.json and contract.json. The implementation is provided; maintain its strict argument validation and tool-result distinctions. The downstream robot components still need implementation. Official API reference: https://developers.openai.com/api/docs/guides/function-calling\n')
    if not block.get('design_scaffold'):
        return ''
    return ('\n## G1 component brief\n' + block['description'] + '\n\n'
            'This is a design scaffold. Implement the behavior; do not treat stub execution as completed hardware integration.\n'
            'Read ../../dependencies/sdk_wrapper.py (copied from academy/sdk_wrapper.py). '
            'Use sdk_wrapper.G1(iface=interface, domain_id=domain_id); inspect constructor side effects before instantiation. '
            'Import and construct the SDK only when the component is explicitly run, never during module import.\n'
            'Relevant G1 methods: ' + ', '.join(block['sdk_methods']) + '.\n\n'
            + block['implementation_notes'] + '\n\n'
            'Treat port descriptions as the message semantic contract, not just the ROS type. '
            'Preserve types and parameters; propose contract changes through the inspector. '
            'Hardware behavior is not implemented or verified by this template.\n')
