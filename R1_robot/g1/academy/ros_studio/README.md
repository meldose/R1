# ROS Studio

A local Python webapp for visually composing ROS 2 systems and developing each custom node in its own persistent Codex session. The HTTP server and frontend have no third-party dependencies. ROS execution uses your installed ROS 2 environment; chat uses your installed, authenticated Codex CLI.

## Start

From the `academy` directory:

```bash
source /opt/ros/jazzy/setup.bash
python -m ros_studio
```

Open **http://127.0.0.1:8765**. Use the Python interpreter belonging to your ROS installation if your usual interpreter cannot import `rclpy`.

```bash
python -m ros_studio --port 8766 --workspace /absolute/path/to/my-system
```

The default workspace is `ros_studio/workspace/` (gitignored). New workspaces start with the **g1_control_system** package design described below. Its nine hardware components are explicit design scaffolds; the central `main_chatbot` OpenAI API component includes an implementation. Implement the hardware nodes through their Codex sessions before using their robot tools. See [Main robot chatbot](CHATBOT.md). To create the runnable talker → `/chatter` → listener demo instead, use `python -m ros_studio --workspace /tmp/ros-studio-demo --preset demo`. Existing saved workspaces are never reset by `--preset`. ROS domain and middleware settings are inherited from the shell that starts the webapp. For isolated experimentation, set `ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` before starting it.

## Default G1 design

The default uses `../sdk_wrapper.py` relative to the `ros_studio` directory (`./sdk_wrapper.py` from academy). A new workspace receives a copy at `dependencies/sdk_wrapper.py`; the original stays unchanged. Later source changes are not silently copied over your workspace dependency: include the updated file through Dependencies when needed.

| Node | Main interfaces | SDK methods |
| --- | --- | --- |
| `main_chatbot` | OpenAI tool loop; chat input/response/events; interfaces to all nine components | ROS tools; no direct SDK calls |
| `headlight_control` | ColorRGBA command; SetBool enable | `set_headlight` |
| `voice_control` | Text-to-speak input; microphone text output | `say`, `get_mic_input` |
| `realsense_processing` | JPEG color, PNG depth, depth-scale outputs | `get_rgbd` |
| `lidar_processing` | XYZ PointCloud2 output | `get_point_cloud` |
| `slam_operation` | Mapping/relocation services; navigation goal and pose topics | `start_mapping`, `stop_mapping`, `relocate`, `pose_nav`, `get_slam_pose` |
| `lococlient` | Twist command; stop service; Odometry output | `loco_move`, `loco_stop`, `get_odom` |
| `mode_switching` | Explicit mode request and observed FSM topics | mode methods, `get_fsm` |
| `service_toggling` | SetBool service state; Trigger toggle; observed state topic | `set_service`, `toggle_service`, `get_service` |
| `ik_ee_control` | Six-value pose increment; palm XYZ output | `ik_move_ee`, `current_palm_xyz` |

The ten-node design has 28 topic/service blocks and 53 connections. The main chatbot mirrors all nine hardware components’ interfaces; each port is wired to a matching channel block. Their detailed message semantics, parameters, SDK methods, and implementation notes live in each node's `contract.json` and `AGENTS.md`. `interface=eth0`, `domain_id=0`, and sensor frame names are editable starting values, not detected hardware configuration.

The camera source is the existing ZMQ RGB-D stream used by the wrapper. The SLAM node operates the robot's onboard SLAM; there is no invented camera/lidar feed into an API that does not accept one. Sensor outputs are available for downstream nodes you add. Navigation and direct locomotion need an explicit ownership policy when implemented; their commands are not automatically wired together. Voice is speech playback and microphone message text, without an assumed command-recognition system.

The nine hardware scaffold `implementation.py` files fail with a clear “Design scaffold” message until implemented. Those scaffolds do not import the SDK, initialize clients, or send robot commands. The chatbot has a working API/tool-loop implementation that requires the destination nodes to be implemented and running. Preparing this design does not launch Codex inference sessions; each node's Create / resume button starts its own session when you need it. Hardware execution remains unverified.

## Graph editing

- Add custom node, topic, or service blocks from the library. Drag blocks; drag the background to pan; scroll to zoom; use Fit graph to recenter.
- Select a node and use **Edit ports**. Every port has an `id`, `role`, and ROS interface `type`. Roles are `publisher`, `subscriber`, `client`, and `server`.
- Click a node port, then a topic/service block to connect them. Alternatively select a port in the inspector. Exact interface types and channel kinds must match. Click a wire or the connection’s × button to disconnect it.
- Fan out through a topic to multiple nodes. A port binds to one channel, and a service has at most one server in the graph.
- Use **Edit schema** to declare serializable parameters. Supported types are `bool`, `int`, `float`, and `string`, with `value`, optional `description`, numeric `min`/`max`, and `choices`. Normal inspector inputs edit the parameter values.
- **Save graph** (Ctrl/Cmd+S) writes `system.json` and refreshes component contracts. Saving uses a revision check to prevent another browser tab silently overwriting your graph.
- **Run system**, **Run node**, and Stop controls manage actual subprocesses. Each node runs in a separate process. Topics and services are interfaces, not separately runnable processes. Failed nodes show a red indicator and their exit output in Component logs.
- Saved changes apply on the next node start. Stop and restart a running component after modifying its contract or code. The app does not hot-reload or automatically restart nodes.
- Deleting a block removes its graph connections but preserves its code and session records on disk. Stop a node before deleting it.

### Ports

```json
[
  {"id": "image", "role": "subscriber", "type": "sensor_msgs/msg/Image"},
  {"id": "detections", "role": "publisher", "type": "std_msgs/msg/String"},
  {"id": "reset", "role": "server", "type": "std_srvs/srv/Trigger"}
]
```

Port IDs must be Python identifiers and cannot be keywords (`input` works; `in` does not). Unwired ports remain in the contract with `channel: null`. Wire validation checks declared interface compatibility; it cannot prove that arbitrary custom Python logic is correct.

## Per-node Codex sessions

Select a node and click **Create / resume**. The app uses Codex’s JSON-RPC app-server protocol, saves its thread ID, and uses that component’s directory as the session working directory. The left sidebar and inspector switch the associated conversation. The built-in chat supports sending messages, displaying history, streaming responses, interrupting a turn, and command/file-change approval prompts. Other tool input requests can be answered through the JSON response dialog.

Codex must already be installed and logged in (`codex login`). No API key or credentials are copied into the app. Creating a thread does not start an inference turn; clicking Send does. The app keeps sandboxing and on-request approvals enabled.

Before each turn, the session is instructed to read:

```text
workspace/
  system.json                    # Saved complete graph and revision
  dependencies.json              # Included Python modules
  dependencies/*.py
  runtime_node.py                 # Generated ROS adapter
  sessions.json                  # Component → Codex thread mapping
  components/<id>/
    AGENTS.md                    # Component implementation rules
    contract.json                # Parameters, ports, actual wiring, QoS
    implementation.py            # Custom code owned by the node session
```

Inspector saves refresh the contract files; Codex reads the latest saved interface. Unsaved canvas changes are not visible to a desktop session. Existing custom implementation files are never overwritten by graph synchronization.

### Codex desktop handoff

A webapp cannot assume a particular desktop app’s deep-link scheme. The installed CLI was verified for persistent sessions; automatic desktop switching was **not** verified on this machine.

- If your desktop app documents a session URL, set `ROS_STUDIO_DESKTOP_URL` before starting the server. Its template may contain `{thread_id}` and `{cwd}`; substitutions are URL-encoded. **Open desktop** opens that URL on the browser’s machine.
- Without a configured URL, **Open desktop** displays the exact thread ID, component directory, and `codex -C … resume …` command. You can open the component directory in your Codex desktop app and use **Link existing** to attach a thread created there. Linked sessions must have the component directory as their working directory.
- If the desktop app and CLI use a shared local Codex app-server daemon, configure `ROS_STUDIO_CODEX_COMMAND='codex app-server proxy'` to connect the webapp to that daemon. This avoids running separate live agents for the same thread. The daemon must already be running. The default is a dedicated `codex app-server --listen stdio://` process.
- Use a single active writer per conversation. When using separate app servers, finish the desktop turn before continuing the same thread in this webapp, and vice versa.
- For a desktop on another computer, its session store and source checkout are not automatically synchronized. Use the same remote Codex environment/shared daemon or an explicit desktop-supported remote connection. A URL alone does not transfer the workspace or chat history.

The installed Codex version required legacy thread history: this app opts into `historyMode: legacy` and falls back from `thread/items/list` to `thread/read(includeTurns=true)` when pagination is unsupported. Both paths are implemented. Protocol versions may evolve.

Official protocol reference: https://developers.openai.com/codex/app-server

## Writing custom nodes

Implement `class Component` in `implementation.py`:

```python
class Component:
    def __init__(self, node, ports):
        self.node = node
        self.ports = ports  # Connected publisher/client IDs → rclpy objects

    def on_image(self, message):
        # Handle the subscriber port named "image".
        pass

    def on_reset(self, request, response):
        response.success = True
        response.message = "Reset complete"
        return response

    def start(self):
        # Optional: create timers after all interfaces are constructed.
        pass

    def close(self):
        # Optional resource cleanup.
        pass
```

The adapter declares ROS parameters, dynamically resolves installed message/service classes, constructs publishers/subscribers/clients/servers, applies topic QoS, and spins a multithreaded executor. Subscription and service callbacks use a reentrant callback group; synchronize shared component state yourself. Timers created without a callback group use rclpy’s default group. Read settings through `node.get_parameter(name).value`. The adapter enforces declared types/ranges and allowed choices for runtime parameter changes.

New node scaffolds do not automatically implement behavior added later in the inspector. Ask that node’s Codex session to implement any new callbacks. A missing callback fails visibly in component logs. Install custom ROS interface packages into the sourced ROS environment before executing nodes that use them.

## Python dependencies

Under **Dependencies**, include a `.py` file. The app syntax-checks and copies it into `workspace/dependencies/` without importing or executing it. All node sessions can read it; node processes have the directory on `sys.path`. For `helpers.py`, use `import helpers`. Replacing a module is explicit, and removing it does not rewrite code that imports it. Only single-file modules are supported; install their third-party requirements separately. Uploaded code executes when your component imports it.

## Topic inspection

Select a topic and click **Inspect live messages**, or enter a topic in the bottom panel. **Discover topics** queries the active ROS domain. **Watch** streams `ros2 topic echo` output and **Stop watch** terminates the owned watcher. Output and process logs retain the latest 500 lines. One topic watcher is active at a time. Topic QoS reliability is inherited from a matching graph block (otherwise best effort). This is a text inspector, not an image/point-cloud renderer or a topic publisher.

## Export and build

**Export package** creates `workspace/export/<package-name>/`, an `ament_python` package with node entry points, bundled contracts/custom code/shared modules, ROS package dependencies, and `system.launch.py`.

```bash
cd /path/to/studio-workspace/export
colcon build --symlink-install
source install/setup.bash
ros2 launch g1_control_system system.launch.py
```

The exported package runs without the webapp. Export replaces the generated package contents; edit source components in the studio workspace, not inside the export. Third-party Python dependencies must be installed separately. ROS interface packages are listed in `package.xml`.

## Local execution and tests

The server binds only to loopback and checks Host, Origin, and a page-specific API token. It is a local developer tool that intentionally runs workspace Python code, not a multi-user hosted service. Use an SSH tunnel if viewing it remotely; keep the backend on the ROS machine. Stopping the webapp with Ctrl+C stops its owned node processes, topic watcher, and dedicated Codex transport. It does not stop unrelated ROS nodes or a shared Codex daemon.

```bash
python -m unittest discover -s ros_studio/tests -v
node --check ros_studio/static/app.js
```

Browser tests use a separately installed Playwright and a temporary workspace; Playwright is not an app dependency. Inference and desktop handoff need your own authenticated Codex environment and compatible desktop integration.
