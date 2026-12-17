# Main robot chatbot

`main_chatbot` is the central OpenAI API node in the default G1 design. It has a separate Codex development session like the other nodes, but **runtime robot chat and Codex development chat are different conversations**.

The component implementation is included. The other nine hardware components remain design scaffolds until their Codex sessions implement them. A request cannot control an unimplemented node: publishers check for subscribers, services report availability/result failures, and state tools report missing/stale observations.

## Start and talk

1. Make `OPENAI_API_KEY` available in the shell that starts ROS Studio. Do not put its value in graph parameters, dependency files, or chat messages. The `api_key_env` parameter holds only the environment-variable name.
2. Configure `model` in the main node inspector for your OpenAI account. The initial `gpt-4.1-mini` value matches the existing academy API helper; it is editable. No OpenAI Python package is needed: the implementation calls the HTTPS Responses endpoint using Python's standard library.
3. Save the graph and run the main node. Implement and start whichever destination nodes you intend to use. The node does not send an API request merely by starting; inbound chat triggers the request.
4. From a terminal with the same ROS environment/domain:

```bash
ros2 topic echo /g1/chat/response
```

In another terminal:

```bash
ros2 topic pub --once /g1/chat/input std_msgs/msg/String '{data: "What robot state is currently available?"}'
```

Use the webapp's Topic inspector to watch `/g1/chat/response` or `/g1/chat/tool_events`. Runtime messages are submitted through ROS; the editor's Codex panel remains for writing code.

The node keeps one bounded in-memory conversation. Each incoming text message is a turn; multiple publishers share that conversation. Restarting the node clears it. There is an eight-message pending queue, configurable retained history and tool-round limits, and one worker for serialized API/tool execution. Microphone-to-chat forwarding is opt-in (`voice_input_enabled=false` initially); reply speech is independently opt-in (`speak_replies=false`). Echo suppression must be added before enabling both on a robot whose microphone picks up its speakers.

## Connections and tools

The main node mirrors each component's ports: publishers become subscribers, subscribers become publishers, and service servers get clients. It reuses the existing channel blocks, not duplicate channels. The SLAM design also includes pause/resume service endpoints. There are now 10 nodes, 28 topic/service blocks, and 53 wires.

| Component | Main-node tools |
| --- | --- |
| Headlight | `set_headlight`, `enable_headlight` |
| Voice | `say`, `read_state(source="mic_text")` |
| RealSense | `read_state(source="camera"/"depth"/"depth_scale")` |
| Lidar | `read_state(source="lidar")` |
| SLAM | `start_mapping`, `stop_mapping`, `relocate`, `navigate`, `pause_navigation`, `resume_navigation`, `read_state(source="slam_pose")` |
| LocoClient | `move`, `stop`, `read_state(source="odom")` |
| Mode switching | `set_mode`, `read_state(source="mode")` |
| Service toggling | `set_robot_service`, `toggle_robot_service`, `read_state(source="service")` |
| IK end-effector | `move_end_effector`, `read_state(source="palm")` |

There are 16 function definitions. Inspect them by expanding **robot tools** in the component inspector, or read `components/main_chatbot/tools.json`. Tools have strict schemas; the local dispatcher separately checks exact arguments, finite values, numeric bounds and allowed names. Arbitrary shell execution, dynamic function dispatch and direct SDK calls are not exposed.

A topic command returns **submitted**, not physical success. Services return their actual response or a timeout indicating an unknown outcome. Publishing with no subscriber fails. State reads include receipt age and reject stale data. Camera reads return compressed-image metadata only; image pixels are not sent to the model and this does not provide visual scene understanding. Lidar reads summarize at most 512 sampled XYZ points, not a collision-avoidance system.

Velocity movement first requires a successful onboard-navigation pause, streams a bounded command, publishes zero velocity in its cleanup path and calls the stop service. Navigation requests first require direct locomotion to stop. `stop` attempts both the direct stop and navigation pause, reporting their outcomes separately. This coordinates this controller's commands; independent external command publishers still need a shared ownership policy. Stop is an ordinary ROS tool, not a hardware emergency-stop mechanism.

Tools use the destination node's existing configuration: for example, `set_robot_service` acts on the service selected in `service_toggling.service_name`, and IK uses the hand selected in `ik_ee_control.hand`. They cannot silently change these settings. Added SLAM pause/resume callbacks must be implemented in the SLAM node alongside its other methods.

## API behavior and validation

The tool loop follows the [OpenAI Responses function-calling protocol](https://developers.openai.com/api/docs/guides/function-calling): strict function schemas, `function_call_output` correlated by `call_id`, and preserved output/reasoning items. Requests use `store=false`, request encrypted reasoning content for compatible models, and disable parallel tool calls. Tool dispatch is sequential. Automatic retries are disabled to avoid repeating uncertain side effects.

The implementation, `contract.json`, tool definitions and development instructions are exported with the ROS package. The API key is not exported. The code template is copied only when creating the component; subsequent component code edits are preserved.

Validation performed without API spending or robot commands:

- Unit tests cover graph connectivity to all nine nodes, schema rejection, tool/result chaining, API failures, stale state, motion ownership and microphone opt-in.
- An isolated ROS test used a fake OpenAI response, a simulated headlight service and real ROS topics/service calls to verify the full runtime message path.
- Actual OpenAI inference and physical robot actions have not been tested.
