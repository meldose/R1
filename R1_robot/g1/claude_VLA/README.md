# Claude VLA: Claude controls the G1

A chat web app where Claude (`claude-opus-5-5`) handles language, sees through the G1's
head camera, and controls the robot through tools built on `../ef_unitree_lib`.
Next to the chat it shows the **obstacle view** (LiDAR, robot frame, ported from
`academy/g1_dashboard_v4.py`) and the **recognition view** (camera + YOLO-World boxes).

```
browser ── app.py (HTTP + SSE) ── agent.py (Claude tool loop) ── robot_io.py ── ef_unitree_lib.G1
                                                                  └─ SimRobot (--sim)
```

## Run

```bash
pip3 install --user anthropic
export ANTHROPIC_API_KEY=sk-ant-...

python3 app.py --sim                                   # simulated room, no robot
python3 app.py                                         # real G1 on eth0 → http://127.0.0.1:8770
CLAUDE_VLA_PASSWORD=secret python3 app.py --host 0.0.0.0   # from a laptop on the LAN (basic auth)
```

Options: `--hand-type auto|inspire|dex3|none`, `--effort low|medium|high|xhigh`,
`--speak` (the robot says Claude's final replies), `--port`.
The camera streamer (ZMQ on :5555) must be running for the recognition view and `look`.

**Only one process can own the Inspire hands' serial ports.** If `g1_dashboard_v4.py` is running, stop it
or start this app with `--hand-type none`.

## What Claude can do (tools)

| tool | what | approval |
|---|---|---|
| `look` | camera image (sent to Claude) + current detections | – |
| `detect_objects` | YOLO-World boxes, distance, torso-frame 3D position; sets the recognition view's words | – |
| `check_surroundings` | nearest obstacle in 8 directions, free corridors | – |
| `get_robot_state`, `list_places`, `say`, `set_light`, `stop` | | – |
| `move(forward_m, left_m)`, `turn(degrees)` | slow walk, ≤ 2 m / ≤ 180° per call | ✓ |
| `go_to_place`, `go_to_position` | SLAM navigation (`g1.slam`) | ✓ |
| `gesture`, `arm_pose`, `hand`, `move_hand`, `grab_object`, `give_object` | arms and hands | ✓ (`grab_object(dry_run)` not) |

## Safety

* **STOP** (button or `Esc`) stops walking and navigation, declines pending approvals and cancels Claude's turn.
* "confirm actions" (on by default): every leg/arm/hand action needs *Allow* in the chat.
* `move` is refused when the LiDAR corridor (0.64 m wide) in that direction is not free, and a
  walk stops by itself when an obstacle comes within 0.45 m. Walking needs a fresh scan.
* Limits are enforced in `agent.py` no matter what the model asks for (speeds 0.3 m/s / 0.6 rad/s,
  step sizes, palm offsets ≤ 0.15 m). Tool inputs are validated against their schema before anything runs.
* The app refuses to listen on the network without `CLAUDE_VLA_PASSWORD`.

## Notes

* API: Messages API with streaming, adaptive thinking with `display: "updates"` (progress notes
  between tool calls show in the chat), server-side refusal fallback (`fallbacks: "default"`),
  and prompt caching. Images from `look` stay in the conversation: use **New chat** for long sessions.
* Walks are open-loop (dead reckoning), so distances can be off by ~20%. Claude is told to re-check.
* The raw Mid-360 scan is treated as the body frame with the floor at the 3rd percentile of z,
  as the V4 dashboard does.
