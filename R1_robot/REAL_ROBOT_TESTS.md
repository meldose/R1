# R1 real-robot test procedure

These tools and steps have not been verified on the physical robot. Have a trained operator, follow the R1 vendor instructions for the exact model and firmware, use fall protection and a clear area, and keep the physical emergency stop accessible. Do not run competing control programs. An accepted command does not prove that motion completed. The software stop is best effort, not an emergency stop.

1. Confirm the robot model, network interface, power and physical setup. Install the adjacent SDK as described in README.md.
2. Run `python3 scripts/r1_preflight.py --interface YOUR_INTERFACE --runs 3 --seconds 5`. This is read-only. Check for continuous state updates and review raw motor and IMU values. A pass does not establish readiness.
3. Run `python3 scripts/r1_joint_map.py --model A5` (or A7) after confirming the model. Monitor using `python3 scripts/state_diagnostics.py --interface YOUR_INTERFACE --model A5 --csv state.csv all`. Compare feedback with observed movement only when performed according to the robot's approved procedure. Summarize with `python3 scripts/r1_log_summary.py state.csv`.
4. Check camera and audio interfaces. Use `scripts/camera_test.py` and `scripts/audio_test.py` only if their local device/stream interfaces match the R1's actual setup. A local PC peripheral is not evidence that the R1 peripheral works.
5. For high-level commands use `scripts/r1_tool.py --interface YOUR_INTERFACE action ACTION`, one action at a time. The vendor example requires the robot to be hung up and in stance before `start`. Check the operator procedure and posture first; `damp` and `zero-torque` may cause collapse. Record the request result and observed outcome separately.
6. Once locomotion is authorized by the vendor procedure, test forward, lateral and turn separately with the tool's bounded `move` command. Observe the robot throughout and confirm stopping. Do not assume a successful response means the motion succeeded.
7. Direct joint motion requires the exact A5/A7 model, confirmed joint limits, control mode, and vendor procedure. The bundled low-level examples switch modes and issue motor commands; review them before use. No automatic joint-motion test is provided.
8. Record each observation and repeat only when the robot is in the appropriate state. For example:

```bash
python3 scripts/r1_test_session.py record --file session.jsonl --model A5 --interface YOUR_INTERFACE --category connection --result pass --note 'State updates observed for 15 seconds'
python3 scripts/r1_test_session.py summary --file session.jsonl
```

The session file stores operator-reported outcomes. Keep notes on firmware, configuration, response codes, physical behavior and any interruptions. A pass is an observation, not an automated verification or safety assessment.
