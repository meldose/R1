"""IWIS humanoid machine tending (Prüfautomat loading / unloading) on the Unitree G1.

The package holds the project-specific logic; ``iwis_studie.py`` (academy/) wires it into
the G1 Dashboard V4 (login, chat, camera, perception, teleop, motion ownership).

  config.py          paths, project settings, explicitly uncalibrated parameters
  state.py           enums, explicit transition tables, the authoritative state manager
  trays.py           input / output tray model (40 slots, configurable layout)
  calibration.py     workstation frames, revisions, transforms, ArUco pose estimation
  poses.py           teach-and-replay store: poses, hand configurations, trajectories
  machine.py         machine interface backends (simulated, operator, digital / visual stubs)
  simulator.py       simulated workstation (ground truth, fault injection)
  robot_adapter.py   the existing sdk_wrapper.G1 calls IWIS uses (and nothing else)
  skills.py          skill registry, atomic and composite skills
  tasks.py           background task manager: one task at a time, cancel / pause / timeout
  process_logger.py  structured skill log (simulation and physical kept apart), statistics, export
  app.py             IwisApp: ties the parts together, mode and safety gates
  chat_tools.py      the skills as chat tools, EN/DE local command parser
  ui.py              inspector sections and script injected into the dashboard page
  compat.py          checks for modules missing from this checkout
"""

__version__ = "0.1.0"
