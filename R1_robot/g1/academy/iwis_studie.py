#!/usr/bin/env python3
"""IWIS Studie: humanoid machine tending (Prüfautomat loading / unloading) on the Unitree G1 EDU.

The G1 Dashboard V4 with the IWIS project on top (V4 is imported, not edited):

  * the V4 page stays complete (chat left, perception centre, inspector right, teleop, WBC/IK,
    SLAM, sorting, mocap, delivery); IWIS adds its inspector sections (process, skills, trays,
    machine, calibration, teach & replay, logs, settings) and a status line on the main view
  * the chat (Codex / OpenAI / local parser) gets the IWIS skills as tools; buttons and chat
    use the same skill registry and task manager (iwis/)
  * IWIS is a motion owner of its own in the dashboard's arm_conflict rule; Stop, the chat's
    stop command and the global Stop button also stop IWIS

Run from academy/ (stop other dashboards first: they would drive the same robot):

    G1_DASHBOARD_PASSWORD=... python3 iwis_studie.py            # robot; http://<robot>:8780
    python3 iwis_studie.py --off-robot                          # simulated robot and workstation

Same flags as g1_dashboard_v4.py (--port, --iface, --rgbd, ...).  The default port is 8780
(G1_DASHBOARD_PORT overrides).  It always starts in SIMULATION mode; physical modes (TEACH,
STEP, AUTOMATIC) are chosen explicitly in the IWIS panel and every physical motion asks for
confirmation.  The Stop buttons are software stops, not an emergency stop.
"""
from __future__ import annotations

import os
import sys
import tempfile
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from iwis import compat  # noqa: E402

compat.ensure_voice_input()        # before V4 imports it (missing in this checkout)

import g1_dashboard_v4 as v4  # noqa: E402  (handles --off-robot stubbing before robot modules load)

compat.note_optional_modules()
compat.guard_v4(v4)

v3, v2, base = v4.v3, v4.v2, v4.base

from iwis import chat_tools, ui  # noqa: E402
from iwis.app import IwisApp  # noqa: E402

TITLE = ui.TITLE


class IwisDashboard(v4.DashboardV4):
    iwis: Any = None
    delivery: Any = None

    def arm_conflict(self, me: str) -> str | None:
        app = self.iwis
        if me != "iwis" and app is not None and app.target == "physical" and app.tasks.busy():
            current = app.tasks.current
            return f"IWIS is running {current.name if current else 'a task'}; stop it in the IWIS panel first."
        if me == "iwis":
            if self.slam is not None and self.slam.task_state.get("running"):
                return "SLAM navigation is running; cancel it first."
            mission = self.delivery
            if mission is not None and mission.running():
                return "The delivery mission is running; stop it first."
            # The chat turn that asked for the IWIS skill is not a conflict; every other owner is.
            return super().arm_conflict("agent")
        return super().arm_conflict(me)

    def chat(self, text: str) -> dict[str, Any]:
        if self.iwis is not None and v2.g1_agent.chat.is_stop_command(text or ""):
            self.iwis.stop("chat stop command")
        return super().chat(text)

    def stop_everything(self) -> dict[str, Any]:
        iwis_msg = self.iwis.stop("Stop button")["message"] if self.iwis is not None else ""
        out = super().stop_everything()
        if iwis_msg:
            out["message"] = f"IWIS: {iwis_msg} {out.get('message', '')}"
        return out

    def summary(self) -> dict[str, Any]:
        out = super().summary()
        if self.iwis is not None:
            st = self.iwis.domain.state
            out["iwis"] = {"mode": self.iwis.mode.value, "process": st.process.value, "busy": self.iwis.tasks.busy()}
        return out


def _app(d: Any) -> IwisApp:
    app = getattr(d, "iwis", None)
    if app is None:
        raise base.LiveRequired("IWIS is not attached")
    return app


def _logs(d: Any, q: dict[str, Any]) -> dict[str, Any]:
    app = _app(d)
    domain, fmt = str(q.get("domain", app.domain.name)), str(q.get("format", "json"))
    session = str(q.get("session", "1")) not in ("0", "false")
    content = app.logger.export(domain, fmt, session_only=session)
    return {"ok": True, "filename": f"iwis_{domain}_{app.logger.session if session else 'all'}.{fmt}", "content": content}


IWIS_ROUTES = {
    ("GET", "/api/iwis/status"): lambda d, q, b: _app(d).status(),
    ("GET", "/api/iwis/skills"): lambda d, q, b: _app(d).describe_skills(),
    ("POST", "/api/iwis/skill"): lambda d, q, b: _app(d).request(str(b.get("name", "")), b.get("params") or {}, requester="ui",
                                                                 confirmed=bool(b.get("confirmed"))),
    ("GET", "/api/iwis/teach"): lambda d, q, b: _app(d).poses.status(),
    ("POST", "/api/iwis/teach"): lambda d, q, b: _app(d).teach(b),
    ("GET", "/api/iwis/calibration"): lambda d, q, b: _app(d).calibration.status(),
    ("POST", "/api/iwis/calibration"): lambda d, q, b: _app(d).calibrate(b),
    ("POST", "/api/iwis/tray"): lambda d, q, b: _app(d).tray_action(b),
    ("POST", "/api/iwis/machine"): lambda d, q, b: _app(d).machine_action(b),
    ("POST", "/api/iwis/verify"): lambda d, q, b: _app(d).verify(b),
    ("POST", "/api/iwis/settings"): lambda d, q, b: _app(d).set_setting(str(b.get("key")), b.get("value")),
    ("GET", "/api/iwis/logs"): lambda d, q, b: _logs(d, q),
}


def _install() -> None:
    v4._install()
    base.PAGE = ui.build_page(base.PAGE, v4._patch)
    base.ROUTES.update(IWIS_ROUTES)


def attach_delivery(dash: IwisDashboard, args: Any) -> None:
    """As g1_dashboard_v4.attach_delivery, keeping the mission for the motion-ownership rule."""
    sys.modules.setdefault("g1_dashboard_v4", v4)
    try:
        import delivery_app
        dash.delivery = delivery_app.attach(dash, args)
        v4.HandlerV4.pages["/usecases/delivery"] = delivery_app.PAGE_EMBEDDED
    except Exception as exc:
        dash.say("error", f"Delivery use case unavailable: {type(exc).__name__}: {exc}")


def attach_iwis(dash: IwisDashboard, physical: bool) -> IwisApp:
    # Off-robot there is no robot voice (SimRobot has no say()): results are only shown in the chat.
    notify = dash.chat_report if not dash.off_robot else (lambda text: dash.say("agent", text))
    app = IwisApp(dash=dash, physical_possible=physical, notify=notify)
    app.blockers = list(compat.BLOCKERS)
    dash.iwis = app
    if not chat_tools.install(dash, app):
        app.blockers.append("the chat agent is not a ChatAgent: the IWIS chat tools are not installed")
    dash.say("system", f"{TITLE}: IWIS skills, trays, machine, calibration and teach & replay are in the inspector. "
                       f"Mode SIMULATION (nothing moves physically)"
                       + ("; physical modes are available after an explicit switch." if app.physical_possible
                          else "; no physical robot in this session, only SIMULATION.")
                       + (" Missing modules: " + " | ".join(app.blockers) if app.blockers else ""))
    return app


def _main_off_robot(args: Any) -> int:
    temp = Path(tempfile.gettempdir())
    sim_settings = temp / "g1_dashboard_off_robot_settings.json"
    if not sim_settings.exists() and base.g1_cli.SETTINGS_PATH.exists():
        v3.shutil.copyfile(base.g1_cli.SETTINGS_PATH, sim_settings)
    base.g1_cli.SETTINGS_PATH = sim_settings
    sim = base.g1_dashboard_sim
    robot = sim.SimRobot()
    dash = IwisDashboard(robot, sim.SimAgent(robot), offline=False, args=args, store_path=temp / "iwis_studie_off_robot.json")
    dash.vision.sim = v3._sim_camera(robot)
    dash.perception.sim = dash.vision.sim
    dash.slam.points_path = temp / "g1_dashboard_off_robot_points.json"
    dash.slam.local_dir = Path(os.environ.get("G1_LOCAL_MAP_DIR") or temp / "g1_dashboard_off_robot_maps")
    dash.sort = v4.SortSessionV4(dash, args)
    attach_delivery(dash, args)
    v2._install_chat(dash, v2._sim_chat_agent(dash, robot))
    dash.guard_agent()
    attach_iwis(dash, physical=False)
    dash.enable_codex_chat()
    dash.say("system", "Off-robot simulator: robot, SLAM, camera, agent and the IWIS workstation are simulated.")
    return v4._serve(dash, args, robot)


def main() -> int:
    os.environ.setdefault("G1_DASHBOARD_PORT", "8780")
    args = base.parse_args()
    _install()
    if args.off_robot:
        return _main_off_robot(args)
    import g1_agent
    os.environ.setdefault("G1_SLAM_POINTS_FILE", str(base.HERE / "slam_points.json"))
    try:
        robot = None if args.offline else base.sdk_wrapper.G1(iface=args.iface, domain_id=args.domain_id)
        host = None if robot is None else g1_agent.AgentHost(robot, args.rgbd)
        agent = g1_agent.build_agent(args, robot, host)
    except Exception as exc:
        print(f"Could not start iwis_studie: {exc}", file=sys.stderr)
        return 2
    dash = IwisDashboard(robot, agent, offline=args.offline, args=args, store_path=base.HERE / "g1_dashboard_v3_settings.json")
    dash.sort = v4.SortSessionV4(dash, args)
    attach_delivery(dash, args)
    if host is not None:
        host.bind(arm_conflict=lambda: dash.arm_conflict("agent"), grasp_pipeline=dash.sort.pipeline)
        v2._install_chat(dash, g1_agent.build_chat_agent(
            agent, robot, sorter=dash.sort.get, built_sorter=lambda: dash.sort.sorter,
            conflict=lambda: dash.arm_conflict("agent"), notify=dash.chat_report))
        dash.guard_agent()
        dash.enable_chat_vision()
    attach_iwis(dash, physical=robot is not None and not args.offline)
    if host is not None:
        dash.enable_codex_chat()
    return v4._serve(dash, args, robot)


if __name__ == "__main__":
    raise SystemExit(main())
