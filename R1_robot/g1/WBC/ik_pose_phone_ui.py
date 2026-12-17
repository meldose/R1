#!/usr/bin/env python3
"""Minimal phone-first dashboard for the saved right-arm grab sequence."""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import tempfile
import threading
import time
import wave
from pathlib import Path
from typing import Optional

from ik_pose_cli_v3 import IKPoseCLI, ControllerLockError, _parse_args
from sdk_audio import (
    RobotAudio, _convert_wav_for_robot, _find_piper_binary, _resolve_piper_model,
)

import dash
from dash import Input, Output, State, callback_context, dcc, html, no_update
import dash_bootstrap_components as dbc


_ctrl: Optional[IKPoseCLI] = None
_lock = threading.RLock()
_tick_running = False
_tick_thread: Optional[threading.Thread] = None
_hand_thread: Optional[threading.Thread] = None
_hand_status = "idle"
_arm_thread: Optional[threading.Thread] = None
_audio_thread: Optional[threading.Thread] = None


# Button id -> (button label, spoken text). Labels show the start of the text
# so it is clear on the phone which button says what.
_ANNOUNCEMENTS: dict[str, tuple[str, str]] = {
    "announcement-academy": (
        "Ansage 1: „Glückwunsch Akademie“",
        "Herzlichen Glückwunsch zu den neuen Akademie-Räumlichkeiten! "
        "Ich finde sie hervorragend!",
    ),
    "announcement-intro": (
        "Ansage 2: „Hallo, ich heiße AKI“",
        "Hallo, ich heiße Akki, ich bin ein humanoider Roboter von EF Robotics. "
        "Ich freue mich sehr darüber, hier zu sein!",
    ),
}
_AUDIO_APP_NAME = "ik_phone_ui"
_AUDIO_VOLUME = 100
_audio_init_lock = threading.Lock()
_audio: Optional[RobotAudio] = None
_announcement_pcm: dict[str, bytes] = {}


def _get_audio() -> RobotAudio:
    """One AudioClient for the whole process.

    A fresh client per click raced DDS discovery: its first request was often
    sent before the voice service had matched the new reader/writer, so the
    call silently timed out and only a later click got through.
    """
    global _audio
    with _audio_init_lock:
        if _audio is None:
            _audio = RobotAudio()
        return _audio


def _synthesize(text: str) -> bytes:
    with tempfile.TemporaryDirectory(prefix="g1_announcement_") as temp_dir:
        speech_wav = Path(temp_dir) / "announcement.wav"
        robot_wav = Path(temp_dir) / "announcement_robot.wav"
        subprocess.run(
            [
                _find_piper_binary(), "--model",
                str(_resolve_piper_model(language="de")),
                "--output_file", str(speech_wav),
                "--sentence_silence", "0.45",
            ],
            input=text, text=True, check=True,
        )
        _convert_wav_for_robot(speech_wav, robot_wav)
        with wave.open(str(robot_wav), "rb") as wf:
            return wf.readframes(wf.getnframes())


def _get_announcement_pcm(key: str) -> bytes:
    """Synthesize each announcement once (Piper is slow on the Jetson)."""
    with _audio_init_lock:
        if key not in _announcement_pcm:
            _announcement_pcm[key] = _synthesize(_ANNOUNCEMENTS[key][1])
        return _announcement_pcm[key]


def _play_announcement(key: str) -> int:
    pcm = _get_announcement_pcm(key)  # cached at startup -> instant
    audio = _get_audio()
    client = audio._client
    # Use a fresh stream_id per playback (as Unitree's example does); reusing
    # one fixed id can make the voice service treat a new click as the old stream.
    stream_id = str(time.time_ns())
    # Send the whole clip in ONE request. Splitting it into 3 s chunks made the
    # robot stop after the first chunk whenever the follow-up request arrived
    # late (DDS/GIL load from the 1 kHz lowstate stream). No SetVolume/PlayStop
    # around it either: volume is set once at startup, and a SetVolume issued
    # during playback could interrupt the stream.
    # No automatic retry: a 3104 (reply timeout) can come back even though the
    # robot received the clip, and a retry would then speak it twice.
    code, _ = client.PlayStream(_AUDIO_APP_NAME, stream_id, pcm)
    return int(code)


def _warm_up_audio() -> None:
    """Create the client, do one RPC so DDS is matched, and pre-render all texts."""
    try:
        audio = _get_audio()
        audio.set_volume(_AUDIO_VOLUME)
        for key in _ANNOUNCEMENTS:
            _get_announcement_pcm(key)
        print("Ansagen vorbereitet")
    except Exception as exc:
        print(f"Ansage-Vorbereitung fehlgeschlagen: {exc}", file=sys.stderr)


def _tick_loop() -> None:
    global _tick_running
    while _tick_running:
        with _lock:
            c = _ctrl
            if c is not None and not c._closed:
                try:
                    c.tick()
                except Exception as exc:
                    c.status = f"Tick error: {exc}"
        time.sleep(1.0 / (_ctrl.rate_hz if _ctrl else 25.0))


app = dash.Dash(
    __name__,
    external_stylesheets=[dbc.themes.BOOTSTRAP],
    title="Greifbewegung",
)


app.index_string = """<!doctype html>
<html lang="de"><head>{%metas%}<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>{%title%}</title>{%favicon%}{%css%}
<style>
  :root { color-scheme: light; --vw-navy: #001e50; --vw-blue: #0040c8; --vw-silver: #e7ebf0; }
  body { background: #edf1f5; color: #17202b; font-family: system-ui, sans-serif; }
  .shell { max-width: 520px; padding: 0 14px calc(24px + env(safe-area-inset-bottom)); }
  .brandbar { margin: 0 -14px 18px; padding: 15px 18px 17px; background: var(--vw-navy); color: white; border-bottom: 4px solid #00a1e0; }
  .brand-logos { display: flex; align-items: center; gap: 15px; min-height: 55px; }
  .vw-roundel { width: 48px; height: 48px; object-fit: contain; filter: brightness(0) invert(1); }
  .vwn-mark { width: 63px; height: 58px; object-fit: contain; filter: brightness(0) invert(1); }
  .brand-separator { height: 40px; border-left: 1px solid #ffffff70; }
  .academy-label { color: #dbe9fb; font-size: .72rem; font-weight: 700; letter-spacing: .16em; }
  .panel { border: 1px solid #dfe5ec; border-radius: 18px; box-shadow: 0 6px 20px #001e5010; }
  .btn { min-height: 58px; border-radius: 13px; font-weight: 700; font-size: 1.03rem; }
  .btn-primary { background: var(--vw-blue); border-color: var(--vw-blue); }
  .btn-outline-secondary { color: var(--vw-navy); border-color: #9aa8ba; }
  .control-section + .control-section { margin-top: 18px; padding-top: 16px; border-top: 1px solid var(--vw-silver); }
  .control-section-label { margin-bottom: 8px; color: #627187; font-size: .7rem; font-weight: 800; letter-spacing: .12em; }
  .control-section .btn { display: block; width: 100%; margin-top: 9px; }
  .control-section .btn:first-of-type { margin-top: 0; }
  .btn-vw-light { color: var(--vw-navy); background: white; border: 1px solid #aab6c5; }
  .btn-vw-dark { color: white; background: var(--vw-navy); border-color: var(--vw-navy); }
  .card-body { padding: 19px; }
  h1 { color: var(--vw-navy); }
  .btn-group { display: flex; gap: 10px; }
  .btn-group > .btn { flex: 1 1 0; border-radius: 15px !important; }
  .status { min-height: 46px; color: #586579; font-size: .9rem; }
  .form-range { accent-color: #276ef1; }
  @media (orientation: landscape) and (min-width: 600px) {
    .shell { max-width: 100%; padding: 4px 12px calc(6px + env(safe-area-inset-bottom)); }
    .brandbar { display: flex; align-items: center; justify-content: space-between; margin: 0 -12px 6px; padding: 4px 14px; border-bottom-width: 2px; }
    .brand-logos { min-height: 34px; margin-bottom: 0 !important; }
    .vw-roundel { width: 30px; height: 30px; }
    .vwn-mark { width: 42px; height: 36px; }
    .brand-separator { height: 26px; }
    .academy-label { font-size: .62rem; }
    .shell h1 { display: inline-block; font-size: 1.2rem !important; margin: 0 8px 4px 2px !important; }
    .shell h1 + .text-secondary { display: none; }
    .panel .card-body { padding: 9px 13px; }
    #sequence-description { display: none; }
    .panel .card-body > .fw-semibold { font-size: .85rem; }
    .panel .card-body > .text-secondary.small { display: none; }
    .panel hr { display: none; }
    .control-stack { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 8px; }
    .control-section { display: contents; }
    .control-section-label { display: none; }
    .control-section .btn { min-height: 48px; margin: 0; padding: 5px 7px; font-size: .9rem; }
    .status { min-height: 28px; margin-top: 4px !important; font-size: .8rem; }
  }
</style></head><body>{%app_entry%}<footer>{%config%}{%scripts%}{%renderer%}</footer></body></html>"""

app.layout = dbc.Container([
    html.Div([
        html.Div([
            html.Div([
                html.Img(src="/assets/volkswagen_roundel.svg", className="vw-roundel", alt="Volkswagen"),
                html.Div(className="brand-separator"),
                html.Img(src="/assets/volkswagen_nutzfahrzeuge_logo.svg", className="vwn-mark",
                         alt="Volkswagen Nutzfahrzeuge"),
            ], className="brand-logos mb-2"),
            html.Div("AKADEMIE", className="academy-label"),
        ], className="brandbar"),
        html.H1("Greifbewegung", className="fw-bold mb-1", style={"fontSize": "2rem"}),
        html.Div("Rechter Arm und Hand", className="text-secondary mb-4"),
        dbc.Card(dbc.CardBody([
            html.Div([
                html.Div("Bewegungsablauf", className="fw-bold fs-5"),
                html.Div("Arm weg · nach vorn · Greifposition", className="text-secondary small mt-1"),
            ], id="sequence-description", className="mb-4"),
            html.Label("Geschwindigkeit", htmlFor="speed-slider", className="fw-semibold"),
            html.Div("Gelenk-Rampengeschwindigkeit", className="text-secondary small"),
            dcc.Slider(
                id="speed-slider", min=0.01, max=1.0, step=0.01, value=0.5,
                marks={0.01: "Langsam", 0.2: "0,2", 0.5: "0,5", 1.0: "Schnell · 1,0"},
                tooltip={"placement": "bottom", "always_visible": True},
                className="mt-4 mb-4",
            ),
            html.Hr(),
            html.Div([
                html.Div([
                    html.Div("SEQUENZ", className="control-section-label"),
                    dbc.Button("Sequenz (1/2)", id="run-first-two", color="primary"),
                ], className="control-section"),
                html.Div([
                    html.Div("HAND", className="control-section-label"),
                    dbc.Button("Hand auf", id="hand-open", className="btn-vw-light"),
                    dbc.Button("Hand zu", id="hand-close", className="btn-vw-dark"),
                ], className="control-section"),
                html.Div([
                    html.Div("ARM", className="control-section-label"),
                    dbc.Button("Arm hoch und nach hinten", id="arm-high-back", className="btn-vw-light"),
                    dbc.Button("Arme freigeben", id="release-arms", className="btn-vw-light"),
                    dbc.Button("Arme reaktivieren", id="reengage-arms", className="btn-vw-dark"),
                ], className="control-section"),
                html.Div([
                    html.Div("AUDIO", className="control-section-label"),
                    *[dbc.Button(label, id=key, className="btn-vw-light")
                      for key, (label, _text) in _ANNOUNCEMENTS.items()],
                ], className="control-section"),
            ], className="control-stack"),
        ]), className="panel"),
        html.Div(id="status", className="status mt-3 px-1"),
        dcc.Interval(id="refresh", interval=500, n_intervals=0),
    ], className="shell mx-auto"),
], fluid=True, className="p-0")


@app.callback(
    Output("status", "children"),
    Input("refresh", "n_intervals"),
)
def refresh_status(_):
    with _lock:
        c = _ctrl
        if c is None:
            return "Controller nicht verfügbar"
        arm = "bereit" if c.armed else "freigegeben"
        sequence = " · Sequenz läuft" if c.sequence_running else ""
        return f"{c.status}  ·  Arme {arm}{sequence}"


@app.callback(
    Output("status", "title"),
    Input("speed-slider", "value"),
    prevent_initial_call=True,
)
def set_speed(speed):
    if speed is None:
        return no_update
    with _lock:
        if _ctrl is None:
            return no_update
        _ctrl.max_speed = max(0.01, float(speed))
        _ctrl.status = f"Geschwindigkeit: {_ctrl.max_speed:.2f} rad/s"
    return f"Geschwindigkeit: {float(speed):.2f} rad/s"


@app.callback(
    Output("status", "style"),
    Input("run-first-two", "n_clicks"),
    Input("arm-high-back", "n_clicks"),
    State("speed-slider", "value"),
    prevent_initial_call=True,
)
def run_sequence(_first_two_clicks, _arm_high_back_clicks, speed):
    pose_names = (
        "right arm away from body",
        "right arm forward",
    )
    triggered = (callback_context.triggered or [{}])[0].get("prop_id", "").split(".")[0]
    with _lock:
        c = _ctrl
        if c is None:
            return no_update
        if not c.armed:
            c.status = "Arme zuerst wieder aktivieren"
            return no_update
        by_name = {str(p.get("name", "")).strip().casefold().replace("_", " "): i
                   for i, p in enumerate(c.saved_poses)}
        if triggered == "arm-high-back":
            pose_names = ("right arm forward", "right arm forward back 10cm up 7cm")
        indices = [by_name.get(name.casefold()) for name in pose_names]
        if any(idx is None for idx in indices):
            missing = [name for name, idx in zip(pose_names, indices) if idx is None]
            c.status = "Gespeicherte Pose fehlt: " + ", ".join(missing)
            return no_update
        c.max_speed = max(0.01, float(speed or 0.2))
        c.sequence_gap_s = 0.0
        c.sequence_steps = [{"pose_index": idx, "include_waist": False} for idx in indices]
        c.sequence_running = True
        c.sequence_step_index = 0
        c.sequence_next_time_s = 0.0
        c.status = ("Arm fährt 10 cm zurück und 7 cm höher" if triggered == "arm-high-back"
                    else "Sequenzschritte 1 + 2 gestartet")
    return {"display": "block"}


@app.callback(
    Output("status", "className"),
    Input("hand-open", "n_clicks"),
    Input("hand-close", "n_clicks"),
    Input("release-arms", "n_clicks"),
    Input("reengage-arms", "n_clicks"),
    *[Input(key, "n_clicks") for key in _ANNOUNCEMENTS],
    prevent_initial_call=True,
)
def set_hand(*_clicks):
    global _hand_thread, _hand_status, _arm_thread, _audio_thread
    triggered = (callback_context.triggered or [{}])[0].get("prop_id", "").split(".")[0]

    if triggered in _ANNOUNCEMENTS:
        label = _ANNOUNCEMENTS[triggered][0]
        with _lock:
            c = _ctrl
            if c is None:
                return no_update
            if _audio_thread is not None and _audio_thread.is_alive():
                c.status = "Ansage läuft bereits"
                return "status mt-3 px-1"
            c.status = f"{label} wird gesprochen"

        def _audio_worker():
            try:
                code = _play_announcement(triggered)
                result = (f"{label} abgespielt" if code == 0
                          else f"Audioausgabe fehlgeschlagen (Code {code})")
            except Exception as exc:
                result = f"Audioausgabe fehlgeschlagen: {exc}"
            with _lock:
                if _ctrl is not None and not _ctrl._closed:
                    _ctrl.status = result

        _audio_thread = threading.Thread(target=_audio_worker, daemon=True)
        _audio_thread.start()
        return "status mt-3 px-1"

    if triggered in ("release-arms", "reengage-arms"):
        releasing = triggered == "release-arms"
        with _lock:
            c = _ctrl
            if c is None:
                return no_update
            if _arm_thread is not None and _arm_thread.is_alive():
                c.status = "Armsteuerung läuft bereits"
                return "status mt-3 px-1"
            if releasing and not c.armed:
                c.status = "Arme sind bereits freigegeben"
                return "status mt-3 px-1"
            if not releasing and c.armed:
                c.status = "Arme sind bereits aktiv"
                return "status mt-3 px-1"
            c.sequence_running = False
            if releasing:
                # Stop regular arm publishing while the gains are faded out.
                c.armed = False
                c.status = "Arme werden freigegeben …"
            else:
                c.status = "Arme werden reaktiviert …"

        def _arm_worker():
            try:
                if releasing:
                    c._release_arms()
                    result = "Arme freigegeben"
                else:
                    c._unrelease_arms()
                    with _lock:
                        c.armed = True
                    result = "Arme reaktiviert · halten aktuelle Pose"
            except Exception as exc:
                result = f"Armsteuerung fehlgeschlagen: {exc}"
            with _lock:
                if not c._closed:
                    c.status = result

        _arm_thread = threading.Thread(target=_arm_worker, daemon=True)
        _arm_thread.start()
        return "status mt-3 px-1"

    with _lock:
        c = _ctrl
        if c is None:
            return no_update
        c.hand_control_mode = "right"
        c._init_hand_controllers()
        controller = c.hand_controllers.get("right")
        if controller is None:
            c.status = f"Dex3 rechte Hand nicht bereit: {c.hand_info.get('right', 'init fehlgeschlagen')}"
            return "status mt-3 px-1"
        opened = triggered == "hand-open"
        c.hand_grip_percent = 0.0 if opened else 100.0
        # Use the Dex3 controller's ramped open/close command; one target write
        # was not reliable enough for this hand. Pause the tick publisher while
        # the direct motion runs, then let it maintain the resulting grip.
        c.hand_control_mode = "off"
        action = "open" if opened else "close"
        c.status = "Rechte Hand öffnet …" if opened else "Rechte Hand schließt …"

    if _hand_thread is not None and _hand_thread.is_alive():
        with _lock:
            if _ctrl is not None:
                _ctrl.hand_control_mode = "right"
                _ctrl.status = "Handbewegung läuft bereits"
        return "status mt-3 px-1"

    def _hand_worker():
        global _hand_status
        try:
            _hand_status = "running"
            getattr(controller, action)(hold_s=0.8, rate_hz=50.0, ramp_s=0.5)
            _hand_status = "done"
            result = "Rechte Hand geöffnet" if opened else "Rechte Hand geschlossen"
        except Exception as exc:
            _hand_status = f"error: {exc}"
            result = f"Dex3 Fehler: {exc}"
        with _lock:
            if _ctrl is not None and not _ctrl._closed:
                _ctrl.hand_control_mode = "right"
                _ctrl._last_hand_publish_s = time.monotonic()
                _ctrl.status = result

    _hand_thread = threading.Thread(target=_hand_worker, daemon=True)
    _hand_thread.start()
    return "status mt-3 px-1"


def main() -> None:
    global _ctrl, _tick_running, _tick_thread
    extra = argparse.ArgumentParser(add_help=False)
    extra.add_argument("--port", type=int, default=8050)
    extra.add_argument("--host", default="0.0.0.0")
    extra.add_argument("--debug", action="store_true")
    options, remaining = extra.parse_known_args()
    old_argv = sys.argv
    try:
        sys.argv = [sys.argv[0], *remaining]
        args = _parse_args()
    finally:
        sys.argv = old_argv

    print("Initialisiere IK-Controller …")
    try:
        _ctrl = IKPoseCLI(args)
        _ctrl.max_speed = 0.5
        _ctrl._last_tick = time.monotonic()
    except ControllerLockError as exc:
        print(f"ik_pose_phone_ui: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc

    _tick_running = True
    _tick_thread = threading.Thread(target=_tick_loop, daemon=True)
    _tick_thread.start()
    threading.Thread(target=_warm_up_audio, daemon=True).start()
    print(f"Dashboard: http://localhost:{options.port}")

    stopped = False

    def shutdown(*_):
        nonlocal stopped
        global _tick_running
        if stopped:
            return
        stopped = True
        _tick_running = False
        if _tick_thread and _tick_thread.is_alive():
            _tick_thread.join(timeout=2.0)
        if _ctrl and not _ctrl._closed:
            _ctrl.close()

    def handle_signal(signum, _frame):
        # Do not swallow SIGINT: interrupt Dash's blocking server loop so its
        # finally block can run the orderly controller shutdown below.
        if signum == signal.SIGINT:
            raise KeyboardInterrupt
        raise SystemExit(128 + signum)

    import atexit
    atexit.register(shutdown)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, handle_signal)
    try:
        app.run(host=options.host, port=options.port, debug=options.debug, use_reloader=False)
    finally:
        shutdown()


if __name__ == "__main__":
    main()
