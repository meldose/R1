"""The IWIS skills as chat tools of the dashboard's existing ChatAgent (g1_agent/chat.py).

* Every skill becomes a ``g1_agent.chat.Tool``; the OpenAI chat, the Codex router
  (codex_chat.py, which offers ``agent.tools`` as dynamic tools) and the local command parser
  all call the same ``IwisApp.request``.  The LLM only picks the skill and its arguments;
  motion and process control stay in deterministic Python.
* Tools run with tier "safe" (listed in the inspector's agent-access switches, so each can be
  switched off) and ask for the operator's confirmation themselves - through the dashboard's
  confirmation modal - whenever the target is the physical robot.
* The chat's situation line gets the authoritative IWIS state with every turn, so the model
  never has to rely on the conversation for the physical state.
* Without a language model (off-robot, no API key, Codex down) an EN/DE command parser maps
  the common operator phrases onto the same tools.
"""
from __future__ import annotations

import re
from types import SimpleNamespace
from typing import Any

IWIS_PROMPT = """

IWIS machine tending (this deployment): you load and unload the iwis testing machine (Prüfautomat) with SDO \
connectors. Input tray (untested, on your left) and output tray (tested, on your right) have 40 positions each \
(slot 1..40). The process is: pick a connector, orient it pins up, insert it into the keyed fixture, release, withdraw \
your hand, press the green start button, wait for the test result (OK or NIO), remove an OK connector and place it in \
the output tray. NIO parts are removed by the machine itself.
- Use the iwis_* tools for all of this; never move the arm with other tools for an IWIS step. Composite tools \
(iwis_run_cycle, iwis_run_tray) run a whole sequence by themselves; do not call the single steps one by one for them.
- The physical truth is the IWIS state in your situation line and iwis_get_status, not the conversation. "It" usually \
means the connector in your hand.
- A tool result "simulated" means nothing moved physically: say so. "unverified" or "refused" is not success: say what \
is missing. "started" means it runs in the background and its result is reported later.
- For "what went wrong" call iwis_explain_last_error. For stop requests call iwis_stop at once."""

SLOT_RE = re.compile(r"(?:position|pos\.?|slot|platz|nummer|nr\.?|number|no\.?|#)\s*(\d{1,2})\b", re.I)
LEFT_RE = re.compile(r"\b(left|linke[nmrs]?|links)\b", re.I)
RIGHT_RE = re.compile(r"\b(right|rechte[nmrs]?|rechts)\b", re.I)


def _slot(text: str) -> int | None:
    m = SLOT_RE.search(text)
    if m and 1 <= int(m.group(1)) <= 40:
        return int(m.group(1))
    return None


def _hand(text: str) -> str | None:
    # "the output tray on the right" is not a hand: only words next to hand / Hand / arm count.
    near = re.search(r"\b(\w+)\s+(hand|arm)\b", text, re.I)
    if near:
        if LEFT_RE.match(near.group(1)):
            return "left"
        if RIGHT_RE.match(near.group(1)):
            return "right"
    return None


def _with(params: dict[str, Any], **extra: Any) -> dict[str, Any]:
    return {**params, **{k: v for k, v in extra.items() if v is not None}}


def parse_iwis(text: str, app: Any = None) -> list[tuple[str, dict[str, Any]]]:
    """Operator phrases (English / German) -> IWIS tool calls.  [] when nothing matches."""
    t = " ".join((text or "").strip().split())
    low = t.lower()
    if not low:
        return []
    hand = _hand(t)
    slot = _slot(t)
    hp = {"hand": hand} if hand else {}

    def has(pattern: str) -> bool:
        return re.search(pattern, low, re.I) is not None

    if has(r"\b(stop|stopp|halt|abbrechen|abbruch|anhalten|hör auf|hoer auf)\b"):
        return [("iwis_stop", {})]
    if has(r"\b(pause|pausier\w*|unterbrech\w*)\b"):
        return [("iwis_pause", {})]
    if has(r"\b(resume|continue|weiter|weitermachen|fortsetzen|fortfahren|mach weiter)\b"):
        return [("iwis_resume", {})]
    if has(r"\b(acknowledge|quittier\w*)\b"):
        return [("iwis_acknowledge_faults", {})]
    if has(r"(what went wrong|what happened|why did|why didn|was ist schief|was lief schief|was ist passiert|warum|wieso)"):
        return [("iwis_explain_last_error", {})]
    mode = re.search(r"\b(simulation|teach|step|schritt|automatic|automatik)\w*\s*(mode|modus|betrieb)", low)
    if mode:
        word = mode.group(1)
        value = {"schritt": "STEP", "automatik": "AUTOMATIC"}.get(word, word.upper())
        return [("iwis_set_mode", {"mode": value})]
    if has(r"(calibrat|kalibrier)"):
        return [("iwis_get_calibration_status", {})]
    if has(r"\b(skills?|fähigkeiten|faehigkeiten)\b"):
        return [("iwis_list_skills", {})]
    if has(r"(machine|maschine|prüfautomat|pruefautomat|automat)\b.*\b(state|status|zustand|ready|bereit|doing|macht)"):
        return [("iwis_get_machine_state", {})]
    side = "output" if has(r"(output|ausgabe|ablage|tested tray|rechte schale)") else "input"
    if has(r"(scan|erfass|abtast|durchsuch)\w*.*(tray|schale|tablett)"):
        return [("iwis_scan_tray", {"side": side})]
    if has(r"(which|welche|free|freie|available|verfügbar|verfuegbar|occupied|belegt).*(position|slot|platz|plätze|plaetze)"
           r"|(tray|schale|tablett)\s*(state|status|zustand|belegung)"):
        return [("iwis_get_tray_state", {"side": side})]
    if has(r"(entire|whole|complete|full|all|ganze|gesamte|komplette|alle)\w*\s+(\w+\s+)?(tray|schale|tablett|connectors|bauteile)"
           r"|(process|bearbeite|abarbeiten)\w*\s+(the\s+|die\s+)?(tray|schale)"):
        return [("iwis_run_tray", hp)]
    if has(r"\b(repeat|wiederhol\w*)\b|(complete|whole|full|entire|kompletten|ganzen|gesamten|vollständigen)\s+(process|cycle|zyklus|prozess|ablauf|vorgang)"
           r"|\brun\s+(a|one|the)?\s*cycle|\bzyklus\b"):
        return [("iwis_run_cycle", hp)]
    if has(r"\b(wait|warte)\w*\b.*(test|finish|fertig|done|ende|abgeschlossen|result|ergebnis)"):
        return [("iwis_wait_for_test_completion", {})]
    if has(r"(press|push|hit|drück|drueck|druck|betätig|betaetig)\w*.*(button|knopf|taster|start)|\bstart\s+the\s+test|starte?\s+den\s+test|test\s+starten"):
        return [("iwis_press_start_button", {})]
    if has(r"(move|take|pull|get|zieh|nimm|bewege?)\w*\s.*(hand|arm)\s.*(away|out|back|weg|zurück|zurueck|heraus|raus)"
           r"|\b(retract|withdraw|zurückziehen|zurueckziehen)\b|hand\s+weg"):
        return [("iwis_retract_from_machine", hp)]
    if has(r"(remove|take out|extract|unload|entnimm|entnehm|herausnehm|ausräum|ausraeum|entlad)\w*") or \
            has(r"nimm\b.*\b(heraus|raus)\b") or has(r"(take|get|hol)\w*\b.*\b(tested|geprüfte|gepruefte)"):
        return [("iwis_remove_connector", hp)]
    if has(r"(verify|check|prüf|pruef|kontrollier)\w*.*(insert|einges|sitzt|seated|fixture)"):
        return [("iwis_verify_insertion", {})]
    if has(r"(verify|check|kontrollier|prüfe den griff|pruefe den griff)\w*.*(grasp|grip|griff|holding|hältst|haeltst|hand)"):
        return [("iwis_verify_grasp", hp)]
    if has(r"(insert|einleg|einsetz|einsteck|stecke?\b.*\bein\b|lege?\b.*\bein\b|setze?\b.*\bein\b|put\b.*\binto\b|load)"):
        holding = None
        if app is not None:
            h = hand or app.settings["default_hand"]
            holding = app.domain.state.holding(h)
        if app is not None and holding is None:
            return [("iwis_load_machine", _with(hp, slot=slot))]
        return [("iwis_insert_connector", hp)]
    if has(r"(place|put|lay|set|leg|ablegen|setz|stell)\w*.*(output|ausgabe|ablage|tray|schale|tablett)"):
        return [("iwis_place_connector", _with(hp, slot=slot))]
    if has(r"(orient|turn|rotate|dreh|ausricht|wende)\w*.*(pin|connector|bauteil|stecker|up|oben)"):
        return [("iwis_orient_connector", hp)]
    if has(r"\b(release|let go|loslassen|lass\b.*\blos)\b"):
        return [("iwis_release_connector", hp)]
    if has(r"(open|öffne|oeffne)\w*\s.*\bhand\b"):
        return [("iwis_open_hand", hp)]
    if has(r"(close|schließ|schliess)\w*\s.*\bhand\b"):
        return [("iwis_close_hand", hp)]
    if has(r"(pinch|two.finger|zwei.finger|präzisions|praezisions)"):
        return [("iwis_set_grasp_type", _with(hp, grasp_type="pinch_two_finger"))]
    if has(r"\b(pick|grab|grasp|take|greif|nimm|hol|aufnehm)\w*"):
        return [("iwis_pick_connector", _with(hp, slot=slot))]
    if has(r"\b(home|grundstellung|ausgangsposition|grundposition|ruheposition)\b"):
        return [("iwis_home", hp)]
    if has(r"\b(status|zustand|state|what are you doing|was machst du|current step|aktueller schritt|process step|prozessschritt)\b"):
        return [("iwis_get_status", {})]
    return []


def chat_call(dash: Any, app: Any, name: str, args: dict[str, Any]) -> tuple[bool, str]:
    spec = app.registry[name]
    try:
        params = spec.validate(args)
    except ValueError as exc:
        return False, str(exc)
    confirmed = False
    if app.needs_confirmation(name, params):
        confirm = getattr(dash, "confirm_prompt", None)
        if confirm is None:
            return False, "this needs the operator's confirmation, which is not possible here"
        if not confirm(name, SimpleNamespace(reason=app.confirm_text(name, params))):
            return False, "the operator declined"
        confirmed = True
    try:
        out = app.request(name, params, requester="chat", confirmed=confirmed, wait=float(app.settings["chat_wait_s"]))
    except ValueError as exc:
        return False, str(exc)
    ok = bool(out.get("ok")) and out.get("outcome") in ("success", "running")
    return ok, str(out.get("line") or out.get("message"))


def install(dash: Any, app: Any) -> bool:
    """Adds the IWIS tools to the dashboard's ChatAgent.  False when the agent is not one."""
    agent = getattr(dash, "agent", None)
    if agent is None or not isinstance(getattr(agent, "tools", None), dict) or not hasattr(agent, "_call_tool"):
        return False
    from g1_agent import chat as chat_module
    from g1_agent.chat import Tool

    if IWIS_PROMPT.strip() not in chat_module.SYSTEM_PROMPT:
        chat_module.SYSTEM_PROMPT = chat_module.SYSTEM_PROMPT + IWIS_PROMPT

    for spec in app.registry.values():
        if not spec.chat:
            continue

        def run(_name: str = spec.name, **kwargs: Any) -> tuple[bool, str]:
            return chat_call(dash, app, _name, kwargs)

        description = spec.description
        if spec.kind not in ("read", "control"):
            description += " (Implementation status is reported by iwis_list_skills; refused if not ready.)"
        agent.tools[spec.name] = Tool(spec.name, description, run, parameters=dict(spec.params),
                                      required=tuple(spec.required), tier="read" if spec.kind == "read" else "safe")

    if not getattr(agent, "_iwis_local", False):
        original_local = agent._local_turn

        def local_turn(text: str, facts: list, results: list, model_failed: bool = False) -> str:
            commands = parse_iwis(text, app)
            if commands:
                for name, params in commands:
                    agent._call_tool(name, params, results)
                return agent._after_tools(results)
            return original_local(text, facts, results, model_failed)

        agent._local_turn = local_turn
        original_situation = agent._situation_line

        def situation() -> str:
            try:
                base_line = original_situation()
            except Exception:
                base_line = ""
            return " ".join(x for x in (base_line, app.chat_situation()) if x)

        agent._situation_line = situation
        agent._iwis_local = True
    return True
