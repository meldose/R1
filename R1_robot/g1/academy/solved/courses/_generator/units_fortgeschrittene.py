"""Fortgeschrittenen-Kurs (3 Tage).  Wird von build.py gelesen."""
from build import C, Course, Day, M, Unit, box, code, img, table, ul
from units_einsteiger import GANTRY

RUNTIME = ["sdk_wrapper.py", "util.py", "slam_util.py", "ollama_api_util.py", "visualizations/zmp_viz.py", "yolov8s-world.pt"]

SAFETY_MOVE = ["Freie Fläche, niemand im Laufweg, eine zweite Person mit Fernbedienung.",
               "Immer nur eine Gruppe steuert den Roboter – die anderen arbeiten lesend.",
               "Jede Bewegungsfunktion endet in <code>finally: g1.loco_stop()</code>."]

# ==========================================================================
# TAG 1 – Entwicklungswerkzeuge und Robotersteuerung
# ==========================================================================
A1_01 = Unit(
    nr="01", slug="wiederholung_grundlagen", titel="Kompakte Wiederholung der Grundlagen",
    dauer="45 min", typ="Theorie + Praxis",
    kurz="Unitree G1, Entwicklungsumgebung und SDK-Wrapper in einer Stunde wieder auf Stand bringen.",
    lernziele=["Hardware, Software-Schichten und Betriebsmodi des G1 abrufen können.",
               "Die Entwicklungsumgebung (JupyterHub, Terminal, Codex) sicher bedienen.",
               "Mit dem SDK-Wrapper Zustand lesen sowie Ton und Licht ansteuern."],
    wissen=[
        ("Der G1 auf einen Blick", table(["Thema", "Kurzfassung"], [
            ["Gelenke", "29 Körpergelenke: Beine 0–11, Hüfte 12–14, linker Arm 15–21, rechter Arm 22–28; Dex3-Hände mit je 7 Gelenken"],
            ["Sensoren", "IMU, Livox Mid-360 LiDAR, RealSense D435i, Mikrofone, Akku-BMS"],
            ["Rechner", "Mainboard 192.168.123.161 (Gangregler „AI Sport“, FSM); Jetson 192.168.123.164 (euer Code, ROS 2 Humble)"],
            ["Kommunikation", "DDS (CycloneDDS) über <code>eth0</code>; Unitree-Topic <code>rt/x</code> = ROS-2-Topic <code>/x</code>"],
            ["Modi", "zero_torque (0) → damp (1) → prepare (4) → walk (500/501); zurück immer über damp"],
        ])),
        ("Arbeitsumgebung", table(["Werkzeug", "Wofür"], [
            ["JupyterHub (<code>:8000</code>)", "Notebooks und Terminal im Browser, eigenes Konto pro Person"],
            ["<code>academy-selftest</code>", "prüft SDK, ROS 2, Schlüssel, Piper, Ollama"],
            ["<code>codex</code> / <code>claude</code>", "KI-Coding-Assistenten im Terminal (Einheit 03)"],
            ["<code>sdk_wrapper.G1</code>", "Academy-Wrapper, ein Objekt pro Kernel"],
        ])),
    ],
    aufgabe=[ul(["Umgebung prüfen.", "In drei Zellen: verbinden, Zustand lesen, Ansage + Licht.",
                 "Ein Mini-Quiz zu Modi und Gelenknummern lösen."])],
    sicherheit=["Diese Einheit bewegt den Roboter nicht."],
    notebook=[
        M("# Kompakte Wiederholung"),
        C("!academy-selftest"),
        M("## Aufgabe 1 – verbinden und Zustand lesen\nGebt FSM-ID, Akkustand und die IMU-Lage (roll, pitch, yaw in Grad) aus."),
        C('''
            import math, time
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            print("FSM:", g1.get_fsm())
            print("Akku:", g1.get_battery()["bms"]["soc"], "%")
            roll, pitch, yaw = (math.degrees(w) for w in g1.get_imus()["rpy"])
            print(f"IMU: roll {roll:.1f}°, pitch {pitch:.1f}°, yaw {yaw:.1f}°")
        ''', '''
            import math, time
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            # TODO: FSM, Akkustand (g1.get_battery()["bms"]["soc"]) und IMU-Lage in Grad ausgeben
            # Tipp: g1.get_imus()["rpy"] liefert (roll, pitch, yaw) in rad
        '''),
        M("## Aufgabe 2 – Ansage und Licht\nDer Roboter sagt den Akkustand auf Deutsch an; das Licht ist grün bei > 50 %, sonst orange."),
        C('''
            soc = g1.get_battery()["bms"]["soc"]
            g1.set_headlight("green" if soc > 50 else "orange", intensity=80, duration_s=5)
            g1.say(f"Akku bei {soc} Prozent.", language="DE", volume=80)
        ''', '''
            soc = g1.get_battery()["bms"]["soc"]
            # TODO: Lichtfarbe abhängig vom Akkustand, dann Ansage auf Deutsch
        '''),
        M("""
            ## Aufgabe 3 – Quiz
            1. In welcher Reihenfolge schaltet ihr von zero_torque in den Laufmodus? **Antwort:**
            2. Welche Gelenknummer hat der rechte Ellbogen? **Antwort:**
            3. Warum darf es nur ein `G1`-Objekt pro Kernel geben? **Antwort:**
        """),
    ],
)

A1_02 = Unit(
    nr="02", slug="sdk_wrapper_vertiefung", titel="Wiederholung und Vertiefung des SDK-Wrappers",
    dauer="75 min", typ="Praxis",
    kurz="Den Wrapper erkunden, verstehen was darunter passiert, und eigene Programme sauber strukturieren.",
    lernziele=["Methoden und Signaturen des Wrappers programmatisch erkunden.",
               "Nachvollziehen, welche SDK-Aufrufe eine Wrapper-Methode auslöst.",
               "Eigene Programme als Modul mit Klasse, Logging und Sicherheits-Kontextmanager strukturieren.",
               "Ein Skript mit Kommandozeilenargumenten bauen und im Terminal starten."],
    wissen=[
        ("Wrapper und SDK", "<p><code>G1</code> kapselt das Unitree-SDK: <code>LocoClient</code> (Modi, Laufen), <code>AudioClient</code> (Ton, Licht), "
         "<code>G1ArmActionClient</code> (Gesten), DDS-Publisher/Subscriber für <code>rt/lowstate</code>, <code>rt/arm_sdk</code>, <code>rt/dex3/*</code> und RPC für SLAM. "
         "Mit <code>inspect</code> lässt sich jede Methode bis auf den SDK-Aufruf zurückverfolgen.</p>"),
        ("Eigene Programme strukturieren", ul([
            "<strong>Komposition statt Vererbung:</strong> eine eigene Klasse <em>hat</em> ein <code>G1</code>-Objekt.",
            "<strong>Eine Verantwortung pro Funktion:</strong> lesen, entscheiden, handeln getrennt halten.",
            "<strong>Sicherer Abschluss:</strong> ein Kontextmanager, der bei jedem Fehler stoppt (<code>loco_stop</code>, <code>release_arms</code>).",
            "<strong>Logging statt print:</strong> Zeitstempel und Ebenen (INFO, WARNING).",
            "<strong>Konfiguration von außen:</strong> <code>argparse</code> für Schnittstelle, Lautstärke, Texte.",
        ]) + code('''
            from contextlib import contextmanager

            @contextmanager
            def sicher(g1):
                try:
                    yield g1
                finally:
                    g1.loco_stop()      # was auch passiert: anhalten
                    g1.release_arms()   # und Arme zurückgeben
        ''')),
    ],
    aufgabe=[ul(["Methoden des Wrappers auflisten und nach Gruppen ordnen.",
                 "Den Quelltext von <code>set_headlight</code> lesen und den SDK-Aufruf finden.",
                 "Ein Modul <code>assistent.py</code> mit Klasse <code>Assistent</code> schreiben.",
                 "Das Modul als Kommandozeilenprogramm im Terminal starten."])],
    sicherheit=["Diese Einheit spricht und schaltet Licht, bewegt den Roboter aber nicht."],
    notebook=[
        M("# Den SDK-Wrapper vertiefen"),
        C('''
            import inspect
            import sdk_wrapper
            from sdk_wrapper import G1
        '''),
        M("## Aufgabe 1 – alle öffentlichen Methoden\nListet alle öffentlichen Methoden von `G1` (ohne `_`) mit ihrer Signatur auf."),
        C('''
            methoden = [(name, inspect.signature(f)) for name, f in inspect.getmembers(G1, inspect.isfunction)
                        if not name.startswith("_")]
            print(len(methoden), "Methoden")
            for name, sig in methoden:
                print(f"{name}{sig}")
        ''', '''
            # TODO: inspect.getmembers(G1, inspect.isfunction) filtern (kein "_" am Anfang),
            #       Anzahl und jede Methode mit inspect.signature(...) ausgeben
        '''),
        M("## Aufgabe 2 – nach Gruppen ordnen\nOrdnet die Methoden per Namensmuster Gruppen zu (z. B. `get_` → Lesen, `_mode` → Modi, `dex3` → Hand, `slam`/`nav`/`map` → SLAM)."),
        C('''
            from collections import defaultdict

            MUSTER = {"Lesen": ("get_",), "Modi": ("_mode", "fsm"), "Laufen": ("loco_",), "Hand": ("dex3", "finger", "hand"),
                      "Arm": ("arm", "ll_joint", "ik_", "teach", "repeat"), "SLAM": ("slam", "nav", "mapping", "relocate", "point"),
                      "Ton/Licht": ("say", "headlight")}
            gruppen = defaultdict(list)
            for name, _ in methoden:
                gruppe = next((g for g, m in MUSTER.items() if any(x in name for x in m)), "Sonstiges")
                gruppen[gruppe].append(name)
            for g, namen in gruppen.items():
                print(f"{g:10s} ({len(namen)}): {', '.join(namen[:8])}{' …' if len(namen) > 8 else ''}")
        ''', '''
            from collections import defaultdict

            MUSTER = {"Lesen": ("get_",), "Modi": ("_mode", "fsm"), "Laufen": ("loco_",), "Hand": ("dex3", "finger", "hand"),
                      "Arm": ("arm", "ll_joint", "ik_", "teach", "repeat"), "SLAM": ("slam", "nav", "mapping", "relocate", "point"),
                      "Ton/Licht": ("say", "headlight")}
            gruppen = defaultdict(list)
            # TODO: jede Methode der ersten passenden Gruppe zuordnen (sonst "Sonstiges") und ausgeben
        '''),
        M("## Aufgabe 3 – unter die Haube schauen\nZeigt den Quelltext von `G1.set_headlight`. Welcher SDK-Client und welche Methode setzen am Ende die Farbe? (Tipp: sucht nach `LedControl`.)"),
        C('''
            print(inspect.getsource(G1.set_headlight))
            print(inspect.getsource(sdk_wrapper._HeadlightThread))
        ''', '''
            # TODO: Quelltext von G1.set_headlight ausgeben, dann den der Thread-Klasse, die dort verwendet wird
        '''),
        M("**Antwort:** _Welcher Client, welche Methode, wie oft wird gesendet?_"),
        M("""
            ## Aufgabe 4 – ein eigenes Modul
            Schreibt `assistent.py` mit
            - einer Klasse `Assistent`, die ein `G1` besitzt (Komposition),
            - Methoden `status()` (dict mit FSM und Akku) und `melden()` (Status ansagen, Licht nach Akku),
            - einem Kontextmanager `sicher()` (stoppt bei jedem Ende),
            - Logging und `argparse` (`--iface`, `--lautstaerke`).
        """),
        C('''
            %%writefile assistent.py
            """Kleiner Status-Assistent für den G1 – Beispiel für eine saubere Programmstruktur."""
            import argparse
            import logging
            from contextlib import contextmanager

            from sdk_wrapper import G1

            log = logging.getLogger("assistent")


            class Assistent:
                def __init__(self, iface="eth0", lautstaerke=80):
                    self.g1 = G1(iface=iface, domain_id=0)
                    self.lautstaerke = lautstaerke

                def status(self):
                    fsm = self.g1.get_fsm() or {}
                    soc = (self.g1.get_battery() or {}).get("bms", {}).get("soc")
                    return {"fsm": fsm.get("id"), "akku": soc}

                def melden(self):
                    s = self.status()
                    log.info("Status: %s", s)
                    farbe = "green" if (s["akku"] or 0) > 50 else "orange"
                    self.g1.set_headlight(farbe, intensity=70, duration_s=5)
                    self.g1.say(f"Modus {s['fsm']}, Akku {s['akku']} Prozent.", language="DE", volume=self.lautstaerke)
                    return s

                @contextmanager
                def sicher(self):
                    try:
                        yield self
                    except Exception:
                        log.exception("Fehler – Roboter wird gestoppt")
                        raise
                    finally:
                        self.g1.loco_stop()


            def main():
                parser = argparse.ArgumentParser(description=__doc__)
                parser.add_argument("--iface", default="eth0")
                parser.add_argument("--lautstaerke", type=int, default=80)
                args = parser.parse_args()
                logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
                with Assistent(args.iface, args.lautstaerke).sicher() as a:
                    a.melden()


            if __name__ == "__main__":
                main()
        ''', '''
            %%writefile assistent.py
            """Kleiner Status-Assistent für den G1 – Beispiel für eine saubere Programmstruktur."""
            import argparse
            import logging
            from contextlib import contextmanager

            from sdk_wrapper import G1

            log = logging.getLogger("assistent")


            class Assistent:
                def __init__(self, iface="eth0", lautstaerke=80):
                    ...   # TODO: G1-Objekt erzeugen und Lautstärke merken

                def status(self):
                    ...   # TODO: {"fsm": <id>, "akku": <soc>} zurückgeben

                def melden(self):
                    ...   # TODO: Status loggen, Licht nach Akku, Ansage auf Deutsch, Status zurückgeben

                @contextmanager
                def sicher(self):
                    ...   # TODO: try/yield/except(loggen + weiterwerfen)/finally(loco_stop)


            def main():
                parser = argparse.ArgumentParser(description=__doc__)
                # TODO: --iface (Standard eth0) und --lautstaerke (int, Standard 80)
                args = parser.parse_args()
                logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
                # TODO: mit Assistent(...).sicher() als a: a.melden()


            if __name__ == "__main__":
                main()
        '''),
        M("""
            ## Aufgabe 5 – im Terminal starten
            Öffnet ein Terminal in diesem Ordner und startet `python3 assistent.py --lautstaerke 60`.
            Es läuft in einem **eigenen Prozess** – daher darf es dort ein eigenes `G1` geben, ohne das Notebook zu stören.
        """),
        C("!python3 assistent.py --help"),
    ],
)

A1_03 = Unit(
    nr="03", slug="codex_vibe_coding", titel="Codex und Vibe Coding",
    dauer="75 min", typ="Theorie + Praxis",
    kurz="Roboterprogramme mit KI-Coding-Agenten erstellen, anpassen – und verantwortungsvoll prüfen.",
    lernziele=["Arbeitsweise von KI-Coding-Agenten (Codex, Claude Code) verstehen.",
               "Gute Prompts mit Kontext, Randbedingungen und Abnahmekriterien schreiben.",
               "Generierten Code systematisch prüfen, bevor er den Roboter steuert.",
               "Mit dem Agenten iterativ ein Programm erweitern."],
    wissen=[
        ("Was ist ein KI-Coding-Agent?", "<p>Ein Agent wie <strong>Codex</strong> (OpenAI) oder <strong>Claude Code</strong> (Anthropic) liest Dateien, "
         "schreibt Code, führt Befehle aus und korrigiert sich anhand der Ergebnisse – im Terminal, in eurem Ordner. "
         "<em>Vibe Coding</em> heißt: Ihr beschreibt, <em>was</em> ihr wollt, der Agent schreibt das <em>Wie</em>.</p>"
         + table(["Stärken", "Risiken"], [
             ["schnell lauffähige Prototypen, Dashboards, Hilfsskripte", "erfundene Methoden, falsche Parameter, unbemerkte Annahmen"],
             ["erklärt fremden Code, findet Fehler", "kennt eure Sicherheitsregeln nur, wenn ihr sie nennt"],
             ["mühsame Fleißarbeit (Plots, Parser, UIs)", "Code „funktioniert“, aber steuert den Roboter unerwartet"],
         ])),
        ("Gute Prompts", ul([
            "<strong>Kontext:</strong> welche Dateien (<code>sdk_wrapper.py</code>), welche Methoden, welche Schnittstelle (<code>eth0</code>).",
            "<strong>Randbedingungen:</strong> ein <code>G1</code> pro Prozess, keine Bewegungsbefehle, Port, Sprache.",
            "<strong>Abnahmekriterien:</strong> woran ihr erkennt, dass es fertig ist.",
            "<strong>Schritte:</strong> „Erst lesen und einen Plan zeigen, dann schreiben, nichts gegen den Roboter ausführen.“",
        ]) + code('''
            Lies sdk_wrapper.py (Klasse G1). Schreibe status_ansage.py:
            - genau ein G1(iface="eth0", domain_id=0)
            - liest FSM (g1.get_fsm()) und Akku (g1.get_battery()["bms"]["soc"])
            - Licht: grün > 50 %, orange 20–50 %, rot < 20 % (g1.set_headlight, 5 s)
            - Ansage auf Deutsch mit g1.say(..., language="DE")
            - KEINE Modus-, Lauf-, Arm- oder Handbefehle
            - Start nur unter if __name__ == "__main__"
            Zeig mir zuerst den Plan. Führe nichts gegen den Roboter aus.
        ''', "text")),
        ("Code-Review-Checkliste", ul([
            "Werden nur Methoden verwendet, die es in <code>G1</code> wirklich gibt? (<code>grep</code>, <code>help()</code>)",
            "Gibt es Bewegungsbefehle, die nicht verlangt waren?",
            "Endet jede Bewegung sicher (<code>finally</code>)?",
            "Stimmen Ports, Schnittstelle, Sprache?",
            "Erst mit dem Trainer gegen den Roboter starten.",
        ])),
        ("Die Werkzeuge hier", table(["Befehl", "Hinweis"], [
            ["<code>codex</code>", "interaktiv im Terminal; ist mit dem Lab-Schlüssel angemeldet"],
            ["<code>codex exec --full-auto \"…\"</code>", "eine Aufgabe ohne Rückfragen ausführen"],
            ["<code>claude</code>", "Claude Code; beim ersten Start mit eigenem Konto anmelden"],
        ])),
    ],
    aufgabe=[ul(["Mit Codex <code>status_ansage.py</code> erzeugen lassen.", "Den Code mit der Checkliste prüfen.",
                 "Iterieren: Kommandozeilenargumente und eine Wiederholung im Minutentakt ergänzen lassen.",
                 "Ergebnis mit der Referenzlösung vergleichen."])],
    sicherheit=["KI-Code ist ein Entwurf: erst lesen, dann ausführen.",
                "Keine Bewegungsbefehle in dieser Einheit. Lasst den Agenten nichts selbstständig gegen den Roboter ausführen."],
    notebook=[
        M("""
            # Codex und Vibe Coding

            Ihr arbeitet hauptsächlich im **Terminal**: *File → New → Terminal*, dann `cd ~/academy/tag_1`.
        """),
        M("""
            ## Aufgabe 1 – Codex starten
            Startet im Terminal `codex` und gebt den Prompt aus der Intro-Seite ein (Abschnitt „Gute Prompts“).
            Bestätigt die Dateiänderung erst, wenn ihr den Plan gelesen habt.

            Alternativ ohne Rückfragen direkt aus dem Notebook:
        """),
        C('''
            !codex exec --full-auto --skip-git-repo-check "Lies sdk_wrapper.py (Klasse G1). Schreibe status_ansage.py: genau ein G1(iface='eth0', domain_id=0); liest FSM mit g1.get_fsm() und Akku mit g1.get_battery()['bms']['soc']; Licht grün über 50 Prozent, orange 20 bis 50, rot darunter (g1.set_headlight, 5 s); Ansage auf Deutsch mit g1.say(..., language='DE'); keine Modus-, Lauf-, Arm- oder Handbefehle; Start nur unter if __name__ == '__main__'. Führe das Skript nicht aus."
        ''', '''
            # TODO: Entweder im Terminal "codex" interaktiv nutzen,
            #       oder hier mit !codex exec --full-auto --skip-git-repo-check "<euer Prompt>"
        '''),
        M("## Aufgabe 2 – prüfen\nZeigt die Datei an und prüft automatisch, ob nur existierende `G1`-Methoden verwendet werden und keine Bewegungsbefehle vorkommen."),
        C('''
            import re
            from sdk_wrapper import G1

            quelltext = open("status_ansage.py", encoding="utf-8").read()
            print(quelltext)

            aufrufe = set(re.findall(r"g1\\.(\\w+)\\(", quelltext))
            unbekannt = sorted(a for a in aufrufe if not hasattr(G1, a))
            verboten = sorted(a for a in aufrufe if re.search(r"mode|loco|arm|joint|dex3|hand|nav|teach|repeat|ik_", a))
            print("Verwendete g1-Methoden:", sorted(aufrufe))
            print("Gibt es nicht:", unbekannt or "keine")
            print("Bewegungs-/Modusbefehle:", verboten or "keine")
        ''', '''
            import re
            from sdk_wrapper import G1

            quelltext = open("status_ansage.py", encoding="utf-8").read()
            print(quelltext)
            # TODO: alle Aufrufe der Form g1.<name>( finden (re.findall),
            #       melden, welche es in G1 nicht gibt (hasattr) und welche nach Bewegung/Modus aussehen
        '''),
        M("""
            **Checkliste** (abhaken durch Ersetzen von `[ ]` durch `[x]`):
            - [ ] nur existierende Methoden
            - [ ] keine Bewegungs-/Modusbefehle
            - [ ] genau ein `G1`
            - [ ] Start nur unter `if __name__ == "__main__"`
        """),
        M("## Aufgabe 3 – ausführen\nNach der Prüfung, mit Absprache im Raum:"),
        C("!python3 status_ansage.py"),
        M("""
            ## Aufgabe 4 – iterieren
            Bittet den Agenten: *„Ergänze argparse mit `--intervall` (Sekunden, Standard 0 = einmal). Bei > 0 wiederholt das Skript die Meldung, bis Strg+C gedrückt wird.“*
            Prüft erneut mit Aufgabe 2. **Beobachtung:** Was hat der Agent gut gemacht, was musstet ihr korrigieren?
        """),
        M("## Referenzlösung (zum Vergleich)"),
        C('''
            %%writefile status_ansage_referenz.py
            """Sagt Modus und Akkustand an und zeigt den Akku über die Lichtfarbe."""
            import argparse
            import time

            from sdk_wrapper import G1


            def farbe(soc):
                return "green" if soc > 50 else ("orange" if soc >= 20 else "red")


            def melden(g1):
                fsm = (g1.get_fsm() or {}).get("id")
                soc = g1.get_battery()["bms"]["soc"]
                g1.set_headlight(farbe(soc), intensity=80, duration_s=5)
                g1.say(f"Modus {fsm}. Akku {soc} Prozent.", language="DE", volume=80)
                print(f"FSM {fsm}, Akku {soc} %")


            if __name__ == "__main__":
                parser = argparse.ArgumentParser(description=__doc__)
                parser.add_argument("--intervall", type=float, default=0, help="Sekunden zwischen Meldungen, 0 = einmal")
                args = parser.parse_args()
                g1 = G1(iface="eth0", domain_id=0)
                time.sleep(1)
                try:
                    while True:
                        melden(g1)
                        if args.intervall <= 0:
                            break
                        time.sleep(args.intervall)
                except KeyboardInterrupt:
                    pass
        ''', '''
            # Die Referenzlösung erhaltet ihr nach der Übung.
        '''),
    ],
)

A1_04 = Unit(
    nr="04", slug="dashboard_entwicklung", titel="Einführung in die Dashboard-Entwicklung",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="Eine eigene Weboberfläche mit Live-Roboterdaten und Steuerknöpfen bauen (Dash).",
    lernziele=["Aufbau einer Dash-App verstehen: Layout, Callbacks, Intervalle.",
               "Live-Daten des Roboters periodisch anzeigen.",
               "Knöpfe mit Roboteraktionen verbinden – thread-sicher und fehlertolerant.",
               "Ein Dashboard auf einem eigenen Port betreiben und im Browser öffnen."],
    wissen=[
        ("Dash in drei Bausteinen", table(["Baustein", "Zweck", "Beispiel"], [
            ["Layout", "was angezeigt wird", "<code>html.H1</code>, <code>html.Button</code>, <code>dcc.Graph</code>"],
            ["Callback", "Funktion, die auf Eingaben reagiert", "<code>@app.callback(Output(...), Input(...))</code>"],
            ["Intervall", "löst periodisch einen Callback aus", "<code>dcc.Interval(interval=1000)</code>"],
        ]) + code('''
            from dash import Dash, html, dcc, Input, Output

            app = Dash(__name__)
            app.layout = html.Div([html.H1("G1"), html.Div(id="akku"), dcc.Interval(id="takt", interval=1000)])

            @app.callback(Output("akku", "children"), Input("takt", "n_intervals"))
            def akku_anzeigen(_):
                return f"Akku: {g1.get_battery()['bms']['soc']} %"

            app.run(host="0.0.0.0", port=PORT)
        ''')),
        ("Regeln für Roboter-Dashboards", ul([
            "<strong>Ein G1 pro Prozess</strong>, beim Start erzeugt, von allen Callbacks gemeinsam genutzt.",
            "<strong>Lock</strong> um Roboteraufrufe (<code>threading.Lock</code>) – Dash bedient Anfragen parallel.",
            "<strong>try/except</strong> in jedem Callback: ein fehlgeschlagener Aufruf darf die App nicht beenden.",
            "<strong>Eigener Port:</strong> <code>kurs_util.dashboard_port()</code> → teilnehmer1 = 8101, teilnehmer2 = 8102, …",
            "Aufruf im Browser: <code>http://&lt;Roboter-IP&gt;:&lt;Port&gt;</code> – dieselbe IP wie JupyterHub.",
        ]) + img("ros2-dashboard.jpg", "Beispiel eines Roboter-Dashboards", "80%")),
    ],
    aufgabe=[ul(["Version 1: statisches Layout.", "Version 2: Live-Werte (FSM, Akku, IMU) jede Sekunde.",
                 "Version 3: Knöpfe für Ansage und Licht.", "Bonus: Verlaufsgraph der Neigung (pitch)."])],
    sicherheit=["Das Dashboard dieser Einheit enthält keine Bewegungsknöpfe.",
                "Beendet euer Dashboard nach der Übung (Strg+C im Terminal), damit der Port frei wird."],
    extras=["kurs_util.py"],
    notebook=[
        M("""
            # Dashboard-Entwicklung mit Dash

            Ihr schreibt `dashboard.py` in drei Ausbaustufen und startet es im **Terminal**. Jede Person hat einen eigenen Port:
        """),
        C('''
            import subprocess
            from kurs_util import dashboard_port

            PORT = dashboard_port()
            ip = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
            print("Euer Port:", PORT)
            print("Im Browser öffnen:", [f"http://{a}:{PORT}" for a in ip if not a.startswith("192.168.123.")])
        '''),
        M("## Version 1 – Layout\nTitel, eine Statuszeile und zwei Knöpfe („Ansage“, „Licht“) – noch ohne Funktion. Startet es im Terminal mit `python3 dashboard.py`, öffnet die Adresse, beendet mit Strg+C."),
        C('''
            %%writefile dashboard.py
            from dash import Dash, html

            from kurs_util import dashboard_port

            app = Dash(__name__)
            app.layout = html.Div([
                html.H1("G1 Dashboard"),
                html.Div("Status: –", id="status"),
                html.Button("Ansage", id="ansage"),
                html.Button("Licht", id="licht"),
            ])

            if __name__ == "__main__":
                app.run(host="0.0.0.0", port=dashboard_port(), debug=False)
        ''', '''
            %%writefile dashboard.py
            from dash import Dash, html

            from kurs_util import dashboard_port

            app = Dash(__name__)
            app.layout = html.Div([
                # TODO: Überschrift, Statuszeile (id="status"), Knöpfe "Ansage" (id="ansage") und "Licht" (id="licht")
            ])

            if __name__ == "__main__":
                app.run(host="0.0.0.0", port=dashboard_port(), debug=False)
        '''),
        M("""
            ## Version 2 + 3 – Live-Daten und Knöpfe
            Erweitert die App:
            - ein `G1` beim Start, ein `threading.Lock` für alle Roboteraufrufe,
            - `dcc.Interval` (1 s) → Statuszeile mit FSM, Akku, roll/pitch in Grad,
            - Knopf „Ansage“ → `g1.say("Hallo vom Dashboard", language="DE")`, Knopf „Licht“ → blaues Licht 3 s,
            - jeder Callback mit `try/except`, Fehlertext in der Statuszeile,
            - Bonus: Graph der letzten 60 pitch-Werte.
        """),
        C('''
            %%writefile dashboard.py
            import math
            import threading
            from collections import deque

            import plotly.graph_objects as go
            from dash import Dash, Input, Output, ctx, dcc, html

            from kurs_util import dashboard_port
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            lock = threading.Lock()
            pitch_verlauf = deque(maxlen=60)

            app = Dash(__name__)
            app.layout = html.Div(style={"fontFamily": "sans-serif", "maxWidth": "760px", "margin": "auto"}, children=[
                html.H1("G1 Dashboard"),
                html.Div("Status: –", id="status", style={"fontSize": "20px", "margin": "12px 0"}),
                html.Button("Ansage", id="ansage", style={"fontSize": "18px", "marginRight": "8px"}),
                html.Button("Licht", id="licht", style={"fontSize": "18px"}),
                html.Div(id="meldung", style={"color": "#555", "marginTop": "8px"}),
                dcc.Graph(id="pitch"),
                dcc.Interval(id="takt", interval=1000),
            ])


            @app.callback(Output("status", "children"), Output("pitch", "figure"), Input("takt", "n_intervals"))
            def status_aktualisieren(_):
                try:
                    with lock:
                        fsm = (g1.get_fsm() or {}).get("id")
                        soc = g1.get_battery()["bms"]["soc"]
                        roll, pitch, _yaw = g1.get_imus()["rpy"]
                    pitch_verlauf.append(math.degrees(pitch))
                    text = f"FSM {fsm} · Akku {soc} % · roll {math.degrees(roll):.1f}° · pitch {math.degrees(pitch):.1f}°"
                except Exception as exc:
                    text = f"Fehler beim Lesen: {exc}"
                fig = go.Figure(go.Scatter(y=list(pitch_verlauf), mode="lines"))
                fig.update_layout(title="pitch [°] – letzte 60 s", height=280, margin=dict(l=40, r=10, t=40, b=30))
                return text, fig


            @app.callback(Output("meldung", "children"), Input("ansage", "n_clicks"), Input("licht", "n_clicks"),
                          prevent_initial_call=True)
            def knopf(_a, _l):
                try:
                    with lock:
                        if ctx.triggered_id == "ansage":
                            g1.say("Hallo vom Dashboard.", language="DE", volume=80)
                            return "Ansage gesendet."
                        g1.set_headlight("blue", intensity=80, duration_s=3)
                        return "Licht blau für 3 s."
                except Exception as exc:
                    return f"Fehler: {exc}"


            if __name__ == "__main__":
                print(f"Dashboard auf Port {dashboard_port()}")
                app.run(host="0.0.0.0", port=dashboard_port(), debug=False)
        ''', '''
            %%writefile dashboard.py
            import math
            import threading
            from collections import deque

            import plotly.graph_objects as go
            from dash import Dash, Input, Output, ctx, dcc, html

            from kurs_util import dashboard_port
            from sdk_wrapper import G1

            # TODO: ein G1, ein Lock, ein deque(maxlen=60) für pitch

            app = Dash(__name__)
            app.layout = html.Div([
                # TODO: Überschrift, Statuszeile, zwei Knöpfe, Meldungszeile, dcc.Graph, dcc.Interval (1000 ms)
            ])


            # TODO: Callback 1 – Interval -> Statuszeile (FSM, Akku, roll/pitch in Grad) und pitch-Graph
            # TODO: Callback 2 – Knöpfe -> say bzw. set_headlight (ctx.triggered_id unterscheidet die Knöpfe)
            #       prevent_initial_call=True, try/except, Lock verwenden


            if __name__ == "__main__":
                app.run(host="0.0.0.0", port=dashboard_port(), debug=False)
        '''),
        M("Startet im Terminal: `cd ~/academy/tag_1 && python3 dashboard.py` und öffnet die Adresse aus der ersten Zelle. In Einheit 05 kommen Modus-Knöpfe dazu."),
    ],
)

A1_05 = Unit(
    nr="05", slug="betriebsmodi_programmatisch", titel="Betriebsmodi und praktische Aufgabe",
    dauer="60 min", typ="Praxis",
    kurz="Programmatischer, abgesicherter Moduswechsel mit Bestätigung und Zeitlimit.",
    lernziele=["Moduswechsel als Funktion mit Rückmeldung (Warten auf die FSM-ID) implementieren.",
               "Die sichere Modusleiter im Code erzwingen.",
               "Fehlerfälle (Zeitüberschreitung, unerlaubter Sprung) sauber behandeln.",
               "Den Moduswechsel mit KI-Hilfe in das eigene Dashboard integrieren."],
    wissen=[
        ("Befehl ≠ Zustand", "<p><code>g1.prepare_mode()</code> <em>sendet</em> nur den Wunsch. Ob der Roboter wirklich in prepare ist, "
         "zeigt erst <code>g1.get_fsm()</code>. Robuste Programme warten deshalb auf die Bestätigung – mit Zeitlimit.</p>"
         + table(["Modus", "Methode", "Erwartete FSM-ID"], [
             ["damp", "<code>damp_mode()</code>", "1"], ["prepare", "<code>prepare_mode()</code>", "4"],
             ["walk", "<code>walk_mode(waist_locked=False)</code>", "501 (500 bei gesperrter Hüfte)"],
         ])),
        ("Die Leiter im Code", "<p>Erlaubt sind nur Schritte <strong>eine Stufe nach oben</strong> oder <strong>jederzeit nach damp</strong>:</p>"
         + code('LEITER = ["damp", "prepare", "walk"]\n# damp -> prepare -> walk ;  * -> damp')
         + box(GANTRY, "warn")),
    ],
    aufgabe=[ul(["<code>warte_auf_fsm(ids, timeout)</code> schreiben.", "<code>wechsle_modus(ziel)</code> mit Leiter-Prüfung.",
                 "Die Leiter einmal hoch und zurück nach damp fahren.",
                 "Mit Codex Modus-Knöpfe ins Dashboard aus Einheit 04 einbauen."])],
    sicherheit=[GANTRY, "Nur eine Gruppe wechselt Modi. Fernbedienung bereit."],
    extras=["kurs_util.py"],
    notebook=[
        M("# Betriebsmodi programmatisch\n\n**Roboter am Gestell, Fernbedienung bereit, nur eure Gruppe steuert.**"),
        C('''
            import time
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            print(g1.get_fsm())
        '''),
        M("## Aufgabe 1 – auf einen Modus warten\n`warte_auf_fsm(erwartet, timeout_s)` fragt alle 0,2 s `get_fsm()` ab und gibt `True` zurück, sobald die ID in `erwartet` liegt – sonst nach Ablauf `False`."),
        C('''
            def aktuelle_fsm():
                return (g1.get_fsm() or {}).get("id")

            def warte_auf_fsm(erwartet, timeout_s=5.0):
                ende = time.time() + timeout_s
                while time.time() < ende:
                    if aktuelle_fsm() in erwartet:
                        return True
                    time.sleep(0.2)
                return False

            print("aktuell:", aktuelle_fsm())
        ''', '''
            def aktuelle_fsm():
                return (g1.get_fsm() or {}).get("id")

            def warte_auf_fsm(erwartet, timeout_s=5.0):
                ...   # TODO: bis timeout_s alle 0,2 s prüfen; True, sobald aktuelle_fsm() in erwartet

            print("aktuell:", aktuelle_fsm())
        '''),
        M("## Aufgabe 2 – `wechsle_modus(ziel)`\nErzwingt die Leiter: Ziel `damp` ist immer erlaubt, sonst nur genau eine Stufe über dem aktuellen Modus. Bei Verstoß `ValueError`, bei fehlender Bestätigung `TimeoutError`."),
        C('''
            LEITER = ["damp", "prepare", "walk"]
            FSM = {"damp": {1}, "prepare": {4}, "walk": {500, 501}}
            BEFEHL = {"damp": g1.damp_mode, "prepare": g1.prepare_mode,
                      "walk": lambda: g1.walk_mode(waist_locked=False)}
            WARTEZEIT = {"damp": 3, "prepare": 8, "walk": 5}

            def modus_name(fsm_id):
                return next((name for name, ids in FSM.items() if fsm_id in ids), None)

            def wechsle_modus(ziel):
                if ziel not in LEITER:
                    raise ValueError(f"Unbekannter Modus: {ziel}")
                jetzt = modus_name(aktuelle_fsm())
                if ziel != "damp":
                    erlaubt = jetzt is not None and LEITER.index(ziel) == LEITER.index(jetzt) + 1
                    if not erlaubt:
                        raise ValueError(f"Sprung {jetzt} -> {ziel} nicht erlaubt (Leiter: {' -> '.join(LEITER)})")
                BEFEHL[ziel]()
                if not warte_auf_fsm(FSM[ziel], WARTEZEIT[ziel]):
                    raise TimeoutError(f"{ziel} nicht bestätigt, aktuell FSM {aktuelle_fsm()}")
                print(f"{jetzt} -> {ziel} (FSM {aktuelle_fsm()})")
        ''', '''
            LEITER = ["damp", "prepare", "walk"]
            FSM = {"damp": {1}, "prepare": {4}, "walk": {500, 501}}
            BEFEHL = {"damp": g1.damp_mode, "prepare": g1.prepare_mode,
                      "walk": lambda: g1.walk_mode(waist_locked=False)}
            WARTEZEIT = {"damp": 3, "prepare": 8, "walk": 5}

            def modus_name(fsm_id):
                return next((name for name, ids in FSM.items() if fsm_id in ids), None)

            def wechsle_modus(ziel):
                # TODO: 1) unbekanntes Ziel -> ValueError
                #       2) Ziel != damp: nur eine Stufe über dem aktuellen Modus erlaubt, sonst ValueError
                #       3) Befehl senden, mit warte_auf_fsm bestätigen, sonst TimeoutError
                ...
        '''),
        M("## Aufgabe 3 – Tests ohne Bewegung\nPrüft, dass ein verbotener Sprung abgelehnt wird, **bevor** etwas gesendet wird."),
        C('''
            try:
                wechsle_modus("walk") if modus_name(aktuelle_fsm()) != "prepare" else print("(übersprungen: steht in prepare)")
            except ValueError as e:
                print("korrekt abgelehnt:", e)
        '''),
        M("## Aufgabe 4 – die Leiter fahren\nZelle für Zelle, mit Blick auf den Roboter."),
        C('wechsle_modus("damp")', '# TODO: nach damp\n'),
        C('wechsle_modus("prepare")', '# TODO: nach prepare\n'),
        C('wechsle_modus("walk")', '# TODO: nach walk\n'),
        C('wechsle_modus("damp")   # Roboter am Gestell!', '# TODO: zurück nach damp (Roboter am Gestell!)\n'),
        M("""
            ## Aufgabe 5 – ins Dashboard (mit Codex)
            Prompt-Vorschlag für `codex` im Terminal (Ordner `~/academy/tag_1`):

            > Erweitere dashboard.py um Knöpfe Damp, Prepare, Walk. Übernimm `wechsle_modus`/`warte_auf_fsm` aus diesem Notebook
            > (05_betriebsmodi_programmatisch.ipynb) in eine Datei modi.py und nutze sie. Damp ist immer aktiv; Prepare nur in damp;
            > Walk nur in prepare (Knöpfe sonst `disabled`). Jeder Robotaufruf unter dem bestehenden Lock, Fehler in der Meldungszeile.
            > Keine weiteren Bewegungsbefehle. Port unverändert.

            Prüft den Code mit der Checkliste aus Einheit 03, bevor ihr ihn startet.
        """),
    ],
)

A1_06 = Unit(
    nr="06", slug="fortbewegung_programmatisch", titel="Fortbewegung und praktische Aufgabe",
    dauer="75 min", typ="Praxis",
    kurz="Bewegungsabläufe datengetrieben programmieren und mit Odometrie geregelt eine Strecke gehen.",
    lernziele=["Wege als Daten (Liste von Segmenten) beschreiben und ausführen.",
               "Den Unterschied zwischen gesteuertem (zeitbasiertem) und geregeltem (rückgekoppeltem) Gehen verstehen.",
               "Eine Strecke mit Odometrie-Rückkopplung und Sicherheitszeitlimit gehen.",
               "Die gelaufene Bahn aufzeichnen und darstellen."],
    wissen=[
        ("Gesteuert vs. geregelt", table(["", "gesteuert (open loop)", "geregelt (closed loop)"], [
            ["Idee", "Geschwindigkeit × Zeit", "messen, vergleichen, nachführen"],
            ["Im Code", "<code>loco_move(vx, 0, 0, duration_s=3)</code>", "<code>loco_move(vx, 0, 0, duration_s=None)</code> + Odometrie-Schleife + <code>loco_stop()</code>"],
            ["Fehler", "Schlupf, Beschleunigungsphase", "Odometrie-Drift, Latenz"],
        ]) + box("<code>duration_s=None</code> sendet den Befehl einmal und kehrt sofort zurück – <strong>ihr</strong> müsst anhalten. "
                 "Deshalb gehört <code>g1.loco_stop()</code> immer in einen <code>finally</code>-Block.", "warn")),
        ("Odometrie", "<p><code>g1.get_odom()[\"position\"]</code> liefert (x, y, z) in Metern, <code>g1.get_imus()[\"rpy\"][2]</code> die Blickrichtung (yaw).</p>"),
    ],
    aufgabe=[ul(["Wege als Segmentliste: Quadrat abfahren.", "<code>gehe_strecke(meter)</code> mit Odometrie-Rückkopplung.",
                 "Bahn aufzeichnen und plotten, Soll und Ist vergleichen."])],
    sicherheit=SAFETY_MOVE + ["Geschwindigkeit ≤ 0,3 m/s, Strecken ≤ 1,5 m."],
    notebook=[
        M("# Fortbewegung programmatisch\n\n**Freie Fläche (mind. 3 × 3 m), Fernbedienung bereit, Roboter in walk.**"),
        C('''
            import math, threading, time
            import matplotlib.pyplot as plt
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            print("FSM:", g1.get_fsm())   # erwartet 500/501, sonst zuerst Leiter aus Einheit 05
        '''),
        M("## Aufgabe 1 – Wege als Daten\n`fahre(segmente)` führt eine Liste von `(vx, vy, vyaw, dauer)` aus und hält am Ende (auch bei Abbruch) an. Fahrt ein Quadrat mit 0,8 m Kantenlänge."),
        C('''
            def fahre(segmente):
                try:
                    for vx, vy, vyaw, dauer in segmente:
                        g1.loco_move(vx, vy, vyaw, duration_s=dauer)
                finally:
                    g1.loco_stop()

            v, kante = 0.2, 0.8
            viertel = (math.pi / 2) / 5
            QUADRAT = [(v, 0, 0, kante / v), (0, 0, viertel, 5)] * 4
            fahre(QUADRAT)
        ''', '''
            def fahre(segmente):
                # TODO: jedes (vx, vy, vyaw, dauer) mit g1.loco_move ausführen; finally: g1.loco_stop()
                ...

            v, kante = 0.2, 0.8
            viertel = (math.pi / 2) / 5
            QUADRAT = ...   # TODO: 4 × (Kante gehen, 90° drehen in 5 s)
            fahre(QUADRAT)
        '''),
        M("## Aufgabe 2 – geregelt: eine Strecke gehen\n`gehe_strecke(meter, v)` startet eine Dauerbewegung (`duration_s=None`), misst alle 50 ms die Odometrie und stoppt, sobald die Strecke erreicht ist – oder nach einem Sicherheitszeitlimit (doppelte Sollzeit + 2 s)."),
        C('''
            def position():
                x, y, _ = g1.get_odom()["position"]
                return x, y

            def gehe_strecke(meter, v=0.2):
                x0, y0 = position()
                zeitlimit = time.time() + 2 * meter / v + 2
                gelaufen = 0.0
                try:
                    g1.loco_move(v, 0, 0, duration_s=None)
                    while gelaufen < meter:
                        if time.time() > zeitlimit:
                            print("Zeitlimit erreicht – Abbruch")
                            break
                        time.sleep(0.05)
                        x, y = position()
                        gelaufen = math.hypot(x - x0, y - y0)
                finally:
                    g1.loco_stop()
                time.sleep(1)
                x, y = position()
                print(f"Soll {meter:.2f} m, Ist {math.hypot(x - x0, y - y0):.2f} m")

            gehe_strecke(1.0)
        ''', '''
            def position():
                x, y, _ = g1.get_odom()["position"]
                return x, y

            def gehe_strecke(meter, v=0.2):
                x0, y0 = position()
                zeitlimit = time.time() + 2 * meter / v + 2
                gelaufen = 0.0
                try:
                    # TODO: Dauerbewegung starten (duration_s=None)
                    # TODO: Schleife: Zeitlimit prüfen, 50 ms warten, Strecke neu berechnen
                    ...
                finally:
                    g1.loco_stop()
                time.sleep(1)
                x, y = position()
                print(f"Soll {meter:.2f} m, Ist {math.hypot(x - x0, y - y0):.2f} m")

            gehe_strecke(1.0)
        '''),
        M("**Vergleich:** Geht 1 m zusätzlich gesteuert (`loco_move(0.2, 0, 0, duration_s=5)`) und vergleicht die Abweichung. **Beobachtung:**"),
        M("## Aufgabe 3 – Bahn aufzeichnen\nEin Hintergrund-Thread zeichnet während des Quadrats alle 0,1 s die Position auf. Danach: Plot der Bahn."),
        C('''
            bahn, aufnahme_laeuft = [], threading.Event()

            def aufzeichnen():
                while aufnahme_laeuft.is_set():
                    bahn.append(position())
                    time.sleep(0.1)

            aufnahme_laeuft.set()
            t = threading.Thread(target=aufzeichnen, daemon=True); t.start()
            try:
                fahre(QUADRAT)
            finally:
                aufnahme_laeuft.clear(); t.join()

            xs, ys = zip(*bahn)
            plt.figure(figsize=(5, 5)); plt.plot(xs, ys, ".-"); plt.plot(xs[0], ys[0], "go", label="Start")
            plt.gca().set_aspect("equal"); plt.xlabel("x [m]"); plt.ylabel("y [m]"); plt.legend(); plt.title("Gelaufene Bahn")
            plt.show()
        ''', '''
            bahn, aufnahme_laeuft = [], threading.Event()

            def aufzeichnen():
                # TODO: solange aufnahme_laeuft gesetzt ist, alle 0,1 s position() an bahn anhängen
                ...

            # TODO: Event setzen, Thread starten, fahre(QUADRAT), finally: Event löschen + join
            # TODO: Bahn plotten (gleiche Achsenskalierung, Startpunkt markieren)
        '''),
        M("**Frage:** Schließt sich das Quadrat? Woher kommt die Abweichung? **Antwort:**"),
    ],
)

# ==========================================================================
# TAG 2 – ROS, SLAM und fortgeschrittene Steuerung
# ==========================================================================
A2_01 = Unit(
    nr="01", slug="ros_einfuehrung", titel="Einführung in ROS",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="ROS-2-Konzepte, Zugriff auf Roboterdaten über Topics und eine Datenverarbeitungsaufgabe.",
    lernziele=["Knoten, Topics, Nachrichten, Services und QoS erklären.",
               "Mit der ROS-2-Kommandozeile Topics finden, inspizieren und mitlesen.",
               "In Python (rclpy) Robotdaten abonnieren, aufbereiten und auswerten.",
               "Ein Ergebnis auf einem eigenen Topic veröffentlichen."],
    wissen=[
        ("ROS 2 in Begriffen", table(["Begriff", "Bedeutung", "Beispiel G1"], [
            ["Knoten (Node)", "ein Prozess mit einer Aufgabe", "euer Notebook-Knoten"],
            ["Topic", "benannter Datenkanal (publish/subscribe)", "<code>/lowstate</code>, <code>/odommodestate</code>"],
            ["Nachricht (Message)", "typisierte Datenstruktur", "<code>unitree_hg/msg/LowState</code>"],
            ["Service", "Anfrage/Antwort", "<code>/api/...</code> (Unitree-RPC)"],
            ["QoS", "Zustellregeln (zuverlässig, Puffer)", "Sensordaten: best effort"],
        ]) + "<p>Der G1 verwendet <strong>ROS 2 Humble</strong> mit CycloneDDS. Das Unitree-SDK spricht dieselben DDS-Topics: "
         "<code>rt/lowstate</code> (SDK) = <code>/lowstate</code> (ROS 2).</p>"),
        ("Unitree-Nachrichtenpakete", table(["Paket", "Inhalt"], [
            ["<code>unitree_hg</code>", "Humanoid: <code>LowState</code>, <code>LowCmd</code>, <code>HandState</code>, <code>HandCmd</code>"],
            ["<code>unitree_go</code>", "gemeinsame Typen, z. B. <code>SportModeState</code> (Odometrie)"],
            ["<code>unitree_api</code>", "<code>Request</code>/<code>Response</code> der Unitree-RPC-Dienste"],
        ])),
        ("Kommandozeile", code('''
            ros2 topic list                       # alle Topics
            ros2 topic info /lowstate             # Typ, Anzahl Publisher/Subscriber
            ros2 interface show unitree_hg/msg/LowState
            ros2 topic echo --once /odommodestate # eine Nachricht anzeigen
            ros2 topic hz /lowstate               # Frequenz messen
        ''', "bash") + img("ros2-topic-list.jpg", "ros2 topic list am G1", "75%")),
        ("Wichtig", box("Unitree-SDK (<code>G1</code>) und <code>rclpy</code> nicht im selben Python-Prozess mischen – Kernel neu starten "
                        "oder getrennte Skripte verwenden.", "warn") + box("Lesen ist ungefährlich. <strong>Schreibt nie auf Steuer-Topics</strong> (<code>/lowcmd</code>, <code>/arm_sdk</code>, <code>/dex3/*/cmd</code>) – "
                        "eigene Ausgaben nur auf Topics in eurem Namensraum, z. B. <code>/teilnehmer3/...</code>.", "danger")),
    ],
    aufgabe=[ul(["Topics über die Kommandozeile erkunden.", "Mit rclpy 5 s lang <code>/lowstate</code> und <code>/odommodestate</code> aufzeichnen.",
                 "Auswertung: Neigung (Mittel, Streuung), Gelenk mit dem größten Moment, Messfrequenz.",
                 "Zusammenfassung als JSON auf <code>/&lt;benutzer&gt;/zusammenfassung</code> veröffentlichen."])],
    sicherheit=["Diese Einheit liest nur und veröffentlicht ausschließlich in eurem eigenen Namensraum."],
    extras=["kurs_util.py"],
    notebook=[
        M("# Einführung in ROS 2\n\nDie ROS-2-Umgebung (Humble + Unitree-Pakete) ist in Terminal und Notebook bereits geladen."),
        M("## Aufgabe 1 – Topics erkunden"),
        C('''
            !ros2 topic list | grep -E "lowstate|odommode|dex3|slam|audio" | head -20
            !ros2 topic info /lowstate
        '''),
        C('''
            !ros2 interface show unitree_hg/msg/LowState | grep -v "^\\s*#" | head -25
            !timeout 4 ros2 topic hz /odommodestate 2>/dev/null | tail -3
        '''),
        M("**Fragen:** Welchen Typ hat `/odommodestate`? Mit welcher Frequenz kommt `/lowstate`? **Antwort:**"),
        M("## Aufgabe 2 – Daten aufzeichnen\nErzeugt einen Knoten, abonniert beide Topics und speichert 5 s lang: Zeit, roll, pitch (aus `imu_state.rpy`) und die geschätzten Momente aller 29 Gelenke (`motor_state[i].tau_est`) sowie die Position aus `SportModeState.position`."),
        C('''
            import json, math, time
            import numpy as np
            import pandas as pd
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String
            from unitree_go.msg import SportModeState
            from unitree_hg.msg import LowState
            from kurs_util import eigenes_topic

            if not rclpy.ok():
                rclpy.init()
            knoten = Node("auswertung_" + eigenes_topic("x").split("/")[1])

            zeilen, positionen = [], []

            def bei_lowstate(msg):
                zeilen.append({"t": time.time(), "roll": msg.imu_state.rpy[0], "pitch": msg.imu_state.rpy[1],
                               **{f"tau_{i}": msg.motor_state[i].tau_est for i in range(29)}})

            def bei_odom(msg):
                positionen.append(tuple(msg.position))

            s1 = knoten.create_subscription(LowState, "/lowstate", bei_lowstate, 10)
            s2 = knoten.create_subscription(SportModeState, "/odommodestate", bei_odom, 10)

            ende = time.time() + 5
            while time.time() < ende:
                rclpy.spin_once(knoten, timeout_sec=0.05)
            print(len(zeilen), "LowState-Nachrichten,", len(positionen), "Odometrie-Nachrichten")
        ''', '''
            import json, math, time
            import numpy as np
            import pandas as pd
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String
            from unitree_go.msg import SportModeState
            from unitree_hg.msg import LowState
            from kurs_util import eigenes_topic

            if not rclpy.ok():
                rclpy.init()
            knoten = Node("auswertung_" + eigenes_topic("x").split("/")[1])

            zeilen, positionen = [], []

            def bei_lowstate(msg):
                ...   # TODO: dict mit t, roll, pitch und tau_0 ... tau_28 an zeilen anhängen

            def bei_odom(msg):
                ...   # TODO: msg.position als Tupel an positionen anhängen

            # TODO: beide Subscriptions anlegen (Queue 10)
            # TODO: 5 s lang rclpy.spin_once(knoten, timeout_sec=0.05)
            print(len(zeilen), "LowState-Nachrichten,", len(positionen), "Odometrie-Nachrichten")
        '''),
        M("## Aufgabe 3 – auswerten\nBerechnet mit pandas: Messfrequenz, Mittelwert und Standardabweichung von roll/pitch in Grad, das Gelenk mit dem größten mittleren |Moment|. Plottet pitch über der Zeit."),
        C('''
            df = pd.DataFrame(zeilen)
            dauer = df.t.iloc[-1] - df.t.iloc[0]
            frequenz = (len(df) - 1) / dauer
            neigung = np.degrees(df[["roll", "pitch"]]).agg(["mean", "std"])
            momente = df[[f"tau_{i}" for i in range(29)]].abs().mean()
            staerkstes = int(momente.idxmax().split("_")[1])

            print(f"Frequenz: {frequenz:.0f} Hz")
            print(neigung.round(2))
            print(f"Größtes mittleres Moment: Gelenk {staerkstes} mit {momente.max():.1f} Nm")

            ax = np.degrees(df.pitch).plot(figsize=(8, 3), title="pitch [°]")
            ax.set_xlabel("Nachricht")
        ''', '''
            df = pd.DataFrame(zeilen)
            # TODO: Frequenz = (Anzahl - 1) / Dauer
            # TODO: roll/pitch in Grad: Mittelwert und Standardabweichung (agg)
            # TODO: Gelenk mit größtem mittlerem Betrag von tau
            # TODO: pitch in Grad plotten
        '''),
        M("**Frage:** Welche Gelenke tragen am meisten Last, wenn der Roboter steht – und warum? **Antwort:**"),
        M("## Aufgabe 4 – Ergebnis veröffentlichen\nVeröffentlicht die Zusammenfassung als JSON-String auf eurem eigenen Topic. Lest sie im Terminal mit `ros2 topic echo /<benutzer>/zusammenfassung` mit."),
        C('''
            topic = eigenes_topic("zusammenfassung")
            pub = knoten.create_publisher(String, topic, 10)
            zusammenfassung = {"frequenz_hz": round(frequenz, 1), "pitch_mittel_grad": round(float(neigung.loc["mean", "pitch"]), 2),
                               "staerkstes_gelenk": staerkstes}
            for _ in range(10):
                pub.publish(String(data=json.dumps(zusammenfassung)))
                rclpy.spin_once(knoten, timeout_sec=0.1)
                time.sleep(0.5)
            print("veröffentlicht auf", topic, zusammenfassung)
        ''', '''
            topic = eigenes_topic("zusammenfassung")
            # TODO: Publisher für String auf topic
            # TODO: zusammenfassung als dict, 10-mal im Abstand von 0,5 s als JSON veröffentlichen
        '''),
        C('''
            knoten.destroy_node()   # aufräumen; rclpy bleibt für weitere Zellen initialisiert
        '''),
    ],
)

A2_02 = Unit(
    nr="02", slug="slam_visualisierung", titel="SLAM und Visualisierung",
    dauer="75 min", typ="Theorie + Praxis",
    kurz="Kartierung und Lokalisierung bedienen und die SLAM-Daten über ROS 2 selbst visualisieren.",
    lernziele=["Den SLAM-Ablauf (Kartierung, Speichern, Relokalisierung, Navigation) programmatisch steuern.",
               "Punktwolken (<code>PointCloud2</code>) und Posen (<code>Odometry</code>) über ROS 2 empfangen.",
               "Eine Draufsicht-Karte (Belegungsraster) und eine 3D-Ansicht erzeugen.",
               "Die Bahn des Roboters in die Karte einzeichnen."],
    wissen=[
        ("SLAM-Daten in ROS 2", table(["Topic", "Typ", "Inhalt"], [
            ["<code>/unitree/slam_mapping/points</code>", "<code>sensor_msgs/PointCloud2</code>", "Punktwolke während der Kartierung"],
            ["<code>/unitree/slam_mapping/odom</code>", "<code>nav_msgs/Odometry</code>", "Pose während der Kartierung"],
            ["<code>/unitree/slam_relocation/odom</code>", "<code>nav_msgs/Odometry</code>", "Pose nach Relokalisierung"],
            ["<code>/slam_info</code>", "<code>std_msgs/String</code>", "Status als JSON"],
        ]) + "<p>Vorteil: Viele können gleichzeitig <em>mitlesen</em>, während nur eine Gruppe den Roboter bedient.</p>"),
        ("Vom Punkt zur Karte", ul([
            "<strong>Draufsicht:</strong> Punkte auf (x, y) projizieren, in Zellen (z. B. 5 cm) zählen – <code>np.histogram2d</code>.",
            "<strong>Höhenfilter:</strong> nur Punkte zwischen 0,1 m und 1,8 m – Boden und Decke stören.",
            "<strong>3D:</strong> plotly <code>Scatter3d</code>, eingefärbt nach Höhe, ausgedünnt (jeder n-te Punkt).",
        ]) + img("slam-map-snapshot.jpg", "Momentaufnahme einer SLAM-Karte", "70%")),
    ],
    aufgabe=[ul(["<strong>Bediengruppe:</strong> Kartierung starten, Raum mit der Fernbedienung abfahren, speichern, relokalisieren, Punkte anlegen, navigieren.",
                 "<strong>Alle:</strong> parallel Punktwolke und Pose über ROS 2 empfangen und visualisieren (Draufsicht, 3D, Bahn)."])],
    sicherheit=["Nur die Bediengruppe ruft <code>start_mapping</code>, <code>relocate</code> und <code>navigate_to_point</code> auf.",
                "Beim Navigieren fährt der Roboter selbstständig – Laufweg frei, Fernbedienung bereit."],
    notebook=[
        M("# SLAM und Visualisierung\n\nTeil A nur für die **Bediengruppe**. Teil B für **alle** (nur lesen)."),
        M("""
            ## Teil A – Bediengruppe

            **Wichtig:** Das Unitree-SDK (`G1`) und ROS 2 (`rclpy`) bringen jeweils ihre eigene CycloneDDS-Bibliothek mit und
            **vertragen sich nicht in einem Python-Prozess**. Teil B nutzt rclpy – deshalb schickt `g1_befehl(...)` jeden
            G1-Befehl in einem eigenen, kurzlebigen Prozess ab.
        """),
        C('''
            import subprocess, sys

            def g1_befehl(ausdruck, timeout_s=180):
                """Führt einen G1-Ausdruck in einem eigenen Prozess aus und gibt das Ergebnis aus."""
                code = ("import time; from sdk_wrapper import G1; g1 = G1(iface='eth0', domain_id=0); time.sleep(2); "
                        f"print(repr({ausdruck}))")
                r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=timeout_s)
                print(r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()[-500:])
        '''),
        C('g1_befehl(\'g1.start_mapping(slam_type="indoor")\')   # dann mit der Fernbedienung den Raum abfahren',
          '# TODO: g1_befehl(...) mit start_mapping; dann mit der Fernbedienung den Raum abfahren\n'),
        C('g1_befehl("g1.stop_mapping()")                       # Karte speichern', '# TODO: Karte speichern\n'),
        C('''
            g1_befehl("g1.relocate()")
            g1_befehl("(g1.add_point(\'A\'), g1.get_slam_pose())")
            # mit der Fernbedienung woanders hinfahren, dann:  g1_befehl("g1.add_point(\'B\')")
        ''', '''
            # TODO: relokalisieren, Punkt "A" speichern; später an anderer Stelle Punkt "B"
        '''),
        C('''
            for ziel in ["B", "A"]:
                g1_befehl(f"g1.navigate_to_point(\'{ziel}\', timeout_s=120)", timeout_s=200)
        ''', '''
            # TODO: nacheinander zu "B" und zurück zu "A" navigieren
        '''),
        M("## Teil B – alle: SLAM-Daten über ROS 2\nEmpfangt 10 s lang Punktwolken und Posen. Für Punktwolken hilft `sensor_msgs_py.point_cloud2.read_points_numpy`."),
        C('''
            import time
            import numpy as np
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import PointCloud2
            from sensor_msgs_py import point_cloud2
            from kurs_util import teilnehmer_nr

            if not rclpy.ok():
                rclpy.init()
            knoten = Node(f"slam_viz_{teilnehmer_nr()}")

            wolken, bahn = [], []

            def bei_punkten(msg):
                xyz = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
                wolken.append(np.asarray(xyz, dtype=np.float32))

            def bei_pose(msg):
                p = msg.pose.pose.position
                bahn.append((p.x, p.y))

            knoten.create_subscription(PointCloud2, "/unitree/slam_mapping/points", bei_punkten, qos_profile_sensor_data)
            for topic in ("/unitree/slam_mapping/odom", "/unitree/slam_relocation/odom"):
                knoten.create_subscription(Odometry, topic, bei_pose, qos_profile_sensor_data)

            ende = time.time() + 10
            while time.time() < ende:
                rclpy.spin_once(knoten, timeout_sec=0.1)
            punkte = np.vstack(wolken) if wolken else np.empty((0, 3), np.float32)
            print(len(wolken), "Wolken,", len(punkte), "Punkte,", len(bahn), "Posen")
        ''', '''
            import time
            import numpy as np
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import PointCloud2
            from sensor_msgs_py import point_cloud2
            from kurs_util import teilnehmer_nr

            if not rclpy.ok():
                rclpy.init()
            knoten = Node(f"slam_viz_{teilnehmer_nr()}")

            wolken, bahn = [], []

            def bei_punkten(msg):
                ...   # TODO: read_points_numpy(msg, field_names=("x","y","z"), skip_nans=True) an wolken anhängen

            def bei_pose(msg):
                ...   # TODO: (x, y) aus msg.pose.pose.position an bahn anhängen

            # TODO: Subscriptions (QoS: qos_profile_sensor_data) für Punkte und beide Odometry-Topics
            # TODO: 10 s spin_once, dann punkte = np.vstack(wolken)
        '''),
        M("## Aufgabe B1 – Draufsicht-Karte\nFiltert nach Höhe (0,1 m < z < 1,8 m), zählt Punkte in 5-cm-Zellen und zeigt das Raster logarithmisch skaliert. Zeichnet die Bahn ein."),
        C('''
            import matplotlib.pyplot as plt
            from matplotlib.colors import LogNorm

            p = punkte[(punkte[:, 2] > 0.1) & (punkte[:, 2] < 1.8)]
            if len(p):
                zelle = 0.05
                xb = np.arange(p[:, 0].min(), p[:, 0].max() + zelle, zelle)
                yb = np.arange(p[:, 1].min(), p[:, 1].max() + zelle, zelle)
                raster, xe, ye = np.histogram2d(p[:, 0], p[:, 1], bins=[xb, yb])
                plt.figure(figsize=(7, 7))
                plt.imshow(raster.T + 1, origin="lower", extent=[xe[0], xe[-1], ye[0], ye[-1]], norm=LogNorm(), cmap="Greys")
                if bahn:
                    bx, by = zip(*bahn); plt.plot(bx, by, "r-", lw=2, label="Bahn"); plt.legend()
                plt.xlabel("x [m]"); plt.ylabel("y [m]"); plt.title("Belegungsraster (Draufsicht)")
                plt.show()
            else:
                print("Keine Punkte – läuft die Kartierung (Teil A)?")
        ''', '''
            import matplotlib.pyplot as plt
            from matplotlib.colors import LogNorm

            p = punkte[(punkte[:, 2] > 0.1) & (punkte[:, 2] < 1.8)]
            if len(p):
                zelle = 0.05
                # TODO: Zellgrenzen (np.arange) für x und y, np.histogram2d, imshow mit LogNorm (raster.T + 1)
                # TODO: Bahn rot einzeichnen
                ...
            else:
                print("Keine Punkte – läuft die Kartierung (Teil A)?")
        '''),
        M("## Aufgabe B2 – 3D-Ansicht\nZeigt jeden 10. Punkt als plotly-`Scatter3d`, gefärbt nach Höhe."),
        C('''
            import plotly.graph_objects as go

            d = punkte[::10]
            fig = go.Figure(go.Scatter3d(x=d[:, 0], y=d[:, 1], z=d[:, 2], mode="markers",
                                         marker=dict(size=1.5, color=d[:, 2], colorscale="Viridis")))
            fig.update_layout(scene=dict(aspectmode="data"), height=600, title="SLAM-Punktwolke 3D")
            fig.show()
        ''', '''
            import plotly.graph_objects as go

            d = punkte[::10]
            # TODO: go.Scatter3d mit Markergröße 1.5, Farbe = Höhe; aspectmode="data"
        '''),
        C("knoten.destroy_node()"),
    ],
    extras=["kurs_util.py"],
)

A2_03 = Unit(
    nr="03", slug="stabilitaet", titel="Stabilität humanoider Roboter",
    dauer="75 min", typ="Theorie + Praxis",
    kurz="Schwerpunkt, Stützpolygon und ZMP – berechnet aus den Live-Gelenkdaten des G1.",
    lernziele=["Statische und dynamische Stabilität unterscheiden.",
               "Schwerpunkt (CoM), Stützpolygon und Zero Moment Point (ZMP) erklären.",
               "Den Schwerpunkt und das Stützpolygon aus Gelenkwinkeln berechnen und darstellen.",
               "Den Einfluss von Armhaltungen auf den Schwerpunkt ohne Roboterbewegung simulieren."],
    wissen=[
        ("Warum fallen Humanoide um?", "<p>Ein Mensch oder Humanoid steht auf einer kleinen Fläche und hat den Schwerpunkt hoch oben. "
         "Jede Bewegung verschiebt Massen und erzeugt Kräfte – ohne Regelung kippt er.</p>"
         + table(["Begriff", "Bedeutung"], [
             ["Schwerpunkt (CoM)", "massengewichteter Mittelpunkt aller Körperteile"],
             ["Stützpolygon", "konvexe Hülle aller Bodenkontaktpunkte (beide Füße oder ein Fuß)"],
             ["Statisch stabil", "Projektion des CoM liegt im Stützpolygon – gilt im ruhigen Stand"],
             ["ZMP", "Punkt am Boden, an dem das Kippmoment null ist; muss beim Gehen im Stützpolygon bleiben"],
             ["Stabilitätsreserve", "kürzester Abstand des Punktes zum Rand des Polygons"],
         ])),
        ("Statisch vs. dynamisch", ul([
            "<strong>Statisch:</strong> langsam genug, dass Trägheitskräfte vernachlässigbar sind → CoM-Projektion reicht.",
            "<strong>Dynamisch:</strong> beim Gehen ist der Roboter die meiste Zeit auf einem Fuß; die Projektion des CoM liegt oft <em>außerhalb</em> – "
            "trotzdem fällt er nicht, weil Beschleunigungen das ausgleichen. Hier zählt der ZMP: "
            "<code>x_ZMP ≈ x_CoM − (z_CoM / g) · ẍ_CoM</code> (Modell des linearen invertierten Pendels).",
            "Der Gangregler „AI Sport“ des G1 ist ein mit Reinforcement Learning trainierter Regler, der IMU und Gelenkzustände nutzt (mehr an Tag 3).",
        ])),
        ("So rechnen wir hier", ul([
            "Gelenkwinkel aus <code>get_lowstate()</code> → <strong>Vorwärtskinematik</strong> der Beine → Fußsohlen-Eckpunkte (aus der G1-URDF).",
            "Massen und Schwerpunkte aller Glieder aus der URDF → <strong>Gesamtschwerpunkt</strong>.",
            "Helfer aus <code>zmp_viz.py</code>: <code>body_frames</code>, <code>foot_sole_contacts_body_frame</code>, <code>whole_body_com_body_frame</code>, "
            "<code>convex_hull</code>, <code>signed_margin</code>.",
            "Ohne Fußkraftsensoren ist das eine Näherung – gut genug, um Zusammenhänge zu sehen.",
        ])),
    ],
    aufgabe=[ul(["CoM und Stützpolygon aus den Live-Daten berechnen und zeichnen.", "Stabilitätsreserve bestimmen.",
                 "10 s IMU-Lage aufzeichnen.", "Armhaltungen „im Rechner“ verändern und die CoM-Verschiebung bestimmen."])],
    sicherheit=["Diese Einheit liest nur Daten. Die Armhaltungen in Aufgabe 4 werden nur berechnet, nicht gesendet."],
    notebook=[
        M("# Stabilität humanoider Roboter\n\nAlles hier wird aus Live-Daten **berechnet** – der Roboter bewegt sich nicht."),
        C('''
            import math, time
            import numpy as np
            import matplotlib.pyplot as plt
            import zmp_viz as z
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            q = list(g1.get_lowstate()["joint_positions"][:29])
        '''),
        M("## Aufgabe 1 – Füße und Stützpolygon\nBerechnet mit `z.body_frames(q)` die Lage der Füße (`z.LEFT_FOOT_ID`, `z.RIGHT_FOOT_ID`), daraus mit `z.foot_sole_contacts_body_frame(R, t)` je 4 Eckpunkte, und die konvexe Hülle in x/y."),
        C('''
            def stuetzpolygon(q):
                rahmen = z.body_frames(q[:12])
                ecken = np.vstack([z.foot_sole_contacts_body_frame(*rahmen[z.LEFT_FOOT_ID]),
                                   z.foot_sole_contacts_body_frame(*rahmen[z.RIGHT_FOOT_ID])])
                return ecken, z.convex_hull(ecken[:, :2])

            ecken, polygon = stuetzpolygon(q)
            print("Fuß-Eckpunkte (x, y, z):\\n", ecken.round(3))
        ''', '''
            def stuetzpolygon(q):
                rahmen = z.body_frames(q[:12])
                ecken = ...     # TODO: 4 Eckpunkte linker Fuß + 4 rechter Fuß (np.vstack)
                return ecken, ... # TODO: z.convex_hull der x/y-Spalten

            ecken, polygon = stuetzpolygon(q)
            print("Fuß-Eckpunkte (x, y, z):\\n", ecken.round(3))
        '''),
        M("## Aufgabe 2 – Schwerpunkt und Stabilitätsreserve\n`z.whole_body_com_body_frame(q)` liefert den Gesamtschwerpunkt (relativ zum Becken). `z.signed_margin((x, y), polygon)` den Abstand zum Rand (positiv = innen). Zeichnet alles."),
        C('''
            com = z.whole_body_com_body_frame(q)
            reserve = z.signed_margin((com[0], com[1]), polygon)
            print(f"CoM: x={com[0]:.3f} y={com[1]:.3f} z={com[2]:.3f} m  |  Reserve: {reserve * 100:.1f} cm")

            def zeichnen(polygon, ecken, punkte, titel):
                hull = np.vstack([polygon, polygon[:1]])
                plt.figure(figsize=(5, 5))
                plt.fill(hull[:, 0], hull[:, 1], alpha=0.2, label="Stützpolygon")
                plt.plot(ecken[:, 0], ecken[:, 1], "k.", label="Fußecken")
                for name, (x, y), stil in punkte:
                    plt.plot(x, y, stil, ms=10, label=name)
                plt.gca().set_aspect("equal"); plt.xlabel("x vorne [m]"); plt.ylabel("y links [m]"); plt.legend(); plt.title(titel)
                plt.show()

            zeichnen(polygon, ecken, [("CoM", com[:2], "r*")], "Statische Stabilität im Stand")
        ''', '''
            com = ...       # TODO: Gesamtschwerpunkt
            reserve = ...   # TODO: signed_margin des CoM (x, y) zum Polygon
            print(f"CoM: x={com[0]:.3f} y={com[1]:.3f} z={com[2]:.3f} m  |  Reserve: {reserve * 100:.1f} cm")

            def zeichnen(polygon, ecken, punkte, titel):
                hull = np.vstack([polygon, polygon[:1]])
                plt.figure(figsize=(5, 5))
                plt.fill(hull[:, 0], hull[:, 1], alpha=0.2, label="Stützpolygon")
                plt.plot(ecken[:, 0], ecken[:, 1], "k.", label="Fußecken")
                for name, (x, y), stil in punkte:
                    plt.plot(x, y, stil, ms=10, label=name)
                plt.gca().set_aspect("equal"); plt.xlabel("x vorne [m]"); plt.ylabel("y links [m]"); plt.legend(); plt.title(titel)
                plt.show()

            zeichnen(polygon, ecken, [("CoM", com[:2], "r*")], "Statische Stabilität im Stand")
        '''),
        M("## Aufgabe 3 – IMU-Lage über 10 s\nZeichnet roll und pitch (in Grad) aus `g1.get_imus()` 10 s lang mit 20 Hz auf und plottet sie. Drückt – nach Absprache – leicht gegen den Oberkörper."),
        C('''
            t0, verlauf = time.time(), []
            while time.time() - t0 < 10:
                r, p, _ = g1.get_imus()["rpy"]
                verlauf.append((time.time() - t0, math.degrees(r), math.degrees(p)))
                time.sleep(0.05)
            t, roll, pitch = np.array(verlauf).T
            plt.figure(figsize=(8, 3)); plt.plot(t, roll, label="roll"); plt.plot(t, pitch, label="pitch")
            plt.xlabel("t [s]"); plt.ylabel("[°]"); plt.legend(); plt.title("IMU-Lage"); plt.show()
        ''', '''
            t0, verlauf = time.time(), []
            # TODO: 10 s lang alle 0,05 s (t, roll°, pitch°) speichern
            # TODO: plotten
        '''),
        M("## Aufgabe 4 – Was-wäre-wenn: Arme nach vorn\nKopiert `q`, setzt beide Schulter-Pitch-Gelenke (15 links, 22 rechts) auf −1,4 rad (Arme nach vorn gestreckt) und berechnet den neuen Schwerpunkt – **nur im Rechner**. Wie weit wandert er nach vorn? Wie ändert sich die Reserve?"),
        C('''
            q_arme_vorn = list(q)
            for gelenk in (15, 22):
                q_arme_vorn[gelenk] = -1.4
            com2 = z.whole_body_com_body_frame(q_arme_vorn)
            reserve2 = z.signed_margin((com2[0], com2[1]), polygon)
            print(f"CoM-Verschiebung nach vorn: {(com2[0] - com[0]) * 100:.1f} cm, Reserve {reserve * 100:.1f} -> {reserve2 * 100:.1f} cm")
            zeichnen(polygon, ecken, [("CoM Stand", com[:2], "r*"), ("CoM Arme vorn", com2[:2], "b*")], "Arme nach vorn (berechnet)")
        ''', '''
            q_arme_vorn = list(q)
            # TODO: Gelenke 15 und 22 auf -1.4 setzen
            com2 = ...      # TODO
            reserve2 = ...  # TODO
            print(f"CoM-Verschiebung nach vorn: {(com2[0] - com[0]) * 100:.1f} cm, Reserve {reserve * 100:.1f} -> {reserve2 * 100:.1f} cm")
            zeichnen(polygon, ecken, [("CoM Stand", com[:2], "r*"), ("CoM Arme vorn", com2[:2], "b*")], "Arme nach vorn (berechnet)")
        '''),
        M("""
            **Fragen:**
            1. Warum verschiebt sich der Schwerpunkt nur um wenige Zentimeter, obwohl die Arme weit nach vorn gehen? **Antwort:**
            2. Was müsste der Gangregler tun, wenn der Roboter mit gestreckten Armen eine 2-kg-Kiste hält? **Antwort:**
            3. Warum reicht die CoM-Projektion beim Gehen nicht aus? **Antwort:**
        """),
    ],
)

A2_04 = Unit(
    nr="04", slug="low_level_und_finger", titel="Low-Level-Control und Fingersteuerung",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="Gelenkregelung messen und verstehen, Fingergriff mit Tastsensoren regeln.",
    lernziele=["Den PD-Regler eines Gelenks (q, dq, kp, kd, tau) erklären.",
               "Die Sprungantwort eines Gelenks aufzeichnen und kp/kd-Einflüsse vergleichen.",
               "Die Übergabe zwischen eigener Steuerung und AI Sport sicher beherrschen.",
               "Einen kraftgeregelten Griff mit Tastsensoren und kalibrierter Schwelle bauen."],
    wissen=[
        ("Der Gelenkregler", "<p>Jeder Motor regelt nach</p>"
         + code("tau_motor = kp · (q_soll − q) + kd · (dq_soll − dq) + tau_ff", "text")
         + table(["Größe", "zu klein", "zu groß"], [
             ["<code>kp</code>", "weich, erreicht Ziel nicht (Schwerkraft)", "hart, ruckartig, Schwingen"],
             ["<code>kd</code>", "Überschwingen, Zittern", "träge; im Wrapper max. 10"],
             ["<code>tau_ff</code>", "–", "Vorsteuerung, z. B. Schwerkraftkompensation"],
         ]) + ul(["<code>rt/arm_sdk</code>: Arme werden mit AI Sport überblendet (Gewicht 0…1) – <code>engage_arms</code> / <code>release_arms</code>.",
                  "<code>rt/lowcmd</code> (Dev-Mode): voller Zugriff auf alle Gelenke – im Kurs <strong>nicht</strong> verwendet.",
                  "<code>move_ll_joint</code> fährt mit glatter Rampe und max. 0,6 rad/s."])),
        ("Kraftgeregeltes Greifen", ul([
            "Die Dex3 hat 9 Tastfelder mit je 12 Druckwerten. Die Rohwerte haben einen hohen Grundpegel.",
            "Deshalb: <strong>Grundpegel messen</strong> (Hand offen, ohne Kontakt), Schwelle = Grundpegel + Abstand.",
            "Schrittweise schließen (z. B. 5 %-Schritte), nach jedem Schritt messen, bei Überschreiten der Schwelle stoppen.",
        ]) + img("dex3-hand-tactile.jpg", "Dex3 mit Tastsensoren", "55%")),
    ],
    aufgabe=[ul(["Gelenk-Sprungantwort mit Hintergrundmessung aufzeichnen (kp 20 vs. 80).", "Moment (tau_est) während der Bewegung darstellen.",
                 "Tastsensor-Grundpegel kalibrieren.", "<code>greife_bis_kontakt()</code> implementieren und mit einem weichen Objekt testen."])],
    sicherheit=["Nur kleine Gelenkänderungen (≤ 0,3 rad) relativ zum aktuellen Winkel.",
                "Niemand im Armbereich; nach jeder Übung <code>release_arms()</code>.",
                "Weiches, leichtes Objekt für den Griff; Finger der Teilnehmer nicht in die Hand."],
    extras=["kurs_util.py"],
    notebook=[
        M("# Low-Level-Control und Fingersteuerung\n\nRoboter steht (prepare/walk) am Gestell, niemand im Armbereich."),
        C('''
            import threading, time
            import numpy as np
            import matplotlib.pyplot as plt
            from sdk_wrapper import G1
            from kurs_util import SCHULTER_ROLL, NACH_AUSSEN, dex3_hand_waehlen

            g1 = G1(iface="eth0", domain_id=0)
            SEITE = dex3_hand_waehlen(g1)
            GELENK, AUSSEN = SCHULTER_ROLL[SEITE], NACH_AUSSEN[SEITE]
            print("Seite:", SEITE, "Gelenk:", GELENK)
        '''),
        M("## Aufgabe 1 – Sprungantwort messen\n`messe_bewegung(ziel, kp, kd)` startet einen Hintergrund-Thread, der mit 100 Hz Zeit, Winkel `q` und Moment `tau` des Gelenks aufzeichnet, während `move_ll_joint` läuft."),
        C('''
            def messe_bewegung(ziel, kp, kd, nachlauf_s=1.0):
                daten, laeuft = [], threading.Event()
                laeuft.set()

                def messen():
                    t0 = time.time()
                    while laeuft.is_set():
                        ls = g1.get_lowstate()
                        daten.append((time.time() - t0, ls["joint_positions"][GELENK], ls["joint_torques"][GELENK]))
                        time.sleep(0.01)

                t = threading.Thread(target=messen, daemon=True); t.start()
                try:
                    g1.move_ll_joint(GELENK, ziel, kp=kp, kd=kd)
                    time.sleep(nachlauf_s)
                finally:
                    laeuft.clear(); t.join()
                return np.array(daten)

            g1.engage_arms()
            start = g1.get_lowstate()["joint_positions"][GELENK]
            messungen = {}
            for kp in (20, 80):
                g1.move_ll_joint(GELENK, start, kp=kp, kd=2); time.sleep(0.5)
                messungen[kp] = messe_bewegung(start + AUSSEN * 0.25, kp=kp, kd=2)
            g1.move_ll_joint(GELENK, start, kp=40, kd=2)
            g1.release_arms()
        ''', '''
            def messe_bewegung(ziel, kp, kd, nachlauf_s=1.0):
                daten, laeuft = [], threading.Event()
                laeuft.set()

                def messen():
                    t0 = time.time()
                    while laeuft.is_set():
                        ...   # TODO: (t, q, tau) des GELENKs aus g1.get_lowstate() anhängen, 10 ms warten

                t = threading.Thread(target=messen, daemon=True); t.start()
                try:
                    ...   # TODO: g1.move_ll_joint(GELENK, ziel, kp=kp, kd=kd), dann nachlauf_s warten
                finally:
                    laeuft.clear(); t.join()
                return np.array(daten)

            g1.engage_arms()
            start = g1.get_lowstate()["joint_positions"][GELENK]
            messungen = {}
            for kp in (20, 80):
                g1.move_ll_joint(GELENK, start, kp=kp, kd=2); time.sleep(0.5)
                messungen[kp] = ...   # TODO: messe_bewegung um 0,25 rad nach außen
            g1.move_ll_joint(GELENK, start, kp=40, kd=2)
            g1.release_arms()
        '''),
        M("## Aufgabe 2 – auswerten\nPlottet Winkel und Moment für beide kp-Werte untereinander. Bestimmt den bleibenden Fehler (Ziel − Endwinkel)."),
        C('''
            fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
            for kp, d in messungen.items():
                a1.plot(d[:, 0], d[:, 1], label=f"kp={kp}")
                a2.plot(d[:, 0], d[:, 2], label=f"kp={kp}")
                print(f"kp={kp}: bleibender Fehler {abs(start + AUSSEN * 0.25 - d[-1, 1]) * 1000:.1f} mrad")
            a1.axhline(start + AUSSEN * 0.25, ls="--", c="k", lw=0.8, label="Ziel")
            a1.set_ylabel("q [rad]"); a2.set_ylabel("tau [Nm]"); a2.set_xlabel("t [s]"); a1.legend(); a2.legend()
            plt.show()
        ''', '''
            fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
            # TODO: für jedes kp: q über t (oben), tau über t (unten), bleibenden Fehler ausgeben
            # TODO: Zielwinkel als gestrichelte Linie
            plt.show()
        '''),
        M("**Fragen:** Warum bleibt bei kleinem kp ein Fehler? Was würde eine Vorsteuerung `tau_ff` ändern? **Antwort:**"),
        M("## Aufgabe 3 – Tastsensoren kalibrieren\nÖffnet die Hand, messt 2 s lang den **größten** Einzelwert aller Felder ohne Kontakt (Grundpegel)."),
        C('''
            def tastmaximum():
                felder = g1.get_dex3_tactile_pressures(SEITE) or []
                werte = [w for feld in felder for w in feld]
                return max(werte) if werte else None

            g1.open_dex3_hand(SEITE); time.sleep(1)
            proben = []
            t0 = time.time()
            while time.time() - t0 < 2:
                m = tastmaximum()
                if m is not None:
                    proben.append(m)
                time.sleep(0.02)
            grundpegel = max(proben)
            print(f"Grundpegel: {grundpegel:.0f} (aus {len(proben)} Proben)")
        ''', '''
            def tastmaximum():
                ...   # TODO: größter Einzelwert über alle Felder von g1.get_dex3_tactile_pressures(SEITE), sonst None

            g1.open_dex3_hand(SEITE); time.sleep(1)
            proben = []
            # TODO: 2 s lang alle 20 ms tastmaximum() sammeln
            grundpegel = ...   # TODO
            print(f"Grundpegel: {grundpegel:.0f} (aus {len(proben)} Proben)")
        '''),
        M("## Aufgabe 4 – greifen bis Kontakt\n`greife_bis_kontakt(abstand)` schließt in 5-%-Schritten (`grip_dex3_hand`), misst nach jedem Schritt und stoppt, sobald `tastmaximum() > grundpegel + abstand`. Legt ein weiches Objekt in die Hand. Startet mit einem Abstand von 5 % des Grundpegels und passt ihn an."),
        C('''
            def greife_bis_kontakt(abstand, schritt=5, max_prozent=100):
                for prozent in range(0, max_prozent + 1, schritt):
                    g1.grip_dex3_hand(SEITE, prozent, hold_s=0.15)
                    m = tastmaximum()
                    if m is not None and m > grundpegel + abstand:
                        return {"kontakt": True, "prozent": prozent, "druck": m}
                return {"kontakt": False, "prozent": max_prozent}

            print(greife_bis_kontakt(abstand=0.05 * grundpegel))
        ''', '''
            def greife_bis_kontakt(abstand, schritt=5, max_prozent=100):
                ...   # TODO: von 0 bis max_prozent in schritt-Schritten greifen (hold_s=0.15), nach jedem Schritt prüfen
                return {"kontakt": False, "prozent": max_prozent}

            print(greife_bis_kontakt(abstand=0.05 * grundpegel))
        '''),
        C('''
            g1.open_dex3_hand(SEITE)
            g1.release_fingers(SEITE, persistent=False)
        ''', '''
            # TODO: Hand öffnen und Finger nachgiebig machen
        '''),
        M("**Vergleich:** Bei wie viel Prozent stoppt der Griff mit einem weichen und einem harten Objekt? **Beobachtung:**"),
    ],
)

A2_05 = Unit(
    nr="05", slug="inverse_kinematik", titel="Inverse Kinematik für Endeffektoren",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="Von Gelenkwinkeln zur Handposition und zurück: Endeffektor im Raum steuern.",
    lernziele=["Vorwärts- und inverse Kinematik unterscheiden.",
               "Die Handpose mit Vorwärtskinematik aus Live-Gelenkwinkeln berechnen.",
               "Das Prinzip der Damped-Least-Squares-IK und der Schrittbegrenzung erklären.",
               "Die Hand mit <code>ik_move_ee</code> kartesisch entlang einer Bahn führen und das Ergebnis messen."],
    wissen=[
        ("FK und IK", table(["", "Vorwärtskinematik (FK)", "Inverse Kinematik (IK)"], [
            ["Gegeben", "Gelenkwinkel q", "gewünschte Handpose"],
            ["Gesucht", "Handpose (Position + Orientierung)", "Gelenkwinkel q"],
            ["Lösung", "eindeutig, Matrizenprodukt", "oft mehrdeutig oder unmöglich → iterativ"],
        ]) + img("ik-fk-diagram.jpg", "FK und IK", "70%")),
        ("Damped Least Squares", "<p>Für kleine Schritte gilt <code>Δx ≈ J(q) · Δq</code> (J = Jacobi-Matrix). IK löst nach Δq auf:</p>"
         + code("Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ Δx", "text")
         + ul(["λ (Dämpfung) verhindert riesige Gelenksprünge in der Nähe von Singularitäten (gestreckter Arm).",
               "<code>g1.ik_move_ee(hand, pose_increment=(dx, dy, dz, droll, dpitch, dyaw))</code> löst <strong>einen Schritt relativ zur aktuellen Pose</strong>.",
               "Sicherheitsgrenzen im Wrapper: max. 0,15 m bzw. 0,6 rad pro Aufruf, Gelenkänderung max. <code>max_dq</code> (0,2 rad).",
               "<code>position_only=True</code>: nur Position, Orientierung frei – empfohlen zum Einstieg.",
               "Unerreichbares Ziel → keine Bewegung; einfach einen kleineren Schritt probieren."])),
        ("Koordinaten", ul(["Bezug: Rumpf/Becken des Roboters. x nach vorn, y nach links, z nach oben.",
                            "<code>ArmFK(seite, \"urdf\").compute(q)</code> liefert eine 4×4-Matrix; Position = letzte Spalte."])),
    ],
    aufgabe=[ul(["Handposition per FK lesen.", "Einzelschritte mit <code>ik_move_ee</code> und Wirkung messen.",
                 "Die Hand ein 8-cm-Quadrat in der y-z-Ebene fahren lassen und Soll/Ist plotten.",
                 "Bonus: Jog-Dashboard mit Codex."])],
    sicherheit=["Kleine Schritte (≤ 5 cm). Niemand im Armbereich.", "Vorher <code>engage_arms()</code>, danach <code>release_arms()</code>."],
    extras=["kurs_util.py"],
    notebook=[
        M("# Inverse Kinematik\n\nRoboter steht (prepare/walk) am Gestell, niemand im Armbereich."),
        C('''
            import time
            import numpy as np
            import matplotlib.pyplot as plt
            from sdk_wrapper import G1
            from hand_pose_navigation.arm_fk import ArmFK

            g1 = G1(iface="eth0", domain_id=0)
            time.sleep(1)
            SEITE = "right"
            fk = ArmFK(SEITE, "urdf")
        '''),
        M("## Aufgabe 1 – Handposition per FK\n`hand_position()` liest alle Gelenkwinkel und gibt die Position (x, y, z) der Hand aus der FK-Matrix zurück."),
        C('''
            def hand_position():
                q = np.array(g1.get_lowstate()["joint_positions"])
                return fk.compute(q)[:3, 3]

            print("Hand (x, y, z) [m]:", hand_position().round(3))
        ''', '''
            def hand_position():
                q = np.array(g1.get_lowstate()["joint_positions"])
                ...   # TODO: Position = Spalte 3, Zeilen 0..2 der 4x4-Matrix fk.compute(q)

            print("Hand (x, y, z) [m]:", hand_position().round(3))
        '''),
        M("## Aufgabe 2 – ein IK-Schritt\nÜbernehmt den Arm, fahrt 4 cm nach oben (`dz=0.04`, nur Position) und messt die tatsächliche Verschiebung."),
        C('''
            g1.engage_arms()
            vorher = hand_position()
            g1.ik_move_ee(hand=SEITE, pose_increment=(0, 0, 0.04, 0, 0, 0), position_only=True)
            time.sleep(0.5)
            nachher = hand_position()
            print("Verschiebung [cm]:", ((nachher - vorher) * 100).round(1))
        ''', '''
            g1.engage_arms()
            vorher = hand_position()
            # TODO: ik_move_ee: 4 cm nach oben, position_only=True
            time.sleep(0.5)
            nachher = hand_position()
            print("Verschiebung [cm]:", ((nachher - vorher) * 100).round(1))
        '''),
        M("## Aufgabe 3 – ein Quadrat zeichnen\nFahrt ein Quadrat mit 8 cm Kantenlänge in der y-z-Ebene (links, hoch, rechts, runter) in 2-cm-Schritten. Speichert nach jedem Schritt die gemessene Handposition und plottet Soll gegen Ist."),
        C('''
            schritte = []
            for richtung in [(0, 0.02, 0), (0, 0, 0.02), (0, -0.02, 0), (0, 0, -0.02)]:
                schritte += [richtung] * 4

            start = hand_position()
            soll, ist = [start], [start]
            for dx, dy, dz in schritte:
                g1.ik_move_ee(hand=SEITE, pose_increment=(dx, dy, dz, 0, 0, 0), position_only=True)
                time.sleep(0.2)
                soll.append(soll[-1] + np.array([dx, dy, dz]))
                ist.append(hand_position())
            soll, ist = np.array(soll), np.array(ist)
            fehler = np.linalg.norm(ist - soll, axis=1)
            print(f"mittlerer Fehler {fehler.mean() * 100:.1f} cm, max {fehler.max() * 100:.1f} cm")

            plt.figure(figsize=(5, 5))
            plt.plot(soll[:, 1], soll[:, 2], "k--o", ms=3, label="Soll")
            plt.plot(ist[:, 1], ist[:, 2], "r-o", ms=3, label="Ist (FK)")
            plt.gca().set_aspect("equal"); plt.xlabel("y [m]"); plt.ylabel("z [m]"); plt.legend(); plt.title("Hand im Quadrat")
            plt.show()
        ''', '''
            schritte = []
            # TODO: je 4 Schritte à 2 cm: links (+y), hoch (+z), rechts (-y), runter (-z)

            start = hand_position()
            soll, ist = [start], [start]
            for dx, dy, dz in schritte:
                ...   # TODO: IK-Schritt, kurz warten, Soll fortschreiben, Ist messen
            soll, ist = np.array(soll), np.array(ist)
            fehler = np.linalg.norm(ist - soll, axis=1)
            print(f"mittlerer Fehler {fehler.mean() * 100:.1f} cm, max {fehler.max() * 100:.1f} cm")
            # TODO: Soll und Ist in der y-z-Ebene plotten
        '''),
        C("g1.release_arms()", "# TODO: Arm freigeben\n"),
        M("""
            **Fragen:** Wo ist der Fehler am größten – und warum? Was ändert sich mit `max_dq=0.1`? **Antwort:**

            ## Bonus – Jog-Dashboard mit Codex
            Prompt-Idee: *„Schreibe ik_dashboard.py (Dash) mit Knöpfen ±x, ±y, ±z (je 2 cm) für die rechte Hand über g1.ik_move_ee(position_only=True),
            Anzeige der FK-Handposition (hand_pose_navigation.arm_fk.ArmFK) jede Sekunde, Knöpfe Übernehmen (engage_arms) und
            STOP/Freigeben (release_arms). Ein G1, ein Lock, try/except, Port aus kurs_util.dashboard_port(offset=20).“*
        """),
    ],
)

# ==========================================================================
# TAG 3 – KI, Wahrnehmung und eigene ROS-Anwendungen
# ==========================================================================
A3_01 = Unit(
    nr="01", slug="ki_und_machine_learning", titel="KI und Machine Learning",
    dauer="60 min", typ="Theorie",
    kurz="Grundbegriffe des maschinellen Lernens und wo sie in der Robotik eingesetzt werden.",
    lernziele=["KI, maschinelles Lernen und Deep Learning einordnen.",
               "Überwachtes, unüberwachtes und bestärkendes Lernen unterscheiden.",
               "Sprach-, Bild-Sprach- und Vision-Language-Action-Modelle (LLM, VLM, VLA) kennen.",
               "Anwendungen am G1 zuordnen: Gangregler, Wahrnehmung, Chatbot, Greifen."],
    wissen=[
        ("Begriffe", table(["Begriff", "Bedeutung"], [
            ["Künstliche Intelligenz", "Oberbegriff: Systeme, die Aufgaben lösen, die „Intelligenz“ erfordern"],
            ["Maschinelles Lernen (ML)", "Verhalten aus Daten lernen statt explizit programmieren"],
            ["Deep Learning", "ML mit tiefen neuronalen Netzen"],
            ["Training / Inferenz", "Parameter aus Daten anpassen / das trainierte Modell anwenden"],
        ])),
        ("Lernarten", table(["Art", "Daten", "Beispiel in der Robotik"], [
            ["Überwacht", "Eingabe + richtige Antwort", "Objekterkennung (YOLO): Bild → Kasten + Klasse"],
            ["Unüberwacht", "nur Eingaben", "Ausreißer in Gelenkdaten finden, Punktwolken clustern"],
            ["Bestärkend (RL)", "Belohnung für Verhalten", "Laufregler: in Simulation millionenfach üben, Belohnung für stabiles Gehen"],
            ["Imitationslernen", "Vorführungen eines Menschen", "Teleoperation / Teach and Repeat als Datenquelle"],
        ]) + img("rl-algorithm-comparison.jpg", "Vergleich von RL-Algorithmen", "75%")),
        ("Große Modelle", table(["Modell", "Eingabe → Ausgabe", "Am G1"], [
            ["LLM (Sprachmodell)", "Text → Text", "Chatbot (Ollama gemma3, OpenAI)"],
            ["VLM (Bild-Sprach-Modell)", "Bild + Text → Text", "„Was siehst du?“ (qwen2.5-VL)"],
            ["VLA (Vision-Language-Action)", "Bild + Anweisung → Roboteraktionen", "Forschung: „Heb die Tasse auf“ direkt in Gelenkbefehle"],
        ]) + img("vla-pipeline.jpg", "VLA-Pipeline", "75%") + img("vla-vs-rl-table.jpg", "VLA und RL im Vergleich", "75%")),
        ("KI am G1 – Überblick", ul([
            "<strong>Gangregler „AI Sport“:</strong> per RL in Simulation trainiert, läuft auf dem Mainboard.",
            "<strong>Wahrnehmung:</strong> YOLO-World (Objekte), Tiefenbild (Abstände), SLAM (Karte).",
            "<strong>Sprache:</strong> lokale LLMs über Ollama, Sprachausgabe mit Piper.",
            "<strong>Manipulation:</strong> klassisch (IK, Teach and Repeat) oder gelernt (Imitation, VLA).",
        ]) + img("g1-coffee-cup-manipulation.jpg", "G1 greift eine Tasse", "60%")),
        ("Grenzen", ul(["Modelle können sich irren oder „halluzinieren“ – Sicherheitslogik bleibt klassisch.",
                        "Sim-to-Real-Lücke: was in der Simulation gelernt wurde, funktioniert real nicht automatisch.",
                        "Daten und Datenschutz: Trainings- und Eingabedaten können personenbezogen sein."])),
    ],
    aufgabe=["<p>Diskussion in Gruppen: Wählt eine Aufgabe (z. B. „Getränk bringen“) und ordnet jedem Teilschritt eine Methode zu "
             "(klassisch programmiert, überwacht gelernt, RL, LLM/VLM). Wo ist KI sinnvoll, wo nicht?</p>"],
)

A3_02 = Unit(
    nr="02", slug="robotersimulatoren", titel="Robotersimulatoren",
    dauer="45 min", typ="Theorie",
    kurz="Warum und womit man Roboter simuliert – MuJoCo, Gazebo, Isaac Lab und die Sim-to-Real-Lücke.",
    lernziele=["Nutzen und Grenzen von Simulation erklären.",
               "MuJoCo, Gazebo und Isaac Sim/Lab nach Einsatzzweck unterscheiden.",
               "Den Weg vom simulierten Training zum realen Roboter (Sim-to-Real) beschreiben."],
    wissen=[
        ("Wozu simulieren?", ul(["<strong>Sicher:</strong> Stürze kosten nichts.", "<strong>Schnell:</strong> schneller als Echtzeit und tausendfach parallel.",
                                 "<strong>Reproduzierbar:</strong> gleiche Bedingungen für jeden Test.",
                                 "<strong>Trainingsdaten:</strong> RL braucht Millionen Versuche – real unmöglich."])),
        ("Die wichtigsten Simulatoren", table(["Simulator", "Stärke", "Typischer Einsatz"], [
            ["MuJoCo", "schnelle, genaue Kontaktphysik; Modelle in MJCF", "Regler testen, Greifen, RL-Forschung; Unitree stellt G1-Modelle bereit"],
            ["Gazebo", "ROS-2-Integration, Sensorsimulation (LiDAR, Kamera)", "Navigation/SLAM und ROS-Knoten ohne Hardware testen"],
            ["Isaac Sim / Isaac Lab (NVIDIA)", "GPU, tausende Umgebungen parallel, fotorealistisch", "RL-Training von Lauf- und Greifstrategien"],
        ]) + img("mujoco-viewer.jpg", "MuJoCo-Viewer", "70%") + img("isaac-lab-viewer.jpg", "Isaac Lab", "70%")),
        ("Sim-to-Real", ul([
            "Die <strong>Sim-to-Real-Lücke</strong>: Reibung, Motorverhalten, Latenzen, Sensorrauschen sind in der Simulation nie exakt.",
            "<strong>Domain Randomization:</strong> Physikparameter beim Training zufällig variieren, damit die Strategie robust wird.",
            "Ablauf: Training in Isaac Lab → Prüfung in MuJoCo (sim-to-sim) → vorsichtiger Test am Gestell → freies Laufen.",
            "Unitree veröffentlicht dazu Werkzeuge, z. B. <code>unitree_mujoco</code> und <code>unitree_rl_gym</code> (GitHub).",
        ]) + img("mujoco-gait-comparison.jpg", "Gangvergleich Simulation", "70%")),
    ],
    aufgabe=["<p>Diskussion: Ihr wollt dem G1 beibringen, eine Treppenstufe zu steigen. Welchen Simulator nutzt ihr für welchen Schritt, "
             "und welche Parameter würdet ihr randomisieren?</p>"],
)

CHAT_SETUP = '''
    from sdk_wrapper import G1
    import ollama_api_util as oa

    g1 = G1(iface="eth0", domain_id=0)
    client = oa.get_client()            # lokaler Ollama-Server, kein Schlüssel nötig
    SYSTEM = ("Du bist der Sprachassistent eines Unitree-G1-Roboters in der EF Robotics Academy. "
              "Antworte immer auf Deutsch, kurz (1-3 Sätze) und gut vorlesbar.")
    verlauf = []
'''

A3_03 = Unit(
    nr="03", slug="chatbot", titel="Einfacher Chatbot",
    dauer="60 min", typ="Theorie + Praxis",
    kurz="Ein lokales Sprachmodell an den Roboter anbinden: Frage rein, gesprochene Antwort raus.",
    lernziele=["Den Aufbau eines Chat-Aufrufs (Systemprompt, Verlauf, Antwort) verstehen.",
               "Ein lokales LLM über Ollama ansprechen.",
               "Den Gesprächsverlauf verwalten und die Antwort sprechen lassen.",
               "Eine Gesprächsschleife mit Abbruchwort bauen."],
    wissen=[
        ("Ein Chat-Aufruf", table(["Rolle", "Inhalt"], [
            ["system", "Verhalten: Sprache, Länge, Persona"],
            ["user / assistant", "bisheriger Verlauf – das Modell hat sonst kein Gedächtnis"],
            ["user", "aktuelle Frage"],
        ]) + code('reply = oa.chat_reply(client, text, history=verlauf, system_prompt=SYSTEM)')),
        ("Lokal oder Cloud?", table(["", "Ollama (lokal)", "OpenAI-API (Cloud)"], [
            ["Modell hier", "<code>gemma3:1b</code> (Text), <code>qwen2.5vl:7b</code> (Bild)", "z. B. <code>gpt-4.1-mini</code>"],
            ["Daten", "bleiben auf dem Roboter", "werden an OpenAI gesendet"],
            ["Qualität / Tempo", "einfacher, abhängig von der Hardware", "stärker, Internet nötig"],
        ]) + box("Kurze Antworten wählen: Sprachausgabe dauert, und ein langer Text wird schnell unverständlich.", "hint")),
    ],
    aufgabe=[ul(["Einen Chat-Turn implementieren (Antwort holen, Verlauf ergänzen, sprechen).",
                 "Den Systemprompt variieren und Unterschiede beobachten.", "Eine Gesprächsschleife mit „tschüss“ als Ende.",
                 "Bonus: dieselbe Funktion mit der OpenAI-API."])],
    sicherheit=["Diese Einheit spricht nur, sie bewegt den Roboter nicht. Absprechen, wer gerade spricht."],
    notebook=[
        M("# Einfacher Chatbot\n\nDer Roboter antwortet auf Deutsch – mit einem **lokalen** Sprachmodell (Ollama)."),
        C(CHAT_SETUP),
        M("## Aufgabe 1 – ein Chat-Turn\n`chat(text)`: Antwort holen (`oa.chat_reply` mit `system_prompt=SYSTEM`), Frage und Antwort an `verlauf` anhängen, ausgeben und auf Deutsch sprechen."),
        C('''
            def chat(text):
                antwort = oa.chat_reply(client, text, history=verlauf, system_prompt=SYSTEM)
                verlauf.append({"role": "user", "content": text})
                verlauf.append({"role": "assistant", "content": antwort})
                print("G1:", antwort)
                g1.say(antwort, language="DE", volume=80)
                return antwort

            chat("Hallo! Wer bist du?")
        ''', '''
            def chat(text):
                antwort = ...   # TODO: oa.chat_reply(client, text, history=verlauf, system_prompt=SYSTEM)
                # TODO: Frage und Antwort an verlauf anhängen
                # TODO: ausgeben und mit g1.say(..., language="DE") sprechen
                return antwort

            chat("Hallo! Wer bist du?")
        '''),
        M("## Aufgabe 2 – Gedächtnis\nFragt nach etwas aus der vorherigen Antwort („Wie hast du das gerade gemeint?“). Leert dann `verlauf` und fragt erneut. Was ändert sich?"),
        C('''
            chat("Kannst du das in einem Satz für ein Kind erklären?")
        '''),
        M("## Aufgabe 3 – Persona\nÄndert `SYSTEM` (z. B. „Antworte wie ein freundlicher Museumsführer“) und stellt dieselbe Frage. **Beobachtung:**"),
        M("## Aufgabe 4 – Gesprächsschleife\nSolange die Eingabe nicht „tschüss“ enthält: `input()` lesen und `chat` aufrufen."),
        C('''
            while True:
                text = input("Du: ")
                if "tschüss" in text.lower() or not text.strip():
                    g1.say("Tschüss, bis bald!", language="DE")
                    break
                chat(text)
        ''', '''
            while True:
                text = input("Du: ")
                # TODO: bei "tschüss" oder leerer Eingabe verabschieden und abbrechen, sonst chat(text)
                break
        '''),
        M("## Bonus – OpenAI-API\n`openai_api_util` (falls vorhanden) bzw. direkt das `openai`-Paket. Achtung: Texte verlassen das Gerät."),
        C('''
            from openai import OpenAI

            def chat_openai(text):
                antwort = OpenAI().chat.completions.create(
                    model="gpt-4.1-mini",
                    messages=[{"role": "system", "content": SYSTEM}, *verlauf, {"role": "user", "content": text}],
                ).choices[0].message.content
                verlauf.extend([{"role": "user", "content": text}, {"role": "assistant", "content": antwort}])
                print("G1 (OpenAI):", antwort)
                g1.say(antwort, language="DE", volume=80)
                return antwort

            chat_openai("Was ist der Unterschied zwischen dir und einem Staubsaugerroboter?")
        ''', '''
            from openai import OpenAI

            def chat_openai(text):
                ...   # TODO: OpenAI().chat.completions.create(model="gpt-4.1-mini", messages=[system, *verlauf, user])

            # chat_openai("Was ist der Unterschied zwischen dir und einem Staubsaugerroboter?")
        '''),
    ],
)

A3_04 = Unit(
    nr="04", slug="rag_wissensintegration", titel="RAG-Wissensintegration",
    dauer="75 min", typ="Theorie + Praxis",
    kurz="Den Chatbot mit einer eigenen Wissensdatenbank verbinden (Retrieval-Augmented Generation).",
    lernziele=["Den RAG-Ablauf erklären: Wissen ablegen, passende Einträge finden, Prompt anreichern.",
               "Eine Wissensdatenbank als JSON aufbauen und erweitern.",
               "Die Qualität der Suche messen und die Schwelle einstellen.",
               "Den Unterschied zwischen Textähnlichkeit und semantischen Embeddings kennen."],
    wissen=[
        ("Warum RAG?", "<p>Ein Sprachmodell kennt eure Firma, euren Roboter und eure Regeln nicht – und erfindet sonst Antworten. "
         "RAG gibt ihm vor jeder Antwort die passenden Fakten mit.</p>"
         + table(["Schritt", "Hier im Kurs", "In größeren Systemen"], [
             ["1. Wissen ablegen", "JSON mit Frage-Antwort-Paaren", "Dokumente in Abschnitte zerlegen (Chunking)"],
             ["2. Suchen", "<code>oa.retrieve_relevant</code>: Textähnlichkeit (difflib)", "Embeddings + Vektordatenbank (Kosinus-Ähnlichkeit)"],
             ["3. Anreichern", "„Bekannte Fakten: …“ vor die Frage setzen", "dasselbe, mit Quellenangaben"],
             ["4. Antworten", "LLM antwortet auf Basis der Fakten", "dasselbe"],
         ])),
        ("Textähnlichkeit vs. Embeddings", ul([
            "<code>retrieve_relevant</code> vergleicht Zeichenfolgen: schnell, aber „Akku“ und „Batterie“ sind für sie verschieden.",
            "Embeddings bilden Bedeutung auf Vektoren ab: ähnliche Bedeutung → ähnlicher Vektor.",
            "<code>min_score</code> (Standard 0,45) verhindert, dass bei unpassenden Fragen zufällige Fakten mitgegeben werden.",
        ])),
    ],
    aufgabe=[ul(["Die Wissensdatenbank laden und untersuchen.", "Suchergebnisse mit Punktzahl anzeigen.",
                 "Einen Chat mit Wissen bauen.", "Eigene Fakten ergänzen und die Suche mit Testfragen bewerten."])],
    sicherheit=["Diese Einheit spricht nur, sie bewegt den Roboter nicht."],
    extras=["g1_academy_knowledge_de.json"],
    notebook=[
        M("# RAG – Wissen für den Chatbot"),
        C(CHAT_SETUP + '''
    import difflib, json
    wissen = oa.load_knowledge_base("g1_academy_knowledge_de.json")
    print(len(wissen), "Einträge, z. B.:", wissen[0])
'''),
        M("## Aufgabe 1 – die Wissensbasis untersuchen\nWie viele Einträge gibt es je Kategorie?"),
        C('''
            from collections import Counter
            for kategorie, anzahl in Counter(e["category"] for e in wissen).most_common():
                print(f"{anzahl:3d}  {kategorie}")
        ''', '''
            from collections import Counter
            # TODO: Einträge je Kategorie zählen und ausgeben
        '''),
        M("## Aufgabe 2 – Suche mit Punktzahl\n`suche(frage, k)` gibt die `k` besten Einträge mit Ähnlichkeitswert zurück (dieselbe Methode wie `oa.retrieve_relevant`: `difflib.SequenceMatcher` auf die Fragen)."),
        C('''
            def suche(frage, k=3):
                bewertet = [(difflib.SequenceMatcher(None, frage.lower(), e["question"].lower()).ratio(), e) for e in wissen]
                return sorted(bewertet, key=lambda p: p[0], reverse=True)[:k]

            for frage in ["Wie viele Finger hat die Hand?", "Wie wird das Wetter morgen?"]:
                print("Frage:", frage)
                for punkte, e in suche(frage):
                    print(f"   {punkte:.2f}  {e['question']}")
        ''', '''
            def suche(frage, k=3):
                ...   # TODO: (Ähnlichkeit, Eintrag) für alle Einträge, absteigend sortiert, die besten k

            for frage in ["Wie viele Finger hat die Hand?", "Wie wird das Wetter morgen?"]:
                print("Frage:", frage)
                for punkte, e in suche(frage):
                    print(f"   {punkte:.2f}  {e['question']}")
        '''),
        M("**Frage:** Warum ist es wichtig, dass die Wetterfrage *keine* Fakten bekommt? **Antwort:**"),
        M("## Aufgabe 3 – Chat mit Wissen\n`chat_mit_wissen(text)`: passende Einträge mit `oa.retrieve_relevant(wissen, text, top_k=3)` holen; wenn vorhanden, als „Bekannte Fakten“ vor die Frage setzen; sonst die Frage unverändert stellen."),
        C('''
            def chat_mit_wissen(text):
                treffer = oa.retrieve_relevant(wissen, text, top_k=3)
                if treffer:
                    fakten = "\\n".join(f"F: {t['question']}\\nA: {t['answer']}" for t in treffer)
                    frage = f"Bekannte Fakten:\\n{fakten}\\n\\nFrage: {text}"
                else:
                    frage = text
                antwort = oa.chat_reply(client, frage, history=verlauf, system_prompt=SYSTEM)
                verlauf.extend([{"role": "user", "content": text}, {"role": "assistant", "content": antwort}])
                print(f"[{len(treffer)} Fakten] G1:", antwort)
                g1.say(antwort, language="DE", volume=80)
                return antwort

            chat_mit_wissen("Wie viele Finger hat die Dex3 Hand?")
        ''', '''
            def chat_mit_wissen(text):
                treffer = ...   # TODO: oa.retrieve_relevant(wissen, text, top_k=3)
                # TODO: wenn Treffer: "Bekannte Fakten:\\n F: ...\\n A: ...\\n\\nFrage: ..." bauen, sonst text
                # TODO: Antwort holen, Verlauf ergänzen, ausgeben, sprechen
                ...

            chat_mit_wissen("Wie viele Finger hat die Dex3 Hand?")
        '''),
        M("## Aufgabe 4 – eigenes Wissen\nErgänzt mindestens drei eigene Frage-Antwort-Paare (z. B. zu eurem Unternehmen oder zum Kursablauf), speichert sie in `mein_wissen.json` im selben Format und ladet beide Dateien."),
        C('''
            daten = json.load(open("g1_academy_knowledge_de.json", encoding="utf-8"))
            daten["knowledge"].append({"title": "Kurs", "category": "kurs", "faqs": [
                {"question": "Wann ist Mittagspause?", "answer": "Die Mittagspause ist von 12 bis 13 Uhr."},
                {"question": "Wer leitet den Kurs?", "answer": "Der Kurs wird von EF Robotics geleitet."},
                {"question": "Wie heißt das WLAN?", "answer": "Fragt bitte den Trainer nach den WLAN-Daten."},
            ]})
            json.dump(daten, open("mein_wissen.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
            wissen = oa.load_knowledge_base("mein_wissen.json")
            chat_mit_wissen("Wann ist Mittagspause?")
        ''', '''
            daten = json.load(open("g1_academy_knowledge_de.json", encoding="utf-8"))
            # TODO: einen Abschnitt {"title", "category", "faqs": [{"question", "answer"}, ...]} anhängen (mind. 3 Paare)
            # TODO: als mein_wissen.json speichern, neu laden, testen
        '''),
        M("## Aufgabe 5 – Suche bewerten\nSchreibt 5 Testfragen mit dem erwarteten Eintrag (Frage-Text). Wie viele findet `retrieve_relevant` auf Platz 1? Probiert umformulierte Fragen („Batterie“ statt „Akku“)."),
        C('''
            tests = {
                "Wann machen wir Mittag?": "Wann ist Mittagspause?",
                "Wer leitet die Schulung?": "Wer leitet den Kurs?",
                "Wie viele Finger hat die Dex3?": "Wie viele Finger hat die Dex3 Hand?",
                "Was ist der G1?": "Was ist der Unitree G1?",
                "Wie heißt das Funknetz?": "Wie heißt das WLAN?",
            }
            richtig = 0
            for frage, erwartet in tests.items():
                treffer = oa.retrieve_relevant(wissen, frage, top_k=1)
                ok = bool(treffer) and treffer[0]["question"] == erwartet
                richtig += ok
                print("✓" if ok else "✗", frage, "->", treffer[0]["question"] if treffer else "(nichts)")
            print(f"Trefferquote: {richtig}/{len(tests)}")
        ''', '''
            tests = {
                # TODO: "Testfrage": "erwartete Frage aus der Wissensbasis",
            }
            richtig = 0
            # TODO: für jede Testfrage retrieve_relevant(top_k=1) prüfen, Treffer zählen und ausgeben
        '''),
        M("**Frage:** Welche Fragen scheitern? Was würden Embeddings besser machen? **Antwort:**"),
    ],
)

A3_05 = Unit(
    nr="05", slug="vision_und_perception", titel="Vision und Perception",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="Kamerabilder und Tiefendaten verarbeiten, Objekte erkennen und Szenen beschreiben lassen.",
    lernziele=["Farb- und Tiefenbild der RealSense-Kamera abrufen und darstellen.",
               "Entfernungen aus dem Tiefenbild bestimmen.",
               "Objekte mit YOLO-World erkennen und markieren.",
               "Ein Bild-Sprach-Modell eine Szene beschreiben lassen und Ergebnisse kombinieren."],
    wissen=[
        ("Die Kamera", table(["Daten", "Format", "Hinweis"], [
            ["Farbbild", "JPEG, 640 × 480", "<code>frame[\"rgb_jpeg\"]</code>"],
            ["Tiefenbild", "PNG, 16 bit", "<code>frame[\"depth_png\"]</code>; Meter = Wert × <code>frame[\"depth_scale\"]</code>"],
            ["Blickfeld", "ca. 59° horizontal", "Objekte zu nah (&lt; 0,3 m) haben keine Tiefe"],
        ]) + "<p><code>g1.get_rgbd()</code> holt ein Bild vom Kamera-Stream (ZMQ, Port 5555), den der Dienst <code>real-sense</code> bereitstellt.</p>"
         + box("[Trainer: vor der Einheit <code>sudo systemctl start real-sense</code>. Ohne Stream meldet <code>get_rgbd()</code> eine Zeitüberschreitung.]", "warn")
         + img("rgbd-side-by-side.jpg", "Farb- und Tiefenbild", "75%")),
        ("Erkennen und Beschreiben", table(["Werkzeug", "Was", "Wo"], [
            ["YOLO-World", "Kästen + Klassen (80 Alltagsobjekte), ca. 5 s/Bild auf CPU", "lokal, <code>yolov8s-world.pt</code>"],
            ["qwen2.5-VL über Ollama", "Szene in Worten beschreiben, Ja/Nein-Fragen", "lokal, <code>oa.describe_image</code>"],
            ["Tiefenbild", "Abstand zum erkannten Objekt", "Pixel im Kasten → Median der Tiefe"],
        ]) + "<p>Kombination: YOLO findet <em>wo</em>, die Tiefe sagt <em>wie weit</em>, das VLM erklärt <em>was los ist</em>.</p>"),
        ("Datenschutz", box("Kamerabilder können Personen zeigen. Nur Einzelbilder, nicht speichern bzw. nach dem Kurs löschen, Personen vorher fragen.", "warn")),
    ],
    aufgabe=[ul(["Bild holen und anzeigen.", "Tiefe in der Bildmitte und als Farbkarte.", "YOLO-World: Objekte markieren, Abstand je Objekt.",
                 "VLM: Szene beschreiben lassen und ansagen.", "Bonus: eigene Klassen (lädt einmalig ein Zusatzmodell)."])],
    sicherheit=["Diese Einheit bewegt den Roboter nicht. Achtet auf Personen im Bild."],
    notebook=[
        M("# Vision und Perception\n\nVoraussetzung: Der Kamera-Stream läuft (Trainer)."),
        C('''
            import io, time
            import numpy as np
            import matplotlib.pyplot as plt
            from PIL import Image
            from sdk_wrapper import G1
            import ollama_api_util as oa

            g1 = G1(iface="eth0", domain_id=0)
            client = oa.get_client()

            def bild_holen():
                try:
                    frame = g1.get_rgbd()
                except Exception as exc:
                    raise RuntimeError("Kein Kamerabild – läuft der Dienst real-sense? (Trainer fragen)") from exc
                rgb = np.array(Image.open(io.BytesIO(frame["rgb_jpeg"])).convert("RGB"))
                tiefe = None
                if frame.get("depth_png") and frame.get("depth_scale"):
                    tiefe = np.array(Image.open(io.BytesIO(frame["depth_png"]))).astype(np.float32) * frame["depth_scale"]
                return frame, rgb, tiefe
        '''),
        M("## Aufgabe 1 – Bild anzeigen"),
        C('''
            frame, rgb, tiefe = bild_holen()
            print("Farbbild:", rgb.shape, "| Tiefe:", None if tiefe is None else tiefe.shape)
            plt.figure(figsize=(7, 5)); plt.imshow(rgb); plt.axis("off"); plt.show()
        ''', '''
            frame, rgb, tiefe = bild_holen()
            # TODO: Bildgrößen ausgeben und das Farbbild anzeigen
        '''),
        M("## Aufgabe 2 – Tiefe\nZeigt das Tiefenbild als Farbkarte (0–4 m) und gebt den Abstand in der Bildmitte aus (Median eines 10 × 10-Ausschnitts, Nullwerte ignorieren)."),
        C('''
            def abstand(tiefe, x0, y0, x1, y1):
                ausschnitt = tiefe[y0:y1, x0:x1]
                gueltig = ausschnitt[ausschnitt > 0]
                return float(np.median(gueltig)) if gueltig.size else None

            h, w = tiefe.shape
            print(f"Abstand Bildmitte: {abstand(tiefe, w // 2 - 5, h // 2 - 5, w // 2 + 5, h // 2 + 5)} m")
            plt.figure(figsize=(7, 5)); plt.imshow(tiefe, cmap="turbo", vmin=0, vmax=4); plt.colorbar(label="m"); plt.axis("off"); plt.show()
        ''', '''
            def abstand(tiefe, x0, y0, x1, y1):
                ...   # TODO: Median der Werte > 0 im Ausschnitt, sonst None

            h, w = tiefe.shape
            # TODO: Abstand Bildmitte (10 x 10 Pixel) ausgeben, Tiefenbild mit cmap="turbo", 0..4 m anzeigen
        '''),
        M("## Aufgabe 3 – Objekte erkennen\nLadet YOLO-World, erkennt Objekte im Farbbild und zeichnet Kästen mit Klasse, Konfidenz und Abstand."),
        C('''
            from ultralytics import YOLO
            import matplotlib.patches as patches

            modell = YOLO("yolov8s-world.pt")
            ergebnis = modell.predict(rgb[:, :, ::-1], verbose=False, device="cpu", conf=0.25)[0]   # Modell erwartet BGR

            fig, ax = plt.subplots(figsize=(9, 7)); ax.imshow(rgb); ax.axis("off")
            objekte = []
            for (x0, y0, x1, y1), k, p in zip(ergebnis.boxes.xyxy.tolist(), ergebnis.boxes.cls.tolist(), ergebnis.boxes.conf.tolist()):
                name = ergebnis.names[int(k)]
                d = abstand(tiefe, int(x0), int(y0), int(x1), int(y1)) if tiefe is not None else None
                objekte.append((name, p, d))
                ax.add_patch(patches.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, color="lime", lw=2))
                ax.text(x0, y0 - 4, f"{name} {p:.2f}" + (f" {d:.2f} m" if d else ""), color="black", backgroundcolor="lime", fontsize=9)
            plt.show()
            print(objekte)
        ''', '''
            from ultralytics import YOLO
            import matplotlib.patches as patches

            modell = YOLO("yolov8s-world.pt")
            ergebnis = ...   # TODO: modell.predict(rgb[:, :, ::-1], verbose=False, device="cpu", conf=0.25)[0]

            fig, ax = plt.subplots(figsize=(9, 7)); ax.imshow(rgb); ax.axis("off")
            objekte = []
            # TODO: für jeden Kasten (ergebnis.boxes.xyxy, .cls, .conf): Name, Abstand, Rechteck + Beschriftung
            plt.show()
            print(objekte)
        '''),
        M("## Aufgabe 4 – Szene beschreiben\nLasst das Bild-Sprach-Modell die Szene auf Deutsch in zwei Sätzen beschreiben und sagt das Ergebnis an. Gebt die YOLO-Objekte als Zusatzinformation mit."),
        C('''
            hinweis = ", ".join(f"{n} ({d:.1f} m)" if d else n for n, _, d in objekte) or "keine"
            frage = f"Beschreibe auf Deutsch in zwei kurzen Sätzen, was du siehst. Erkannte Objekte: {hinweis}."
            beschreibung = oa.describe_image(client, frame["rgb_jpeg"], frage)
            print(beschreibung)
            g1.say(beschreibung, language="DE", volume=80)
        ''', '''
            hinweis = ", ".join(f"{n} ({d:.1f} m)" if d else n for n, _, d in objekte) or "keine"
            frage = ...   # TODO: Frage auf Deutsch, mit hinweis
            beschreibung = ...   # TODO: oa.describe_image(client, frame["rgb_jpeg"], frage)
            # TODO: ausgeben und ansagen
        '''),
        M("""
            ## Bonus – eigene Klassen
            YOLO-World erkennt mit `modell.set_classes(["Tasse", ...])` beliebige Begriffe (englisch funktioniert am besten).
            **Achtung:** Der erste Aufruf lädt ein CLIP-Textmodell (~340 MB) in euren Home-Ordner – bitte nach Absprache.
        """),
        C('''
            modell.set_classes(["cup", "bottle", "phone", "robot hand"])
            ergebnis = modell.predict(rgb[:, :, ::-1], verbose=False, device="cpu", conf=0.15)[0]
            print([(ergebnis.names[int(k)], round(p, 2)) for k, p in zip(ergebnis.boxes.cls.tolist(), ergebnis.boxes.conf.tolist())])
        ''', '''
            # Bonus (nach Absprache, lädt ~340 MB): modell.set_classes([...]) und erneut erkennen
        '''),
    ],
)

ROS_PKG_SETUP = '''
    import getpass, os, subprocess, time
    from pathlib import Path

    WS = Path.home() / "ros2_ws"
    PAKET = WS / "src" / "g1_status"
    BENUTZER = getpass.getuser()
    (WS / "src").mkdir(parents=True, exist_ok=True)
    %cd {WS}
'''

A3_06 = Unit(
    nr="06", slug="eigene_ros_pakete", titel="Eigene ROS-Pakete",
    dauer="90 min", typ="Theorie + Praxis",
    kurz="Ein eigenes ROS-2-Paket mit Knoten, Parameter und Startdatei bauen und ausführen.",
    lernziele=["Aufbau eines ROS-2-Workspaces und eines Python-Pakets (ament_python) verstehen.",
               "Ein Paket mit <code>ros2 pkg create</code> anlegen und mit <code>colcon</code> bauen.",
               "Einen Knoten mit Subscriber, Timer, Publisher und Parameter schreiben.",
               "Den Knoten mit <code>ros2 run</code> und einer Launch-Datei starten und prüfen."],
    wissen=[
        ("Workspace und Paket", code('''
            ~/ros2_ws/
              src/
                g1_status/              <- euer Paket
                  package.xml           <- Name, Abhängigkeiten
                  setup.py              <- Python-Paket, Einstiegspunkte (console_scripts)
                  g1_status/
                    status_node.py      <- der Knoten
                  launch/status.launch.py
              build/ install/ log/      <- von colcon erzeugt
        ''', "text")
         + table(["Befehl", "Wirkung"], [
             ["<code>ros2 pkg create --build-type ament_python …</code>", "Paketgerüst anlegen"],
             ["<code>colcon build --symlink-install</code>", "bauen (Python-Änderungen ohne Neubau wirksam)"],
             ["<code>source install/setup.bash</code>", "Paket in der Shell bekannt machen"],
             ["<code>ros2 run g1_status status_node</code>", "Knoten starten"],
             ["<code>ros2 launch g1_status status.launch.py</code>", "über Launch-Datei starten"],
         ])),
        ("Unser Knoten", ul([
            "<strong>abonniert</strong> <code>/lowstate</code> (<code>unitree_hg/msg/LowState</code>) und merkt sich die letzte Nachricht,",
            "<strong>Timer</strong> mit Parameter <code>rate_hz</code> (Standard 1 Hz),",
            "<strong>veröffentlicht</strong> eine JSON-Zusammenfassung (roll, pitch, wärmster Motor) auf <code>/&lt;benutzer&gt;/g1_status</code>.",
        ]) + box("Eigene Knoten veröffentlichen <strong>nur</strong> in eurem Namensraum – nie auf <code>/lowcmd</code>, <code>/arm_sdk</code> oder anderen Steuer-Topics.", "danger")
         + img("rqt-graph.jpg", "rqt_graph: Knoten und Topics", "75%")),
    ],
    aufgabe=[ul(["Paket anlegen.", "Knoten schreiben.", "Einstiegspunkt und Launch-Datei ergänzen.", "Bauen, starten, mit <code>ros2 topic echo</code> prüfen.",
                 "Bonus: Parameter zur Laufzeit ändern (<code>ros2 param set</code>)."])],
    sicherheit=["Der Knoten liest nur und veröffentlicht in eurem Namensraum."],
    notebook=[
        M("# Eigene ROS-2-Pakete\n\nIhr baut im eigenen Workspace `~/ros2_ws` ein Paket `g1_status`. Das Notebook wechselt dafür in den Workspace."),
        C(ROS_PKG_SETUP),
        M("## Aufgabe 1 – Paket anlegen\nMit `ros2 pkg create` (Python, Abhängigkeiten `rclpy`, `std_msgs`, `unitree_hg`, Knotenname `status_node`)."),
        C('''
            !test -d src/g1_status || ros2 pkg create --build-type ament_python --destination-directory src --dependencies rclpy std_msgs unitree_hg --node-name status_node g1_status
            !find src/g1_status -maxdepth 2 | sort
        ''', '''
            # TODO: !ros2 pkg create --build-type ament_python --destination-directory src \\
            #         --dependencies rclpy std_msgs unitree_hg --node-name status_node g1_status
            !find src/g1_status -maxdepth 2 | sort
        '''),
        M("## Aufgabe 2 – der Knoten\nÜberschreibt `status_node.py`: Subscriber auf `/lowstate`, Parameter `rate_hz`, Timer, JSON-Ausgabe auf `/<benutzer>/g1_status`."),
        C('''
            %%writefile src/g1_status/g1_status/status_node.py
            """Fasst /lowstate zusammen und veröffentlicht den Status im eigenen Namensraum."""
            import getpass
            import json
            import math

            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String
            from unitree_hg.msg import LowState


            class StatusNode(Node):
                def __init__(self):
                    super().__init__("g1_status")
                    self.declare_parameter("rate_hz", 1.0)
                    self.letzte = None
                    self.create_subscription(LowState, "/lowstate", self.bei_lowstate, qos_profile_sensor_data)
                    self.pub = self.create_publisher(String, f"/{getpass.getuser()}/g1_status", 10)
                    self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.melden)
                    self.add_on_set_parameters_callback(self.bei_parameter)

                def bei_lowstate(self, msg):
                    self.letzte = msg

                def bei_parameter(self, params):
                    from rcl_interfaces.msg import SetParametersResult
                    for p in params:
                        if p.name == "rate_hz" and p.value > 0:
                            self.timer.cancel()
                            self.timer = self.create_timer(1.0 / p.value, self.melden)
                    return SetParametersResult(successful=True)

                def melden(self):
                    if self.letzte is None:
                        self.get_logger().warn("noch keine /lowstate-Daten")
                        return
                    roll, pitch, _ = self.letzte.imu_state.rpy
                    temps = [int(max(m.temperature)) for m in self.letzte.motor_state[:29]]   # int(): numpy -> JSON
                    waermster = max(range(len(temps)), key=temps.__getitem__)
                    status = {"roll_grad": round(math.degrees(roll), 2), "pitch_grad": round(math.degrees(pitch), 2),
                              "waermster_motor": waermster, "temperatur_c": temps[waermster]}
                    self.pub.publish(String(data=json.dumps(status)))
                    self.get_logger().info(str(status))


            def main():
                rclpy.init()
                knoten = StatusNode()
                try:
                    rclpy.spin(knoten)
                except KeyboardInterrupt:
                    pass
                finally:
                    knoten.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()


            if __name__ == "__main__":
                main()
        ''', '''
            %%writefile src/g1_status/g1_status/status_node.py
            """Fasst /lowstate zusammen und veröffentlicht den Status im eigenen Namensraum."""
            import getpass
            import json
            import math

            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String
            from unitree_hg.msg import LowState


            class StatusNode(Node):
                def __init__(self):
                    super().__init__("g1_status")
                    # TODO: Parameter rate_hz (Standard 1.0) deklarieren
                    self.letzte = None
                    # TODO: Subscription LowState auf /lowstate (qos_profile_sensor_data) -> self.bei_lowstate
                    # TODO: Publisher String auf f"/{getpass.getuser()}/g1_status"
                    # TODO: Timer mit 1 / rate_hz -> self.melden

                def bei_lowstate(self, msg):
                    self.letzte = msg

                def melden(self):
                    if self.letzte is None:
                        self.get_logger().warn("noch keine /lowstate-Daten")
                        return
                    # TODO: roll/pitch in Grad aus imu_state.rpy, wärmster Motor aus int(max(m.temperature)) der 29 motor_state
                    #       (ROS-Arrays sind numpy-Typen -> für JSON in int/float umwandeln)
                    # TODO: als JSON veröffentlichen und loggen


            def main():
                rclpy.init()
                knoten = StatusNode()
                try:
                    rclpy.spin(knoten)
                except KeyboardInterrupt:
                    pass
                finally:
                    knoten.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()


            if __name__ == "__main__":
                main()
        '''),
        M("## Aufgabe 3 – Launch-Datei\nEine Launch-Datei startet den Knoten mit `rate_hz = 2`. Damit sie installiert wird, muss `setup.py` den Ordner `launch` als `data_files` aufnehmen."),
        C('''
            (PAKET / "launch").mkdir(exist_ok=True)
            (PAKET / "launch" / "status.launch.py").write_text("""from launch import LaunchDescription
            from launch_ros.actions import Node


            def generate_launch_description():
                return LaunchDescription([
                    Node(package="g1_status", executable="status_node", parameters=[{"rate_hz": 2.0}], output="screen"),
                ])
            """)

            setup = (PAKET / "setup.py").read_text()
            if "launch" not in setup:
                setup = setup.replace("('share/' + package_name, ['package.xml']),",
                                      "('share/' + package_name, ['package.xml']),\\n        ('share/' + package_name + '/launch', ['launch/status.launch.py']),")
                (PAKET / "setup.py").write_text(setup)
            print([z for z in (PAKET / "setup.py").read_text().splitlines() if "share/" in z or "console_scripts" in z or "status_node" in z])
        ''', '''
            (PAKET / "launch").mkdir(exist_ok=True)
            # TODO: launch/status.launch.py schreiben: Node(package="g1_status", executable="status_node",
            #       parameters=[{"rate_hz": 2.0}], output="screen")
            # TODO: in setup.py die data_files-Zeile für launch/status.launch.py ergänzen
        '''),
        M("## Aufgabe 4 – bauen"),
        C('''
            !colcon build --symlink-install --packages-select g1_status 2>&1 | tail -5
        ''', '''
            # TODO: !colcon build --symlink-install --packages-select g1_status
        '''),
        M("## Aufgabe 5 – starten und prüfen\nStartet den Knoten im Hintergrund, lest eine Nachricht von eurem Topic und beendet ihn. Danach dasselbe im **Terminal**:\n\n```bash\ncd ~/ros2_ws && source install/setup.bash\nros2 launch g1_status status.launch.py\n# zweites Terminal:\nros2 topic echo /$USER/g1_status\n```"),
        C('''
            befehl = f"source {WS}/install/setup.bash && exec ros2 run g1_status status_node"
            knoten = subprocess.Popen(["bash", "-c", befehl], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            time.sleep(4)
            !timeout 10 ros2 topic echo --once /{BENUTZER}/g1_status
            knoten.terminate(); knoten.wait(timeout=5)
        ''', '''
            befehl = f"source {WS}/install/setup.bash && exec ros2 run g1_status status_node"
            # TODO: mit subprocess.Popen(["bash", "-c", befehl]) im Hintergrund starten, 4 s warten
            # TODO: !timeout 10 ros2 topic echo --once /{BENUTZER}/g1_status
            # TODO: Knoten beenden
        '''),
        M("## Bonus – Parameter zur Laufzeit\nWährend der Knoten läuft (Terminal): `ros2 param set /g1_status rate_hz 5.0` – die Ausgabe wird schneller. `ros2 node info /g1_status` zeigt Subscriber und Publisher."),
    ],
)

# ==========================================================================
COURSE = Course(
    key="fortgeschrittene",
    titel="G1 Academy – Fortgeschrittene",
    untertitel="Drei Tage: Entwicklungswerkzeuge, ROS 2, SLAM, Stabilität, Low-Level-Control, inverse Kinematik, KI und Wahrnehmung am Unitree G1.",
    runtime_files=RUNTIME,
    days=[
        Day(1, "Entwicklungswerkzeuge und Robotersteuerung",
            "Grundlagen auffrischen, den SDK-Wrapper vertiefen, mit KI-Agenten programmieren, eigene Dashboards bauen und Modi sowie Bewegung programmatisch steuern.",
            [A1_01, A1_02, A1_03, A1_04, A1_05, A1_06]),
        Day(2, "ROS, SLAM und fortgeschrittene Steuerung",
            "Robotdaten über ROS 2 verarbeiten, SLAM-Daten visualisieren, Stabilität verstehen und Gelenke, Finger sowie den Endeffektor präzise steuern.",
            [A2_01, A2_02, A2_03, A2_04, A2_05]),
        Day(3, "KI, Wahrnehmung und eigene ROS-Anwendungen",
            "KI-Grundlagen und Simulation einordnen, Chatbot und Wissensintegration bauen, Kamerabilder auswerten und ein eigenes ROS-2-Paket entwickeln.",
            [A3_01, A3_02, A3_03, A3_04, A3_05, A3_06],
            lernergebnis="Die Teilnehmer können komplexere Steuerungsaufgaben umsetzen, ROS-Daten verarbeiten und erste KI- und "
                         "Wahrnehmungsfunktionen in eigenen Roboteranwendungen integrieren."),
    ],
)
