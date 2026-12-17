"""Einsteiger-Kurs (2 Tage).  Wird von build.py gelesen."""
from build import C, Course, Day, M, Unit, box, code, img, table, ul

RUNTIME = ["sdk_wrapper.py", "util.py", "slam_util.py"]

SETUP_G1 = C('''
    from sdk_wrapper import G1

    # Genau EIN G1-Objekt pro Notebook-Kernel. Für eine andere Schnittstelle: Kernel neu starten.
    g1 = G1(iface="eth0", domain_id=0)
''')

GANTRY = ("Der Roboter hängt am <strong>Haltegestell</strong> (oder steht gesichert), bevor ihr in "
          "<code>damp</code> oder <code>zero_torque</code> schaltet – in diesen Modi sackt er sonst in sich zusammen.")

# ==========================================================================
# TAG 1
# ==========================================================================
T1_01 = Unit(
    nr="01", slug="ef_robotics_und_g1", titel="Einführung in EF Robotics und den Unitree G1",
    dauer="45 min", typ="Theorie",
    kurz="Wer wir sind, was der G1 kann und wie Hardware und Software zusammenspielen.",
    lernziele=[
        "EF Robotics und die Rolle als Integrator kennen.",
        "Die Varianten des Unitree G1 unterscheiden und die Ausstattung des Laborroboters einordnen.",
        "Gelenke, Sensoren und Rechner des G1 benennen.",
        "Die Software-Schichten vom Motor bis zum eigenen Notebook erklären.",
    ],
    wissen=[
        ("EF Robotics", ul([
            "<strong>Integrator:</strong> Wir planen und realisieren komplette Robotiklösungen – nicht nur den Verkauf von Hardware.",
            "<strong>Distributor</strong> für autonome mobile Roboter (AMR), Reinigungsroboter und Humanoide.",
            "<strong>450+ Roboter-Installationen</strong> bisher.",
            "<strong>Eigenes Servicetechniker-Netzwerk</strong> – der Support endet nicht mit der Auslieferung.",
        ]) + box("[Trainer: Name, Rolle und Kontakt für diesen Kurs ergänzen.]", "warn")),
        ("Der Unitree G1 – Varianten", "<p>Unitree verkauft den G1 als Basismodell und in EDU-Ausbaustufen. "
         "Prüft immer, welche Variante vor euch steht, bevor ihr von einer Gelenkanzahl oder einem Endeffektor ausgeht.</p>"
         + table(["Variante", "Freiheitsgrade", "Was dazukommt"], [
             ["G1 Basic", "23", "Einstiegsmodell, keine Sekundärentwicklung, feste Endeffektoren"],
             ["G1 EDU – U1", "23", "KI-Recheneinheit an Bord, volles Python/C++-SDK und ROS 2"],
             ["G1 EDU – U2", "29", "Hüfte 1→3 Gelenke, Arme 5→7 Gelenke je Seite"],
             ["G1 EDU – U3/U4", "43", "+ 2× Dex3-1 Dreifingerhand (U4 mit Tastsensoren)"],
             ["G1 EDU – U5/U6", "41", "+ 2× Inspire Fünffingerhand (U6 mit Tastsensoren)"],
         ]) + box("Unser Laborroboter: 29 Körpergelenke + Dex3-Hände mit Tastsensoren. "
                  "Die Stufenbezeichnungen stammen aus Händlerangaben und können je nach Region abweichen.", "hint")),
        ("Hardware", "<p>Der Körper hat <strong>29 Gelenke</strong>, die überall mit einer festen Nummer angesprochen werden:</p>"
         + table(["Bereich", "Indizes", "Gelenke"], [
             ["Beine", "0–11", "Hüfte Pitch/Roll/Yaw, Knie, Knöchel Pitch/Roll – je Seite"],
             ["Hüfte (Taille)", "12–14", "Yaw, Roll, Pitch"],
             ["Linker Arm", "15–21", "Schulter Pitch/Roll/Yaw, Ellbogen, Handgelenk Roll/Pitch/Yaw"],
             ["Rechter Arm", "22–28", "wie links"],
             ["Dex3-Hand", "eigenes Topic", "7 Gelenke je Hand: Daumen (3) + zwei Finger (je 2)"],
         ])
         + table(["Kenngröße", "Wert"], [["Gewicht", "ca. 35 kg"], ["Größe", "ca. 1,27 m"], ["Max. Gelenkmoment", "120 Nm"]])
         + table(["Sensor / Baugruppe", "Wofür"], [
             ["IMU (Inertialsensor)", "Lage (Roll/Pitch/Yaw), Drehraten, Beschleunigung – Grundlage fürs Gleichgewicht"],
             ["Livox Mid-360 LiDAR", "3D-Punktwolke für Kartierung und Lokalisierung (SLAM)"],
             ["RealSense D435i im Kopf", "Farbbild + Tiefenbild für Wahrnehmung"],
             ["Mikrofon-Array + Lautsprecher", "Spracheingabe und Sprachausgabe"],
             ["Akku mit BMS", "Ladezustand, Strom, Ladezyklen"],
             ["Jetson-Rechner (PC2)", "Dieser Rechner: hier laufen JupyterHub, ROS 2 und euer Code"],
         ])
         + img("g1-test-stand-real.jpg", "G1 am Teststand", "70%")
         + img("livox-mid360-mounted.jpg", "Livox Mid-360 LiDAR am Kopf", "70%")),
        ("Software-Architektur", "<p>Euer Code läuft nicht auf dem Motor-Controller, sondern auf dem Jetson. "
         "Alle Ebenen sprechen über <strong>DDS</strong> (CycloneDDS) im Roboter-Netz 192.168.123.0/24 miteinander:</p>"
         + table(["Ebene", "Wo", "Was"], [
             ["Euer Notebook / Skript", "Jetson (PC2)", "Python, z. B. <code>g1.say(\"Hallo\")</code>"],
             ["<code>sdk_wrapper.G1</code>", "Jetson", "Academy-Wrapper: eine Klasse mit verständlichen Methoden"],
             ["<code>unitree_sdk2py</code>", "Jetson", "Offizielles Unitree-Python-SDK: Topics und RPC-Clients"],
             ["DDS (CycloneDDS) über <code>eth0</code>", "Netzwerk", "Topics wie <code>rt/lowstate</code>, <code>rt/arm_sdk</code>"],
             ["Mainboard (Bewegungsregler)", "192.168.123.161", "Gangregler „AI Sport“, Zustandsautomat (FSM), Motorregelung"],
             ["Motoren, Sensoren", "im Körper", "29 Gelenkantriebe, IMU, …"],
         ])
         + "<p>ROS 2 (Humble) nutzt dieselbe DDS-Schicht: das Unitree-Topic <code>rt/lowstate</code> erscheint in ROS 2 als <code>/lowstate</code>.</p>"),
    ],
    aufgabe=[
        "<p>Keine Programmieraufgabe. Beantwortet in eurer Gruppe:</p>"
        + ul(["Welche Gelenknummer hat die rechte Schulter (Roll)? <em>(Tipp: rechter Arm beginnt bei 22.)</em>",
              "Welcher Sensor liefert die Daten für eine Raumkarte?",
              "Auf welchem Rechner läuft euer Python-Code – und auf welchem der Gangregler?"]),
    ],
)

T1_02 = Unit(
    nr="02", slug="app_und_fernbedienung", titel="Einführung in App und Fernbedienung",
    dauer="45 min", typ="Theorie + Praxis (vorgeführt)",
    kurz="Den Roboter ohne Code bedienen: Unitree-App, Fernbedienung und die Betriebsmodi.",
    lernziele=[
        "Die drei Wege kennen, den G1 zu steuern: App, Fernbedienung, Code.",
        "Die Reihenfolge der Betriebsmodi beim Einschalten und Aufstehen kennen.",
        "Die Fernbedienung als schnellsten Weg in den sicheren Zustand (damp) nutzen.",
    ],
    wissen=[
        ("Drei Wege zum selben Ziel", "<p>App, Fernbedienung und Code steuern alle denselben "
         "<strong>Zustandsautomaten (FSM)</strong> auf dem Mainboard – sie unterscheiden sich nur darin, wer den Befehl gibt.</p>"
         + table(["Weg", "Wann", "Was er steuert"], [
             ["Unitree-App", "Inbetriebnahme, WLAN, schnelle Kontrolle", "Modus-Tasten, Lauf-Joystick, Einstellungen, Diagnose"],
             ["Fernbedienung", "Roboter in Sichtweite, Notfall", "dieselben Modi (damp, prepare, walk), Laufen mit Sticks"],
             ["Code (ab Einheit 4)", "alles Weitere", "dieselben FSM-IDs und Dienste über das SDK"],
         ])),
        ("Die Betriebsmodi", table(["Modus", "FSM-ID", "Bedeutung"], [
            ["zero_torque", "0", "Motoren drehmomentfrei – nach dem Einschalten"],
            ["damp", "1", "Gelenke gedämpft, kein Laufen – der <strong>sichere Rückfallzustand</strong>"],
            ["prepare", "4", "Aufstehen / Bereitschaftsstellung"],
            ["walk", "500 / 501", "Balancieren und Laufen (501 = Variante mit beweglicher Hüfte)"],
            ["run", "802", "Laufmodus für höhere Geschwindigkeit – im Kurs nicht verwendet"],
        ]) + "<p>Typischer Ablauf: <strong>Einschalten → zero_torque → damp → prepare → walk</strong>. Zurück immer über <code>damp</code>.</p>"
         + box(GANTRY, "warn")),
        ("Die Fernbedienung", ul([
            "Die Fernbedienung schaltet dieselben FSM-Übergänge wie der Code.",
            "Die genauen Tastenkombinationen stehen in der Unitree-Kurzanleitung, die dem Roboter beiliegt. "
            "[Trainer: Tastenbelegung dieses Roboters hier oder als Ausdruck ergänzen.]",
            "<strong>Regel im Kurs:</strong> Wer gerade nicht programmiert, hält die Fernbedienung und kann sofort <code>damp</code> auslösen.",
        ])),
        ("Die Unitree-App", "<p>Die App dient zur Inbetriebnahme, WLAN-Einrichtung und für schnelle Kontrollen:</p>"
         + ul(["<strong>Startseite:</strong> aktueller Modus, Akkustand, Verbindung.",
               "<strong>Verbindung:</strong> über den WLAN-Access-Point des Roboters oder im selben Netz.",
               "<strong>Steuerung:</strong> Joystick und Modus-Tasten.",
               "<strong>Einstellungen:</strong> Netzwerk, Lautstärke, Firmware.",
               "<strong>Diagnose:</strong> Dienste, Fehlercodes – dieselben Daten, die ihr später mit <code>g1.get_state()</code> lest."])
         + img("unitree_app_main.png", "App: Startseite", "45%")
         + img("unitree_app_connection.jpeg", "App: Verbindung", "45%")
         + img("unitree_app_control.jpeg", "App: Steuerung", "45%")
         + img("unitree_app_debugging.jpeg", "App: Diagnose", "45%")
         + "<p>Die Bildschirme können je nach App-Version leicht abweichen.</p>"),
    ],
    aufgabe=[
        "<p>Der Trainer führt vor, ihr macht in Zweiergruppen unter Aufsicht nach:</p>"
        + ul(["In der App: Akkustand und aktuellen Modus ablesen.",
              "Mit der Fernbedienung: <code>damp</code> → <code>prepare</code> → <code>walk</code>, ein paar Schritte, zurück in <code>damp</code>.",
              "In der App unter Diagnose: welche Dienste laufen?"]),
    ],
    sicherheit=[GANTRY, "Nur eine Person bedient den Roboter. Die anderen halten Abstand (mindestens 1,5 m).",
                "Beim ersten Laufen langsam und mit Sichtkontakt – Fernbedienung immer griffbereit."],
)

T1_03 = Unit(
    nr="03", slug="entwicklungsumgebung", titel="Einführung in die Entwicklungsumgebung",
    dauer="60 min", typ="Praxis",
    kurz="JupyterLab, Terminal und die ersten Python-Programme auf dem Roboter-Rechner.",
    lernziele=[
        "Sich an JupyterHub anmelden und in JupyterLab zurechtfinden.",
        "Notebook-Zellen ausführen, den Kernel neu starten und ein Terminal öffnen.",
        "Ein Python-Skript schreiben und im Terminal ausführen.",
        "Prüfen, ob die Roboter-Umgebung korrekt eingerichtet ist.",
    ],
    wissen=[
        ("Euer Arbeitsplatz", ul([
            "Ihr meldet euch im Browser an <code>http://&lt;Roboter-IP&gt;:8000</code> mit <code>teilnehmerN</code> an.",
            "Alles läuft auf dem Jetson im Roboter. Jeder hat ein eigenes Konto und einen eigenen Ordner <code>~/academy</code>.",
            "Die Python-Umgebung ist für alle gleich eingerichtet: Unitree-SDK, CycloneDDS, ROS 2 Humble, OpenAI, Ollama, Piper.",
        ])),
        ("JupyterLab in 5 Begriffen", table(["Begriff", "Bedeutung"], [
            ["Notebook (<code>.ipynb</code>)", "Dokument aus Text- und Code-Zellen"],
            ["Zelle ausführen", "<kbd>Shift</kbd>+<kbd>Enter</kbd>"],
            ["Kernel", "Der Python-Prozess hinter dem Notebook. Variablen leben, bis er neu startet."],
            ["Kernel neu starten", "Menü <em>Kernel → Restart Kernel</em> – nötig z. B. nach einem Verbindungsfehler"],
            ["Terminal", "<em>File → New → Terminal</em> – Kommandozeile auf dem Roboter-Rechner"],
        ])),
        ("Nützliche Terminal-Befehle", code("""
            pwd                     # wo bin ich?
            ls                      # was liegt hier?
            cd ~/academy/tag_1      # Ordner wechseln
            python3 hallo.py        # Python-Skript ausführen
            academy-selftest        # prüft eure Roboter-Umgebung
            Strg+C                  # laufendes Programm abbrechen
        """, "bash")),
    ],
    aufgabe=[ul([
        "Teil A: Python-Grundlagen im Notebook (Variablen, Listen, Schleifen, Funktionen).",
        "Teil B: Umgebung prüfen (<code>academy-selftest</code>, SDK importieren).",
        "Teil C: Eigenes Skript schreiben und im Terminal ausführen.",
        "Teil D: Das Unitree-Originalbeispiel für Lautsprecher und Licht starten.",
    ])],
    sicherheit=["Teil D spricht und lässt das Licht blinken, bewegt den Roboter aber nicht. "
                "Startet das Beispiel nacheinander – sprecht euch ab, wer gerade dran ist."],
    extras=["beispiele"],
    notebook=[
        M("""
            # Einführung in die Entwicklungsumgebung

            In diesem Notebook lernt ihr JupyterLab kennen und schreibt eure ersten Python-Programme – noch ohne den Roboter zu bewegen.

            **Zellen ausführen:** Zelle anklicken und <kbd>Shift</kbd>+<kbd>Enter</kbd> drücken.
        """),
        M("## Teil A – Python-Grundlagen"),
        C('print("Hallo G1!")'),
        M("""
            ### A1 – Variablen
            Speichert euren Namen und die Anzahl der Gelenke des G1 (29) in Variablen und gebt einen Satz aus.
        """),
        C('''
            name = "Alex"
            gelenke = 29
            print(f"{name} programmiert heute einen Roboter mit {gelenke} Gelenken.")
        ''', '''
            name = ...      # TODO: euer Name als Text, z. B. "Alex"
            gelenke = ...   # TODO: Anzahl der Körpergelenke des G1
            print(f"{name} programmiert heute einen Roboter mit {gelenke} Gelenken.")
        '''),
        M("""
            ### A2 – Listen und Schleifen
            Die Gelenke des rechten Arms haben die Nummern 22 bis 28. Erzeugt die Liste und gebt jede Nummer aus.
        """),
        C('''
            rechter_arm = list(range(22, 29))
            for gelenk in rechter_arm:
                print("Gelenk", gelenk)
            print("Anzahl:", len(rechter_arm))
        ''', '''
            rechter_arm = ...   # TODO: Liste 22..28, Tipp: list(range(..., ...))
            # TODO: jede Nummer mit einer for-Schleife ausgeben
            print("Anzahl:", len(rechter_arm))
        '''),
        M("""
            ### A3 – Funktionen
            Schreibt eine Funktion `grad(rad)`, die einen Winkel von Radiant in Grad umrechnet. Gelenkwinkel des G1 sind immer in **Radiant**.
        """),
        C('''
            import math

            def grad(rad):
                return rad * 180 / math.pi

            print(grad(math.pi / 2))   # erwartet: 90.0
        ''', '''
            import math

            def grad(rad):
                ...   # TODO: Umrechnung Radiant -> Grad

            print(grad(math.pi / 2))   # erwartet: 90.0
        '''),
        M("""
            ## Teil B – Umgebung prüfen

            Die nächste Zelle zeigt, als wer ihr angemeldet seid und ob das Unitree-SDK verfügbar ist.
            Mit `!` am Zeilenanfang führt eine Notebook-Zelle einen Terminal-Befehl aus.
        """),
        C('''
            import getpass, os, sys
            import unitree_sdk2py, cyclonedds

            print("Benutzer:      ", getpass.getuser())
            print("Python:        ", sys.version.split()[0])
            print("unitree_sdk2py:", os.path.dirname(unitree_sdk2py.__file__))
            print("CycloneDDS:    ", os.environ.get("CYCLONEDDS_URI", "")[:60], "...")
        '''),
        C("!academy-selftest"),
        M("""
            Alle Zeilen sollten mit `ok` beginnen. Bei `FAIL` sagt dem Trainer Bescheid.

            ## Teil C – Ein eigenes Skript

            Notebooks sind gut zum Ausprobieren, echte Programme sind `.py`-Dateien. Die Zeile `%%writefile` speichert eine Zelle als Datei.
            Ändert den Text und führt das Skript danach aus – einmal hier und einmal in einem **Terminal** (`python3 hallo.py`).
        """),
        C('''
            %%writefile hallo.py
            import getpass

            def main():
                print(f"Hallo vom G1, ich bin {getpass.getuser()}!")
                for i in range(3, 0, -1):
                    print(i)
                print("Los geht's.")

            if __name__ == "__main__":
                main()
        '''),
        C("!python3 hallo.py"),
        M("""
            ## Teil D – Das Unitree-Originalbeispiel

            Im Ordner `beispiele/` liegt ein Beispiel aus dem offiziellen Unitree-SDK. Es setzt die Lautstärke, spricht (auf Chinesisch – so ist das Original)
            und lässt das Lichtband rot, grün und blau leuchten. Die Armbewegung des Originals haben wir entfernt.

            1. Schaut euch die Datei an: Doppelklick auf `beispiele/g1_audio_beispiel.py`.
            2. Startet es – **nach Absprache, nur eine Gruppe gleichzeitig** – entweder unten oder im Terminal:
               `cd ~/academy/tag_1/beispiele && python3 g1_audio_beispiel.py eth0`

            `eth0` ist die Netzwerkschnittstelle, über die der Jetson mit dem Roboter verbunden ist.
        """),
        C("!python3 beispiele/g1_audio_beispiel.py eth0"),
        M("""
            **Euer Ergebnis:** Was hat der Roboter gemacht? _Hier eintragen._
        """),
    ],
)

T1_04 = Unit(
    nr="04", slug="sdk_wrapper_lautsprecher_licht", titel="SDK-Wrapper und erste Programmieraufgaben",
    dauer="75 min", typ="Praxis",
    kurz="Den Academy-Wrapper G1 verwenden: sprechen lassen und das Kopflicht steuern.",
    lernziele=[
        "Den Aufbau des SDK-Wrappers <code>sdk_wrapper.G1</code> verstehen.",
        "Ein G1-Objekt erzeugen und Methoden mit Parametern aufrufen.",
        "Sprachausgabe (<code>say</code>) und Kopflicht (<code>set_headlight</code>) programmieren.",
        "Eigene Funktionen aus Wrapper-Aufrufen zusammensetzen.",
    ],
    wissen=[
        ("Was ist der SDK-Wrapper?", "<p><code>sdk_wrapper.py</code> enthält die Klasse <code>G1</code>. Sie bündelt das Unitree-SDK "
         "hinter verständlichen Methoden. Ein Objekt erzeugt man genau einmal pro Notebook:</p>"
         + code('''
            from sdk_wrapper import G1
            g1 = G1(iface="eth0", domain_id=0)   # eth0 = Verbindung zum Roboter, Domain 0
            g1.say("Hallo", language="DE")
         ''')
         + table(["Gruppe", "Beispiele"], [
             ["Zustand lesen", "<code>get_state</code>, <code>get_battery</code>, <code>get_imus</code>, <code>get_odom</code>"],
             ["Modi", "<code>damp_mode</code>, <code>prepare_mode</code>, <code>walk_mode</code>"],
             ["Laufen", "<code>loco_move</code>, <code>loco_stop</code>"],
             ["Arme und Hände", "<code>move_ll_joint</code>, <code>teach</code>/<code>repeat</code>, <code>open_dex3_hand</code>"],
             ["SLAM", "<code>start_mapping</code>, <code>relocate</code>, <code>navigate_to_point</code>"],
             ["Ton und Licht", "<code>say</code>, <code>set_headlight</code>"],
         ])
         + box("Nur ein G1 pro Kernel. Wollt ihr neu verbinden: <em>Kernel → Restart Kernel</em>, dann die Setup-Zelle erneut ausführen.", "warn")),
        ("<code>say(text, language, volume)</code>", "<p>Wandelt Text mit der lokalen Sprachsynthese <strong>Piper</strong> in Sprache um "
         "und spielt sie über den Lautsprecher ab. Sprachen: <code>\"DE\"</code>, <code>\"EN\"</code>, <code>\"FR\"</code>, <code>\"ES\"</code>, <code>\"AR\"</code>. "
         "<code>volume</code> 0–100.</p>"),
        ("<code>set_headlight(color, intensity, duration_s)</code>", ul([
            "<code>color</code>: Name (<code>\"green\"</code>, <code>\"red\"</code>, <code>\"blue\"</code>, …), <code>\"#RRGGBB\"</code> oder <code>\"R,G,B\"</code>.",
            "<code>intensity</code>: Helligkeit 0–100.",
            "<code>duration_s</code>: so lange bleibt die Farbe. Ein neuer Aufruf ersetzt den vorherigen sofort.",
            "Der Aufruf kehrt sofort zurück – für Abfolgen braucht ihr <code>time.sleep(...)</code> dazwischen.",
        ])),
    ],
    aufgabe=[ul([
        "Wrapper erzeugen und mit <code>help(...)</code> eine Methode nachschlagen.",
        "Den Roboter auf Deutsch sprechen lassen.",
        "Kopflicht setzen und eine Ampel-Abfolge programmieren.",
        "Eine Funktion <code>begruessung(name)</code> und einen eigenen „Audio-und-Licht-Modus“ schreiben.",
        "Bonus: den Akkustand ansagen.",
    ])],
    sicherheit=["Diese Einheit bewegt den Roboter nicht – nur Ton und Licht.",
                "13 Personen, ein Lautsprecher: sprecht euch ab und haltet Ansagen kurz."],
    notebook=[
        M("""
            # SDK-Wrapper: Lautsprecher und Kopflicht

            Heute benutzt ihr die fertige Klasse `G1` aus `sdk_wrapper.py`. Diese Einheit bewegt den Roboter nicht – nur Ton und Licht.
        """),
        M("## Setup – Verbindung zum Roboter"),
        C('''
            import time
            from sdk_wrapper import G1

            # Genau EIN G1-Objekt pro Notebook-Kernel.
            g1 = G1(iface="eth0", domain_id=0)
        ''', '''
            import time
            from sdk_wrapper import G1

            # TODO: Erzeugt genau EIN G1-Objekt mit iface="eth0" und domain_id=0.
            g1 = None
        '''),
        M("""
            ## Aufgabe 1 – Methoden nachschlagen
            Mit `help(...)` zeigt Python die Dokumentation einer Methode. Schlagt `g1.set_headlight` nach.
        """),
        C("help(g1.set_headlight)", "# TODO: Dokumentation von g1.set_headlight anzeigen\n"),
        M("""
            ## Aufgabe 2 – Sprechen
            Lasst den Roboter einen kurzen deutschen Satz mit Lautstärke 80 sagen.
        """),
        C('g1.say("Hallo, ich bin der G1 der EF Robotics Academy.", language="DE", volume=80)',
          '# TODO: g1.say(...) mit einem deutschen Satz, language="DE", volume=80\n'),
        M("""
            ## Aufgabe 3 – Kopflicht
            Setzt das Licht für 10 Sekunden auf Gelb mit voller Helligkeit.
        """),
        C('g1.set_headlight(color="yellow", intensity=100, duration_s=10)',
          '# TODO: g1.set_headlight(...) gelb, Helligkeit 100, 10 Sekunden\n'),
        M("""
            ## Aufgabe 4 – Ampel
            Schreibt eine Funktion `ampel()`: **rot** 3 s → **gelb** 1 s → **grün** 3 s.
            `set_headlight` kehrt sofort zurück – wartet deshalb mit `time.sleep(...)`.
        """),
        C('''
            def ampel():
                for farbe, dauer in [("red", 3), ("yellow", 1), ("green", 3)]:
                    g1.set_headlight(color=farbe, intensity=100, duration_s=dauer)
                    time.sleep(dauer)

            ampel()
        ''', '''
            def ampel():
                # TODO: rot 3 s, gelb 1 s, grün 3 s
                # Tipp: Liste aus (farbe, dauer)-Paaren und eine for-Schleife
                ...

            ampel()
        '''),
        M("""
            ## Aufgabe 5 – Begrüßung
            Schreibt `begruessung(name)`: Licht auf Grün (5 s) und der Roboter sagt „Hallo <name>, willkommen in der Academy!“.
        """),
        C('''
            def begruessung(name):
                g1.set_headlight(color="green", intensity=80, duration_s=5)
                g1.say(f"Hallo {name}, willkommen in der Academy!", language="DE", volume=80)

            begruessung("Alex")
        ''', '''
            def begruessung(name):
                # TODO: grünes Licht für 5 s, dann Begrüßung mit dem Namen sprechen
                ...

            begruessung("Alex")
        '''),
        M("""
            ## Aufgabe 6 – Ein eigener „Modus“
            Ein Modus ist hier einfach eine Funktion, die mehrere Aktionen bündelt. Schreibt `eigener_modus()`:
            1. Ansage „Ich wechsle in den eigenen Modus“,
            2. blaues Licht mit Helligkeit 60 für 5 Sekunden,
            3. eine kurze Statusmeldung mit `print`.

            Erlaubt sind nur `say` und `set_headlight` – **keine** Bewegungs- oder Modus-Befehle.
        """),
        C('''
            def eigener_modus():
                g1.say("Ich wechsle in den eigenen Modus.", language="DE", volume=80)
                g1.set_headlight("blue", intensity=60, duration_s=5)
                print("Eigener Modus: Ansage gemacht, blaues Licht an.")

            eigener_modus()
        ''', '''
            def eigener_modus():
                # TODO: Ansage, blaues Licht (60 %, 5 s), Statusmeldung
                ...

            eigener_modus()
        '''),
        M("""
            ## Bonus – Akkustand ansagen
            `g1.get_battery()` liefert ein Dictionary. Der Ladezustand in Prozent steht in `["bms"]["soc"]`.
        """),
        C('''
            soc = g1.get_battery()["bms"]["soc"]
            print("Akku:", soc, "%")
            g1.say(f"Mein Akku ist zu {soc} Prozent geladen.", language="DE", volume=80)
        ''', '''
            soc = ...   # TODO: Ladezustand aus g1.get_battery() lesen
            print("Akku:", soc, "%")
            # TODO: Ladezustand ansagen
        '''),
    ],
)

# ==========================================================================
# TAG 2
# ==========================================================================
T2_01 = Unit(
    nr="01", slug="wlan_und_datenschutz", titel="WLAN-Verbindung und Datenschutz",
    dauer="45 min", typ="Theorie + Praxis",
    kurz="Wie der Roboter vernetzt ist – und wie man verantwortungsvoll mit seinen Daten umgeht.",
    lernziele=[
        "Das interne Roboternetz und das WLAN unterscheiden.",
        "Netzwerkschnittstellen und Erreichbarkeit selbst prüfen.",
        "Erkennen, welche Roboterdaten personenbezogen sein können.",
        "Grundregeln für den sicheren Umgang mit Daten und Zugangsschlüsseln anwenden.",
    ],
    wissen=[
        ("Zwei Netze", table(["Netz", "Schnittstelle", "Wozu"], [
            ["Roboter-intern 192.168.123.0/24", "<code>eth0</code>", "Mainboard (.161), Jetson (.164), LiDAR (.120) – hier läuft DDS"],
            ["WLAN", "Name beginnt mit <code>wl</code> (<code>wlan0</code> oder USB-Stick <code>wlx…</code>)", "Euer Laptop → JupyterHub; Internet für Updates und Cloud-KI"],
        ]) + ul([
            "Robotersteuerung läuft <strong>immer</strong> über <code>eth0</code> – deshalb <code>G1(iface=\"eth0\")</code>.",
            "Ins WLAN kommt der Roboter über die Unitree-App oder auf dem Jetson mit <code>nmcli</code> (Trainer).",
            "Einen eigenen Access Point bietet der Roboter für die App-Ersteinrichtung.",
        ])),
        ("Welche Daten erzeugt der Roboter?", table(["Quelle", "Daten", "Personenbezug möglich?"], [
            ["Kamera (RealSense)", "Farb- und Tiefenbilder", "<strong>Ja</strong> – Gesichter, Personen im Raum"],
            ["Mikrofone", "Sprache", "<strong>Ja</strong> – Stimmen, Gesprächsinhalte"],
            ["LiDAR / SLAM-Karte", "3D-Punktwolke, Raumkarte", "Teilweise – Grundriss von Räumen"],
            ["Logs, Notebooks", "Zeitstempel, Benutzernamen", "Teilweise"],
            ["Gelenk- und IMU-Daten", "Winkel, Kräfte", "In der Regel nein"],
        ])),
        ("Grundsätze (DSGVO)", ul([
            "<strong>Zweckbindung:</strong> Nur für den Kurszweck aufnehmen.",
            "<strong>Datenminimierung:</strong> Nur so viel wie nötig – lieber ein Einzelbild als ein Video.",
            "<strong>Transparenz und Einwilligung:</strong> Personen im Bild vorher fragen.",
            "<strong>Speicherbegrenzung:</strong> Aufnahmen nach dem Kurs löschen.",
            "<strong>Lokal vor Cloud:</strong> Ollama läuft auf dem Roboter. Bilder an die OpenAI-API verlassen das Gerät.",
        ]) + box("Diese Seite ist eine Einführung, keine Rechtsberatung. Verbindlich sind die Regeln eures Unternehmens.", "hint")),
        ("Zugangsschlüssel", ul([
            "API-Schlüssel (z. B. <code>OPENAI_API_KEY</code>) sind Passwörter: nicht ausgeben, nicht in Notebooks schreiben, nicht teilen.",
            "Sie stehen als Umgebungsvariable bereit – im Code nur <code>os.environ[...]</code> verwenden, nie den Wert.",
            "Eure Home-Ordner sind privat; andere Teilnehmer können eure Dateien nicht lesen.",
        ])),
    ],
    aufgabe=[ul(["Netzwerkschnittstellen und Erreichbarkeit im Notebook prüfen.",
                 "Datenschutz-Fragen im Notebook beantworten."])],
    sicherheit=["Diese Einheit bewegt den Roboter nicht. Ändert keine Netzwerkeinstellungen – das ist Aufgabe des Trainers."],
    notebook=[
        M("""
            # WLAN-Verbindung und Datenschutz

            Diese Einheit liest nur Informationen – sie ändert nichts am Netzwerk und bewegt den Roboter nicht.
        """),
        M("""
            ## Aufgabe 1 – Schnittstellen anzeigen
            `ip -br addr` listet alle Netzwerkschnittstellen mit ihren Adressen. Findet `eth0` (Roboternetz) und die WLAN-Schnittstelle (Name beginnt mit `wl`, an diesem Roboter ein USB-WLAN-Stick `wlx…`).
        """),
        C("!ip -br addr"),
        M("""
            ## Aufgabe 2 – Welche Schnittstelle führt ins Roboternetz?
            Schreibt eine Funktion, die die IPv4-Adresse einer Schnittstelle zurückgibt, findet die WLAN-Schnittstelle automatisch und prüft, dass `eth0` im Netz `192.168.123.x` liegt.
        """),
        C('''
            import subprocess

            def ipv4(schnittstelle):
                ausgabe = subprocess.run(["ip", "-4", "-br", "addr", "show", schnittstelle],
                                         capture_output=True, text=True).stdout.split()
                return ausgabe[2].split("/")[0] if len(ausgabe) >= 3 else None

            def wlan_schnittstelle():
                namen = subprocess.run(["ls", "/sys/class/net"], capture_output=True, text=True).stdout.split()
                return next((n for n in namen if n.startswith("wl")), None)

            eth0 = ipv4("eth0")
            wlan = wlan_schnittstelle()
            print("eth0:", eth0)
            print(f"WLAN ({wlan}):", ipv4(wlan) if wlan else None)
            print("eth0 im Roboternetz:", bool(eth0) and eth0.startswith("192.168.123."))
        ''', '''
            import subprocess

            def ipv4(schnittstelle):
                ausgabe = subprocess.run(["ip", "-4", "-br", "addr", "show", schnittstelle],
                                         capture_output=True, text=True).stdout.split()
                # Format: <name> <status> <adresse/präfix> ...
                ...   # TODO: Adresse ohne "/präfix" zurückgeben, oder None

            def wlan_schnittstelle():
                namen = subprocess.run(["ls", "/sys/class/net"], capture_output=True, text=True).stdout.split()
                ...   # TODO: ersten Namen zurückgeben, der mit "wl" beginnt, sonst None

            eth0 = ipv4("eth0")
            wlan = wlan_schnittstelle()
            print("eth0:", eth0)
            print(f"WLAN ({wlan}):", ipv4(wlan) if wlan else None)
            # TODO: prüfen und ausgeben, ob eth0 mit "192.168.123." beginnt
        '''),
        M("""
            ## Aufgabe 3 – Erreichbarkeit
            Prüft mit `ping`, ob das Mainboard (`192.168.123.161`) antwortet.
        """),
        C("!ping -c 3 -W 1 192.168.123.161", "# TODO: ping mit 3 Paketen an das Mainboard\n"),
        M("""
            ## Aufgabe 4 – Zugangsschlüssel richtig verwenden
            Prüft, **ob** ein OpenAI-Schlüssel gesetzt ist – ohne ihn auszugeben.
        """),
        C('''
            import os
            schluessel = os.environ.get("OPENAI_API_KEY", "")
            print("OpenAI-Schlüssel gesetzt:", bool(schluessel), "| Länge:", len(schluessel))
            # NICHT: print(schluessel)
        ''', '''
            import os
            # TODO: prüfen, ob OPENAI_API_KEY gesetzt ist, und nur True/False ausgeben – nie den Wert.
        '''),
        M("""
            ## Aufgabe 5 – Datenschutz-Fragen
            Beantwortet die Fragen direkt in dieser Zelle (Doppelklick zum Bearbeiten).

            1. Ihr wollt testen, ob der Roboter eine Tasse erkennt. Welche Aufnahme ist datensparsamer – ein Video vom Raum oder ein Einzelbild vom Tisch?
               **Antwort:**
            2. Der Chatbot soll ein Kamerabild beschreiben. Was ist der Unterschied zwischen einem lokalen Modell (Ollama) und der OpenAI-API?
               **Antwort:**
            3. Eine Kollegin läuft während einer Aufnahme durchs Bild. Was tut ihr?
               **Antwort:**
            4. Wo darf ein API-Schlüssel stehen, wo nicht?
               **Antwort:**
        """),
    ],
)

T2_02 = Unit(
    nr="02", slug="betriebsmodi", titel="Betriebsmodi und Moduswechsel",
    dauer="60 min", typ="Praxis",
    kurz="Roboterzustand lesen und sicher zwischen damp, prepare und walk wechseln.",
    lernziele=[
        "Den Zustand des Roboters mit <code>get_state()</code> und <code>get_fsm()</code> lesen.",
        "Die Modusleiter damp → prepare → walk schrittweise und kontrolliert durchlaufen.",
        "Prüfen, ob ein Moduswechsel tatsächlich angekommen ist.",
    ],
    wissen=[
        ("Zustand lesen", table(["Methode", "Liefert"], [
            ["<code>g1.get_fsm()</code>", "<code>{\"id\": …, \"mode\": …}</code> – aktueller Modus"],
            ["<code>g1.get_state()</code>", "Gesamtbild: FSM, Gangart, Akku, Gelenke, Dienste, SLAM"],
            ["<code>g1.get_battery()</code>", "Akkudaten, Ladezustand in <code>[\"bms\"][\"soc\"]</code>"],
            ["<code>g1.get_lowstate()</code>", "Gelenkwinkel, -geschwindigkeiten, -momente und IMU"],
        ])),
        ("Moduswechsel", table(["Methode", "FSM-ID", "Wann"], [
            ["<code>g1.damp_mode()</code>", "1", "Sicherer Rückfallzustand, vor dem Aufstehen und im Notfall"],
            ["<code>g1.prepare_mode()</code>", "4", "Aufstehen / Bereitschaft"],
            ["<code>g1.walk_mode(waist_locked=False)</code>", "501", "Balancieren und Laufen (an diesem Roboter so verwenden)"],
        ]) + "<p>Regel: <strong>immer eine Stufe nach der anderen</strong>, dazwischen mit <code>get_fsm()</code> prüfen. "
         "Nie direkt in <code>run_mode()</code>.</p>" + box(GANTRY, "warn")),
    ],
    aufgabe=[ul(["Zustand, Modus und Akku lesen.",
                 "Eine Funktion <code>modus_anzeigen()</code> schreiben.",
                 "damp → prepare → walk mit Prüfung nach jedem Schritt, zurück in damp."])],
    sicherheit=[GANTRY] + [s for s in [
        "Eine Person hält die Fernbedienung. Abstand halten, der Roboter steht in prepare auf.",
        "Immer nur eine Gruppe wechselt Modi – alle anderen lesen nur."]],
    notebook=[
        M("""
            # Betriebsmodi und Moduswechsel

            **Bevor ihr Modus-Zellen startet:** Roboter am Haltegestell, Fernbedienung in der Hand einer zweiten Person, nur eure Gruppe steuert.
        """),
        M("## Setup"),
        C('''
            import time
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
        '''),
        M("""
            ## Aufgabe 1 – Zustand lesen
            Lest den aktuellen Modus mit `g1.get_fsm()` und den Akkustand. Schaut euch auch die Schlüssel von `g1.get_state()` an.
        """),
        C('''
            print("FSM:", g1.get_fsm())
            print("Akku:", g1.get_battery()["bms"]["soc"], "%")
            zustand = g1.get_state()
            print("Schlüssel von get_state():", list(zustand.keys()))
        ''', '''
            # TODO: Modus ausgeben (g1.get_fsm())
            # TODO: Akkustand ausgeben
            # TODO: get_state() aufrufen und die Schlüssel (keys) ausgeben
        '''),
        M("""
            ## Aufgabe 2 – `modus_anzeigen()`
            Schreibt eine Funktion, die die FSM-ID in einen lesbaren Namen übersetzt und ausgibt, z. B. `Modus: damp (1)`.
        """),
        C('''
            MODUS_NAMEN = {0: "zero_torque", 1: "damp", 4: "prepare", 500: "walk", 501: "walk (Hüfte frei)", 802: "run"}

            def modus_anzeigen():
                fsm = g1.get_fsm() or {}
                fsm_id = fsm.get("id")
                print(f"Modus: {MODUS_NAMEN.get(fsm_id, 'unbekannt')} ({fsm_id})")
                return fsm_id

            modus_anzeigen()
        ''', '''
            MODUS_NAMEN = {0: "zero_torque", 1: "damp", 4: "prepare", 500: "walk", 501: "walk (Hüfte frei)", 802: "run"}

            def modus_anzeigen():
                # TODO: FSM-ID mit g1.get_fsm() lesen (kann None sein!),
                #       Namen aus MODUS_NAMEN holen, ausgeben und die ID zurückgeben
                ...

            modus_anzeigen()
        '''),
        M("""
            ## Aufgabe 3 – damp
            Schaltet in `damp` und prüft danach den Modus. Wartet kurz, bis der Wechsel angekommen ist.
        """),
        C('''
            g1.damp_mode()
            time.sleep(1)
            modus_anzeigen()
        ''', '''
            # TODO: in damp schalten, 1 s warten, Modus anzeigen
        '''),
        M("""
            ## Aufgabe 4 – prepare
            **Nur wenn Aufgabe 3 `damp (1)` gezeigt hat.** Der Roboter richtet sich auf – Abstand halten.
        """),
        C('''
            g1.prepare_mode()
            time.sleep(3)
            modus_anzeigen()
        ''', '''
            # TODO: prepare_mode(), 3 s warten, Modus anzeigen
        '''),
        M("""
            ## Aufgabe 5 – walk
            **Nur wenn Aufgabe 4 `prepare (4)` gezeigt hat.** An diesem Roboter: `walk_mode(waist_locked=False)` (sendet FSM 501).
        """),
        C('''
            g1.walk_mode(waist_locked=False)
            time.sleep(2)
            modus_anzeigen()
        ''', '''
            # TODO: walk_mode(waist_locked=False), 2 s warten, Modus anzeigen
        '''),
        M("""
            ## Aufgabe 6 – zurück in den sicheren Zustand
            Beendet jede Sitzung in `damp` (Roboter am Gestell!).
        """),
        C('''
            g1.damp_mode()
            time.sleep(1)
            modus_anzeigen()
        ''', '''
            # TODO: zurück in damp und prüfen
        '''),
    ],
)

T2_03 = Unit(
    nr="03", slug="fortbewegung", titel="Grundlegende Fortbewegung",
    dauer="60 min", typ="Praxis",
    kurz="Mit Geschwindigkeitsbefehlen gehen, drehen und einen einfachen Weg abfahren.",
    lernziele=[
        "Einen zeitbegrenzten Bewegungsbefehl mit <code>loco_move</code> geben.",
        "Odometrie vor und nach einer Bewegung vergleichen.",
        "Mehrere Bewegungen zu einem Weg zusammensetzen.",
    ],
    wissen=[
        ("Bewegungsbefehle", table(["Parameter", "Einheit", "Bedeutung"], [
            ["<code>vx</code>", "m/s", "vorwärts (+) / rückwärts (−)"],
            ["<code>vy</code>", "m/s", "seitwärts links (+) / rechts (−)"],
            ["<code>vyaw</code>", "rad/s", "drehen links (+) / rechts (−)"],
            ["<code>duration_s</code>", "s", "so lange laufen, danach automatisch Stopp"],
        ]) + code('g1.loco_move(vx=0.2, vy=0, vyaw=0, duration_s=2)   # 2 s mit 0,2 m/s vorwärts\ng1.loco_stop()                                       # sofort anhalten')
         + "<p>Eine Vierteldrehung sind π/2 ≈ 1,57 rad. Mit 5 s Dauer braucht man <code>vyaw = 1.57 / 5</code> ≈ 0,31 rad/s.</p>"),
        ("Odometrie", "<p><code>g1.get_odom()</code> liefert die geschätzte Position (<code>position</code>: x, y, z in m) relativ zum Startpunkt. "
         "Sie driftet mit der Zeit – für genaue Positionen gibt es SLAM (Einheit 04).</p>"),
    ],
    aufgabe=[ul(["Roboter in walk bringen.", "Odometrie lesen.", "Kurz vorwärts gehen und die zurückgelegte Strecke berechnen.",
                 "Einen U-förmigen Weg abfahren."])],
    sicherheit=["Freie Fläche von mindestens 3 × 3 m, niemand im Laufweg.",
                "Eine Person mit Fernbedienung direkt daneben – bei Problemen <code>damp</code>.",
                "Kleine Geschwindigkeiten (≤ 0,3 m/s). <code>g1.loco_stop()</code> hält sofort an."],
    notebook=[
        M("""
            # Grundlegende Fortbewegung

            **Vor dem Start:** freie Fläche, niemand im Laufweg, Fernbedienung bereit.
        """),
        M("## Setup – in den Laufmodus wechseln (wie in Einheit 02)"),
        C('''
            import math
            import time
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            print("FSM:", g1.get_fsm())
        '''),
        C('''
            # Nur ausführen, wenn der Roboter noch nicht läuft. Schritt für Schritt!
            g1.damp_mode();    time.sleep(1)
            g1.prepare_mode(); time.sleep(3)
            g1.walk_mode(waist_locked=False); time.sleep(2)
            print("FSM:", g1.get_fsm())
        '''),
        M("""
            ## Aufgabe 1 – Odometrie lesen
            Gebt die aktuelle Position (`position`) aus.
        """),
        C('''
            start = g1.get_odom()["position"]
            print("Start x, y:", round(start[0], 2), round(start[1], 2))
        ''', '''
            start = ...   # TODO: Position aus g1.get_odom() lesen
            print("Start x, y:", round(start[0], 2), round(start[1], 2))
        '''),
        M("""
            ## Aufgabe 2 – vorwärts gehen und Strecke messen
            Geht 3 s mit 0,2 m/s vorwärts. Berechnet danach die zurückgelegte Strecke aus den Odometrie-Positionen
            (Abstand zweier Punkte: `math.hypot(dx, dy)`). Erwartet etwa 0,6 m.
        """),
        C('''
            g1.loco_move(vx=0.2, vy=0, vyaw=0, duration_s=3)
            ende = g1.get_odom()["position"]
            strecke = math.hypot(ende[0] - start[0], ende[1] - start[1])
            print(f"Zurückgelegt: {strecke:.2f} m")
        ''', '''
            # TODO: 3 s mit 0,2 m/s vorwärts
            ende = ...      # TODO: neue Position
            strecke = ...   # TODO: Abstand zwischen start und ende
            print(f"Zurückgelegt: {strecke:.2f} m")
        '''),
        M("""
            ## Aufgabe 3 – drehen
            Dreht euch in 5 s um 90° nach links.
        """),
        C('''
            viertel = math.pi / 2
            g1.loco_move(vx=0, vy=0, vyaw=viertel / 5, duration_s=5)
        ''', '''
            viertel = math.pi / 2
            # TODO: in 5 s um 90° nach links drehen (vyaw = Winkel / Zeit)
        '''),
        M("""
            ## Aufgabe 4 – ein U-förmiger Weg
            Schreibt `u_weg()`: vorwärts → Vierteldrehung → vorwärts → Vierteldrehung → vorwärts, dann `g1.loco_stop()`.
            Jede Teilbewegung dauert 5 s, vorwärts mit 0,2 m/s.
        """),
        C('''
            def u_weg():
                drehung = (math.pi / 2) / 5
                try:
                    g1.loco_move(vx=0.2, vy=0, vyaw=0, duration_s=5)
                    g1.loco_move(vx=0, vy=0, vyaw=drehung, duration_s=5)
                    g1.loco_move(vx=0.2, vy=0, vyaw=0, duration_s=5)
                    g1.loco_move(vx=0, vy=0, vyaw=drehung, duration_s=5)
                    g1.loco_move(vx=0.2, vy=0, vyaw=0, duration_s=5)
                finally:
                    g1.loco_stop()   # hält auch an, wenn ihr die Zelle abbrecht

            u_weg()
        ''', '''
            def u_weg():
                drehung = (math.pi / 2) / 5
                try:
                    ...   # TODO: fünf loco_move-Aufrufe (vor, drehen, vor, drehen, vor)
                finally:
                    g1.loco_stop()   # hält auch an, wenn ihr die Zelle abbrecht

            u_weg()
        '''),
        M("**Zum Schluss:** Roboter zurück ans Gestell und `g1.damp_mode()` – oder mit der Fernbedienung."),
    ],
)

T2_04 = Unit(
    nr="04", slug="slam", titel="SLAM – Simultaneous Localization and Mapping",
    dauer="75 min", typ="Theorie + Praxis",
    kurz="Eine Karte erstellen, sich darin lokalisieren und zu gespeicherten Punkten navigieren.",
    lernziele=[
        "Erklären, was SLAM ist und warum Odometrie allein nicht reicht.",
        "Eine Karte mit dem LiDAR aufnehmen und speichern.",
        "Den Roboter relokalisieren und benannte Punkte anlegen.",
        "Die Punktwolke visualisieren und zu einem Punkt navigieren.",
    ],
    wissen=[
        ("Was ist SLAM?", "<p><strong>S</strong>imultaneous <strong>L</strong>ocalization <strong>a</strong>nd <strong>M</strong>apping: "
         "Der Roboter baut eine Karte der Umgebung und bestimmt <em>gleichzeitig</em> seine eigene Position darin. "
         "Grundlage ist das LiDAR – es misst ringsum Abstände und liefert eine 3D-Punktwolke.</p>"
         + table(["Begriff", "Bedeutung"], [
             ["Kartierung (Mapping)", "Punktwolken werden zu einer Karte zusammengesetzt"],
             ["Lokalisierung", "Wo bin ich in einer bekannten Karte? (x, y, Blickrichtung yaw)"],
             ["Relokalisierung", "Nach dem Start die eigene Position in einer gespeicherten Karte wiederfinden"],
             ["Odometrie", "Position aus Schritten/IMU – driftet, deshalb SLAM"],
         ]) + img("slam-map-real.jpg", "SLAM-Karte eines Raums", "70%")),
        ("Der Ablauf mit dem Wrapper", table(["Schritt", "Methode"], [
            ["1. Kartierung starten", "<code>g1.start_mapping(slam_type=\"indoor\")</code>"],
            ["2. Raum abfahren", "mit der <strong>Fernbedienung</strong>, alle Wände einmal „sehen“"],
            ["3. Karte speichern", "<code>g1.stop_mapping()</code>"],
            ["4. Relokalisieren", "<code>g1.relocate()</code>"],
            ["5. Punkt speichern", "<code>g1.add_point(\"name\")</code>"],
            ["6. Hinnavigieren", "<code>g1.navigate_to_point(\"name\")</code>"],
            ["Unterbrechen", "<code>g1.pause_nav()</code> / <code>g1.resume_nav()</code> / <code>g1.loco_stop()</code>"],
        ]) + box("Fehler 509 „matching degree is low“ beim Relokalisieren: Der Roboter erkennt die Umgebung nicht. "
                 "Karte vollständiger aufnehmen und in einem kartierten Bereich relokalisieren.", "hint")),
    ],
    aufgabe=[ul(["Karte aufnehmen (Roboter mit Fernbedienung durch den Raum steuern).",
                 "Punktwolke während der Kartierung plotten.",
                 "Karte speichern, relokalisieren, Punkte <code>start</code> und <code>ziel</code> anlegen.",
                 "Zu <code>ziel</code> navigieren und zurück."])],
    sicherheit=["Der Roboter fährt beim Navigieren selbstständig – Laufweg freihalten.",
                "Die Karte ist für den Roboter gemeinsam: nur eine Gruppe kartiert, die anderen schauen zu.",
                "Fernbedienung bereit, <code>g1.loco_stop()</code> hält auch während der Navigation an."],
    notebook=[
        M("""
            # SLAM – Karte, Lokalisierung, Navigation

            **Eine Gruppe pro Karte.** Der Roboter ist im Laufmodus (Einheit 02), Laufweg frei, Fernbedienung bereit.
        """),
        M("## Setup"),
        C('''
            import time
            import numpy as np
            import matplotlib.pyplot as plt
            from sdk_wrapper import G1

            g1 = G1(iface="eth0", domain_id=0)
            print("FSM:", g1.get_fsm())
        '''),
        M("""
            ## Aufgabe 1 – Kartierung starten
            Startet die Kartierung. Danach steuert eine Person den Roboter **mit der Fernbedienung** langsam durch den ganzen Raum und zurück zum Start.
        """),
        C('g1.start_mapping(slam_type="indoor")', '# TODO: Kartierung starten (Innenraum)\n'),
        M("""
            ## Aufgabe 2 – die Karte ansehen
            Während der Kartierung liefert `g1.get_point_cloud()` die aktuelle Punktwolke als Liste von `(x, y, z)`.
            Zeichnet x und y als Streudiagramm – die Umrisse des Raums werden sichtbar. Führt die Zelle mehrmals aus.
        """),
        C('''
            punkte = np.array(g1.get_point_cloud())
            print("Punkte:", len(punkte))
            if len(punkte):
                plt.figure(figsize=(6, 6))
                plt.scatter(punkte[:, 0], punkte[:, 1], s=0.5)
                plt.gca().set_aspect("equal")
                plt.xlabel("x [m]"); plt.ylabel("y [m]"); plt.title("SLAM-Punktwolke (Draufsicht)")
                plt.show()
        ''', '''
            punkte = np.array(g1.get_point_cloud())
            print("Punkte:", len(punkte))
            if len(punkte):
                # TODO: Streudiagramm von x (Spalte 0) gegen y (Spalte 1), gleiche Achsenskalierung
                ...
        '''),
        M("""
            ## Aufgabe 3 – Karte speichern
            Wenn der Raum vollständig ist: speichern. Das dauert einige Sekunden.
        """),
        C("g1.stop_mapping()", "# TODO: Kartierung beenden und speichern\n"),
        M("""
            ## Aufgabe 4 – relokalisieren und Punkte speichern
            Relokalisiert euch in der gespeicherten Karte. Speichert die aktuelle Position als `start`.
            Fahrt dann mit der Fernbedienung an eine andere Stelle und speichert sie als `ziel`.
        """),
        C('''
            print(g1.relocate())
            time.sleep(2)
            print("Position:", g1.get_slam_pose())
            g1.add_point("start")
        ''', '''
            # TODO: relokalisieren und Ergebnis ausgeben
            # TODO: Position mit g1.get_slam_pose() ausgeben
            # TODO: Punkt "start" speichern
        '''),
        C('''
            # Erst mit der Fernbedienung an die Zielstelle fahren, dann ausführen:
            g1.add_point("ziel")
            print(open("slam_points.json").read())
        ''', '''
            # Erst mit der Fernbedienung an die Zielstelle fahren, dann ausführen:
            # TODO: Punkt "ziel" speichern und slam_points.json ausgeben
        '''),
        M("""
            ## Aufgabe 5 – navigieren
            Fahrt mit der Fernbedienung zurück in die Nähe von `start`. Navigiert dann selbstständig zu `ziel` und wieder zurück.
            `navigate_to_point` wartet bis zur Ankunft (oder Timeout) und gibt ein Ergebnis zurück.
        """),
        C('''
            ergebnis = g1.navigate_to_point("ziel", timeout_s=120)
            print(ergebnis)
            ergebnis = g1.navigate_to_point("start", timeout_s=120)
            print(ergebnis)
        ''', '''
            # TODO: zu "ziel" navigieren, Ergebnis ausgeben
            # TODO: zurück zu "start"
        '''),
        M("""
            Abbrechen während der Fahrt: `g1.pause_nav()` (pausieren), `g1.resume_nav()` (weiter), `g1.loco_stop()` (Stopp).
        """),
    ],
)

T2_05 = Unit(
    nr="05", slug="gelenk_und_fingersteuerung", titel="Low-Level-Gelenksteuerung und Fingersteuerung",
    dauer="60 min", typ="Praxis",
    kurz="Einzelne Armgelenke direkt ansteuern und die Dex3-Hand öffnen, schließen und fühlen lassen.",
    lernziele=[
        "Gelenkwinkel lesen und ein einzelnes Armgelenk relativ zur aktuellen Stellung bewegen.",
        "Verstehen, was <code>kp</code> und <code>kd</code> bewirken.",
        "Die Kontrolle mit <code>release_arms()</code> / <code>engage_arms()</code> sauber übergeben.",
        "Die Dex3-Hand öffnen, schließen, prozentual greifen und die Tastsensoren lesen.",
    ],
    wissen=[
        ("Wie wird ein Gelenk gesteuert?", "<p>Jedes Gelenk verhält sich wie eine virtuelle Feder mit Dämpfer:</p>"
         + table(["Größe", "Bedeutung"], [
             ["<code>q</code>", "Zielwinkel in rad"],
             ["<code>kp</code>", "Steifigkeit: wie stark das Gelenk zum Ziel zieht"],
             ["<code>kd</code>", "Dämpfung: bremst schnelle Bewegungen (im Wrapper auf max. 10 begrenzt)"],
             ["<code>tau</code>", "zusätzliches Vorsteuer-Drehmoment (meist 0)"],
         ]) + "<p>Moment ≈ <code>kp·(q_ziel − q) + kd·(dq_ziel − dq) + tau</code></p>"),
        ("Arme und der Gangregler", ul([
            "Armbefehle gehen über das Topic <code>rt/arm_sdk</code> und werden mit dem Gangregler „AI Sport“ <strong>überblendet</strong>.",
            "<code>g1.release_arms()</code> gibt die Arme weich an AI Sport zurück; <code>g1.engage_arms()</code> übernimmt sie weich.",
            "<code>g1.move_ll_joint(gelenk, q, kp=…, kd=…)</code> bewegt ein Gelenk (12–28) und hält alle anderen Armgelenke fest.",
            "Die Geschwindigkeit ist auf 0,6 rad/s begrenzt.",
        ]) + table(["Gelenk", "rechts", "links"], [["Schulter Pitch", "22", "15"], ["Schulter Roll", "23", "16"], ["Ellbogen", "25", "18"]])),
        ("Die Dex3-Hand", ul([
            "7 Gelenke je Hand: Daumen (3) und zwei Finger (je 2), eigenes Topic <code>rt/dex3/&lt;seite&gt;/cmd</code>.",
            "<code>open_dex3_hand(\"right\")</code>, <code>close_dex3_hand(\"right\")</code>, <code>grip_dex3_hand(\"right\", prozent)</code>.",
            "<code>release_fingers()</code> macht die Finger nachgiebig (z. B. zum Führen per Hand).",
            "<code>get_dex3_tactile_pressures()</code> liefert die Druckwerte der Tastsensoren.",
        ]) + img("dex3_hand.jpg", "Dex3-Hand", "50%")),
    ],
    aufgabe=[ul(["Winkel der rechten Schulter lesen.", "Das Gelenk um kleine Beträge bewegen (Δ ≤ 0,3 rad).",
                 "Kontrolle zurückgeben und wieder übernehmen.", "Hand öffnen, schließen, zu 50 % greifen, Tastsensoren lesen."])],
    sicherheit=["Immer zuerst den aktuellen Winkel lesen und nur <strong>kleine Änderungen</strong> davon befehlen – nie einen beliebigen absoluten Winkel.",
                "Niemand im Bewegungsbereich der Arme. Finger nicht zwischen die Dex3-Finger.",
                "Vor dem Schließen der Hand: zuerst öffnen."],
    extras=["kurs_util.py"],
    notebook=[
        M("""
            # Gelenk- und Fingersteuerung

            Der Roboter steht am Gestell (prepare/walk). **Niemand im Bewegungsbereich der Arme.**
        """),
        M("## Setup"),
        C('''
            import time
            from sdk_wrapper import G1
            from kurs_util import SCHULTER_ROLL, NACH_AUSSEN, dex3_hand_waehlen

            g1 = G1(iface="eth0", domain_id=0)
            SEITE = dex3_hand_waehlen(g1)          # SEITE, sonst die Hand, die gerade antwortet
            SCHULTER = SCHULTER_ROLL[SEITE]        # rechts 23, links 16
            AUSSEN = NACH_AUSSEN[SEITE]            # Vorzeichen für "Arm nach außen"
            print("Seite:", SEITE, "| Schulter-Roll-Gelenk:", SCHULTER)
        '''),
        M("""
            ## Aufgabe 1 – Gelenkwinkel lesen
            `g1.get_lowstate()["joint_positions"]` ist eine Liste mit den Winkeln aller Gelenke (Index = Gelenknummer). Lest das Schulter-Roll-Gelenk eurer Seite.
        """),
        C('''
            def winkel(gelenk):
                return g1.get_lowstate()["joint_positions"][gelenk]

            print(f"Schulter (Roll): {winkel(SCHULTER):.3f} rad")
        ''', '''
            def winkel(gelenk):
                ...   # TODO: Winkel des Gelenks aus get_lowstate() zurückgeben

            print(f"Schulter (Roll): {winkel(SCHULTER):.3f} rad")
        '''),
        M("""
            ## Aufgabe 2 – ein Gelenk bewegen
            Bewegt die Schulter um **0,3 rad nach außen** (`q + AUSSEN * 0.3`) ausgehend vom **aktuellen** Winkel. Nutzt `kp=60`, `kd=2`.
        """),
        C('''
            q = winkel(SCHULTER)
            g1.move_ll_joint(SCHULTER, q + AUSSEN * 0.3, kp=60, kd=2)
            print(f"vorher {q:.3f} -> jetzt {winkel(SCHULTER):.3f}")
        ''', '''
            q = winkel(SCHULTER)
            # TODO: g1.move_ll_joint(...) auf q + AUSSEN * 0.3 mit kp=60, kd=2
            print(f"vorher {q:.3f} -> jetzt {winkel(SCHULTER):.3f}")
        '''),
        M("""
            ## Aufgabe 3 – Kontrolle zurückgeben
            Gebt die Arme an den Gangregler zurück. Der Arm geht weich in seine normale Haltung.
        """),
        C("g1.release_arms()", "# TODO: Arme freigeben\n"),
        M("""
            ## Aufgabe 4 – wieder übernehmen und zurückbewegen
            Übernehmt die Arme weich mit `engage_arms()` und bewegt die Schulter um **0,2 rad nach innen** (`q - AUSSEN * 0.2`). Danach wieder freigeben.
        """),
        C('''
            g1.engage_arms()
            q = winkel(SCHULTER)
            g1.move_ll_joint(SCHULTER, q - AUSSEN * 0.2, kp=60, kd=2)
            time.sleep(1)
            g1.release_arms()
        ''', '''
            # TODO: engage_arms(), aktuellen Winkel lesen, 0,2 rad nach innen bewegen, 1 s warten, release_arms()
        '''),
        M("""
            ## Aufgabe 5 – Steifigkeit spüren (optional, mit Trainer)
            Wiederholt Aufgabe 2 mit `kp=20` und mit `kp=80`. Drückt **vorsichtig** mit der Hand gegen den Oberarm: Was ändert sich?
            **Beobachtung:** _hier eintragen_
        """),
        M("## Aufgabe 6 – Dex3-Hand"),
        C('''
            g1.open_dex3_hand(SEITE)
            time.sleep(1)
            g1.close_dex3_hand(SEITE)
            time.sleep(1)
            g1.grip_dex3_hand(SEITE, 50)   # halb geschlossen
        ''', '''
            # TODO: Hand öffnen, 1 s warten, schließen, 1 s warten, zu 50 % greifen
        '''),
        M("""
            ## Aufgabe 7 – Tastsensoren
            Lest die Druckwerte, während ihr einen weichen Gegenstand (z. B. Schaumstoffball) in die Hand legt und wieder herausnehmt.
        """),
        C('''
            g1.open_dex3_hand(SEITE)
            for _ in range(5):
                druck = g1.get_dex3_tactile_pressures(SEITE)
                print(druck)
                time.sleep(1)
        ''', '''
            g1.open_dex3_hand(SEITE)
            # TODO: 5-mal im Sekundentakt g1.get_dex3_tactile_pressures(SEITE) ausgeben
        '''),
        C('''
            g1.release_fingers(SEITE, persistent=False)   # Finger wieder nachgiebig
            g1.release_arms()
        ''', '''
            # Zum Schluss: Finger nachgiebig machen und Arme freigeben
            # TODO
        '''),
    ],
)

T2_06 = Unit(
    nr="06", slug="teach_and_repeat", titel="Teach and Repeat",
    dauer="75 min", typ="Praxis",
    kurz="Eine Greifbewegung per Hand vormachen, aufnehmen und den Roboter ein Objekt aufheben lassen.",
    lernziele=[
        "Eine Armbewegung durch Führen per Hand aufnehmen (<code>teach</code>).",
        "Eine aufgenommene Bewegung abspielen (<code>repeat</code>).",
        "Aufnahmen und Greifen zu einem Ablauf „Objekt aufheben“ kombinieren.",
    ],
    wissen=[
        ("Teach and Repeat", "<p>Statt Gelenkwinkel zu programmieren, <strong>zeigt</strong> man dem Roboter die Bewegung: "
         "Der Arm wird nachgiebig geschaltet, ihr führt ihn per Hand, der Roboter zeichnet die Gelenkwinkel auf. "
         "Danach spielt er die Bewegung selbstständig ab.</p>"
         + table(["Methode", "Was passiert"], [
             ["<code>g1.release_arms()</code>", "Arme weich an AI Sport zurückgeben – vor dem Führen"],
             ["<code>g1.teach(\"name\")</code>", "Arm nachgiebig, Hüfte fest; nimmt auf, bis ihr <kbd>Enter</kbd> drückt"],
             ["<code>g1.repeat(\"name\")</code>", "Spielt Arm und Finger ab"],
             ["<code>nur_arm_wiederholen(g1, \"name\")</code>", "Spielt nur den Arm ab – Hand bleibt, wie sie ist (aus <code>kurs_util.py</code>)"],
         ]) + "<p>Aufnahmen werden in <code>arm_sequences.json</code> gespeichert und bleiben nach einem Kernel-Neustart erhalten.</p>"),
        ("Greifen in drei Schritten", "<p>Beim Aufheben muss die Hand <em>während</em> des Anhebens geschlossen bleiben. "
         "Deshalb nehmen wir zwei Armbewegungen auf und schließen die Hand dazwischen per Befehl:</p>"
         + table(["Schritt", "Aufnahme / Befehl"], [
             ["1. Anfahrt", "<code>teach(\"anfahrt\")</code>: von der Ruhestellung zum Objekt, Hand offen"],
             ["2. Greifen", "<code>grip_dex3_hand(SEITE, 70)</code>"],
             ["3. Anheben", "<code>teach(\"anheben\")</code>: vom Objekt ca. 15 cm nach oben"],
         ])),
    ],
    aufgabe=[ul(["Zum Üben: eine Winkbewegung aufnehmen und abspielen.",
                 "Anfahrt und Anheben aufnehmen (ohne Objekt).",
                 "Objekt hinstellen und den kompletten Ablauf <code>objekt_aufheben()</code> ausführen.",
                 "Objekt wieder absetzen und Arm freigeben."])],
    sicherheit=["Beim Führen das Gewicht des Arms mit der Hand stützen – nachgiebig heißt nicht schwerelos.",
                "Beim Abspielen bewegt sich der Arm selbstständig: Hände weg, Abstand halten.",
                "Leichtes, weiches Objekt verwenden (z. B. Schaumstoffwürfel, leerer Becher).",
                "Nach jeder Sitzung <code>g1.release_arms()</code>."],
    extras=["kurs_util.py"],
    notebook=[
        M("""
            # Teach and Repeat – ein Objekt aufheben

            Der Roboter steht am Gestell (prepare/walk). Eine Person führt den Arm, eine zweite bedient das Notebook, eine dritte hält die Fernbedienung.
        """),
        M("## Setup"),
        C('''
            import time
            from sdk_wrapper import G1
            from kurs_util import dex3_hand_waehlen, nur_arm_wiederholen

            g1 = G1(iface="eth0", domain_id=0)
            SEITE = dex3_hand_waehlen(g1)   # mit dieser Hand und diesem Arm arbeiten wir
            print("Seite:", SEITE)
        '''),
        M("""
            ## Aufgabe 1 – Üben: winken
            1. Arme freigeben.
            2. `teach("winken")` starten, den Arm auf der Seite `SEITE` zu einer Winkbewegung führen, **Enter** drücken.
            3. Mit `repeat("winken")` abspielen – Abstand halten!

            Falls sich der Arm nach `teach` steif anfühlt: `g1.release_arms()` erneut ausführen und noch einmal starten.
        """),
        C('g1.release_arms()', '# TODO: Arme freigeben\n'),
        C('g1.teach("winken")', '# TODO: Aufnahme "winken" starten (Enter beendet die Aufnahme)\n'),
        C('g1.repeat("winken")', '# TODO: "winken" abspielen\n'),
        M("""
            ## Aufgabe 2 – Anfahrt aufnehmen
            Ohne Objekt üben! Hand öffnen, Arm freigeben, dann `teach("anfahrt")`:
            führt den Arm auf der Seite `SEITE` aus der Ruhestellung **zu der Stelle, an der später das Objekt steht**, so dass es zwischen Daumen und Fingern liegen würde. Enter.
        """),
        C('''
            g1.open_dex3_hand(SEITE)
            g1.release_arms()
            g1.teach("anfahrt")
        ''', '''
            # TODO: Hand öffnen, Arme freigeben, "anfahrt" aufnehmen
        '''),
        M("""
            ## Aufgabe 3 – Anheben aufnehmen
            Der Arm steht jetzt an der Greifposition. Startet `teach("anheben")` und führt die Hand **ca. 15 cm senkrecht nach oben**. Enter.
        """),
        C('g1.teach("anheben")', '# TODO: "anheben" aufnehmen\n'),
        M("""
            ## Aufgabe 4 – der komplette Ablauf
            Schreibt `objekt_aufheben()`:
            1. Arme freigeben und 2 s warten (Arm in Ruhestellung),
            2. Hand öffnen,
            3. `nur_arm_wiederholen(g1, "anfahrt")`,
            4. mit 70 % greifen, 1 s warten,
            5. `nur_arm_wiederholen(g1, "anheben")`.

            `nur_arm_wiederholen` spielt nur den Arm ab – die Hand bleibt dabei geschlossen.
            Stellt jetzt das Objekt an die geübte Stelle.
        """),
        C('''
            def objekt_aufheben(griff_prozent=70):
                g1.release_arms()
                time.sleep(2)
                g1.open_dex3_hand(SEITE)
                nur_arm_wiederholen(g1, "anfahrt")
                g1.grip_dex3_hand(SEITE, griff_prozent)
                time.sleep(1)
                nur_arm_wiederholen(g1, "anheben")

            objekt_aufheben()
        ''', '''
            def objekt_aufheben(griff_prozent=70):
                # TODO: die fünf Schritte aus der Beschreibung
                ...

            objekt_aufheben()
        '''),
        M("""
            ## Aufgabe 5 – absetzen und aufräumen
            Haltet eine Hand unter das Objekt, öffnet die Hand und gebt den Arm frei.
            **Überlegt:** Wie würdet ihr das Absetzen ebenfalls per Teach and Repeat lösen?
        """),
        C('''
            g1.open_dex3_hand(SEITE)
            time.sleep(1)
            g1.release_arms()
        ''', '''
            # TODO: Hand öffnen, 1 s warten, Arme freigeben
        '''),
    ],
)

# ==========================================================================
COURSE = Course(
    key="einsteiger",
    titel="G1 Academy – Einsteiger",
    untertitel="Zwei Tage: den Unitree G1 bedienen, mit dem SDK-Wrapper programmieren und erste Bewegungs- und Steuerungsaufgaben umsetzen.",
    runtime_files=RUNTIME,
    days=[
        Day(1, "Grundlagen und Entwicklungsumgebung",
            "Den G1 und seine Architektur kennenlernen, ihn ohne Code bedienen und die ersten Python-Programme schreiben.",
            [T1_01, T1_02, T1_03, T1_04]),
        Day(2, "Robotersteuerung und praktische Anwendungen",
            "Netzwerk und Datenschutz verstehen, Modi wechseln, laufen, kartieren, Gelenke und Finger steuern und eine Greifbewegung anlernen.",
            [T2_01, T2_02, T2_03, T2_04, T2_05, T2_06],
            lernergebnis="Die Teilnehmer können den G1 grundlegend bedienen, einfache Programme über den SDK-Wrapper entwickeln "
                         "und erste Bewegungs- und Steuerungsaufgaben umsetzen."),
    ],
)
