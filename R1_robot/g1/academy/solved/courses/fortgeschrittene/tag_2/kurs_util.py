"""Kleine Hilfsfunktionen für die G1-Academy-Notebooks.

Bewusst klein gehalten: alles, was den Roboter steuert, steht sichtbar in den
Notebooks bzw. in sdk_wrapper.py.  Hier liegen nur Dinge, die in mehreren
Einheiten gleich gebraucht werden.
"""
from __future__ import annotations

import getpass
import re


def teilnehmer_nr() -> int:
    """Nummer N aus dem Benutzernamen teilnehmerN (0 für andere Konten)."""
    m = re.search(r"(\d+)$", getpass.getuser())
    return int(m.group(1)) if m else 0


def dashboard_port(offset: int = 0) -> int:
    """Eigener Port pro Teilnehmer, damit sich 13 Dashboards nicht stören.

    teilnehmer1 -> 8101, teilnehmer2 -> 8102, ...  Mit ``offset`` (z. B. 20)
    bekommt ein zweites Dashboard einen weiteren freien Bereich (8121, ...).
    """
    return 8100 + offset + teilnehmer_nr()


def eigenes_topic(name: str) -> str:
    """ROS-2-Topic im eigenen Namensraum, z. B. /teilnehmer3/status."""
    return f"/{getpass.getuser()}/{name.strip('/')}"


#: Schulter-Roll-Gelenk und Vorzeichen "Arm nach außen" je Seite.
SCHULTER_ROLL = {"right": 23, "left": 16}
NACH_AUSSEN = {"right": -1.0, "left": 1.0}


def dex3_hand_waehlen(g1, bevorzugt: str = "right") -> str:
    """Gibt die Seite einer Dex3-Hand zurück, die gerade Daten liefert.

    Bevorzugt ``bevorzugt``; ist diese Hand nicht erreichbar (ausgesteckt,
    Dex3-Dienst aus), wird die andere Seite verwendet.
    """
    import time

    andere = "left" if bevorzugt == "right" else "right"

    def erreichbar(seite):
        sensor = g1.get_dex3_hand_sensors(seite)
        return isinstance(sensor, dict) and sensor.get("ok", True) is not False and bool(sensor.get("positions"))

    # Der Wrapper abonniert den Hand-Zustand erst beim ersten Aufruf; die
    # ersten Abfragen liefern deshalb "hand not detected".  Kurz aufwärmen.
    for _ in range(10):
        for seite in (bevorzugt, andere):
            if erreichbar(seite):
                if seite != bevorzugt:
                    print(f"Hinweis: Dex3-Hand '{bevorzugt}' nicht erkannt – verwende '{seite}'.")
                return seite
        time.sleep(0.3)
    raise RuntimeError("Keine Dex3-Hand erkannt. Ist die Hand eingesteckt und der Dex3-Dienst aktiv?")


def nur_arm_wiederholen(g1, sequenz_name: str, speed: float = 1.0) -> dict:
    """Spielt eine mit ``g1.teach()`` aufgenommene Sequenz ab – nur den Arm.

    ``g1.repeat()`` spielt auch die aufgenommenen Fingerstellungen ab.  Beim
    Greifen wollen wir die Hand aber selbst schließen (``grip_dex3_hand``) und
    sie während des Anhebens geschlossen halten.  Deshalb wird hier dieselbe
    Trajektorie ohne Fingerdaten (``hands=None``) abgespielt.
    """
    seq = g1._load_sequences()[sequenz_name]
    if isinstance(seq, list):
        raise ValueError("Alte Wegpunkt-Sequenz – bitte mit teach() neu aufnehmen.")
    return g1.play_trajectory(seq["joints"], seq["ts"], seq["qs"], hands=None, speed=speed)
