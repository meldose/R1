#!/usr/bin/env python3
"""Baut die G1-Academy-Kurse (Einsteiger / Fortgeschrittene) aus den Inhaltsmodulen.

Single source of truth: units_einsteiger.py und units_fortgeschrittene.py.
Jede Notebook-Zelle wird einmal definiert; aus der Loesung wird automatisch die
Uebungsfassung (TODO-Skelett) erzeugt.  Ausgabe:

    courses/<level>/kursuebersicht.html
    courses/<level>/tag_N/tagN_uebersicht.html
    courses/<level>/tag_N/NN_<slug>_intro.html        (jede Einheit)
    courses/<level>/tag_N/NN_<slug>.ipynb             (Uebung, nur Praxis-Einheiten)
    courses/<level>/tag_N/_loesungen/NN_<slug>.ipynb  (Loesung)
    courses/<level>/tag_N/<extras>                    (statische Zusatzdateien)

Laufzeitdateien (sdk_wrapper.py, util.py, ...) kopiert restage_course.sh beim
Verteilen frisch aus academy/, damit Teilnehmer immer den aktuellen Stand haben.

Aufruf:  python3 courses/_generator/build.py
"""
from __future__ import annotations

import base64
import html
import json
import re
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path

GEN_DIR = Path(__file__).resolve().parent
COURSES_DIR = GEN_DIR.parent
SOLVED_DIR = COURSES_DIR.parent
ACADEMY_DIR = SOLVED_DIR.parent
IMG_DIRS = [SOLVED_DIR / "imgs_real", SOLVED_DIR / "imgs"]
STATIC_DIR = GEN_DIR / "static"


# --------------------------------------------------------------------------
# Datenmodell
# --------------------------------------------------------------------------
@dataclass
class Cell:
    kind: str                 # "markdown" | "code"
    source: str               # Markdown bzw. Loesungscode
    exercise: str | None = None  # Uebungscode (None = identisch zur Loesung)


def M(text: str) -> Cell:
    return Cell("markdown", _dedent(text))


def C(solution: str, exercise: str | None = None) -> Cell:
    return Cell("code", _dedent(solution), None if exercise is None else _dedent(exercise))


@dataclass
class Unit:
    nr: str
    slug: str
    titel: str
    dauer: str
    typ: str                          # "Theorie" | "Praxis" | "Theorie + Praxis"
    kurz: str                         # Ein-Satz-Beschreibung fuer Uebersichten
    lernziele: list[str]
    wissen: list[tuple[str, str]]     # (Ueberschrift, HTML) - Theorie
    aufgabe: list[str] = field(default_factory=list)      # HTML-Absaetze/Listen
    sicherheit: list[str] = field(default_factory=list)
    weiter: list[str] = field(default_factory=list)       # Weiterfuehrendes
    notebook: list[Cell] | None = None
    extras: list[str] = field(default_factory=list)       # Dateien aus static/ (relativ)

    @property
    def stem(self) -> str:
        return f"{self.nr}_{self.slug}"


@dataclass
class Day:
    nr: int
    titel: str
    ziel: str
    units: list[Unit]
    lernergebnis: str = ""


@dataclass
class Course:
    key: str          # Ordnername: "einsteiger" | "fortgeschrittene"
    titel: str
    untertitel: str
    days: list[Day]
    runtime_files: list[str]   # werden von restage_course.sh aus academy/ kopiert


# --------------------------------------------------------------------------
# Hilfsfunktionen
# --------------------------------------------------------------------------
def _dedent(text: str) -> str:
    lines = text.strip("\n").splitlines()
    indents = [len(l) - len(l.lstrip()) for l in lines if l.strip()]
    cut = min(indents) if indents else 0
    return "\n".join(l[cut:] for l in lines).rstrip() + "\n"


def _src_lines(text: str) -> list[str]:
    text = text.rstrip("\n")
    lines = text.split("\n")
    return [l + "\n" for l in lines[:-1]] + [lines[-1]]


_img_cache: dict[str, str] = {}


def img(name: str, caption: str = "", width: str = "100%") -> str:
    """Bild als data-URI einbetten (JupyterLab zeigt HTML in einem Sandbox-iframe;
    relative Bildpfade waeren dort nicht ladbar)."""
    if name not in _img_cache:
        for d in IMG_DIRS:
            p = d / name
            if p.is_file():
                mime = "image/png" if p.suffix.lower() == ".png" else "image/jpeg"
                _img_cache[name] = f"data:{mime};base64,{base64.b64encode(p.read_bytes()).decode()}"
                break
        else:
            raise FileNotFoundError(f"Bild nicht gefunden: {name}")
    cap = f"<figcaption>{html.escape(caption)}</figcaption>" if caption else ""
    return f'<figure><img src="{_img_cache[name]}" alt="{html.escape(caption or name)}" style="max-width:{width}">{cap}</figure>'


def code(text: str, lang: str = "python") -> str:
    return f'<pre class="code"><code class="{lang}">{html.escape(_dedent(text).rstrip())}</code></pre>'


def table(header: list[str], rows: list[list[str]]) -> str:
    th = "".join(f"<th>{h}</th>" for h in header)
    trs = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f"<table><thead><tr>{th}</tr></thead><tbody>{trs}</tbody></table>"


def box(text: str, kind: str = "hint", title: str = "") -> str:
    t = f"<strong>{title}</strong> " if title else ""
    return f'<div class="box {kind}">{t}{text}</div>'


def ul(items: list[str]) -> str:
    return "<ul>" + "".join(f"<li>{i}</li>" for i in items) + "</ul>"


# --------------------------------------------------------------------------
# HTML
# --------------------------------------------------------------------------
CSS = """
:root{--ink:#1d2433;--muted:#5b6475;--line:#d9dee7;--bg:#f6f7f9;--accent:#0b6bcb;--accent-soft:#e7f1fc;
--warn:#b45309;--warn-soft:#fff4e5;--danger:#b42318;--danger-soft:#fdecea;--ok:#067647;--ok-soft:#e8f6ee}
*{box-sizing:border-box}
body{margin:0;font:16px/1.6 -apple-system,"Segoe UI",Roboto,"Helvetica Neue",Arial,sans-serif;color:var(--ink);background:var(--bg)}
main{max-width:960px;margin:0 auto;padding:32px 28px 64px;background:#fff;min-height:100vh}
header.top{border-bottom:1px solid var(--line);padding-bottom:18px;margin-bottom:24px}
.crumb{color:var(--muted);font-size:14px;letter-spacing:.02em;text-transform:uppercase}
h1{font-size:30px;line-height:1.25;margin:6px 0 10px}
h2{font-size:21px;margin:34px 0 10px;padding-top:6px;border-top:1px solid var(--line)}
h3{font-size:17px;margin:22px 0 6px}
.meta{display:flex;flex-wrap:wrap;gap:8px;margin-top:6px}
.chip{font-size:13px;background:var(--bg);border:1px solid var(--line);border-radius:999px;padding:2px 10px;color:var(--muted)}
.lead{font-size:18px;color:var(--muted);margin:0}
table{border-collapse:collapse;width:100%;margin:12px 0;font-size:15px}
th,td{border:1px solid var(--line);padding:6px 9px;text-align:left;vertical-align:top}
th{background:var(--bg)}
pre.code{background:#0f1720;color:#e6edf3;padding:12px 14px;border-radius:6px;overflow:auto;font-size:14px;line-height:1.45}
code{font-family:"SFMono-Regular",Consolas,"Liberation Mono",monospace;font-size:.92em}
:not(pre)>code{background:var(--bg);border:1px solid var(--line);border-radius:4px;padding:0 4px}
.box{border-left:4px solid var(--accent);background:var(--accent-soft);padding:10px 14px;border-radius:4px;margin:14px 0}
.box.warn{border-color:var(--warn);background:var(--warn-soft)}
.box.danger{border-color:var(--danger);background:var(--danger-soft)}
.box.ok{border-color:var(--ok);background:var(--ok-soft)}
figure{margin:16px 0;text-align:center}
figure img{border:1px solid var(--line);border-radius:6px}
figcaption{font-size:14px;color:var(--muted);margin-top:4px}
ol.units{padding-left:0;list-style:none;counter-reset:u}
ol.units>li{border:1px solid var(--line);border-radius:8px;padding:12px 14px;margin:10px 0}
ol.units .t{font-weight:600}
.files{font-size:14px;color:var(--muted)}
footer{margin-top:48px;color:var(--muted);font-size:13px;border-top:1px solid var(--line);padding-top:12px}
"""


def page(title: str, crumb: str, body: str, lead: str = "", chips: list[str] | None = None) -> str:
    chip_html = "".join(f'<span class="chip">{html.escape(c)}</span>' for c in (chips or []))
    lead_html = f'<p class="lead">{lead}</p>' if lead else ""
    return f"""<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)}</title>
<style>{CSS}</style>
</head>
<body>
<main>
<header class="top">
<div class="crumb">{html.escape(crumb)}</div>
<h1>{html.escape(title)}</h1>
{lead_html}
<div class="meta">{chip_html}</div>
</header>
{body}
<footer>EF Robotics · G1 Humanoid Academy</footer>
</main>
</body>
</html>
"""


SAFETY_DEFAULT = [
    "Vor jedem Befehl: Umgebung des Roboters frei, eine zweite Person hält die Fernbedienung und kann sofort in <code>damp</code> schalten.",
    "Immer nur <strong>eine</strong> Person steuert den Roboter gleichzeitig – sprecht euch in der Gruppe ab, wer gerade an der Reihe ist.",
    "Zellen nie „blind“ ausführen: erst lesen, dann starten. Bei unerwartetem Verhalten: Fernbedienung → <code>damp</code>.",
]


def unit_intro_html(course: Course, day: Day, u: Unit) -> str:
    parts = []
    parts.append("<h2>Lernziele</h2>" + ul(u.lernziele))
    for heading, body in u.wissen:
        parts.append(f"<h2>{html.escape(heading)}</h2>{body}")
    if u.aufgabe:
        nb = f'<p class="files">Notebook: <code>{u.stem}.ipynb</code></p>' if u.notebook else ""
        parts.append("<h2>Aufgabe</h2>" + nb + "".join(u.aufgabe))
    safety = u.sicherheit if u.sicherheit else (SAFETY_DEFAULT if u.notebook else [])
    if safety:
        parts.append("<h2>Sicherheit</h2>" + box(ul(safety), "danger"))
    if u.weiter:
        parts.append("<h2>Weiterführend</h2>" + ul(u.weiter))
    crumb = f"{course.titel} · Tag {day.nr} · Einheit {u.nr}"
    return page(u.titel, crumb, "\n".join(parts), lead=u.kurz, chips=[u.typ, u.dauer])


def day_overview_html(course: Course, day: Day) -> str:
    items = []
    for u in day.units:
        files = [f"{u.stem}_intro.html"] + ([f"{u.stem}.ipynb"] if u.notebook else [])
        items.append(
            f'<li><div class="t">{u.nr} · {html.escape(u.titel)}</div>'
            f'<div>{u.kurz}</div>'
            f'<div class="files">{u.typ} · {u.dauer} · ' + " · ".join(f"<code>{f}</code>" for f in files) + "</div></li>"
        )
    body = f"<h2>Ziel des Tages</h2><p>{day.ziel}</p><h2>Einheiten</h2><ol class=\"units\">{''.join(items)}</ol>"
    body += "<h2>So arbeitet ihr</h2>" + ul([
        "Öffnet zu jeder Einheit zuerst die <code>…_intro.html</code> (Rechtsklick → <em>Open With → HTML Viewer</em>), dann das Notebook.",
        "Notebooks liegen in eurem Ordner <code>~/academy/tag_%d</code>. Eure Änderungen gehören euch – speichert regelmäßig." % day.nr,
        "Codex und Claude Code stehen im Terminal zur Verfügung (<code>codex</code>, <code>claude</code>). KI-Code ist ein Entwurf: erst lesen, dann ausführen.",
        "Prüft eure Umgebung jederzeit im Terminal mit <code>academy-selftest</code>.",
    ])
    body += "<h2>Sicherheit</h2>" + box(ul(SAFETY_DEFAULT), "danger")
    if day.lernergebnis:
        body += "<h2>Erwartetes Lernergebnis</h2>" + box(day.lernergebnis, "ok")
    return page(f"Tag {day.nr} – {day.titel}", course.titel, body, chips=[f"{len(day.units)} Einheiten"])


def course_overview_html(course: Course) -> str:
    blocks = []
    for d in course.days:
        rows = [[u.nr, html.escape(u.titel), u.typ, u.dauer] for u in d.units]
        blocks.append(f"<h2>Tag {d.nr} – {html.escape(d.titel)}</h2><p>{d.ziel}</p>"
                      + table(["Nr.", "Einheit", "Typ", "Dauer"], rows)
                      + (box(d.lernergebnis, "ok", "Erwartetes Lernergebnis:") if d.lernergebnis else ""))
    body = "".join(blocks)
    body += "<h2>Ordnerstruktur</h2>" + code(
        "~/academy/\n  kursuebersicht.html        <- diese Seite\n"
        + "".join(f"  tag_{d.nr}/                     <- tag{d.nr}_uebersicht.html, Intros, Notebooks\n" for d in course.days),
        "text")
    return page(course.titel, "G1 Humanoid Academy", body, lead=course.untertitel,
                chips=[f"{len(course.days)} Tage", f"{sum(len(d.units) for d in course.days)} Einheiten"])


# --------------------------------------------------------------------------
# Notebooks
# --------------------------------------------------------------------------
NB_META = {
    "kernelspec": {"display_name": "Python 3 (ipykernel)", "language": "python", "name": "python3"},
    "language_info": {"name": "python", "version": "3.10"},
}


def notebook_json(cells: list[Cell], solved: bool, title: str) -> dict:
    out = []
    for c in cells:
        if c.kind == "markdown":
            out.append({"cell_type": "markdown", "metadata": {}, "source": _src_lines(c.source)})
        else:
            src = c.source if (solved or c.exercise is None) else c.exercise
            out.append({"cell_type": "code", "execution_count": None, "metadata": {},
                        "outputs": [], "source": _src_lines(src)})
    if solved and out and out[0]["cell_type"] == "markdown":
        first = "".join(out[0]["source"])
        first = re.sub(r"^(# .*)$", r"\1 (Lösung)", first, count=1, flags=re.M)
        out[0]["source"] = _src_lines(first)
    return {"cells": out, "metadata": NB_META, "nbformat": 4, "nbformat_minor": 5}


def _check_python(cells: list[Cell], where: str) -> None:
    import ast
    for i, c in enumerate(cells):
        if c.kind != "code":
            continue
        for label, src in (("Loesung", c.source), ("Uebung", c.exercise)):
            if src is None:
                continue
            body = "\n".join(l for l in src.splitlines() if not l.lstrip().startswith(("!", "%")))
            try:
                ast.parse(body)
            except SyntaxError as e:
                raise SystemExit(f"Syntaxfehler in {where} Zelle {i} ({label}): {e}")


# --------------------------------------------------------------------------
# Build
# --------------------------------------------------------------------------
def build(course: Course) -> list[Path]:
    root = COURSES_DIR / course.key
    if root.exists():
        shutil.rmtree(root)
    written = []
    root.mkdir(parents=True)
    (root / "kursuebersicht.html").write_text(course_overview_html(course), encoding="utf-8")
    manifest = {"course": course.key, "titel": course.titel, "runtime_files": course.runtime_files, "days": []}
    for day in course.days:
        ddir = root / f"tag_{day.nr}"
        (ddir / "_loesungen").mkdir(parents=True)
        (ddir / f"tag{day.nr}_uebersicht.html").write_text(day_overview_html(course, day), encoding="utf-8")
        dman = {"nr": day.nr, "notebooks": [], "extras": []}
        for u in day.units:
            (ddir / f"{u.stem}_intro.html").write_text(unit_intro_html(course, day, u), encoding="utf-8")
            if u.notebook:
                _check_python(u.notebook, f"{course.key}/tag_{day.nr}/{u.stem}")
                title = u.titel
                for solved, target in ((False, ddir / f"{u.stem}.ipynb"), (True, ddir / "_loesungen" / f"{u.stem}.ipynb")):
                    target.write_text(json.dumps(notebook_json(u.notebook, solved, title), ensure_ascii=False, indent=1) + "\n",
                                      encoding="utf-8")
                dman["notebooks"].append(f"{u.stem}.ipynb")
            for extra in u.extras:
                src = STATIC_DIR / extra
                dst = ddir / Path(extra).name
                if src.is_dir():
                    shutil.copytree(src, dst, dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
                else:
                    shutil.copy2(src, dst)
                if Path(extra).name not in dman["extras"]:
                    dman["extras"].append(Path(extra).name)
        manifest["days"].append(dman)
        written.append(ddir)
    (root / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    return written


def main() -> None:
    sys.path.insert(0, str(GEN_DIR))
    import units_einsteiger
    import units_fortgeschrittene
    for course in (units_einsteiger.COURSE, units_fortgeschrittene.COURSE):
        dirs = build(course)
        n_nb = sum(1 for d in dirs for _ in d.glob("*.ipynb"))
        n_html = sum(1 for d in dirs for _ in d.glob("*.html"))
        print(f"{course.key}: {len(dirs)} Tage, {n_nb} Uebungs-Notebooks (+ Loesungen), {n_html} HTML-Seiten")


if __name__ == "__main__":
    main()
