#!/usr/bin/env bash
set -euo pipefail

# restage_course.sh – verteilt einen Kurs (Einsteiger oder Fortgeschrittene) an
# alle Teilnehmerkonten.  Ein Kurs pro Kohorte:
#
#   * ~/academy jedes Kontos wird durch den gewählten Kurs ersetzt.  Der alte
#     Inhalt wird NICHT gelöscht, sondern nach ~/.academy_archiv/<Zeitstempel>/
#     verschoben (gehört weiterhin dem Teilnehmer).
#   * teilnehmer1..12 erhalten die Übungs-Notebooks, SOLVED_USER (Standard
#     teilnehmer13) die Lösungen.  Intros, Übersichten und Zusatzdateien
#     bekommen alle.
#   * Laufzeitdateien (sdk_wrapper.py, util.py, ...) werden frisch aus academy/
#     kopiert, große Dateien (z. B. yolov8s-world.pt) nur in Tage, deren
#     Notebooks sie verwenden.
#   * Danach wird geprüft, dass kein anderes Konto eine Lösung erhalten hat.
#
# Kursinhalte werden mit courses/_generator/build.py erzeugt (vorher ausführen,
# wenn die Inhalte geändert wurden).
#
# Aufruf:
#   sudo bash restage_course.sh einsteiger
#   sudo bash restage_course.sh fortgeschrittene
#   sudo NUM_USERS=13 SOLVED_USER=teilnehmer13 bash restage_course.sh einsteiger

COURSE="${1:-}"
NUM_USERS="${NUM_USERS:-13}"
USER_PREFIX="${USER_PREFIX:-teilnehmer}"
SOLVED_USER="${SOLVED_USER:-${USER_PREFIX}${NUM_USERS}}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ACADEMY_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
COURSE_DIR="$SCRIPT_DIR/courses/$COURSE"
STAMP="$(date +%Y%m%d_%H%M%S)"

die() { echo "FEHLER: $*" >&2; exit 1; }

[[ "$COURSE" == einsteiger || "$COURSE" == fortgeschrittene ]] || die "Aufruf: sudo bash $0 einsteiger|fortgeschrittene"
[[ "$(id -u)" -eq 0 ]] || die "Als root ausführen: sudo bash $0 $COURSE"
[[ "$NUM_USERS" =~ ^[1-9][0-9]*$ ]] && (( NUM_USERS <= 100 )) || die "NUM_USERS muss 1..100 sein"
[[ "$USER_PREFIX" =~ ^[a-z_][a-z0-9_-]*$ ]] || die "Unsicherer USER_PREFIX"
[[ "$SOLVED_USER" =~ ^[a-z_][a-z0-9_-]*$ ]] || die "Unsicherer SOLVED_USER"
[[ -f "$COURSE_DIR/manifest.json" ]] || die "$COURSE_DIR fehlt – zuerst: python3 $SCRIPT_DIR/courses/_generator/build.py"
command -v rsync >/dev/null || die "rsync fehlt"

# Laufzeitdateien aus dem Manifest lesen und prüfen
mapfile -t RUNTIME < <(python3 -c 'import json,sys; print("\n".join(json.load(open(sys.argv[1]))["runtime_files"]))' "$COURSE_DIR/manifest.json")
for rel in "${RUNTIME[@]}"; do
  [[ -f "$ACADEMY_DIR/$rel" ]] || die "Laufzeitdatei fehlt: $ACADEMY_DIR/$rel"
done
DAYS=()
for d in "$COURSE_DIR"/tag_*/; do DAYS+=("$(basename "$d")"); done
(( ${#DAYS[@]} > 0 )) || die "Keine tag_*-Ordner in $COURSE_DIR"

USERS=()
for ((i = 1; i <= NUM_USERS; i++)); do USERS+=("${USER_PREFIX}${i}"); done
[[ " ${USERS[*]} " == *" $SOLVED_USER "* ]] || USERS+=("$SOLVED_USER")
for u in "${USERS[@]}"; do
  h="$(getent passwd "$u" | cut -d: -f6 || true)"
  [[ -n "$h" && "$h" == /home/* && -d "$h" ]] || die "Konto oder Home fehlt/unsicher: $u ($h)"
done

stage_user() {
  local u="$1" h tmp day rel name solved=0
  h="$(getent passwd "$u" | cut -d: -f6)"
  [[ "$u" == "$SOLVED_USER" ]] && solved=1
  tmp="$(mktemp -d "$h/.academy_neu.XXXXXX")"
  trap 'rm -rf -- "$tmp"' RETURN

  cp -- "$COURSE_DIR/kursuebersicht.html" "$tmp/"
  for day in "${DAYS[@]}"; do
    rsync -a --exclude=_loesungen --exclude=__pycache__ "$COURSE_DIR/$day/" "$tmp/$day/"
    if (( solved )); then
      cp -- "$COURSE_DIR/$day/_loesungen/"*.ipynb "$tmp/$day/"
    fi
    for rel in "${RUNTIME[@]}"; do
      name="$(basename "$rel")"
      # .py immer; andere (große) Dateien nur, wenn ein Notebook des Tages sie nennt
      if [[ "$name" == *.py ]] || grep -qF "$name" "$COURSE_DIR/$day/"*.ipynb 2>/dev/null; then
        cp -- "$ACADEMY_DIR/$rel" "$tmp/$day/$name"
      fi
    done
  done

  chown -R "$u:$u" "$tmp"
  chmod -R u+rwX,go-rwx "$tmp"
  if [[ -e "$h/academy" ]]; then
    install -d -o "$u" -g "$u" -m 0700 "$h/.academy_archiv"
    mv -- "$h/academy" "$h/.academy_archiv/academy_$STAMP"
  fi
  mv -- "$tmp" "$h/academy"
  trap - RETURN
  printf '%-14s %s (%s)\n' "$u" "$COURSE" "$( (( solved )) && echo Lösungen || echo Übungen)"
}

for u in "${USERS[@]}"; do stage_user "$u"; done

# Kontrolle: Lösungs-Notebooks (soweit sie sich von den Übungen unterscheiden)
# dürfen nur beim SOLVED_USER liegen.
solved_hashes="$(comm -23 \
  <(sha256sum "$COURSE_DIR"/tag_*/_loesungen/*.ipynb | awk '{print $1}' | sort -u) \
  <(sha256sum "$COURSE_DIR"/tag_*/*.ipynb | awk '{print $1}' | sort -u))"
leaks=0
for u in "${USERS[@]}"; do
  [[ "$u" == "$SOLVED_USER" ]] && continue
  h="$(getent passwd "$u" | cut -d: -f6)"
  while read -r hash file; do
    grep -qxF "$hash" <<<"$solved_hashes" && { echo "FEHLER: $u hat eine Lösung: $file"; leaks=1; }
  done < <(find "$h/academy" -name '*.ipynb' -exec sha256sum {} + 2>/dev/null)
done
(( leaks == 0 )) || die "Lösungen an falsche Konten verteilt – bitte prüfen."
echo "ok   Kurs '$COURSE' an ${#USERS[@]} Konten verteilt; nur $SOLVED_USER hat Lösungen. Alte Inhalte: ~/.academy_archiv/academy_$STAMP"
