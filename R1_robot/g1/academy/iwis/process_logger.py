"""Structured skill log, statistics and export.

Simulation and physical records never mix: they go to iwis_logs/simulation/ and
iwis_logs/physical/ respectively, and every record carries ``domain``.  Statistics are
computed per domain from that domain's log only.
"""
from __future__ import annotations

import csv
import io
import json
import threading
import time
from pathlib import Path
from typing import Any

from .config import LOG_DIR

DOMAINS = ("simulation", "physical")
CSV_FIELDS = ("t_start", "t_end", "duration_s", "domain", "session", "skill", "parent", "outcome", "verified", "mode",
              "requester", "input_slot", "output_slot", "hand", "machine_result", "calibration_revision", "message",
              "error", "params", "preconditions", "commanded", "observed", "verification")


class ProcessLogger:
    def __init__(self, root: Path | None = None) -> None:
        self.root = Path(root) if root else LOG_DIR
        self.lock = threading.Lock()
        self.session = time.strftime("%Y%m%d-%H%M%S")
        self.recent: list[dict[str, Any]] = []

    def path(self, domain: str) -> Path:
        if domain not in DOMAINS:
            raise ValueError(f"domain must be one of {DOMAINS}")
        return self.root / domain / "skills.jsonl"

    def write(self, record: dict[str, Any]) -> None:
        domain = record.get("domain")
        path = self.path(domain)
        record = {**record, "session": self.session}
        line = json.dumps(record, ensure_ascii=False, default=str)
        with self.lock:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", encoding="utf-8") as fh:
                fh.write(line + "\n")
            self.recent.append(record)
            del self.recent[:-200]

    def read(self, domain: str, session_only: bool = False, limit: int | None = None) -> list[dict[str, Any]]:
        path = self.path(domain)
        if not path.exists():
            return []
        out = []
        with self.lock:
            with path.open(encoding="utf-8") as fh:
                for line in fh:
                    try:
                        record = json.loads(line)
                    except ValueError:
                        continue
                    if session_only and record.get("session") != self.session:
                        continue
                    out.append(record)
        return out[-limit:] if limit else out

    def stats(self, domain: str, session_only: bool = False) -> dict[str, Any]:
        rows = self.read(domain, session_only)
        by = lambda name, outcome=None: [r for r in rows if r.get("skill") == name and (outcome is None or r.get("outcome") == outcome)]  # noqa: E731
        cycles = by("iwis_run_cycle")
        ok_cycles = [r for r in cycles if r.get("outcome") == "success"]
        waits = [r for r in by("iwis_wait_for_test_completion") if r.get("outcome") == "success"]
        avg = lambda xs: round(sum(xs) / len(xs), 2) if xs else None  # noqa: E731
        machine_times = [float(r.get("observed", {}).get("machine_cycle_s")) for r in waits
                         if isinstance(r.get("observed"), dict) and r["observed"].get("machine_cycle_s") is not None]
        cycle_times = [float(r["duration_s"]) for r in ok_cycles if r.get("duration_s") is not None]
        handling = [float(r.get("observed", {}).get("handling_s")) for r in ok_cycles
                    if isinstance(r.get("observed"), dict) and r["observed"].get("handling_s") is not None]
        results = [r.get("machine_result") for r in waits]
        top = [r for r in rows if not r.get("parent")]
        return {
            "domain": domain, "session_only": session_only, "records": len(rows),
            "cycles_completed": len(ok_cycles), "cycles_failed": len(cycles) - len(ok_cycles),
            "grasps_ok": len(by("iwis_pick_connector", "success")) + len(by("iwis_remove_connector", "success")),
            "grasps_failed": len(by("iwis_pick_connector", "failed")) + len(by("iwis_remove_connector", "failed")),
            "insertions_ok": len(by("iwis_insert_connector", "success")),
            "insertions_failed": len(by("iwis_insert_connector", "failed")),
            "accepted": results.count("OK"), "rejected": results.count("NIO"),
            "interruptions": len([r for r in top if r.get("outcome") in ("cancelled", "timeout")]),
            "failed_operations": len([r for r in rows if r.get("outcome") in ("failed", "error", "timeout")]),
            "manual_interventions": len([r for r in rows if r.get("skill") == "operator"]),
            "avg_cycle_s": avg(cycle_times), "avg_handling_s": avg(handling), "avg_machine_s": avg(machine_times),
            "success_rate": round(len(ok_cycles) / len(cycles), 3) if cycles else None,
        }

    def export(self, domain: str, fmt: str, session_only: bool = False) -> str:
        rows = self.read(domain, session_only)
        if fmt == "json":
            return json.dumps({"domain": domain, "exported": time.strftime("%Y-%m-%d %H:%M:%S"),
                               "stats": self.stats(domain, session_only), "records": rows}, indent=2, ensure_ascii=False, default=str)
        if fmt != "csv":
            raise ValueError("format must be json or csv")
        buf = io.StringIO()
        writer = csv.DictWriter(buf, fieldnames=list(CSV_FIELDS), extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            flat = dict(row)
            for key in ("params", "preconditions", "commanded", "observed", "verification"):
                if key in flat and not isinstance(flat[key], str):
                    flat[key] = json.dumps(flat[key], ensure_ascii=False, default=str)
            writer.writerow(flat)
        return buf.getvalue()
