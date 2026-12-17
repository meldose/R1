#!/usr/bin/env python3
"""Summarize potentially portable source files without importing or running them."""
from collections import Counter
from pathlib import Path


def main():
    workspace = Path(__file__).resolve().parents[2] / "ef_ws"
    if not workspace.is_dir():
        raise SystemExit(f"Source workspace not found: {workspace}")
    suffixes = {".py", ".sh", ".bash", ".cpp", ".cc", ".c", ".h", ".hpp"}
    excluded = {".git", "__pycache__", "build", "install", "log", ".venv", "node_modules"}
    counts = Counter()
    for path in workspace.rglob("*"):
        relative = path.relative_to(workspace)
        if not excluded.intersection(relative.parts) and path.is_file() and path.suffix in suffixes:
            counts[relative.parts[0] if len(relative.parts) > 1 else "(root)"] += 1
    print("Source files by area (counts are not compatibility assessments):")
    for area, count in sorted(counts.items()):
        print(f"{area:20} {count:6}")


if __name__ == "__main__":
    main()
