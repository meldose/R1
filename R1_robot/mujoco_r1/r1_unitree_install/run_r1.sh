#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python="${project_dir}/.venv/bin/python"
if [[ ! -x "$python" ]]; then
  echo "Create .venv and install mujoco first; see R1_SIMULATION.md." >&2
  exit 1
fi
exec "$python" "${project_dir}/r1_simulate.py" "$@"
