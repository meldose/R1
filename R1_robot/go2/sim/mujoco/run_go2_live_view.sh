#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cyclonedds_home="${UNITREE_CYCLONEDDS_HOME:-/opt/unitree_robotics}"
export LD_LIBRARY_PATH="${cyclonedds_home}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export CYCLONEDDS_HOME="${cyclonedds_home}"
exec "${project_dir}/.venv/bin/python" "${project_dir}/example/python/go2_live_view.py" "$@"
