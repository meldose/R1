#!/bin/bash
# Boot launcher for g1_dashboard_v4.py (used by g1-dashboard-v3.service).
# Sets up the same ROS 2 / CycloneDDS / CUDA environment as an interactive shell.
# Extra dashboard flags: G1_DASHBOARD_ARGS in /etc/default/g1-dashboard-v3.

export CUDA_HOME=/usr/local/cuda-12.6
export PATH="$HOME/.local/bin:$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"

source /opt/ros/humble/setup.bash
[ -f "$HOME/unitree_ros2/setup_humble_eth0.sh" ] && source "$HOME/unitree_ros2/setup_humble_eth0.sh"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export PYTHONUNBUFFERED=1
cd "$(dirname "$(readlink -f "$0")")/.."
# shellcheck disable=SC2086
exec /usr/bin/python3 g1_dashboard_v4.py ${G1_DASHBOARD_ARGS:-}
