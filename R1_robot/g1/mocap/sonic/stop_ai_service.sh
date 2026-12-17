#!/usr/bin/env bash
set -euo pipefail

service_name="ai_service"

if ! command -v pkill >/dev/null 2>&1; then
  echo "Error: pkill is required to stop ${service_name}." >&2
  exit 1
fi

if ! pgrep -x "${service_name}" >/dev/null 2>&1; then
  echo "${service_name} is not running."
  exit 0
fi

pkill -TERM -x "${service_name}"
echo "Sent SIGTERM to ${service_name}."
