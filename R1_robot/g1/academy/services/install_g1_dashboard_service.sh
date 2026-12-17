#!/bin/bash
# Install g1_dashboard_v3 as a boot service, plus the RealSense reinit helper.
#
#   sudo bash install_g1_dashboard_service.sh            # install, enable, start
#   sudo bash install_g1_dashboard_service.sh --uninstall
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
USER_NAME=unitree
UNIT=g1-dashboard-v3.service
ENV_FILE=/etc/default/g1-dashboard-v3
HELPER=/usr/local/sbin/g1-reinit-realsense
SUDOERS=/etc/sudoers.d/g1-dashboard-realsense

[ "$(id -u)" -eq 0 ] || { echo "Run with sudo." >&2; exit 1; }

if [ "${1:-}" = "--uninstall" ]; then
    systemctl disable --now "$UNIT" 2>/dev/null || true
    rm -f "/etc/systemd/system/$UNIT" "$HELPER" "$SUDOERS" /etc/systemd/system/real-sense.service.d/10-never-give-up.conf
    systemctl daemon-reload
    echo "Removed $UNIT, $HELPER and $SUDOERS (kept $ENV_FILE)."
    exit 0
fi

chmod 755 "$HERE/run_g1_dashboard_v3.sh"

# Root-owned copy: the sudoers rule must not point at a file the dashboard user can edit.
install -o root -g root -m 755 "$HERE/reinit_realsense.sh" "$HELPER"
tmp=$(mktemp)
echo "$USER_NAME ALL=(root) NOPASSWD: $HELPER" > "$tmp"
visudo -cf "$tmp" >/dev/null
install -o root -g root -m 440 "$tmp" "$SUDOERS"
rm -f "$tmp"

if [ ! -f "$ENV_FILE" ]; then
    cat > "$ENV_FILE" <<ENVEOF
# Environment for $UNIT (read by systemd; KEY=value, no "export").
# Without a password a random one is generated each start: journalctl -u $UNIT | grep login
#G1_DASHBOARD_USER=admin
#G1_DASHBOARD_PASSWORD=change-me
#OPENAI_API_KEY=sk-...
#G1_DASHBOARD_ARGS=--port 8765
ENVEOF
    chmod 600 "$ENV_FILE"
    echo "Created $ENV_FILE: set G1_DASHBOARD_PASSWORD and OPENAI_API_KEY there."
fi

install -o root -g root -m 644 "$HERE/$UNIT" "/etc/systemd/system/$UNIT"

# real-sense.service gives up after 6 failures in 10 min; a camera that drops
# and comes back must not leave the streamer dead until someone logs in.
mkdir -p /etc/systemd/system/real-sense.service.d
cat > /etc/systemd/system/real-sense.service.d/10-never-give-up.conf <<'DROPIN'
[Unit]
StartLimitIntervalSec=0

[Service]
Restart=always
RestartSec=5
DROPIN
systemctl enable real-sense.service
systemctl daemon-reload
systemctl enable "$UNIT"
systemctl restart "$UNIT"
sleep 2
systemctl --no-pager --lines=15 status "$UNIT" || true
echo
echo "Logs: journalctl -u $UNIT -f"
