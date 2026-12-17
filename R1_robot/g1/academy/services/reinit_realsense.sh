#!/bin/bash
# Reinitialize the RealSense camera and its streamer (real-sense.service).
#
#   1. stop real-sense.service so nothing holds the camera
#   2. re-authorize every Intel RealSense USB device (vendor 8086), which makes
#      the kernel drop and re-enumerate it, like unplugging the cable
#   3. start the service again (real_sense.py runs with --reset, a firmware reset)
#
# Runs as root.  install_g1_dashboard_service.sh copies it to
# /usr/local/sbin/g1-reinit-realsense and lets the dashboard user run it via sudo -n.
set -u
SERVICE=real-sense.service

if [ "$(id -u)" -ne 0 ]; then
    echo "Run as root (sudo $0)." >&2
    exit 1
fi

echo "Stopping $SERVICE ..."
systemctl stop "$SERVICE"
systemctl reset-failed "$SERVICE" 2>/dev/null || true

found=0
for dev in /sys/bus/usb/devices/*; do
    [ -f "$dev/idVendor" ] && [ -f "$dev/authorized" ] || continue
    [ "$(cat "$dev/idVendor")" = "8086" ] || continue
    product=$(cat "$dev/product" 2>/dev/null || echo "?")
    echo "USB re-enumerate $(basename "$dev"): $product"
    echo 0 > "$dev/authorized"; sleep 1; echo 1 > "$dev/authorized"
    found=1
done
[ "$found" -eq 1 ] || echo "No RealSense USB device found (is the cable plugged in?); starting the service anyway."
sleep 3

echo "Starting $SERVICE ..."
systemctl start "$SERVICE"
for _ in $(seq 1 20); do
    systemctl is-active --quiet "$SERVICE" && break
    sleep 1
done
sleep 3  # let it fail fast if the camera does not open
state=$(systemctl is-active "$SERVICE")
echo "$SERVICE: $state"
journalctl -u "$SERVICE" -n 12 --no-pager -o cat 2>/dev/null
[ "$state" = "active" ]
