#!/bin/bash
# Installs drone_link.py as a boot service on the Raspberry Pi.
#   sudo bash install_drone_link.sh            # connect at boot, scans started from the app
#   sudo bash install_drone_link.sh --auto     # also scan automatically from arming to landing
# Remove:  sudo systemctl disable --now drone-link
set -e
[ "$(id -u)" = 0 ] || { echo "Run with sudo: sudo bash $0"; exit 1; }
USER_NAME="${SUDO_USER:-drone}"
HOME_DIR=$(getent passwd "$USER_NAME" | cut -d: -f6)
DIR="$(cd "$(dirname "$0")" && pwd)"
SCRIPT="$DIR/drone_link.py"
[ -f "$SCRIPT" ] || { echo "drone_link.py not found next to this installer"; exit 1; }
[ -f "$HOME_DIR/.warehouse_link.json" ] || { echo "Run drone_link.py once with --app/--token/--port auto --save first."; exit 1; }
python3 -c 'import serial' 2>/dev/null || apt-get install -y python3-serial
id -nG "$USER_NAME" | grep -qw dialout || { usermod -aG dialout "$USER_NAME"; echo "Added $USER_NAME to dialout (serial access)."; }
cat > /etc/systemd/system/drone-link.service <<UNIT
[Unit]
Description=Warehouse drone link (RFID + telemetry to the Warehouse app)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
Environment=PYTHONUNBUFFERED=1
ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash 2>/dev/null; export ROS_DOMAIN_ID=13; exec /usr/bin/python3 $SCRIPT --service $*'
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable --now drone-link
sleep 4
systemctl --no-pager --lines=8 status drone-link || true
echo
echo "Installed. Logs: journalctl -u drone-link -f    Stop: sudo systemctl stop drone-link"
echo "While the service runs, don't start drone_link.py by hand too (both would use the reader)."
