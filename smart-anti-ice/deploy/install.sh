#!/bin/sh
# Install the Smart Anti-Ice telemetry hub as a systemd service on Raspberry Pi OS / Debian.
#
#   sudo sh deploy/install.sh
#
# Environment overrides: PREFIX (default /opt/smart-anti-ice), SERVICE_USER (default: $SUDO_USER or pi).
set -eu

PREFIX=${PREFIX:-/opt/smart-anti-ice}
SERVICE_USER=${SERVICE_USER:-${SUDO_USER:-pi}}
HERE=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)

if [ "$(id -u)" -ne 0 ]; then
    echo "Run as root: sudo sh deploy/install.sh" >&2
    exit 1
fi
if ! id "$SERVICE_USER" >/dev/null 2>&1; then
    echo "User '$SERVICE_USER' does not exist; set SERVICE_USER=<user>." >&2
    exit 1
fi

echo "Installing to $PREFIX as user $SERVICE_USER"
install -d -o "$SERVICE_USER" "$PREFIX"
cp -R "$HERE/hub.py" "$HERE/demo" "$HERE/requirements.txt" "$PREFIX/"
chown -R "$SERVICE_USER" "$PREFIX"

if [ ! -x "$PREFIX/.venv/bin/python" ]; then
    python3 -m venv "$PREFIX/.venv"
fi
"$PREFIX/.venv/bin/python" -m pip install --quiet --upgrade pip
"$PREFIX/.venv/bin/python" -m pip install --quiet -r "$PREFIX/requirements.txt"
chown -R "$SERVICE_USER" "$PREFIX"

install -m 644 "$HERE/deploy/99-smart-anti-ice.rules" /etc/udev/rules.d/99-smart-anti-ice.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty || true

sed -e "s|@PREFIX@|$PREFIX|g" -e "s|@USER@|$SERVICE_USER|g" \
    "$HERE/deploy/smart-anti-ice.service" > /etc/systemd/system/smart-anti-ice.service
systemctl daemon-reload
systemctl enable --now smart-anti-ice.service
systemctl --no-pager --full status smart-anti-ice.service || true

echo
echo "Dashboard: http://127.0.0.1:8000/?live (from a laptop: ssh -L 8000:127.0.0.1:8000 $SERVICE_USER@<pi-address>)"
echo "Logs:      journalctl -u smart-anti-ice -f"
