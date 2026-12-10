#!/bin/bash
# =============================================================================
# ECHO-SAR Master Pi Setup Script
# =============================================================================
# Run ONCE on a fresh Raspberry Pi 4 (Ubuntu 22.04 LTS / Raspberry Pi OS Bookworm)
# to configure it as the ECHO-SAR Master Pi.
#
# Usage:
#   sudo chmod +x setup_master.sh
#   sudo ./setup_master.sh
#
# What this script does:
#   1. Sets static IP on eth0 (192.168.10.1)
#   2. Installs system packages (Python 3.11, pip, serial tools)
#   3. Creates Python virtual environment
#   4. Installs ECHO-SAR Flight dependencies
#   5. Configures UART for Pixhawk MAVLink
#   6. Installs and enables systemd service
#   7. Configures log rotation
# =============================================================================

set -euo pipefail

ECHO_SAR_HOME="/home/pi/echo-sar"
LOG_DIR="/var/log/echo-sar"
VENV="$ECHO_SAR_HOME/.venv"
SERVICE_FILE="echo-sar-master.service"

echo "=============================================="
echo " ECHO-SAR Master Pi Setup"
echo "=============================================="

# ── 1. Static IP on Gigabit Ethernet ─────────────────────────────────
echo "[1/7] Configuring static IP 192.168.10.1 on eth0..."
cat > /etc/netplan/60-echo-sar-master.yaml << 'EOF'
network:
  version: 2
  ethernets:
    eth0:
      addresses:
        - 192.168.10.1/24
      nameservers:
        addresses: [8.8.8.8, 1.1.1.1]
EOF
netplan apply || true

# ── 2. System packages ────────────────────────────────────────────────
echo "[2/7] Installing system packages..."
apt-get update -qq
apt-get install -y --no-install-recommends \
    python3.11 python3.11-venv python3-pip \
    git build-essential \
    minicom screen \
    raspi-config \
    i2c-tools \
    python3-serial

# ── 3. UART for Pixhawk ───────────────────────────────────────────────
echo "[3/7] Configuring UART (disabling serial console, enabling hardware UART)..."
# Disable serial console on /dev/ttyAMA0 so it's free for Pixhawk MAVLink
if command -v raspi-config &>/dev/null; then
    raspi-config nonint do_serial 2  # Disable login shell, keep hardware enabled
fi
# Add required overlays to /boot/firmware/config.txt
if ! grep -q "dtoverlay=uart0" /boot/firmware/config.txt 2>/dev/null; then
    echo "dtoverlay=uart0" >> /boot/firmware/config.txt
fi
# Set /dev/serial0 symlink (usually points to ttyAMA0 on Pi 4 without BT)
echo "UART configured. /dev/serial0 → Pixhawk MAVLink at 921600 baud."

# ── 4. Python venv ────────────────────────────────────────────────────
echo "[4/7] Creating Python virtual environment at $VENV..."
mkdir -p "$ECHO_SAR_HOME"
python3.11 -m venv "$VENV"
"$VENV/bin/pip" install --upgrade pip setuptools wheel

# ── 5. Install ECHO-SAR Flight ───────────────────────────────────────
echo "[5/7] Installing echo-sar-flight dependencies..."
"$VENV/bin/pip" install -r "$ECHO_SAR_HOME/echo-sar-flight/requirements.txt"
"$VENV/bin/pip" install -e "$ECHO_SAR_HOME/echo-sar-flight" || \
    echo "  (editable install skipped — install manually after ROS 2 colcon build)"

# ── 6. Systemd service ───────────────────────────────────────────────
echo "[6/7] Installing systemd service..."
mkdir -p "$LOG_DIR"
chown pi:pi "$LOG_DIR"
cp "$ECHO_SAR_HOME/echo-sar-flight/deploy/systemd/$SERVICE_FILE" \
   /etc/systemd/system/
systemctl daemon-reload
systemctl enable "$SERVICE_FILE"
echo "  Systemd service enabled. Start with: sudo systemctl start echo-sar-master"

# ── 7. Log rotation ──────────────────────────────────────────────────
echo "[7/7] Configuring log rotation..."
cat > /etc/logrotate.d/echo-sar << 'EOF'
/var/log/echo-sar/*.log {
    daily
    rotate 7
    compress
    missingok
    notifempty
    create 0640 pi pi
}
EOF

echo ""
echo "=============================================="
echo " Master Pi setup COMPLETE."
echo " Reboot required for UART changes."
echo " After reboot: sudo systemctl start echo-sar-master"
echo "=============================================="
