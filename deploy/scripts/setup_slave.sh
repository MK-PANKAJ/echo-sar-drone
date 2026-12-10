#!/bin/bash
# =============================================================================
# ECHO-SAR Slave Pi Setup Script
# =============================================================================
# Run ONCE on a fresh Raspberry Pi 4 to configure it as the ECHO-SAR Slave Pi.
#
# Usage:
#   sudo chmod +x setup_slave.sh
#   sudo ./setup_slave.sh
#
# What this script does:
#   1. Sets static IP on eth0 (192.168.10.2)
#   2. Installs system packages (Python 3.11, OpenCV, I2C, SPI)
#   3. Enables I2C (MLX90640) and SPI (PMW3901)
#   4. Creates Python virtual environment
#   5. Installs ECHO-SAR Intelligence + Autonomy dependencies
#   6. Configures camera (CSI) and USB devices
#   7. Installs and enables systemd service
# =============================================================================

set -euo pipefail

ECHO_SAR_HOME="/home/pi/echo-sar"
LOG_DIR="/var/log/echo-sar"
VENV="$ECHO_SAR_HOME/.venv"
SERVICE_FILE="echo-sar-slave.service"

echo "=============================================="
echo " ECHO-SAR Slave Pi Setup"
echo "=============================================="

# ── 1. Static IP ──────────────────────────────────────────────────────
echo "[1/7] Configuring static IP 192.168.10.2 on eth0..."
cat > /etc/netplan/60-echo-sar-slave.yaml << 'EOF'
network:
  version: 2
  ethernets:
    eth0:
      addresses:
        - 192.168.10.2/24
      nameservers:
        addresses: [8.8.8.8, 1.1.1.1]
EOF
netplan apply || true

# ── 2. System packages ────────────────────────────────────────────────
echo "[2/7] Installing system packages (this takes a while)..."
apt-get update -qq
apt-get install -y --no-install-recommends \
    python3.11 python3.11-venv python3-pip \
    git build-essential cmake pkg-config \
    libopenblas-dev liblapack-dev \
    python3-opencv \
    python3-serial \
    i2c-tools python3-smbus \
    raspi-config \
    libcamera-apps-lite \
    v4l-utils \
    libatlas-base-dev

# ── 3. Enable I2C and SPI ────────────────────────────────────────────
echo "[3/7] Enabling I2C (MLX90640) and SPI (PMW3901)..."
if command -v raspi-config &>/dev/null; then
    raspi-config nonint do_i2c 0    # Enable I2C
    raspi-config nonint do_spi 0    # Enable SPI
fi
# Increase I2C speed for MLX90640 (requires 400kHz)
if ! grep -q "dtparam=i2c_arm_baudrate=400000" /boot/firmware/config.txt 2>/dev/null; then
    echo "dtparam=i2c_arm_baudrate=400000" >> /boot/firmware/config.txt
fi
# Enable camera
if ! grep -q "camera_auto_detect=1" /boot/firmware/config.txt 2>/dev/null; then
    echo "camera_auto_detect=1" >> /boot/firmware/config.txt
fi
# Add user to required groups
usermod -a -G i2c,spi,video,dialout pi

# ── 4. Python venv ────────────────────────────────────────────────────
echo "[4/7] Creating Python virtual environment..."
mkdir -p "$ECHO_SAR_HOME"
python3.11 -m venv "$VENV" --system-site-packages  # Include system opencv
"$VENV/bin/pip" install --upgrade pip setuptools wheel

# ── 5. Install dependencies ───────────────────────────────────────────
echo "[5/7] Installing Intelligence and Autonomy dependencies..."
"$VENV/bin/pip" install -r "$ECHO_SAR_HOME/echo-sar-intelligence/requirements.txt"
"$VENV/bin/pip" install -r "$ECHO_SAR_HOME/echo-sar-autonomy/requirements.txt"

# Install PMW3901 from GitHub (not on PyPI with correct bindings)
"$VENV/bin/pip" install \
    "git+https://github.com/pimoroni/pmw3901-python.git" || \
    echo "  PMW3901 library install failed — install manually if optical flow needed."

# ── 6. USB device udev rules ─────────────────────────────────────────
echo "[6/7] Installing udev rules for USB sensors..."
cat > /etc/udev/rules.d/99-echo-sar.rules << 'EOF'
# TFmini-S rangefinder (FTDI USB-UART)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="tfmini"
# C4001 Radar (CP2102 USB-UART)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="c4001_radar"
# NEO-M8N GPS (fallback to USB if UART not used)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1546", ATTRS{idProduct}=="01a8", SYMLINK+="neo_m8n_gps"
EOF
udevadm control --reload-rules

# ── 7. Systemd service ───────────────────────────────────────────────
echo "[7/7] Installing systemd service..."
mkdir -p "$LOG_DIR"
chown pi:pi "$LOG_DIR"
cp "$ECHO_SAR_HOME/echo-sar-autonomy/deploy/systemd/$SERVICE_FILE" \
   /etc/systemd/system/ 2>/dev/null || \
cp "$ECHO_SAR_HOME/deploy/systemd/$SERVICE_FILE" /etc/systemd/system/
systemctl daemon-reload
systemctl enable "$SERVICE_FILE"

cat > /etc/logrotate.d/echo-sar-slave << 'EOF'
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
echo " Slave Pi setup COMPLETE."
echo " Reboot required for I2C/SPI/camera changes."
echo " After reboot: sudo systemctl start echo-sar-slave"
echo " Check I2C: i2cdetect -y 1  (should show 0x33 for MLX90640)"
echo "=============================================="
