#!/bin/bash
# ECHO-SAR GCS Setup Script
# ==========================
# Run on the GCS laptop (or a 3rd Pi) to install the dashboard.
# Modelled on Cerberus-GCS: Python daemon + Node-RED Dashboard 2.0

set -euo pipefail

echo "=================================="
echo " ECHO-SAR GCS Setup"
echo "=================================="

# ── 1. Install Node.js and Node-RED ──────────────────────────────────
echo "[1/4] Installing Node.js and Node-RED..."
if ! command -v node &>/dev/null; then
    curl -fsSL https://deb.nodesource.com/setup_20.x | sudo -E bash -
    sudo apt-get install -y nodejs
fi
if ! command -v node-red &>/dev/null; then
    sudo npm install -g --unsafe-perm node-red
fi
echo "  Node.js: $(node --version)"
echo "  Node-RED: $(node-red --version 2>/dev/null || echo 'installed')"

# ── 2. Install Node-RED plugins ───────────────────────────────────────
echo "[2/4] Installing Node-RED Dashboard 2.0 and Worldmap..."
cd ~/.node-red
npm install @flowfuse/node-red-dashboard node-red-contrib-web-worldmap
echo "  Plugins installed."

# ── 3. Import ECHO-SAR flows ─────────────────────────────────────────
echo "[3/4] Importing ECHO-SAR Node-RED flows..."
FLOWS_SRC="$(dirname "$0")/../gcs/node-red/flows.json"
FLOWS_DEST="$HOME/.node-red/flows.json"

if [ -f "$FLOWS_DEST" ]; then
    cp "$FLOWS_DEST" "$FLOWS_DEST.backup"
    echo "  Backed up existing flows to flows.json.backup"
fi
cp "$FLOWS_SRC" "$FLOWS_DEST"
echo "  Flows imported."

# ── 4. Install Python GCS bridge dependencies ────────────────────────
echo "[4/4] Installing GCS bridge Python dependencies..."
pip3 install pyzmq --user
echo "  Python deps installed."

echo ""
echo "=================================="
echo " GCS Setup COMPLETE"
echo ""
echo " Start the GCS:"
echo "   1. node-red                              (start dashboard)"
echo "   2. python3 gcs/gcs_bridge.py             (start telemetry bridge)"
echo ""
echo " Open dashboard: http://localhost:1880/ui"
echo " Open worldmap:  http://localhost:1880/worldmap"
echo "=================================="
