"""
ECHO-SAR GCS Bridge Daemon
============================
Lightweight Python gateway modelled on Cerberus-GCS.

Architecture (mirrors Cerberus design):
    [Master Pi MAVLink] ←→ [This daemon] ←→ UDP → [Node-RED Dashboard]

Runs on the GCS laptop (or a 3rd Pi) at 10 Hz telemetry loop.
No heavy dependencies — stdlib socket + pymavlink only.

UDP message format (JSON, same as Cerberus):
    Outbound (to Node-RED, port 5005):
        {"type": "telemetry", "lat": ..., "lon": ..., "alt": ...,
         "battery_pct": ..., "battery_v": ..., "mode": ...,
         "armed": ..., "sats": ..., "hdop": ...,
         "roll": ..., "pitch": ..., "yaw": ...,
         "vspeed": ..., "airspeed": ...,
         "survivors": [...], "hazards": [...],
         "mission_state": ..., "coverage_pct": ...,
         "ts": <unix timestamp>}

    Inbound (from Node-RED, port 5006):
        {"cmd": "start_mission", "lat": ..., "lon": ..., "radius": 200}
        {"cmd": "stop_mission"}
        {"cmd": "rtl"}
        {"cmd": "arm"}
        {"cmd": "disarm"}

Usage:
    python3 gcs/gcs_bridge.py --master-ip 192.168.10.1 --node-red-port 5005
"""

from __future__ import annotations

import json
import logging
import socket
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Optional

logger = logging.getLogger(__name__)
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)

# ── Config ────────────────────────────────────────────────────────────────────
TELEMETRY_HZ = 10       # Matches Cerberus 10Hz telemetry rate
COMMAND_POLL_HZ = 20    # Inbound command polling rate
MAVLink_BAUD = 921600   # Pixhawk connection


@dataclass
class BridgeConfig:
    master_ip: str = "192.168.10.1"
    master_zmq_port: int = 5551         # ZeroMQ telemetry from Master Pi
    node_red_host: str = "localhost"
    node_red_rx_port: int = 5005        # Outbound → Node-RED
    node_red_tx_port: int = 5006        # Inbound ← Node-RED commands
    bind_host: str = "0.0.0.0"


@dataclass
class TelemetrySnapshot:
    """Latest state assembled from ZeroMQ telemetry frames."""
    ts: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0
    rel_alt_m: float = 0.0
    battery_pct: float = 0.0
    battery_v: float = 0.0
    battery_a: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    vspeed_ms: float = 0.0
    airspeed_ms: float = 0.0
    groundspeed_ms: float = 0.0
    gps_sats: int = 0
    gps_hdop: float = 99.9
    armed: bool = False
    mode: str = "UNKNOWN"
    mission_state: str = "IDLE"
    coverage_pct: float = 0.0
    survivors: list = field(default_factory=list)
    hazards: list = field(default_factory=list)
    failsafe: bool = False
    estimator_ok: bool = False


class GCSBridgeDaemon:
    """
    Lightweight GCS bridge daemon.

    Polls ZeroMQ telemetry from Master Pi at 10Hz.
    Forwards to Node-RED dashboard via UDP JSON.
    Receives commands from Node-RED and forwards to Master Pi.
    """

    def __init__(self, config: Optional[BridgeConfig] = None) -> None:
        self._config = config or BridgeConfig()
        self._state = TelemetrySnapshot()
        self._running = False
        self._lock = threading.Lock()

        # UDP sockets
        self._tx_sock: Optional[socket.socket] = None   # → Node-RED
        self._rx_sock: Optional[socket.socket] = None   # ← Node-RED
        self._zmq_sub = None                             # ← Master Pi telemetry

        # Command forwarding socket → Master Pi
        self._cmd_sock: Optional[socket.socket] = None

    def start(self) -> None:
        self._setup_sockets()
        self._running = True

        threads = [
            threading.Thread(target=self._telemetry_loop, daemon=True, name="telemetry"),
            threading.Thread(target=self._zmq_receive_loop, daemon=True, name="zmq-rx"),
            threading.Thread(target=self._command_receive_loop, daemon=True, name="cmd-rx"),
        ]
        for t in threads:
            t.start()

        logger.info(
            "GCS Bridge started. Telemetry → %s:%d | Commands ← :%d",
            self._config.node_red_host,
            self._config.node_red_rx_port,
            self._config.node_red_tx_port,
        )

    def stop(self) -> None:
        self._running = False

    # ------------------------------------------------------------------
    # Socket setup
    # ------------------------------------------------------------------

    def _setup_sockets(self) -> None:
        cfg = self._config

        # UDP send socket (to Node-RED)
        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # UDP receive socket (from Node-RED commands)
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind((cfg.bind_host, cfg.node_red_tx_port))
        self._rx_sock.settimeout(1.0)

        # UDP command socket (to Master Pi)
        self._cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # ZeroMQ subscriber for Master Pi telemetry
        try:
            import zmq
            ctx = zmq.Context.instance()
            self._zmq_sub = ctx.socket(zmq.SUB)
            self._zmq_sub.connect(f"tcp://{cfg.master_ip}:{cfg.master_zmq_port}")
            self._zmq_sub.setsockopt(zmq.SUBSCRIBE, b"")
            self._zmq_sub.setsockopt(zmq.RCVTIMEO, 100)  # 100ms timeout
            logger.info("ZeroMQ subscriber connected to %s:%d", cfg.master_ip, cfg.master_zmq_port)
        except ImportError:
            logger.warning("pyzmq not installed — telemetry receive disabled.")

    # ------------------------------------------------------------------
    # Telemetry loop (10Hz → Node-RED UDP)
    # ------------------------------------------------------------------

    def _telemetry_loop(self) -> None:
        interval = 1.0 / TELEMETRY_HZ
        while self._running:
            t0 = time.perf_counter()
            self._send_telemetry()
            elapsed = time.perf_counter() - t0
            sleep = max(0.0, interval - elapsed)
            time.sleep(sleep)

    def _send_telemetry(self) -> None:
        """Serialize state snapshot to JSON and UDP-send to Node-RED."""
        with self._lock:
            snapshot = asdict(self._state)
        snapshot["ts"] = time.time()
        snapshot["type"] = "telemetry"

        payload = json.dumps(snapshot).encode()
        try:
            self._tx_sock.sendto(
                payload,
                (self._config.node_red_host, self._config.node_red_rx_port),
            )
        except Exception as exc:
            logger.debug("UDP send error: %s", exc)

    # ------------------------------------------------------------------
    # ZeroMQ receive loop (Master Pi → this daemon)
    # ------------------------------------------------------------------

    def _zmq_receive_loop(self) -> None:
        if self._zmq_sub is None:
            return
        while self._running:
            try:
                raw = self._zmq_sub.recv()
                msg = json.loads(raw.decode())
                self._update_state(msg)
            except Exception:
                pass  # Timeout or decode error — ignore

    def _update_state(self, msg: dict) -> None:
        """Update local telemetry snapshot from a ZeroMQ message."""
        with self._lock:
            s = self._state
            s.ts = msg.get("ts", time.time())
            s.lat = msg.get("lat", s.lat)
            s.lon = msg.get("lon", s.lon)
            s.alt_m = msg.get("alt_m", s.alt_m)
            s.rel_alt_m = msg.get("rel_alt_m", s.rel_alt_m)
            s.battery_pct = msg.get("battery_pct", s.battery_pct)
            s.battery_v = msg.get("battery_v", s.battery_v)
            s.battery_a = msg.get("battery_a", s.battery_a)
            s.roll_deg = msg.get("roll_deg", s.roll_deg)
            s.pitch_deg = msg.get("pitch_deg", s.pitch_deg)
            s.yaw_deg = msg.get("yaw_deg", s.yaw_deg)
            s.vspeed_ms = msg.get("vspeed_ms", s.vspeed_ms)
            s.groundspeed_ms = msg.get("groundspeed_ms", s.groundspeed_ms)
            s.gps_sats = msg.get("gps_sats", s.gps_sats)
            s.gps_hdop = msg.get("gps_hdop", s.gps_hdop)
            s.armed = msg.get("armed", s.armed)
            s.mode = msg.get("mode", s.mode)
            s.mission_state = msg.get("mission_state", s.mission_state)
            s.coverage_pct = msg.get("coverage_pct", s.coverage_pct)
            s.failsafe = msg.get("failsafe", s.failsafe)
            s.estimator_ok = msg.get("estimator_ok", s.estimator_ok)
            # Append new survivors/hazards (don't replace — accumulate)
            for det in msg.get("new_survivors", []):
                s.survivors.append(det)
            for haz in msg.get("new_hazards", []):
                s.hazards.append(haz)

    # ------------------------------------------------------------------
    # Command receive loop (Node-RED → this daemon → Master Pi)
    # ------------------------------------------------------------------

    def _command_receive_loop(self) -> None:
        logger.info("Command receiver listening on :%d", self._config.node_red_tx_port)
        while self._running:
            try:
                data, addr = self._rx_sock.recvfrom(4096)
                cmd = json.loads(data.decode())
                logger.info("Command from %s: %s", addr, cmd)
                self._forward_command(cmd)
            except socket.timeout:
                pass
            except json.JSONDecodeError:
                logger.warning("Invalid JSON command received")
            except Exception as exc:
                logger.debug("Command receive error: %s", exc)

    def _forward_command(self, cmd: dict) -> None:
        """Forward operator command from Node-RED to Master Pi UDP command port."""
        cfg = self._config
        payload = json.dumps(cmd).encode()
        try:
            # Master Pi listens for commands on port 5550
            self._cmd_sock.sendto(payload, (cfg.master_ip, 5550))
            logger.info("Forwarded command to Master Pi: %s", cmd.get("cmd"))
        except Exception as exc:
            logger.error("Failed to forward command: %s", exc)


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    import argparse
    parser = argparse.ArgumentParser(description="ECHO-SAR GCS Bridge Daemon")
    parser.add_argument("--master-ip", default="192.168.10.1")
    parser.add_argument("--node-red-host", default="localhost")
    parser.add_argument("--rx-port", type=int, default=5005,
                        help="UDP port to send telemetry to Node-RED (default: 5005)")
    parser.add_argument("--tx-port", type=int, default=5006,
                        help="UDP port to receive commands from Node-RED (default: 5006)")
    args = parser.parse_args()

    config = BridgeConfig(
        master_ip=args.master_ip,
        node_red_host=args.node_red_host,
        node_red_rx_port=args.rx_port,
        node_red_tx_port=args.tx_port,
    )
    daemon = GCSBridgeDaemon(config)
    daemon.start()

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        logger.info("Shutting down GCS bridge.")
        daemon.stop()


if __name__ == "__main__":
    main()
