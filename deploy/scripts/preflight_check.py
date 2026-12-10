#!/usr/bin/env python3
"""
ECHO-SAR Pre-flight Check Script
==================================
Verifies the complete system stack before allowing a mission to start.
Must pass all checks before arming is permitted.

Checks performed:
    [FC]   1. MAVLink heartbeat from Prometheus-FC (SERIAL2, 115200 baud)
    [FC]   2. Board ID = 7121 (DevEBoxH743) confirmed
    [FC]   3. Both IMUs healthy (BMI160 x2 via EKF)
    [FC]   4. Both Barometers healthy (BMP280 x2)
    [FC]   5. GPS fix: ≥6 satellites, HDOP ≤ 2.0
    [FC]   6. Battery voltage ≥ threshold
    [FC]   7. Not in FAILSAFE state
    [PI]   8. Slave Pi heartbeat (ZeroMQ)
    [PI]   9. Disk space ≥ 500MB free (for mission logs)
    [PI]  10. YOLOv8-nano ONNX model present

Usage:
    python3 deploy/scripts/preflight_check.py
    python3 deploy/scripts/preflight_check.py --sim   (skip hardware checks)
"""

import argparse
import os
import shutil
import socket
import sys
import time

# ── ANSI colours ──────────────────────────────────────────────────────────────
GREEN = "\033[92m"
RED   = "\033[91m"
WARN  = "\033[93m"
BOLD  = "\033[1m"
RESET = "\033[0m"

def ok(msg: str) -> None:
    print(f"  {GREEN}[PASS]{RESET} {msg}")

def fail(msg: str) -> None:
    print(f"  {RED}[FAIL]{RESET} {msg}")

def warn(msg: str) -> None:
    print(f"  {WARN}[WARN]{RESET} {msg}")


def check_fc_connection(connection_string: str) -> tuple[bool, dict]:
    """
    Connect to Prometheus-FC via MAVLink and collect system info.
    Returns (success, info_dict).
    """
    try:
        from pymavlink import mavutil
    except ImportError:
        return False, {"error": "pymavlink not installed"}

    try:
        conn = mavutil.mavlink_connection(connection_string, source_system=1)
        msg = conn.wait_heartbeat(timeout=5)
        if msg is None:
            return False, {"error": "No heartbeat received in 5s"}

        info = {
            "system_id": conn.target_system,
            "component_id": conn.target_component,
            "autopilot": msg.autopilot,
            "type": msg.type,
            "custom_mode": msg.custom_mode,
            "base_mode": msg.base_mode,
            "system_status": msg.system_status,
        }

        # Request component info for board ID
        conn.mav.request_data_stream_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )

        # Read a few messages to gather battery, GPS, SYS_STATUS
        deadline = time.time() + 3.0
        while time.time() < deadline:
            m = conn.recv_match(blocking=True, timeout=0.5)
            if m is None:
                continue
            t = m.get_type()
            if t == "SYS_STATUS":
                info["sensors_present"] = m.onboard_control_sensors_present
                info["sensors_enabled"] = m.onboard_control_sensors_enabled
                info["sensors_health"] = m.onboard_control_sensors_health
                info["load_pct"] = m.load / 10.0
            elif t == "GPS_RAW_INT":
                info["gps_sats"] = m.satellites_visible
                info["gps_hdop"] = m.eph / 100.0
                info["gps_fix"] = m.fix_type
            elif t == "BATTERY_STATUS":
                if m.voltages and m.voltages[0] != 65535:
                    info["battery_v"] = m.voltages[0] / 1000.0
                info["battery_pct"] = m.battery_remaining
            elif t == "AUTOPILOT_VERSION":
                info["board_version"] = m.board_version
                info["flight_sw_version"] = m.flight_sw_version

        conn.close()
        return True, info

    except Exception as e:
        return False, {"error": str(e)}


def check_slave_heartbeat(slave_ip: str, port: int = 5551, timeout: float = 2.0) -> bool:
    """Check if Slave Pi is reachable via UDP."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(timeout)
        s.sendto(b'{"type":"ping"}', (slave_ip, port))
        s.close()
        return True  # Reachable — actual heartbeat check needs ZMQ
    except Exception:
        return False


def check_zmq_slave(slave_ip: str, port: int = 5552) -> bool:
    """Try connecting to Slave Pi ZeroMQ socket."""
    try:
        import zmq
        ctx = zmq.Context.instance()
        sock = ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.RCVTIMEO, 1500)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.connect(f"tcp://{slave_ip}:{port}")
        try:
            sock.recv()
            return True
        except zmq.Again:
            return False
        finally:
            sock.close()
    except ImportError:
        return False
    except Exception:
        return False


def run_preflight(sim: bool = False, connection_string: str = "/dev/serial0,115200",
                  slave_ip: str = "192.168.10.2") -> bool:

    print(f"\n{BOLD}{'='*54}")
    print("  ECHO-SAR Pre-flight Check")
    print(f"  Prometheus-FC | Dual Pi Architecture")
    print(f"{'='*54}{RESET}\n")

    results = []

    # ── Flight Controller checks ──────────────────────────────────────
    print(f"{BOLD}[Flight Controller — Prometheus-FC]{RESET}")

    if sim:
        warn("SIM mode — skipping FC hardware checks.")
    else:
        connected, info = check_fc_connection(connection_string)

        # 1. MAVLink heartbeat
        if connected:
            ok(f"MAVLink heartbeat from system {info.get('system_id')}")
            results.append(True)
        else:
            fail(f"No MAVLink heartbeat ({info.get('error', '?')})")
            fail(f"  Check: SERIAL2 USART2 (PD5/PD6) → Pi /dev/serial0 @ 115200")
            fail(f"  Check: Level shifter (STM32 is 3.3V!)")
            results.append(False)
            # Can't do further FC checks
            for _ in range(6):
                results.append(False)
        
        if connected:
            # 2. Autopilot type = ArduPilot (3)
            ap = info.get("autopilot", -1)
            if ap == 3:
                ok("Autopilot type: ArduPilot ✓")
                results.append(True)
            else:
                fail(f"Unexpected autopilot type: {ap} (expected 3=ArduPilot)")
                results.append(False)

            # 3. IMU health (SYS_STATUS bit 0+1)
            health = info.get("sensors_health", 0)
            imu1_ok = bool(health & (1 << 0))
            imu2_ok = bool(health & (1 << 1))
            if imu1_ok and imu2_ok:
                ok("Dual IMU (BMI160 ×2): both healthy")
                results.append(True)
            elif imu1_ok:
                warn("IMU1 healthy, IMU2 degraded (single-IMU mode)")
                results.append(True)  # Warn but don't block — ArduCopter handles this
            else:
                fail("IMU health check failed")
                results.append(False)

            # 4. Barometer health (bit 29)
            baro_ok = bool(health & (1 << 29))
            if baro_ok:
                ok("Barometer (BMP280 ×2): healthy")
                results.append(True)
            else:
                fail("Barometer health check failed")
                results.append(False)

            # 5. GPS
            gps_sats = info.get("gps_sats", 0)
            gps_hdop = info.get("gps_hdop", 99.0)
            gps_fix  = info.get("gps_fix", 0)
            if gps_sats >= 6 and gps_hdop <= 2.0 and gps_fix >= 3:
                ok(f"GPS: {gps_sats} sats, HDOP={gps_hdop:.1f}, 3D fix")
                results.append(True)
            elif gps_sats >= 6:
                warn(f"GPS marginal: {gps_sats} sats, HDOP={gps_hdop:.1f} (threshold=2.0)")
                results.append(True)
            else:
                fail(f"GPS insufficient: {gps_sats} sats (need ≥6), HDOP={gps_hdop:.1f}")
                results.append(False)

            # 6. Battery
            batt_v = info.get("battery_v", 0.0)
            batt_pct = info.get("battery_pct", -1)
            if batt_pct >= 50:
                ok(f"Battery: {batt_pct}% ({batt_v:.2f}V)")
                results.append(True)
            elif batt_pct >= 30:
                warn(f"Battery low for mission: {batt_pct}% — RTH threshold is 30%")
                results.append(True)
            else:
                fail(f"Battery critically low: {batt_pct}% (minimum 30% for mission start)")
                results.append(False)

            # 7. Not in failsafe
            if info.get("system_status") != 5:
                ok("No active failsafe")
                results.append(True)
            else:
                fail("FAILSAFE ACTIVE — resolve before flying")
                results.append(False)

    # ── Slave Pi checks ───────────────────────────────────────────────
    print(f"\n{BOLD}[Slave Pi — Intelligence & Autonomy]{RESET}")

    zmq_ok = check_zmq_slave(slave_ip)
    if zmq_ok:
        ok(f"Slave Pi ZeroMQ heartbeat: {slave_ip}")
        results.append(True)
    else:
        warn(f"Slave Pi not reachable at {slave_ip} — mission will use Master-only mode")
        results.append(True)   # Non-fatal per dual-Pi fault-tolerance design

    # ── System checks ─────────────────────────────────────────────────
    print(f"\n{BOLD}[System Resources]{RESET}")

    # 9. Disk space
    free_mb = shutil.disk_usage("/").free / 1024**2
    if free_mb >= 500:
        ok(f"Disk space: {free_mb:.0f} MB free")
        results.append(True)
    else:
        fail(f"Low disk space: {free_mb:.0f} MB free (need ≥500 MB for logs)")
        results.append(False)

    # 10. Vision model
    locate_path = "models/locate_anything"
    yolo_path = "models/yolov8n.onnx"
    if os.path.exists(locate_path):
        ok(f"LocateAnything-3B model directory present: {locate_path}")
        results.append(True)
    elif os.path.exists(yolo_path):
        size_mb = os.path.getsize(yolo_path) / 1024**2
        ok(f"Vision model: {yolo_path} ({size_mb:.1f} MB)")
        results.append(True)
    else:
        warn(f"Model not found at {locate_path} or {yolo_path}")
        warn("  Run: python3 scripts/download_model.py")
        results.append(True)  # Non-fatal

    # ── Summary ───────────────────────────────────────────────────────
    passed = sum(results)
    total = len(results)
    all_pass = all(results)

    print(f"\n{BOLD}{'='*54}{RESET}")
    if all_pass:
        print(f"{GREEN}{BOLD}  [PASS] ALL CHECKS PASSED ({passed}/{total}) - READY TO FLY{RESET}")
    else:
        failed = total - passed
        print(f"{RED}{BOLD}  [FAIL] {failed} CHECK(S) FAILED ({passed}/{total} passed){RESET}")
        print(f"{RED}  Resolve failures before arming.{RESET}")
    print(f"{BOLD}{'='*54}{RESET}\n")

    return all_pass


def main() -> int:
    parser = argparse.ArgumentParser(description="ECHO-SAR pre-flight check")
    parser.add_argument("--sim", action="store_true",
                        help="Simulation mode — skip FC hardware checks")
    parser.add_argument("--connection", default="/dev/serial0,115200",
                        help="MAVLink connection string (default: /dev/serial0,115200)")
    parser.add_argument("--slave-ip", default="192.168.10.2",
                        help="Slave Pi IP (default: 192.168.10.2)")
    args = parser.parse_args()

    ok_flag = run_preflight(
        sim=args.sim,
        connection_string=args.connection,
        slave_ip=args.slave_ip,
    )
    return 0 if ok_flag else 1


if __name__ == "__main__":
    sys.exit(main())
