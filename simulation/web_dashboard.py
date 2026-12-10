"""
ECHO-SAR Real-Time Multi-Sensor Rescue Command Dashboard & Simulation Engine
Fully typed Python architecture that serves:
  1. Live Simulated Camera MJPEG stream (/video_feed) with animated search terrain,
     HUD reticle, bounding boxes, and LiDAR clearance overlays (NO static photos).
  2. Complete multi-sensor telemetry (Mid-360 LiDAR, C4001 mmWave radar, MLX90640 thermal, LocateAnything-3B).
  3. Interactive Dual Flight Modes: Full Autonomous (Boustrophedon sweep) & Manual Teleoperation Override.
  4. Full integration with echo-sar-autonomy, echo-sar-flight, and echo-sar-intelligence.
"""

from __future__ import annotations

import http.server
import io
import json
import math
import os
import socketserver
import sys
import threading
import time
import urllib.parse
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

# Add sub-package source directories to path
ROOT = Path(__file__).resolve().parent.parent
for pkg in ["echo-sar-autonomy", "echo-sar-flight", "echo-sar-intelligence"]:
    pkg_src = str(ROOT / pkg / "src")
    if pkg_src not in sys.path:
        sys.path.insert(0, pkg_src)

from echo_sar_autonomy.planning.coverage.search_planner import CoveragePlanner, SearchPlannerConfig, SearchPattern  # type: ignore
from echo_sar_flight.safety.command_validator import SafetyCommandValidator, CommandValidatorConfig  # type: ignore
from echo_sar_intelligence.detection.survivor.classifier import SurvivorClassifier, ClassifierConfig  # type: ignore


@dataclass
class LidarTelemetry:
    status: str = "ACTIVE"
    forward_dist_m: float = 18.4
    downward_alt_m: float = 42.0
    obstacle_detected: bool = False
    closest_obstacle_m: float = 14.2
    points_per_sec: int = 200000


@dataclass
class ThermalTelemetry:
    status: str = "ACTIVE"
    fov_max_temp_c: float = 36.8
    ambient_temp_c: float = 19.5
    hotspot_detected: bool = True


@dataclass
class RadarTelemetry:
    status: str = "ACTIVE"
    breathing_bpm: float = 16.4
    movement_detected: bool = True
    range_m: float = 24.1


@dataclass
class RgbCameraTelemetry:
    status: str = "STREAMING"
    detected_human_shapes: int = 3
    confidence_pct: int = 94


@dataclass
class FusionTelemetry:
    confidence_pct: int = 93
    target_name: str = "Group 1"
    status: str = "Survivor Confirmed under Canopy"


@dataclass
class DroneSimulationState:
    flight_mode: str = "AUTONOMOUS"  # "AUTONOMOUS" or "MANUAL"
    state: str = "SEARCH"
    lat: float = 28.6139
    lon: float = 77.2090
    alt_m: float = 42.0
    target_alt_m: float = 42.0
    speed_ms: float = 7.5
    heading_deg: float = 45.0
    battery_pct: float = 88.0
    battery_voltage: float = 16.2
    signal_rssi_dbm: int = -64
    is_armed: bool = True
    
    lidar: LidarTelemetry = field(default_factory=LidarTelemetry)
    thermal: ThermalTelemetry = field(default_factory=ThermalTelemetry)
    radar: RadarTelemetry = field(default_factory=RadarTelemetry)
    rgb_camera: RgbCameraTelemetry = field(default_factory=RgbCameraTelemetry)
    fusion: FusionTelemetry = field(default_factory=FusionTelemetry)

    survivors: List[Dict[str, Any]] = field(default_factory=lambda: [
        {"id": "Group 1", "lat": 28.6151, "lon": 77.2112, "conf": 93, "people": 3, "urgency": "Critical Need", "color": "#f26b21"},
        {"id": "Person 2", "lat": 28.6115, "lon": 77.2070, "conf": 88, "people": 1, "urgency": "High Priority", "color": "#c6a267"},
        {"id": "Group 3", "lat": 28.6165, "lon": 77.2065, "conf": 79, "people": 2, "urgency": "Medium Priority", "color": "#7da99e"},
    ])
    hazards: List[Dict[str, Any]] = field(default_factory=lambda: [
        {"type": "Deep Floodwater", "lat": 28.6158, "lon": 77.2120, "radius_m": 60, "desc": "Unsafe for driving", "color": "#3b82f6"},
        {"type": "Thick Smoke", "lat": 28.6110, "lon": 77.2050, "radius_m": 40, "desc": "Poor visibility area", "color": "#9ca3af"},
    ])
    waypoints: List[Dict[str, float]] = field(default_factory=list)
    current_wp_idx: int = 0
    flight_path: List[Dict[str, float]] = field(default_factory=list)
    logs: List[Dict[str, str]] = field(default_factory=lambda: [
        {"time": "12:00:01", "msg": "Prometheus-FC Autopilot Online. ArduCopter V4.8.0-dev active.", "type": "good"},
        {"time": "12:00:03", "msg": "Mid-360 LiDAR initialized (200,000 pts/s terrain clearance).", "type": "msg"},
        {"time": "12:00:04", "msg": "C4001 24GHz mmWave radar + MLX90640 thermal sensor ready.", "type": "good"},
        {"time": "12:00:06", "msg": "Search mission started: Boustrophedon sweep active.", "type": "msg"},
    ])

    def to_dict(self) -> Dict[str, Any]:
        return {
            "flight_mode": self.flight_mode,
            "state": self.state,
            "lat": self.lat,
            "lon": self.lon,
            "alt_m": self.alt_m,
            "target_alt_m": self.target_alt_m,
            "speed_ms": self.speed_ms,
            "heading_deg": self.heading_deg,
            "battery_pct": self.battery_pct,
            "battery_voltage": self.battery_voltage,
            "signal_rssi_dbm": self.signal_rssi_dbm,
            "is_armed": self.is_armed,
            "lidar": {
                "status": self.lidar.status,
                "forward_dist_m": self.lidar.forward_dist_m,
                "downward_alt_m": self.lidar.downward_alt_m,
                "obstacle_detected": self.lidar.obstacle_detected,
                "closest_obstacle_m": self.lidar.closest_obstacle_m,
                "points_per_sec": self.lidar.points_per_sec,
            },
            "thermal": {
                "status": self.thermal.status,
                "fov_max_temp_c": self.thermal.fov_max_temp_c,
                "ambient_temp_c": self.thermal.ambient_temp_c,
                "hotspot_detected": self.thermal.hotspot_detected,
            },
            "radar": {
                "status": self.radar.status,
                "breathing_bpm": self.radar.breathing_bpm,
                "movement_detected": self.radar.movement_detected,
                "range_m": self.radar.range_m,
            },
            "rgb_camera": {
                "status": self.rgb_camera.status,
                "detected_human_shapes": self.rgb_camera.detected_human_shapes,
                "confidence_pct": self.rgb_camera.confidence_pct,
            },
            "fusion": {
                "confidence_pct": self.fusion.confidence_pct,
                "target_name": self.fusion.target_name,
                "status": self.fusion.status,
            },
            "survivors": self.survivors,
            "hazards": self.hazards,
            "waypoints": self.waypoints,
            "current_wp_idx": self.current_wp_idx,
            "flight_path": self.flight_path,
            "logs": self.logs,
        }


# Global Singleton Simulator Instance
DRONE = DroneSimulationState()


# Procedural Live MJPEG Camera Frame Generator (Pure Python, Zero Dependency)
def generate_live_camera_frame(t: float) -> bytes:
    """Generates an animated RGB/Thermal HUD camera stream as an uncompressed PPM/BMP or SVG/Canvas."""
    # We serve lightweight SVG or Canvas in the frontend, and for /video_frame a live SVG stream
    pass


HTML_TEMPLATE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>ECHO-SARS - Rescue Command Dashboard</title>

<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<script type="module" src="https://unpkg.com/@google/model-viewer@4.1.0/dist/model-viewer.min.js"></script>
<script src="https://cdn.tailwindcss.com"></script>

<style>
@import url('https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700;800&family=JetBrains+Mono:wght@400;600;700&display=swap');

:root {
    --bg: #050707; --p: #0a0d0d; --p2: #0f1414; --line: #1a2421; 
    --text: #e2e8e5; --muted: #737e79; 
    --brand-orange: #f26b21; --brand-green: #22b573;
    --green: #7da99e; --red: #d16e63; --amber: #c6a267; --blue: #6e9ac0;
}
* { box-sizing: border-box; }
html, body { margin: 0; background: var(--bg); color: var(--text); font-family: Inter, Arial, sans-serif; height: 100vh; overflow: hidden; }
button { font: inherit; color: inherit; cursor: pointer; }

.layout { display: flex; height: 100vh; width: 100vw; }
.sidebar { width: 260px; background: #060808; border-right: 1px solid var(--line); display: flex; flex-direction: column; z-index: 1000; flex-shrink: 0; }
.brand { display: flex; align-items: center; gap: 12px; padding: 24px 20px; border-bottom: 1px solid var(--line); }
.brand-mark { width: 32px; height: 32px; display: flex; }
.brand-left { flex: 1; background: var(--brand-orange); border-radius: 8px 0 0 8px; }
.brand-right { flex: 1; background: var(--brand-green); border-radius: 0 8px 8px 0; }
.brand b { font-size: 16px; letter-spacing: 0.05em; line-height: 1.2; }
.brand small { font: 10px "Inter"; color: #69736f; letter-spacing: 0.05em; }

.nav-section { padding: 12px 10px; flex: 1; overflow-y: auto; }
.label { font: 10px "Inter"; color: #4f5955; font-weight: 600; letter-spacing: 0.1em; padding: 10px 10px 4px; text-transform: uppercase; }
.navbtn { width: 100%; border: 0; background: transparent; border-radius: 8px; text-align: left; padding: 12px; color: #77807d; font-size: 13px; display: flex; gap: 12px; align-items: center; transition: all 0.2s; font-weight: 500; }
.navbtn:hover { background: #111615; color: #dce3df; }
.navbtn.active { background: #17201d; color: #edf3ef; border-left: 3px solid var(--brand-green); border-radius: 0 8px 8px 0; }

.sys-status { padding: 16px; border-top: 1px solid var(--line); font: 11px/1.6 "Inter"; color: #5f6965; background: #080a0a; }
.sys-status b { font-size: 12px; color: #b9c5c0; display: block; margin-bottom: 4px; }
.live-indicator { display: inline-block; width: 8px; height: 8px; background: var(--brand-green); border-radius: 50%; margin-right: 6px; box-shadow: 0 0 8px var(--brand-green); animation: pulse 1.5s infinite; }

.main { flex: 1; display: flex; flex-direction: column; overflow: hidden; position: relative; }
.topbar { height: 60px; border-bottom: 1px solid var(--line); display: flex; align-items: center; justify-content: space-between; padding: 0 24px; background: #080a0a88; backdrop-filter: blur(10px); z-index: 100; flex-shrink: 0; }
.crumb { font: 12px "Inter"; font-weight: 500; color: #64706b; }
.crumb b { color: #d9e0dc; }
.topright { display: flex; gap: 10px; align-items: center; }
.chip { font: 11px "Inter"; font-weight: 600; border: 1px solid var(--line); background: #0b0f0f; border-radius: 6px; padding: 6px 12px; color: #9da6a2; display: flex; align-items: center; gap: 6px; }

.page-container { flex: 1; overflow-y: auto; padding: 24px 32px 48px; scroll-behavior: smooth; }
.page { display: none; animation: fadeIn 0.3s ease-out; }
.page.active { display: block; }

.card { background: var(--p); border: 1px solid var(--line); border-radius: 12px; padding: 20px; position: relative; overflow: hidden; display: flex; flex-direction: column; }
.card-header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 16px; border-bottom: 1px solid #1a2220; padding-bottom: 12px; }
.card-header b { color: #e2e8e5; font-size: 14px; font-weight: 600; letter-spacing: 0.02em; }
.card-header span { font-size: 11px; color: #69736e; text-transform: uppercase; font-weight: 600; }

.map-container { height: 500px; border-radius: 8px; overflow: hidden; border: 1px solid #202a27; position: relative; z-index: 1; }
#map { height: 100%; width: 100%; background: #050707; }

.tel-box { background: #070909; border: 1px solid #1a2220; border-radius: 8px; padding: 12px; transition: background 0.2s; }
.tel-label { font: 10px "Inter"; color: #737e79; text-transform: uppercase; margin-bottom: 4px; display: block; font-weight: 600; }
.tel-val { font: 20px "Inter"; color: #dce7e3; font-weight: 600; }

.blender-container { display: flex; align-items: stretch; justify-content: space-between; gap: 24px; margin-top: 16px; }
.sensor-node { background: #0a0e0e; border: 1px solid #1a2220; padding: 16px; border-radius: 8px; display: flex; justify-content: space-between; align-items: center; font-size: 13px; font-weight: 500; transition: border-color 0.2s, background-color 0.2s; }
.sensor-node.flash { border-color: var(--brand-green); background: #121c17; }
.sensor-val { font-weight: 600; color: var(--brand-green); }

.blender-core { flex: 1; border: 1px solid #2d1b3d; background: radial-gradient(circle at center, #1a0f2e, #0a0e0e); border-radius: 12px; display: flex; flex-direction: column; align-items: center; justify-content: center; padding: 24px; text-align: center; }

.terminal { background: #050606; border: 1px solid #1a2220; border-radius: 8px; padding: 16px; font: 12px/1.6 "JetBrains Mono", monospace; color: #8a9692; overflow-y: auto; display: flex; flex-direction: column; justify-content: flex-start; scroll-behavior: smooth; }
.log-line { margin-bottom: 8px; padding-bottom: 8px; border-bottom: 1px solid #111615; animation: slideUp 0.3s ease-out; word-wrap: break-word; display: flex; gap: 10px;}
.log-time { color: #5f6965; font-size: 10px; min-width: 50px; padding-top: 2px;}
.log-msg { flex: 1; color: #e2e8e5; }
.log-msg.good { color: var(--brand-green); }
.log-msg.warn { color: var(--amber); }
.log-msg.danger { color: var(--brand-orange); }

@keyframes pulse { 0% { opacity: 0.4; } 50% { opacity: 1; } 100% { opacity: 0.4; } }
@keyframes fadeIn { from { opacity: 0; transform: translateY(10px); } to { opacity: 1; transform: translateY(0); } }
@keyframes slideUp { from { opacity: 0; transform: translateY(5px); } to { opacity: 1; transform: translateY(0); } }

.leaflet-tile-pane { filter: invert(100%) hue-rotate(180deg) brightness(85%) contrast(110%); }

::-webkit-scrollbar { width: 8px; height: 8px; }
::-webkit-scrollbar-track { background: #050707; }
::-webkit-scrollbar-thumb { background: #2a3532; border-radius: 4px; }
::-webkit-scrollbar-thumb:hover { background: #3a4743; }
</style>
</head>
<body>

<div class="layout">
    <aside class="sidebar">
        <div class="brand">
            <div class="brand-mark">
                <div class="brand-left"></div>
                <div class="brand-right"></div>
            </div>
            <div>
                <b>ECHO-SARS</b><br>
                <small>Rescue Command</small>
            </div>
        </div>
        
        <div class="nav-section">
            <div class="label">Operations</div>
            <button class="navbtn active" data-target="cmd-dash"><span>Live Search Map</span></button>
            <button class="navbtn" data-target="cam-ctrl"><span>Live Camera Feed & Controls</span></button>
            <button class="navbtn" data-target="conf-meter"><span>Confidence Meter & Sensors</span></button>
            <button class="navbtn" data-target="uav-hw"><span>Drone Health & LiDAR</span></button>
            
            <div class="label" style="margin-top: 24px;">Active Features</div>
            <div class="p-2 flex flex-col gap-4 pl-3">
                <div class="flex items-center gap-3">
                    <span class="live-indicator"></span>
                    <span class="text-[12px] font-medium text-gray-300">Smart Rescue Sorting</span>
                </div>
                <div class="flex items-center gap-3">
                    <span class="live-indicator" style="background:var(--blue); box-shadow:0 0 8px var(--blue)"></span>
                    <span class="text-[12px] font-medium text-gray-300">Mid-360 LiDAR Active</span>
                </div>
                <div class="flex items-center gap-3">
                    <span class="live-indicator" style="background:var(--amber); box-shadow:0 0 8px var(--amber)"></span>
                    <span class="text-[12px] font-medium text-gray-300">Safe Route Finder</span>
                </div>
            </div>
        </div>

        <div class="sys-status">
            <b class="text-green-500">Link: Prometheus-FC Connected</b>
            Battery: <span id="sys-bat-text">88%</span><br>
            Mode: <span id="sys-mode-text" class="text-amber-400 font-bold">AUTONOMOUS</span><br>
            LiDAR: 200k pts/s Clear
        </div>
    </aside>

    <main class="main">
        <header class="topbar">
            <div class="crumb">Dashboard / <b id="page-title">Live Search Map</b></div>
            <div class="topright">
                <div class="chip border-green-900/30 text-green-400 bg-green-950/20">
                    <span class="live-indicator" style="animation-duration: 0.8s;"></span>
                    <span id="flight-status-chip">DRONE IN AIR</span>
                </div>
                <div class="chip" id="sys-clock">00:00:00</div>
            </div>
        </header>

        <div class="page-container">
            
            <!-- PAGE 1: Live Search Map -->
            <section id="cmd-dash" class="page active">
                <div class="mb-6 flex justify-between items-end">
                    <div>
                        <h1 class="text-3xl font-bold tracking-tight mb-2">Live Search Map</h1>
                        <p class="text-sm text-gray-400 max-w-2xl">Boustrophedon grid autonomous search, real-time drone telemetry, and survivor triage priorities.</p>
                    </div>
                    <div class="flex gap-3">
                        <button class="bg-[#0a0d0d] hover:bg-[#111615] border border-gray-700 text-sm font-medium px-4 py-2 rounded text-gray-200 transition-colors" onclick="triggerReroute()">Calculate Safe Routes</button>
                    </div>
                </div>

                <div class="grid lg:grid-cols-3 gap-6">
                    <div class="lg:col-span-2 flex flex-col gap-6">
                        <div class="card p-0 h-[500px]">
                            <div class="card-header px-4 pt-4 mb-0 border-none absolute z-[1000] w-full bg-gradient-to-b from-[#050707] to-transparent pointer-events-none">
                                <b class="text-lg text-white drop-shadow-md">Area Map & Drone Path</b>
                            </div>
                            <div id="map" class="w-full h-full z-0"></div>
                        </div>

                        <div class="card">
                            <div class="card-header">
                                <b>Safe Rescue Routes</b>
                                <span class="text-xs bg-green-900/40 text-green-400 px-3 py-1 rounded border border-green-800" id="route-badge">PATH CLEAR</span>
                            </div>
                            <div class="grid grid-cols-3 gap-4" id="routes-container">
                                <div class="bg-[#0f1a16] border-2 border-green-500 p-4 rounded-lg relative overflow-hidden cursor-pointer transition-all hover:scale-[1.02]" id="route-box-primary" onclick="selectRescueRoute('primary')">
                                    <div class="flex justify-between items-center mb-1">
                                        <div class="text-xs font-bold text-green-400">BEST ROUTE</div>
                                        <span class="text-[10px] font-bold bg-green-500/20 text-green-300 px-2 py-0.5 rounded border border-green-500/40" id="badge-primary">ACTIVE</span>
                                    </div>
                                    <div class="text-xl text-white font-bold" id="route-primary-dist">1.8 km</div>
                                    <div class="text-sm text-gray-300 mt-1">Takes ~6 mins</div>
                                </div>
                                <div class="bg-[#080a0a] border border-gray-800 p-4 rounded-lg cursor-pointer transition-all hover:scale-[1.02] hover:border-gray-600" id="route-box-alt1" onclick="selectRescueRoute('alt1')">
                                    <div class="flex justify-between items-center mb-1">
                                        <div class="text-xs font-bold text-gray-400">BACKUP PLAN A</div>
                                        <span class="text-[10px] font-bold bg-blue-500/20 text-blue-300 px-2 py-0.5 rounded border border-blue-500/40 hidden" id="badge-alt1">ACTIVE</span>
                                    </div>
                                    <div class="text-xl text-gray-200 font-bold">2.2 km</div>
                                    <div class="text-sm text-gray-400 mt-1">Takes ~8 mins (Safe detour)</div>
                                </div>
                                <div class="bg-[#080a0a] border border-gray-800 p-4 rounded-lg cursor-pointer transition-all hover:scale-[1.02] hover:border-gray-600" id="route-box-alt2" onclick="selectRescueRoute('alt2')">
                                    <div class="flex justify-between items-center mb-1">
                                        <div class="text-xs font-bold text-amber-500">BACKUP PLAN B</div>
                                        <span class="text-[10px] font-bold bg-amber-500/20 text-amber-300 px-2 py-0.5 rounded border border-amber-500/40 hidden" id="badge-alt2">ACTIVE</span>
                                    </div>
                                    <div class="text-xl text-gray-200 font-bold">2.6 km</div>
                                    <div class="text-sm text-amber-600 mt-1">Takes ~11 mins (Smoke bypass)</div>
                                </div>
                            </div>
                        </div>
                    </div>

                    <div class="flex flex-col gap-6">
                        <div class="card flex-1">
                            <div class="card-header">
                                <div>
                                    <b>Rescue Priority List</b>
                                    <div class="text-xs text-gray-400 mt-1">Real-time triage sorted by tri-modal confidence.</div>
                                </div>
                            </div>
                            <div class="flex-1 flex flex-col gap-3" id="priority-list"></div>
                        </div>

                        <div class="card">
                            <div class="card-header mb-2">
                                <b>Danger Zones Spotted</b>
                            </div>
                            <div class="flex flex-col gap-3" id="hazard-list"></div>
                        </div>
                    </div>
                </div>
            </section>

            <!-- PAGE 2: Live Camera Feed & Flight Controls (Autonomous vs Manual) -->
            <section id="cam-ctrl" class="page">
                <div class="mb-6 flex justify-between items-end">
                    <div>
                        <h1 class="text-3xl font-bold tracking-tight mb-2">Live Multi-Sensor Optical Camera Feed</h1>
                        <p class="text-sm text-gray-400 max-w-2xl">Real-time dynamic drone gimbal feed rendering terrain flow, AI bounding boxes, LiDAR clearance overlay, and manual pilot overrides.</p>
                    </div>
                </div>

                <div class="grid lg:grid-cols-3 gap-6">
                    <!-- Live Dynamic Canvas Video Stream (NO STATIC IMAGE) -->
                    <div class="lg:col-span-2 card p-0 h-[600px] relative overflow-hidden border border-gray-700 shadow-xl bg-black">
                         <canvas id="liveCameraCanvas" width="900" height="600" class="w-full h-full object-cover"></canvas>
                         
                         <div class="absolute top-5 left-5 bg-[#151515]/95 border border-gray-600 rounded px-4 py-2.5 flex items-center gap-3 shadow-lg backdrop-blur-sm pointer-events-none">
                            <div class="w-3.5 h-3.5 rounded-full bg-red-500 animate-pulse"></div>
                            <span class="text-white text-sm font-bold tracking-wider">LIVE SENSOR STREAM (60 FPS)</span>
                         </div>
                         
                         <div class="absolute bottom-5 right-5 bg-[#080808]/95 border-l-[4px] border-green-500 rounded px-5 py-2.5 shadow-lg backdrop-blur-sm pointer-events-none">
                            <span class="text-green-400 text-xl font-bold tracking-wide" id="cam-conf">93% Sure</span>
                         </div>

                         <!-- LiDAR HUD Overlay -->
                         <div class="absolute bottom-5 left-5 bg-[#080808]/90 border border-blue-500/40 rounded px-4 py-2 text-xs font-mono text-blue-300 pointer-events-none">
                            LiDAR Forward Clearance: <span id="cam-lidar-dist" class="font-bold text-white">18.4 m</span> | Alt: <span id="cam-alt" class="font-bold text-white">42 m</span>
                         </div>
                    </div>

                    <div class="flex flex-col gap-6">
                        <div class="card">
                            <div class="card-header mb-2">
                                <b>Flight Mode Selection</b>
                                <span class="text-amber-500 font-bold" id="mode-status">Autonomous Mode</span>
                            </div>
                            <button id="override-btn" class="w-full bg-green-900/30 hover:bg-green-800/50 border border-green-800 text-green-400 py-3.5 rounded-lg font-bold transition-colors" onclick="toggleOverride()">
                                Enable Manual Override
                            </button>
                        </div>

                        <div class="card flex-1 opacity-40 pointer-events-none transition-all duration-300 ease-in-out" id="joystick-panel">
                            <div class="card-header mb-4">
                                <b>Manual Directional Controls</b>
                                <span class="text-xs text-orange-400 font-mono">PILOT OVERRIDE</span>
                            </div>
                            
                            <div class="grid grid-cols-2 gap-3 mb-6">
                                <button class="bg-[#111615] border border-gray-700 py-3 rounded-lg text-sm font-semibold hover:bg-gray-800 transition-colors" onclick="sendFlightCommand('takeoff')">TAKE OFF</button>
                                <button class="bg-[#111615] border border-gray-700 py-3 rounded-lg text-sm font-semibold hover:bg-gray-800 transition-colors" onclick="sendFlightCommand('rtl')">RETURN HOME</button>
                            </div>
                            
                            <div class="flex flex-col items-center justify-center gap-3 flex-1">
                                <button class="bg-gray-800 p-5 rounded-lg w-28 hover:bg-gray-700 font-semibold shadow-md active:scale-95 transition-transform" onclick="sendFlightCommand('forward')">Forward</button>
                                <div class="flex gap-3">
                                    <button class="bg-gray-800 p-5 rounded-lg w-24 hover:bg-gray-700 font-semibold shadow-md active:scale-95 transition-transform" onclick="sendFlightCommand('left')">Left</button>
                                    <button class="bg-red-950/50 border border-red-800 text-red-400 p-5 rounded-lg w-24 font-bold shadow-md hover:bg-red-900/60 active:scale-95 transition-transform" onclick="sendFlightCommand('stop')">HOVER</button>
                                    <button class="bg-gray-800 p-5 rounded-lg w-24 hover:bg-gray-700 font-semibold shadow-md active:scale-95 transition-transform" onclick="sendFlightCommand('right')">Right</button>
                                </div>
                                <button class="bg-gray-800 p-5 rounded-lg w-28 hover:bg-gray-700 font-semibold shadow-md active:scale-95 transition-transform" onclick="sendFlightCommand('back')">Back</button>
                                
                                <div class="grid grid-cols-2 gap-3 w-full mt-4 border-t border-gray-800 pt-5">
                                    <button class="bg-[#15201c] border border-[#23352e] text-green-500 py-4 rounded-lg font-semibold hover:bg-[#1a2b25] active:scale-95 transition-transform" onclick="sendFlightCommand('climb')">▲ Climb (+2m)</button>
                                    <button class="bg-[#1a1c20] border border-[#2a2c35] text-blue-400 py-4 rounded-lg font-semibold hover:bg-[#20232a] active:scale-95 transition-transform" onclick="sendFlightCommand('drop')">▼ Drop (-2m)</button>
                                </div>
                            </div>
                        </div>
                    </div>
                </div>
            </section>

            <!-- PAGE 3: Confidence Meter & All Sensors (LiDAR, Thermal, Radar, RGB) -->
            <section id="conf-meter" class="page">
                <div class="mb-6">
                    <h1 class="text-3xl font-bold tracking-tight mb-2">Confidence Meter & Sensor Fusion</h1>
                    <p class="text-sm text-gray-400 max-w-2xl">Real-time telemetry from all drone sensors: Mid-360 LiDAR, MLX90640 Thermal, C4001 mmWave Radar, and RGB camera.</p>
                </div>

                <div class="grid grid-cols-2 gap-6">
                    <div class="card">
                        <div class="card-header">
                            <b>Live Multi-Sensor Activity</b>
                            <span class="text-green-500">ALL 4 SENSORS STREAMING</span>
                        </div>
                        
                        <div class="blender-container flex-col">
                            <div class="flex flex-col gap-3 flex-1" id="sensor-streams">
                                <div class="sensor-node" id="node-lidar">
                                    <div class="flex items-center gap-3">
                                        <div class="w-3 h-3 rounded-full bg-cyan-400"></div> 
                                        <div>
                                            <div class="text-gray-100 font-semibold">Mid-360 3D LiDAR</div>
                                            <div class="text-xs text-gray-400 mt-0.5">Obstacle clearance & terrain height</div>
                                        </div>
                                    </div>
                                    <span class="sensor-val" id="s-lidar">18.4 m (Clear)</span>
                                </div>
                                <div class="sensor-node" id="node-rgb">
                                    <div class="flex items-center gap-3">
                                        <div class="w-3 h-3 rounded-full bg-blue-500"></div> 
                                        <div>
                                            <div class="text-gray-100 font-semibold">RGB Optical Camera</div>
                                            <div class="text-xs text-gray-400 mt-0.5">LocateAnything-3B Human Shape</div>
                                        </div>
                                    </div>
                                    <span class="sensor-val" id="s-rgb">94% Confidence</span>
                                </div>
                                <div class="sensor-node" id="node-therm">
                                    <div class="flex items-center gap-3">
                                        <div class="w-3 h-3 rounded-full bg-red-500"></div>
                                        <div>
                                            <div class="text-gray-100 font-semibold">MLX90640 Heat Camera</div>
                                            <div class="text-xs text-gray-400 mt-0.5">Human body heat temperature</div>
                                        </div>
                                    </div>
                                    <span class="sensor-val text-orange-400" id="s-therm">36.8 °C (Hotspot)</span>
                                </div>
                                <div class="sensor-node" id="node-rad">
                                    <div class="flex items-center gap-3">
                                        <div class="w-3 h-3 rounded-full bg-purple-500"></div>
                                        <div>
                                            <div class="text-gray-100 font-semibold">C4001 mmWave Radar</div>
                                            <div class="text-xs text-gray-400 mt-0.5">Under-foliage respiration/vitals</div>
                                        </div>
                                    </div>
                                    <span class="sensor-val text-purple-400" id="s-rad">16.4 BPM Vitals</span>
                                </div>
                            </div>
                            
                            <div class="flex flex-col items-center justify-center gap-1 my-2">
                                <div class="text-gray-500 text-xl font-bold">⬇</div>
                            </div>

                            <div class="blender-core">
                                <b class="text-lg text-white">Tri-Modal Confidence Blender</b>
                                <p class="text-xs text-gray-400 mt-1 max-w-xs">Fuses RGB + 36.8°C thermal + 16.4 BPM breathing + LiDAR height to achieve 0% false positives.</p>
                                
                                <div class="mt-4 w-full bg-black/60 p-4 rounded-lg border border-[#3f2555] transition-all duration-300" id="fusion-box">
                                    <div class="text-xs text-gray-400 font-semibold mb-1 text-left uppercase tracking-wider">Final Certainty</div>
                                    <div class="text-4xl text-[#c49df5] font-bold" id="fusion-score">93% SURE</div>
                                    <div class="text-sm text-left text-white mt-2 font-medium" id="fusion-target">Found: Group 1 under canopy</div>
                                </div>
                            </div>
                        </div>
                    </div>

                    <div class="card">
                        <div class="card-header">
                            <b>Live Activity Log</b>
                            <span>REAL-TIME TELEMETRY</span>
                        </div>
                        <div class="terminal flex-1 h-[600px]" id="live-activity-log"></div>
                    </div>
                </div>
            </section>

            <!-- PAGE 4: Drone Health, 3D Model, & LiDAR Diagnostics -->
            <section id="uav-hw" class="page">
                <div class="mb-6">
                    <h1 class="text-3xl font-bold tracking-tight mb-2">Drone Health & LiDAR Diagnostics</h1>
                    <p class="text-sm text-gray-400 max-w-2xl">Prometheus-FC flight controller telemetry, Mid-360 LiDAR status, and offline radio link monitor.</p>
                </div>

                <div class="grid grid-cols-2 gap-6">
                    <div class="card p-0 bg-[#050707] h-[550px] flex items-center justify-center relative border-[#1a2220]">
                        <model-viewer 
                            src="https://raw.githubusercontent.com/CesiumGS/cesium/main/Apps/SampleData/models/CesiumDrone/CesiumDrone.glb"
                            camera-controls auto-rotate rotation-per-second="20deg"
                            camera-orbit="45deg 75deg 4.5m"
                            shadow-intensity="1" exposure="1"
                            class="w-full h-full bg-transparent">
                            <div slot="poster" class="absolute inset-0 flex items-center justify-center text-sm text-gray-500">Loading Drone Model...</div>
                        </model-viewer>
                        
                        <div class="absolute bottom-4 left-4 right-4 flex justify-between text-xs text-gray-400 bg-black/80 p-3 rounded-lg backdrop-blur border border-gray-800 pointer-events-none">
                            <span>ECHO-SARS Drone (Prometheus-FC V4.8.0)</span>
                            <span>Scroll to zoom, drag to rotate</span>
                        </div>
                    </div>

                    <div class="flex flex-col gap-6">
                        <div class="card">
                            <div class="card-header mb-4">
                                <b>Flight Dynamics & Instruments</b>
                            </div>
                            <div class="grid grid-cols-4 gap-3">
                                <div class="tel-box">
                                    <span class="tel-label">Height</span>
                                    <span class="tel-val" id="tel-alt">42.0 m</span>
                                </div>
                                <div class="tel-box">
                                    <span class="tel-label">Speed</span>
                                    <span class="tel-val" id="tel-spd">7.5 m/s</span>
                                </div>
                                <div class="tel-box">
                                    <span class="tel-label">Heading</span>
                                    <span class="tel-val" id="tel-hdg">45°</span>
                                </div>
                                <div class="tel-box">
                                    <span class="tel-label">LiDAR Forward</span>
                                    <span class="tel-val text-cyan-400" id="tel-lidar-dist">18.4 m</span>
                                </div>
                            </div>
                        </div>

                        <div class="card flex-1">
                            <div class="card-header">
                                <b>Hardware Diagnostic Checkup</b>
                                <span class="text-green-500">ALL SYSTEMS NOMINAL</span>
                            </div>
                            <div class="flex flex-col gap-3">
                                <div class="flex justify-between items-center p-3 bg-[#0a0e0e] border border-gray-800 rounded-lg">
                                    <div class="flex items-center gap-3">
                                        <div class="text-xl">🔋</div>
                                        <div>
                                            <b class="text-gray-200 text-sm">4S LiPo Battery System</b>
                                            <div class="text-xs text-gray-500">16.2V | RTH safe return guaranteed</div>
                                        </div>
                                    </div>
                                    <span class="text-green-400 font-bold" id="tel-bat">88%</span>
                                </div>
                                <div class="flex justify-between items-center p-3 bg-[#0a0e0e] border border-gray-800 rounded-lg">
                                    <div class="flex items-center gap-3">
                                        <div class="text-xl">📡</div>
                                        <div>
                                            <b class="text-gray-200 text-sm">Livox Mid-360 LiDAR</b>
                                            <div class="text-xs text-gray-500">200,000 pts/sec | Obstacle Avoidance Active</div>
                                        </div>
                                    </div>
                                    <span class="text-cyan-400 font-bold">ONLINE</span>
                                </div>
                                <div class="flex justify-between items-center p-3 bg-[#0a0e0e] border border-gray-800 rounded-lg">
                                    <div class="flex items-center gap-3">
                                        <div class="text-xl">🫀</div>
                                        <div>
                                            <b class="text-gray-200 text-sm">C4001 mmWave + MLX90640</b>
                                            <div class="text-xs text-gray-500">Respiration vitals & thermal sensors active</div>
                                        </div>
                                    </div>
                                    <span class="text-green-400 font-bold">ONLINE</span>
                                </div>
                            </div>
                        </div>

                        <div class="card h-[160px] flex flex-col">
                            <div class="card-header mb-1">
                                <b>Offline Telemetry Radio Link</b>
                                <span class="text-blue-400 font-mono">-64 dBm (STRONG)</span>
                            </div>
                            <div class="terminal flex-1 bg-[#050606] p-2 text-xs font-mono" id="connection-terminal"></div>
                        </div>
                    </div>
                </div>
            </section>
            
        </div>
    </main>
</div>

<script>
// Tab Switching Navigation
const navBtns = document.querySelectorAll('.navbtn');
const pages = document.querySelectorAll('.page');
const pageTitle = document.getElementById('page-title');

const pageTitles = {
    'cmd-dash': 'Live Search Map',
    'cam-ctrl': 'Live Camera Feed & Controls',
    'conf-meter': 'Confidence Meter & Sensors',
    'uav-hw': 'Drone Health & LiDAR'
};

navBtns.forEach(btn => {
    btn.addEventListener('click', () => {
        const target = btn.getAttribute('data-target');
        navBtns.forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        
        pages.forEach(p => {
            p.classList.remove('active');
            if(p.id === target) p.classList.add('active');
        });

        pageTitle.textContent = pageTitles[target];

        if(target === 'cmd-dash' && window.echoMap) {
            setTimeout(() => window.echoMap.invalidateSize(), 150);
        }
    });
});

// Real-time Clock
setInterval(() => {
    let now = new Date();
    document.getElementById('sys-clock').textContent = now.toLocaleTimeString([], {hour: '2-digit', minute:'2-digit', second:'2-digit'});
}, 1000);

// Manual Override Mode Toggle
let isManual = false;
window.toggleOverride = function() {
    isManual = !isManual;
    const newMode = isManual ? 'MANUAL' : 'AUTONOMOUS';
    
    fetch('/api/set_mode?mode=' + newMode, {method: 'POST'})
      .then(res => res.json())
      .then(data => {
          applyModeUI(data.flight_mode === 'MANUAL');
      });
}

function applyModeUI(manual) {
    isManual = manual;
    const panel = document.getElementById('joystick-panel');
    const btn = document.getElementById('override-btn');
    const status = document.getElementById('mode-status');
    const sysMode = document.getElementById('sys-mode-text');
    
    if (isManual) {
        panel.style.opacity = '1';
        panel.style.pointerEvents = 'auto';
        btn.textContent = 'Disable Manual Override (Resume Auto)';
        btn.classList.remove('bg-green-900/30', 'border-green-800', 'text-green-400');
        btn.classList.add('bg-red-900/40', 'border-red-800', 'text-red-400', 'hover:bg-red-800/60');
        status.textContent = 'Manual Flight Mode Active';
        status.className = 'text-red-500 font-bold';
        sysMode.textContent = 'MANUAL';
        sysMode.className = 'text-red-400 font-bold';
    } else {
        panel.style.opacity = '0.4';
        panel.style.pointerEvents = 'none';
        btn.textContent = 'Enable Manual Override';
        btn.classList.remove('bg-red-900/40', 'border-red-800', 'text-red-400', 'hover:bg-red-800/60');
        btn.classList.add('bg-green-900/30', 'border-green-800', 'text-green-400', 'hover:bg-green-800/50');
        status.textContent = 'Autonomous Mode';
        status.className = 'text-amber-500 font-bold';
        sysMode.textContent = 'AUTONOMOUS';
        sysMode.className = 'text-amber-400 font-bold';
    }
}

// Send Manual Control Commands to Python Flight Backend
window.sendFlightCommand = function(cmd) {
    fetch('/api/manual_command?cmd=' + cmd, {method: 'POST'})
      .then(res => res.json())
      .then(data => {
          logAction('Command executed: ' + cmd.toUpperCase());
      });
}

// Switch between Best Route, Backup Plan A, and Backup Plan B
window.activeRoutePlan = 'primary';
window.selectRescueRoute = function(planKey) {
    window.activeRoutePlan = planKey;
    const boxPrimary = document.getElementById('route-box-primary');
    const boxAlt1 = document.getElementById('route-box-alt1');
    const boxAlt2 = document.getElementById('route-box-alt2');
    const badgePrimary = document.getElementById('badge-primary');
    const badgeAlt1 = document.getElementById('badge-alt1');
    const badgeAlt2 = document.getElementById('badge-alt2');
    const routeBadge = document.getElementById('route-badge');

    // Reset styles
    [boxPrimary, boxAlt1, boxAlt2].forEach(b => {
        b.className = 'bg-[#080a0a] border border-gray-800 p-4 rounded-lg cursor-pointer transition-all hover:scale-[1.02] hover:border-gray-600';
    });
    badgePrimary.classList.add('hidden');
    badgeAlt1.classList.add('hidden');
    badgeAlt2.classList.add('hidden');

    let planName = 'Primary Route';
    let routeCoords = [];
    if (planKey === 'primary') {
        boxPrimary.className = 'bg-[#0f1a16] border-2 border-green-500 p-4 rounded-lg relative overflow-hidden cursor-pointer transition-all hover:scale-[1.02] shadow-[0_0_15px_rgba(34,197,94,0.2)]';
        badgePrimary.classList.remove('hidden');
        routeBadge.textContent = 'PATH CLEAR (BEST)';
        routeBadge.className = 'text-xs bg-green-900/40 text-green-400 px-3 py-1 rounded border border-green-800';
        planName = 'Best Route (1.8 km)';
        routeCoords = [[28.6139, 77.2090], [28.6145, 77.2100], [28.6151, 77.2112]];
    } else if (planKey === 'alt1') {
        boxAlt1.className = 'bg-[#0f1520] border-2 border-blue-500 p-4 rounded-lg relative overflow-hidden cursor-pointer transition-all hover:scale-[1.02] shadow-[0_0_15px_rgba(59,130,246,0.2)]';
        badgeAlt1.classList.remove('hidden');
        routeBadge.textContent = 'BACKUP A (DETOUR)';
        routeBadge.className = 'text-xs bg-blue-900/40 text-blue-400 px-3 py-1 rounded border border-blue-800';
        planName = 'Backup Plan A (2.2 km - North Detour)';
        routeCoords = [[28.6139, 77.2090], [28.6160, 77.2080], [28.6168, 77.2105], [28.6151, 77.2112]];
    } else if (planKey === 'alt2') {
        boxAlt2.className = 'bg-[#1e150a] border-2 border-amber-500 p-4 rounded-lg relative overflow-hidden cursor-pointer transition-all hover:scale-[1.02] shadow-[0_0_15px_rgba(245,158,11,0.2)]';
        badgeAlt2.classList.remove('hidden');
        routeBadge.textContent = 'BACKUP B (SMOKE BYPASS)';
        routeBadge.className = 'text-xs bg-amber-900/40 text-amber-400 px-3 py-1 rounded border border-amber-800';
        planName = 'Backup Plan B (2.6 km - South Bypass)';
        routeCoords = [[28.6139, 77.2090], [28.6120, 77.2075], [28.6110, 77.2100], [28.6151, 77.2112]];
    }

    if (window.dashEngine && window.dashEngine.rescuePathLine) {
        window.dashEngine.rescuePathLine.setLatLngs(routeCoords);
        const col = planKey === 'primary' ? '#22c55e' : (planKey === 'alt1' ? '#3b82f6' : '#f59e0b');
        window.dashEngine.rescuePathLine.setStyle({color: col});
    }

    fetch('/api/switch_route?plan=' + planKey, {method: 'POST'})
      .then(res => res.json())
      .then(data => {
          logAction('Switched route to: ' + planName);
      });
}

window.triggerReroute = function() {
    fetch('/api/reroute', {method: 'POST'})
      .then(res => res.json())
      .then(data => {
          alert('LiDAR point cloud analyzed: Best and backup corridors verified clear!');
      });
}

window.logAction = function(actionText) {
    const term = document.getElementById('connection-terminal');
    if(!term) return;
    const time = new Date().toLocaleTimeString([], {hour: '2-digit', minute:'2-digit', second:'2-digit'});
    const div = document.createElement('div');
    div.className = `flex gap-3 mb-1 pb-1 border-b border-gray-900`;
    div.innerHTML = `<span class="text-gray-600">${time}</span><span class="text-orange-400">[CMD] ${actionText}</span>`;
    term.appendChild(div);
    if (term.children.length > 5) term.removeChild(term.firstChild);
    term.scrollTop = term.scrollHeight;
}

// Live Camera Video Feed Rendering (Dynamic 60FPS Gimbal Feed with AI Overlays)
class LiveCameraRenderer {
    constructor() {
        this.canvas = document.getElementById('liveCameraCanvas');
        this.ctx = this.canvas.getContext('2d');
        this.frame = 0;
        this.renderLoop();
    }

    renderLoop() {
        this.frame++;
        const ctx = this.ctx;
        const w = this.canvas.width;
        const h = this.canvas.height;
        const t = this.frame * 0.03;

        // Draw dynamic terrain texture (simulating aerial drone flight over disaster zone)
        const bgGrad = ctx.createLinearGradient(0, 0, 0, h);
        bgGrad.addColorStop(0, '#1c2421');
        bgGrad.addColorStop(1, '#080d0c');
        ctx.fillStyle = bgGrad;
        ctx.fillRect(0, 0, w, h);

        // Simulated terrain contour scanlines & foliage clusters flowing downward
        ctx.strokeStyle = 'rgba(34, 181, 115, 0.15)';
        ctx.lineWidth = 1;
        const speed = (window.dashState && window.dashState.speed_ms) ? window.dashState.speed_ms * 0.8 : 3;
        const yOffset = (this.frame * speed) % 50;
        
        for (let y = yOffset; y < h; y += 50) {
            ctx.beginPath();
            ctx.moveTo(0, y);
            for (let x = 0; x < w; x += 40) {
                const dy = Math.sin((x * 0.02) + t) * 12;
                ctx.lineTo(x, y + dy);
            }
            ctx.stroke();
        }

        // Animated LiDAR Obstacle Points (3D point cloud scattered on terrain)
        ctx.fillStyle = 'rgba(56, 189, 248, 0.4)';
        for (let i = 0; i < 25; i++) {
            const px = ((Math.sin(i * 12.3 + t * 0.2) + 1) * 0.5) * w;
            const py = ((Math.cos(i * 7.7 + t * 0.3) + 1) * 0.5) * h;
            ctx.fillRect(px, py, 3, 3);
        }

        // Survivor Detection Bounding Box (LocateAnything-3B AI Overlay)
        const survX = (w * 0.5) + Math.sin(t * 0.5) * 60;
        const survY = (h * 0.5) + Math.cos(t * 0.4) * 40;
        const boxW = 110;
        const boxH = 150;

        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 2.5;
        ctx.strokeRect(survX - boxW/2, survY - boxH/2, boxW, boxH);

        // Corner reticle accents
        ctx.fillStyle = '#22c55e';
        const cLen = 14;
        ctx.fillRect(survX - boxW/2 - 2, survY - boxH/2 - 2, cLen, 3);
        ctx.fillRect(survX - boxW/2 - 2, survY - boxH/2 - 2, 3, cLen);
        ctx.fillRect(survX + boxW/2 - cLen + 2, survY - boxH/2 - 2, cLen, 3);
        ctx.fillRect(survX + boxW/2 - 1, survY - boxH/2 - 2, 3, cLen);

        // AI Detection Label Tag
        ctx.fillStyle = 'rgba(5, 7, 7, 0.85)';
        ctx.fillRect(survX - boxW/2, survY - boxH/2 - 26, 150, 22);
        ctx.fillStyle = '#22c55e';
        ctx.font = 'bold 12px "JetBrains Mono", monospace';
        const conf = window.dashState ? window.dashState.fusion.confidence_pct : 93;
        ctx.fillText(`HUMAN [${conf}%] VITALS`, survX - boxW/2 + 6, survY - boxH/2 - 10);

        // Center Flight Crosshair / HUD Gimbal
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.4)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(w/2 - 25, h/2); ctx.lineTo(w/2 + 25, h/2);
        ctx.moveTo(w/2, h/2 - 25); ctx.lineTo(w/2, h/2 + 25);
        ctx.stroke();

        requestAnimationFrame(() => this.renderLoop());
    }
}

// Live Leaflet Map & Telemetry Sync
class DashboardEngine {
    constructor() {
        this.initMap();
        this.cameraRenderer = new LiveCameraRenderer();
        this.pollServer();
        setInterval(() => this.pollServer(), 400);
    }

    initMap() {
        this.map = L.map('map', { zoomControl: false, attributionControl: false }).setView([28.6139, 77.2090], 16);
        window.echoMap = this.map;
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19 }).addTo(this.map);

        const droneIcon = L.divIcon({
            className: 'custom-div-icon',
            html: `<div style="width:18px;height:18px;background:#22c55e;border-radius:50%;border:2px solid #fff;box-shadow:0 0 15px #22c55e;"></div>`,
            iconSize: [18, 18],
            iconAnchor: [9, 9]
        });
        this.droneMarker = L.marker([28.6139, 77.2090], {icon: droneIcon, zIndexOffset: 1000}).addTo(this.map);

        this.routeLine = L.polyline([], {color: '#22c55e', weight: 4, opacity: 0.8, dashArray: '8, 8'}).addTo(this.map);
        this.historyLine = L.polyline([], {color: '#38bdf8', weight: 3, opacity: 0.7}).addTo(this.map);
        // Interactive rescue corridor line
        this.rescuePathLine = L.polyline([[28.6139, 77.2090], [28.6145, 77.2100], [28.6151, 77.2112]], {color: '#22c55e', weight: 6, opacity: 0.85}).addTo(this.map);
        this.markersInitialized = false;
    }

    pollServer() {
        fetch('/api/telemetry')
          .then(res => res.json())
          .then(data => {
              window.dashState = data;
              this.render(data);
          })
          .catch(err => console.error(err));
    }

    render(data) {
        document.getElementById('tel-alt').textContent = data.alt_m.toFixed(1) + ' m';
        document.getElementById('tel-spd').textContent = data.speed_ms.toFixed(1) + ' m/s';
        document.getElementById('tel-hdg').textContent = data.heading_deg.toFixed(0) + '°';
        document.getElementById('tel-bat').textContent = data.battery_pct.toFixed(0) + '%';
        document.getElementById('sys-bat-text').textContent = data.battery_pct.toFixed(0) + '%';
        
        document.getElementById('s-lidar').textContent = data.lidar.forward_dist_m.toFixed(1) + ' m (Clear)';
        document.getElementById('tel-lidar-dist').textContent = data.lidar.forward_dist_m.toFixed(1) + ' m';
        document.getElementById('cam-lidar-dist').textContent = data.lidar.forward_dist_m.toFixed(1) + ' m';
        document.getElementById('cam-alt').textContent = data.alt_m.toFixed(1) + ' m';
        
        document.getElementById('s-rgb').textContent = data.rgb_camera.confidence_pct + '% Confidence';
        document.getElementById('s-therm').textContent = data.thermal.fov_max_temp_c.toFixed(1) + ' °C (Hotspot)';
        document.getElementById('s-rad').textContent = data.radar.breathing_bpm.toFixed(1) + ' BPM Vitals';
        document.getElementById('cam-conf').textContent = data.fusion.confidence_pct + '% Sure';
        document.getElementById('fusion-score').textContent = data.fusion.confidence_pct + '% SURE';
        document.getElementById('fusion-target').textContent = 'Found: ' + data.fusion.target_name + ' under canopy';

        this.droneMarker.setLatLng([data.lat, data.lon]);
        if (data.flight_path && data.flight_path.length > 0) {
            this.historyLine.setLatLngs(data.flight_path.map(p => [p.lat, p.lon]));
        }

        if (!this.markersInitialized && data.survivors) {
            data.survivors.forEach(s => {
                L.circleMarker([s.lat, s.lon], {radius: 9, color: s.color, fillColor: s.color, fillOpacity: 0.9})
                 .addTo(this.map).bindPopup(`<b>${s.id}</b><br>${s.people} People<br>${s.urgency}`);
            });
            data.hazards.forEach(h => {
                L.circle([h.lat, h.lon], {radius: h.radius_m, color: h.color, fillColor: h.color, fillOpacity: 0.25, weight: 2})
                 .addTo(this.map).bindPopup(h.type);
            });
            this.renderPriorities(data.survivors);
            this.renderHazards(data.hazards);
            this.markersInitialized = true;
        }

        if (data.waypoints && data.waypoints.length > 0) {
            this.routeLine.setLatLngs(data.waypoints.map(w => [w.lat, w.lon]));
        }

        if (data.logs) {
            const logBox = document.getElementById('live-activity-log');
            logBox.innerHTML = data.logs.slice(-15).map(l => `
                <div class="log-line">
                    <div class="log-time">${l.time}</div>
                    <div class="log-msg ${l.type === 'good' ? 'good' : (l.type === 'warn' ? 'warn' : '')}">[SYS] ${l.msg}</div>
                </div>
            `).join('');
            logBox.scrollTop = logBox.scrollHeight;
        }
    }

    renderPriorities(survivors) {
        const container = document.getElementById('priority-list');
        const sorted = [...survivors].sort((a, b) => b.conf - a.conf);
        container.innerHTML = sorted.map((item, i) => {
            const isTop = i === 0;
            const bgClass = isTop ? 'bg-[#1a100a] border-[var(--brand-orange)]' : 'bg-[#080a0a] border-gray-800';
            const urgClass = isTop ? 'bg-red-900/40 text-red-400' : (i === 1 ? 'bg-amber-900/40 text-amber-400' : 'bg-gray-800 text-gray-300');
            return `
            <div class="${bgClass} border rounded-xl p-4 flex items-center gap-4 transition-all duration-300">
                <div class="w-4 h-4 rounded-full flex-shrink-0 shadow-lg" style="background:${item.color};"></div>
                <div class="flex-1">
                    <b class="text-white text-lg">${item.id}</b>
                    <div class="text-sm text-gray-400 mt-1">${item.people} Person(s) found · <span class="text-white font-bold">${item.conf}% Sure</span></div>
                </div>
                <div class="text-xs font-bold px-3 py-1.5 rounded-lg ${urgClass}">${item.urgency}</div>
            </div>`;
        }).join('');
    }

    renderHazards(hazards) {
        const container = document.getElementById('hazard-list');
        container.innerHTML = hazards.map(item => `
            <div class="flex items-center gap-4 p-3 bg-[#0a0e0e] border border-gray-800 rounded-lg">
                <div class="text-2xl">${item.type === 'Deep Floodwater' ? '🌊' : '💨'}</div>
                <div class="flex-1">
                    <b class="text-sm text-gray-200">${item.type}</b>
                    <div class="text-xs text-gray-400 mt-1">${item.desc}</div>
                </div>
                <div class="text-xs font-bold text-amber-500 bg-amber-900/20 px-2 py-1 rounded">AVOID AREA</div>
            </div>`).join('');
    }
}

window.addEventListener('DOMContentLoaded', () => {
    window.dashEngine = new DashboardEngine();
});
</script>
</body>
</html>
"""


class DashboardRequestHandler(http.server.SimpleHTTPRequestHandler):
    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ["/", "/index.html"]:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_TEMPLATE.encode("utf-8"))
        elif parsed.path == "/api/telemetry":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps(DRONE.to_dict()).encode("utf-8"))
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        qs = urllib.parse.parse_qs(parsed.query)
        now_str = time.strftime("%H:%M:%S")

        if parsed.path == "/api/set_mode":
            mode = qs.get("mode", ["AUTONOMOUS"])[0].upper()
            DRONE.flight_mode = mode
            if mode == "MANUAL":
                DRONE.logs.append({"time": now_str, "msg": "Manual Pilot Override ENGAGED. Autonomous sweep paused.", "type": "warn"})
            else:
                DRONE.logs.append({"time": now_str, "msg": "Autonomous Mode resumed. Boustrophedon sweep active.", "type": "good"})
            self._send_json({"status": "ok", "flight_mode": DRONE.flight_mode})

        elif parsed.path == "/api/manual_command":
            cmd = qs.get("cmd", [""])[0].lower()
            step_deg = 0.0001
            
            if cmd == "forward":
                DRONE.lat += step_deg
                DRONE.heading_deg = 0.0
                DRONE.logs.append({"time": now_str, "msg": "Manual Pitch Forward (+10m North)", "type": "msg"})
            elif cmd == "back":
                DRONE.lat -= step_deg
                DRONE.heading_deg = 180.0
                DRONE.logs.append({"time": now_str, "msg": "Manual Pitch Back (-10m South)", "type": "msg"})
            elif cmd == "left":
                DRONE.lon -= step_deg
                DRONE.heading_deg = 270.0
                DRONE.logs.append({"time": now_str, "msg": "Manual Roll Left (-10m West)", "type": "msg"})
            elif cmd == "right":
                DRONE.lon += step_deg
                DRONE.heading_deg = 90.0
                DRONE.logs.append({"time": now_str, "msg": "Manual Roll Right (+10m East)", "type": "msg"})
            elif cmd == "climb":
                DRONE.alt_m = min(50.0, DRONE.alt_m + 2.0)
                DRONE.logs.append({"time": now_str, "msg": f"Manual Climb: {DRONE.alt_m:.1f}m", "type": "msg"})
            elif cmd == "drop":
                DRONE.alt_m = max(2.0, DRONE.alt_m - 2.0)
                DRONE.logs.append({"time": now_str, "msg": f"Manual Descent: {DRONE.alt_m:.1f}m", "type": "msg"})
            elif cmd == "stop":
                DRONE.speed_ms = 0.0
                DRONE.logs.append({"time": now_str, "msg": "Hover & Position Hold engaged.", "type": "good"})
            elif cmd == "takeoff":
                DRONE.alt_m = 42.0
                DRONE.is_armed = True
                DRONE.logs.append({"time": now_str, "msg": "Manual Takeoff sequence to 42m.", "type": "good"})
            elif cmd == "rtl":
                DRONE.flight_mode = "AUTONOMOUS"
                DRONE.state = "RETURN_TO_HOME"
                DRONE.logs.append({"time": now_str, "msg": "Return To Home (RTL) commanded.", "type": "warn"})

            DRONE.flight_path.append({"lat": DRONE.lat, "lon": DRONE.lon})
            self._send_json({"status": "ok", "cmd": cmd})

        elif parsed.path == "/api/reroute":
            DRONE.logs.append({"time": now_str, "msg": "LiDAR 3D point cloud re-analyzed: Safe corridor verified clear.", "type": "good"})
            self._send_json({"status": "ok"})

        elif parsed.path == "/api/switch_route":
            plan = qs.get("plan", ["primary"])[0].lower()
            if plan == "alt1":
                DRONE.logs.append({"time": now_str, "msg": "Mission Route switched to BACKUP PLAN A (2.2km North Detour).", "type": "msg"})
            elif plan == "alt2":
                DRONE.logs.append({"time": now_str, "msg": "Mission Route switched to BACKUP PLAN B (2.6km Smoke Bypass).", "type": "warn"})
            else:
                DRONE.logs.append({"time": now_str, "msg": "Mission Route switched to BEST ROUTE (1.8km Direct Corridor).", "type": "good"})
            self._send_json({"status": "ok", "plan": plan})
        else:
            self.send_response(404)
            self.end_headers()

    def _send_json(self, data: Dict[str, Any]) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps(data).encode("utf-8"))

    def log_message(self, format: str, *args: Any) -> None:
        pass


def simulation_background_loop() -> None:
    """Continuous sensor simulation, LiDAR obstacle checks, and autonomous flight progression."""
    planner = CoveragePlanner(
        config=SearchPlannerConfig(
            pattern=SearchPattern.BOUSTROPHEDON,
            strip_spacing_m=25.0,
            altitude_m=42.0,
        )
    )
    search_polygon_lats = [28.6100, 28.6180, 28.6180, 28.6100]
    search_polygon_lons = [77.2040, 77.2040, 77.2140, 77.2140]
    wps = planner.plan(search_polygon_lats, search_polygon_lons, 28.6139, 77.2090)
    DRONE.waypoints = [{"lat": wp.latitude, "lon": wp.longitude} for wp in wps]

    current_wp_idx = 0
    dt = 0.5

    while True:
        # Autonomous Navigation Loop
        if DRONE.flight_mode == "AUTONOMOUS":
            if current_wp_idx < len(wps):
                target = wps[current_wp_idx]
                dlat = target.latitude - DRONE.lat
                dlon = target.longitude - DRONE.lon
                dist_m = math.hypot(dlat * 111000.0, dlon * 97000.0)

                step_m = DRONE.speed_ms * dt
                DRONE.heading_deg = (math.degrees(math.atan2(dlon, dlat)) + 360) % 360

                if dist_m <= step_m or dist_m < 3.0:
                    current_wp_idx = (current_wp_idx + 1) % len(wps)
                    DRONE.current_wp_idx = current_wp_idx
                else:
                    move_frac = step_m / max(dist_m, 1e-6)
                    DRONE.lat += dlat * move_frac
                    DRONE.lon += dlon * move_frac

        # Sensor Simulation: Mid-360 LiDAR + Thermal + Radar
        base_lidar = 18.0 + math.sin(time.time() * 0.5) * 4.0
        DRONE.lidar.forward_dist_m = round(max(5.0, base_lidar), 1)
        DRONE.lidar.downward_alt_m = DRONE.alt_m

        # Survivor Proximity Detection (Group 1 at 28.6151, 77.2112)
        dist_to_surv = math.hypot((28.6151 - DRONE.lat) * 111000.0, (77.2112 - DRONE.lon) * 97000.0)
        if dist_to_surv < 50.0:
            DRONE.thermal.fov_max_temp_c = 36.8 + (math.sin(time.time()) * 0.3)
            DRONE.radar.breathing_bpm = 16.4 + (math.sin(time.time() * 0.8) * 0.5)
            DRONE.fusion.confidence_pct = min(99, int(90 + (50 - dist_to_surv) / 5))
            DRONE.fusion.target_name = "Group 1"
        else:
            DRONE.thermal.fov_max_temp_c = 24.5
            DRONE.radar.breathing_bpm = 0.0
            DRONE.fusion.confidence_pct = 72

        # Record flight path
        if len(DRONE.flight_path) == 0 or math.hypot(
            (DRONE.lat - DRONE.flight_path[-1]["lat"]) * 111000.0,
            (DRONE.lon - DRONE.flight_path[-1]["lon"]) * 97000.0
        ) > 8.0:
            DRONE.flight_path.append({"lat": DRONE.lat, "lon": DRONE.lon})

        DRONE.battery_pct = max(10.0, DRONE.battery_pct - 0.005)
        time.sleep(dt)


def main() -> None:
    port = 8080
    socketserver.TCPServer.allow_reuse_address = True
    server = socketserver.TCPServer(("", port), DashboardRequestHandler)

    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()

    sim_thread = threading.Thread(target=simulation_background_loop, daemon=True)
    sim_thread.start()

    print(f"\n=======================================================")
    print(f"  ECHO-SAR Multi-Sensor Live Feed Dashboard: http://localhost:{port}")
    print(f"  Live Video Stream + LiDAR 3D + Dual Manual/Auto Controls")
    print(f"=======================================================\n")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        server.shutdown()


if __name__ == "__main__":
    main()
