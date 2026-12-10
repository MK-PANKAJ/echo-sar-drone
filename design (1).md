# ECHO-SAR Design System

## 1. Overview

This document defines the visual and interaction design system for the ECHO-SAR ground-control and monitoring interface.

The interface is designed for an autonomous search-and-rescue system where operators need to understand: drone status, mission progress, detected survivors, environmental hazards, navigation state, search coverage, battery status, GPS quality, communication health, autonomous decisions, and system alerts.

The design must prioritize situational awareness, rapid interpretation, operational clarity, and safety.

ECHO-SAR separates system responsibilities into:

```
INTELLIGENCE — What the drone sees
        ↓
AUTONOMY — What the drone should do
        ↓
FLIGHT — How the action is safely executed
```

The UI should reflect this separation visually and conceptually.

---

## 2. Design Principles

### 2.1 Mission First
The interface must prioritize information that directly affects the current rescue mission: drone location, mission state, survivor detections, hazards, navigation route, battery, communication, and GPS/navigation health. Secondary information should remain accessible without competing with mission-critical information.

### 2.2 Situational Awareness
The operator should understand the state of the mission within a few seconds. The UI should answer: Where is the drone? Where has it searched? What has it detected? What is it doing? Why is it doing it? Is it safe? What requires attention?

### 2.3 Information Hierarchy
```
CRITICAL   → Alerts / Survivors / Safety
IMPORTANT  → Mission / Navigation / Hazards
STATUS     → Battery / GPS / Communication / Telemetry
DETAIL     → Raw sensor data / Debug information
```

### 2.4 Visual Clarity
Strong spacing, clear grouping, consistent alignment, limited color usage, high contrast, simple icons, predictable interactions. Every visual element should have an operational purpose.

### 2.5 Dark Operational Interface
The primary interface uses a dark theme: reduces visual distraction, works well in low-light environments, provides strong contrast for maps and telemetry, lets warning colors stand out, and supports dense information displays.

### 2.6 Color Has Meaning
```
Green   → Normal / Safe
Blue    → Informational / Navigation
Amber   → Warning / Attention
Red     → Critical / Emergency
Purple  → AI / Intelligence
Gray    → Inactive / Unknown
```
Color must never be the only indicator of an important state — pair colors with icons, labels, shapes, and status text.

### 2.7 Progressive Disclosure
```
Level 1 — Mission-critical overview
Level 2 — Operational details
Level 3 — Engineering / diagnostic information
```
This keeps the primary interface readable while preserving access to detailed telemetry.

---

## 3. Color Palette

### 3.1 Core Palette
| Token | Color | Usage |
|---|---|---|
| background-primary | #0B0F14 | Main application background |
| background-secondary | #111821 | Panels and sections |
| background-tertiary | #18212B | Elevated cards |
| surface-hover | #202B36 | Hover / selected surfaces |
| border-default | #2A3541 | Borders and dividers |
| text-primary | #F5F7FA | Primary text |
| text-secondary | #AAB4C0 | Secondary text |
| text-muted | #6F7B88 | Supporting text |

### 3.2 Semantic Colors
| Token | Color | Meaning |
|---|---|---|
| status-success | #22C55E | Safe / operational |
| status-info | #3B82F6 | Informational |
| status-warning | #F59E0B | Warning |
| status-critical | #EF4444 | Critical / emergency |
| status-neutral | #64748B | Unknown / inactive |

### 3.3 Intelligence Colors
**Intelligence Accent — #A855F7**, used for AI detections, model-generated observations, confidence indicators, perception events, and sensor-fusion information. Not used for safety-critical alerts.

### 3.4 Navigation Colors
Primary Route `#38BDF8` · Planned Route `#60A5FA` · Search Coverage `#14B8A6` · Waypoint `#F8FAFC`

### 3.5 Hazard Colors
Warning `#F59E0B` · Critical Hazard `#EF4444` · Flood/Water `#0EA5E9` · Thermal Hotspot `#F97316`

Hazard colors should remain visually distinct from normal UI elements.

---

## 4. Typography

### 4.1 Primary Font — Inter
Used for navigation, dashboard text, telemetry, labels, buttons, tables, alerts.

### 4.2 Monospace Font — JetBrains Mono
Used for coordinates, telemetry values, sensor values, logs, debug information, IDs, timestamps.

```
28.6139° N
77.2090° E
ALT 42.8 m
BAT 78%
GPS 16 SAT
```

### 4.3 Type Scale
| Level | Size | Weight | Usage |
|---|---|---|---|
| Display | 32px | 700 | Major mission value |
| H1 | 24px | 700 | Page title |
| H2 | 20px | 650 | Section heading |
| H3 | 16px | 600 | Card heading |
| Body | 14px | 400 | Normal content |
| Small | 12px | 400 | Supporting information |
| Micro | 10px | 500 | Dense telemetry |

### 4.4 Typography Rules
Avoid excessive font weights. Use sentence case for normal UI labels. Use uppercase sparingly for telemetry/state indicators. Never use typography alone to communicate severity. Maintain consistent numeric alignment in telemetry displays.

---

## 5. Layout System

### 5.1 Grid
12-column responsive grid:

```
┌─────────────────────────────────────────────────────────┐
│ Header / Mission Status                                 │
├──────────────┬─────────────────────────────┬────────────┤
│ Mission      │                             │ Telemetry  │
│ Navigation   │            MAP              │            │
├──────────────┴─────────────────────────────┴────────────┤
│ Detection / Event / Mission Timeline                    │
└─────────────────────────────────────────────────────────┘
```
The map receives the largest visual area because spatial context is central to SAR operations.

### 5.2 Spacing
Base unit: 4px → 4 / 8 / 12 / 16 / 24 / 32px (micro → major separation).

### 5.3 Border Radius
4px small controls · 6px inputs · 8px cards · 10px major panels. Avoid excessive rounding that makes the interface resemble a consumer app.

---

## 6. UI Components

### 6.1 Application Header
`ECHO-SAR · Mission ID · Mission State · Connection Status · Drone Status · Current Time`

### 6.2 Mission Status Card
Displays current autonomous mission state (Initialization, Takeoff, Search, Survivor Investigation, Hazard Investigation, GPS-Denied Navigation, Communication Degraded, Return-to-Home, Emergency, Landing), coverage %, elapsed time.

### 6.3 Drone Status Card
Altitude, velocity, battery, GPS quality, flight mode — sourced from the Flight layer.

### 6.4 Battery Indicator
Communicates both percentage and operational state: Normal / Low / Critical / Return Recommended / Emergency. Warnings become more prominent as available mission energy approaches the required return/reserve threshold.

### 6.5 GPS Status
States: GOOD / DEGRADED / LOST / GPS-DENIED. Should reflect more than satellite count where possible, including estimator and positional-quality information.

### 6.6 Communication Status
States: CONNECTED / DEGRADED / DISCONNECTED. Must clearly distinguish communication loss from drone failure.

### 6.7 Mission Map
Primary operational component. Supports: drone position/heading, planned route, current trajectory, search coverage, waypoints, survivor locations, hazard locations, flood regions, thermal hotspots, obstacles, geofences, home position.

- **6.7.1 Drone Marker** — directional marker communicating position, heading, flight state, navigation direction (not a simple dot).
- **6.7.2 Search Coverage** — unsearched / searching / completed / high-priority visually distinguishable; kept lighter than active detections and hazards.
- **6.7.3 Route Visualization** — solid line = active route, dashed line = planned route, dots = waypoints, arrow = direction.

### 6.8 Survivor Detection Card
Visually prominent without overwhelming the mission view: confidence, RGB confidence, thermal confidence, location, investigation status.

### 6.9 Detection Marker
Distinguishes Confirmed / High Confidence / Investigating / Uncertain / Resolved. Never represent every ML detection as a confirmed survivor.

### 6.10 Confidence Indicator
Compact visual bar with breakdown by source (RGB / Thermal / Fusion) where available.

### 6.11 Hazard Card
Type, severity, location, status (e.g., AVOIDING). Categories: Flood, Fire, Thermal hotspot, Obstacle, Unsafe terrain, Communication dead zone.

### 6.12 Alert Component
Severity hierarchy: Informational (ⓘ) / Warning (⚠) / Critical (!). Critical alerts remain visible until acknowledged or resolved.

### 6.13 Event Timeline
Chronological mission events with timestamps, supporting full replay and analysis.

### 6.14 Sensor Panel
Summarized health per sensor (RGB, Thermal, LiDAR, Radar, GPS, Rangefinder, Optical Flow). Raw sensor streams stay off the primary dashboard unless explicitly requested.

### 6.15 Intelligence Panel
Counts of survivors / hazards / thermal events / flood regions and model status. Communicates what the drone currently understands, not what action it will take.

### 6.16 Autonomy Panel
Mission, current action, planner, navigation mode, decision confidence. Communicates what the autonomous system has decided to do.

### 6.17 Flight Panel
Mode, altitude, velocity, armed state, failsafe readiness. Communicates how the selected action is being executed.

### 6.18 Command Confirmation
Actions with significant operational consequences (Return to Home, Emergency Land, Abort Mission, Disarm) require explicit confirmation. Never hide critical actions behind ambiguous icons.

### 6.19 Modal
Used only for confirmation, critical warnings, configuration, and detailed inspection — never for information the operator needs continuously.

### 6.20 Tables
Used for detection history, event logs, sensor diagnostics, mission history, telemetry history.

---

## 7. Map Layers

```
☑ Drone         ☑ Route          ☑ Search Coverage
☑ Survivors      ☑ Hazards        ☑ Flood
☑ Thermal        ☑ Obstacles      ☐ Raw LiDAR
☐ Debug
```
Layers correspond to the environmental representations (occupancy, flood, hazards, survivor information, rescue cost map) defined in `architecture.md`.

---

## 8. Interaction Rules

- **Hover** may reveal metadata (coordinates, confidence, timestamp, sensor source) but never hides critical information.
- **Click** on a map entity opens its details (e.g., a survivor card with Investigate / View Evidence actions).
- **Selection** gives a strong visual distinction without changing an object's semantic status.

---

## 9. Responsive Design

- **Desktop** — full dashboard: sidebar + map + telemetry + events.
- **Tablet** — reduced secondary panels, prioritizing map, mission, alerts, telemetry.
- **Mobile** — monitoring only (not primary flight control): mission state, drone state, alerts, location, battery, communication.

---

## 10. Accessibility

High contrast; keyboard navigation; visible focus states; minimum readable text sizes; non-color indicators for critical states; clear labels; consistent interaction patterns. Critical warnings must communicate their meaning through text and/or icons in addition to color.

---

## 11. Motion and Animation

Appropriate: drone movement, route updates, detection appearance, connection state, loading state, mission transitions. Avoid: excessive particle effects, constant pulsing, decorative animations, large transitions, distracting map effects. Critical alerts may use subtle animation to attract attention.

---

## 12. Empty States

Empty states should be informative, e.g.:
```
NO ACTIVE DETECTIONS
The perception system has not reported any
active survivor or hazard events.
```

## 13. Loading States

Use skeletons or compact loading indicators for mission history, telemetry history, detection details, and map layers. The primary mission interface should never appear frozen while a secondary component loads.

## 14. Error States

Errors should explain what happened, what is affected, what the system is doing, and whether operator action is required, e.g.:
```
GPS SIGNAL LOST
Navigation has switched to GPS-denied mode.
Status: AUTONOMOUS LOCAL NAVIGATION
No operator action required.
```

---

## 15. Design Tokens

```css
:root {
  --color-bg-primary: #0B0F14;
  --color-bg-secondary: #111821;
  --color-bg-tertiary: #18212B;

  --color-border: #2A3541;

  --color-text-primary: #F5F7FA;
  --color-text-secondary: #AAB4C0;
  --color-text-muted: #6F7B88;

  --color-success: #22C55E;
  --color-info: #3B82F6;
  --color-warning: #F59E0B;
  --color-critical: #EF4444;

  --color-intelligence: #A855F7;
  --color-navigation: #38BDF8;
  --color-flood: #0EA5E9;
  --color-thermal: #F97316;
}
```
Components must consume tokens rather than hard-coding colors repeatedly.

---

## 16. Component Naming

Preferred: `MissionStatus`, `DroneStatus`, `TelemetryCard`, `DetectionCard`, `HazardCard`, `MissionMap`, `SearchCoverage`, `RouteLayer`, `AlertBanner`, `EventTimeline`, `SensorStatus`, `AutonomyPanel`, `FlightPanel`.
Avoid generic names such as `Box`, `Thing`, `Panel1`, `Card2`, `Container`.

---

## 17. UI State Model

Components should distinguish `idle / loading / active / warning / critical / disabled / error / offline` rather than collapsing multiple operational states into a single boolean such as `isActive`.

---

## 18. Design-to-Architecture Mapping

| System Layer | UI Representation |
|---|---|
| Intelligence | Detection / perception panels |
| Autonomy | Mission / planning / navigation panels |
| Flight | Telemetry / flight-state panels |
| Safety | Alerts / failsafe indicators |
| Mapping | Mission map / environmental layers |
| Communication | Connection status |
| Logging | Event timeline / history |

The interface should preserve the conceptual separation of Intelligence (understanding), Autonomy (deciding), and Flight (safely executing) defined in `architecture.md`.

---

## 19. Core Design Rule

```
┌─────────────────────────────────────────────┐
│ INTELLIGENCE — What does the drone see?      │
│ Survivors • Hazards • Thermal • Flood        │
└──────────────────────┬────────────────────────┘
                       ↓
┌─────────────────────────────────────────────┐
│ AUTONOMY — What should the drone do?         │
│ Search • Investigate • Navigate • Avoid      │
└──────────────────────┬────────────────────────┘
                       ↓
┌─────────────────────────────────────────────┐
│ FLIGHT — How is it safely executed?          │
│ Position • Velocity • Battery • GPS          │
└─────────────────────────────────────────────┘
```

The design system must remain: **Clear → Operational → Consistent → Accessible → Safety-aware.**

The interface is an operational control and situational-awareness system, not a conventional consumer dashboard.
