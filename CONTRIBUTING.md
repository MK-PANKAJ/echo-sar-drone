# Contributing to ECHO-SAR

## Development Workflow

### Branch Strategy

```
main
│
├── feature/survivor-detection
├── feature/thermal-fusion
├── feature/lidar-mapping
├── feature/search-planner
└── feature/gps-denied-navigation
```

- `main` — stable, tested code only.
- `feature/<name>` — one feature or task per branch.
- Never push directly to `main`.

### Commit Convention

Use conventional commits:

```
feat: add thermal survivor fusion
fix: reject unsafe waypoint altitude
refactor: separate local planner interface
test: add GPS-loss navigation tests
docs: update autonomy message schema
chore: update pyproject dependencies
```

Avoid: `update`, `changes`, `final`, `final2`, `latest`, `misc`.

### Pull Requests

Every PR must include:
- **Description** — what changed and why.
- **Affected module(s)** — which repository/module.
- **Testing performed** — unit tests, replay, simulation.
- **Safety impact** — does this affect flight-critical behaviour?
- **Interface/schema changes** — if message contracts changed.

PRs affecting flight behaviour require additional safety review before hardware testing.

### Definition of Done

A task is complete only when:

```
✅ Code implemented
✅ Tests added and passing
✅ Interfaces validated
✅ Documentation updated
✅ Failure behaviour considered
✅ Code review completed
```

For flight-related tasks, additionally required before autonomous field testing:

```
✅ Software tests passing
✅ Simulation validated
✅ Hardware-in-loop / controlled test passed
✅ Safety review completed
```

---

## Repository Responsibilities

| Repository | Responsibility | Must NOT |
|---|---|---|
| `echo-sar-intelligence` | Perception, detection, fusion, geo-localization, semantic mapping | Directly control motors or issue flight commands |
| `echo-sar-autonomy` | Mission management, planning, navigation, mapping, safety validation | Import intelligence internals directly |
| `echo-sar-flight` | MAVLink, Pixhawk, telemetry, failsafes | Allow autonomy to bypass safety checks |

---

## Coding Standards

### Python

- Follow **PEP 8**.
- Use **4-space indentation**.
- Use **type hints** for all public interfaces.
- Use **snake_case** for variables, functions, modules.
- Use **PascalCase** for classes.
- Use **UPPER_CASE** for constants.
- Write small, focused functions with a single responsibility.
- Handle errors explicitly — do not silently ignore failures.

### C++

- Use modern C++ (C++17 or later).
- Prefer RAII.
- Avoid raw ownership where possible.
- Keep interfaces small.
- Avoid unnecessary global state.
- Document hardware-facing code.

---

## Development Priority Order

```
Safety → Correctness → Reliability → Maintainability → Performance → Optimization
```

A faster system that behaves incorrectly or unsafely is not an acceptable improvement.

---

## Key Rules

- **No direct ML-to-motor control.** AI outputs must pass through Autonomy → Safety Layer → Flight.
- **Timestamp everything.** Every sensor measurement requires a reliable timestamp.
- **Never trust a single sensor blindly.** Use fusion and supporting evidence for critical detections.
- **No hard-coded configuration.** Camera params, thresholds, limits go in config files.
- **Simulate before flying.** New capabilities must be validated in simulation before physical deployment.
