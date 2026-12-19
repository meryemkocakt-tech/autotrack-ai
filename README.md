# AutoTrack AI

Software for a small-scale autonomous vehicle built on the OpenZeka Jetson AGX Orin kit (F1TENTH-based, ROS 2 Foxy). The car follows lanes, recognizes traffic signs, lights and pedestrians, passes road works through the side lane and parks in a bay.

Semester project by a team of four, Istanbul Kültür University, Computer Engineering, Fall 2026.

<table align="center"><tr>
<td><img src="docs/media/car-track.gif" alt="The car driving autonomously on the test track" width="200"></td>
<td><img src="docs/media/ds-screenshot.png" alt="Driver Station: stop sign detected, car waiting" width="560"></td>
</tr></table>
<p align="center"><em>Left: the car on the test track. Right: the <a href="https://github.com/meryemkocakt-tech/driver-station">Driver Station</a> app as the car stops for a stop sign.</em></p>

## Highlights

- **7 ROS 2 nodes** on a Jetson AGX Orin: lane detection, object detection, LiDAR obstacle detection, decision engine, speed limiter, telemetry and a bridge to the desktop app.
- **Object detection** with YOLOv8n exported to TensorRT FP16, 12 classes (traffic signs, lights, pedestrians), ~13 FPS on the Jetson.
- **Decision engine** as a finite state machine at ~20 Hz that explains every decision it makes.
- **Layered safety:** speed limiter, joystick deadman and priority mux; no component can command the motor directly.
- **320+ automated tests**; the decision logic runs without ROS, so recorded track runs can be replayed offline.
- **Driver Station**: an Electron app that turned terminal-only track sessions into one-click start/stop with live insight.

## Architecture

Seven ROS 2 nodes, communicating over topics:

```
ZED2 camera ──► lane_node ─────── /lane_error ─────────────┐
            └─► detector_node ─── /autotrack/detections ───┤
LiDAR ────────► obstacle_node ─── /autotrack/obstacle ─────┤
Joystick ───────────────────────── /joy ───────────────────┤
Driver Station ─► ds_bridge_node ─ /autotrack/ds_control ──┤
                                                           ▼
                                                    decision_node
                                                           │ /drive_raw
                                                           ▼
                                                 speed_limiter_node
                                                           │ /drive
                                                           ▼
                                   ackermann_mux (joystick has priority) ──► VESC
telemetry_node: records every run to CSV
```

| Module | Path | What it does |
|---|---|---|
| Lane detection | `src/perception/lane_node.py` | Lane offset and heading from the ZED2 image |
| Object detection | `src/perception/detector_node.py` | YOLOv8n + TensorRT FP16, 12 classes (signs, lights, pedestrian) |
| Obstacle | `src/perception/obstacle_node.py` | Distance to the obstacle ahead from LiDAR |
| Decision engine | `src/decision/` | Finite state machine at ~20 Hz: DRIVE, SLOW_DOWN, STOP, ROAD_WORK, AVOID_OBSTACLE, PARK. Publishes the reason for every decision |
| Control | `src/control/` | PID steering, speed limiter |
| Telemetry | `src/telemetry/` | CSV log of every run |
| Driver Station bridge | `src/bridge/` | ROS ↔ HTTP bridge for the desktop app |
| Driver Station | `driver_station/` | Electron app: enable/disable, live camera, decision reasons, battery, run logs. Also available as a standalone repo: [driver-station](https://github.com/meryemkocakt-tech/driver-station) |

Topic and message formats: [`docs/interfaces.md`](docs/interfaces.md). Hardware, calibration and track-day procedure: [`docs/hardware.md`](docs/hardware.md).

## Decision engine

The decision engine ([`src/decision`](src/decision)) turns everything the perception nodes report into one command: speed and steering. It is a finite state machine evaluated ~20 times per second.

```mermaid
stateDiagram-v2
    [*] --> STOP
    STOP --> DRIVE: start command
    DRIVE --> SLOW_DOWN: crossing / speed sign, obstacle approaching
    SLOW_DOWN --> DRIVE: reason cleared
    DRIVE --> STOP: stop sign, red light, pedestrian, obstacle too close
    STOP --> DRIVE: reason cleared (stop sign: after 3 s)
    DRIVE --> ROAD_WORK: road-work sign
    ROAD_WORK --> AVOID_OBSTACLE: shift into side lane
    AVOID_OBSTACLE --> DRIVE: back in own lane
    DRIVE --> PARK: parking sign passed
    PARK --> STOP: parked
```

Rules are checked in a fixed priority order, so safety always wins:

1. Joystick LB held → manual control
2. Driver Station disable → stop
3. Any stop reason (obstacle too close, red light, stop sign, pedestrian in the lane, lane lost) → stop
4. Parking or lane-change manoeuvre in progress → continue it
5. Any slow-down reason → slow down
6. Otherwise → drive

Every decision is published together with its **reasons** (for example `STOP | dur levhasi: 3 sn bekleniyor`), logged to CSV and shown in the Driver Station. "Why did the car stop?" always has an answer in the data. The state machine itself is plain Python with no ROS dependency: it is unit-tested directly and recorded track runs can be replayed through it offline.

## Running on the Jetson

```bash
# 1. Sensors and motor driver (OpenZeka bringup), once per boot
ros2 launch f1tenth_stack bringup_launch.py

# 2. AutoTrack nodes
cd ~/autotrack-ai && ./scripts/start_autotrack.sh
```

Or use the Driver Station app, which does both with one button. Settings live in [`configs/autotrack.yaml`](configs/autotrack.yaml).

## Tests

```bash
python3 -m pytest -q
```

The decision engine, perception helpers, control and telemetry are plain Python and run without ROS.

## Development process

- **Interface contract first.** Topics and message formats were fixed in [`docs/interfaces.md`](docs/interfaces.md), so all four of us could build our modules in parallel.
- **Pull requests only.** Nothing went to `main` directly. Every change came as a PR, was reviewed by a teammate, passed the automated tests and was tried on the car on the track before the integration lead merged it.
- **Decisions from data.** Each run's telemetry CSV and logs were analysed after track sessions; tuning changes referenced the run they came from.

## Status

The configuration in `main` is the one used in the final presentation (December 2026): planned parking with ZED odometry, curve gain off, road-work pass triggered by the sign only.

Merged after the presentation and **not tested on the track**:
- Stage4 detection model with separate `sign_speed_20` / `sign_speed_30` classes (#65, #68)
- Lower speeds: drive 0.25, slow 0.22 (#67)
- Ramp handling (#59)

## Team

| | Role |
|---|---|
| Meryem Nur Koçak | Decision engine, integration, Driver Station |
| Esma Eröz | Hardware, PID control, testing |
| Şevval Boyraz | Lane and obstacle perception, road-work pass |
| Meryem Betül Abdulrahman | Object detection model |
