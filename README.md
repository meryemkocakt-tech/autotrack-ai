# AutoTrack AI

Software for a small-scale autonomous vehicle built on the OpenZeka Jetson AGX Orin kit (F1TENTH-based, ROS 2 Foxy). The car follows lanes, recognizes traffic signs, lights and pedestrians, passes road works through the side lane and parks in a bay.

Semester project, Istanbul Kültür University, Computer Engineering, Fall 2026.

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
