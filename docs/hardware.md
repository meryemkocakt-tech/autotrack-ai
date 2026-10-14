# AutoTrack AI – Vehicle Hardware & Setup

Platform: OpenZeka MARC autonomous vehicle kit (F1TENTH-based software stack).
Maintainer: Meryem Esma Eröz (WP1 – Hardware & Vehicle Control)
Last verified: 14 October 2026 (first successful joystick drive, M1)

---

## 1. Hardware Inventory (FR-01)

| Component | Model / Details | Notes |
|---|---|---|
| Compute | NVIDIA Jetson AGX Orin | L4T R35.1.0 = JetPack 5.0.2 (CUDA 11.4, TensorRT 8.4) |
| OS / Middleware | Ubuntu 20.04.5 LTS, ROS 2 Foxy | |
| Chassis | Traxxas RC short-course | Wheelbase ≈ 0.25 m |
| Motor controller | VESC 6 MK6 (`60_MK6`), firmware 6.0 | USB ID `0483:5740`, also drives steering servo |
| Stereo camera | Stereolabs ZED 2, S/N 28906639 | Camera FW 1523, sensors FW 776, ZED SDK 3.8.2 |
| LiDAR | Slamtec RPLidar S1, S/N E948EDF8C3E49BD5A2E199F3789F441F | FW 1.29, HW rev 18, CP2102 USB-UART, DenseBoost 9 kHz, 10 Hz, 40 m |
| IMU | SparkFun 9DoF (`SFE_9DOF-D21`) | Detected but **not launched** by bringup (ZED 2 has its own IMU) |
| Joystick | Logitech F710 (wireless, USB receiver) | Must be in **D mode** (see §5) |
| Power box | OpenZeka, LCD battery % display | Side labels: 16V / RESET / 12V; RESET = power-on push button |

Jetson ports: DC power, Ethernet, 2× USB-A, DisplayPort, micro-USB, USB-C. **No HDMI.**

---

## 2. Power System

The vehicle has **two independent battery lines**:

| Line | Battery | Connector | Feeds |
|---|---|---|---|
| Compute | Power Plant PEAK 4S 14.8 V 5000 mAh LiPo | Deans (T-plug) + white balance lead | Power box → Jetson + sensors |
| Drive | DXF 3S 11.1 V 5200 mAh LiPo | XT90 (under chassis) | VESC → motor + steering servo |

> Note: The SRS states "16.8 V 3400 mAh battery" – this is incorrect and should be updated to the table above.

### Charging (G.T.Power C6D mini, 6 A / 60 W)

Select **PROGRAM MEMORY → LiPo[0] → BALANCE**, then set:

| Battery | Mode | Current | Voltage | Full at |
|---|---|---|---|---|
| 4S Power Plant | LiPo BALANCE | 3.5 A | 14.8 V (4S) | 16.8 V |
| 3S DXF | LiPo BALANCE | 4.0 A | 11.1 V (3S) | 12.6 V |

- Connect **both** the main lead (XT60 → Deans adapter for the 4S) **and** the balance lead.
- Hold **Start** → confirm `R: xSER / S: xSER` match → Start again. Screen must show **BAL** while charging.
- **Inc / Dec** cycle status pages (per-cell voltages) without interrupting the charge. Cells should stay within 0.1 V of each other.
- Make sure the battery type is **LiPo**, not LiFe (LiFe will undercharge).
- `CONNECTION BREAK` = main lead not connected or loose.
- Never leave a charging LiPo unattended; stop immediately if it gets hot or swells.
- Do not run the 4S below ~20 % on the power box display.

---

## 3. Accessing the Jetson

DisplayPort→HDMI adapter, micro-USB (192.168.55.1) and USB-C all failed. **Ethernet + SSH works.**

1. Connect Jetson to the laptop with an Ethernet cable.
2. On Windows, enable Internet Connection Sharing (ICS) from the Wi-Fi adapter to the Ethernet adapter.
3. Find the Jetson IP (`arp -a` on Windows, or `hostname -I` on the Jetson). Last known: `192.168.137.48` (may change).
4. `ssh nvidia@<IP>` – kit default credentials (not stored in this repo).

xrdp is installed: Windows Remote Desktop (`mstsc`) to the same IP gives a full desktop.
`ros2 node list` may show stale results; run `ros2 daemon stop && ros2 daemon start` to refresh.

---

## 4. Software Stack

Workspace on the Jetson: `~/marc-ros2-updated` (no README provided by the vendor).

| File | Purpose |
|---|---|
| `start_teleop.sh` | Checks devices, starts `joy_node`, launches `f1tenth_stack bringup_launch.py` |
| `start_teleop1.sh` | Identical copy of `start_teleop.sh` |
| `autonomous.sh`, `collect_data.sh`, `model_trainer.ipynb` | Vendor autonomy / data collection (not yet reviewed) |

### Bringup nodes

`joy` → `joy_teleop` → `ackermann_mux` → `ackermann_to_vesc_node` → `vesc_driver_node` → motor / servo

Also launched: `vesc_to_odom_node`, `static_transform_publisher` (base_link → laser: x 0.27 m, z 0.11 m), ZED 2 wrapper, RPLidar S1 (`sllidar_s1_launch.py`). Disabled: `throttle_interpolator`, Hokuyo `urg_node`.

`ackermann_mux` priorities: joystick (`/teleop`) = 100, navigation (`/drive`) = 10. Timeout 0.2 s.

### Device mapping (udev rules in `/etc/udev/rules.d/`)

| Device | Stable path | Rule |
|---|---|---|
| VESC | `/dev/sensors/vesc` → `ttyACM*` | `99-vesc.rules` (`0483:5740`, mode 0666) |
| F710 (D mode) | `/dev/input/joypad-f710` → `js0` | `99-joypad-f710.rules` (`046d:c219`) |
| RPLidar | `/dev/ttyUSB0` | `99-rplidar.rules`, `99-slabs.rules` |
| IMU | `/dev/ttyACM0` (varies) | none |

The VESC only appears after the **drive battery (DXF)** is connected. Because of the udev symlink, ttyACM ordering does not matter.

---

## 5. Configuration Values

### `f1tenth_stack/config/vesc.yaml` (FR-02 calibration)

| Parameter | Value | Meaning |
|---|---|---|
| `speed_to_erpm_gain` | 4614.0 | m/s → electrical RPM |
| `steering_angle_to_servo_gain` | -1.2135 | rad → servo position (sign = direction) |
| `steering_angle_to_servo_offset` | 0.5304 | **Steering center trim** |
| `servo_min` / `servo_max` | 0.15 / 0.85 | Mechanical steering limits |
| `speed_max` | 23250 erpm | Hard ceiling ≈ 5 m/s |
| `current_max` | 100 A | |
| `port` | `/dev/sensors/vesc` | |

Verified on 14 Oct: forward/reverse direction, steering direction and steering center are all correct with these values.

### `f1tenth_stack/config/joy_teleop.yaml`

| Control | F710 (D mode) | Mapping |
|---|---|---|
| Deadman (manual drive) | **LB** (button 4) | Must be held; release = stop |
| Throttle | Left stick vertical (axis 1) | scale 1.0 → max **1 m/s** |
| Steering | Right stick horizontal (axis 2) | scale 0.34 rad → max ≈ 19.5° |
| Autonomous enable | RB (button 5) | Reserved for WP4/WP7 |

**NFR-04 status:** manual speed is limited to 1 m/s by the teleop scale. Autonomous commands on `/drive` are only limited by VESC `speed_max` (≈ 5 m/s) – a software limit for autonomous mode still needs to be added.

---

## 6. Driving Procedure (Teleop)

1. First test with the car on a box, **wheels off the ground**.
2. Connect the 4S to the power box, press RESET to power on, wait for Jetson boot.
3. Connect the DXF to the XT90 (VESC powers up).
4. Check: `ls -l /dev/sensors/` → `vesc` must exist.
5. F710: switch on the back set to **D**, MODE LED **off**.
6. Run inside tmux so the drive keeps running if SSH drops:
   ```bash
   tmux
   cd ~/marc-ros2-updated && ./start_teleop.sh
   ```
   Detach: `Ctrl+B`, `D` · Re-attach: `tmux attach`
7. Confirm in the log: `Connected to VESC with firmware version 6.0`, `Opened joystick: Logitech Logitech Cordless RumblePad 2`, `SLLidar health status : OK`.
8. Wiggle both sticks once (initial values can read -32767 until moved), then hold **LB** and drive.
9. Stop: release LB → `Ctrl+C`.

### Shutdown

1. `Ctrl+C` on the launch.
2. Unplug the DXF (drive battery).
3. `sudo shutdown now` → wait until the fan stops → switch off the power box → unplug the 4S.

The Jetson does not auto-start after `shutdown`; power must be removed and re-applied.

---

## 7. Troubleshooting Log

| Symptom | Cause | Fix |
|---|---|---|
| `Device not found: IMU or VESC` | Drive battery not connected → VESC absent | Connect DXF |
| F710 shows as "Gamepad F710" in `jstest` | Controller in X mode (axis 2 = LT trigger → full steering lock) | Set switch to **D** (name becomes "Cordless RumblePad 2"), re-plug receiver |
| `jstest` works but `/joy` has no messages | User `nvidia` not in `input` group; ROS `joy` reads `/dev/input/event*` | `sudo usermod -aG input nvidia`, open a **new** SSH session, relaunch |
| No `Connected to VESC` line, wheels don't move, `vesc_driver_node` ignores Ctrl+C | VESC hung after previous session | `Ctrl+C`, unplug DXF 5–10 s, re-plug, relaunch |
| `SL_RESULT_OPERATION_TIMEOUT`, sllidar process dies | Intermittent on quick relaunches (does not affect teleop) | Wait before relaunching / re-plug LiDAR USB – under investigation |
| Old nodes keep ports busy | Previous launch not fully closed | `ps aux \| grep -E "sllidar\|vesc_driver\|joy_node\|zed_wrapper"`, then `pkill -f <name>` |

---

## 8. Known Issues / TODO

- [ ] `joy_node` runs twice (once in `start_teleop.sh`, once in the launch file) → remove the line from the script.
- [ ] Both ZED and `vesc_to_odom` publish the `odom → base_link` TF → disable one before localization work.
- [ ] RPLidar intermittent startup timeout.
- [ ] Software speed limit for autonomous mode (NFR-04).
- [ ] Jetson clock may be wrong (file dates show 2022) → can break `apt`/`pip` TLS.
- [ ] Wi-Fi connection on the Jetson (`sudo nmcli device wifi connect "<SSID>" password "<PASS>"`) for cable-free operation.
- [ ] Review `autonomous.sh`, `collect_data.sh`, `model_trainer.ipynb`.
- [ ] Update battery info in the SRS.
