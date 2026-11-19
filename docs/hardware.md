# AutoTrack AI – Vehicle Hardware & Setup

Platform: OpenZeka MARC autonomous vehicle kit (F1TENTH-based software stack).
Maintainer: Meryem Esma Eröz (WP1 – Hardware & Vehicle Control)
Last verified: 14 October 2026 (first successful joystick drive, M1)
Last updated: 19 November 2026 (autonomous buttons resolved: hold RB; Wi-Fi hotspot connection; ZED frame rate; charger fault; restart pitfalls)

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
| Drive | 3S 11.1 V LiPo (replacement, Nov 2026) | XT90 (under chassis) | VESC → motor + steering servo |

> The original DXF 3S 5200 mAh swelled in November 2026 and was retired. A swollen LiPo must never be charged or used again.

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
- `SHORT ERR` = the charger sees a short on the main output. Find the faulty part in this order (19 Nov 2026):
  1. Nothing connected, hold Start → `CONNECTION BREAK` is normal; `SHORT ERR` here means the **charger** is faulty.
  2. Only the main lead plugged into the charger, its far end free → `CONNECTION BREAK` = lead OK; `SHORT ERR` = **lead** is shorted.
  3. Lead OK but `SHORT ERR` with a battery → check the battery plug/adapter; if two different batteries give the same error (even at 1.0 A), the **charger** is faulty.
  > 19 Nov 2026: steps 1–2 passed, but both the 4S and a new battery gave `SHORT ERR` even at 1.0 A → charger treated as faulty, not used until replaced.
- Never leave a charging LiPo unattended; stop immediately if it gets hot or swells.
- Do not run the 4S below ~20 % on the power box display.

### Battery rules (after the swollen 3S)

- **Unplug the 3S after every session.** Left connected, the VESC slowly drains it below a safe voltage.
- Never discharge below **3.5 V per cell** (3S: 10.5 V, 4S: 14.0 V). Stop driving when the car slows down noticeably.
- If the batteries will not be used for more than 2–3 days, charge/discharge them in **STORAGE** mode (≈ 3.8 V per cell).
- Let a battery cool down before charging it after a drive.
- Check for swelling before every charge: a battery that is puffy or no longer lies flat is retired.

---

## 3. Accessing the Jetson

DisplayPort→HDMI adapter, micro-USB (192.168.55.1) and USB-C all failed. **Ethernet + SSH works.**

1. Connect Jetson to the laptop with an Ethernet cable.
2. On Windows, enable Internet Connection Sharing (ICS) from the Wi-Fi adapter to the Ethernet adapter (laptop becomes `192.168.137.1`).
   If the laptop switches to another Wi-Fi network (e.g. a phone hotspot), ICS must be disabled and re-enabled on the new adapter.
3. Find the Jetson IP (`arp -a` on Windows, or `hostname -I` on the Jetson). Last known: `192.168.137.48` (may change).
4. In PowerShell, use the full path (plain `ssh` may open an "choose an app" dialog):
   ```powershell
   C:\Windows\System32\OpenSSH\ssh.exe nvidia@192.168.137.48
   ```
   Kit default credentials (not stored in this repo).
5. If IPv4 does not work, use the link-local IPv6 fallback: `ssh.exe nvidia@fe80::f010:db33:ecb6:f871%17` (the `%17` is the laptop's Ethernet interface number and may differ).

### Jetson clock

The Jetson has no working real-time clock battery and boots with a wrong date, which breaks `git`, `apt` and `pip` (TLS errors). Set it after every boot:

```bash
sudo date -s "2026-11-16 10:00:00"
```

### Wi-Fi (phone hotspot), used since 19 Nov

The Jetson joins the team phone hotspot and gets `172.20.10.9` (may change). From Windows:

```powershell
C:\Windows\System32\OpenSSH\ssh.exe nvidia@172.20.10.9
```

Every new terminal tab is a **Windows** shell until you run `ssh` (prompt `PS C:\...>` or `C:\...>`); ROS commands only work after the prompt shows `nvidia@ubuntu`. In each Jetson shell:

```bash
source /opt/ros/foxy/setup.bash
source ~/marc-ros2-updated/install/setup.bash
source ~/autotrack_deps/install/setup.bash
cd ~/autotrack-ai
```

Copy files to the laptop from a **Windows** shell, not from the Jetson: `C:\Windows\System32\OpenSSH\scp.exe -r nvidia@172.20.10.9:~/autotrack_logs .`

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
| Start autonomous | **Start** (button 9) | Press **once**; latched by our `decision_node` (`configs/autotrack.yaml` → `joystick.start_button: 9`) |
| Autonomous deadman | **RB** (button 5) | **Must be held for the whole autonomous drive**; release = stop |

F710 D-mode button numbers (verified on `/joy`, 19 Nov): X=0, A=1, B=2, Y=3, LB=4, RB=5, LT=6, RT=7, Back=8, Start=9.

**Rule (19 Nov 2026): press Start once, then hold RB for the whole autonomous drive. Release RB = stop. LB = manual takeover.**

Why: `joy_teleop.yaml` has a `default` block without a deadman (scale 0). While no deadman button is held it publishes `/teleop` with speed 0 at 20 Hz (`autorepeat_rate`), and `/teleop` has mux priority 100 over our `/drive` (10). The `autonomous_control` block (deadman RB) publishes to `/dev/null`, so holding RB only silences the `default` stream and lets `/drive` through. Measured: `/teleop` ≈ 19.6 Hz while no button is held. Earlier "Start must be held" observations were the same effect (Start is not a deadman; the hold only mattered by accident).

Note: while RB is released the car stands still but `decision_node` may still be in DRIVE and keep computing steering (see the PID integral note in §8).

**NFR-04 status:** manual speed is limited to 1 m/s by the teleop scale. Autonomous commands are limited to **0.6 m/s** by `speed_limiter_node` (`src/control/speed_limiter_node.py`, parameter `max_speed`), which also replaces NaN/inf speed or steering with 0.

### Autonomous command chain

`decision node` → `/drive_raw` → `speed_limiter_node` → `/drive` (mux priority 10) → `ackermann_mux` (+ `/teleop` priority 100) → `/ackermann_cmd` → VESC

The joystick always has priority: pressing LB during autonomous driving takes over immediately (FR-03).

### Steering limits (measured)

| | Commanded max | Real max (servo clipping) | Min turning radius |
|---|---|---|---|
| Left | 0.34 rad | ≈ 0.31 rad | ≈ 0.77 m |
| Right | 0.34 rad | ≈ 0.26 rad | ≈ 0.93 m |

The VESC log line `servo command value (0.94) above maximum limit (0.85), clipping` is this clipping (full left command); it is harmless.

Sign convention: steering **positive = left**. Right turns are weaker, so curves must be designed for the right-hand limit.

### Test track geometry (rebuilt 12 Nov 2026)

| Item | Value |
|---|---|
| Tape width | 5.5 cm |
| Lane width, inner edge to inner edge | **≈ 62 cm everywhere, including curves** (measured 12 Nov; the plan said 60 cm) |
| Lane width, tape centre to tape centre | **67.5 cm** (`LANE_M = 0.675`, measured with a tape measure on 12 Nov; calibrated camera: 67.7 cm) |
| Curve radius (lane centre) | ≥ 1.0 m, 1.2–1.5 m preferred |

### ZED frame rate

`~/marc-ros2-updated/src/zed-ros2-wrapper/zed_wrapper/config/common.yaml` (and its copy under `install/zed_wrapper/share/...`): `grab_resolution: HD720`, `grab_frame_rate: 15`, `pub_frame_rate: 15.0`. HD720 supports 30/60 Hz. On 19 Nov we tried 30 Hz: the camera delivered ≈ 28 Hz, but `lane_node` disappeared silently (no `/lane_error` publisher, no error in the log). Reverted to 15 Hz → `/lane_error` ≈ 14 Hz again. Do not raise the frame rate until `lane_node` can keep up (skip frames or speed up processing). Backup of the original file on the Jetson: `~/zed_common_yedek.yaml`. Detector at 15 Hz camera: `/autotrack/detections` 15.0 Hz.

Camera calibrated on 12 Nov (±2 cm, ≈ 50 ms per frame). `/lane_error`: positive = lane centre is to the **right** of the car.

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

### Autonomous run (19 Nov procedure)

1. Bringup in its own tmux session (survives SSH drops):
   ```bash
   tmux new -s bringup
   ros2 launch f1tenth_stack bringup_launch.py   # after the three source lines
   ```
   Leave with `Ctrl+B`, then `D`. Check later with `tmux ls`.
   **A green bar at the bottom of the terminal means you are inside the bringup session. Do not press `Ctrl+C` there** – it stops VESC, LiDAR and joystick (`vesc_driver_node: process has died`). Leave with `Ctrl+B`, `D` instead.
2. `./scripts/start_autotrack.sh` (stop: `./scripts/stop_autotrack.sh`).
3. Check every node exists **exactly once**:
   `ros2 node list | grep -E "obstacle|lane|decision|vesc|sllidar|joy"`
4. Live parameters reset on every restart: e.g. `ros2 param set /decision_node Kd 0.1`.
5. Start once, hold RB. `ros2 topic echo /autotrack/reasons` shows why the car is not moving (`basla komutu bekleniyor`, `engel bilgisi gelmiyor`, ...).

### Recording a test drive

Use `record.sh` (in the repo). It runs `ros2 bag record` with `nohup`, so the recording survives an SSH drop, records the compressed camera topic instead of raw images, and refuses to start if the disk is more than 85 % full.

```bash
./record.sh pid_kp15            # start
pkill -INT -f "ros2 bag record" # stop (always with -INT so the bag is closed properly)
```

Raw ZED images filled the internal storage to 100 % in a 16-minute recording and caused ≈ 531 s of sensor gaps. After each session, copy the bags to a laptop with `scp` and delete them from the Jetson (`df -h` to check).

### Shutdown

1. `Ctrl+C` on the launch.
2. Unplug the 3S (drive battery) – **always**, see battery rules.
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
| `SL_RESULT_OPERATION_TIMEOUT`, sllidar process dies | User not in `dialout` group / quick relaunches | `sudo usermod -aG dialout nvidia`, new SSH session; wait before relaunching |
| Disk 100 % full, sensors stall in recording | Raw camera images in `ros2 bag` | Record compressed topics (`record.sh`), delete old bags |
| SSH drops while driving, recording stops | Recording tied to SSH session | Start recording with `nohup` (`record.sh`) |
| `git pull` / `apt` TLS or certificate errors | Jetson clock wrong | `sudo date -s "..."` |
| PowerShell `ssh` opens "choose an app" | Broken `ssh` alias on Windows | Use `C:\Windows\System32\OpenSSH\ssh.exe` |
| Old nodes keep ports busy | Previous launch not fully closed | `ps aux \| grep -E "sllidar\|vesc_driver\|joy_node\|zed_wrapper"`, then `pkill -f <name>` |
| Car does not drive, reasons `basla komutu bekleniyor` | Start not pressed after a restart, or RB not held | Press Start once, hold RB |
| Reasons `engel bilgisi gelmiyor`, `obstacle_node` missing, some nodes listed twice | AutoTrack restarted before the previous one had stopped | `./scripts/stop_autotrack.sh`, then `pkill -f` each remaining node (`decision_node`, `lane_node`, `obstacle_node`, `telemetry_node`, `detector_node`, `speed_limiter`, `ds_bridge`), check `ros2 node list`, start once |
| `/lane_error` "does not appear to be published", `lane_node` gone | Camera rate raised to 30 Hz | Back to 15 Hz (see §5 ZED frame rate) |
| `git merge` on the Jetson does nothing / "Please tell me who you are" | No git identity on the Jetson | `git -c user.name="jetson" -c user.email="jetson@autotrack.local" merge --no-edit <branch>`; always check `git log --oneline -1` afterwards |
| Charger `SHORT ERR` | Lead, plug or charger | See §2 Charging |

---

## 8. Known Issues / TODO

- [ ] `joy_node` runs twice (once in `start_teleop.sh`, once in the launch file) → remove the line from the script.
- [ ] Both ZED and `vesc_to_odom` publish the `odom → base_link` TF → disable one before localization work.
- [x] RPLidar startup timeout → `dialout` group.
- [x] Software speed limit for autonomous mode (NFR-04) → `speed_limiter_node`, 0.6 m/s.
- [ ] Jetson clock resets at boot → set manually (see §3); consider NTP over the shared connection.
- [x] RB must be held for autonomous driving; Start = button 9 (19 Nov, see §5).
- [ ] PID integral keeps growing while RB is released (decision still DRIVE): 19 Nov steering crept 0.13 → 0.31 rad in 44 s. `i_max` limit added in `pid_controller.py` (PR `esma/pid-windup`); `decision_core` should pass `integrate=False` when the car is not moving.
- [ ] ZED 30 Hz blocked by `lane_node` (see §5).
- [ ] Replace or repair the G.T.Power charger (19 Nov `SHORT ERR`).
- [ ] Wi-Fi connection on the Jetson (`sudo nmcli device wifi connect "<SSID>" password "<PASS>"`) for cable-free operation.
- [ ] Review `autonomous.sh`, `collect_data.sh`, `model_trainer.ipynb`.
- [ ] Update battery info in the SRS.
