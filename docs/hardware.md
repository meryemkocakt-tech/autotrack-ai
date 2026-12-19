# AutoTrack AI – Vehicle Hardware & Setup

Platform: OpenZeka MARC autonomous vehicle kit (F1TENTH-based software stack).
Maintainer: Meryem Esma Eröz (WP1 – Hardware & Vehicle Control)
Last verified: 14 October 2026 (first successful joystick drive, M1)
Last updated: 3 December 2026 evening (turning circle measured, front-wheel play, speed depends on battery, /odom confirmed constant, new troubleshooting rows; earlier on 3 Dec: speed calibration measured, motor start limit, IMU topic; earlier: LiDAR–bumper measured; settings validated on track 3/3 laps; restart/reboot procedure; overtaking geometry, lane width settings; measured vehicle dimensions; proven startup checklist; LiDAR/VESC/ROS-daemon startup failures; corrected turning radius; track rebuilt)

---

## 1. Hardware Inventory (FR-01)

| Component | Model / Details | Notes |
|---|---|---|
| Compute | NVIDIA Jetson AGX Orin | L4T R35.1.0 = JetPack 5.0.2 (CUDA 11.4, TensorRT 8.4) |
| OS / Middleware | Ubuntu 20.04.5 LTS, ROS 2 Foxy | |
| Chassis | Traxxas RC short-course | Wheelbase **0.35 m** (measured 23 Nov; earlier estimate 0.25 m was wrong) |
| Motor controller | VESC 6 MK6 (`60_MK6`), firmware 6.0 | USB ID `0483:5740`, also drives steering servo |
| Stereo camera | Stereolabs ZED 2, S/N 28906639 | Camera FW 1523, sensors FW 776, ZED SDK 3.8.2 |
| LiDAR | Slamtec RPLidar S1, S/N E948EDF8C3E49BD5A2E199F3789F441F | FW 1.29, HW rev 18, CP2102 USB-UART, DenseBoost 9 kHz, 10 Hz, 40 m |
| IMU | SparkFun 9DoF (`SFE_9DOF-D21`) | Detected but **not launched** by bringup (ZED 2 has its own IMU) |
| Joystick | Logitech F710 (wireless, USB receiver) | Must be in **D mode** (see §5) |
| Power box | OpenZeka, LCD battery % display | Side labels: 16V / RESET / 12V; RESET = power-on push button |

### Vehicle dimensions (measured 23 Nov 2026)

| Dimension | Value |
|---|---|
| Length (bumper to rear) | 56 cm |
| Width (outside of wheels) | 29 cm |
| Wheelbase (axle to axle) | 35 cm |
| Front overhang (front axle to bumper) | 10 cm |
| LiDAR to front bumper | **13 cm** (LiDAR centre to bumper tip, measured 26 Nov; the earlier TF-based estimate was 18 cm) |
| Ground clearance (lowest point) | 4 cm |
| LiDAR scan plane above floor | **18 cm** |
| ZED lens centre above floor | **28 cm** |

Consequence: the LiDAR only sees objects that reach above 18 cm. **Every obstacle prop (boxes, cones, road-works marker) must be at least 25 cm tall** (margin for pitch while driving), matte, not shiny or transparent.

Jetson ports: DC power, Ethernet, 2× USB-A, DisplayPort, micro-USB, USB-C. **No HDMI.**

---

## 2. Power System

The vehicle has **two independent battery lines**:

| Line | Battery | Connector | Feeds |
|---|---|---|---|
| Compute | Power Plant PEAK 4S 14.8 V 5000 mAh LiPo | Deans (T-plug) + white balance lead | Power box → Jetson + sensors |
| Drive | 3S 11.1 V LiPo (replacement, Nov 2026) | XT90 (under chassis) | VESC → motor + steering servo |

> The original DXF 3S 5200 mAh swelled in November 2026 and was retired. A swollen LiPo must never be charged or used again.

> Which is which: the **4S feeds the Jetson and sensors**, the **3S feeds the VESC (motor and steering)**. The Jetson can be switched on with only the 4S (e.g. for git work); the car can only move when the 3S is connected **and its plug is pushed fully home**. On 23 Nov a 3S plug that looked connected but was not fully seated left the VESC without power: `/dev/sensors/vesc` existed but `/sensors/core` published nothing.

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

Another phone's hotspot can be used if its name and password are set to the team hotspot's, or after adding it once on the Jetson while connected (`sudo nmcli connection add type wifi con-name yedek ssid "<SSID>" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "<PASS>"`). The IP will differ (Android hotspots usually give `192.168.x.x`): read it from the phone's connected-devices list. Never write the password into the repo.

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

### Speed calibration (FR-02, measured 2 Dec 2026)

Method: car on the floor, 1 m run-up, then a 2 m measured stretch timed with a phone; command sent with `ros2 topic pub -r 20 /drive ...` while **RB** was held (without RB the `/teleop` zeros alternate with the command on `/ackermann_cmd` and the motor stutters). 3S at 12.6 V.

| Command (m/s) | `/commands/motor/speed` (erpm) | 2 m time | Real speed (m/s) |
|---|---|---|---|
| 0.20 | 923 | 4.98 s, 4.84 s | 0.40–0.41 |
| 0.25 | 1154 | 4.57 s | 0.44 |
| 0.30 | 1384 | 2.81 s | 0.71 |

With the gain set to **1945** (the value that makes 0.30 command = 0.30 m/s), wheels lifted:

| Command | erpm | Wheels |
|---|---|---|
| 0.30 | 583 | do not turn |
| 0.40 | 778 | do not turn |
| 0.45 | 875 | do not turn |
| 0.50 | 972 | turn |

Findings:
- The ROS conversion is correct (`erpm = 4614 × command`, offset 0). The kit's default gain is simply not this car's: at 0.30 the car is 2.4× faster than commanded.
- **The motor does not start below ≈ 900 erpm**, whatever the gain. The slowest real speed is ≈ 0.4 m/s. Speed does not scale linearly near this limit (0.20 and 0.25 differ by 0.04 m/s, 0.25 → 0.30 jumps by 0.27 m/s); this explains the "0.2 and 0.3 drive the same" observation of 30 Nov.
- **Decision: the gain stays at 4614.** With 1945 every decision speed (0.20–0.30) would be below the start limit and the car would not move; re-tuning all speeds, PID and the manoeuvre distances is not possible before the presentation. Speed commands are therefore in "kit units", not m/s; the table above converts them.
- Minimum commands raised from 0.20 to **0.25** (923 → 1154 erpm, 28 % margin) so the motor also starts on a low battery, on the ramp or on the road-work patches: `curve_min_speed` (speed limiter, Esma) and `SPEED_SLOW`, `SPEED_PARK`, `MOTOR_MIN_SPEED` (decision, Meryem Nur).
- `REAL_SPEED_MPS` / `yedek_hiz_mps` (0.86) is higher than the measured speeds; left unchanged before the presentation because the manoeuvre distances were tuned with it.
- **3 Dec 2026, full batteries:** the same 0.25 command gave ≈ **0.72 m/s** (turning-circle test below, 2 directions agree: 0.72 and 0.72 m/s), against 0.44 m/s on 2 Dec. The real speed follows the battery charge, not the command. In the 3 Dec telemetry `/odom` reads 0.86 for every command from 0.25 to 0.30 (runs 15:08, 15:16, 15:31). Together with the §8 `/odom` note this means the VESC speed loop does not hold the commanded speed at these erpm: the slow-down states (`SLOW_DOWN`, curve slow-down) change the command but not the real speed. To be confirmed: `/sensors/core` speed and duty at 0.25 / 0.30 / 0.40 with wheels lifted, and a timed 3 m run at 0.25 and 0.30.
- Backups made on the Jetson before the test: `~/vesc_yedek_2aralik.yaml`, `~/vesc_install_yedek_2aralik.yaml`. Both `vesc.yaml` copies (src and install) are read; bringup uses the install copy.

### IMU (FR-04 bridge)

ZED 2 IMU on `/zed2/zed_node/imu/data` (`sensor_msgs/Imu`, orientation fused). The camera is mounted pitched ≈ 2.9° (`Rotation: {0, -2.865, 0}` in the ZED log); `kopru.py` zeroes the pitch at startup, so start the car on flat ground. Pitch for checking: `ros2 topic echo /autotrack/kopru_egim` (degrees, + = nose up). The VESC IMU (`/sensors/imu`) is not used.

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

Why: `joy_teleop.yaml` has a `default` block without a deadman (scale 0). While no deadman button is held it publishes `/teleop` with speed 0 at 20 Hz (`autorepeat_rate`), and `/teleop` has mux priority 100 over our `/drive` (10). The `autonomous_control` block (deadman RB) publishes to `/dev/null`, so holding RB only silences the `default` stream and lets `/drive` through. Measured: `/teleop` ≈ 19.6 Hz while no button is held.

Note: while RB is released the car stands still but `decision_node` may still be in DRIVE and keep computing steering (see the PID integral note in §8).

**NFR-04 status:** manual speed is limited to 1 m/s by the teleop scale. Autonomous commands are limited to **0.6 m/s** by `speed_limiter_node` (`src/control/speed_limiter_node.py`, parameter `max_speed`), which also replaces NaN/inf speed or steering with 0.

### Autonomous command chain

`decision node` → `/drive_raw` → `speed_limiter_node` → `/drive` (mux priority 10) → `ackermann_mux` (+ `/teleop` priority 100) → `/ackermann_cmd` → VESC

The joystick always has priority: pressing LB during autonomous driving takes over immediately (FR-03).

### Steering limits (measured)

| | Commanded max | Real max (servo clipping) | Min turning radius |
|---|---|---|---|
| Left | 0.34 rad | ≈ 0.31 rad | ≈ 1.1 m |
| Right | 0.34 rad | ≈ 0.26 rad | ≈ 1.3 m |

Radius = wheelbase / tan(angle) with the measured 0.35 m wheelbase (the earlier 0.77 / 0.93 m used 0.25 m). On 23 Nov both curves of the rebuilt track were driven manually at full lock without leaving the lane, so the track geometry is drivable.

The VESC log line `servo command value (0.94) above maximum limit (0.85), clipping` is this clipping (full left command); it is harmless.

Sign convention: steering **positive = left**. Right turns are weaker, so curves must be designed for the right-hand limit.

### Turning circle (FR-02, measured 3 Dec 2026 by Meryem Nur)

Method: `ros2 topic pub -r 20 /drive ...` with constant steering, speed command 0.25, RB held, full batteries; diameter between two tape marks half a turn apart, half-turn timed.

| Command | Diameter | Half turn | Real speed | Effective angle (L = 0.33 m) | Effective / commanded |
|---|---|---|---|---|---|
| +0.30 (left) | 148 cm | 3.22 s | 0.72 m/s | 0.42 rad | ≈ 1.40 |
| −0.30 (right) | 188 cm | 4.11 s | 0.72 m/s | 0.34 rad | ≈ 1.13 |

Effective angle = atan(L / R), R = diameter / 2. Findings:
- The car turns **≈ 1.27× sharper to the left** than to the right for the same command. Curve 1 of the track turns right, the weak side.
- **Front-wheel play:** the front wheels move noticeably by hand. In the straight test (steering 0) the car once went straight and once drifted left, then right. Small commands (≈ 0.1 rad, typical at curve entry) are partly absorbed by the play. → Tighten the steering linkage, then repeat ±0.3 (and ±0.2 if there is room, ≈ 3.5 m diameter).
- Wheelbase measured as **0.33 m** on 3 Dec; the table above and the decision code use 0.35 m. To be re-measured (centre of front axle to centre of rear axle).
- The right-hand effective angle at −0.30 (0.34 rad) is higher than the 0.26 rad clipping value in the table above; the earlier value was estimated from the turning radius before the wheelbase was measured. Re-check after the play is fixed.

### Test track geometry (rebuilt 12 Nov 2026)

| Item | Value |
|---|---|
| Tape width | 5.5 cm |
| Lane width, inner edge to inner edge | **≈ 62 cm everywhere, including curves** (measured 12 Nov; the plan said 60 cm) |
| Lane width, tape centre to tape centre | **67.5 cm** (`LANE_M = 0.675`, measured with a tape measure on 12 Nov; calibrated camera: 67.7 cm) |
| Curve radius (lane centre) | ≥ 1.0 m, 1.2–1.5 m preferred |

Rebuilt 23 Nov 2026 (U-shaped track: right straight → two right curves → left straight). Curves moved ≥ 40 cm away from walls and panels, old tape and chalk removed. Measured tape centre to tape centre:

| Place | Width |
|---|---|
| Straight | 65 cm |
| Curve 2 | 64.5 cm |
| Overtaking section, normal lane | 65.5 cm |
| Overtaking section, side lane (right) | 62.5 cm |

The track average is now ≈ 65 cm, not 67.5 cm. Since 25 Nov the lane tracker (`serit_kusbakisi.py`) uses `lane.serit_cm: 65` from the yaml, the obstacle code uses `obstacle.serit_en_m: 0.64`, and the lane shift for overtaking uses `lane_offset.width: 0.64` (centre of normal lane to centre of side lane).

### Settings validated on the track (26 Nov 2026)

| Setting | Value | Result |
|---|---|---|
| Lane detector | `lane.yontem: kusbakisi` (bird's-eye tracker) + `orta_yasak_cm: 12` (ceiling-light glare filter) | |
| PID | `Kp 0.8`, `Ki 0.05`, `Kd 0.2` | **3/3 laps, both curves in both directions, very little zigzag** |
| Heading gain | `decision_core.HEADING_GAIN: 0.15` | 0.3 zigzagged; Kd 0.3 lost curve 2 |
| STOP sign | `CLOSE_H_STOP_SIGN: 45` px | sign at ~1 m = 47 px (score 0.75–0.95); with 85 the car reacted only at ~55 cm |
| Obstacle | `OBST_STOP_ENTER 0.50` m from LiDAR ≈ 37 cm from the bumper | a 22 cm box was seen late while driving (≈ 55 cm) and hit; the LiDAR scans at 18 cm height, use obstacles ≥ 35 cm |

Working state is frozen on branch **`calisan-26kasim`** (`git checkout calisan-26kasim` to go back).

**Restarting AutoTrack:** `stop_autotrack.sh` + `start_autotrack.sh` sometimes leaves the decision node without lane/obstacle data (`serit bilgisi gelmiyor`). Fix: `sudo reboot` → bringup in tmux → `start_autotrack.sh`. After every reboot the ROS daemon must be refreshed (`ros2 daemon stop; ros2 daemon start`) before `ros2 topic` commands. The Driver Station app in **Disable** blocks the joystick Start/RB.

**Damaged road / road works zone (team decision 26 Nov):** black debris in the own lane; the car moves to the right (3rd) lane and returns. Measured layout: side-lane start → first piece 132 cm, debris zone 44 cm, last piece → side-lane end 160 cm (side lane ≈ 3.4 m). The camera sees the debris from ≈ 1.3 m (`lane.bozuk_esik` 4 %); return after `DAMAGE_PASS_M` 2.4 m of commanded travel.

### Overtaking geometry (25 Nov 2026, closed-loop simulation `src/decision/test_sollama_kapali_dongu.py`)

| Item | Value |
|---|---|
| Overtake starts when the box is | 1.6 m from the LiDAR (`decision.AVOID_START_M`) |
| Car is in the side lane | from ≈ 0.9 m **before** the box to ≈ 1.6 m **after** the box |
| Side lane must start | ≥ 1.2 m before the box; side lane length ≥ 3.5 m (5 m preferred) |
| Clearance to the box (sim) | ≈ 22 cm |
| Side lane | on the car's **right** (`decision.AVOID_SIDE: sag`, `obstacle.yan_taraf: sag`) |

The LiDAR is 18 cm above the floor: it does **not** see the flat damaged-road slats, only the box. The overtake is triggered by the box.

Task zones: overtaking / road works / damaged road = 3 m two-lane section on the right straight (side lane on the car's right, damaged-road slats in the normal lane, car passes on the right); crosswalk zebra at the far end of the left straight. The zebra must stay **between** the lane lines and the lane lines must run through it (on 23 Nov stripes overlapping the left line made the car lose the lane).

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

### Startup checklist (23 Nov, proven)

**Normally use Driver Station → "Araca Bağlan"**: since 24 Nov it runs this same order automatically (bringup, 30 s wait, daemon refresh, `/scan` and `/sensors/core` checks; stops and asks to re-plug the LiDAR USB if `/scan` is missing, warns and continues if the VESC is missing). Use the manual steps below only if that fails.

Most of 23 Nov was lost to startup problems, not to our code. This order worked every time:

1. Plug in the **4S** (Jetson) and the **3S** (motor; push the plug fully home). Switch the Jetson on, wait 2 min.
2. `C:\Windows\System32\OpenSSH\ssh.exe nvidia@172.20.10.9`
3. Bringup **once**: `tmux new -s bringup` → three `source` lines → `ros2 launch f1tenth_stack bringup_launch.py` → wait 30 s → `Ctrl+B`, `D`.
4. Check (new shell, after the three `source` lines):
   ```bash
   ros2 daemon stop; ros2 daemon start; sleep 5
   timeout 5 ros2 topic hz /scan          # ≈ 10 Hz
   timeout 5 ros2 topic hz /sensors/core  # ≈ 50 Hz
   ```
   - No `/scan`: LiDAR stuck (`SL_RESULT_OPERATION_TIMEOUT` in the bringup log). Unplug **only the LiDAR USB cable** 10 s, re-plug, `tmux kill-session -t bringup`, back to step 3. A Jetson reboot does **not** fix this because the USB port stays powered.
   - No `/sensors/core`: 3S plug not seated or VESC started after bringup. Fix the plug, `tmux kill-session -t bringup`, back to step 3.
5. `cd ~/autotrack-ai && ./scripts/start_autotrack.sh`, **wait 20 s**. Kd 0.1 is the YAML default since PR #40, so no `param set` is needed. If a `ros2 param` command says `Node not found` → `ros2 daemon stop; ros2 daemon start; sleep 5`, retry.
6. `./scripts/record.sh` (answer `e`), Start once, hold RB.

**Do not restart AutoTrack** (`stop_autotrack.sh` + `start_autotrack.sh`) during a session: on 23 Nov the restarted nodes were running (`pgrep`) but invisible to ROS (`ros2 node list`, `Node not found`, `engel bilgisi gelmiyor`), and the daemon reset did not help. If something breaks, `sudo reboot` and start again from step 2. Restarting **bringup** alone (before AutoTrack is started) is fine.

Code state on 23 Nov: Jetson on `main` (`d92d066`) with two uncommitted local changes: `scripts/record.sh` and `serit_algilama.py` jump filter back to `SICRAMA_M = 0.08`, `MAX_RED = 3` (the 0.05 / 5 values froze `/lane_error` in curves). **Do not run git commands on the Jetson** until these are committed (branch `calisan-23kasim`) or merged.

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
| `SL_RESULT_OPERATION_TIMEOUT` again after bringup restarts (23 Nov) | LiDAR stuck from the previous session; reboot keeps USB powered | Unplug only the LiDAR USB 10 s, re-plug, restart bringup |
| `/dev/sensors/vesc` exists but `/sensors/core` silent | 3S plug not fully seated, or VESC powered after bringup started | Push the plug home, restart bringup |
| `ros2 topic hz` says "not published" although the node runs | Stale ROS daemon after bringup restarts | `ros2 daemon stop; ros2 daemon start; sleep 5` |
| After `stop_autotrack.sh` + `start_autotrack.sh`: nodes in `pgrep` but not in `ros2 node list`, `Node not found`, `engel bilgisi gelmiyor` | ROS discovery broken after the restart | `sudo reboot`, full startup checklist; do not restart AutoTrack mid-session |
| `ros2 param set` → `Wait for service timed out` right after start | Node not ready yet | Wait 10–20 s and retry |
| `bash: ... command not found` lines | Previous output pasted into the terminal | Paste only commands |
| `sudo` in PowerShell says "Sudo is disabled" | Command typed in Windows, not on the Jetson | Run it in the `nvidia@ubuntu` window; do not enable Windows sudo |
| `git merge` on the Jetson does nothing / "Please tell me who you are" | No git identity on the Jetson | `git -c user.name="jetson" -c user.email="jetson@autotrack.local" merge --no-edit <branch>`; always check `git log --oneline -1` afterwards |
| Motor gets 0 and the command in turns, wheels run ~3 s then stop (2 Dec) | Manual test published to `/ackermann_cmd` while `/teleop` (RB released) also publishes 0 | Publish to `/drive` and hold RB; `pkill -f "ros2 topic pub"` after tests |
| Decision in DRIVE, `/drive_raw` 0.30, motor 0 (2 Dec evening, after 3 bringup restarts) | RB not held while reading, and/or ROS discovery broken by repeated restarts | Hold RB while checking; if still 0: `sudo reboot` and full startup checklist |
| `git checkout` on the Jetson says "Aborting" | Uncommitted change in `configs/autotrack.yaml` (live tuning) | `git diff` first; keep it with `git stash push -m "<note>" <file>`, never `git checkout -- .` or `git clean` |
| CSV `odom_speed_mps` 0 in every row, telemetry warns "odometri yok" (3 Dec 13:46) | `vesc_to_odom` publishes `/odom` only after a servo command exists; joystick asleep at bringup or MODE light on (sticks swapped), so `/teleop` never sent one | Wake the joystick (press a button) **before** bringup, MODE light off; check `ros2 topic echo /odom` once before the run |
| Decision in DRIVE for minutes, `speed_out` 0.30, `/odom` and lane values frozen, car does not move (3 Dec 15:56) | Command not reaching the motor; most likely RB not held for the whole run | Hold RB for the whole run; if `/odom` stays 0 while RB is held: `sudo reboot` |
| Bringup stops by itself; in the evening the car no longer drives (3 Dec) | 3S battery empty (happened twice in one day) | Swap in a charged 3S; bring a charged spare on every track day |
| Jetson drops off Wi-Fi when the phone moves away and does not reconnect (3 Dec) | Hotspot lost | Keep the phone next to the car and charging; switch the hotspot off and on |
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
- [ ] AutoTrack restart breaks ROS discovery (23 Nov, see §7) → `stop_autotrack.sh` should stop nodes cleanly (SIGINT, wait) – scripts owner.
- [ ] `SLOW_DOWN` speed 0.15 m/s is at the motor's stall limit (23 Nov: car stuck at 0.86 m from a box in one test, crept to 0.18 m in another); `STOP` only at 0.18 m from the LiDAR ≈ a few cm from the bumper → suggested ≥ 0.20 m/s and ≥ 0.40 m (decision owner).
- [ ] Curve 2: with one line visible the lane code picks the wrong side (lateral −0.16, steering +0.23 left); 1/3 passes on 23 Nov, curve 1 3/3 (perception owner).
- [ ] `/odom` is not a speed measurement at our speeds (24 Nov, from bag `2026-11-23_1849_test`, 61 k messages, 40 Hz, one publisher): it reads 0 at 0.15 m/s (car was moving) and a constant ≈ 0.864 m/s (≈ 3990 erpm) for every command from 0.20 to 0.30 m/s. The VESC cannot estimate low erpm (690–1380) sensorless; changing `speed_to_erpm_gain` would not fix it. Use it only as "motor turning yes/no"; candidate replacement: speed from ZED odometry (`/zed2/zed_node/odom`), to be checked on the car. **3 Dec update:** confirmed again in three runs (0.86 for commands 0.25–0.30, real speed ≈ 0.72 m/s with full batteries); `/sensors/core` speed reported 0.0 while the car was moving (to be verified). The road-work manoeuvre (PR #64) and the planned parking now use ZED visual odometry; the other decision distances still assume 0.86 m/s.
- [ ] Front-wheel play in the steering linkage (3 Dec) → tighten, then repeat the turning circle (§5).
- [ ] Wheelbase 0.33 m (3 Dec) vs 0.35 m in this file and in the decision code → re-measure.
- [ ] Driver Station connects but drops every second over the hotspot (`ds_bridge` log clean).
- [x] Kd default 0.1 in the YAML (PR #40, 24 Nov).
- [ ] Update battery info in the SRS.
