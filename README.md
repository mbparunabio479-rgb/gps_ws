# QBotix Ares — Stage 1 GPS + Pixhawk Autonomous Waypoint Navigation

ROS 2 Jazzy (Ubuntu 24.04) autonomous point-to-point navigation stack for the **QBotix Ares** 4WD skid-steer rover (IRC 2027), running on an onboard **NVIDIA Jetson AGX** with **Emlid Reach M+ / Reach RS2 RTK-GNSS**, **Pixhawk Cube Orange+ (MAVROS)**, and **ESP32-S3 + Rhino RMCS-3001** motor controllers.

---

## 1. System Architecture

```
Emlid Reach RS2 (Base) ──(RTK Corrections)──► Emlid Reach M+ (Rover)
                                                    │ NMEA (GGA/RMC/VTG/GST)
                                                    ▼
                                          [emlid_nmea_driver]
                                           ├─ /fix (NavSatFix)
                                           ├─ /gps/fix_quality (UInt8: 4=RTK_FIX, 5=RTK_FLOAT)
                                           └─ /gps/rtk_state (String)

Pixhawk Cube Orange+ ──(MAVLink USB/UART)──► [mavros_node]
                                               └─ /mavros/imu/data (ENU Quaternion + Gyro)

[navsat_transform_node] + [ekf_filter_node] ──► /odometry/filtered + TF (odom -> base_link)

[goal_manager (Terminal UI)] ──(/gps/set_goal, Services)──► [navigation_controller]
                                                               ├─ LocalizationMonitor (RTK + IMU timeouts)
                                                               ├─ CoordinateConverter (WGS84 -> consistent UTM)
                                                               ├─ HeadingController (ENU 0=E, +90=N)
                                                               ├─ 12-State FSM + SafetyManager
                                                               └─ /cmd_vel (Twist)
                                                                      │
                                                                      ▼
[ESP32-S3] ◄──(USB Serial $QCMD,...*CRC16 @ 20 Hz)── [serial_bridge]
   │  (PS5 Manual Override + Cross E-STOP Priority + 500 ms Watchdog)
   ├── Serial2 (GPIO 16/17, Modbus 9600) ──► Left Rhino RMCS-3001 (ID 3 FL, ID 4 RL)
   └── Serial1 (GPIO 19/18, Modbus 9600) ──► Right Rhino RMCS-3001 (ID 1 FR, ID 2 RR)
```

### Node-to-Topic Ownership

| Node | Package | Key Publications |
|---|---|---|
| `nmea_navsat_driver` (`emlid_nmea_driver`) | `emlid_gps` | `/fix`, `/nmea_sentence`, `/gps/fix_quality`, `/gps/rtk_state`, `/gps/satellites`, `/gps/hdop` |
| `mavros` | `mavros` | `/mavros/imu/data`, `/mavros/state` |
| `navsat_transform_node` | `robot_localization` | `odometry/gps`, `/gps/filtered` |
| `ekf_filter_node` | `robot_localization` | `/odometry/filtered`, TF `odom -> base_link` |
| `robot_state_publisher` | `robot_state_publisher` | `/robot_description`, rover link TFs |
| `navigation_controller` | `irc_gps_navigation` | `/cmd_vel`, `/gps/current_pose`, `/gps/goal_pose`, `/navigation/distance_to_goal`, `/navigation/heading_error`, `/navigation/state`, `/navigation/status`, `/navigation/markers` |
| `serial_bridge` | `irc_gps_navigation` | `/esp32/connected`, `/esp32/status` |

---

## 2. Hardware Connections & URDF Frame Conventions

### REP-103 Rover Geometry (`cac_rover_description`)
- `base_link`: `+X` Forward, `+Y` Left, `+Z` Up (aligned via `base_to_chassis_rep103` `rpy="0 0 -pi/2"` from CAD `+Y` forward).
- Wheel radius: `0.1025 m` (`20.5 cm` diameter); Track width (`wheel_separation`): `~0.5356 m`; Wheelbase: `~0.471 m`.
- Left Track (Modbus Bus 1, `Serial2` GPIO 16 RX / 17 TX): `ID 3` (Front Left), `ID 4` (Rear Left).
- Right Track (Modbus Bus 2, `Serial1` GPIO 19 RX / 18 TX): `ID 1` (Front Right), `ID 2` (Rear Right).
- Cytron MDD20A Actuators: `ACT1` (PWM 27, DIR 14), `ACT2` (PWM 32, DIR 33) — disabled in Autonomous mode.

### Serial Ports (Never Assume `/dev/ttyACM0`!)
Identify stable persistent symlinks on the AGX/laptop before launching:
```bash
ls -l /dev/serial/by-id/
```
Pass ports explicitly via launch arguments (e.g. `gps_port:=/dev/serial/by-id/...`).

---

## 3. Software Dependencies (Ubuntu 24.04 / ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-mavros \
  ros-jazzy-mavros-extras \
  ros-jazzy-robot-localization \
  ros-jazzy-nmea-navsat-driver \
  ros-jazzy-nmea-msgs \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-tf-transformations \
  python3-serial \
  python3-utm \
  python3-yaml \
  python3-pytest

# GeographicLib datasets required by MAVROS
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh

# Serial port permissions (re-login after running)
sudo usermod -aG dialout $USER
```

---

## 4. Package Structure

```text
gps_ws/
├── firmware/esp32_ares_drive/esp32_ares_drive.ino   # Dual-mode ESP32-S3 firmware
└── src/
    ├── cac_rover_description/   # REP-103 aligned rover URDF + CAD meshes
    ├── emlid_gps/               # Emlid Reach M+ NMEA driver + GGA RTK quality topics
    ├── gps_utm/                 # Original standalone UTM matplotlib utility (preserved)
    ├── irc_fusion/              # Corrected EKF + navsat_transform + MAVROS configs
    └── irc_gps_navigation/      # Stage 1 modular autonomous navigation package
        ├── config/              # navigation.yaml, localization.yaml, serial.yaml
        ├── launch/              # gps_navigation.launch.py
        ├── rviz/                # navigation.rviz
        ├── test/                # pytest suite
        └── irc_gps_navigation/  # Python modules + laptop_esp32_test.py
```

---

## 5. GPS Setup (Emlid Reach RS2 + Reach M+)

1. Configure Reach RS2 as RTK Base and send RTCM3 corrections (LoRa/NTRIP) to Reach M+.
2. Configure Reach M+ **Position Output** over USB/Serial:
   - Format: **NMEA** at `115200` baud, `5 Hz` (or `10 Hz`).
   - Enable `GGA`, `RMC`, `VTG`, `GST`.
3. `emlid_nmea_driver` parses GGA field 6 directly:
   - `4` = `RTK_FIX`, `5` = `RTK_FLOAT`, `2` = `DGPS`, `1` = `GPS_3D`, `0` = `NO_FIX`.
   - Navigation refuses to start unless `min_gps_quality` (default `RTK_FIX`) and `max_position_covariance` are met.

---

## 6. Pixhawk & MAVROS Setup (Cube Orange+)

1. Confirm `SERIALx_PROTOCOL = 2` (MAVLink 2) and baud `921600` (or USB CDC).
2. Confirm `AHRS_ORIENTATION` matches physical mounting inside the chassis.
3. Verify ENU yaw convention using the calibration helper (Phase 2 below):
   - Facing **East** = `0°` ENU (`90°` compass)
   - Facing **North** = `+90°` ENU (`0°` compass)
   - Facing **West** = `±180°` ENU (`270°` compass)
   - Facing **South** = `-90°` ENU (`180°` compass)
   - Rotating **CCW (Left)** increases ENU yaw (`GyroZ > 0`).
4. Set `yaw_offset_deg` and `magnetic_declination_deg` in `src/irc_gps_navigation/config/localization.yaml` (and `yaw_offset` / `magnetic_declination_radians` in `src/irc_fusion/config/navsat_transform.yaml`).

---

## 7. Sensor Fusion Configuration (`irc_fusion`)

Key fixes applied over the original workspace:
1. Disabled IMU linear accelerations (`ax, ay` = `false`) in `ekf.yaml`: without wheel encoders in Stage 1, integrating raw accelerometer bias + terrain tilt gravity leakage causes unbounded position/velocity drift.
2. Kept `use_odometry_yaw: false` in `navsat_transform.yaml` to avoid a circular feedback loop between `ekf_filter_node` and `navsat_transform_node`.
3. Corrected `mavros.yaml` IMU stdevs (`0.05` orientation, `0.01` gyro) to realistic outdoor rover values.
4. Fixed `useRMC` parameter naming and switched `irc_fusion.launch.py` to `emlid_nmea_driver` with configurable serial ports and GPS antenna offset (`gps_offset_x/y/z`).

---

## 8. ESP32-S3 Programming

1. Open `firmware/esp32_ares_drive/esp32_ares_drive.ino` in Arduino IDE / PlatformIO.
2. Board: **ESP32S3 Dev Module** (install `ps5Controller` library).
3. Update `#define PS5_MAC` if needed.
4. Flash at `115200` baud.
5. Protocol summary (`115200` baud USB Serial):
   - AGX/Laptop -> ESP32: `$QCMD,<seq>,<mode>,<lin_milli>,<ang_milli>,<flags>*<CRC16>\n`
   - ESP32 -> AGX/Laptop: `$QSTAT,<seq>,<mode>,<estop>,<ros_ok>,<ps5_ok>,<left_pwm>,<right_pwm>*<CRC16>\n`
   - Debug lines start with `# ` and are strictly ignored by protocol parsers.
   - Watchdog: `500 ms` timeout brakes both tracks automatically.
   - Manual priority: PS5 `Cross` latches E-STOP; moving PS5 sticks/actuators immediately overrides Autonomous mode back to `MANUAL`.

---

## 9. ROS 2 Build Commands

```bash
cd ~/gps_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run Phase 1 unit tests:
```bash
pytest src/irc_gps_navigation/test src/emlid_gps/test
```

---

## 10. Launch & Operation Commands

### Terminal 1 (Onboard AGX): Launch Navigation Stack
```bash
source /opt/ros/jazzy/setup.bash
source ~/gps_ws/install/setup.bash
ros2 launch irc_gps_navigation gps_navigation.launch.py \
  gps_port:=/dev/ttyACM0 \
  cube_port:=/dev/ttyACM1 \
  esp32_port:=/dev/ttyUSB0 \
  goal_tolerance:=0.50 \
  min_gps_quality:=RTK_FIX \
  dry_run:=false \
  enable_motors:=true
```

### Terminal 2 (AGX or Operator Laptop on same `ROS_DOMAIN_ID`): Goal Input Terminal
```bash
source /opt/ros/jazzy/setup.bash
source ~/gps_ws/install/setup.bash
ros2 run irc_gps_navigation goal_manager
```
Follow prompts to enter Goal Latitude and Goal Longitude, inspect converted UTM distance, type `start` and confirm `yes` to arm and begin navigation. Use `stop`, `cancel`, `estop`, `reset`, or `new` anytime.

### Emergency Stop Commands
- **Physical/RF:** Press **Cross (✕)** on the PS5 controller (or move PS5 sticks for instant manual override).
- **Terminal:** Type `estop` in `goal_manager`.
- **Direct ROS 2 CLI:**
  ```bash
  ros2 service call /navigation_controller/estop std_srvs/srv/Trigger "{}"
  ```
- **Recovery:** Clear hazard, then run `reset` in `goal_manager` (or press PS5 `Circle` + `reset` service).

---

## 11. Staged Hardware Testing Procedure

### Phase 1 — Software Unit Tests (Offline)
```bash
cd ~/gps_ws && pytest src/irc_gps_navigation/test src/emlid_gps/test
```

### Phase 2 — Sensor Validation (GPS + Pixhawk Connected, Motors Disabled)
```bash
ros2 launch irc_fusion irc_fusion.launch.py gps_port:=/dev/ttyACM0 cube_port:=/dev/ttyACM1
# In separate terminals:
ros2 topic list
ros2 topic hz /fix /mavros/imu/data
ros2 topic echo /gps/rtk_state
ros2 topic echo /odometry/filtered
ros2 run irc_gps_navigation heading_calibrator
```
Physically point the rover **East** (`~0° ENU`), **North** (`~+90° ENU`), **West** (`~±180° ENU`), **South** (`~-90° ENU`), and rotate CCW to confirm positive yaw increase.

### Phase 3 — Navigation Dry Run (No Motor Output)
```bash
ros2 launch irc_gps_navigation gps_navigation.launch.py \
  gps_port:=/dev/ttyACM0 cube_port:=/dev/ttyACM1 \
  dry_run:=true enable_motors:=false use_rviz:=true
# Terminal 2:
ros2 run irc_gps_navigation goal_manager
```

### Phase 4 — Motor Bench Test from Laptop via PySerial (Wheels Off Ground!)
Connect the ESP32-S3 directly to your laptop via USB and run without ROS:
```bash
cd ~/gps_ws/src/irc_gps_navigation
python3 -m irc_gps_navigation.laptop_esp32_test --port /dev/ttyUSB0 --baud 115200
```
Test `f 0.2`, `b 0.2`, `ccw 0.2`, `cw 0.2`, `s`, `estop`, `clear`, and `drop` (verifying 500 ms watchdog braking). If left/right or rotation signs are reversed, adjust `invert_linear`/`invert_angular` in `config/serial.yaml` or `Track.invert` in the ESP32 sketch.

### Phase 5 — Physical Field Navigation
1. Start outdoors with `RTK_FIX`, `goal_tolerance:=0.50`, `max_linear_speed:=0.30`, `max_angular_speed:=0.30`.
2. Test 5–10 m waypoints in front, behind, left, right, and diagonal.
3. Tune `heading_kp`, `AUTO_MAX_PWM`, `linear_cmd_scale`, `angular_cmd_scale`.
4. Only after verified RTK convergence and zero overshoot, lower `goal_tolerance:=0.05` (`5 cm`).

---

## 12. Troubleshooting

- **`/fix` not publishing / `NO_FIX`:** Check outdoor sky view, antenna coax, and Reach M+ NMEA output enabled at `115200`.
- **Navigation stays in `WAITING_FOR_GPS_QUALITY`:** Inspect `ros2 topic echo /gps/rtk_state` and `/gps/fix_quality`. Confirm Reach RS2 corrections are arriving (`RTK_FIX` = `4`). For indoor/non-RTK bench tests only, launch with `min_gps_quality:=ANY_FIX`.
- **Rover spins in the wrong direction:** Run `heading_calibrator` first to confirm ENU yaw convention, then test `ccw 0.2` in `laptop_esp32_test.py` with wheels lifted.
- **ESP32 stays in `MANUAL` mode:** Ensure `serial_bridge` is running (`ros2 topic echo /esp32/connected`), no PS5 stick is drifting past `DEADZONE_STICK`, and E-STOP is cleared.

---

## 13. Stage 2 Extension Path (Livox MID-360 + Nav2 — Future)

This architecture separates GPS localization (`irc_fusion`), motor actuation (`serial_bridge` + ESP32), and Stage 1 control (`navigation_controller`):
- In Stage 2, add wheel odometry + Livox MID-360 odometry to a local EKF (`odom -> base_link`), promote `irc_fusion` EKF to global (`map -> odom`), and feed `/odometry/filtered` + `/cmd_vel` directly into Nav2 without rewriting `emlid_gps`, `serial_bridge`, or the ESP32 firmware.
