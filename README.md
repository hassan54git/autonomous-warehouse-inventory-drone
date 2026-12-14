# Autonomous Warehouse Inventory Drone

**EE 499 Senior Design Project, Team 13, King Abdulaziz University (2026)**

An autonomous indoor quadcopter that flies a warehouse aisle by itself, reads **UHF RFID** tags on the stock without a camera or line of sight, and sends the reads to a desktop inventory app over Wi-Fi. There is no GPS indoors: the warehouse is mapped once with a 2D lidar, and the drone then localizes against that map using **Google Cartographer** on **ROS 2**.

This repository holds the onboard software that runs on the drone's Raspberry Pi 4. The desktop inventory application (Electron + Node.js) is a separate project.

## Team

| Member | Role |
|---|---|
| **Hassan Jifri** | ROS 2 and localization (lidar SLAM, pose bridge to the flight controller) |
| **Yousef Baeshen** | Software (desktop inventory app) |
| **Yousef BaAbdullah** | Team leader, flying and testing |

Advisors: Dr. Mohammad Awedh and Dr. Ali Elghariani. Lab support from the Center of Excellence in Intelligent Engineering Systems (CEIES), KAU.

## Results

| Measurement | Result |
|---|---|
| Localization noise, drone standing still | about 1–2 cm |
| Loop closure over a 6.4 m path (1.5 m square, four 90° turns) | about 11 cm |
| Autonomous aisle flight in a real warehouse | within about 10 cm of the planned path |
| RFID read rate / range | 30–40 tag reads per second at 2.3 m |
| All-up mass | 1.859 kg (limit 2 kg) |

## Tech stack

ROS 2 Humble · Ubuntu 22.04 · Raspberry Pi 4 · Google Cartographer (2D SLAM) · RPLIDAR A1M8 · ArduPilot (ArduCopter 4.7.1) on a Pixhawk 2.4.8 · MAVLink / MAVROS · VL53L5CX and VL53L1X time-of-flight sensors · YRM1004 UHF RFID reader · Python · Bash

---

## 1. System overview

| Part | Hardware | Role |
|---|---|---|
| Flight controller | Pixhawk 2.4.8, ArduCopter 4.7.1 | Stabilization, EKF3 state estimation, GUIDED-mode control |
| Companion computer | Raspberry Pi 4 (4 GB), Ubuntu 22.04, ROS 2 Humble | Runs all the code in this folder |
| Pi to Pixhawk link | MAVLink v2 over UART (`/dev/ttyAMA0` to TELEM2, 921600 baud) through MAVROS | |
| 2D lidar | RPLIDAR A1M8 (USB) | Mapping and localization (Google Cartographer) |
| Height sensor | VL53L1X facing down (I2C, wired to the Pixhawk) | EKF height source |
| Obstacle sensors | 3x VL53L5CX 8x8 ToF (front, right, left) on the Pi's I2C bus 1 | Obstacle avoidance |
| RFID reader | YPD-7060 (YRM1004 / MagicRF M100) UHF reader (USB) | Reads passive inventory tags |
| Link to app | Wi-Fi, HTTP + JSON to the desktop app's server | Live tag list and telemetry |

### Data flow

```
RPLIDAR A1 --/scan--> Cartographer (localization on a saved map)
                           | TF map -> base_link
                           v
                 lidar_to_fc.py  (30 Hz)
                           | /mavros/vision_pose/pose
                           v
                MAVROS --MAVLink--> Pixhawk / ArduPilot EKF3
                           ^             (XY + yaw from the lidar, Z from the rangefinder)
                           |
   auto_warehouse2.py -----+  GUIDED, arm, takeoff, fly the aisle route, LAND
   vl53_avoid.py ----------+  pushes the drone away from obstacles (GUIDED only)

YRM1004 RFID reader --> drone_link.py --Wi-Fi HTTP/JSON--> Warehouse desktop app
                           ^ reads telemetry (mode, armed, battery, altitude, x/y) from MAVROS
```

---

## 2. Folder structure

```
Team13_Drone_Source_Code/
├── README.md
├── 01_mapping_and_localization/   Lidar SLAM: build a map, then localize on it
│   ├── cartographer_config/       Cartographer .lua tuning files
│   └── map_metadata/              .yaml files of the maps (lab and warehouse)
├── 02_flight_control/             Lidar-to-Pixhawk bridge and the autonomous flight scripts
├── 03_obstacle_avoidance/         VL53L5CX ToF sensors and the avoidance node
├── 04_rfid_and_app_link/          RFID reader driver and the Wi-Fi link to the desktop app
├── 05_diagnostics_and_tests/      Tools used for the validation tests
└── 06_development_history/        Earlier versions replaced by the files above
```

On the drone itself, every script lives directly in `/home/drone`, Cartographer configs
in `~/carto/`, maps in `~/maps/` and the RFID reader in `~/rfid/`. The scripts use those paths.
The folders here are only for reading. To run the code again, copy the files back to those places.

---

## 3. Files

### 01_mapping_and_localization
| File | Purpose |
|---|---|
| `start_mapping_v2.sh` | Final mapping pipeline: starts the lidar, static TF `base_link -> laser`, IMU re-stamping, records a ROS bag of `/scan` + `/imu_pi`, and runs Cartographer with `a1_map_v2.lua` |
| `imu_restamp.py` | Re-stamps the Pixhawk IMU (`/mavros/imu/data`) with the Pi clock and publishes `/imu_pi`. Fixes Cartographer crashing when MAVROS time-sync moved IMU timestamps backward |
| `save_map.sh NAME` | Finishes the trajectory and saves the map as `.pbstream` (Cartographer state) plus `.pgm/.yaml` (occupancy grid) |
| `remap_v2.sh BAG [CFG] [NAME]` | Builds a map offline by replaying a recorded bag (used to rebuild maps with different settings) |
| `start_localization_noimu.sh MAP` | Final localization: lidar + Cartographer in pure-localization mode (no IMU) on a saved map |
| `start_loc_local.sh MAP` | Localization variant without global search (`a1_loc_local.lua`); avoids false matches in symmetric rooms |
| `zero.sh` | Restarts localization with the drone at START (0, 0, 0°); used before every flight |
| `lidar_mode.sh MODE` | Restarts the RPLIDAR driver in a given scan mode (Standard, Sensitivity, etc.) |
| `cartographer_config/a1_lidar.lua` | Base Cartographer 2D settings for the RPLIDAR A1 |
| `cartographer_config/a1_imu.lua`, `a1_map_v2.lua` | Mapping with the Pixhawk IMU (`a1_map_v2.lua` = final mapping config) |
| `cartographer_config/a1_noimu_localization.lua` | Final localization config (lidar only, stricter match scores) |
| `cartographer_config/a1_loc_local.lua` | Localization without global relocalization |
| `cartographer_config/a1_localization.lua`, `a1_imu_localization.lua` | Earlier localization configs (included by the final ones) |
| `cartographer_config/v_noimu.lua`, `v_tight.lua` | Variants used for the offline remap comparison (map scale investigation) |
| `map_metadata/*.yaml` | Map metadata: `newlab1` and `newlab2` (lab), `warehouse1` (warehouse test). Resolution 0.05 m/cell |

### 02_flight_control
| File | Purpose |
|---|---|
| `lidar_to_fc.py` | Bridge: reads the Cartographer pose (TF `map -> base_link`) and publishes it at 30 Hz to `/mavros/vision_pose/pose`. ArduPilot uses it as External Navigation (indoor position, no GPS) |
| `auto_hover.py` | Autonomous hover: GUIDED, arm, takeoff 0.83 m, hold 15 s, LAND. Used for the first autonomous flight |
| `auto_warehouse2.py` | **Final mission script** (warehouse test): GUIDED, arm, takeoff, flies the aisle route (`--route warehouse1`) along waypoints, returns to START and lands. Also accepts custom routes (`--steps`, `--wp`) |

Safety checks in both flight scripts:
- If the lidar pose jumps more than 0.30 m or 20° in 0.3 s, the drone switches to ALT_HOLD and the pilot lands by hand.
- If the drone drifts off the route (`--max-off`) or falls behind the setpoint, it switches to ALT_HOLD.
- If the localization or the flight controller's position goes stale, it switches to ALT_HOLD.
- If the altitude goes above 1.3 m, it lands.
- If the pilot flips the mode switch, the script stops at once. The RC emergency-stop switch always cuts the motors.

### 03_obstacle_avoidance
| File | Purpose |
|---|---|
| `vl53_avoid.py` | Obstacle avoidance: reads the 3 VL53L5CX sensors at 10 Hz, publishes `/vl53/front`, `/vl53/right`, `/vl53/left`. Below 0.75 m it pushes the drone away (0.1 to 0.3 m/s) through MAVROS velocity setpoints. Only acts when armed, in GUIDED and above 0.30 m. Dry run by default, `--active` to send commands |
| `vl53_quad_lpn.py` | Starts the sensors on one I2C bus by giving each a new address with its LPn pin (front GPIO 8, right GPIO 7, left GPIO 25) |
| `vl53_ros_node.py` | Publishes the sensors' zones as a ROS 2 point cloud (`/vl53/points`) for visualization |
| `fix_vl53_64bit.py` | One-time patch for the `vl53l5cx_ctypes` library so it works on 64-bit Ubuntu |

### 04_rfid_and_app_link
| File | Purpose |
|---|---|
| `drone_link.py` | Runs on the Pi at boot. Reads UHF tags with the RFID reader and sends them over Wi-Fi to the desktop app every second, with live telemetry from MAVROS. Scans are started and stopped from the app. If the app is unreachable, the final scan is kept in `~/warehouse_outbox/` and sent when the link returns. **It never commands the aircraft.** |
| `install_drone_link.sh` | Installs `drone_link.py` as a systemd service so it starts at boot |
| `drone-link.service` | The systemd unit created by the installer |
| `yrm1004_reader.py` | Stand-alone RFID reader tool (M100 protocol): auto-detects the reader, sets region, TX power and RX gain, and prints every read with RSSI. Used for the read-range and read-rate tests |
| `run_rfid.sh [power_dBm]` | Starts `yrm1004_reader.py` on the reader's USB port |

The pairing token for the app is saved on the Pi in `~/.warehouse_link.json`. It is not included here.

### 05_diagnostics_and_tests
| File | Purpose |
|---|---|
| `check_imu_pi.sh` | 8-point health check: MAVROS running, IMU and lidar rates, timestamp delays, gravity, TF |
| `fc_check.py` | Compares the lidar pose with the Pixhawk EKF pose live |
| `alt_check.py` | Rangefinder reading vs EKF altitude |
| `pose.py`, `pose_live.py` | Localization position: averaged reading vs a true position, and live output with jump warnings |
| `lidar_dist.py`, `lidar_fblr.py`, `range_check.py`, `front_check.py` | Lidar distance checks (front, back, left, right) against tape measurements |
| `angle_check.py` | Lidar scan rate, angles and points per scan |
| `lidar_health.py`, `scan_diag.py`, `scan_sectors.py` | Lidar health: scans per second, valid points, coverage per 45° sector |
| `push_check.py`, `push_check2.py` | Localization scale test: moves the drone toward a board and compares lidar distance with localization distance |
| `vl53_one.py`, `vl53_find_dead.py` | Single-sensor VL53L5CX test, and an I2C scan to find a sensor that isn't responding |

### 06_development_history
Earlier versions kept to show how the system developed. They are **not** used in the final system:
- `auto_hover_old.py`: first hover script (0.6 m)
- `auto_route.py`, `auto_route_warehouse.py`, `auto_route_warehouse1.py`: route scripts that `auto_warehouse2.py` replaced
- `start_mapping.sh`, `start_mapping_imu.sh`, `start_localization.sh`, `start_localization_imu.sh`, `remap.sh`: first mapping and localization pipelines
- `remap_fix.sh`, `front_check_fixed.py`, `push_check_fixed.py`: tests of a lidar range correction that was later dropped (the error came from the reference measurements, not the lidar)
- `slam_params.yaml`: slam_toolbox settings (tried before Cartographer; it lost tracking)

---

## 4. Running the system (on the Raspberry Pi)

Prerequisites: ROS 2 Humble with `mavros`, `cartographer_ros`, `rplidar_ros`, `nav2_map_server`,
plus Python `pyserial`, `smbus2`, `gpiozero`, `vl53l5cx_ctypes`. All terminals use `ROS_DOMAIN_ID=13`.
Pi UART set up with `enable_uart=1` and `dtoverlay=disable-bt`. ArduPilot: `SERIAL2_BAUD 921`, `VISO_TYPE 1`, `EK3_SRC1_POSXY 6`, `EK3_SRC1_YAW 6`, `EK3_SRC1_POSZ 2`.

Run each step in its own SSH terminal:

1. **MAVROS** (link to the Pixhawk):
   `ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600 namespace:=mavros gcs_url:=udp://@<laptop-ip>:14550`
2. **Mapping** (once per site): `./start_mapping_v2.sh warehouse1`, carry the drone through the area, then `./save_map.sh warehouse1`
3. **Localization**: `./start_localization_noimu.sh ~/maps/warehouse1.pbstream`, then `./zero.sh` with the drone on START
4. **Bridge to the flight controller**: `python3 lidar_to_fc.py`
5. **Health check**: `./check_imu_pi.sh`
6. **RFID link**: runs automatically at boot (`drone-link` service). Start the scan from the desktop app
7. **Mission**: `python3 -u auto_warehouse2.py --route warehouse1 --speed 0.2 --max-off 0.2`
   (optional, in another terminal: `python3 vl53_avoid.py --active`)

A safety pilot with the RC transmitter and emergency-stop switch is required for every flight.
