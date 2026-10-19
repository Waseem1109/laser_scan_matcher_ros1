# Laser Scan Matcher with IMU and GPS fallback (ROS 1)

LiDAR odometry for mobile robots and drones: 2D scan matching with the Canonical Scan Matcher (CSM),
extended with **IMU-aided yaw** and an **automatic GPS fallback** for open areas where the laser returns
too few valid points.

**ROS 1 (Noetic / Melodic) · C++ · CSM · MAVROS (PX4 / ArduPilot)**

## Why

Pure scan matching works well indoors and near structure, but it breaks down in two common situations:

| Problem | What happens | What this package does |
|---|---|---|
| Fast rotation, few features | Yaw drifts or jumps between scans | `laser_scan_matcher_imu` takes yaw from the flight-controller IMU (`/mavros/imu/data`) and uses it as the rotation prior for each match |
| Open areas (fields, large halls, rooftops) | Most beams return no hit (`inf`), matching becomes unreliable | `laser_scan_matcher_imu_gps` measures the share of invalid beams per scan and switches to GPS position when it exceeds a threshold, then back to scan matching when the scene has structure again |

## Nodes

| Node | Inputs | Output | Use when |
|---|---|---|---|
| `laser_scan_matcher` | `/scan` | `/odom` | Structured indoor environments, baseline |
| `laser_scan_matcher_imu` | `/scan`, `/mavros/imu/data` | `/odom_imu` | Robots and drones with an IMU; better yaw under fast rotation |
| `laser_scan_matcher_imu_gps` | `/scan`, `/mavros/imu/data`, `/gps_local` | `/odom_imu_gps` | Mixed indoor / outdoor, or open areas with sparse laser returns |

All three publish `nav_msgs/Odometry` and, optionally, the `odom → base` TF. They can run side by side
(the launch file starts all three) to compare the variants on the same data.

## How it works

```
             /scan ──► CSM scan matching (keyframes) ──► pose (x, y, yaw)
                              ▲                                │
/mavros/imu/data ─► yaw prior ┘                                ▼
                                                  invalid beams > threshold ?
/gps_local ─────────────────────────────────────►   yes: use GPS position
                                                    no : use scan matching ──► /odom_imu_gps
```

- **Keyframes:** a new reference scan is taken after `kf_dist_linear` (default 0.10 m) or `kf_dist_angular`
  (default 10°), which limits drift compared with matching every consecutive scan.
- **IMU yaw:** the change in IMU yaw since the last keyframe is the initial guess for the matcher, so
  CSM only has to correct a small residual.
- **GPS fallback:** `infinite_scan_threshold` (default 0.8) is the share of invalid beams in a scan above
  which the node trusts GPS instead of the scan match.

## Installation

### Dependencies

```bash
sudo apt-get install libgsl-dev
# CSM (Canonical Scan Matcher)
git clone https://github.com/AndreaCensi/csm
cd csm && mkdir build && cd build && cmake .. && make && sudo make install
```

ROS packages: `roscpp`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `std_msgs`, `tf`.

### Build

```bash
cd ~/catkin_ws/src
git clone https://github.com/Waseem1109/laser_scan_matcher_ros1.git
cd ~/catkin_ws && catkin_make && source devel/setup.bash
```

If CMake cannot find `csm` through `pkg-config`, build both in an isolated workspace:

```bash
mkdir -p ~/csm_ws/src && cd ~/csm_ws/src
git clone https://github.com/AndreaCensi/csm
git clone https://github.com/Waseem1109/laser_scan_matcher_ros1.git
cd ~/csm_ws && catkin_make_isolated && source devel_isolated/setup.bash
```

## Usage

```bash
roslaunch laser_scan_matcher laser_scan_matcher.launch
roslaunch laser_scan_matcher laser_scan_matcher.launch base_frame:=base_link odom_topic:=my_odom
```

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `base_frame` | `base_link1` | Robot base frame |
| `odom_frame` | `odom1` | Odometry frame |
| `map_frame` | `map` | Map frame |
| `laser_frame` | `laser1` | Laser scanner frame |
| `publish_tf` | `true` | Publish `odom → base` TF |
| `publish_odom` | `true` | Publish odometry messages |
| `odom_topic` | `odom` | Base topic; `_imu` / `_imu_gps` are appended for the extended nodes |
| `kf_dist_linear` | `0.10` | Keyframe distance threshold [m] |
| `kf_dist_angular` | `0.1745` | Keyframe angle threshold [rad] (10°) |
| `infinite_scan_threshold` | `0.8` | Share of invalid beams that triggers the GPS fallback (`_imu_gps` only) |
| CSM parameters | | e.g. `max_angular_correction_deg`, `max_linear_correction` for tuning the matcher |

### Topics

| Topic | Type | Direction | Nodes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in | all |
| `/mavros/imu/data` | `sensor_msgs/Imu` | in | `_imu`, `_imu_gps` |
| `/gps_local` | `geometry_msgs/Pose` | in | `_imu_gps` |
| `/odom`, `/odom_imu`, `/odom_imu_gps` | `nav_msgs/Odometry` | out | one per node |

## Package structure

```
src/laser_scan_matcher.cpp           basic scan matching
src/laser_scan_matcher_imu.cpp       + IMU yaw prior
src/laser_scan_matcher_imu_gps.cpp   + GPS fallback for sparse scans
launch/laser_scan_matcher.launch     starts all three nodes
```

## Notes

- Sensors must be calibrated and their frames correct in TF; the IMU is expected from MAVROS
  (PX4 / ArduPilot) but any `sensor_msgs/Imu` source works with a topic remap.
- The GPS input is a local Cartesian pose (`geometry_msgs/Pose` on `/gps_local`), e.g. converted from
  the flight controller's local position.

## Credits and license

Scan matching uses the [Canonical Scan Matcher](https://github.com/AndreaCensi/csm) by Andrea Censi.
The basic node builds on the `laser_scan_matcher` from the
[scan_tools](https://github.com/CCNYRoboticsLab/scan_tools) package (CCNY Robotics Lab, BSD license).
The IMU and GPS variants were developed by Waseem Sajjad.

Released under the BSD 3-Clause license.

## Maintainer

Waseem Sajjad · [github.com/Waseem1109](https://github.com/Waseem1109)
