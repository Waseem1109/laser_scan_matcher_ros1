# Laser Scan Matcher with IMU and GPS fallback (ROS 1)

LiDAR odometry for mobile robots and drones: 2D scan matching with the Canonical Scan Matcher (CSM),
extended with **IMU-aided yaw** and an **automatic GPS fallback** for open areas where the laser returns
too few valid points.

**ROS 1 Noetic · C++ · CSM · MAVROS (PX4 / ArduPilot) · Gazebo simulation included**

[![build](https://github.com/Waseem1109/laser_scan_matcher_ros1/actions/workflows/build.yml/badge.svg)](https://github.com/Waseem1109/laser_scan_matcher_ros1/actions/workflows/build.yml)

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
to compare the variants on the same data: the launch file's `variant` argument picks the node that owns
the TF, and `compare:=true` also starts the other two with odometry only.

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
  which the node trusts GPS instead of the scan match. In fallback the position comes from GPS and the
  heading from the IMU.
- **Laser mounting:** the `base → laser` transform is read from TF (frame of the scan message). If no
  transform is available after about 10 s, the laser is assumed to sit at the base origin.

## Installation

### Dependencies (Ubuntu 20.04, ROS Noetic)

```bash
sudo apt install ros-noetic-csm libgsl-dev pkg-config
# for the simulation
sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-xacro ros-noetic-robot-state-publisher ros-noetic-rviz
```

Or let rosdep pull everything in: `rosdep install --from-paths src --ignore-src -y`.

If you prefer to build CSM from source instead of `ros-noetic-csm`, put
[AndreaCensi/csm](https://github.com/AndreaCensi/csm) in the same workspace and build with
`catkin_make_isolated`.

### Build

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/Waseem1109/laser_scan_matcher_ros1.git
cd ~/catkin_ws && catkin_make && source devel/setup.bash
```

The repository holds two catkin packages: `laser_scan_matcher` (the nodes) and
`laser_scan_matcher_sim` (Gazebo simulation).

## Simulation

Test the matcher without hardware: a differential-drive robot with a 360° 2D LiDAR (12 m), an IMU on
`/mavros/imu/data` and a simulated GPS on `/gps_local`, in a world with two indoor rooms and an open
field outside.

```bash
roslaunch laser_scan_matcher_sim sim.launch
```

This opens Gazebo and RViz, runs all three matcher variants (`imu_gps` owns the TF) and drives the robot
along a built-in route: through both rooms, out of the east door into the open field, a loop where the
LiDAR sees almost nothing (so the GPS fallback takes over), and back inside. RViz shows the ground-truth
path in black and the estimate of each variant in colour; `trajectory_monitor` prints the position and
yaw error of every variant every 5 s and a summary when you stop it.

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `imu_gps` | Node that publishes `odom → base_link`: `basic`, `imu`, `imu_gps` |
| `compare` | `true` | Also run the other variants (odometry topics only) |
| `auto_drive` | `true` | Follow the built-in route; set `false` and use `rosrun teleop_twist_keyboard teleop_twist_keyboard.py` to drive yourself |
| `loop_route` | `false` | Repeat the route forever |
| `gui` / `rviz` | `true` | Start the Gazebo client / RViz |
| `laser_range_max` | `12.0` | LiDAR range [m]; lower it to make the open area start closer to the building |
| `laser_noise_stddev` | `0.01` | LiDAR range noise [m] |
| `gps_noise_stddev` | `0.05` | GPS noise per axis [m] |
| `gps_dropout` | `false` | Publish GPS only while the robot is outside the building |
| `infinite_scan_threshold` | `0.8` | Share of invalid beams that triggers the GPS fallback |

Tested headless (`gui:=false rviz:=false`) on Noetic with Gazebo 11: indoors all three variants stay
within about 3 cm of ground truth. Leaving the building, `basic` and `imu` degrade as the walls go out
of range and stop publishing in the open field; `imu` recovers on the way back thanks to the IMU yaw,
`basic` does not. `imu_gps` follows the whole route (max error about 0.22 m).

Topics in the simulation: `/scan`, `/mavros/imu/data`, `/gps_local`, `/cmd_vel`, `/wheel_odom` (wheel
encoders, no TF), `/ground_truth/odom` (Gazebo truth, world frame), `/paths/*` (for RViz).

## Usage

```bash
roslaunch laser_scan_matcher laser_scan_matcher.launch
roslaunch laser_scan_matcher laser_scan_matcher.launch variant:=imu base_frame:=base_link odom_frame:=odom
roslaunch laser_scan_matcher laser_scan_matcher.launch variant:=imu_gps compare:=true
```

Launch arguments: `variant` (`basic` | `imu` | `imu_gps`), `compare`, the frame and output parameters
below, `scan_topic`, `imu_topic`, `gps_topic`, and `csm_config` (path to a YAML file with CSM
parameters, default `config/csm.yaml`).

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `base_frame` | `base_link1` | Robot base frame |
| `odom_frame` | `odom1` | Odometry frame |
| `map_frame` | `map` | Map frame |
| `laser_frame` | `laser1` | Laser scanner frame |
| `publish_tf` | `true` | Publish `odom → base` TF |
| `publish_odom` | `true` | Publish odometry messages on `odom_topic` |
| `odom_topic` | `odom` | Base topic; `_imu` / `_imu_gps` are appended for the extended nodes |
| `kf_dist_linear` | `0.10` | Keyframe distance threshold [m] |
| `kf_dist_angular` | `0.1745` | Keyframe angle threshold [rad] (10°) |
| `infinite_scan_threshold` | `0.8` | Share of invalid beams that triggers the GPS fallback (`_imu_gps` only) |
| CSM parameters | see `config/csm.yaml` | e.g. `max_angular_correction_deg`, `max_linear_correction` for tuning the matcher |

### Topics

| Topic | Type | Direction | Nodes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in | all |
| `/mavros/imu/data` | `sensor_msgs/Imu` | in | `_imu`, `_imu_gps` |
| `/gps_local` | `geometry_msgs/Pose` | in | `_imu_gps` |
| `/odom`, `/odom_imu`, `/odom_imu_gps` | `nav_msgs/Odometry` | out | one per node |

## Package structure

```
laser_scan_matcher/
  src/laser_scan_matcher.cpp             basic scan matching
  src/laser_scan_matcher_imu.cpp         + IMU yaw prior
  src/laser_scan_matcher_imu_gps.cpp     + GPS fallback for sparse scans
  config/csm.yaml                        CSM parameters
  launch/laser_scan_matcher.launch       starts the selected variant(s)
laser_scan_matcher_sim/
  launch/sim.launch                      Gazebo + robot + matcher + RViz
  urdf/lsm_robot.urdf.xacro              diff-drive robot with 2D LiDAR and IMU
  worlds/lsm_test.world                  two rooms and an open field
  scripts/gps_simulator.py               ground truth -> noisy /gps_local
  scripts/auto_drive.py                  scripted route on /cmd_vel
  scripts/trajectory_monitor.py          paths and error vs ground truth
  rviz/lsm_sim.rviz
```

## Notes

- Sensors must be calibrated and their frames correct in TF; the IMU is expected from MAVROS
  (PX4 / ArduPilot) but any `sensor_msgs/Imu` source works with a topic remap.
- The GPS input is a local Cartesian pose (`geometry_msgs/Pose` on `/gps_local`), e.g. converted from
  the flight controller's local position.

## Changes in 1.1.0

- Builds on Noetic: headers are included from `include/laser_scan_matcher/`, CSM can come from
  `ros-noetic-csm`, `geometry_msgs` is declared, and `package.xml` lists real rosdep keys.
- Executables are named as the launch file expects (`laser_scan_matcher_imu`, `laser_scan_matcher_imu_gps`).
- `odom_topic` and `publish_odom` are read correctly; before, the topic was read from `publish_odom`
  and odometry was never published when launched with the default launch file.
- The `base → laser` transform is looked up in TF instead of always assumed to be identity.
- Odometry stamps and velocities use the scan time (works with `use_sim_time`), with no divide by zero
  on the first scan.
- `laser_scan_matcher_imu` and `_imu_gps` now use the IMU yaw change as the initial guess for CSM, as
  described above; in GPS fallback the heading comes from the IMU.
- Fixed a memory leak when a scan match fails.
- `csm_all.h` is included after the standard headers (its `min`/`max` macros broke the C++ build).
- New `laser_scan_matcher_sim` package and a GitHub Actions build.

## Credits and license

Scan matching uses the [Canonical Scan Matcher](https://github.com/AndreaCensi/csm) by Andrea Censi.
The basic node builds on the `laser_scan_matcher` from the
[scan_tools](https://github.com/CCNYRoboticsLab/scan_tools) package (CCNY Robotics Lab, BSD license).
The IMU and GPS variants were developed by Waseem Sajjad.

Released under the BSD 3-Clause license.

## Maintainer

Waseem Sajjad · [github.com/Waseem1109](https://github.com/Waseem1109)
