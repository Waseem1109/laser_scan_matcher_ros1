# Laser Scan Matcher

The `laser_scan_matcher` package is a ROS 1 package designed for 2D laser scan matching using the Canonical Scan Matcher (CSM) library. It provides three nodes for robot localization based on laser scan data, with optional IMU and GPS integration for enhanced performance in different environments.

## Overview

This package includes three nodes:
1. **laser_scan_matcher**: A basic scan matching node that estimates the robot's pose using laser scan data.
2. **laser_scan_matcher_imu**: Extends the basic node by incorporating IMU data to improve yaw estimation.
3. **laser_scan_matcher_imu_gps**: Further extends the functionality by integrating GPS data to handle scenarios where laser scans are unreliable (e.g., open environments with many invalid readings).

Each node subscribes to laser scan data and publishes odometry and transform information. The nodes are designed to work with ROS 1 and rely on the CSM library for scan matching.

## Features
- **Laser Scan Matching**: Uses the CSM library to match consecutive laser scans and estimate the robot's 2D pose (x, y, yaw).
- **IMU Integration**: The `laser_scan_matcher_imu` node uses IMU data to provide a more accurate yaw estimate.
- **GPS Integration**: The `laser_scan_matcher_imu_gps` node switches to GPS-based localization when laser scans have too many invalid readings (controlled by a threshold).
- **ROS Integration**: Publishes `nav_msgs/Odometry` and TF transforms, subscribes to `sensor_msgs/LaserScan`, `sensor_msgs/Imu`, and `geometry_msgs/Pose` (for GPS).
- **Configurable Parameters**: Supports customization of scan matching parameters, frame IDs, and publishing options via ROS parameters.

## Installation

### Prerequisites
- **ROS 1**: Tested with ROS Noetic or Melodic.
- **System Dependencies**:
  - **libgsl-dev**: GNU Scientific Library (GSL), required by CSM.
  - **libcsm**: Canonical Scan Matcher library, installed in `/usr/local` or discoverable via `pkg-config`.
- **ROS Dependencies**:
  - `nav_msgs`
  - `roscpp`
  - `sensor_msgs`
  - `std_msgs`
  - `tf`
  - `geometry_msgs`

Install system dependencies on Ubuntu:
```bash
sudo apt-get install libgsl-dev
```

For `libcsm`, you may need to build it from source:
```bash
git clone https://github.com/AndreaCensi/csm
cd csm
mkdir build && cd build
cmake ..
make
sudo make install
```

If the `libcsm` CMake configuration fails (e.g., `pkg-config` cannot find `csm`), you can build the `laser_scan_matcher` package in a separate workspace using `catkin_make_isolated`:
```bash
# Create a new workspace
mkdir -p ~/csm_ws/src
cd ~/csm_ws/src
git clone https://github.com/AndreaCensi/csm
git clone <repository_url> # Clone laser_scan_matcher repository
cd ~/csm_ws
catkin_make_isolated
source devel_isolated/setup.bash
```

### Building the Package
1. Clone the repository into your ROS workspace:
   ```bash
   cd ~/catkin_ws/src
   git clone <repository_url>
   ```
2. Build the workspace:
   ```bash
   cd ~/catkin_ws
   catkin_make
   ```
3. Source the workspace:
   ```bash
   source devel/setup.bash
   ```

## Usage

The package provides a single launch file, `laser_scan_matcher.launch`, which starts all three nodes with configurable parameters.

### Running the Nodes
Run the launch file:
```bash
roslaunch laser_scan_matcher laser_scan_matcher.launch
```

### Launch File Parameters
The following parameters can be set in the launch file or overridden on the command line:
- `base_frame` (default: `base_link1`): Frame ID of the robot's base.
- `odom_frame` (default: `odom1`): Frame ID for the odometry frame.
- `map_frame` (default: `map`): Frame ID for the map frame.
- `laser_frame` (default: `laser1`): Frame ID for the laser scanner.
- `publish_tf` (default: `true`): Whether to publish TF transforms.
- `publish_odom` (default: `true`): Whether to publish odometry messages.
- `odom_topic` (default: `odom`): Base topic name for odometry messages (appended with `_imu` or `_imu_gps` for respective nodes).
- `kf_dist_linear` (default: `0.10`): Linear distance threshold for keyframe creation (meters).
- `kf_dist_angular` (default: `0.174532925`): Angular threshold for keyframe creation (radians, ~10 degrees).
- `infinite_scan_threshold` (default: `0.8`): Threshold for invalid scan readings to trigger GPS fallback (only for `laser_scan_matcher_imu_gps`).
- CSM parameters (e.g., `max_angular_correction_deg`, `max_linear_correction`, etc.) for tuning scan matching behavior.

Example with custom parameters:
```bash
roslaunch laser_scan_matcher laser_scan_matcher.launch base_frame:=base_link odom_topic:=my_odom
```

### Topics
#### Subscribed Topics
- `/scan` (`sensor_msgs/LaserScan`): Laser scan data (all nodes).
- `/mavros/imu/data` (`sensor_msgs/Imu`): IMU data (`laser_scan_matcher_imu` and `laser_scan_matcher_imu_gps`).
- `/gps_local` (`geometry_msgs/Pose`): GPS pose data (`laser_scan_matcher_imu_gps`).

#### Published Topics
- `/odom`, `/odom_imu`, `/odom_imu_gps` (`nav_msgs/Odometry`): Odometry output for each node.

#### Published Transforms
- TF transform from `odom_frame` to `base_frame` (if `publish_tf` is `true`).

## Package Structure
- **src/**:
  - `laser_scan_matcher.cpp`: Basic scan matching node.
  - `laser_scan_matcher_imu.cpp`: Scan matching with IMU integration.
  - `laser_scan_matcher_imu_gps.cpp`: Scan matching with IMU and GPS integration.
- **launch/**:
  - `laser_scan_matcher.launch`: Launch file for all three nodes.
- **CMakeLists.txt**: Defines build rules for the nodes and installation of launch files.
- **package.xml**: Specifies dependencies and package metadata.

## Dependencies
### ROS Dependencies
- `nav_msgs`
- `roscpp`
- `sensor_msgs`
- `std_msgs`
- `tf`
- `geometry_msgs`

### System Dependencies
- `libgsl-dev`: GNU Scientific Library.
- `libcsm`: Canonical Scan Matcher library.

## Notes
- Ensure `libcsm` is installed and discoverable via `pkg-config` (e.g., `pkg-config --modversion csm`).
- If `libcsm` CMake fails, use `catkin_make_isolated` in a separate workspace as described above.
- The `laser_scan_matcher_imu_gps` node uses a threshold (`infinite_scan_threshold`) to determine when to rely on GPS data if laser scans are unreliable.
- The nodes assume the laser scanner and IMU/GPS sensors are properly calibrated and publishing data on the specified topics.

## License
This package is licensed under [TODO: Specify License, e.g., BSD, MIT]. See the `package.xml` for details.

## Maintainer
- Name: [Your Name]
- Email: [Your Email]

## Contributing
Contributions are welcome! Please submit pull requests or open issues on the GitHub repository.