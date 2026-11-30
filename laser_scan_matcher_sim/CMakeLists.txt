cmake_minimum_required(VERSION 3.0.2)
project(laser_scan_matcher_sim)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/auto_drive.py
  scripts/gps_simulator.py
  scripts/trajectory_monitor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch urdf worlds rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
