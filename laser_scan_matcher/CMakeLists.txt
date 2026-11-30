cmake_minimum_required(VERSION 3.0.2)
project(laser_scan_matcher)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf
)

# CSM (Canonical Scan Matcher) and GSL are found through pkg-config.
# On Noetic, `sudo apt install ros-noetic-csm` provides csm.pc under /opt/ros/noetic.
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSL REQUIRED gsl)
pkg_check_modules(CSM REQUIRED csm)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp sensor_msgs std_msgs tf
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${CSM_INCLUDE_DIRS}
  ${GSL_INCLUDE_DIRS}
)
link_directories(${CSM_LIBRARY_DIRS} ${GSL_LIBRARY_DIRS})

set(LSM_EXECUTABLES
  laser_scan_matcher
  laser_scan_matcher_imu
  laser_scan_matcher_imu_gps
)

foreach(exe ${LSM_EXECUTABLES})
  add_executable(${exe} src/${exe}.cpp)
  target_link_libraries(${exe} ${catkin_LIBRARIES} ${CSM_LIBRARIES} ${GSL_LIBRARIES})
  add_dependencies(${exe} ${catkin_EXPORTED_TARGETS})
endforeach()

install(TARGETS ${LSM_EXECUTABLES}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
