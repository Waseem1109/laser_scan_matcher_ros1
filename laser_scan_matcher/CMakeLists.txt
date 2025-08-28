cmake_minimum_required(VERSION 3.0.2)
project(laser_scan_matcher)

# Enable C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Find catkin and required ROS packages
find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf
)

# Find GSL (required by csm)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSL REQUIRED gsl)
if(NOT GSL_FOUND)
  message(FATAL_ERROR "GSL library not found. Please install libgsl-dev.")
endif()

# Find csm library using pkg-config
pkg_check_modules(CSM REQUIRED csm)
if(NOT CSM_FOUND)
  message(FATAL_ERROR "CSM library not found. Please ensure it is installed in /usr/local.")
endif()

# Declare catkin package
catkin_package(
  CATKIN_DEPENDS nav_msgs roscpp sensor_msgs std_msgs tf
)

# Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CSM_INCLUDE_DIRS}
  ${GSL_INCLUDE_DIRS}
)

# Declare executable
add_executable(${PROJECT_NAME} src/laser_scan_matcher.cpp)
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${CSM_LIBRARIES} ${GSL_LIBRARIES})
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})

add_executable(laser_scan_imu src/laser_scan_matcher_imu.cpp)
target_link_libraries(laser_scan_imu ${catkin_LIBRARIES} ${CSM_LIBRARIES} ${GSL_LIBRARIES})
add_dependencies(laser_scan_imu ${catkin_EXPORTED_TARGETS})

add_executable(laser_scan_imu_gps src/laser_scan_matcher_imu_gps.cpp)
target_link_libraries(laser_scan_imu_gps ${catkin_LIBRARIES} ${CSM_LIBRARIES} ${GSL_LIBRARIES})
add_dependencies(laser_scan_imu_gps ${catkin_EXPORTED_TARGETS})

# Install executable
install(TARGETS ${PROJECT_NAME} laser_scan_imu laser_scan_imu_gps
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)
