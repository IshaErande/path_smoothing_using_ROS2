cmake_minimum_required(VERSION 3.8)
project(turtlebot_commander)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# --- 1. Basic Waypoint Node ---
add_executable(test_waypoints src/test_waypoints.cpp)
ament_target_dependencies(test_waypoints rclcpp geometry_msgs nav_msgs tf2 tf2_geometry_msgs)

add_executable(pid_testing 
  src/pid_testing.cpp 
  include/turtlebot_commander/PID/PID.cpp
)

add_executable(trapazoidal_profile_testing 
  src/trapazoidal_profile_testing.cpp 
  include/turtlebot_commander/PID/PID.cpp
)

add_executable(path_smoothing 
  src/path_smoothing.cpp 
  include/turtlebot_commander/PID/PID.cpp
)

target_include_directories(pid_testing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(path_smoothing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(trapazoidal_profile_testing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(pid_testing rclcpp geometry_msgs nav_msgs tf2 tf2_geometry_msgs)
ament_target_dependencies(path_smoothing rclcpp geometry_msgs nav_msgs tf2 tf2_geometry_msgs)
ament_target_dependencies(trapazoidal_profile_testing rclcpp geometry_msgs nav_msgs tf2 tf2_geometry_msgs)


install(TARGETS
  test_waypoints
  pid_testing
  trapazoidal_profile_testing
  path_smoothing
  DESTINATION lib/${PROJECT_NAME})

ament_package()