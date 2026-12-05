cmake_minimum_required(VERSION 3.8)
project(tello_pilot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)


# ar_detector: detects the AR marker and broadcasts its TF
add_executable(ar_detector src/ar_detector_tf2.cpp)
ament_target_dependencies(ar_detector
  rclcpp OpenCV cv_bridge sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

# pid_controller: publishes /pid_vel toward the marker
add_executable(pid_controller src/pid_controller.cpp)
ament_target_dependencies(pid_controller
  rclcpp geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

# cmd_multiplexer: selects /cmd_vel from joystick or /pid_vel
add_executable(cmd_multiplexer src/cmd_multiplexer.cpp)
ament_target_dependencies(cmd_multiplexer
  rclcpp sensor_msgs geometry_msgs)

install(TARGETS ar_detector pid_controller cmd_multiplexer
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
