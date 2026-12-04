cmake_minimum_required(VERSION 3.5)
project(wheeltec_joy)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(BUILD_LEGACY_REMOTE "Build the legacy gripper and voice controller" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GalbotTeleopCommand.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

add_executable(wheeltec_joy_node src/wheeltec_joy_control.cpp)
set_target_properties(wheeltec_joy_node PROPERTIES OUTPUT_NAME wheeltec_joy)
ament_target_dependencies(wheeltec_joy_node rclcpp geometry_msgs sensor_msgs)

add_executable(galbot_joy_control src/galbot_joy_control.cpp)
target_include_directories(galbot_joy_control PRIVATE include)
ament_target_dependencies(
  galbot_joy_control rclcpp rcl_interfaces geometry_msgs sensor_msgs std_msgs
)
rosidl_target_interfaces(galbot_joy_control ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS wheeltec_joy_node galbot_joy_control DESTINATION lib/${PROJECT_NAME})
install(
  PROGRAMS src/galbot_base_bridge.py src/galbot_joy_device_guard.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES
    src/galbot_torso_control.py
    src/galbot_joint_trajectory.py
    src/galbot_arm_control.py
    src/galbot_arm_kinematics.py
    src/galbot_head_control.py
    src/galbot_teleop_protocol.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS scripts/run_galbot_joy.sh DESTINATION share/${PROJECT_NAME}/scripts)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_LEGACY_REMOTE)
  find_package(rclcpp_action REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(preset_voice REQUIRED)
  add_executable(joy_remote src/joy_remote.cpp)
  ament_target_dependencies(joy_remote rclcpp rclcpp_action sensor_msgs control_msgs preset_voice)
  install(TARGETS joy_remote DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Existing legacy sources do not pass all lint checks.
  ament_lint_auto_find_test_dependencies()

  add_executable(galbot_joy_safety_test test/galbot_joy_safety_test.cpp)
  target_include_directories(galbot_joy_safety_test PRIVATE include)
  add_test(NAME galbot_joy_safety COMMAND galbot_joy_safety_test)

  add_executable(galbot_teleop_safety_test test/galbot_teleop_safety_test.cpp)
  target_include_directories(galbot_teleop_safety_test PRIVATE include)
  add_test(NAME galbot_teleop_safety COMMAND galbot_teleop_safety_test)

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME galbot_base_bridge
    COMMAND ${Python3_EXECUTABLE} -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}/tests" -v
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
