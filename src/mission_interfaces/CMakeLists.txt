cmake_minimum_required(VERSION 3.8)
project(mission_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionState.msg"
  "msg/TargetColor.msg"
  "msg/KamikazeStatus.msg"
  "msg/Servo8ColorStatus.msg"
  "msg/Parkur3SelectedDetection.msg"
  "msg/Parkur3GuidanceStatus.msg"
  "msg/Parkur3MotionStatus.msg"
  "msg/Parkur3FcuFeedback.msg"
  "msg/Parkur3Readiness.msg"
  "msg/ArduRoverEkfStatus.msg"
  "msg/ObstacleFilterStatus.msg"
  "srv/SetTargetColor.srv"
  "srv/SetParkur.srv"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
