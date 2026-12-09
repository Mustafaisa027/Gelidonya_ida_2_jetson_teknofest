cmake_minimum_required(VERSION 3.8)
project(ardurover_ekf_adapter)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(mavlink REQUIRED)
find_package(mission_interfaces REQUIRED)

add_executable(ardurover_ekf_adapter_node src/ardurover_ekf_adapter_node.cpp)
target_compile_features(ardurover_ekf_adapter_node PUBLIC cxx_std_17)
target_include_directories(ardurover_ekf_adapter_node PRIVATE include)
ament_target_dependencies(ardurover_ekf_adapter_node
  rclcpp mavros_msgs mavlink mission_interfaces)

install(TARGETS ardurover_ekf_adapter_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ekf_health test/test_ekf_health.cpp)
  target_compile_features(test_ekf_health PUBLIC cxx_std_17)
  target_include_directories(test_ekf_health PRIVATE include)
  ament_target_dependencies(test_ekf_health mavlink)
endif()

ament_package()
