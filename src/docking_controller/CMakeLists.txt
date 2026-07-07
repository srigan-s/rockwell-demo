cmake_minimum_required(VERSION 3.8)
project(docking_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dock_to_workcell_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)

add_library(docking_tolerance INTERFACE)
target_include_directories(docking_tolerance INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(mock_docking_controller src/mock_docking_controller.cpp)
target_include_directories(mock_docking_controller PRIVATE include)
ament_target_dependencies(mock_docking_controller
  dock_to_workcell_interfaces
  geometry_msgs
  rclcpp
  rclcpp_action
  std_msgs)

install(TARGETS mock_docking_controller
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)

ament_package()

