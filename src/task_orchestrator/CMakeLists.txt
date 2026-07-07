cmake_minimum_required(VERSION 3.8)
project(task_orchestrator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dock_to_workcell_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(task_orchestrator_node
  src/mission_state_machine.cpp
  src/task_orchestrator_node.cpp)
target_include_directories(task_orchestrator_node PRIVATE include)
ament_target_dependencies(task_orchestrator_node
  dock_to_workcell_interfaces
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs)
target_compile_features(task_orchestrator_node PRIVATE cxx_std_17)

install(TARGETS task_orchestrator_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)

ament_package()

