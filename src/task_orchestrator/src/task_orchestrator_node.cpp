#include "task_orchestrator/mission_state_machine.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<task_orchestrator::MissionStateMachine>());
  rclcpp::shutdown();
  return 0;
}

