#pragma once

#include <chrono>
#include <fstream>
#include <memory>
#include <string>

#include "dock_to_workcell_interfaces/action/dock.hpp"
#include "dock_to_workcell_interfaces/action/manipulate_tote.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

namespace task_orchestrator
{

enum class MissionState
{
  IDLE,
  RECEIVE_TASK,
  NAVIGATE_TO_PICKUP,
  DOCK_AT_PICKUP,
  PICK_TOTE,
  NAVIGATE_TO_WORKCELL,
  DOCK_AT_WORKCELL,
  PLACE_TOTE,
  VERIFY_COMPLETION,
  RECOVERY,
  COMPLETE,
  FAILED
};

struct Waypoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

class MissionStateMachine : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using Dock = dock_to_workcell_interfaces::action::Dock;
  using ManipulateTote = dock_to_workcell_interfaces::action::ManipulateTote;

  MissionStateMachine();

private:
  void tick();
  void enter_state(MissionState state, const std::string & reason);
  void publish_state();
  void publish_status(const std::string & level, const std::string & message);
  void log_event(const std::string & event, const std::string & detail);

  void handle_receive_task();
  void handle_navigation_state(const Waypoint & target, MissionState success_state);
  void handle_docking_state(const std::string & station_id, MissionState success_state);
  void handle_manipulation_state(
    const std::string & operation,
    const std::string & station_id,
    MissionState success_state);
  void handle_recovery();

  void start_navigation(const Waypoint & target, const std::string & label);
  void start_docking(const std::string & station_id);
  void start_manipulation(const std::string & operation, const std::string & station_id);
  void reset_action_tracking();
  void check_mock_navigation();
  void open_event_log();

  static std::string state_to_string(MissionState state);
  static geometry_msgs::msg::Quaternion yaw_to_quaternion(double yaw);
  static std::string json_escape(const std::string & input);

  MissionState state_{MissionState::IDLE};
  bool state_started_{false};
  bool action_active_{false};
  bool action_complete_{false};
  bool action_success_{false};
  std::string action_message_;
  std::string active_action_label_;
  rclcpp::Time mock_navigation_finish_;

  bool auto_start_{true};
  bool allow_mock_navigation_{true};
  double mock_navigation_duration_sec_{2.0};
  std::string mission_id_;
  std::string event_log_root_;
  std::string pickup_station_id_;
  std::string workcell_station_id_;
  std::string tote_id_;
  Waypoint pickup_pose_;
  Waypoint workcell_pose_;
  int navigation_retry_limit_{1};
  int docking_retry_limit_{1};
  int manipulation_retry_limit_{1};
  int navigation_retries_{0};
  int docking_retries_{0};
  int manipulation_retries_{0};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<Dock>::SharedPtr dock_client_;
  rclcpp_action::Client<ManipulateTote>::SharedPtr manipulation_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::ofstream event_log_;
};

}  // namespace task_orchestrator

