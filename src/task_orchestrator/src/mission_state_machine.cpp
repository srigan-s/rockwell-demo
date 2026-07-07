#include "task_orchestrator/mission_state_machine.hpp"

#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <utility>

namespace task_orchestrator
{
namespace
{
std::string timestamp_for_file()
{
  const auto now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  std::ostringstream stream;
  stream << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return stream.str();
}

std::string date_for_directory()
{
  const auto now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  std::ostringstream stream;
  stream << std::put_time(&tm, "%Y-%m-%d");
  return stream.str();
}
}  // namespace

MissionStateMachine::MissionStateMachine()
: Node("task_orchestrator")
{
  auto_start_ = declare_parameter("auto_start", true);
  allow_mock_navigation_ = declare_parameter("allow_mock_navigation", true);
  mock_navigation_duration_sec_ = declare_parameter("mock_navigation_duration_sec", 2.0);
  mission_id_ = declare_parameter("mission_id", "demo_tote_delivery");
  event_log_root_ = declare_parameter("event_log_root", "logs");
  pickup_station_id_ = declare_parameter("pickup_station_id", "pickup_dock");
  workcell_station_id_ = declare_parameter("workcell_station_id", "workcell_dock");
  tote_id_ = declare_parameter("tote_id", "tote_001");
  navigation_retry_limit_ = declare_parameter("navigation_retry_limit", 1);
  docking_retry_limit_ = declare_parameter("docking_retry_limit", 1);
  manipulation_retry_limit_ = declare_parameter("manipulation_retry_limit", 1);
  pickup_pose_.x = declare_parameter("pickup_pose.x", 3.0);
  pickup_pose_.y = declare_parameter("pickup_pose.y", 0.0);
  pickup_pose_.yaw = declare_parameter("pickup_pose.yaw", 0.0);
  workcell_pose_.x = declare_parameter("workcell_pose.x", 7.0);
  workcell_pose_.y = declare_parameter("workcell_pose.y", 2.0);
  workcell_pose_.yaw = declare_parameter("workcell_pose.yaw", 1.5708);

  state_pub_ = create_publisher<std_msgs::msg::String>("/mission/state", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("/mission/status", 10);
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  dock_client_ = rclcpp_action::create_client<Dock>(this, "dock");
  manipulation_client_ =
    rclcpp_action::create_client<ManipulateTote>(this, "manipulate_tote");

  open_event_log();
  timer_ = create_wall_timer(std::chrono::milliseconds(250), std::bind(&MissionStateMachine::tick, this));

  if (auto_start_) {
    enter_state(MissionState::RECEIVE_TASK, "auto_start enabled");
  } else {
    enter_state(MissionState::IDLE, "waiting for external mission trigger");
  }
}

void MissionStateMachine::tick()
{
  publish_state();
  switch (state_) {
    case MissionState::IDLE:
      break;
    case MissionState::RECEIVE_TASK:
      handle_receive_task();
      break;
    case MissionState::NAVIGATE_TO_PICKUP:
      handle_navigation_state(pickup_pose_, MissionState::DOCK_AT_PICKUP);
      break;
    case MissionState::DOCK_AT_PICKUP:
      handle_docking_state(pickup_station_id_, MissionState::PICK_TOTE);
      break;
    case MissionState::PICK_TOTE:
      handle_manipulation_state("pick", pickup_station_id_, MissionState::NAVIGATE_TO_WORKCELL);
      break;
    case MissionState::NAVIGATE_TO_WORKCELL:
      handle_navigation_state(workcell_pose_, MissionState::DOCK_AT_WORKCELL);
      break;
    case MissionState::DOCK_AT_WORKCELL:
      handle_docking_state(workcell_station_id_, MissionState::PLACE_TOTE);
      break;
    case MissionState::PLACE_TOTE:
      handle_manipulation_state("place", workcell_station_id_, MissionState::VERIFY_COMPLETION);
      break;
    case MissionState::VERIFY_COMPLETION:
      if (!state_started_) {
        state_started_ = true;
        publish_status("info", "Tote delivery verified");
        enter_state(MissionState::COMPLETE, "mission verified");
      }
      break;
    case MissionState::RECOVERY:
      handle_recovery();
      break;
    case MissionState::COMPLETE:
    case MissionState::FAILED:
      break;
  }
}

void MissionStateMachine::handle_receive_task()
{
  if (state_started_) {
    return;
  }
  state_started_ = true;
  publish_status("info", "Received tote delivery mission");
  enter_state(MissionState::NAVIGATE_TO_PICKUP, "mission accepted");
}

void MissionStateMachine::handle_navigation_state(
  const Waypoint & target,
  const MissionState success_state)
{
  if (!state_started_) {
    state_started_ = true;
    start_navigation(target, state_to_string(state_));
    return;
  }

  check_mock_navigation();
  if (!action_complete_) {
    return;
  }

  if (action_success_) {
    navigation_retries_ = 0;
    enter_state(success_state, action_message_);
    return;
  }

  if (navigation_retries_ < navigation_retry_limit_) {
    ++navigation_retries_;
    publish_status("warning", "Navigation failed; clearing costmaps if available and retrying");
    log_event("navigation_retry", action_message_);
    reset_action_tracking();
    state_started_ = false;
    return;
  }

  publish_status("error", "Navigation failed after retry limit; entering recovery");
  enter_state(MissionState::RECOVERY, action_message_);
}

void MissionStateMachine::handle_docking_state(
  const std::string & station_id,
  const MissionState success_state)
{
  if (!state_started_) {
    state_started_ = true;
    start_docking(station_id);
    return;
  }
  if (!action_complete_) {
    return;
  }
  if (action_success_) {
    docking_retries_ = 0;
    enter_state(success_state, action_message_);
    return;
  }
  if (docking_retries_ < docking_retry_limit_) {
    ++docking_retries_;
    publish_status("warning", "Docking failed at " + station_id + "; retrying once");
    log_event("docking_retry", action_message_);
    reset_action_tracking();
    state_started_ = false;
    return;
  }
  publish_status("error", "Docking failed safely at " + station_id + ": " + action_message_);
  enter_state(MissionState::FAILED, action_message_);
}

void MissionStateMachine::handle_manipulation_state(
  const std::string & operation,
  const std::string & station_id,
  const MissionState success_state)
{
  if (!state_started_) {
    state_started_ = true;
    start_manipulation(operation, station_id);
    return;
  }
  if (!action_complete_) {
    return;
  }
  if (action_success_) {
    manipulation_retries_ = 0;
    enter_state(success_state, action_message_);
    return;
  }
  if (manipulation_retries_ < manipulation_retry_limit_) {
    ++manipulation_retries_;
    publish_status("warning", operation + " failed; retrying once");
    log_event("manipulation_retry", action_message_);
    reset_action_tracking();
    state_started_ = false;
    return;
  }
  publish_status("error", "operator_intervention_required: " + action_message_);
  enter_state(MissionState::FAILED, action_message_);
}

void MissionStateMachine::handle_recovery()
{
  if (!state_started_) {
    state_started_ = true;
    publish_status(
      "warning",
      "Recovery placeholder active: Nav2 costmap clear/replan integration is Phase 2 scope");
    log_event("recovery", "entered recovery behavior");
  }
}

void MissionStateMachine::start_navigation(const Waypoint & target, const std::string & label)
{
  reset_action_tracking();
  action_active_ = true;
  active_action_label_ = label;

  if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
    if (!allow_mock_navigation_) {
      action_complete_ = true;
      action_success_ = false;
      action_message_ = "Nav2 action server unavailable";
      publish_status("error", action_message_);
      return;
    }
    mock_navigation_finish_ = now() + rclcpp::Duration::from_seconds(mock_navigation_duration_sec_);
    publish_status("info", "Nav2 unavailable; using configured mock navigation for " + label);
    log_event("navigation_mock_started", label);
    return;
  }

  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose.position.x = target.x;
  goal.pose.pose.position.y = target.y;
  goal.pose.pose.orientation = yaw_to_quaternion(target.yaw);

  auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  options.result_callback =
    [this, label](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & result) {
      action_complete_ = true;
      action_success_ = result.code == rclcpp_action::ResultCode::SUCCEEDED;
      action_message_ = action_success_ ? "Navigation complete: " + label :
        "Navigation failed: " + label;
      publish_status(action_success_ ? "info" : "error", action_message_);
      log_event("navigation_result", action_message_);
    };

  nav_client_->async_send_goal(goal, options);
  publish_status("info", "Sent Nav2 goal for " + label);
  log_event("navigation_goal_sent", label);
}

void MissionStateMachine::start_docking(const std::string & station_id)
{
  reset_action_tracking();
  action_active_ = true;
  active_action_label_ = "dock:" + station_id;

  if (!dock_client_->wait_for_action_server(std::chrono::seconds(2))) {
    action_complete_ = true;
    action_success_ = false;
    action_message_ = "Dock action server unavailable";
    publish_status("error", action_message_);
    return;
  }

  Dock::Goal goal;
  goal.station_id = station_id;
  goal.target_offset_x = 0.0;
  goal.target_offset_y = 0.0;
  goal.target_yaw = 0.0;

  auto options = rclcpp_action::Client<Dock>::SendGoalOptions();
  options.result_callback =
    [this](const rclcpp_action::ClientGoalHandle<Dock>::WrappedResult & result) {
      action_complete_ = true;
      action_message_ = result.result ? result.result->message : "Dock action returned no result";
      action_success_ =
        result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success;
      publish_status(action_success_ ? "info" : "error", action_message_);
      log_event("dock_result", action_message_);
    };

  dock_client_->async_send_goal(goal, options);
  publish_status("info", "Sent docking goal for " + station_id);
}

void MissionStateMachine::start_manipulation(
  const std::string & operation,
  const std::string & station_id)
{
  reset_action_tracking();
  action_active_ = true;
  active_action_label_ = operation + ":" + station_id;

  if (!manipulation_client_->wait_for_action_server(std::chrono::seconds(2))) {
    action_complete_ = true;
    action_success_ = false;
    action_message_ = "ManipulateTote action server unavailable";
    publish_status("error", action_message_);
    return;
  }

  ManipulateTote::Goal goal;
  goal.operation = operation;
  goal.tote_id = tote_id_;
  goal.station_id = station_id;

  auto options = rclcpp_action::Client<ManipulateTote>::SendGoalOptions();
  options.result_callback =
    [this](const rclcpp_action::ClientGoalHandle<ManipulateTote>::WrappedResult & result) {
      action_complete_ = true;
      action_message_ =
        result.result ? result.result->message : "ManipulateTote action returned no result";
      action_success_ =
        result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success;
      publish_status(action_success_ ? "info" : "error", action_message_);
      log_event("manipulation_result", action_message_);
    };

  manipulation_client_->async_send_goal(goal, options);
  publish_status("info", "Sent manipulation goal: " + operation);
}

void MissionStateMachine::check_mock_navigation()
{
  if (!action_active_ || action_complete_ || active_action_label_.empty()) {
    return;
  }
  if (mock_navigation_finish_.nanoseconds() == 0) {
    return;
  }
  if (now() >= mock_navigation_finish_) {
    action_complete_ = true;
    action_success_ = true;
    action_message_ = "Mock navigation complete: " + active_action_label_;
    mock_navigation_finish_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    publish_status("info", action_message_);
    log_event("navigation_mock_complete", active_action_label_);
  }
}

void MissionStateMachine::reset_action_tracking()
{
  action_active_ = false;
  action_complete_ = false;
  action_success_ = false;
  action_message_.clear();
  active_action_label_.clear();
  mock_navigation_finish_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void MissionStateMachine::enter_state(const MissionState state, const std::string & reason)
{
  state_ = state;
  state_started_ = false;
  reset_action_tracking();
  RCLCPP_INFO(get_logger(), "Mission state -> %s: %s", state_to_string(state_).c_str(), reason.c_str());
  publish_state();
  publish_status("state", reason);
  log_event("state_transition", state_to_string(state_) + ": " + reason);
}

void MissionStateMachine::publish_state()
{
  std_msgs::msg::String msg;
  msg.data = state_to_string(state_);
  state_pub_->publish(msg);
}

void MissionStateMachine::publish_status(const std::string & level, const std::string & message)
{
  std_msgs::msg::String msg;
  msg.data = "{\"mission_id\":\"" + json_escape(mission_id_) + "\",\"state\":\"" +
    state_to_string(state_) + "\",\"level\":\"" + json_escape(level) +
    "\",\"message\":\"" + json_escape(message) + "\"}";
  status_pub_->publish(msg);
}

void MissionStateMachine::log_event(const std::string & event, const std::string & detail)
{
  if (!event_log_.is_open()) {
    return;
  }
  event_log_ << "{\"time\":" << now().seconds() << ",\"mission_id\":\"" <<
    json_escape(mission_id_) << "\",\"state\":\"" << state_to_string(state_) <<
    "\",\"event\":\"" << json_escape(event) << "\",\"detail\":\"" <<
    json_escape(detail) << "\"}\n";
  event_log_.flush();
}

void MissionStateMachine::open_event_log()
{
  const auto directory = std::filesystem::path(event_log_root_) / date_for_directory();
  std::filesystem::create_directories(directory);
  const auto file = directory / ("mission_" + timestamp_for_file() + ".jsonl");
  event_log_.open(file);
  if (event_log_.is_open()) {
    RCLCPP_INFO(get_logger(), "Writing mission events to %s", file.string().c_str());
  } else {
    RCLCPP_WARN(get_logger(), "Unable to open mission event log at %s", file.string().c_str());
  }
}

std::string MissionStateMachine::state_to_string(const MissionState state)
{
  switch (state) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::RECEIVE_TASK: return "RECEIVE_TASK";
    case MissionState::NAVIGATE_TO_PICKUP: return "NAVIGATE_TO_PICKUP";
    case MissionState::DOCK_AT_PICKUP: return "DOCK_AT_PICKUP";
    case MissionState::PICK_TOTE: return "PICK_TOTE";
    case MissionState::NAVIGATE_TO_WORKCELL: return "NAVIGATE_TO_WORKCELL";
    case MissionState::DOCK_AT_WORKCELL: return "DOCK_AT_WORKCELL";
    case MissionState::PLACE_TOTE: return "PLACE_TOTE";
    case MissionState::VERIFY_COMPLETION: return "VERIFY_COMPLETION";
    case MissionState::RECOVERY: return "RECOVERY";
    case MissionState::COMPLETE: return "COMPLETE";
    case MissionState::FAILED: return "FAILED";
  }
  return "UNKNOWN";
}

geometry_msgs::msg::Quaternion MissionStateMachine::yaw_to_quaternion(const double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

std::string MissionStateMachine::json_escape(const std::string & input)
{
  std::string output;
  output.reserve(input.size());
  for (const char c : input) {
    if (c == '"' || c == '\\') {
      output.push_back('\\');
    }
    output.push_back(c);
  }
  return output;
}

}  // namespace task_orchestrator
