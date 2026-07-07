#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "dock_to_workcell_interfaces/action/dock.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class MockDockingController : public rclcpp::Node
{
public:
  using Dock = dock_to_workcell_interfaces::action::Dock;
  using GoalHandleDock = rclcpp_action::ServerGoalHandle<Dock>;

  MockDockingController()
  : Node("docking_controller")
  {
    docking_duration_sec_ = declare_parameter("docking_duration_sec", 2.5);
    final_position_error_ = declare_parameter("final_position_error", 0.025);
    final_yaw_error_ = declare_parameter("final_yaw_error", 0.015);
    fail_first_goal_ = declare_parameter("fail_first_goal", false);

    state_pub_ = create_publisher<std_msgs::msg::String>("/docking/state", 10);
    error_pub_ = create_publisher<std_msgs::msg::Float64>("/docking/error", 10);
    target_pose_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("/docking/target_pose", 10);

    action_server_ = rclcpp_action::create_server<Dock>(
      this,
      "dock",
      std::bind(&MockDockingController::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&MockDockingController::handle_cancel, this, std::placeholders::_1),
      std::bind(&MockDockingController::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Mock docking controller ready");
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Dock::Goal> goal)
  {
    RCLCPP_INFO(
      get_logger(), "Received docking goal for station '%s'", goal->station_id.c_str());
    publish_state("ACCEPTED");
    publish_target_pose(goal);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleDock>)
  {
    publish_state("CANCELING");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleDock> goal_handle)
  {
    std::thread{std::bind(&MockDockingController::execute, this, goal_handle)}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleDock> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Dock::Feedback>();
    const int steps = 10;

    for (int i = 0; i < steps; ++i) {
      if (goal_handle->is_canceling()) {
        auto result = std::make_shared<Dock::Result>();
        result->success = false;
        result->message = "Docking canceled";
        result->final_position_error = 1.0;
        result->final_yaw_error = 1.0;
        goal_handle->canceled(result);
        publish_state("CANCELED");
        return;
      }

      const double remaining = static_cast<double>(steps - i) / static_cast<double>(steps);
      feedback->position_error = final_position_error_ + remaining * 0.30;
      feedback->yaw_error = final_yaw_error_ + remaining * 0.20;
      feedback->state = "ALIGNING";
      goal_handle->publish_feedback(feedback);
      publish_state(feedback->state);
      publish_error(feedback->position_error);
      rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(docking_duration_sec_ / steps)));
    }

    auto result = std::make_shared<Dock::Result>();
    result->final_position_error = final_position_error_;
    result->final_yaw_error = final_yaw_error_;
    if (fail_first_goal_ && goals_seen_++ == 0) {
      result->success = false;
      result->message = "Injected mock docking failure at station " + goal->station_id;
      goal_handle->abort(result);
      publish_state("FAILED");
      RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
      return;
    }

    result->success = true;
    result->message = "Docked at " + goal->station_id;
    goal_handle->succeed(result);
    publish_state("DOCKED");
    publish_error(final_position_error_);
    RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
  }

  void publish_state(const std::string & state)
  {
    std_msgs::msg::String msg;
    msg.data = state;
    state_pub_->publish(msg);
  }

  void publish_error(const double error)
  {
    std_msgs::msg::Float64 msg;
    msg.data = error;
    error_pub_->publish(msg);
  }

  void publish_target_pose(const std::shared_ptr<const Dock::Goal> goal)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = "base_link";
    pose.pose.position.x = goal->target_offset_x;
    pose.pose.position.y = goal->target_offset_y;
    pose.pose.orientation.z = std::sin(goal->target_yaw * 0.5);
    pose.pose.orientation.w = std::cos(goal->target_yaw * 0.5);
    target_pose_pub_->publish(pose);
  }

  double docking_duration_sec_{2.5};
  double final_position_error_{0.025};
  double final_yaw_error_{0.015};
  bool fail_first_goal_{false};
  int goals_seen_{0};
  rclcpp_action::Server<Dock>::SharedPtr action_server_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr error_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MockDockingController>());
  rclcpp::shutdown();
  return 0;
}

