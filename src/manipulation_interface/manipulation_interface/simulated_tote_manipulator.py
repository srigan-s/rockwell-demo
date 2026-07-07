import time

import rclpy
from dock_to_workcell_interfaces.action import ManipulateTote
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class SimulatedToteManipulator(Node):
    def __init__(self):
        super().__init__("simulated_tote_manipulator")
        self.declare_parameter("operation_duration_sec", 3.0)
        self.declare_parameter("fail_first_pick", False)

        self._tote_state = "at_pickup_station"
        self._pick_attempts = 0
        self._status_pub = self.create_publisher(
            String, "/manipulation/operation_status", 10
        )
        self._state_pub = self.create_publisher(String, "/manipulation/tote_state", 10)
        self._marker_pub = self.create_publisher(
            Marker, "/manipulation/tote_marker", 10
        )
        self._server = ActionServer(
            self,
            ManipulateTote,
            "manipulate_tote",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )
        self._timer = self.create_timer(0.5, self.publish_tote_state)
        self.get_logger().info("Simulated tote manipulator ready")

    def goal_callback(self, goal_request):
        if goal_request.operation not in ("pick", "place"):
            self.get_logger().warning(
                "Rejecting unsupported operation '%s'" % goal_request.operation
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        self.publish_status("CANCELING")
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        duration = float(self.get_parameter("operation_duration_sec").value)
        self.publish_status(f"{goal.operation.upper()}_STARTED")
        self.get_logger().info(
            "Starting %s for tote '%s' at station '%s'"
            % (goal.operation, goal.tote_id, goal.station_id)
        )

        feedback = ManipulateTote.Feedback()
        steps = 12
        for step in range(steps):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result = ManipulateTote.Result()
                result.success = False
                result.message = "Manipulation canceled"
                self.publish_status("CANCELED")
                return result

            feedback.state = f"{goal.operation.upper()}_IN_PROGRESS"
            feedback.progress = float(step + 1) / float(steps)
            goal_handle.publish_feedback(feedback)
            self.publish_status(f"{feedback.state}:{feedback.progress:.2f}")
            time.sleep(duration / steps)

        result = ManipulateTote.Result()
        if (
            goal.operation == "pick"
            and bool(self.get_parameter("fail_first_pick").value)
            and self._pick_attempts == 0
        ):
            self._pick_attempts += 1
            result.success = False
            result.message = "Injected first-pick failure"
            goal_handle.abort()
            self.publish_status("PICK_FAILED")
            return result

        if goal.operation == "pick":
            self._pick_attempts += 1
            self._tote_state = "attached_to_robot"
        elif goal.operation == "place":
            self._tote_state = "at_workcell"

        result.success = True
        result.message = f"{goal.operation} complete for {goal.tote_id}"
        goal_handle.succeed()
        self.publish_status(f"{goal.operation.upper()}_COMPLETE")
        self.publish_tote_state()
        return result

    def publish_status(self, value):
        msg = String()
        msg.data = value
        self._status_pub.publish(msg)

    def publish_tote_state(self):
        msg = String()
        msg.data = self._tote_state
        self._state_pub.publish(msg)

        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = "map"
        marker.ns = "tote"
        marker.id = 1
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        if self._tote_state == "at_pickup_station":
            marker.pose.position.x = 2.8
            marker.pose.position.y = 0.2
        elif self._tote_state == "attached_to_robot":
            marker.header.frame_id = "base_link"
            marker.pose.position.x = 0.0
            marker.pose.position.y = 0.0
            marker.pose.position.z = 0.45
        else:
            marker.pose.position.x = 7.0
            marker.pose.position.y = 1.6
        marker.pose.position.z = marker.pose.position.z or 0.18
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.45
        marker.scale.y = 0.32
        marker.scale.z = 0.24
        marker.color.r = 0.98
        marker.color.g = 0.72
        marker.color.b = 0.24
        marker.color.a = 1.0
        self._marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedToteManipulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
