import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class MobileTaskDemo(Node):
    def __init__(self):
        super().__init__("mobile_task_demo")
        self.declare_parameter("enabled", True)
        self.declare_parameter("max_linear_speed", 0.36)
        self.declare_parameter("max_angular_speed", 0.85)
        self.declare_parameter("waypoint_tolerance", 0.12)
        self.declare_parameter("final_waypoint_tolerance", 0.08)
        self.declare_parameter("linear_command_sign", 1.0)
        self.declare_parameter("angular_command_sign", 1.0)
        self.declare_parameter("calibrate_linear_sign", True)
        self.declare_parameter("scripted_mission", False)
        self.declare_parameter("initial_drop_duration_sec", 6.0)
        self.declare_parameter("final_drop_duration_sec", 6.0)
        self.declare_parameter("navigation_timeout_sec", 36.0)

        self._mission_state = "STARTUP"
        self._active_path_name = ""
        self._waypoint_index = 0
        self._last_tick_error = ""
        self._script_stage = "initial_drop"
        self._script_stage_time = 0.0
        self._pose = (0.0, 0.0, 0.0)
        self._has_odom = False
        self._linear_sign = self._sign_parameter("linear_command_sign")
        self._angular_sign = self._sign_parameter("angular_command_sign")
        self._calibration_complete = False
        self._calibration_ticks = 0
        self._calibration_start_pose = None
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._mission_state_pub = self.create_publisher(String, "/mission/state", 10)
        self.create_subscription(String, "/mission/state", self._state_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self._timer = self.create_timer(0.1, self._tick)
        self.get_logger().info("Mobile base visual task demo ready")

    def _state_cb(self, msg):
        if bool(self.get_parameter("scripted_mission").value):
            return
        if msg.data != self._mission_state:
            self._active_path_name = ""
            self._waypoint_index = 0
        self._mission_state = msg.data

    def _odom_cb(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        self._has_odom = True
        self._pose = (
            position.x,
            position.y,
            self._yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w),
        )

    def _tick(self):
        cmd = Twist()
        try:
            if not bool(self.get_parameter("enabled").value):
                self._cmd_pub.publish(cmd)
                return
            if bool(self.get_parameter("scripted_mission").value):
                cmd = self._tick_scripted_mission()
                self._cmd_pub.publish(cmd)
                return
            if not self._has_odom:
                self._cmd_pub.publish(cmd)
                return

            path_name, waypoints = self._path_for_state()
            if waypoints:
                if path_name != self._active_path_name:
                    self._active_path_name = path_name
                    self._waypoint_index = 0
                    self.get_logger().info(f"Following visual path: {path_name}")
                if self._needs_calibration():
                    cmd = self._calibrate_linear_sign(waypoints[0])
                else:
                    cmd = self._follow_waypoints(waypoints)
        except Exception as exc:
            error = str(exc)
            if error != self._last_tick_error:
                self._last_tick_error = error
                self.get_logger().error(f"Mobile visual path follower paused: {error}")
        self._cmd_pub.publish(cmd)

    def _tick_scripted_mission(self):
        self._script_stage_time += 0.1
        cmd = Twist()

        if self._script_stage == "initial_drop":
            self._publish_mission_state("PICK_TOTE")
            if self._script_stage_time >= float(
                self.get_parameter("initial_drop_duration_sec").value
            ):
                self._enter_script_stage("drive_to_box")
            return cmd

        if self._script_stage == "drive_to_box":
            self._publish_mission_state("NAVIGATE_TO_WORKCELL")
            if not self._has_odom:
                return cmd

            path_name, waypoints = self._scripted_path()
            if path_name != self._active_path_name:
                self._active_path_name = path_name
                self._waypoint_index = 0
                self.get_logger().info(f"Following visual path: {path_name}")

            if self._needs_calibration():
                return self._calibrate_linear_sign(waypoints[0])

            cmd = self._follow_waypoints(waypoints)
            if self._waypoint_index >= len(waypoints):
                self._enter_script_stage("final_drop")
                return Twist()
            if self._script_stage_time >= float(self.get_parameter("navigation_timeout_sec").value):
                self.get_logger().warn("Still driving to final box; extending navigation window")
                self._script_stage_time = 0.0
            return cmd

        if self._script_stage == "final_drop":
            self._publish_mission_state("PLACE_TOTE")
            if self._script_stage_time >= float(
                self.get_parameter("final_drop_duration_sec").value
            ):
                self._enter_script_stage("complete")
            return cmd

        self._publish_mission_state("COMPLETE")
        return cmd

    def _enter_script_stage(self, stage):
        self._script_stage = stage
        self._script_stage_time = 0.0
        self._active_path_name = ""
        self._waypoint_index = 0
        if stage == "drive_to_box":
            self._calibration_complete = False
            self._calibration_ticks = 0
            self._calibration_start_pose = None
        self.get_logger().info(f"Scripted demo stage: {stage}")

    def _publish_mission_state(self, state):
        if state != self._mission_state:
            self._mission_state = state
            self._active_path_name = ""
            self._waypoint_index = 0
        msg = String()
        msg.data = state
        self._mission_state_pub.publish(msg)

    def _path_for_state(self):
        if self._mission_state == "NAVIGATE_TO_PICKUP":
            return "home_to_pickup", [
                (0.45, -0.55),
                (1.50, -0.75),
                (2.55, -0.75),
            ]
        if self._mission_state == "NAVIGATE_TO_WORKCELL":
            return "pickup_to_workcell", self._scripted_route_waypoints()[3:]
        return "", []

    def _scripted_path(self):
        return "home_to_raised_box", self._scripted_route_waypoints()

    def _scripted_route_waypoints(self):
        return [
            (0.45, -0.55),
            (1.50, -0.75),
            (4.25, -0.90),
            (4.75, 1.35),
            (5.25, 1.35),
        ]

    def _needs_calibration(self):
        return (
            bool(self.get_parameter("calibrate_linear_sign").value)
            and not self._calibration_complete
        )

    def _calibrate_linear_sign(self, first_waypoint):
        cmd = Twist()
        if self._calibration_start_pose is None:
            self._calibration_start_pose = self._pose
            self._calibration_ticks = 0
            self.get_logger().info("Calibrating visual path forward direction")

        if self._calibration_ticks < 8:
            self._calibration_ticks += 1
            cmd.linear.x = 0.08 * self._linear_sign
            return cmd

        start_x, start_y, _start_yaw = self._calibration_start_pose
        current_x, current_y, _current_yaw = self._pose
        target_x, target_y = first_waypoint
        target_dx = target_x - start_x
        target_dy = target_y - start_y
        target_distance = max(math.hypot(target_dx, target_dy), 0.001)
        move_dx = current_x - start_x
        move_dy = current_y - start_y
        progress = ((move_dx * target_dx) + (move_dy * target_dy)) / target_distance

        if progress < -0.02:
            self._linear_sign *= -1.0
            self.get_logger().warn("Forward command moved away from path; reversing linear command sign")
        else:
            self.get_logger().info("Forward command sign confirmed")

        self._calibration_complete = True
        return cmd

    def _follow_waypoints(self, waypoints):
        while self._waypoint_index < len(waypoints):
            target_x, target_y = waypoints[self._waypoint_index]
            tolerance = self._tolerance_for_waypoint(waypoints, self._waypoint_index)
            distance = self._distance_to(target_x, target_y)
            if distance >= tolerance:
                break
            self._waypoint_index += 1

        if self._waypoint_index >= len(waypoints):
            return Twist()

        target_x, target_y = waypoints[self._waypoint_index]
        return self._drive_forward_to(
            target_x,
            target_y,
            self._waypoint_index == len(waypoints) - 1,
        )

    def _distance_to(self, target_x, target_y):
        x, y, _yaw = self._pose
        return math.hypot(target_x - x, target_y - y)

    def _tolerance_for_waypoint(self, waypoints, index):
        if index == len(waypoints) - 1:
            return float(self.get_parameter("final_waypoint_tolerance").value)
        return float(self.get_parameter("waypoint_tolerance").value)

    def _drive_forward_to(self, target_x, target_y, is_final_waypoint=False):
        x, y, yaw = self._pose
        dx = target_x - x
        dy = target_y - y
        distance = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        heading_error = self._normalize_angle(heading - yaw)
        tolerance = (
            float(self.get_parameter("final_waypoint_tolerance").value)
            if is_final_waypoint
            else float(self.get_parameter("waypoint_tolerance").value)
        )

        cmd = Twist()
        if distance < tolerance:
            return cmd

        max_linear = float(self.get_parameter("max_linear_speed").value)
        if is_final_waypoint:
            max_linear = min(max_linear, 0.18)
        max_angular = float(self.get_parameter("max_angular_speed").value)
        cmd.angular.z = (
            self._angular_sign * self._clamp(2.0 * heading_error, -max_angular, max_angular)
        )

        if abs(heading_error) < 0.35:
            alignment_scale = max(0.35, 1.0 - abs(heading_error) / 0.35)
            min_linear = 0.05 if is_final_waypoint else 0.10
            forward_speed = min(max_linear, max(min_linear, 0.45 * distance)) * alignment_scale
            cmd.linear.x = self._linear_sign * forward_speed
        return cmd

    def _sign_parameter(self, name):
        value = float(self.get_parameter(name).value)
        return -1.0 if value < 0.0 else 1.0

    @staticmethod
    def _yaw_from_quaternion(x, y, z, w):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(angle):
        while angle > math.pi:
            angle -= math.tau
        while angle < -math.pi:
            angle += math.tau
        return angle

    @staticmethod
    def _clamp(value, lower, upper):
        return max(lower, min(upper, value))


def main(args=None):
    rclpy.init(args=args)
    node = MobileTaskDemo()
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
