import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String


class ArmMotionDemo(Node):
    def __init__(self):
        super().__init__("arm_motion_demo")
        self.declare_parameter("idle_cycle_duration_sec", 8.0)
        self.declare_parameter("task_cycle_duration_sec", 5.0)
        self.declare_parameter("simple_dropoff_demo", True)
        self.declare_parameter("simple_dropoff_duration_sec", 6.0)
        self.declare_parameter("scripted_two_drop_demo", False)
        self.declare_parameter("start_immediately", True)

        self._mission_state = "STARTUP"
        self._time = 0.0
        self._state_time = 0.0
        self._pose = (0.0, 0.0)
        self._pickup_arrival_time = None
        self._box_drop_position = 0.66
        self._hidden_payload_position = 1.80
        self._last_positions = {
            "shoulder_joint": 0.0,
            "elbow_joint": 0.0,
            "wrist_joint": 0.0,
            "left_gripper_finger_joint": 0.035,
            "right_gripper_finger_joint": 0.035,
            "carried_tote_drop_joint": 0.0,
        }

        self._joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._command_pubs = {
            "shoulder_joint": self.create_publisher(Float64, "/arm/shoulder_position", 10),
            "elbow_joint": self.create_publisher(Float64, "/arm/elbow_position", 10),
            "wrist_joint": self.create_publisher(Float64, "/arm/wrist_position", 10),
            "left_gripper_finger_joint": self.create_publisher(
                Float64, "/arm/left_finger_position", 10
            ),
            "right_gripper_finger_joint": self.create_publisher(
                Float64, "/arm/right_finger_position", 10
            ),
            "carried_tote_drop_joint": self.create_publisher(
                Float64, "/arm/tote_drop_position", 10
            ),
        }
        self.create_subscription(String, "/mission/state", self._mission_state_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self._timer = self.create_timer(0.05, self._tick)
        if bool(self.get_parameter("scripted_two_drop_demo").value):
            self.get_logger().info("Scripted two-drop Gazebo arm demo active")
        elif bool(self.get_parameter("simple_dropoff_demo").value):
            self.get_logger().info("Simple Gazebo drop-off demo active")
        else:
            self.get_logger().info("Gazebo arm motion demo following mission state")

    def _mission_state_cb(self, msg):
        if msg.data != self._mission_state:
            self._state_time = 0.0
            if msg.data in ("RECEIVE_TASK", "NAVIGATE_TO_PICKUP"):
                self._pickup_arrival_time = None
        self._mission_state = msg.data

    def _odom_cb(self, msg):
        position = msg.pose.pose.position
        self._pose = (position.x, position.y)
        if self._pickup_arrival_time is not None:
            return
        if self._mission_state not in ("NAVIGATE_TO_PICKUP", "DOCK_AT_PICKUP", "PICK_TOTE"):
            return
        if position.x >= 2.30 and abs(position.y) <= 0.45:
            self._pickup_arrival_time = self._time
            self.get_logger().info("Pickup station reached; opening gripper over receiving box")

    def _tick(self):
        self._time += 0.05
        self._state_time += 0.05
        positions = self._target_positions()
        self._last_positions = positions

        for name, value in positions.items():
            msg = Float64()
            msg.data = value
            self._command_pubs[name].publish(msg)

        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = list(positions.keys())
        joint_state.position = list(positions.values())
        self._joint_state_pub.publish(joint_state)

    def _target_positions(self):
        if bool(self.get_parameter("scripted_two_drop_demo").value):
            return self._scripted_two_drop_pose()

        if bool(self.get_parameter("simple_dropoff_demo").value):
            return self._simple_dropoff_pose()

        if self._pickup_arrival_time is not None and self._mission_state in (
            "NAVIGATE_TO_PICKUP",
            "DOCK_AT_PICKUP",
            "PICK_TOTE",
        ):
            if self._pickup_lift_active():
                return self._pickup_lift_pose()
            return self._pickup_released_pose()

        if self._mission_state == "PICK_TOTE":
            cycle = max(float(self.get_parameter("task_cycle_duration_sec").value), 1.5)
            phase = min(self._state_time / cycle, 0.999)
            return self._task_cycle(phase, self._mission_state)
        if self._mission_state == "PLACE_TOTE":
            cycle = max(float(self.get_parameter("task_cycle_duration_sec").value), 1.5)
            phase = min(self._state_time / cycle, 0.999)
            return self._final_pickup_pose(phase)
        if self._mission_state == "NAVIGATE_TO_WORKCELL":
            return self._post_drop_travel_pose()
        if self._mission_state == "DOCK_AT_WORKCELL":
            return self._final_approach_pose()
        if self._mission_state in ("VERIFY_COMPLETION", "COMPLETE"):
            return self._final_carried_pose()
        if bool(self.get_parameter("start_immediately").value):
            cycle = max(float(self.get_parameter("idle_cycle_duration_sec").value), 2.0)
            phase = (self._time % cycle) / cycle
            return self._idle_cycle(phase)
        return self._last_positions

    def _simple_dropoff_pose(self):
        duration = max(float(self.get_parameter("simple_dropoff_duration_sec").value), 2.0)
        phase = (self._time % duration) / duration
        return self._drop_cycle_pose(phase, reload_after=True)

    def _scripted_two_drop_pose(self):
        duration = max(float(self.get_parameter("simple_dropoff_duration_sec").value), 2.0)
        phase = min(self._state_time / duration, 0.999)

        if self._mission_state in ("STARTUP", "RECEIVE_TASK", "PICK_TOTE"):
            return self._drop_cycle_pose(phase, reload_after=True)
        if self._mission_state == "NAVIGATE_TO_WORKCELL":
            return self._travel_with_payload_pose()
        if self._mission_state in ("DOCK_AT_WORKCELL", "PLACE_TOTE"):
            return self._drop_cycle_pose(phase, reload_after=False)
        if self._mission_state in ("VERIFY_COMPLETION", "COMPLETE"):
            return self._simple_released_pose()
        return self._travel_with_payload_pose()

    def _drop_cycle_pose(self, phase, reload_after):
        ready = self._pickup_ready_pose()
        lifted = self._simple_lifted_pose()
        released = self._simple_released_pose()
        hidden_released = self._simple_released_pose()
        hidden_released["carried_tote_drop_joint"] = self._hidden_payload_position
        empty_ready = self._pickup_ready_pose()
        empty_ready["left_gripper_finger_joint"] = 0.045
        empty_ready["right_gripper_finger_joint"] = 0.045
        empty_ready["carried_tote_drop_joint"] = self._hidden_payload_position

        if phase < 0.32:
            return self._blend_pose(ready, lifted, phase / 0.32)
        if phase < 0.56:
            return self._blend_pose(lifted, released, (phase - 0.32) / 0.24)
        if phase < 0.72:
            return released
        if not reload_after:
            return released
        if phase < 0.80:
            return self._blend_pose(released, hidden_released, (phase - 0.72) / 0.08)
        if phase < 0.96:
            return self._blend_pose(hidden_released, empty_ready, (phase - 0.80) / 0.16)
        return ready if reload_after else empty_ready

    def _idle_cycle(self, phase):
        sweep = math.sin(phase * math.tau)
        reach = math.sin((phase * math.tau) + 0.8)
        finger = 0.028 + 0.012 * (0.5 + 0.5 * math.sin((phase * math.tau) + 2.0))
        return {
            "shoulder_joint": 0.18 + 0.18 * sweep,
            "elbow_joint": -0.45 + 0.28 * reach,
            "wrist_joint": 0.45 * math.sin((phase * math.tau) + 1.6),
            "left_gripper_finger_joint": finger,
            "right_gripper_finger_joint": finger,
            "carried_tote_drop_joint": 0.0,
        }

    def _task_cycle(self, phase, mission_state):
        if mission_state == "PICK_TOTE":
            return self._pickup_lift_pose(phase)
        return self._delivered_pose()

    def _pickup_lift_active(self):
        return (
            self._pickup_arrival_time is not None
            and self._time - self._pickup_arrival_time < 7.0
        )

    def _pickup_lift_pose(self, phase=None):
        if phase is None:
            elapsed = self._time - self._pickup_arrival_time
            phase = min(max(elapsed / 7.0, 0.0), 1.0)

        ready = self._pickup_ready_pose()
        lifted = self._pickup_lifted_pose()
        released = self._pickup_released_pose()
        if phase < 0.55:
            alpha = phase / 0.55
            return {
                "shoulder_joint": self._lerp(
                    ready["shoulder_joint"], lifted["shoulder_joint"], alpha
                ),
                "elbow_joint": self._lerp(ready["elbow_joint"], lifted["elbow_joint"], alpha),
                "wrist_joint": self._lerp(ready["wrist_joint"], lifted["wrist_joint"], alpha),
                "left_gripper_finger_joint": lifted["left_gripper_finger_joint"],
                "right_gripper_finger_joint": lifted["right_gripper_finger_joint"],
                "carried_tote_drop_joint": 0.0,
            }

        if phase < 0.86:
            alpha = (phase - 0.55) / 0.31
            finger = self._lerp(
                lifted["left_gripper_finger_joint"],
                released["left_gripper_finger_joint"],
                alpha,
            )
            tote_drop = self._lerp(0.0, released["carried_tote_drop_joint"], alpha)
            return {
                "shoulder_joint": lifted["shoulder_joint"],
                "elbow_joint": lifted["elbow_joint"],
                "wrist_joint": lifted["wrist_joint"],
                "left_gripper_finger_joint": finger,
                "right_gripper_finger_joint": finger,
                "carried_tote_drop_joint": tote_drop,
            }

        return released

    def _pickup_ready_pose(self):
        return {
            "shoulder_joint": 0.18,
            "elbow_joint": -0.45,
            "wrist_joint": 0.10,
            "left_gripper_finger_joint": 0.006,
            "right_gripper_finger_joint": 0.006,
            "carried_tote_drop_joint": 0.0,
        }

    def _empty_ready_pose(self):
        pose = self._pickup_ready_pose()
        pose["left_gripper_finger_joint"] = 0.045
        pose["right_gripper_finger_joint"] = 0.045
        pose["carried_tote_drop_joint"] = self._hidden_payload_position
        return pose

    def _travel_with_payload_pose(self):
        pose = self._pickup_ready_pose()
        pose["shoulder_joint"] = -0.05
        pose["elbow_joint"] = -0.55
        pose["wrist_joint"] = 0.10
        return pose

    def _pickup_lifted_pose(self):
        return {
            "shoulder_joint": -0.75,
            "elbow_joint": -0.75,
            "wrist_joint": 1.20,
            "left_gripper_finger_joint": 0.006,
            "right_gripper_finger_joint": 0.006,
            "carried_tote_drop_joint": 0.0,
        }

    def _pickup_released_pose(self):
        return {
            "shoulder_joint": -0.75,
            "elbow_joint": -0.75,
            "wrist_joint": 1.20,
            "left_gripper_finger_joint": 0.045,
            "right_gripper_finger_joint": 0.045,
            "carried_tote_drop_joint": self._box_drop_position,
        }

    def _simple_lifted_pose(self):
        return {
            "shoulder_joint": -0.45,
            "elbow_joint": -0.15,
            "wrist_joint": 0.0,
            "left_gripper_finger_joint": 0.006,
            "right_gripper_finger_joint": 0.006,
            "carried_tote_drop_joint": 0.0,
        }

    def _simple_released_pose(self):
        return {
            "shoulder_joint": -0.45,
            "elbow_joint": -0.15,
            "wrist_joint": 0.0,
            "left_gripper_finger_joint": 0.045,
            "right_gripper_finger_joint": 0.045,
            "carried_tote_drop_joint": self._box_drop_position,
        }

    def _post_drop_travel_pose(self):
        pose = self._pickup_released_pose()
        pose["carried_tote_drop_joint"] = self._hidden_payload_position
        return pose

    def _final_approach_pose(self):
        return {
            "shoulder_joint": 0.55,
            "elbow_joint": -0.45,
            "wrist_joint": 0.0,
            "left_gripper_finger_joint": 0.045,
            "right_gripper_finger_joint": 0.045,
            "carried_tote_drop_joint": self._hidden_payload_position,
        }

    def _final_ground_pose(self):
        return {
            "shoulder_joint": 0.55,
            "elbow_joint": -0.45,
            "wrist_joint": 0.0,
            "left_gripper_finger_joint": 0.045,
            "right_gripper_finger_joint": 0.045,
            "carried_tote_drop_joint": 0.0,
        }

    def _final_grasp_pose(self):
        pose = self._final_ground_pose()
        pose["left_gripper_finger_joint"] = 0.006
        pose["right_gripper_finger_joint"] = 0.006
        return pose

    def _final_carried_pose(self):
        return {
            "shoulder_joint": -0.20,
            "elbow_joint": -0.45,
            "wrist_joint": 0.20,
            "left_gripper_finger_joint": 0.006,
            "right_gripper_finger_joint": 0.006,
            "carried_tote_drop_joint": 0.0,
        }

    def _final_pickup_pose(self, phase):
        approach = self._final_approach_pose()
        ground = self._final_ground_pose()
        grasp = self._final_grasp_pose()
        carried = self._final_carried_pose()

        if phase < 0.35:
            alpha = phase / 0.35
            return self._blend_pose(approach, ground, alpha, hide_payload=True)
        if phase < 0.55:
            alpha = (phase - 0.35) / 0.20
            return self._blend_pose(ground, grasp, alpha)
        if phase < 0.90:
            alpha = (phase - 0.55) / 0.35
            return self._blend_pose(grasp, carried, alpha)
        return carried

    def _carry_pose(self):
        return self._pickup_lifted_pose()

    def _delivered_pose(self):
        return self._pickup_released_pose()

    def _blend_pose(self, start, end, alpha, hide_payload=False):
        blended = {}
        for name, start_value in start.items():
            blended[name] = self._lerp(start_value, end[name], alpha)
        if hide_payload:
            blended["carried_tote_drop_joint"] = self._hidden_payload_position
        return blended

    @staticmethod
    def _lerp(start, end, alpha):
        smooth = alpha * alpha * (3.0 - 2.0 * alpha)
        return start + (end - start) * smooth


def main(args=None):
    rclpy.init(args=args)
    node = ArmMotionDemo()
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
