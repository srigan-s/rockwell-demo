import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool_value(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _launch_setup(context, *_args, **_kwargs):
    bringup_share = get_package_share_directory("dock_to_workcell_bringup")
    repo_root = os.getcwd()
    world_file = LaunchConfiguration("world_file").perform(context)
    mission_file = LaunchConfiguration("mission_file").perform(context)
    headless = _bool_value(context, "headless")
    auto_start = _bool_value(context, "auto_start")
    simple_demo = _bool_value(context, "simple_demo")
    simple_dropoff_demo = _bool_value(context, "simple_dropoff_demo")
    drive_path_demo = _bool_value(context, "drive_path_demo")
    scripted_two_drop_demo = _bool_value(context, "scripted_two_drop_demo")

    if not os.path.isabs(world_file):
        world_file = os.path.join(repo_root, world_file)
    if not os.path.isabs(mission_file):
        mission_file = os.path.join(repo_root, mission_file)

    urdf_file = os.path.join(bringup_share, "urdf", "mobile_manipulator.urdf")
    with open(urdf_file, "r", encoding="utf-8") as robot_file:
        robot_description = robot_file.read()

    gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
    )
    gz_args = f"-r {'-s ' if headless else ''}{world_file}"

    bridge_arguments = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/arm/shoulder_position@std_msgs/msg/Float64]gz.msgs.Double",
        "/arm/elbow_position@std_msgs/msg/Float64]gz.msgs.Double",
        "/arm/wrist_position@std_msgs/msg/Float64]gz.msgs.Double",
        "/arm/left_finger_position@std_msgs/msg/Float64]gz.msgs.Double",
        "/arm/right_finger_position@std_msgs/msg/Float64]gz.msgs.Double",
        "/arm/tote_drop_position@std_msgs/msg/Float64]gz.msgs.Double",
    ]

    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
                {"robot_description": robot_description},
            ],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name",
                "dock_to_workcell_robot",
                "-topic",
                "robot_description",
                "-x",
                "0",
                "-y",
                "0",
                "-z",
                "0.03",
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=bridge_arguments,
            output="screen",
        ),
        Node(
            package="dock_to_workcell_bringup",
            executable="arm_motion_demo",
            name="arm_motion_demo",
            parameters=[
                {
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "simple_dropoff_demo": simple_dropoff_demo,
                    "simple_dropoff_duration_sec": 6.0,
                    "scripted_two_drop_demo": scripted_two_drop_demo,
                    "task_cycle_duration_sec": 4.0,
                    "idle_cycle_duration_sec": 8.0,
                }
            ],
            output="screen",
        ),
    ]

    if scripted_two_drop_demo:
        nodes.append(
            Node(
                package="dock_to_workcell_bringup",
                executable="mobile_task_demo",
                name="mobile_task_demo",
                parameters=[
                    {
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "enabled": drive_path_demo,
                        "scripted_mission": True,
                        "max_linear_speed": 0.36,
                        "max_angular_speed": 0.85,
                        "waypoint_tolerance": 0.12,
                        "final_waypoint_tolerance": 0.08,
                        "calibrate_linear_sign": False,
                        "initial_drop_duration_sec": 6.0,
                        "final_drop_duration_sec": 6.0,
                        "navigation_timeout_sec": 75.0,
                    }
                ],
                output="screen",
            )
        )
    elif not simple_demo:
        nodes.extend(
            [
                Node(
                    package="dock_to_workcell_bringup",
                    executable="mobile_task_demo",
                    name="mobile_task_demo",
                    parameters=[
                        {
                            "use_sim_time": LaunchConfiguration("use_sim_time"),
                            "enabled": drive_path_demo,
                            "scripted_mission": False,
                            "max_linear_speed": 0.36,
                            "max_angular_speed": 0.85,
                            "waypoint_tolerance": 0.12,
                            "final_waypoint_tolerance": 0.08,
                            "calibrate_linear_sign": True,
                        }
                    ],
                    output="screen",
                ),
                Node(
                    package="docking_controller",
                    executable="mock_docking_controller",
                    name="docking_controller",
                    parameters=[
                        os.path.join(repo_root, "config", "docking.yaml"),
                        {"use_sim_time": LaunchConfiguration("use_sim_time")},
                    ],
                    output="screen",
                ),
                Node(
                    package="manipulation_interface",
                    executable="simulated_tote_manipulator",
                    name="simulated_tote_manipulator",
                    parameters=[
                        {
                            "use_sim_time": LaunchConfiguration("use_sim_time"),
                            "fail_first_pick": False,
                            "operation_duration_sec": 5.5,
                        }
                    ],
                    output="screen",
                ),
                Node(
                    package="task_orchestrator",
                    executable="task_orchestrator_node",
                    name="task_orchestrator",
                    parameters=[
                        mission_file,
                        {
                            "use_sim_time": LaunchConfiguration("use_sim_time"),
                            "auto_start": auto_start,
                        },
                    ],
                    output="screen",
                ),
            ]
        )

    if _bool_value(context, "start_nav2") and not simple_demo and not scripted_two_drop_demo:
        nav2_launch = os.path.join(
            get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py"
        )
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "map": os.path.join(repo_root, "maps", "factory_floor.yaml"),
                    "params_file": os.path.join(repo_root, "config", "nav2_params.yaml"),
                }.items(),
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("enable_faults", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("start_nav2", default_value="false"),
            DeclareLaunchArgument("simple_demo", default_value="false"),
            DeclareLaunchArgument("simple_dropoff_demo", default_value="false"),
            DeclareLaunchArgument("drive_path_demo", default_value="true"),
            DeclareLaunchArgument("scripted_two_drop_demo", default_value="true"),
            DeclareLaunchArgument("mission_file", default_value="config/mission.yaml"),
            DeclareLaunchArgument("world_file", default_value="worlds/factory_workcell.sdf"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
