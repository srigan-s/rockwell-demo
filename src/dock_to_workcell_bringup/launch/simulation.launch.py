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
                "0.08",
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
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

    if _bool_value(context, "start_nav2"):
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
            DeclareLaunchArgument("start_nav2", default_value="true"),
            DeclareLaunchArgument("mission_file", default_value="config/mission.yaml"),
            DeclareLaunchArgument("world_file", default_value="worlds/factory_workcell.sdf"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
