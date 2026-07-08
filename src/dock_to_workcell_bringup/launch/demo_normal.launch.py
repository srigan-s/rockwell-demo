from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    simulation_launch = os.path.join(
        get_package_share_directory("dock_to_workcell_bringup"),
        "launch",
        "simulation.launch.py",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("start_nav2", default_value="false"),
            DeclareLaunchArgument("simple_demo", default_value="false"),
            DeclareLaunchArgument("simple_dropoff_demo", default_value="false"),
            DeclareLaunchArgument("drive_path_demo", default_value="true"),
            DeclareLaunchArgument("scripted_two_drop_demo", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(simulation_launch),
                launch_arguments={
                    "headless": LaunchConfiguration("headless"),
                    "enable_faults": "false",
                    "auto_start": "true",
                    "start_nav2": LaunchConfiguration("start_nav2"),
                    "simple_demo": LaunchConfiguration("simple_demo"),
                    "simple_dropoff_demo": LaunchConfiguration("simple_dropoff_demo"),
                    "drive_path_demo": LaunchConfiguration("drive_path_demo"),
                    "scripted_two_drop_demo": LaunchConfiguration("scripted_two_drop_demo"),
                }.items(),
            ),
        ]
    )
