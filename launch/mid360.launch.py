#!/usr/bin/python3
# -- coding: utf-8 --

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def print_launch_mode(context):
    mode = LaunchConfiguration("mode").perform(context)
    print("Current mode is", mode)
    return []


def generate_launch_description():
    package_dir = get_package_share_directory("fast_livo")
    config_dir = os.path.join(package_dir, "config")
    rviz_config = os.path.join(package_dir, "rviz_cfg", "fast_livo2.rviz")

    mode_arg = DeclareLaunchArgument(
        "mode", default_value="lio", choices=["lio", "livo"], description="Initial mode: lio or livo")
    lio_params_arg = DeclareLaunchArgument(
        "lio_params_file",
        default_value=os.path.join(config_dir, "mid360.yaml"),
        description="LiDAR/IMU parameters used by LIO mode",
    )
    livo_params_arg = DeclareLaunchArgument(
        "livo_params_file",
        default_value=os.path.join(config_dir, "mid360_with_cam.yaml"),
        description="LiDAR/IMU parameters used by LIVO mode",
    )
    camera_params_arg = DeclareLaunchArgument(
        "camera_params_file",
        default_value=os.path.join(config_dir, "d435i.yaml"),
        description="Camera model parameters",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="False", description="Whether to launch Rviz2")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="False", description="Use simulation clock if true")

    mode = LaunchConfiguration("mode")
    lio_params_file = LaunchConfiguration("lio_params_file")
    livo_params_file = LaunchConfiguration("livo_params_file")
    camera_params_file = LaunchConfiguration("camera_params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        mode_arg,
        lio_params_arg,
        livo_params_arg,
        camera_params_arg,
        use_rviz_arg,
        use_sim_time_arg,
        OpaqueFunction(function=print_launch_mode),
        Node(
            package="fast_livo",
            executable="fastlivo_mapping",
            name="fast_livo2",
            parameters=[
                {
                    "managed_mode": True,
                    "mode": mode,
                    "lio_params_file": lio_params_file,
                    "livo_params_file": livo_params_file,
                    "camera_params_file": camera_params_file,
                    "use_sim_time": use_sim_time,
                }
            ],
            output="screen",
        ),
        Node(
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),
    ])
