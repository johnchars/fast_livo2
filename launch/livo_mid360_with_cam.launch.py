#!/usr/bin/python3
"""Compatibility entry point for mid360.launch.py."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("fast_livo")
    return LaunchDescription([
        DeclareLaunchArgument("avia_params_file", default_value=os.path.join(
            share, "config", "mid360_with_cam.yaml")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "mid360.launch.py")),
            launch_arguments={"mode": "livo",
                              "livo_params_file": LaunchConfiguration("avia_params_file")}.items()),
    ])
