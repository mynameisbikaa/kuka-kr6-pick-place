#!/usr/bin/env python3
"""Launch the interactive voice nodes separately from the backend demo stack."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    launch_voice_terminal = LaunchConfiguration("launch_voice_terminal")
    mic_device = LaunchConfiguration("mic_device")
    # vosk + sounddevice are installed in voice_venv, not the system python
    voice_python = os.path.expanduser("~/kuka_ws/voice_venv/bin/python")

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_voice_terminal", default_value="false"),
            DeclareLaunchArgument("mic_device", default_value="USB"),
            Node(
                package="kuka_ros2_demo",
                executable="voice_command_node",
                name="voice_command_node",
                output="screen",
                prefix=voice_python,
                parameters=[{"device": ParameterValue(mic_device, value_type=str)}],
            ),
            Node(
                package="kuka_ros2_demo",
                executable="voice_terminal_mock",
                name="voice_terminal_mock",
                output="screen",
                condition=IfCondition(launch_voice_terminal),
            ),
        ]
    )
