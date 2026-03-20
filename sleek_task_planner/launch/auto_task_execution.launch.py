# Copyright (C) 2025  RoboHub Eindhoven
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    bagfile_arg = DeclareLaunchArgument(
        'bagfile',
        default_value='ATT2_25.bag',
        description='Name of the rosbag file in include/rosbags/'
    )

    auto_publish_arg = DeclareLaunchArgument(
        'auto_publish',
        default_value='true',
        description='Auto-publish the first message until received'
    )

    # Paths
    converter_script = os.path.join(
        os.getenv('PWD', os.getcwd()),
        'src/sleek_task_planner/sleek_task_planner',
        'rosbag_to_text_converter.py'
    )

    # First: convert + publish
    convert_and_publish = ExecuteProcess(
    cmd=[
        'python3', '-u', converter_script,
        LaunchConfiguration('bagfile'),
        '--auto-publish'
    ],
    shell=False,
    output='screen'
    )


    # Then: wait 3s and launch task planner
    delayed_task_planner = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='sleek_task_planner',
                executable='task_planner_node',
                name='task_planner_node',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        bagfile_arg,
        auto_publish_arg,
        convert_and_publish,
        delayed_task_planner
    ])
