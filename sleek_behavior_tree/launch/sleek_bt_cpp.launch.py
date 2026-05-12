# Copyright (C) 2025  RoboHub Eindhoven

# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from os import environ
from os.path import join


# Change this to your Groot2 executable path.
# This currently defaults to a Groot2 AppImage file in your home directory.
groot2_executable = join(environ.get("HOME", "/"), "Groot2.AppImage")


def get_autonomy_and_visualization_nodes(context, *args, **kwargs):
    # Unpack arguments
    project_file_name = "Project.btproj"  # Update to use the project file
    print(f"\nUsing Behavior tree project file: {project_file_name}\n")

    pkg_tb3_autonomy = get_package_share_directory("sleek_behavior_tree")
    project_file_path = join(pkg_tb3_autonomy, "bt_xml", project_file_name)

    return [
        # Main autonomy node.
        Node(
            package="sleek_behavior_tree",
            executable="autonomy_node_cpp",
            name="autonomy_node_cpp",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "tree_xml_file": project_file_path  # Update to use the project file path
                }
            ],
        ),
        # Behavior tree visualization with Groot2.
        ExecuteProcess(
            cmd=[groot2_executable, "--nosplash", "true", "--file", project_file_path]
        ),
    ]


def generate_launch_description():

    return LaunchDescription(
        [
            # Arguments
            DeclareLaunchArgument(
                "tree_type",
                default_value=TextSubstitution(text="main"),
                description="Behavior tree type (main only)",
            ),
            # Autonomy node and behavior tree visualization nodes
            OpaqueFunction(function=get_autonomy_and_visualization_nodes),
        ]
    )
