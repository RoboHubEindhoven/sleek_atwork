# Copyright (C) 2025  RoboHub Eindhoven

# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros.actions
import launch.actions
import os

def generate_launch_description():
    pkg_share = launch_ros.substitutions.FindPackageShare(package='sleek_description').find('sleek_description')
    default_model_path = os.path.join(pkg_share, 'urdf/assembly.urdf')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz/urdf_config_robot.rviz')

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', default_model_path])},
        	    {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )

    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        arguments=[default_model_path],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )
    
    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=launch.conditions.IfCondition(LaunchConfiguration('gui')),
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz_config_path],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )
    
    # ekf_config_path = os.path.join(pkg_share, 'config/ekf.yaml')
    # the_ekf_node = launch_ros.actions.Node(
    #     package='robot_localization',
    #     executable='ekf_node',
    #     name='ekf_filter_node',
    #     output='screen',
    #     parameters=[
    #         ekf_config_path
    #     ],
    #     remappings=[("odometry/filtered", "odom")]
    # )
    
    return launch.LaunchDescription([
    	launch.actions.DeclareLaunchArgument(name='model', default_value='assembly',
	    				     description='name of URDF model'),
        launch.actions.DeclareLaunchArgument(name='rvizconfig', default_value=default_rviz_config_path,
                                             description='Absolute path to rviz config file'),
	launch.actions.DeclareLaunchArgument(name='use_sim_time', default_value='False',
                                             description='Flag to enable use_sim_time'),
	launch.actions.DeclareLaunchArgument(name='gui', default_value='True',
					     description='gui window for joint states'),
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node,
        #the_ekf_node
    ])

