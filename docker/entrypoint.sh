#!/bin/bash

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

source /opt/ros/humble/setup.bash

if [ -f /tmp/gazebo/gazebo_ros_ws/setup.bash ]
then
  source /tmp/gazebo/gazebo_ros_ws/setup.bash 
  echo "Sourced gazebo"
fi
if [ -f ~/sleek_base_ws/install/setup.bash ]
then
  export OPENBLAS_NUM_THREADS=2
  source ~/sleek_base_ws/install/setup.bash
  echo "Sourced sleek_base_ws"
fi
if [ -f ~/sleek_bringup_ws/install/setup.bash ]
then
  source ~/sleek_bringup_ws/install/setup.bash
  echo "Sourced sleek_bringup_ws"
fi
if [ -f ~/sleek_sim_ws/install/setup.bash ]
then
  source ~/sleek_sim_ws/install/setup.bash
  export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$(ros2 pkg prefix sleek_description)/share/sleek_description/meshes
  echo "Sourced sleek_sim_ws"
fi
if [ -f ~/sleek_arm_ws/install/setup.bash ]
then
  source ~/sleek_arm_ws/install/setup.bash
  echo "Sourced sleek_arm_ws"
fi
if [ -f ~/sleek_nav_ws/install/setup.bash ]
then
  source ~/sleek_nav_ws/install/setup.bash
  echo "Sourced sleek_nav_ws"
fi
if [ -f ~/sleek_bt_ws/install/setup.bash ]
then
  source ~/sleek_bt_ws/install/setup.bash
  echo "Sourced sleek_bt_ws"
fi
if [ -f ~/sleek_vis_ws/install/setup.bash ]
then
  source ~/sleek_vis_ws/install/setup.bash
  echo "Sourced sleek_vis_ws"
fi

# Execute the command passed into this entrypoint
exec "$@"