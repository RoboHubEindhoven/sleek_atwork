# Sleek Base
This repository contains the basic packages required to run and visualize the base robot in simulation and real hardware without additional functionality.

## Description
Visualizes the robot in the ros2 native visualizer program Rviz (ROS visualization). Uses .urdf files to describe the transformations and collisions between each part in a robot, and .stl files as the mesh files to display in Rviz. If Rviz is running poorly, consider increasing the processing power to load the meshes, or decreasing the quality of the mesh file.

displaying the robot body only in Rviz: `ros2 launch sleek_description display.launch.py`
displaying the robot with the arm and moveit: `ros2 launch sleek_description sleek_description.launch.py`
displaying the robot arm in moveit only: `ros2 launch sleek_base moveit_launch.py`

## Ira laser tools
merges the two lidar topics into one merged lidar topic originating from the center of the robot.

**Source Topics:**
- /scan1
- /scan2

**Destination Topic:**
- /scan_multi

merging the two lidar topics: `ros2 launch sleek_base laser_merge.launch`

## xarm_ros2
xarm2 repository for operating the robot arm. Look at repository readme for further information.