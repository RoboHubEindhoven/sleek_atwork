# sleek_gazebo
Configuration setup used for robot simulation environment within Gazebo Classic. 
<br><br>
The package includes worlds for the robot to spawn into.
The simulation provides necessary topics/services to replicate the physical robot with:
- Lidar sensors: `/scan` and `/scan2`
- Robotic arm control: `/xarm_joint_plan`, `/xarm_pose_plan`, `/xarm_exec_plan`
- Holonomic drive control: `cmd_vel` and `odom`

#### HOW-TO RUN
Both commands below should be directly run in parrallel to avoid time-out issues.<br>
Run the Moveit arm control launch file from sleek_base. <br>
`ros2 launch sleek_gazebo new_gazebo.launch.py` <br>
Run the gazebo simulation launch file <br>
`ros2 launch sleek_base moveit_launch.py`

The Gazebo GUI and RVIZ GUI should have opened up. <br>
You're now ready to use the simulation robot for running other software systems (navigation, behaviour_tree, task_planner, etc.)
