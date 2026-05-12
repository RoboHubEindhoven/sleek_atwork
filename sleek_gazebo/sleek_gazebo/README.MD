# !! Old README for sleek_gazebo !!

## Initial moveit + gazebo simulation package

# create a src directory and clone the following:

    git clone -b sleek_xarm git@github.com:RoboHubEindhoven/sleek_gazebo.git
    git clone -b sleek_xarm git@github.com:RoboHubEindhoven/sleek_bringup.git
    git clone -b sleek_xarm git@github.com:RoboHubEindhoven/sleek_base.git
    
    (clone xarm package: https://github.com/xArm-Developer/xarm_ros2/tree/humble?tab=readme-ov-file#3-preparation)
    (follow the install instructions for xarm_ros2)


# back out of the src dir and build + source:
    colcon build
    source install/setup.bash




# Start the gazebo simulation environemnt:

    source xarm_ros2
    source sleek_base
    source install/setup.bash
    ros2 launch sleek_gazebo new_gazebo.launch.py


# Start the moveit planner

    source xarm_ros2
    source sleek_base
    source install/setup.bash
    ros2 launch sleek_gazebo moveit_launch.py


# Now you can control the robot drive via the /cmd_vel  and use moveit gui + xarm services with gazebo


# The sleek_bringup package includes the sleek_xarm_hardware directory for launching the real hardware

    ros2 launch sleek_xarm_hardware arm_hardware.launch.py robot_ip:=192.168.15.1

  Replace robot_ip with the right ip address.


 


