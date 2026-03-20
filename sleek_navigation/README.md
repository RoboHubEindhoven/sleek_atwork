Please follow the ReadMe on the Sleek repository for a full documentation on how to start up the robot and/or simulation, since all these steps are nescessary for navigation to function.
The navigation uses the Ros2 MPPI controller to navigate to a pose. The behaviour of navigation can be tuned in the nav2.yaml file, found in sleek_navigation/config/nav2.yaml.
To use navigation, first a map must be made using SLAM and teleop control. The map can then be saved via RVIZ. After that, slam can be terminated. Sleek can now be controlled using localization and navigation.

The commands to save the map you made with slam are in order:
sudo apt install ros-humble-nav2-map-server
source install/setup.bash
docker exec -it sleek_nav-overlay-nav-1 bash
ros2 run nav2_map_server map_saver_cli -f [map_name]
exit
docker cp sleek_nav-overlay-nav-1:/home/robohub/sleek_nav_ws/[map_name].yaml /home/robohub/[map_name].yaml
docker cp sleek_nav-overlay-nav-1:/home/robohub/sleek_nav_ws/[map_name].pgm /home/robohub/[map_name].pgm
