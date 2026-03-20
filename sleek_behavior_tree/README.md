# sleek_behavior_tree

This repo contains the behavior trees wrapped around ROS2 and the action server to execute them

This repository is primarily based on: https://github.com/sea-bass/turtlebot3_behavior_demos/ 

We are using a version of BT.CPP wrapped around ROS2 commands: https://github.com/BehaviorTree/BehaviorTree.ROS2

More detailed documentation: https://www.behaviortree.dev/docs/intro

The tree execution server is based on: https://github.com/BehaviorTree/BehaviorTree.ROS2/blob/humble/behaviortree_ros2/tree_execution_server.md

## Development

### Behavior Tree
To create a custom tree block running your desired `Ros2` command. You need to check the interface of the command first. Then include the dependencies inside `sleek_bt.h`. If it is an external dependency, you need to download and put it inside the docker image. Then update `find_package()` and `set (TARGET_DEPENDS)` in `CMakeList.txt`. Then update `<depend>` inside `package.xml`.

If you are new to `C++`, you need to define the class and function signature inside `sleek_bt.h`, then create a new `.cpp` with the class implementation. You should create a new file for each block to keep things readable.

After doing all that, you have your `custom_block.cpp`, you need to register it inside the `factory` in `autonomy_node.cpp` to use actually use it. Keep in mind that some `ros2 commands` require that you add extra params during its registration. You can also pass in `ROS2` params as well. There are some examples in the source code to bring you up to date. You also need to link it with `bt_executor` inside `CMakeList.txt` so that the server can see the node. After that, you can test your new node with the instructions below.

### Tree Execution Server

It's a way for other `ros2 nodes` to run different behavior trees and pass in information to the trees from the command line. This is used alongside the [task_planner](https://github.com/RoboHubEindhoven/sleek_task_planner).

## Building

To test the software after writing your code, follow these steps:

* Build the docker images using the intructions from [Sleek](https://github.com/RoboHubEindhoven/Sleek/tree/develop)
* Launch all the docker image with `./run_containers` (because some commands depend on dependencies in other images)
* Enter the image for this repo with `docker compose up -d overlay-bt`
* Run `colcon build`

### Running the Behavior Tree
* To run the **Behavior Tree** directly: `ros2 launch sleek_behavior_tree sleek_bt_cpp.launch.py`
### Running the Tree Execution Server

* To run the **Tree Execution Server**: `ros2 launch sleek_behavior_tree bt_executor.launch.xml`. 
* After that, you need to launch another image and enter: `ros2 action send_goal /bt_executor btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: TreeQueue}"` to execute the tree, target_tree uses `<BehaviorTree ID="TreeQueue">` in the XML file.