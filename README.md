# Official RoboHub Sleek Repository
The official GitHub repository for robot Sleek, year 2024-2025 from RoboHub Eindhoven 🤖.
## 📋 Requirements
To set up the development environment correctly, your system must meet the following requirements:
### 💻 System & Environment
- [ ] **Operating System:** Linux environment (Our team uses `Ubuntu 22.04 Jammy Jellyfish`).
- [ ] **Architecture:** Compatible with both `x86` and `amd64`.
- [ ] **Docker Engine:** *Note:* Ensure the Docker engine allows for inter-network communication between the local network and containers (this should work by default).
- [ ] **Storage:** Ensure 20 GBs of free disk space.

### ⚠️ Important Information
> [!NOTE]
> **Persistent Environment:** All changes performed inside the container will be persistent (development containers workflow).

> [!IMPORTANT]
> **Simulation GUI:** A Graphical User Interface (GUI) is required to properly start the simulation. Ensure your display environment is configured.


## HOW TO USE
1. Clone the repo into the using `git clone git@github.com:RoboHubEindhoven/sleek_atwork.git --recurse-submodules`.
2. Enter the directory and type `docker compose build`. The first build can take up to 15 minutes.  
3. Once docker compose has finished building, you can use the command `docker compose up <service>`, for the available services - `dev, overlay-sim, overlay-nav, overlay-bt`  
4. You can now open a new terminal and perform one of the following:
    - [Opening a terminal inside a container](#opening-a-terminal-inside-a-container)
    - [Automatic startup](#automatic-startup)
    - [Manual startup](#manual-startup)

Now you're ready to start developing!


## Opening a terminal inside a container
To open a terminal inside a container, run the command:
1. `docker exec -it sleek-<service>-1 bash`

where `<service>` is the name of the service you want to open a terminal for. For example, if you want to open a terminal inside the `overlay-sim` service, you would run `docker exec -it sleek-overlay-sim-1 bash`.

## Automatic startup
The new `run_containers.sh` script provides an easy way to start the robot in different modes:

### Full Stack Modes
- **Simulation mode**: `./run_containers.sh sim` or `./run_containers.sh v`
  - Runs: gazebo, vision, localization, nav2, behavior tree, task planner

### Debug Mode
Debug mode allows you to run only specific components for testing purposes:

**Usage**: `./run_containers.sh debug [sim] [components...]`

**Short form**: `./run_containers.sh d [s] [components...]`

**Available components**:
- `slam` or `s` - SLAM system
- `nav` or `n` - Localization + Nav2
- `bt` or `b` - Behavior Tree + Task Planner

**Examples**:
- `./run_containers.sh debug sim nav bt` - Run simulation base with navigation and behavior tree
- `./run_containers.sh d s n b` - Same as above using short form
- `./run_containers.sh d s slam` - Run simulation base with SLAM only
- `./run_containers.sh debug sim nav` - Run simulation base with navigation

### Utility Commands
- Show running containers: `./run_containers.sh -r` or `./run_containers.sh --running`
- Stop all containers: `./run_containers.sh -x` or `./run_containers.sh --stop`
- Show help: `./run_containers.sh -h` or `./run_containers.sh --help`

> [!NOTE]
> The script automatically stops existing containers before starting new ones to prevent conflicts.

## Manual startup
Running simulation & navigation & behavior_tree:
### Simulation:
1. type the command `docker compose up overlay-sim`
2. Open another terminal and type in both `docker exec -it sleek-overlay-sim-1 bash`
3. Start in one docker terminal `ros2 launch sleek_gazebo gazebo.launch.py`


### Navigation
1. In another terminal run `docker compose up overlay-nav`
2. Open in 3x another terminal and type in all `docker exec -it sleek-overlay-nav-1 bash` for slam, localization and navigation
3. In one terminal start for slam `ros2 launch sleek_navigation online_async_launch.py`
4. Go to Rviz2, add in the map topic from slam and switch the global frame to 'map'
5. Instead of SLAM, you could run AMCL localization in the second terminal by running `ros2 launch sleek_navigation localization.launch.py` and set the initial pose
6. To run navigation in the third terminal run `ros2 launch sleek_navigation nav2.launch.py` and set the goal pose

### Behaviour Tree:
#### Testing the behaviour tree:
1. Type the command `docker compose up overlay-bt`
2. Then run `docker exec -it sleek-overlay-bt-1 bash`
3. Inside the docker container run `ros2 launch sleek_behavior_tree sleek_bt_cpp.launch.py`

#### Running the tree executor action server
1. Type the command `docker compose up overlay-bt`
2. Then run `docker exec -it sleek-overlay-bt-1 bash`
3. Inside the docker container run `ros2 launch sleek_behavior_tree bt_executor.launch.xml` to start the server
4. Run `ros2 action send_goal /bt_executor btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: TreeQueue}"` to execute the tree, also the target_tree uses `<BehaviorTree ID="TreeQueue">` in the XML file.

### Running vision:
1. Type the command `pixi run vision`

### CLI test arm:
1. Enter a Sleek container with the `xarm_ros2` package installed (`overlay-bt` or `overlay-sim`) 
2. Run the following commands:
  joint plan: `ros2 service call /xarm_joint_plan xarm_msgs/srv/PlanJoint "target: [0.5, -1.2, 0.3, 1.0, -0.5, 0.8]"`
  or
  pose plan: `ros2 service call /xarm_pose_plan xarm_msgs/srv/PlanPose "{target: {position: {x: 0.232, y: 0.000, z: 0.349}, orientation: {x: 1.000, y: 0.0, z: 0.0, w: 0.0}}}`

  execute plan: `ros2 service call /xarm_exec_plan xarm_msgs/srv/PlanExec "{wait: true}"` 

