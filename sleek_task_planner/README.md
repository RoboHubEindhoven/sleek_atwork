# Sleek Task Planner
ROS2-Based Robotic System

## Overview

This project handles communication between different components of the robot. It processes messages from a rosbag, parses the data, and sends execution commands to a behavior tree.

## Key Components

### 1. ROS2 Subscriber

Listens to messages from a specified topic: '/rosbag_data'. It can be changed within the software if a different name of topic is required.

Stores the latest received message.

### 2. Rosbag converter

Converts the rosbag file to text file and saves it to the corresponding folder

### 3. Rosbag Parser

Extracts and organizes task-related data from incoming rosbag messages.

Processes information about objects, workstations, and execution timelines.

Uses regex to filter and format raw data into structured outputs.

### 4. Behavior Tree Execution Client

Sends execution requests to a behavior tree system.

Waits for task completion feedback.

Handles goal acceptance, rejection, and execution results.

## How It Works

The subscriber listens to the topic "rosbag_data" and captures incoming messages.

Once a message is received, the parser extracts relevant task details and formats them into a structured list.

The extracted data is processed, and a decision takes place that is sent to the behavior tree execution client, which now directs the robot to perform specific actions based on the parsed data.

The execution client waits for feedback and logs the outcome of the task.

## Common Questions

### What does this project do?

It listens for rosbag data, extracts relevant tasks, and sends commands to a robot for execution based on a predefined behavior tree.

### What happens if no message is received?

The system keeps waiting for messages until one is received or the ROS2 system is shut down.

### How does the robot know what to do?

Task details are extracted from the rosbag, parsed into structured data, and then sent to the behavior tree execution client, which interprets the commands and executes them accordingly.

### What kind of actions can be executed?

The rosbag tasks represent the final goals which will have to be executed in form of final actions. An end action (goal) requires multiple sub-actions (sub-goals), which are defined by the team.

### What happens if an execution request is rejected?

If a goal is rejected, it is logged as an error, and the system does not proceed with execution.

## Additional Information

This documentation provides a high-level understanding of the project's purpose and operation.


## How to run

First launch the behavior tree container:
-  `docker compose up overlay-bt`

### Running taskplanner 
Task planner has some built in arguments for enhancing testing.

For launching everything (Converting, parsing and sending) run the following command:
-  `ros2 launch sleek_task_planner auto_task_execution.launch.py bagfile:=<NameOfRosbag.bag>`

#### Normal mode - rosbag mode
To run the default task planner run:
-  `ros2 run sleek_task_planner task_planner_node`

Converting the rosbag to text message for task planner:
-  `ros2 run sleek_task_planner rosbag_converter <NameOfRosbag> --auto-publish`

#### Development mode
Development mode reads predefined payload in a yaml for testing the whole system, in order to run:
-  `ros2 run sleek_task_planner task_planner_node --debug <NameOfYaml.yaml`

#### Specified tree
You can also run a single behavior tree without needing a payload etc.

To see which trees are available run:
-  `ros2 run sleek_task_planner task_planner_node --list-trees`

To run the specified tree:
-  `ros2 run sleek_task_planner task_planner_node --tree <TREE>`

#### Demo teleop taskplanner
For demo purposes the `demo_teleop_node` can be used. The node reads the `/joy` topic and manually sends manipulation requests for specified objects to the behavior tree system based on button inputs.
-  `ros2 run sleek_task_planner demo_teleop_node`



