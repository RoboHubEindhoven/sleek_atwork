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

#!/usr/bin/env python3

import time
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.subscription import Subscription
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Joy

from .rosbag_parser_class import RosbagParser
from .subscriber_class import ROS2Subscriber
from .action_client import ExecuteTreeClient

from rclpy.executors import SingleThreadedExecutor
import json
import argparse
import yaml
from pathlib import Path
import numpy as np
from .heuristics import create_optimized_route

import re
from ament_index_python.packages import get_package_share_directory
from sleek_task_planner.task_planner_node import send_and_wait, get_table_type

import threading




class DemoTeleopTaskplannerNode(Node):

    def __init__(self):
        super().__init__('demo_teleop_taskplanner_node')
        
        executor = SingleThreadedExecutor()
        tree_client = ExecuteTreeClient()
        executor.add_node(tree_client)

        self.executor = executor
        self.tree_client = tree_client
        self.toggle_pick_place = False
        self.current_stored_objects = {"storage_1": [], "storage_2": [], "storage_3": []}
 
        # Start executor in a background thread
        self.executor_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.executor_thread.start()

        # Create subscription for Joy messages
        self.joy_listener = self.create_subscription(Joy, '/joy', self.joy_callback, 10)

    def joy_callback(self, msg):
        """Callback function executed when a message is received."""

        # Check for right side xbox controller buttons. input used for picking & storing specified objects
        # A: Black profile (F20_20_B)
        # X: M20 (M20)
        # B: Grey Profile (F20_20_G)

        if (msg.buttons[0] == 1 or msg.buttons[1] == 1 or msg.buttons[2] == 1):
            picking_object = (
                11 if msg.buttons[0] else
                12 if msg.buttons[1] else
                16
            )
            print("Picking object: ", picking_object)
            payload_pick = {
                "table": "WS01",
                "table_type": "Work Station",
                "pick_objects": [picking_object],
                "place_objects": [],
                "current_stored_objects": self.current_stored_objects
            }

            result, updated_stored = send_and_wait(self.tree_client, self.executor, "OnlyManipulation", json.dumps(payload_pick))
            print("done with bt...")

            if updated_stored:
                self.current_stored_objects = updated_stored
                print(f"Updated current_stored_objects from BT: {self.current_stored_objects}")


        # Check for left side xbox controller buttons. input used for placing objects
        # D-pad Down: Place all objects on the table from storage 
        if msg.buttons[14] == 1:
            payload_place = {
                "table": "WS01",
                "table_type": "Work Station",
                "pick_objects": [],
                "place_objects": [
                {"id": 11, "drop_location": "WS01"},
                {"id": 12, "drop_location": "WS01"},
                {"id": 16, "drop_location": "WS01"}],
                "current_stored_objects": self.current_stored_objects
            }

            result, updated_stored = send_and_wait(self.tree_client, self.executor, "OnlyManipulation", json.dumps(payload_place))
            print("done with bt...")
            if updated_stored:
                self.current_stored_objects = updated_stored
                print(f"Updated current_stored_objects from BT: {self.current_stored_objects}")

        
    def run(self):
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        finally:
            self.tree_client.destroy_node()
            self.destroy_node()  # Destroy this node
            rclpy.shutdown()

def main(args=None):
    """
    Main entry point for the demo teleop node.
    """
    sys.stdout.reconfigure(line_buffering=True)
    rclpy.init(args=args)

    node = DemoTeleopTaskplannerNode()
    node.run()

if __name__ == "__main__":
    main()
