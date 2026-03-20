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

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from btcpp_ros2_interfaces.action import ExecuteTree


class ExecuteTreeClient(Node):
    def __init__(self):
        super().__init__('execute_tree_client')
        self._action_client = ActionClient(self, ExecuteTree, '/bt_executor')  

    def send_goal(self, target_tree: str = '', payload: str = ''):
        goal_msg = ExecuteTree.Goal()
        goal_msg.target_tree = target_tree
        goal_msg.payload = payload 

        self.get_logger().info(f"Sending goal: target_tree={target_tree}, payload={payload}")

        self._action_client.wait_for_server()

        send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

        send_goal_future.add_done_callback(self.goal_response_callback) 
        
        return send_goal_future

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected")
            return
        self.get_logger().info("Goal accepted")

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f"Result: node_status={result.node_status}, return_message={result.return_message}")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Feedback received: {feedback.message}")
