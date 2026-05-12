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
from rclpy.node import Node
from std_msgs.msg import String  

class ROS2Subscriber(Node):
    def __init__(self, node_name, topic_name, msg_type):
        """
        Initialize the ROS2 Subscriber.

        :param node_name: Name of the ROS2 node.
        :param topic_name: Name of the topic to subscribe to.
        :param msg_type: Message type (e.g., std_msgs/msg/String).
        """
        super().__init__(node_name)  # Initialize as a ROS2 Node
        self.received_message = None
        self.subscription = self.create_subscription(
            msg_type,
            topic_name,
            self.listener_callback,
            10  # Queue size
        )
        self.get_logger().info(f"Subscriber node '{node_name}' has been started.")

    def listener_callback(self, msg):
        """Callback function executed when a message is received."""
        self.received_message = msg

