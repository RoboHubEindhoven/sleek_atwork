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

from sleek_vision_interfaces.srv import SetDetectedObjects, GetDetectedObjects
from sleek_vision_interfaces.msg import Object

import rclpy
from rclpy.node import Node

class VisionClient(Node):

    def __init__(self, node_name: str = 'vision_client'):
        super().__init__(node_name)
        self.cli_set = self.create_client(SetDetectedObjects, 'set_detected_objects')
        while not self.cli_set.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('SetDetectedObjects service not available, waiting again...')

        self.cli_get = self.create_client(GetDetectedObjects, 'get_detected_objects')
        while not self.cli_get.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('GetDetectedObjects service not available, waiting again...')

    def get_objects(self) -> list[Object]:
        request = GetDetectedObjects.Request()

        future = self.cli_get.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()

        objects = result.objs
        return objects
    
    def set_objects(self, objects: list[Object]) -> bool:
        request = SetDetectedObjects.Request()
        request.objs = objects

        future = self.cli_set.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()

        success = result.success
        return success