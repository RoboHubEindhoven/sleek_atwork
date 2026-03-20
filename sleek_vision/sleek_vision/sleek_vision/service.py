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

import time
from threading import Lock
from copy import deepcopy

from sleek_vision_interfaces.srv import SetDetectedObjects, GetDetectedObjects, SetModelState
from sleek_vision_interfaces.msg import Object, State
from sleek_vision.model import ModelState

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

TIMEOUT = 10
WAIT_COUNT = 3

class MinimalService(Node):

    def __init__(self):
        super().__init__('vision_service')

        self.cb_group = ReentrantCallbackGroup()

        self.set_srv = self.create_service(SetDetectedObjects, 'set_detected_objects', self.set_detected_objects_callback, callback_group=self.cb_group)
        self.get_srv = self.create_service(GetDetectedObjects, 'get_detected_objects', self.get_detected_objects_callback, callback_group=self.cb_group)
        self.state_srv = self.create_service(SetModelState, 'set_model_state', self.set_model_state_callback, callback_group=self.cb_group)
        self.objects_lock = Lock()
        self.objects: list[Object] = list()

        self.model_state_lock = Lock()
        self.model_state_pub = self.create_publisher(State, 'vision_model_command', 10)
        self.model_state = ModelState(ModelState.IDLE)

        self.set_count_lock = Lock()
        self.set_count = 0

        self.get_logger().info('Initialising complete')

    def set_detected_objects_callback(self, request, response):
        response.success = True
        
        with self.objects_lock:
            self.objects = deepcopy(request.objs)

        with self.set_count_lock:
            self.set_count += 1

        log = "Incoming request: Set Object"
        for object in request.objs:
            log += f"\nid: {object.id} x: {object.x} y: {object.y} z: {object.z} rx: {object.rx} ry: {object.ry} rz: {object.rz} rw: {object.rw}"
        self.get_logger().info(log)

        return response
    
    def wait_for_model(self, set_count, timeout):
        timeout_start = time.time()
        timeout_end = timeout_start + timeout

        # Reset count to 0
        with self.set_count_lock:
            self.set_count = 0
        
        # Loop until timeout
        while time.time() < timeout_end:
            # Check if desired count is reached
            with self.set_count_lock:
                if self.set_count >= set_count:
                    return
    
    def get_detected_objects_callback(self, request, response):
        with self.model_state_lock:
            previous_state = deepcopy(self.model_state)

        self.get_logger().info('Incoming request: Get Object\n')

        if previous_state != ModelState.ACTIVE:
            self.publish_state(ModelState.ACTIVE)
            self.wait_for_model(WAIT_COUNT, TIMEOUT)

        with self.objects_lock:
            response.objs = deepcopy(self.objects)

        if previous_state != ModelState.ACTIVE:
            self.publish_state(previous_state)

        return response
    
    def set_model_state_callback(self, request, response):
        response.success = True
        state = request.state.state

        log = f"Incoming request: Set Model State to {state}"
        self.get_logger().info(log)

        self.publish_state(state)

        return response

    def publish_state(self, state: ModelState):
        with self.model_state_lock:
            self.model_state = deepcopy(state)

        msg = State()
        msg.state = int(state)

        self.model_state_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    minimal_service = MinimalService()

    executor = MultiThreadedExecutor()
    executor.add_node(minimal_service)

    executor.spin()

    rclpy.shutdown()


if __name__ == '__main__':
    main()