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
import sys
from enum import IntEnum

from geometry_msgs.msg import TransformStamped, Pose
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import TransformListener, Buffer
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from transforms3d.euler import euler2quat, quat2euler
import numpy as np

from sleek_vision.client_node import VisionClient, Object
from sleek_vision_interfaces.msg import State
from sleek_vision.detector_module import Detector

import rclpy
import rclpy.time

TIMEOUT = 0.5
CAMERA_LINK = 'cam_link_39'
CAMERA_PARENT_LINK = 'link6'
COORD_LINK = 'base_footprint'

class ModelState(IntEnum):
    SHUTDOWN = -1
    IDLE = 0
    ACTIVE = 1

class ModelClient(VisionClient):
    def __init__(self, sleep_time=1.0, spoof_camera: bool = False, skip_tf: bool = False):
        # Initialize the base class
        super().__init__('vision_model')

        self.get_logger().info('Initialising model')

        self.on = True
        self.active = False #for testing purposes normally False!!!!
        self.sleep_time = sleep_time

        # Initialize the vision model
        self.detector = Detector(spoof_camera)

        # Add subcription to manage run states
        self.subscription = self.create_subscription(
            State,
            'vision_model_command',
            self.listener_callback,
            10)
        self.subscription

        # Add TF modules
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Broadcast Camera Link
        self.cam_link = CAMERA_LINK
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.broadcast_tf(CAMERA_PARENT_LINK, self.cam_link)

        # Set Coord Ref Link
        if skip_tf == True:
            self.coord_ref_link = self.cam_link
        else:
            self.coord_ref_link = COORD_LINK

        self.get_logger().info('Initialising complete')

    def broadcast_tf(self, header, child):
        t = TransformStamped()

        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = header
        t.child_frame_id = child
        t.transform.translation.x = -0.025          # World Y-axis
        t.transform.translation.y = 0.09            # World Z-axis
        t.transform.translation.z = 0.01705574      # World X-axis
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = -0.7071068
        t.transform.rotation.z = 0.7071068
        t.transform.rotation.w = 0.0

        self.tf_broadcaster.sendTransform(t)

    def sleep_node(self, delay):
        start_time = time.time()
        stop_time = start_time + delay
        while time.time() < stop_time:
            rclpy.spin_once(self, timeout_sec=0.1)

    def listener_callback(self, msg):
        match ModelState(msg.state):
            case ModelState.SHUTDOWN:
                self.get_logger().info('Shutting down')
                self.active = False
                self.on = False
            case ModelState.IDLE:
                self.get_logger().info('Idle')
                self.active = False
            case ModelState.ACTIVE:
                self.get_logger().info('Active')
                self.active = True
            case _:
                self.get_logger().warning('Unknown state received: %s' % msg.state)

    def update(self):
        detected_objects: list[Object]= list()

        # run vision model...
        results = self.detector.detect()
        if len(results) < 1:
            self.get_logger().info('No objects detected.')

            self.set_objects(detected_objects)
            return
        else: 
            self.get_logger().info('Object(s) detected.')

        # Throw away results if too many objects are detected
        if len(results) > 10:
            results = results[0:9]

        # Processing raw data
        for result in results:
            obj_id, x, y, z, angle = result

            # Asume the camera is always looking down, recalculate rotation based on the degrees detected by the model
            # This should be replaced with a more robust solution in the future, which take into account the angle of the surface
            yaw = np.deg2rad(angle)
            quat = euler2quat(0, 0, yaw)

            # Make pose from coordinates
            obj_pose = Pose()
            obj_pose.position.x = -1*x
            obj_pose.position.y = y
            obj_pose.position.z = -1*z
            obj_pose.orientation.w = quat[0]
            obj_pose.orientation.x = quat[1]
            obj_pose.orientation.y = quat[2]
            obj_pose.orientation.z = quat[3]

            # Try to transform
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.coord_ref_link,    # Target frame
                    self.cam_link,          # Source frame
                    rclpy.time.Time(),      # Latest available
                )

                # Transform the pose
                transformed_pose = do_transform_pose(obj_pose, transform)

            except (LookupException, ConnectivityException, ExtrapolationException) as e:
                self.get_logger().warn(f'Transform failed: {e}')
                break

            # Create object msg and add to detected list
            obj = Object(
                id = obj_id,
                x = transformed_pose.position.x,
                y = transformed_pose.position.y,
                z = transformed_pose.position.z,
                rx = transformed_pose.orientation.x,
                ry = transformed_pose.orientation.y,
                rz = transformed_pose.orientation.z,
                rw = transformed_pose.orientation.w
            )

            # Bad solution, behaviour tree wants fixed position arm should be in to pick the object
            roll, pitch, yaw = quat2euler((obj.rw, obj.rx, obj.ry, obj.rz))
            self.get_logger().info(f"{obj_id}: roll=\t\t{np.rad2deg(roll)}")
            self.get_logger().info(f"{obj_id}: pitch=\t\t{np.rad2deg(pitch)}")
            self.get_logger().info(f"{obj_id}: yaw=\t\t{np.rad2deg(yaw)}")

            if yaw < 0:
                yaw = abs(90 + np.rad2deg(yaw))
            else:
                yaw = (270 - np.rad2deg(yaw))

            self.get_logger().info(f"{obj_id}: gripper angle=\t{yaw}")

            quat = euler2quat(np.pi, 0.0, -(np.deg2rad(yaw)))


            obj.rw = quat[0]
            obj.rx = quat[1]
            obj.ry = quat[2]
            obj.rz = quat[3]

            detected_objects.append(obj)

        # Publish results
        self.set_objects(detected_objects)

    def loop(self):
        while self.on:
            if self.active:
                self.update()
                rclpy.spin_once(self, timeout_sec=0.1)
            else:
                self.sleep_node(self.sleep_time)

def str_to_bool(str: str):
    match str.lower():
        case "1" | "true":
            return True
        case "0" | "false":
            return False
        case _:
            raise ValueError(f"Invalid argument provided '{str}'")
        
def get_arg_as_bool(arg_number):
    return str_to_bool(sys.argv[arg_number]) if len(sys.argv) > arg_number else False

def main():
    rclpy.init()

    spoof_camera = get_arg_as_bool(1)
    skip_tf = get_arg_as_bool(2)

    client = ModelClient(TIMEOUT, spoof_camera, skip_tf)

    client.loop()

    client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()