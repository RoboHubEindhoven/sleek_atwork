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

import sys
import random

from sleek_vision.client_node import VisionClient, Object

import rclpy

def gen_objs_log(objects: list[Object], prefix="Objects"):
    log = f"{prefix}:"
    for object in objects:
        log += f"\nid: {object.id} x: {object.x} y: {object.y} z: {object.z} rx: {object.rx}, ry: {object.ry}, rz: {object.rz}, rw: {object.rw}"
    
    return log

def main():
    rclpy.init()

    client = VisionClient('vision_example_client')

    # Sending initial GetDetectedObjects request (before SetDetectedObjects)
    detected_objects = client.get_objects()
    client.get_logger().info(gen_objs_log(detected_objects, "Initial GetDetectedObjects (before SetDetectedObjects)"))

    # Sending SetDetectedObjects request
    object = Object(
        id = int(sys.argv[1]),
        x = float(sys.argv[2]),
        y = float(sys.argv[3]),
        z = float(sys.argv[4]),
        rx = float(sys.argv[5]),
        ry = float(sys.argv[6]),
        rz = float(sys.argv[7]),
        rw = float(sys.argv[8])
    )

    success = client.set_objects([object])
    client.get_logger().info(
        'Result of SetDetectedObjects: for %d, %f, %f, %f, %f, %f, %f, %f = %d' %
        (object.id, object.x, object.y, object.z, object.rx, object.ry, object.rz, object.rw, success))

    # Sending GetDetectedObjects request
    detected_objects = client.get_objects()
    client.get_logger().info(gen_objs_log(detected_objects, "Result of GetDetectedObjects"))

    # Sending SetDetectedObjects request with two randomized objects
    object_a = Object(
        id = random.randint(0, 10),
        x = random.uniform(-100, 100),
        y = random.uniform(-100, 100),
        z = random.uniform(-100, 100),
        rx = random.uniform(-100, 100),
        ry = random.uniform(-100, 100),
        rz = random.uniform(-100, 100),
        rw = random.uniform(-100, 100)
    )

    object_b = Object(
        id = random.randint(0, 10),
        x = random.uniform(-100, 100),
        y = random.uniform(-100, 100),
        z = random.uniform(-100, 100),
        rx = random.uniform(-100, 100),
        ry = random.uniform(-100, 100),
        rz = random.uniform(-100, 100),
        rw = random.uniform(-100, 100)
    )

    success = client.set_objects([object_a, object_b])
    client.get_logger().info(
        'Result of SetDetectedObjects with 2 objects: %d' %
        (success))

    # Sending GetDetectedObjects request
    detected_objects = client.get_objects()
    client.get_logger().info(gen_objs_log(detected_objects, "Result of GetDetectedObjects"))

    client.destroy_node()
    rclpy.shutdown()

def main_get_objects():
    rclpy.init()

    client = VisionClient('vision_get_objects_caller')

    # Sending GetDetectedObjects request
    detected_objects = client.get_objects()
    client.get_logger().info(gen_objs_log(detected_objects, "Result of GetDetectedObjects"))

    client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()