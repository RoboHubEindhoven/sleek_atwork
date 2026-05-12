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
from geometry_msgs.msg import TransformStamped


class ObjectDetectorSubscriber(Node):
    def __init__(self):
        super().__init__('object_detector_subscriber')

        # Подписка на топик, который публикуется паблишером
        self.subscription = self.create_subscription(
            TransformStamped,
            'detected_object_base',
            self.pose_callback,
            10
        )

        self.get_logger().info('Подписка на "detected_object_base" активна')

    def pose_callback(self, msg: TransformStamped):
        t = msg.transform.translation
        r = msg.transform.rotation

        self.get_logger().info(
            f"[Received from topic] x: {t.x:.2f}, y: {t.y:.2f}, z: {t.z:.2f}, "
            f"rotation (quaternion): x={r.x:.2f}, y={r.y:.2f}, z={r.z:.2f}, w={r.w:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectorSubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
