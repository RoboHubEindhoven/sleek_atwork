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
from tf2_ros import TransformBroadcaster, TransformListener, Buffer
from object_publisher_subscriber.detector_module import detect_one_object
import math
import tf_transformations  # Install via pip if needed: pip install tf-transformations


class ObjectDetectorPublisher(Node):
    def __init__(self):
        super().__init__('object_detector_publisher')

        # Broadcaster for broadcasting TFs
        self.br = TransformBroadcaster(self)

        # TF2 buffer and listener for receiving transforms
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publisher for transformed object in base_footprint
        self.publisher_ = self.create_publisher(TransformStamped, 'detected_object_base', 10)

        # Run detection every 3 seconds
        self.timer = self.create_timer(3.0, self.detect_and_publish)

    def detect_and_publish(self):
        # Perform detection
        result = detect_one_object()
        if result is None:
            self.get_logger().info('No object detected.')
            return

        x_cam, y_cam, z_cam, angle_deg = result
        angle_rad = math.radians(angle_deg)

        # Create transform of object relative to camera_link
        obj_tf_cam = TransformStamped()
        obj_tf_cam.header.stamp = self.get_clock().now().to_msg()
        obj_tf_cam.header.frame_id = 'camera_link'
        obj_tf_cam.child_frame_id = 'detected_object'
        obj_tf_cam.transform.translation.x = x_cam
        obj_tf_cam.transform.translation.y = y_cam
        obj_tf_cam.transform.translation.z = z_cam

        # Quaternion from yaw angle (rotation around Z axis)
        qz = math.sin(angle_rad / 2.0)
        qw = math.cos(angle_rad / 2.0)
        obj_tf_cam.transform.rotation.x = 0.0
        obj_tf_cam.transform.rotation.y = 0.0
        obj_tf_cam.transform.rotation.z = qz
        obj_tf_cam.transform.rotation.w = qw

        # Broadcast the transform from camera_link to detected_object
        self.br.sendTransform(obj_tf_cam)

        try:
            # Lookup transform from base_footprint to camera_link
            trans = self.tf_buffer.lookup_transform(
                'camera_link',       # target_frame (to)
                'base_footprint',    # source_frame (from)
                rclpy.time.Time(),   # latest available
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
        except Exception as e:
            self.get_logger().warn(f'Cannot lookup transform: {e}')
            return

        # Extract translation and rotation from transform
        t = trans.transform.translation
        r = trans.transform.rotation

        # Convert to 4x4 transformation matrix
        trans_mat = tf_transformations.translation_matrix([t.x, t.y, t.z])
        rot_mat = tf_transformations.quaternion_matrix([r.x, r.y, r.z, r.w])
        base_to_cam = tf_transformations.concatenate_matrices(trans_mat, rot_mat)

        # Object's transform relative to camera
        obj_trans_mat = tf_transformations.translation_matrix([x_cam, y_cam, z_cam])
        obj_rot_mat = tf_transformations.quaternion_matrix([0.0, 0.0, qz, qw])
        obj_in_cam = tf_transformations.concatenate_matrices(obj_trans_mat, obj_rot_mat)

        # Compute object's pose in base_footprint
        obj_in_base = base_to_cam.dot(obj_in_cam)

        # Extract translation and rotation (quaternion) from matrix
        trans_base = tf_transformations.translation_from_matrix(obj_in_base)
        rot_base = tf_transformations.quaternion_from_matrix(obj_in_base)

        # Create TransformStamped message in base_footprint frame
        obj_tf_base = TransformStamped()
        obj_tf_base.header.stamp = self.get_clock().now().to_msg()
        obj_tf_base.header.frame_id = 'base_footprint'
        obj_tf_base.child_frame_id = 'detected_object_base'
        obj_tf_base.transform.translation.x = trans_base[0]
        obj_tf_base.transform.translation.y = trans_base[1]
        obj_tf_base.transform.translation.z = trans_base[2]
        obj_tf_base.transform.rotation.x = rot_base[0]
        obj_tf_base.transform.rotation.y = rot_base[1]
        obj_tf_base.transform.rotation.z = rot_base[2]
        obj_tf_base.transform.rotation.w = rot_base[3]

        # Publish the result
        self.publisher_.publish(obj_tf_base)
        self.get_logger().info(
            f'Published object in base_footprint: '
            f'x={trans_base[0]:.2f}, y={trans_base[1]:.2f}, z={trans_base[2]:.2f}, '
            f'yaw={angle_deg:.1f} deg'
        )


def main():
    rclpy.init()
    node = ObjectDetectorPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
