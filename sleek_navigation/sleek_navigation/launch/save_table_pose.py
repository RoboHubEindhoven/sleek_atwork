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
from tf2_ros import TransformListener, Buffer
from geometry_msgs.msg import TransformStamped
from builtin_interfaces.msg import Time
import os
import yaml
import threading
import time

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "output")
SAVE_FILE = os.path.join(OUTPUT_DIR, "saved_poses.txt")



class TablePoseSaver(Node):
    def __init__(self):
        super().__init__('table_pose_saver')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.target_frame = 'map'
        self.source_frame = 'base_footprint'
        self.pose_ready = False
        self.timer = self.create_timer(1.0, self.check_tf_available)
        self.input_thread = threading.Thread(target=self.save_pose_loop)
        self.input_thread.daemon = True  # so it exits with the main thread

    def check_tf_available(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.source_frame,
                now,
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            self.pose_ready = True
            self.timer.cancel()  # Stop checking
            self.input_thread.start()  # Start input thread
        except Exception as e:
            self.get_logger().info('Waiting for TF to be available...')

    def save_pose_loop(self):
        while rclpy.ok():
            table_num = input("\nEnter table number (e.g., 11): ").strip()
            if not table_num.isdigit():
                print("⚠️ Please enter a valid number.")
                continue
            
            table_name = f"WS{table_num}"

            # Ask for table height
            try:
                table_height_input = input("Enter table height (e.g., 0.15): ").strip()
                table_height = float(table_height_input)
            except ValueError:
                print("⚠️ Invalid height input, defaulting to 0.0")
                table_height = 0.0

            try:
                now = rclpy.time.Time()
                trans = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    self.source_frame,
                    now,
                    timeout=rclpy.duration.Duration(seconds=2.0)
                )

                pos = trans.transform.translation
                ori = trans.transform.rotation

                entry = {
                    table_name: {
                        "main_pose": {
                            "position": [pos.x, pos.y, pos.z],
                            "orientation": [ori.x, ori.y, ori.z, ori.w],
                            "table_height": table_height
                        }
                    }
                }

                file_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'output', 'poses.yaml')
                os.makedirs(os.path.dirname(file_path), exist_ok=True)

                # Load existing data
                if os.path.exists(file_path):
                    with open(file_path, 'r') as f:
                        try:
                            data = yaml.safe_load(f) or {}
                        except yaml.YAMLError:
                            data = {}
                else:
                    data = {}

                # Update and write using yaml.dump with default_flow_style=True for inline lists
                # But we want the dict to be block style except the lists inline,
                # so we do a custom Dumper for only lists inline

                class InlineListDumper(yaml.Dumper):
                    def represent_list(self, data):
                        return self.represent_sequence('tag:yaml.org,2002:seq', data, flow_style=True)
                
                InlineListDumper.add_representer(list, InlineListDumper.represent_list)

                data.update(entry)
                with open(file_path, 'w') as f:
                    yaml.dump(data, f, sort_keys=False, Dumper=InlineListDumper)

                print(f"✅ Saved pose for {table_name} to {file_path}")

            except Exception as e:
                self.get_logger().error(f"Failed to get transform: {e}")

def main():
    rclpy.init()
    node = TablePoseSaver()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)  # Process incoming messages
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()