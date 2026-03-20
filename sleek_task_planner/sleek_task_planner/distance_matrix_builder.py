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
from nav_msgs.srv import GetPlan
from geometry_msgs.msg import PoseStamped
import yaml
import os
import asyncio

from .heuristics import load_table_positions


class DistanceMatrixBuilder(Node):
    def __init__(self, table_poses, frame_id='map'):
        super().__init__('distance_matrix_builder')
        self.cli = self.create_client(GetPlan, '/planner_server/get_plan')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for get_plan service...')
        self.frame_id = frame_id
        self.table_poses = table_poses

    async def compute_distance(self, start, goal):
        req = GetPlan.Request()

        req.start = PoseStamped()
        req.start.header.frame_id = self.frame_id
        req.start.header.stamp = self.get_clock().now().to_msg()
        req.start.pose.position.x = start[0]
        req.start.pose.position.y = start[1]
        req.start.pose.position.z = start[2]
        req.start.pose.orientation.w = 1.0

        req.goal = PoseStamped()
        req.goal.header.frame_id = self.frame_id
        req.goal.header.stamp = self.get_clock().now().to_msg()
        req.goal.pose.position.x = goal[0]
        req.goal.pose.position.y = goal[1]
        req.goal.pose.position.z = goal[2]
        req.goal.pose.orientation.w = 1.0

        req.tolerance = 0.2

        future = self.cli.call_async(req)
        resp = await future

        total = 0.0
        poses = resp.plan.poses
        for i in range(1, len(poses)):
            dx = poses[i].pose.position.x - poses[i-1].pose.position.x
            dy = poses[i].pose.position.y - poses[i-1].pose.position.y
            total += (dx**2 + dy**2)**0.5
        return total

    async def build_and_save_matrix(self, output_file):
        names = list(self.table_poses.keys())
        n = len(names)
        dist_mat = [[0.0]*n for _ in range(n)]

        for i, a in enumerate(names):
            for j, b in enumerate(names):
                if i == j:
                    dist_mat[i][j] = 0.0
                elif j < i:
                    dist_mat[i][j] = dist_mat[j][i]
                else:
                    d = await self.compute_distance(
                        self.table_poses[a],
                        self.table_poses[b]
                    )
                    dist_mat[i][j] = dist_mat[j][i] = d
                    self.get_logger().info(f"{a}->{b} = {d:.2f}m")

        # Save to YAML
        matrix_data = {
            'tables': names,
            'distance_matrix': dist_mat
        }
        with open(output_file, 'w') as f:
            yaml.dump(matrix_data, f)
        self.get_logger().info(f"Saved distance matrix to {output_file}")


def main():
    rclpy.init()
    loop = asyncio.get_event_loop()
    try:
        loop.run_until_complete(async_main())
    finally:
        loop.close()
        rclpy.shutdown()


async def async_main():
    # 1. Load table poses
    table_poses, _, _ = load_table_positions("src/sleek_behavior_tree/config/table_sub_poses.yaml")

    # 2. Create node
    builder = DistanceMatrixBuilder(table_poses)

    # 3. Calculate and save matrix
    output_file = os.path.join(
        os.getcwd(),
        "src/sleek_task_planner/include/distance_matrices/distance_matrix.yaml"
    )
    await builder.build_and_save_matrix(output_file)
    builder.destroy_node()
