// Copyright (C) 2025  RoboHub Eindhoven
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 2 as published by the Free Software Foundation.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

#include "sleek_bt.h"


struct BoundingBox {
    double x0;
    double y0;
    double w;
    double h;
};

FindPlacingPose::FindPlacingPose(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList FindPlacingPose::providedPorts() {
    BT::RegisterJsonDefinition<geometry_msgs::msg::Pose>();
    return {
        BT::InputPort<std::string>("scanned_objects"),
        BT::InputPort<double>("table_height"),
        BT::OutputPort<geometry_msgs::msg::Pose>("place_pose")
    };
}

BT::NodeStatus FindPlacingPose::tick() {
    std::string scanned_objects_str;
    double table_height;

    if (!getInput("scanned_objects", scanned_objects_str)) {
        RCLCPP_ERROR(rclcpp::get_logger("FindPlacingPose"), "Missing scanned_objects input.");
        return BT::NodeStatus::FAILURE;
    }
    if (!getInput("table_height", table_height)) {
        RCLCPP_ERROR(rclcpp::get_logger("FindPlacingPose"), "Missing table_height input.");
        return BT::NodeStatus::FAILURE;
    }

    // Table boundaries
    const double x_min = 0.1;
    const double x_max = x_min + 0.2;
    const double y_min = -0.3;
    const double y_max = 0.3;
    const double gripper_clearance = 0.0999;

    // Object dimensions: object_id → (width, height)
    const std::map<int, std::pair<double, double>> object_dimensions = {
        {1,  {0.11, 0.11}}, {2,  {0.11, 0.11}}, {3,  {0.11, 0.11}}, {4,  {0.11, 0.11}},
        {5,  {0.12, 0.12}}, {6,  {0.05, 0.05}}, {7,  {0.06, 0.06}}, {20, {0.017, 0.017}},
        {21, {0.07, 0.07}}, {22, {0.06, 0.04}}, {23, {0.05, 0.04}}, {24, {0.03, 0.03}},
        {25, {0.02, 0.02}}, {26, {0.02, 0.02}}, {27, {0.02, 0.02}}, {28, {0.015, 0.015}}
    };

    std::vector<BoundingBox> bounding_boxes;

    try {
        auto scanned_json = nlohmann::json::parse(scanned_objects_str);
        for (const auto& obj : scanned_json) {
            int id = obj["id"];
            double x = obj["position"]["x"];
            double y = obj["position"]["y"];

            auto dims = object_dimensions.count(id) ? object_dimensions.at(id) : std::pair<double, double>{0.02, 0.02};
            double w = dims.first;
            double h = dims.second;
            double x0 = x - w / 2.0;
            double y0 = y - h / 2.0;

            bounding_boxes.push_back({x0, y0, w, h});
        }

        // Search for free placement
        bool found = false;
        double place_x = 0.0;
        double place_y = 0.0;

        for (int xi = static_cast<int>(x_min * 100); xi < static_cast<int>(x_max * 100); ++xi) {
            for (int yi = static_cast<int>(y_min * 100); yi < static_cast<int>(y_max * 100); ++yi) {
                double x = xi / 100.0;
                double y = yi / 100.0;

                // Stay within table bounds with clearance
                if (x - gripper_clearance < x_min || x + gripper_clearance > x_max ||
                    y - gripper_clearance < y_min || y + gripper_clearance > y_max) {
                    continue;
                }

                // Check overlap
                bool overlaps = false;
                for (const auto& box : bounding_boxes) {
                    if (x >= box.x0 - gripper_clearance && x <= box.x0 + box.w + gripper_clearance &&
                        y >= box.y0 - gripper_clearance && y <= box.y0 + box.h + gripper_clearance) {
                        overlaps = true;
                        break;
                    }
                }

                if (!overlaps) {
                    place_x = x;
                    place_y = y;
                    found = true;
                    RCLCPP_INFO(rclcpp::get_logger("FindPlacingPose"), 
                        "Placement found at: x = %.3f m, y = %.3f m (center of gripper)", place_x, place_y);
                    break;
                }
            }
            if (found) break;
        }

        if (!found) {
            RCLCPP_WARN(rclcpp::get_logger("FindPlacingPose"), "No valid placement found.");
            return BT::NodeStatus::FAILURE;
        }

        // Output pose
        geometry_msgs::msg::Pose pose;
        pose.position.x = place_x;
        pose.position.y = place_y;
        pose.position.z = table_height;  // Place above table
        pose.orientation.x = 1.0;  // identity quaternion
        pose.orientation.y = 0.0;  // identity quaternion
        pose.orientation.z = 0.0;  // identity quaternion
        pose.orientation.w = 0.0;  // identity quaternion

        setOutput("place_pose", pose);
        return BT::NodeStatus::SUCCESS;

    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("FindPlacingPose"), "JSON parse error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}
