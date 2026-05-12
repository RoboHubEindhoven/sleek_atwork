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

GetObjectPose::GetObjectPose(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList GetObjectPose::providedPorts() {
    BT::RegisterJsonDefinition<geometry_msgs::msg::Pose>();
    return {
        BT::InputPort<std::string>("scanned_objects"),
        BT::InputPort<std::string>("object_id"),
        BT::InputPort<double>("table_height"),
        BT::OutputPort<geometry_msgs::msg::Pose>("object_pose")
    };
}

BT::NodeStatus GetObjectPose::tick() {
    std::string scanned_objects_str, object_id_str;
    double table_height;

    if (!getInput("scanned_objects", scanned_objects_str) ||
        !getInput("object_id", object_id_str) ||
        !getInput("table_height", table_height)) {
        RCLCPP_ERROR(rclcpp::get_logger("GetObjectPose"), "Missing required inputs.");
        return BT::NodeStatus::FAILURE;
    }

    int8_t object_id;

    try {
        object_id = std::stoi(object_id_str);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("GetObjectPose"), "Invalid input: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }

    try {
        std::vector<ObjectInfo> objs = nlohmann::json::parse(scanned_objects_str);
        for (const auto &obj : objs) {
            if (obj.id == object_id) {
                geometry_msgs::msg::Pose pose = obj.pose;
                pose.position.z = table_height+0.00065; //std::max(pose.position.z, table_height);
                setOutput("object_pose", pose);
                return BT::NodeStatus::SUCCESS;
            }
        }
        RCLCPP_WARN(rclcpp::get_logger("GetObjectPose"), "Object not found.");
        return BT::NodeStatus::FAILURE;
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("GetObjectPose"), "Parsing error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}