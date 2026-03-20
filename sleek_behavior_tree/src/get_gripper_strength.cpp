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
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

GetGripperStrength::GetGripperStrength(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList GetGripperStrength::providedPorts()
{
    return {
        BT::InputPort<std::string>("object_id"),
        BT::OutputPort<std_msgs::msg::Int32>("gripper_strength")
    };
}

BT::NodeStatus GetGripperStrength::tick()
{
    std::string object_id_str;
    if (!getInput("object_id", object_id_str))
    {
        RCLCPP_ERROR(rclcpp::get_logger("GetGripperStrength"), "Missing input [object_id]");
        return BT::NodeStatus::FAILURE;
    }

    int object_id;
    try {
        object_id = std::stoi(object_id_str);
    } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("GetGripperStrength"), "Invalid object_id format.");
        return BT::NodeStatus::FAILURE;
    }

    std::string pkg_share;
    try {
        pkg_share = ament_index_cpp::get_package_share_directory("sleek_behavior_tree");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("GetGripperStrength"), "Could not find package share directory: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }

    std::string yaml_file = pkg_share + "/config/object_info.yaml";

    try
    {
        YAML::Node root = YAML::LoadFile(yaml_file);

        int default_strength = root["default_strength"] ? root["default_strength"].as<int>() : 300;
        int strength = default_strength;

        if (root["objects"] && root["objects"].IsSequence())
        {
            for (const auto& entry : root["objects"])
            {
                if (entry["id"] && entry["id"].as<int>() == object_id)
                {
                    if (entry["strength"])
                    {
                        strength = entry["strength"].as<int>();
                        break;
                    }
                    else
                    {
                        RCLCPP_WARN(rclcpp::get_logger("GetGripperStrength"), "No strength specified for object ID %d. Using default.", object_id);
                        break;
                    }
                }
            }
        }

        std_msgs::msg::Int32 msg;
        msg.data = strength;
        setOutput("gripper_strength", msg);

        RCLCPP_INFO(rclcpp::get_logger("GetGripperStrength"), "Object ID %d => Strength %d", object_id, strength);
        return BT::NodeStatus::SUCCESS;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("GetGripperStrength"), "YAML parsing error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}
