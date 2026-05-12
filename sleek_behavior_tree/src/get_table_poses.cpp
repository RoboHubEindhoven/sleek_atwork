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

GetTablePoses::GetTablePoses(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}


BT::PortsList GetTablePoses::providedPorts()
{
    return {
        BT::InputPort<std::string>("table_name"),
        BT::InputPort<std::string>("yaml_name"),
        BT::OutputPort<std::string>("table_poses"),
        BT::OutputPort<double>("table_height"),
        BT::OutputPort<int>("sub_pose_count"),
        BT::OutputPort<geometry_msgs::msg::Pose>("main_pose"),
    };
}

BT::NodeStatus GetTablePoses::tick()
{
    std::string table_name;
    if (!getInput("table_name", table_name))
    {
        RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Missing input [table_name]");
        return BT::NodeStatus::FAILURE;
    }

    // YAML filename input (required, similar behavior to LoadConfigs)
    std::string yaml_name;
    std::string yaml_file;
    if (!getInput("yaml_name", yaml_name) || yaml_name.empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Missing input [yaml_name]");
        return BT::NodeStatus::FAILURE;
    }

    // If an absolute path was provided, use it directly; otherwise build path inside package share.
    if (!yaml_name.empty() && yaml_name.front() == '/')
    {
        yaml_file = yaml_name;
    }
    else
    {
        std::string pkg_share;
        try {
            pkg_share = ament_index_cpp::get_package_share_directory("sleek_behavior_tree");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Could not find package share directory: %s", e.what());
            return BT::NodeStatus::FAILURE;
        }

        // Accept either a basename without extension (like LoadConfigs) or a filename that already includes .yaml
        std::string file_name = yaml_name;
        if (file_name.size() < 5 || file_name.substr(file_name.size() - 5) != ".yaml")
        {
            file_name += ".yaml";
        }

        yaml_file = pkg_share + "/config/table_poses/" + file_name;
    }

    RCLCPP_INFO(rclcpp::get_logger("GetTablePoses"), "Using YAML file: %s", yaml_file.c_str());

    try
    {
        YAML::Node root = YAML::LoadFile(yaml_file);

        if ((table_name == "start_pose" || table_name == "end_pose") && root[table_name])
        {
            auto node = root[table_name];
            if (!node["position"] || !node["orientation"])
            {
                RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "'%s' is missing position or orientation.", table_name.c_str());
                return BT::NodeStatus::FAILURE;
            }

            auto pos = node["position"];
            auto ori = node["orientation"];
            if (pos.size() != 3 || ori.size() != 4)
            {
                RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "'%s' has invalid position/orientation size.", table_name.c_str());
                return BT::NodeStatus::FAILURE;
            }

            geometry_msgs::msg::Pose pose_msg;
            pose_msg.position.x = pos[0].as<double>();
            pose_msg.position.y = pos[1].as<double>();
            pose_msg.position.z = pos[2].as<double>();
            pose_msg.orientation.x = ori[0].as<double>();
            pose_msg.orientation.y = ori[1].as<double>();
            pose_msg.orientation.z = ori[2].as<double>();
            pose_msg.orientation.w = ori[3].as<double>();

            setOutput("main_pose", pose_msg);
            setOutput("table_height", 0.0);
            setOutput("sub_pose_count", 0);
            setOutput("table_poses", "[]");

            RCLCPP_INFO(rclcpp::get_logger("GetTablePoses"), "Loaded '%s' pose successfully.", table_name.c_str());
            return BT::NodeStatus::SUCCESS;
        }

        // Proceed with normal table logic
        if (!root[table_name] || !root[table_name].IsMap())
        {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Table '%s' not found or invalid in YAML.", table_name.c_str());
            return BT::NodeStatus::FAILURE;
        }

        const auto& table_node = root[table_name];

        if (!table_node["main_pose"])
        {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Missing required 'main_pose' entry.");
            return BT::NodeStatus::FAILURE;
        }

        const auto& main_entry = table_node["main_pose"];
        if (!main_entry["position"] || !main_entry["orientation"])
        {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "'main_pose' must have both 'position' and 'orientation'.");
            return BT::NodeStatus::FAILURE;
        }

        auto main_pos = main_entry["position"];
        auto main_ori = main_entry["orientation"];
        if (main_pos.size() != 3 || main_ori.size() != 4)
        {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "'main_pose' has invalid position/orientation size.");
            return BT::NodeStatus::FAILURE;
        }

        geometry_msgs::msg::Pose main_pose_msg;
        main_pose_msg.position.x = main_pos[0].as<double>();
        main_pose_msg.position.y = main_pos[1].as<double>();
        main_pose_msg.position.z = main_pos[2].as<double>();
        main_pose_msg.orientation.x = main_ori[0].as<double>();
        main_pose_msg.orientation.y = main_ori[1].as<double>();
        main_pose_msg.orientation.z = main_ori[2].as<double>();
        main_pose_msg.orientation.w = main_ori[3].as<double>();
        setOutput("main_pose", main_pose_msg);

        // table_height
        if (main_entry["table_height"])
        {
            try {
                double min_height = main_entry["table_height"].as<double>();
                setOutput("table_height", min_height);
            }
            catch (const std::exception& e)
            {
                RCLCPP_WARN(rclcpp::get_logger("GetTablePoses"),
                            "Invalid 'table_height' format: %s", e.what());
                setOutput("table_height", 0.0);
                return BT::NodeStatus::FAILURE;
            }
        }
        else
        {
            setOutput("table_height", 0.0);
        }

        std::vector<TableInfo> sub_poses;
        for (const auto& entry : table_node)
        {
            std::string key = entry.first.as<std::string>();
            if (key == "main_pose") continue;

            const auto& pose_node = entry.second;
            if (!pose_node["position"] || !pose_node["orientation"])
            {
                RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Sub-pose '%s' missing 'position' or 'orientation'.", key.c_str());
                return BT::NodeStatus::FAILURE;
            }

            auto pos = pose_node["position"];
            auto ori = pose_node["orientation"];
            if (pos.size() != 3 || ori.size() != 4)
            {
                RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Sub-pose '%s' has invalid position/orientation size.", key.c_str());
                return BT::NodeStatus::FAILURE;
            }

            TableInfo info;
            info.name = key;
            info.pose.position.x = pos[0].as<double>();
            info.pose.position.y = pos[1].as<double>();
            info.pose.position.z = pos[2].as<double>();
            info.pose.orientation.x = ori[0].as<double>();
            info.pose.orientation.y = ori[1].as<double>();
            info.pose.orientation.z = ori[2].as<double>();
            info.pose.orientation.w = ori[3].as<double>();
            sub_poses.push_back(info);
        }

        nlohmann::json j = sub_poses;
        setOutput("table_poses", j.dump());

        try{
            if (sub_poses.empty())
            {
                RCLCPP_WARN(rclcpp::get_logger("GetTablePoses"), "No sub-poses found for table '%s'.", table_name.c_str());
                setOutput("sub_pose_count", 0);
                // do not return FAILURE here; continue and report success with zero sub-poses
            }
            else
            {
                setOutput("sub_pose_count", static_cast<int>(sub_poses.size()));
            }

        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "Error processing sub-poses: %s", e.what());
            return BT::NodeStatus::FAILURE;
        }

        RCLCPP_INFO(rclcpp::get_logger("GetTablePoses"),
                    "Loaded %zu sub-poses and main pose for table '%s'.", sub_poses.size(), table_name.c_str());

        return BT::NodeStatus::SUCCESS;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("GetTablePoses"), "YAML error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}
