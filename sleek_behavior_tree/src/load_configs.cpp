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

#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "sleek_bt.h"

LoadConfigs::LoadConfigs(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList LoadConfigs::providedPorts()
{
    // BT::RegisterJsonDefinition<std::vector<double>>();
    return {BT::InputPort<std::string>("config_file")};
}

BT::NodeStatus LoadConfigs::tick()
{
    std::string config_name;
    if (!getInput("config_file", config_name)) {
        RCLCPP_ERROR(rclcpp::get_logger("LoadConfigs"), "No config file name specified.");
        return BT::NodeStatus::FAILURE;
    }

    std::string pkg_share = ament_index_cpp::get_package_share_directory("sleek_behavior_tree");
    std::string config_file = pkg_share + "/config/" + config_name + ".yaml";

    try {
        YAML::Node root = YAML::LoadFile(config_file);
        auto bb = config().blackboard;

        for (auto it = root.begin(); it != root.end(); ++it) {
            std::string key = it->first.as<std::string>();
            const YAML::Node& entry = it->second;

            if (!entry || !entry.IsMap()) {
                RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Entry for key '%s' is not a map or is invalid.", key.c_str());
                continue;
            }

            if (!entry["type"]) {
                RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Entry for key '%s' missing 'type'.", key.c_str());
                continue;
            }

            std::string type = entry["type"].as<std::string>();

            if (type == "pose" && entry["position"] && entry["orientation"]) {
                auto pos = entry["position"];
                auto ori = entry["orientation"];
                if (pos.IsSequence() && pos.size() == 3 && ori.IsSequence() && ori.size() == 4) {
                    geometry_msgs::msg::Pose pose;
                    pose.position.x = pos[0].as<double>();
                    pose.position.y = pos[1].as<double>();
                    pose.position.z = pos[2].as<double>();
                    pose.orientation.x = ori[0].as<double>();
                    pose.orientation.y = ori[1].as<double>();
                    pose.orientation.z = ori[2].as<double>();
                    pose.orientation.w = ori[3].as<double>();
                    bb->set(key, pose);
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded pose for key: %s", key.c_str());
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Pose for key '%s' has wrong size.", key.c_str());
                }
            }
            else if (type == "joints") {
                try {
                    const YAML::Node& value = entry["value"];
                    if (!value || !value.IsSequence() || value.size() != 6) {
                        RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Joints for key '%s' missing or not a sequence of 6.", key.c_str());
                        continue;
                    }
            
                    std::ostringstream oss;
                    for (size_t i = 0; i < value.size(); ++i) {
                        if (!value[i].IsScalar()) {
                            RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Non-scalar found in joints for key '%s' at index %zu", key.c_str(), i);
                            continue;
                        }
                        if (i > 0) oss << ";";
                        oss << value[i].as<double>();
                    }
                    bb->set(key, oss.str());
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded joints for key: %s as %s", key.c_str(), oss.str().c_str());
                } catch (const YAML::Exception &e) {
                    RCLCPP_ERROR(rclcpp::get_logger("LoadConfigs"), "Error loading joints for key '%s': %s", key.c_str(), e.what());
                    continue;
                }
            }
            else if (type == "float" || type == "double") {
                if (entry["value"] && entry["value"].IsScalar()) {
                    double val = entry["value"].as<double>();
                    bb->set(key, val);
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded %s: %f", key.c_str(), val);
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Value for key '%s' is not a scalar.", key.c_str());
                }
            }
            else if (type == "int") {
                if (entry["value"] && entry["value"].IsScalar()) {
                    int val = entry["value"].as<int>();
                    bb->set(key, val);
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded int %s: %d", key.c_str(), val);
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Value for key '%s' is not a scalar.", key.c_str());
                }
            }
            else if (type == "bool") {
                if (entry["value"] && entry["value"].IsScalar()) {
                    bool val = entry["value"].as<bool>();
                    bb->set(key, val);
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded bool %s: %s", key.c_str(), val ? "true" : "false");
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Value for key '%s' is not a scalar.", key.c_str());
                }
            }
            else if (type == "string") {
                if (entry["value"] && entry["value"].IsScalar()) {
                    std::string val = entry["value"].as<std::string>();
                    bb->set(key, val);
                    RCLCPP_INFO(rclcpp::get_logger("LoadConfigs"), "Loaded string %s: %s", key.c_str(), val.c_str());
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("LoadConfigs"), "Value for key '%s' is not a scalar.", key.c_str());
                }
            }            
        }

        return BT::NodeStatus::SUCCESS;
    } catch (const YAML::Exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("LoadConfigs"), "YAML error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}