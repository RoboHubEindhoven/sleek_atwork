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

ParseTaskPlannerPayload::ParseTaskPlannerPayload(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList ParseTaskPlannerPayload::providedPorts() {
    return {
        BT::InputPort<std::string>("payload"),
        BT::OutputPort<std::string>("table_name"),
        BT::OutputPort<std::string>("table_type"),
        BT::OutputPort<std::string>("pick_objects"),
        BT::OutputPort<std::string>("place_objects"),
        BT::OutputPort<std::string>("current_stored_objects")
    };
}

BT::NodeStatus ParseTaskPlannerPayload::tick() {
    std::string payload;
    if (!getInput("payload", payload)) {
        RCLCPP_ERROR(rclcpp::get_logger("ParseTaskPlannerPayload"), "Missing input.");
        return BT::NodeStatus::FAILURE;
    }

    try {
        auto j = nlohmann::json::parse(payload);
        
        // Parse table name (required)
        setOutput("table_name", j.at("table").get<std::string>());
        
        // Parse table type (new field)
        if (j.contains("table_type")) {
            setOutput("table_type", j.at("table_type").get<std::string>());
        } else {
            setOutput("table_type", "unknown");  // Default fallback
        }
        
        // Helper lambda to join arrays into semicolon-separated strings
        auto join_ids = [](const auto& arr) {
            std::ostringstream oss;
            for (size_t i = 0; i < arr.size(); ++i) {
                if (i) oss << ";";
                oss << arr[i].template get<int>();
            }
            return oss.str();
        };
        
        // Parse pick_objects (simple array of integers)
        if (j.contains("pick_objects") && j["pick_objects"].is_array()) {
            setOutput("pick_objects", join_ids(j["pick_objects"]));
        } else {
            setOutput("pick_objects", "");  // Empty string if no pick objects
        }
        
        // Parse place_objects (array of objects with id and drop_location)
        // For backward compatibility, extract only the IDs and ignore drop_location
        if (j.contains("place_objects") && j["place_objects"].is_array()) {
            std::ostringstream place_oss;
            auto place_array = j["place_objects"];
            for (size_t i = 0; i < place_array.size(); ++i) {
                if (i) place_oss << ";";
                
                // Handle both old format (direct integers) and new format (objects with id)
                if (place_array[i].is_number_integer()) {
                    // Old format: direct integer
                    place_oss << place_array[i].get<int>();
                } else if (place_array[i].is_object() && place_array[i].contains("id")) {
                    // New format: object with id and drop_location
                    place_oss << place_array[i]["id"].get<int>();
                    // Note: drop_location is ignored for backward compatibility
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("ParseTaskPlannerPayload"), 
                               "Invalid place_objects format at index %zu", i);
                }
            }
            setOutput("place_objects", place_oss.str());
        } else {
            setOutput("place_objects", "");  // Empty string if no place objects
        }
        
        // Parse current_stored_objects (pass through as JSON string)
        if (j.contains("current_stored_objects")) {
            setOutput("current_stored_objects", j["current_stored_objects"].dump());
        } else {
            setOutput("current_stored_objects", "{}");  // Empty object if not present
        }
        
        RCLCPP_INFO(rclcpp::get_logger("ParseTaskPlannerPayload"), 
                   "Successfully parsed payload: table=%s, type=%s, pick_count=%zu, place_count=%zu",
                   j.at("table").get<std::string>().c_str(),
                   j.contains("table_type") ? j["table_type"].get<std::string>().c_str() : "unknown",
                   j.contains("pick_objects") ? j["pick_objects"].size() : 0,
                   j.contains("place_objects") ? j["place_objects"].size() : 0);
        
        return BT::NodeStatus::SUCCESS;
        
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("ParseTaskPlannerPayload"), "Error parsing payload: %s", e.what());
        RCLCPP_ERROR(rclcpp::get_logger("ParseTaskPlannerPayload"), "Payload was: %s", payload.c_str());
        return BT::NodeStatus::FAILURE;
    }
}
