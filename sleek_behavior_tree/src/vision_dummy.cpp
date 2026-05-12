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
#include <chrono>
#include <nlohmann/json.hpp>

VisionDummy::VisionDummy(const std::string &name, const BT::NodeConfig &config, const RosNodeParams &params)
    : BT::RosTopicSubNode<vision_msgs::msg::Detection3DArray>(name, config, params) {}

BT::PortsList VisionDummy::providedPorts()
{
    return providedBasicPorts({
        OutputPort<std::string>("scanned_objects"),
    });
}

BT::NodeStatus VisionDummy::onTick(const std::shared_ptr<vision_msgs::msg::Detection3DArray>& /*last_msg*/)
{
    std::vector<ObjectInfo> detected_objects;

    // Create two sample objects with different poses and IDs
    ObjectInfo object1;
    object1.id = 11;
    object1.pose.position.x = 0.49486352163530173;
    object1.pose.position.y = 0.0;
    object1.pose.position.z = 0.2636217559023869;
    object1.pose.orientation.x = 1.0;
    object1.pose.orientation.y = 0.0;
    object1.pose.orientation.z = 0.0;
    object1.pose.orientation.w = 0.0;

    ObjectInfo object2;
    object2.id = 16;
    object2.pose.position.x = 0.49485987384504854;
    object2.pose.position.y = 0.18262856338216618;
    object2.pose.position.z = 0.26362126973502786;
    object2.pose.orientation.x = 1.0;
    object2.pose.orientation.y = 0.0;
    object2.pose.orientation.z = 0.0;
    object2.pose.orientation.w = 0.0;

    ObjectInfo object3;
    object3.id = 12;
    object3.pose.position.x = 0.49485759687930847;
    object3.pose.position.y = -0.16035609136190648;
    object3.pose.position.z = 0.2636222331846582;
    object3.pose.orientation.x = 1.0;
    object3.pose.orientation.y = 0.0;
    object3.pose.orientation.z = 0.0;
    object3.pose.orientation.w = 0.0;

    // Add objects to the detected_objects vector
    detected_objects = {object1, object2, object3};

    // Serialize to JSON string for the blackboard (Groot2-safe)
    nlohmann::json j = detected_objects;
    setOutput("scanned_objects", j.dump());

    return NodeStatus::SUCCESS;
}
// CreateRosNodePlugin(VisionDummy, "VisionDummy");