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
#include <nlohmann/json.hpp>

/* Request the vision to request an array of detected objects with their id as integer, cartesian  */
VisionGetDetectedObjectsService::VisionGetDetectedObjectsService(const std::string &name,
                                                                 const BT::NodeConfig &conf,
                                                                 const BT::RosNodeParams &params)
    : BT::RosServiceNode<sleek_vision_interfaces::srv::GetDetectedObjects>(name, conf, params)
{
}

BT::PortsList VisionGetDetectedObjectsService::providedPorts()
{
    return providedBasicPorts({OutputPort<std::string>("scanned_objects")});
}

bool VisionGetDetectedObjectsService::setRequest(typename Request::SharedPtr &request)
{
    /*no args for request*/
    (void)request;
    return true;
}

BT::NodeStatus VisionGetDetectedObjectsService::onResponseReceived(const typename Response::SharedPtr &response)
{
    try
    {
        // Build a vector of ObjectInfo-style JSON objects
        nlohmann::json detected_objects = nlohmann::json::array();
        for (const auto &obj : response->objs)
        {
            nlohmann::json jobj;
            jobj["id"] = obj.id;
            // Compose pose as in ObjectInfo
            jobj["pose"] = {
                {"position", {{"x", obj.x}, {"y", obj.y}, {"z", obj.z}}},
                {"orientation", {{"x", obj.rx}, {"y", obj.ry}, {"z", obj.rz}, {"w", obj.rw}}}
            };
            detected_objects.push_back(jobj);
        }
        // Output as a JSON array string, matching SubscribeToVision
        setOutput("scanned_objects", detected_objects.dump());
        RCLCPP_INFO(this->logger(), "Received %zu detected objects.", response->objs.size());
        return BT::NodeStatus::SUCCESS;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->logger(), "Failed to process detected objects: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus VisionGetDetectedObjectsService::onFailure(BT::ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "Vision service communication error: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}
