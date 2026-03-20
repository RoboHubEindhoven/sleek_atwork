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

XarmPosePlanService::XarmPosePlanService(const std::string &name,
                                         const BT::NodeConfig &conf,
                                         const BT::RosNodeParams &params)
    : BT::RosServiceNode<xarm_msgs::srv::PlanPose>(name, conf, params)
{
}

BT::PortsList XarmPosePlanService::providedPorts()
{
    BT::RegisterJsonDefinition<geometry_msgs::msg::Point>();
    BT::RegisterJsonDefinition<geometry_msgs::msg::Quaternion>();
    BT::RegisterJsonDefinition<geometry_msgs::msg::Pose>();
    return providedBasicPorts({
        InputPort<geometry_msgs::msg::Point>("position"),
        InputPort<geometry_msgs::msg::Quaternion>("orientation"),
        InputPort<geometry_msgs::msg::Pose>("pose"),
        InputPort<double>("z_offset", 0.0, "Z offset to apply to the target position")
    });
}

bool XarmPosePlanService::setRequest(typename Request::SharedPtr &request)
{
    geometry_msgs::msg::Pose pose;
    // Try to get the full pose first (optional)
    if (getInput("pose", pose)) {
        double z_offset = 0.0;
        getInput("z_offset", z_offset);
        pose.position.z += z_offset;
        request->target = pose;
        return true;
    }

    geometry_msgs::msg::Point position;
    if (!getInput("position", position))
    {
        RCLCPP_ERROR(this->logger(), "Missing required input (position).");
        return false;
    }

    geometry_msgs::msg::Quaternion orientation;
    if (!getInput("orientation", orientation))
    {
        RCLCPP_ERROR(this->logger(), "Missing required input (orientation).");
        return false;
    }

    double z_offset = 0.0;
    getInput("z_offset", z_offset);
    position.z += z_offset;

    geometry_msgs::msg::Pose target;
    target.position = position;
    target.orientation = orientation;
    request->target = target;
    return true;
}

BT::NodeStatus XarmPosePlanService::onResponseReceived(const typename Response::SharedPtr &response)
{
    if (response->success)
    {
        RCLCPP_INFO(this->logger(), "Pose plan succeeded.");
        return BT::NodeStatus::SUCCESS;
    }
    else
    {
        RCLCPP_ERROR(this->logger(), "Pose plan failed.");
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus XarmPosePlanService::onFailure(BT::ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "Pose service communication error: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}
// CreateRosNodePlugin(XarmPosePlanService, "XarmPosePlanService");