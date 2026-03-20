// Copyright (C) 2025  RoboHub Eindhoven

// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 2 as published by the Free Software Foundation.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

#include "sleek_bt.h"

XarmJointPlanService::XarmJointPlanService(const std::string &name,
                                           const BT::NodeConfig &conf,
                                           const BT::RosNodeParams &params)
    : BT::RosServiceNode<xarm_msgs::srv::PlanJoint>(name, conf, params)
{
}

BT::PortsList XarmJointPlanService::providedPorts()
{
    // Input port is now string!
    return providedBasicPorts({BT::InputPort<std::string>("target")});
}

bool XarmJointPlanService::setRequest(typename Request::SharedPtr &request)
{
    std::string joints_str;
    if (!getInput("target", joints_str))
    {
        RCLCPP_ERROR(this->logger(), "Missing required input (target).");
        return false;
    }
    // Convert string to vector<double>
    request->target = BT::convertFromString<std::vector<double>>(joints_str);
    return true;
}

BT::NodeStatus XarmJointPlanService::onResponseReceived(const typename Response::SharedPtr &response)
{
    if (response->success)
    {
        RCLCPP_INFO(logger(), "Joint plan succeeded.");
        return BT::NodeStatus::SUCCESS;
    }
    else
    {
        RCLCPP_ERROR(this->logger(), "Joint plan failed.");
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus XarmJointPlanService::onFailure(BT::ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "Joint service communication error: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}
// CreateRosNodePlugin(XarmJointPlanService, "XarmJointPlanService");