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

XarmCartesianPathService::XarmCartesianPathService(const std::string &name,
                                                   const BT::NodeConfig &conf,
                                                   const BT::RosNodeParams &params)
    : BT::RosServiceNode<xarm_msgs::srv::PlanSingleStraight>(name, conf, params)
{
}

BT::PortsList XarmCartesianPathService::providedPorts()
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

bool XarmCartesianPathService::setRequest(typename Request::SharedPtr &request)
{
    // First try to read a full pose
    geometry_msgs::msg::Pose pose;
    if (!getInput("pose", pose))
    {
        // If no full pose  , build from position + orientation
        geometry_msgs::msg::Point position;
        geometry_msgs::msg::Quaternion orientation;
        if (!getInput("position", position) ||
            !getInput("orientation", orientation))
        {
            RCLCPP_ERROR(this->logger(), "Missing required input (pose or position+orientation).");
            return false;
        }
        pose.position    = position;
        pose.orientation = orientation;
    }

    double gripper_offset = 0.1945;//0.211;

    // Now read and apply the z_offset
    double z_offset = 0.0;
    getInput("z_offset", z_offset);
    pose.position.z = z_offset + gripper_offset + pose.position.z;

    // Finally assign into the service request
    request->target = pose;
    return true;
}

BT::NodeStatus XarmCartesianPathService::onResponseReceived(const typename Response::SharedPtr &response)
{
    if (response->success)
    {
        return BT::NodeStatus::SUCCESS;
    }
    else
    {
        RCLCPP_ERROR(this->logger(), "PlanSingleStraight failed");
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus XarmCartesianPathService::onFailure(ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "PlanSingleStraight service call failed: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}