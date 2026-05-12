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

GoToPose::GoToPose(const std::string &name,
                               const BT::NodeConfig &conf,
                               const BT::RosNodeParams &params)
    : BT::RosActionNode<nav2_msgs::action::NavigateToPose>(name, conf, params)
{
}

BT::PortsList GoToPose::providedPorts()
{
    BT::RegisterJsonDefinition<geometry_msgs::msg::Point>();
    BT::RegisterJsonDefinition<geometry_msgs::msg::Quaternion>();
    BT::RegisterJsonDefinition<geometry_msgs::msg::Pose>();
    return providedBasicPorts({
        InputPort<geometry_msgs::msg::Point>("position"),
        InputPort<geometry_msgs::msg::Quaternion>("orientation"),
        InputPort<geometry_msgs::msg::Pose>("pose")
    });
}

bool GoToPose::setGoal(BT::RosActionNode<nav2_msgs::action::NavigateToPose>::Goal &goal)
{
    auto now = std::chrono::system_clock::now();
    builtin_interfaces::msg::Time time_msg;
    auto duration = now.time_since_epoch();
    time_msg.sec = std::chrono::duration_cast<std::chrono::seconds>(duration).count();
    time_msg.nanosec = std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
    goal.pose.header.stamp = time_msg;
    goal.pose.header.frame_id = "map";

    geometry_msgs::msg::Pose pose;
    // Try to get the full pose first
    if (getInput("pose", pose)) {
        goal.pose.pose = pose;
        return true;
    }

    // Fallback: get position and orientation separately
    if (!getInput("orientation", goal.pose.pose.orientation) ||
        !getInput("position", goal.pose.pose.position))
    {
        RCLCPP_ERROR(logger(), "Missing required input: pose or position/orientation.");
        return false;
    }

    return true;
}

BT::NodeStatus GoToPose::onResultReceived(const WrappedResult &wr)
{

    if (wr.result == nullptr)
    {
        RCLCPP_ERROR(logger(), "Received null result.");
        return BT::NodeStatus::FAILURE;
    }
    // No failures i guess
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GoToPose::onFailure(BT::ActionNodeErrorCode error)
{
    RCLCPP_ERROR(logger(), "Action communication error: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}
// CreateRosNodePlugin(GoToPose, "GoToPose");