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
// All of these functions were leftovers from when i tried to create simple example nodes (due to the lack of relevant example and tutorials for the BT.ROS2 wrapper) and they are not used in the project
PublishCmdVel::PublishCmdVel(const std::string &name, const BT::NodeConfig &config)
    : BT::RosTopicPubNode<geometry_msgs::msg::Twist>(
          name, config,
          BT::RosNodeParams{
              rclcpp::Node::make_shared("publish_cmd_vel_node"),
              "cmd_vel"})
{
}

bool PublishCmdVel::setMessage(geometry_msgs::msg::Twist &msg)
{
    auto linear_expected = getInput<geometry_msgs::msg::Point>("linear");
    if (!linear_expected.has_value())
    {
        throw BT::RuntimeError("Failed to get 'linear' input: ", linear_expected.error());
    }

    geometry_msgs::msg::Point linear = linear_expected.value();
    msg.linear.x = linear.x;
    msg.linear.y = linear.y;
    msg.linear.z = linear.z;

    auto angular_expected = getInput<geometry_msgs::msg::Point>("angular");
    if (!angular_expected.has_value())
    {
        throw BT::RuntimeError("Failed to get 'angular' input: ", angular_expected.error());
    }

    geometry_msgs::msg::Point angular = angular_expected.value();
    msg.angular.x = angular.x;
    msg.angular.y = angular.y;
    msg.angular.z = angular.z;

    return true; // Indicate success
}

// Define the providedPorts method
BT::PortsList PublishCmdVel::providedPorts()
{
    return {BT::InputPort<geometry_msgs::msg::Point>("linear"),
            BT::InputPort<geometry_msgs::msg::Point>("angular")};
}

// ---------------------------------------------
// ---------------------------------------------

SpinAction::SpinAction(const std::string &name,
                       const BT::NodeConfig &conf,
                       const BT::RosNodeParams &params)
    : BT::RosActionNode<nav2_msgs::action::Spin>(name, conf, params)
{
}

// Define the ports specific to the SmoothPath action
BT::PortsList SpinAction::providedPorts()
{
    return providedBasicPorts({InputPort<double>("target_yaw"),
                               InputPort<builtin_interfaces::msg::Duration>("time_allowance")});
}

// Set the goal for the SmoothPath action
bool SpinAction::setGoal(BT::RosActionNode<nav2_msgs::action::Spin>::Goal &goal)
{
    if (!getInput("target_yaw", goal.target_yaw) ||
        !getInput("time_allowance", goal.time_allowance))
    {
        RCLCPP_ERROR(logger(), "Missing required input.");
        return false;
    }

    return true;
}

// Handle the result from the action server
BT::NodeStatus SpinAction::onResultReceived(const WrappedResult &wr)
{
    RCLCPP_INFO(logger(), "Spin completed. Total elapsed time: %f",
                wr.result->total_elapsed_time.sec + wr.result->total_elapsed_time.nanosec / 1e9);
    return NodeStatus::SUCCESS;
}
// Handle communication errors
BT::NodeStatus SpinAction::onFailure(BT::ActionNodeErrorCode error)
{
    RCLCPP_ERROR(logger(), "Action communication error: %d", static_cast<int>(error));
    return NodeStatus::FAILURE;
}
