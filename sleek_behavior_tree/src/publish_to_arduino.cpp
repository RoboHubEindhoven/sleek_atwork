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

PublishToArduino::PublishToArduino(const std::string &name, const BT::NodeConfig &config)
    : BT::RosTopicPubNode<std_msgs::msg::Int32>(
          name, config,
          BT::RosNodeParams{
              rclcpp::Node::make_shared("publish_to_arduino_node"),
              "ToArduino/command_gripper_width"})
{
}
BT::PortsList PublishToArduino::providedPorts()
{
    return {BT::InputPort<std::string>("gripper_state","true", "Whether to open or close gripper (true/false)"),
            BT::InputPort<std_msgs::msg::Int32>("gripper_width")};
}


bool PublishToArduino::setMessage(std_msgs::msg::Int32 &msg)
{
    std::string gripper_state;
    std_msgs::msg::Int32 gripper_width;

    if (!getInput("gripper_state", gripper_state) && !getInput("gripper_width", gripper_width))
    {
        RCLCPP_ERROR(node_->get_logger(), "Missing both 'gripper_state' and 'gripper_width' inputs.");
        return false;
    }

    if (getInput("gripper_width", gripper_width) && gripper_width.data != 0)
    {
        msg.data = gripper_width.data;
        RCLCPP_INFO(node_->get_logger(), "Gripper width set to: %d mm", msg.data);
        return true;
    }
    else if (getInput("gripper_state", gripper_state))
    {
        if (gripper_state == "true")
        {
            msg.data = -500;
        }
        else if (gripper_state == "false")
        {
            msg.data = 330;
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(), "Invalid input for gripper_state: %s", gripper_state.c_str());
            msg.data = 0;
        }
    }

    return true;
}

