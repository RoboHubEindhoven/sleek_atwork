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

ConsolePrint::ConsolePrint(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}


BT::PortsList ConsolePrint::providedPorts()
{
    return {BT::InputPort<std::string>("message")};
}

BT::NodeStatus ConsolePrint::tick()
{
    std::string message;
    if (!getInput("message", message))
    {
        RCLCPP_ERROR(rclcpp::get_logger("ConsolePrint"), "Missing required input [message].");
        return BT::NodeStatus::FAILURE;
    }
    try
    {
        std::string result;
        size_t pos = 0;
        while (pos < message.size())
        {
            size_t open = message.find('{', pos);
            if (open == std::string::npos)
            {
                result += message.substr(pos);
                break;
            }
            result += message.substr(pos, open - pos);
            size_t close = message.find('}', open);
            if (close == std::string::npos)
            {
                result += message.substr(open);
                break;
            }
            std::string var_name = message.substr(open + 1, close - open - 1);
            // Try to get as string first
            std::string var_value;
            if (config().blackboard->get(var_name, var_value))
            {
                result += var_value;
            }
            else
            {
                // Try to get as Pose and convert to string
                geometry_msgs::msg::Pose pose_val;
                if (config().blackboard->get(var_name, pose_val))
                {
                    std::ostringstream oss;
                    oss << "pos: " << pose_val.position.x << "," << pose_val.position.y << "," << pose_val.position.z
                        << " ori: " << pose_val.orientation.x << "," << pose_val.orientation.y << ","
                        << pose_val.orientation.z << "," << pose_val.orientation.w;
                    result += oss.str();
                }
                else
                {
                    RCLCPP_WARN(rclcpp::get_logger("ConsolePrint"), "Variable '%s' not found in blackboard.", var_name.c_str());
                    result += "{" + var_name + "}";
                }
            }
            pos = close + 1;
        }
        // Replace \n and \t with actual characters
        size_t idx = 0;
        while ((idx = result.find("\\n", idx)) != std::string::npos)
        {
            result.replace(idx, 2, "\n");
        }
        idx = 0;
        while ((idx = result.find("\\t", idx)) != std::string::npos)
        {
            result.replace(idx, 2, "\t");
        }
        std::cout << "Message: " << result << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("ConsolePrint"), "Failed to print message: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }
}