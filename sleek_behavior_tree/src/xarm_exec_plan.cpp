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

XarmExecPlanService::XarmExecPlanService(const std::string &name,
                                         const BT::NodeConfig &conf,
                                         const BT::RosNodeParams &params)
    : BT::RosServiceNode<xarm_msgs::srv::PlanExec>(name, conf, params)
{
}

BT::PortsList XarmExecPlanService::providedPorts()
{
    return providedBasicPorts({InputPort<std::string>("wait","true", "Whether to wait for plan execution to complete (true/false)")});
}

bool XarmExecPlanService::setRequest(typename Request::SharedPtr &request)
{
    std::string wait;
    if (!getInput("wait", wait))
    {
        RCLCPP_ERROR(this->logger(), "Missing required input (wait).");
        return false;
    }
    else{
        if(wait=="true"){
            request->wait = true;
            RCLCPP_INFO(this->logger(), "Wait for plan execution to complete.");
        } else if(wait=="false"){
            request->wait = false;
            RCLCPP_INFO(this->logger(), "Do not wait for plan execution to complete.");
        } else {
            RCLCPP_ERROR(this->logger(), "Invalid input for wait: %s", wait.c_str());
            return false;
        }
    }
    return true;
}

BT::NodeStatus XarmExecPlanService::onResponseReceived(const typename Response::SharedPtr &response)
{
    if (response->success)
    {
        RCLCPP_INFO(this->logger(), "Execute plan succeeded.");
        return BT::NodeStatus::SUCCESS;
    }
    else
    {
        RCLCPP_ERROR(this->logger(), "Execute plan failed.");
        return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus XarmExecPlanService::onFailure(BT::ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "Execute plan service communication error: %d", static_cast<int>(error));
    return BT::NodeStatus::FAILURE;
}
CreateRosNodePlugin(XarmExecPlanService, "XarmExecPlanService");