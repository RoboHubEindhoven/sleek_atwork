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

LoopObjectQueue::LoopObjectQueue(const std::string& name, const BT::NodeConfig& config)
    : BT::DecoratorNode(name, config) {}

BT::PortsList LoopObjectQueue::providedPorts()
{
    return {
        BT::BidirectionalPort<std::string>("queue"),
        BT::OutputPort<std::string>("value"),
        BT::InputPort<std::string>("if_empty", "SUCCESS", "Return status if queue is empty"),
        BT::InputPort<std::string>("delimiter", ";", "Delimiter used to split/join the queue string")
    };
}

BT::NodeStatus LoopObjectQueue::tick()
{
    std::string queue_str;
    if (!getInput("queue", queue_str))
    {
        throw BT::RuntimeError("Missing required input [queue]");
    }

    std::string delimiter;
    if (!getInput("delimiter", delimiter))
    {
        delimiter = ";";
    }

    // Split the queue string using the delimiter
    std::vector<std::string> ids;
    size_t start = 0;
    size_t end = queue_str.find(delimiter);
    while (end != std::string::npos)
    {
        std::string item = queue_str.substr(start, end - start);
        if (!item.empty())
            ids.push_back(item);
        start = end + delimiter.length();
        end = queue_str.find(delimiter, start);
    }

    std::string last_item = queue_str.substr(start);
    if (!last_item.empty())
        ids.push_back(last_item);

    if (ids.empty())
    {
        std::string if_empty;
        getInput("if_empty", if_empty);
        if (if_empty == "SUCCESS")
            return BT::NodeStatus::SUCCESS;
        else if (if_empty == "FAILURE")
            return BT::NodeStatus::FAILURE;
        else
            return BT::NodeStatus::SUCCESS;
    }

    std::string current_value_str = ids.front();
    setOutput("value", current_value_str);

    const auto child_status = child_node_->executeTick();

    if (child_status == BT::NodeStatus::SUCCESS || child_status == BT::NodeStatus::FAILURE)
    {
        ids.erase(ids.begin());

        // Rebuild the queue using the delimiter
        std::string new_queue;
        for (size_t i = 0; i < ids.size(); ++i)
        {
            new_queue += ids[i];
            if (i + 1 < ids.size())
                new_queue += delimiter;
        }

        setOutput("queue", new_queue);
        return BT::NodeStatus::RUNNING;
    }

    return child_status;
}
