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

DecideExecutionOrder::DecideExecutionOrder(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList DecideExecutionOrder::providedPorts()
{
    return {
        BT::InputPort<std::string>("pick_objects"),
        BT::InputPort<std::string>("place_objects"),
        BT::InputPort<std::string>("current_stored_objects"),
        BT::InputPort<std::string>("max_capacity"),
        BT::OutputPort<std::string>("execute_order")
    };
}

BT::NodeStatus DecideExecutionOrder::tick()
{
    int pick_count = countDelimited(getInputStr("pick_objects"));
    int max_capacity = std::stoi(getInputStr("max_capacity"));

    int stored = 0;
    std::string stored_json = getInputStr("current_stored_objects");
    try {
        auto obj = nlohmann::json::parse(stored_json);
        for (const auto& key : {"storage_1", "storage_2", "storage_3"}) {
            if (obj.contains(key) && !obj[key].empty()) {
                stored++;
            }
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("DecideExecutionOrder"), "JSON parse error: %s", e.what());
        return BT::NodeStatus::FAILURE;
    }

    std::string decision = (stored + pick_count > max_capacity) ? "place_first" : "pick_first";
    setOutput("execute_order", decision);
    return BT::NodeStatus::SUCCESS;
}

std::string DecideExecutionOrder::getInputStr(const std::string& port)
{
    std::string val;
    if (!getInput(port, val))
        return "";
    return val;
}

int DecideExecutionOrder::countDelimited(const std::string& s, char delimiter)
{
    if (s.empty()) return 0;
    return static_cast<int>(std::count(s.begin(), s.end(), delimiter) + 1);
}