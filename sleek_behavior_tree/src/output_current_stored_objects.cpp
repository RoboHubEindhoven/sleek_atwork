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

OutputCurrentStoredObjects::OutputCurrentStoredObjects(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList OutputCurrentStoredObjects::providedPorts() {
    return {
        BT::InputPort<std::string>("current_stored_objects"),
        BT::OutputPort<std::string>("storage_1"),
        BT::OutputPort<std::string>("storage_2"),
        BT::OutputPort<std::string>("storage_3")
    };
}

BT::NodeStatus OutputCurrentStoredObjects::tick() {
    std::string json_str;
    if (!getInput("current_stored_objects", json_str)) return BT::NodeStatus::FAILURE;
    try {
        auto j = nlohmann::json::parse(json_str);
        for (const auto& name : {"storage_1", "storage_2", "storage_3"}) {
            std::string val = (j.contains(name) && j[name].is_array() && !j[name].empty())
                              ? std::to_string(j[name][0].get<int>()) : "";
            setOutput(name, val);
        }
        return BT::NodeStatus::SUCCESS;
    } catch (...) {
        return BT::NodeStatus::FAILURE;
    }
}