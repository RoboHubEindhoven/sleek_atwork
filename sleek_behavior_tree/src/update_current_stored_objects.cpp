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

UpdateCurrentStoredObjects::UpdateCurrentStoredObjects(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList UpdateCurrentStoredObjects::providedPorts() {
    return {
        BT::BidirectionalPort<std::string>("current_stored_objects"),
        BT::InputPort<std::string>("storage_1"),
        BT::InputPort<std::string>("storage_2"),
        BT::InputPort<std::string>("storage_3")
    };
}

BT::NodeStatus UpdateCurrentStoredObjects::tick() {
    std::string json_str;
    if (!getInput("current_stored_objects", json_str)) return BT::NodeStatus::FAILURE;

    try {
        auto j = nlohmann::json::parse(json_str);
        for (const auto &key : {"storage_1", "storage_2", "storage_3"}) {
            std::string val;
            getInput(key, val);
            if (val.empty()) j[key] = nlohmann::json::array();
            else j[key] = nlohmann::json::array({std::stoi(val)});
        }
        setOutput("current_stored_objects", j.dump());
        return BT::NodeStatus::SUCCESS;
    } catch (...) {
        return BT::NodeStatus::FAILURE;
    }
}