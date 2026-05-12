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

PopObjectQueue::PopObjectQueue(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList PopObjectQueue::providedPorts() {
    return {
        BT::BidirectionalPort<std::string>("queue"),
        BT::InputPort<std::string>("pop_item"),
        BT::InputPort<std::string>("if_empty", "SUCCESS"),
        BT::OutputPort<std::string>("current_item"),
        BT::OutputPort<geometry_msgs::msg::Pose>("item_pose")
    };
}

BT::NodeStatus PopObjectQueue::tick() {
    using json = nlohmann::json;
    std::string queue_str, pop_item, if_empty;
    getInput("queue", queue_str);
    getInput("pop_item", pop_item);
    getInput("if_empty", if_empty);

    try {
        json j = json::parse(queue_str);
        if (!j.is_array() || j.empty()) {
            setOutput("queue", "[]");
            setOutput("current_item", "");
            setOutput("item_pose", geometry_msgs::msg::Pose());
            return if_empty == "FAILURE" ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
        }

        json popped;
        bool found = false;
        if (pop_item.empty() || pop_item == "true") {
            popped = j.front();
            j.erase(j.begin());
            found = true;
        } else {
            for (auto it = j.begin(); it != j.end(); ++it) {
                if ((it->contains("id") && std::to_string((*it)["id"].get<int8_t>()) == pop_item) ||
                    (it->contains("name") && (*it)["name"].get<std::string>() == pop_item)) {
                    popped = *it;
                    j.erase(it);
                    found = true;
                    break;
                }
            }
        }

        setOutput("queue", j.dump());
        if (found) {
            setOutput("current_item", popped.dump());
            geometry_msgs::msg::Pose pose;
            if (popped.contains("pose")) {
                auto &p = popped["pose"];
                pose.position.x = p["position"]["x"];
                pose.position.y = p["position"]["y"];
                pose.position.z = p["position"]["z"];
                pose.orientation.x = p["orientation"]["x"];
                pose.orientation.y = p["orientation"]["y"];
                pose.orientation.z = p["orientation"]["z"];
                pose.orientation.w = p["orientation"]["w"];
            }
            setOutput("item_pose", pose);
            return BT::NodeStatus::SUCCESS;
        }

        setOutput("current_item", "");
        setOutput("item_pose", geometry_msgs::msg::Pose());
        return BT::NodeStatus::FAILURE;

    } catch (...) {
        // Legacy string mode
        std::stringstream ss(queue_str);
        std::vector<std::string> items;
        std::string temp;
        while (std::getline(ss, temp, ';')) {
            if (!temp.empty()) items.push_back(temp);
        }

        if (items.empty()) {
            setOutput("queue", "");
            setOutput("current_item", "");
            setOutput("item_pose", geometry_msgs::msg::Pose());
            return if_empty == "FAILURE" ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
        }

        std::string current_item;
        bool found = false;
        if (pop_item.empty() || pop_item == "true") {
            current_item = items.front();
            items.erase(items.begin());
            found = true;
        } else {
            auto it = std::find(items.begin(), items.end(), pop_item);
            if (it != items.end()) {
                current_item = *it;
                items.erase(it);
                found = true;
            }
        }

        std::string new_queue = [&]() {
            std::ostringstream oss;
            for (size_t i = 0; i < items.size(); ++i) {
                if (i) oss << ";";
                oss << items[i];
            }
            return oss.str();
        }();

        setOutput("queue", new_queue);
        setOutput("current_item", found ? current_item : "");
        setOutput("item_pose", geometry_msgs::msg::Pose());
        return found ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
}