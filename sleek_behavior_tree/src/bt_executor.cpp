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

#include <behaviortree_ros2/tree_execution_server.hpp>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>

#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float32.hpp>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_cpp/loggers/bt_observer.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "yaml-cpp/yaml.h"

#include "sleek_bt.h"
#include <nlohmann/json.hpp>
// Example that shows how to customize TreeExecutionServer.
//
// Here, we:
// - add an extra logger, BT::StdCoutLogger
// - add a subscriber that will continuously update a variable in the global blackboard
class MyActionServer : public BT::TreeExecutionServer
{
public:
    MyActionServer(const rclcpp::NodeOptions &options) : TreeExecutionServer(options)
    {
        // std::cout << "MyActionServer constructor called" << std::endl;
        global_bb_ = globalBlackboard();

        

        // Subscribe to the battery level topic
        sub_ = node()->create_subscription<std_msgs::msg::Float32>(
            "battery_level", 10, [this](const std_msgs::msg::Float32::SharedPtr msg)
            {
                this->global_bb_->set("battery_level", msg->data);
            });        
        // Note: The callback and tree execution happen in different threads.
        // The blackboard is thread-safe, so this is fine.

        // global_bb_->set("test_value", 0.0); this allows you to write to the global blackboard
        // std::cout << "test_value: " << global_bb_->get<double>("test_value") << std::endl; this allows you to read from the global blackboard
    }
    void onTreeCreated(BT::Tree &tree) override
    {
        auto root_bb = tree.rootBlackboard();
        if (root_bb)
        {
            root_bb->set("payload", goalPayload()); // Use the payload from the goa
            
            root_bb->set("current_stored_objects", ""); // Initialize the current stored objects as an empty array
            std::cout << "Payload set in root blackboard: " << goalPayload() << std::endl;
        }
        else
        {
            std::cerr << "Root blackboard is not initialized!" << std::endl;
        }
        logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
    }

    void registerNodesIntoFactory(BT::BehaviorTreeFactory &factory)
    {
        // Build a behavior tree from XML and set it up for logging
        factory.registerNodeType<PublishCmdVel>("PublishCmdVel");
        factory.registerNodeType<PublishToArduino>("PublishToArduino");
        factory.registerNodeType<ConsolePrint>("ConsolePrint"); 
        factory.registerNodeType<GetTablePoses>("GetTablePoses");
        factory.registerNodeType<LoadConfigs>("LoadConfigs");
        factory.registerNodeType<LoopObjectQueue>("LoopObjectQueue");
        factory.registerNodeType<GetObjectPose>("GetObjectPose");
        factory.registerNodeType<PopObjectQueue>("PopObjectQueue"); 
        factory.registerNodeType<ParseTaskPlannerPayload>("ParseTaskPlannerPayload"); 
        factory.registerNodeType<OutputCurrentStoredObjects>("OutputCurrentStoredObjects");
        factory.registerNodeType<UpdateCurrentStoredObjects>("UpdateCurrentStoredObjects");
        factory.registerNodeType<DecideExecutionOrder>("DecideExecutionOrder");
        factory.registerNodeType<FindPlacingPose>("FindPlacingPose");
        factory.registerNodeType<GetGripperStrength>("GetGripperStrength");
        

        // provide the ROS node and the name of the vision/dope subscriber
        sub_vision_node_ptr_ = std::make_shared<rclcpp::Node>("VisionSubscriber");
        RosNodeParams sub_vision_params;
        sub_vision_params.nh = sub_vision_node_ptr_;
        sub_vision_params.default_port_value = "detections";
        factory.registerNodeType<VisionDummy>("VisionDummy", sub_vision_params);

        spin_node_ptr_ = std::make_shared<rclcpp::Node>("SpinAction");
        // provide the ROS node and the name of the action service
        RosNodeParams spin_params;
        spin_params.nh = spin_node_ptr_;
        spin_params.default_port_value = "spin";
        factory.registerNodeType<SpinAction>("SpinAction", spin_params);


        pose_node_ptr_ = std::make_shared<rclcpp::Node>("GoToPose");

        // Provide the ROS node and the name of the action service
        RosNodeParams goto_pose_params;
        goto_pose_params.nh = pose_node_ptr_;
        goto_pose_params.server_timeout = std::chrono::milliseconds(120000);
        goto_pose_params.wait_for_server_timeout = std::chrono::milliseconds(1000);
        goto_pose_params.default_port_value = "navigate_to_pose";

        factory.registerNodeType<GoToPose>("GoToPose", goto_pose_params);

        // Ros2 interface to plan the joint movement
        joint_plan_node_ptr_ = std::make_shared<rclcpp::Node>("XarmJointPlanService");
        RosNodeParams joint_plan_params;
        joint_plan_params.nh = joint_plan_node_ptr_;
        // std::cout << "def: " << joint_plan_node_ptr_ << "\n";
        joint_plan_params.default_port_value = "xarm_joint_plan";
        joint_plan_params.server_timeout = std::chrono::milliseconds(30000);
        joint_plan_params.wait_for_server_timeout = std::chrono::milliseconds(10000);
        factory.registerNodeType<XarmJointPlanService>("XarmJointPlanService", joint_plan_params);

        // Ros2 interface to plan the xarm pose
        pose_plan_node_ptr_ = std::make_shared<rclcpp::Node>("XarmPlanPoseService");
        RosNodeParams pose_plan_params;
        pose_plan_params.nh = pose_plan_node_ptr_;
        pose_plan_params.default_port_value = "xarm_pose_plan";
        pose_plan_params.server_timeout = std::chrono::milliseconds(30000);
        pose_plan_params.wait_for_server_timeout = std::chrono::milliseconds(10000);
        factory.registerNodeType<XarmPosePlanService>("XarmPosePlanService", pose_plan_params);

        // Ros2 interface to plan the exec the planned joint and pose
        exec_plan_node_ptr_ = std::make_shared<rclcpp::Node>("XarmExecPlanService");
        RosNodeParams exec_plan_params;
        exec_plan_params.nh = exec_plan_node_ptr_;
        exec_plan_params.default_port_value = "xarm_exec_plan";
        exec_plan_params.server_timeout = std::chrono::milliseconds(30000);
        exec_plan_params.wait_for_server_timeout = std::chrono::milliseconds(10000);
        factory.registerNodeType<XarmExecPlanService>("XarmExecPlanService", exec_plan_params);

        cartesian_path_node_ptr_ = std::make_shared<rclcpp::Node>("XarmCartesianPathService");
        RosNodeParams cartesian_path_params;
        cartesian_path_params.nh = cartesian_path_node_ptr_;
        cartesian_path_params.default_port_value = "xarm_straight_plan";
        cartesian_path_params.server_timeout = std::chrono::milliseconds(30000);
        cartesian_path_params.wait_for_server_timeout = std::chrono::milliseconds(10000);
        factory.registerNodeType<XarmCartesianPathService>("XarmCartesianPathService", cartesian_path_params);

        // Ros2 interface to get detected objects from vision
        vision_obj_get_node_ptr_ = std::make_shared<rclcpp::Node>("VisionGetDetectedObjectsService");
        RosNodeParams vision_obj_get_params;
        vision_obj_get_params.nh = vision_obj_get_node_ptr_;
        vision_obj_get_params.default_port_value = "get_detected_objects";
        vision_obj_get_params.server_timeout = std::chrono::milliseconds(12000);
        vision_obj_get_params.wait_for_server_timeout = std::chrono::milliseconds(1000);
        factory.registerNodeType<VisionGetDetectedObjectsService>("VisionGetDetectedObjectsService", vision_obj_get_params);

        // Set up tree logging to monitor the tree in Groot2.
        // Default ports (1666/1667) are used by the Nav2 behavior tree, so we use another port.
        // NOTE: You must have the PRO version of Groot2 to view live tree updates.
        // publisher_ptr_ = std::make_unique<BT::Groot2Publisher>(tree_, 1668);
    }
    std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled) override
    {
        auto root_bb = const_cast<BT::Tree&>(this->tree()).rootBlackboard();

        std::string default_msg = std::string("Tree finished with status: ") + BT::toStr(status);

        try
        {
            std::string stored_objects;
            if (root_bb && root_bb->get("current_stored_objects", stored_objects))
            {
                std::cout << "[BT] Stored objects at end: " << stored_objects << std::endl;
                // Combine both messages, separated by newline
                return default_msg + "\n" + "current_stored_objects: " + stored_objects;
            }
            else
            {
                return default_msg;
            }
        }
        catch (const std::exception &e)
        {
            std::cerr << "[BT] Error accessing 'current_stored_objects': " << e.what() << std::endl;
            return default_msg;
        }
    }

    bool onGoalReceived(const std::string &tree_name, const std::string &payload)
    {
        if (tree_name.empty() || payload.empty())
        {
            std::cout << "Empty string received... Quitting" << "\n";
            return false;
        }

        // try
        // {
        //     auto root_bb = rootBlackboard(); // Access the root blackboard
        //     root_bb->set("payload", payload);
        // }
        // catch (const std::exception &e)
        // {
        //     RCLCPP_ERROR(rclcpp::get_logger("bt_executor"), "Failed to access root blackboard: %s", e.what());
        //     return false;
        // }

        return true;
    }

private:
    BT::Blackboard::Ptr global_bb_;
    std::shared_ptr<BT::StdCoutLogger> logger_cout_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;

    std::unique_ptr<BT::Groot2Publisher> publisher_ptr_;

    // ROS shared ptr's of sub-nodes created for BT actions
    std::shared_ptr<rclcpp::Node> sub_vision_node_ptr_;
    std::shared_ptr<rclcpp::Node> spin_node_ptr_;
    std::shared_ptr<rclcpp::Node> pose_node_ptr_;
    std::shared_ptr<rclcpp::Node> location_node_ptr_;
    std::shared_ptr<rclcpp::Node> joint_plan_node_ptr_;
    std::shared_ptr<rclcpp::Node> pose_plan_node_ptr_;
    std::shared_ptr<rclcpp::Node> exec_plan_node_ptr_;
    std::shared_ptr<rclcpp::Node> cartesian_path_node_ptr_;
    std::shared_ptr<rclcpp::Node> vision_obj_get_node_ptr_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto action_server = std::make_shared<MyActionServer>(options);

    // TODO: This workaround is for a bug in MultiThreadedExecutor where it can deadlock when spinning without a timeout.
    // Deadlock is caused when Publishers or Subscribers are dynamically removed as the node is spinning.
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 0, false,
                                                  std::chrono::milliseconds(250));
    exec.add_node(action_server->node());
    exec.spin();
    exec.remove_node(action_server->node());

    rclcpp::shutdown();
}