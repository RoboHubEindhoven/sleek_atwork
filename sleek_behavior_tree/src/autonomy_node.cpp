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

#include <chrono>
#include <random>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_cpp/loggers/bt_observer.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "yaml-cpp/yaml.h"

#include "sleek_bt.h"

using namespace std::chrono_literals;
const std::string sleek_bt_dir = ament_index_cpp::get_package_share_directory("sleek_behavior_tree");

/*dir path of startup tree XML*/
const std::string default_bt_xml_file = sleek_bt_dir + "/bt_xml/bmt1_operations.xml";

/*Dir path of static values / startup values we defiened*/
const std::string default_config_file = sleek_bt_dir + "/config/cfg_parameters.yaml";

/*Dir path of map object locations*/
const std::string default_landmark_file = sleek_bt_dir + "/config/landmark_locations.yaml";

/*Dir path of map table sub locations*/
const std::string default_table_sub_poses = sleek_bt_dir + "/config/table_sub_poses.yaml";

class AutonomyNode : public rclcpp::Node
{
public:
    AutonomyNode() : Node("autonomy_node")
    {
        this->declare_parameter<std::string>("tree_xml_file", default_bt_xml_file);
        tree_xml_file_ = this->get_parameter("tree_xml_file").as_string();

        this->declare_parameter<std::string>("sleek_config_file", default_config_file);
        sleek_config_file_ = this->get_parameter("sleek_config_file").as_string();

        this->declare_parameter<std::string>("landmark_location_file", default_landmark_file);
        landmark_location_file_ = this->get_parameter("landmark_location_file").as_string();

        RCLCPP_INFO(this->get_logger(), "Using config file %s", sleek_config_file_.c_str());
        RCLCPP_INFO(this->get_logger(), "Using tree file %s", tree_xml_file_.c_str());
        RCLCPP_INFO(this->get_logger(), "Grabbed locations from file %s", landmark_location_file_.c_str());
    }

    void execute()
    {
        create_behavior_tree();

        // Create a timer to tick the behavior tree.
        const auto timer_period = 500ms;
        timer_ = this->create_wall_timer(
            timer_period,
            std::bind(&AutonomyNode::update_behavior_tree, this));
        // Helper function to print the tree.
        BT::printTreeRecursively(tree_.rootNode());

        // The purpose of the observer is to save some statistics about the number of times
        // a certain node returns SUCCESS or FAILURE.
        // This is particularly useful to create unit tests and to check if
        // a certain set of transitions happened as expected
        BT::TreeObserver observer(tree_);

        // Print the unique ID and the corresponding human readable path
        // Path is also expected to be unique.
        std::map<uint16_t, std::string> ordered_UID_to_path;
        for (const auto &[name, uid] : observer.pathToUID())
        {
            ordered_UID_to_path[uid] = name;
        }

        for (const auto &[uid, name] : ordered_UID_to_path)
        {
            std::cout << uid << " -> " << name << std::endl;
        }

        rclcpp::spin(shared_from_this());
        rclcpp::shutdown();
    }

    void create_behavior_tree()
    {
        // Build a behavior tree from XML and set it up for logging
        BT::BehaviorTreeFactory factory;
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
        std::cout << "def: " << joint_plan_node_ptr_ << "\n";
        joint_plan_params.default_port_value = "xarm_joint_plan";
        joint_plan_params.server_timeout = std::chrono::milliseconds(30000);
        joint_plan_params.wait_for_server_timeout = std::chrono::milliseconds(10000);
        factory.registerNodeType<XarmJointPlanService>("XarmJointPlanService", joint_plan_params);

        // Ros2 interface to plan the xarm pose
        pose_plan_node_ptr_ = std::make_shared<rclcpp::Node>("XarmPosePlanService");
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
        vision_obj_get_params.server_timeout = std::chrono::milliseconds(10000);
        vision_obj_get_params.wait_for_server_timeout = std::chrono::milliseconds(1000);
        factory.registerNodeType<VisionGetDetectedObjectsService>("VisionGetDetectedObjectsService", vision_obj_get_params);

        tree_ = factory.BehaviorTreeFactory::createTreeFromFile(tree_xml_file_);
        // Set up tree logging to monitor the tree in Groot2.
        // Default ports (1666/1667) are used by the Nav2 behavior tree, so we use another port.
        // NOTE: You must have the PRO version of Groot2 to view live tree updates.
        publisher_ptr_ = std::make_unique<BT::Groot2Publisher>(tree_, 1668);
    }

    void update_behavior_tree()
    {
        // Tick the behavior tree.
        BT::NodeStatus tree_status = tree_.tickOnce();
        if (tree_status == BT::NodeStatus::RUNNING)
        {
            return;
        }
        // Cancel the timer if we hit a terminal state.
        if (tree_status == BT::NodeStatus::SUCCESS)
        {
            RCLCPP_INFO(this->get_logger(), "Finished with status SUCCESS");
            timer_->cancel();
        }
        else if (tree_status == BT::NodeStatus::FAILURE)
        {
            RCLCPP_INFO(this->get_logger(), "Finished with status FAILURE");
            timer_->cancel();
        }
    }

    // Configuration parameters.
    std::string tree_xml_file_;
    std::string sleek_config_file_;
    std::string landmark_location_file_;

    // ROS and BehaviorTree.CPP variables.
    rclcpp::TimerBase::SharedPtr timer_;
    BT::Tree tree_;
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

    BT::Blackboard::Ptr global_bb;
    BT::Blackboard::Ptr mainTree_bb;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AutonomyNode>();
    node->execute();
    return 0;
}
