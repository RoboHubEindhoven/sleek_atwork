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

#include <behaviortree_ros2/bt_topic_pub_node.hpp>
#include "behaviortree_ros2/bt_action_node.hpp"
#include <behaviortree_ros2/bt_service_node.hpp>
#include "behaviortree_ros2/bt_topic_sub_node.hpp"
#include "behaviortree_ros2/plugins.hpp"
#include <behaviortree_cpp/json_export.h>

#include <geometry_msgs/msg/twist.hpp>

#include <nav2_msgs/action/smooth_path.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <nav_msgs/msg/path.hpp>

#include "rclcpp/rclcpp.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int16.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <builtin_interfaces/msg/duration.hpp>

#include <xarm_msgs/srv/plan_pose.hpp>
#include <xarm_msgs/srv/plan_joint.hpp>
#include <xarm_msgs/srv/plan_exec.hpp>
#include <xarm_msgs/srv/plan_single_straight.hpp>

#include <vision_msgs/msg/detection3_d_array.hpp>

#include <sensor_msgs/msg/image.hpp>

#include <nlohmann/json.hpp>

#include <sleek_vision_interfaces/srv/get_detected_objects.hpp>
#include <sleek_vision_interfaces/msg/object.hpp>

#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

// Template specialization to converts a string to ros types.
namespace BT
{
    // Read 3D Input
    template <>
    inline geometry_msgs::msg::Point convertFromString(StringView str)
    {
        // If string is empty, return default Point
        if (str.empty())
        {
            return geometry_msgs::msg::Point();
        }
        // We expect real numbers separated by semicolon
        auto parts = splitString(str, ';');
        if (parts.size() != 3)
        {
            throw RuntimeError("invalid input)");
        }
        geometry_msgs::msg::Point output;
        output.x = convertFromString<double>(parts[0]);
        output.y = convertFromString<double>(parts[1]);
        output.z = convertFromString<double>(parts[2]);
        return output;
    }
    // Read Quaternion Input
    template <>
    inline geometry_msgs::msg::Quaternion convertFromString(StringView str)
    {
        // If string is empty, return default Quaternion
        if (str.empty())
        {
            return geometry_msgs::msg::Quaternion();
        }
        // We expect real numbers separated by semicolon
        auto parts = splitString(str, ';');
        if (parts.size() != 4)
        {
            throw RuntimeError("invalid input)");
        }
        geometry_msgs::msg::Quaternion output;
        output.x = convertFromString<double>(parts[0]);
        output.y = convertFromString<double>(parts[1]);
        output.z = convertFromString<double>(parts[2]);
        output.w = convertFromString<double>(parts[3]);
        return output;
    }
    // Read Pose Input (Point + Quaternion)
    template <>
    inline geometry_msgs::msg::Pose convertFromString(StringView str)
    {
        // If string is empty, return default pose
        if (str.empty())
        {
            return geometry_msgs::msg::Pose();
        }
        // We expect two parts separated by a pipe '|': "x;y;z|qx;qy;qz;qw"
        auto parts = splitString(str, '|');
        if (parts.size() != 2)
        {
            throw RuntimeError("invalid input)");
        }
        else
        {
            geometry_msgs::msg::Pose output;
            output.position = convertFromString<geometry_msgs::msg::Point>(parts[0]);
            output.orientation = convertFromString<geometry_msgs::msg::Quaternion>(parts[1]);

            return output;
        }
    }
    // Read Duration input (sec, nanosec)
    template <>
    inline builtin_interfaces::msg::Duration convertFromString(StringView str)
    {
        // We expect real numbers separated by semicolon
        auto parts = splitString(str, ';');
        if (parts.size() != 2)
        {
            throw RuntimeError("invalid input)");
        }
        else
        {
            builtin_interfaces::msg::Duration output;
            output.sec = convertFromString<int>(parts[0]);
            output.nanosec = convertFromString<int>(parts[1]);

            return output;
        }
    }
    // Used by PlanJoint (its expecting a list of points)
    template <>
    inline std::vector<double> convertFromString(StringView str)
    {
        std::string_view s;
        if (str.front() == '[' && str.back() == ']')
        {
            s = str.substr(1, str.length() - 2); // Remove the square brackets
        }
        else
        {
            s = str; // Use the string as is
        }

        // Now we expect a string like "1.1;2.2;3.3"
        auto parts = splitString(s, ';');
        std::vector<double> result;
        for (const auto &part : parts)
        {
            result.push_back(convertFromString<double>(part));
        }
        return result;
    }
    template <>
    inline std::string toStr<std::vector<double>>(const std::vector<double> &vec)
    {
        std::ostringstream oss;
        for (size_t i = 0; i < vec.size(); ++i)
        {
            if (i > 0)
                oss << ";";
            oss << vec[i];
        }
        return oss.str();
    }
    // Used by the gripper
    template <>
    inline std_msgs::msg::Int32 convertFromString(BT::StringView str)
    {
        std_msgs::msg::Int32 output;
        std::string input_str = std::string(str);
    
        if (input_str.empty())
        {
            output.data = 0;
        }
        else
        {
            output.data = std::stoi(input_str);
        }
    
        return output;
    }
    template <>
    inline bool convertFromString(StringView str)
    {
        if (str == "true")
            return true;
        if (str == "false")
            return false;
        throw RuntimeError("Invalid input: expected 'true' or 'false'");
    }
    template <>
    inline double convertFromString(StringView str)
    {
        std::string input_str = std::string(str);
        if (input_str.empty())
        {
            return 0.0;  // Default value for empty input
        }
        try
        {
            return std::stod(input_str);
        }
        catch (const std::exception &e)
        {
            throw BT::RuntimeError("Failed to convert string to double: ", input_str);
        }
    }
    template <>
    inline int convertFromString(StringView str)
    {
        std::string input_str = std::string(str);
        if (input_str.empty())
        {
            return 0;  // Default value for empty input
        }
        try
        {
            return std::stoi(input_str);
        }
        catch (const std::exception &e)
        {
            throw BT::RuntimeError("Failed to convert string to integer: ", input_str);
        }
    }
} // end namespace BT

struct Pose
{
    struct Position
    {
        double x, y, z;
    };
    struct Orientation
    {
        double x, y, z, w;
    };
    Position position;
    Orientation orientation;
};

struct ObjectInfo
{
    int8_t id;
    geometry_msgs::msg::Pose pose;
};

struct TableInfo
{
    std::string name;
    geometry_msgs::msg::Pose pose;

};

namespace geometry_msgs::msg
{
BT_JSON_CONVERTER(Point, msg)
{
    add_field("x", &msg.x);
    add_field("y", &msg.y);
    add_field("z", &msg.z);
}

BT_JSON_CONVERTER(Quaternion, msg)
{
    add_field("x", &msg.x);
    add_field("y", &msg.y);
    add_field("z", &msg.z);
    add_field("w", &msg.w);
}

BT_JSON_CONVERTER(Pose, msg)
{
    add_field("position", &msg.position);
    add_field("orientation", &msg.orientation);
}
} // namespace geometry_msgs::msg

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(geometry_msgs::msg::Point, x, y, z)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(geometry_msgs::msg::Quaternion, x, y, z, w)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(geometry_msgs::msg::Pose, position, orientation)

// For your custom struct
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ObjectInfo, id, pose)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(TableInfo, name, pose)

using namespace BT;
class PublishCmdVel : public BT::RosTopicPubNode<geometry_msgs::msg::Twist>
{
public:
    PublishCmdVel(const std::string &name, const BT::NodeConfig &config);
    // Implementation of the setMessage callback
    bool setMessage(geometry_msgs::msg::Twist &msg) override;
    // Define the providedPorts method
    static BT::PortsList providedPorts();
};

class PublishToArduino : public BT::RosTopicPubNode<std_msgs::msg::Int32>
{
public:
    PublishToArduino(const std::string &name, const BT::NodeConfig &config);
    // Implementation of the setMessage callback
    bool setMessage(std_msgs::msg::Int32 &msg) override;
    // Define the providedPorts method
    static BT::PortsList providedPorts();
};

class SpinAction : public BT::RosActionNode<nav2_msgs::action::Spin>
{
public:
    SpinAction(const std::string &name,
               const BT::NodeConfig &conf,
               const BT::RosNodeParams &params);
    static BT::PortsList providedPorts();
    bool setGoal(BT::RosActionNode<nav2_msgs::action::Spin>::Goal &goal) override;
    BT::NodeStatus onResultReceived(const WrappedResult &wr) override;
    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

class GoToPose : public BT::RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
    GoToPose(const std::string &name,
             const BT::NodeConfig &conf,
             const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setGoal(BT::RosActionNode<nav2_msgs::action::NavigateToPose>::Goal &goal) override;
    BT::NodeStatus onResultReceived(const WrappedResult &wr) override;
    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

class GoToLocation : public BT::RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
    GoToLocation(const std::string &name,
                 const BT::NodeConfig &conf,
                 const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setGoal(BT::RosActionNode<nav2_msgs::action::NavigateToPose>::Goal &goal) override;
    BT::NodeStatus onResultReceived(const WrappedResult &wr) override;
    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
};

class XarmJointPlanService : public BT::RosServiceNode<xarm_msgs::srv::PlanJoint>
{
public:
    XarmJointPlanService(const std::string &name,
                         const BT::NodeConfig &conf,
                         const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setRequest(typename Request::SharedPtr &request) override;
    BT::NodeStatus onResponseReceived(const typename Response::SharedPtr &response) override;
    BT::NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

class XarmPosePlanService : public BT::RosServiceNode<xarm_msgs::srv::PlanPose>
{
public:
    XarmPosePlanService(const std::string &name,
                        const BT::NodeConfig &conf,
                        const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setRequest(typename Request::SharedPtr &request) override;
    BT::NodeStatus onResponseReceived(const typename Response::SharedPtr &response) override;
    BT::NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

class XarmExecPlanService : public BT::RosServiceNode<xarm_msgs::srv::PlanExec>
{
public:
    XarmExecPlanService(const std::string &name,
                        const BT::NodeConfig &conf,
                        const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setRequest(typename Request::SharedPtr &request) override;
    BT::NodeStatus onResponseReceived(const typename Response::SharedPtr &response) override;
    BT::NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

class XarmCartesianPathService : public BT::RosServiceNode<xarm_msgs::srv::PlanSingleStraight>
{
public:
    XarmCartesianPathService(const std::string &name,
                             const BT::NodeConfig &conf,
                             const BT::RosNodeParams &params);

    static BT::PortsList providedPorts();
    bool setRequest(typename Request::SharedPtr &request) override;
    BT::NodeStatus onResponseReceived(const typename Response::SharedPtr &response) override;
    BT::NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

class VisionGetDetectedObjectsService : public BT::RosServiceNode<sleek_vision_interfaces::srv::GetDetectedObjects>
{
public:
    VisionGetDetectedObjectsService(const std::string& name, const BT::NodeConfig& config, const RosNodeParams& params);

    static BT::PortsList providedPorts();
    bool setRequest(sleek_vision_interfaces::srv::GetDetectedObjects::Request::SharedPtr& request) override;
    BT::NodeStatus onResponseReceived(const sleek_vision_interfaces::srv::GetDetectedObjects::Response::SharedPtr& response) override;
    BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

class VisionDummy : public BT::RosTopicSubNode<vision_msgs::msg::Detection3DArray>
{

public:
    VisionDummy(const std::string &name, const BT::NodeConfig &config, const RosNodeParams &params);
    // Implementation of the setMessage callback
    BT::NodeStatus onTick(const std::shared_ptr<vision_msgs::msg::Detection3DArray>& /*last_msg*/) override;
    // Define the providedPorts method
    static BT::PortsList providedPorts();
};

class PublishToVision : public BT::RosTopicPubNode<sensor_msgs::msg::Image>
{

public:
    PublishToVision(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    // Implementation of the setMessage callback
    bool setMessage(sensor_msgs::msg::Image &msg) override;
    // Define the providedPorts method
};

class GetTablePoses : public BT::SyncActionNode
{
public:
    GetTablePoses(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};


class ConsolePrint : public BT::SyncActionNode
{
public:
    ConsolePrint(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class LoadConfigs : public BT::SyncActionNode
{
public:
    LoadConfigs(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class LoopObjectQueue : public BT::DecoratorNode
{
public:
    LoopObjectQueue(const std::string& name, const BT::NodeConfig& config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
};

class GetObjectPose : public BT::SyncActionNode {
public:
    GetObjectPose(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class PopObjectQueue : public BT::SyncActionNode {
public:
    PopObjectQueue(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class ParseTaskPlannerPayload : public BT::SyncActionNode {
public:
    ParseTaskPlannerPayload(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class OutputCurrentStoredObjects : public BT::SyncActionNode {
public:
    OutputCurrentStoredObjects(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class UpdateCurrentStoredObjects : public BT::SyncActionNode {
public:
    UpdateCurrentStoredObjects(const std::string &name, const BT::NodeConfig &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

class DecideExecutionOrder : public BT::SyncActionNode
{
public:
    DecideExecutionOrder(const std::string& name, const BT::NodeConfig& config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    std::string getInputStr(const std::string& port);
    int countDelimited(const std::string& s, char delimiter = ';');
};

class FindPlacingPose : public BT::SyncActionNode {
    public:
    FindPlacingPose(const std::string &name, const BT::NodeConfig &config);
        static BT::PortsList providedPorts();
        BT::NodeStatus tick() override;
};

class GetGripperStrength : public BT::SyncActionNode {
    public:
    GetGripperStrength(const std::string &name, const BT::NodeConfig &config);
        static BT::PortsList providedPorts();
        BT::NodeStatus tick() override;
    };