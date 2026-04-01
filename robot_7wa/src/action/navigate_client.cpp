#include <behaviortree_ros2/bt_action_node.hpp>
#include "robot_7wa/action/navigate.hpp"

using Navigate = robot_7wa::action::Navigate;

class NavigateAction: public BT::RosActionNode<Navigate>
{
public:
    NavigateAction(const std::string& name,
                     const BT::NodeConfig& conf,
                     const BT::RosNodeParams& params)             
    : BT::RosActionNode<Navigate>(name, conf, params)
    {}
    

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<double>("x"), BT::InputPort<double>("y"), BT::InputPort<double>("theta")};
    }

    bool setGoal(BT::RosActionNode<Navigate>::Goal& goal) override 
    {
        double x = getInput<double>("x").value_or(0.0);
        double y = getInput<double>("y").value_or(0.0);
        double theta = getInput<double>("theta").value_or(0.0);

        RCLCPP_INFO(logger(), "Setting goal: x=%.2f, y=%.2f, theta=%.2f", x, y, theta);

        goal.target_pose.position.x = x;
        goal.target_pose.position.y = y;
        goal.target_pose.orientation.z = sin(theta / 2.0);
        goal.target_pose.orientation.w = cos(theta / 2.0);

        return true;
    }

    BT::NodeStatus onResultReceived(const BT::RosActionNode<Navigate>::WrappedResult &wr) override
    {
        if (wr.code == rclcpp_action::ResultCode::SUCCEEDED)
        {   
            if (wr.result->success)
            {
                RCLCPP_INFO(logger(), "Goal succeeded and target reached!");
                return BT::NodeStatus::SUCCESS;
            }
            else
            {
                RCLCPP_ERROR(logger(), "Goal succeeded but target not reached!");
                return BT::NodeStatus::FAILURE;
            }
        }

        RCLCPP_ERROR(logger(), "Goal failed with code: %d", static_cast<int>(wr.code));
        return BT::NodeStatus::FAILURE;
        
    }

    BT::NodeStatus onFeedback(const std::shared_ptr<const Navigate::Feedback> feedback) override
    {
        RCLCPP_INFO(logger(), "Received feedback: distance_to_goal=%.2f", feedback->distance_to_goal);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error,
                                   const std::optional<BT::RosActionNode<Navigate>::WrappedResult>& wr) override
    {
        RCLCPP_ERROR(logger(), "Action failed with error code: %s", BT::toStr(error)); 
        return BT::NodeStatus::FAILURE;
    }
};