#include <behaviortree_ros2/bt_action_node.hpp>
#include "robot_7wa/action/move_servo.hpp"

using MoveServo = robot_7wa::action::MoveServo;

class MoveServoAction : public BT::RosActionNode<MoveServo>
{
public:
  MoveServoAction(const std::string &name,
                  const BT::NodeConfig &conf,
                  const BT::RosNodeParams &params) : BT::RosActionNode<MoveServo>(name, conf, params)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<unsigned char>("servo_id"), BT::InputPort<float>("angle"), BT::InputPort<float>("speed")};
  }

  bool setGoal(BT::RosActionNode<MoveServo>::Goal &goal) override
  {
    unsigned char servo_id = getInput<unsigned char>("servo_id").value_or(0);
    float angle = getInput<float>("angle").value_or(0.0);
    float speed = getInput<float>("speed").value_or(0.0);

    RCLCPP_INFO(logger(), "Setting goal: servo_id=%d, angle=%.2f, speed=%.2f", servo_id, angle, speed);

    goal.servo_id = servo_id;
    goal.angle = angle;
    goal.speed = speed;

    return true;
  }

  BT::NodeStatus onResultReceived(const BT::RosActionNode<MoveServo>::WrappedResult &wr) override
  {
    if (wr.code == rclcpp_action::ResultCode::SUCCEEDED)
    {
      if (wr.result->success)
      {
        RCLCPP_INFO(logger(), "Goal succeeded and servo moved!");
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        RCLCPP_ERROR(logger(), "Goal succeeded but servo not moved!");
        return BT::NodeStatus::FAILURE;
      }
    }

    RCLCPP_ERROR(logger(), "Goal failed with code: %d", static_cast<int>(wr.code));
    return BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onFailure(BT::ActionNodeErrorCode error,
                           const std::optional<BT::RosActionNode<MoveServo>::WrappedResult> &wr) override
  {
    RCLCPP_ERROR(logger(), "Action failed with error code: %s", BT::toStr(error));
    return BT::NodeStatus::FAILURE;
  }
};