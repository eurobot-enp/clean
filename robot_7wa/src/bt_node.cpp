#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include "action/navigate_client.cpp"
#include "action/servo_client.cpp"



int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto node = std::make_shared<rclcpp::Node>("bt_node");
  auto nav_node = std::make_shared<rclcpp::Node>("navigate_client");
  auto servo_node = std::make_shared<rclcpp::Node>("servo_client");

  BT::RosNodeParams params;

  params.nh = nav_node;
  params.server_timeout = std::chrono::milliseconds(100000);
  params.default_port_value = "navigate";
  factory.registerNodeType<NavigateAction>("NavigateAction", params);

  params.nh = servo_node;
  params.server_timeout = std::chrono::milliseconds(100000);
  params.default_port_value = "move_servo";
  factory.registerNodeType<MoveServoAction>("MoveServoAction", params);

  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(node);
  executor->add_node(nav_node);
  executor->add_node(servo_node);

  auto tree = factory.createTreeFromText(R"(
    <root BTCPP_format="4">
        <BehaviorTree ID="MainTree">
            <Fallback>
              <Sequence>
                <NavigateAction x="1.00" y="0.00" theta="0.0"/>
                <NavigateAction x="1.00" y="0.30" theta="1.57"/>
                <MoveServoAction servo_id="1" angle="90.0" speed="10.0"/>
                <NavigateAction x="0.00" y="0.00" theta="0.0"/>
                <MoveServoAction servo_id="1" angle="90.0" speed="10.0"/>
              </Sequence>
              <NavigateAction x="0.00" y="0.00" theta="0.0"/>
            </Fallback>
        </BehaviorTree>
    </root>
  )");

  rclcpp::Rate loop(1);

  RCLCPP_INFO(node->get_logger(), "Starting the behavior tree execution loop...");

  while (rclcpp::ok())
  {
    tree.tickOnce();
    executor->spin_some();
    loop.sleep();
  }

  rclcpp::shutdown();
  return 0;
}