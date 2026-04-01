import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistWithCovarianceStamped, Quaternion
from nav_msgs.msg import Odometry

import math

def quaternion_from_yaw(yaw):
    return Quaternion(
        x=0.0,
        y=0.0,
        z=math.sin(yaw / 2.0),
        w=math.cos(yaw / 2.0)
    )

class TwistToOdom(Node):

    def __init__(self):
        super().__init__('twist_to_odom')

        # Subscriber
        self.sub = self.create_subscription(
            TwistWithCovarianceStamped,
            '/wheel/odom',
            self.callback,
            10
        )

        # Publisher
        self.pub = self.create_publisher(Odometry, '/odom', 10)

        # State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.odom_sample_time = 20.0e-3

    def callback(self, msg):
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        # Intégration
        self.x += v * math.cos(self.theta) * self.odom_sample_time
        self.y += v * math.sin(self.theta) * self.odom_sample_time
        self.theta += w * self.odom_sample_time

        # Normalisation angle
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # Création message Odometry
        odom = Odometry()
        
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = quaternion_from_yaw(self.theta)

        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w

        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = TwistToOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

