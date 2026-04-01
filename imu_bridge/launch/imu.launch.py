from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='imu_bridge',
            executable='imu_node',
            name='Imu',
            output='log',
        )
    ])
