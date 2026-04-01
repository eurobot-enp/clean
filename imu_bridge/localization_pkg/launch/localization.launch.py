from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    ekf_params = os.path.join(
        get_package_share_directory('localization_pkg'),  # ton package
        'config',
        'ekf_odom.yaml'
    )

    return LaunchDescription([
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_odom',
            parameters=[ekf_params],  # chemin ABSOLU
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'],
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='wheel_encoder_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'wheel_encoder_link'],
            output='screen'
        )

    ])