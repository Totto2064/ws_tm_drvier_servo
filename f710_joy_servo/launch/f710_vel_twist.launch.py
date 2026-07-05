from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory('f710_joy_servo')
    config_file = os.path.join(pkg_dir, 'config', 'f710_vel_twist.yaml')

    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'device_id': 0}],
        ),
        Node(
            package='f710_joy_servo',
            executable='joy_to_vel_twist',
            name='joy_to_vel_twist',
            parameters=[config_file],
            output='screen',
        ),
    ])
