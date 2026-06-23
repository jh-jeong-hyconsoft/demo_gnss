from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('demo_gnss')
    default_config_file = os.path.join(pkg_share, 'config', 'demo_gnss.yaml')

    config_file = LaunchConfiguration('config_file')
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config_file,
            description='Path to demo_gnss parameter yaml file.',
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Optional ROS namespace.',
        ),
        Node(
            package='demo_gnss',
            executable='demo_gnss_from_odom',
            name='demo_gnss_from_odom',
            namespace=namespace,
            output='screen',
            parameters=[config_file],
        ),
    ])
