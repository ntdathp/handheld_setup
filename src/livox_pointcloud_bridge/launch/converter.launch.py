"""Add a PointCloud2 output alongside the existing MID360S synchronization."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('output_topic', default_value='/livox/points'),
        Node(
            package='livox_pointcloud_bridge', executable='custom_to_pointcloud2',
            output='screen', parameters=[{
                'input_topic': LaunchConfiguration('input_topic'),
                'output_topic': LaunchConfiguration('output_topic'),
            }],
        ),
    ])
