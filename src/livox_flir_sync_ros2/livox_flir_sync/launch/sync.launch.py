from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='ESP32 USB serial port; close Arduino Serial Monitor first'),
        DeclareLaunchArgument('log_directory', default_value='~/.ros/livox_flir_sync',
                              description='CSV logs of PPS/trigger events; no camera or LiDAR driver is started'),
        Node(package='livox_flir_sync', executable='sync_node',
             name='livox_flir_sync', output='screen', parameters=[{
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=str),
                 'log_directory': ParameterValue(LaunchConfiguration('log_directory'), value_type=str),
                 'use_sim_time': False,
             }]),
    ])
