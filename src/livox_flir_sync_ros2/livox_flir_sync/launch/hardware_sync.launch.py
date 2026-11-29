"""MID360(S) driver and FLIR capture using the protocol-v2 ESP32 clock."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    driver_share = Path(get_package_share_directory('livox_ros_driver2'))
    arguments = [
        DeclareLaunchArgument('camera_serial', default_value='25465415'),
        DeclareLaunchArgument('serial_port', default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'),
        DeclareLaunchArgument('lidar_config', default_value=str(driver_share / 'config' / 'MID360_config.json')),
        DeclareLaunchArgument('camera_info_file', default_value=''),
        DeclareLaunchArgument('exposure_us', default_value='10000.0'),
        DeclareLaunchArgument('gain_db', default_value='12.0'),
        DeclareLaunchArgument('camera_timestamp_reference', default_value='end'),
        DeclareLaunchArgument('timestamp_midpoint', default_value='false'),
        DeclareLaunchArgument('exposure_start_offset_us', default_value='0.0'),
        DeclareLaunchArgument('log_directory', default_value='~/.ros/livox_flir_sync'),
    ]
    lidar = Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
                 name='livox_mid360', output='screen', parameters=[dict(
                     xfer_format=1, multi_topic=0, data_src=0, publish_freq=10.0,
                     output_data_type=0, frame_id='livox_frame',
                     user_config_path=ParameterValue(LaunchConfiguration('lidar_config'), value_type=str))])
    params = dict(camera_enabled=True, use_sim_time=False)
    for key, argument, value_type in [
        ('port', 'serial_port', str), ('camera_serial', 'camera_serial', str),
        ('camera_info_file', 'camera_info_file', str), ('exposure_us', 'exposure_us', float),
        ('gain_db', 'gain_db', float), ('log_directory', 'log_directory', str),
        ('camera_timestamp_reference', 'camera_timestamp_reference', str),
        ('timestamp_midpoint', 'timestamp_midpoint', bool),
        ('exposure_start_offset_us', 'exposure_start_offset_us', float),
    ]:
        params[key] = ParameterValue(LaunchConfiguration(argument), value_type=value_type)
    sync = Node(package='livox_flir_sync', executable='sync_node',
                name='livox_flir_sync', output='screen', parameters=[params])
    # Register before starting processes so even an immediate startup failure is handled.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason=reason))]))
        for process, reason in [(sync, 'MID360/FLIR sync exited'), (lidar, 'MID360 driver exited')]]
    return LaunchDescription(arguments + handlers + [lidar, sync])
