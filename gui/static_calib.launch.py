"""MID360S and FLIR acquisition for stationary extrinsic calibration."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("camera_only").lower() == "true" and value("lidar_only").lower() == "true":
        raise ValueError("Select camera_only or lidar_only, not both")

    triggered = value("hardware_trigger").lower() == "true" and value("camera_only").lower() != "true"
    trigger_parameters = dict(line_selector="Line3", line_mode="Input", line_inverter=False,
                              trigger_source="Line3", trigger_activation="RisingEdge",
                              trigger_overlap="Off", trigger_delay=40.0, exposure_mode="Timed",
                              acquisition_mode="Continuous", trigger_mode_on="On",
                              chunk_selector_frame_id="FrameID", chunk_enable_frame_id=True) if triggered else {}

    camera = Node(
        package="spinnaker_camera_driver", executable="camera_driver_node",
        name="camera", output="screen", parameters=[{
            "serial_number": ParameterValue(value("camera_serial"), value_type=str),
            "parameter_file": str(Path(__file__).with_name("blackfly_s_triggered.yaml" if triggered else "blackfly_s_static.yaml")),
            "camerainfo_url": Path(value("camera_info")).resolve().as_uri(),
            "frame_id": "camera_optical_frame",
            "adjust_timestamp": False,
            "connect_while_subscribed": False,
            "debug": False, "dump_node_map": False,
            "gain_auto": "Off", "gain": float(value("gain_db")),
            "exposure_auto": "Off", "exposure_time": float(value("exposure_us")),
            "pixel_format": "BayerRG8",
            "trigger_selector": "FrameStart", "trigger_mode": "Off",
            "frame_rate_enable": not triggered, "frame_rate": 10.0,
            "buffer_queue_size": 10,
            "chunk_mode_active": True,
            "chunk_selector_exposure_time": "ExposureTime", "chunk_enable_exposure_time": True,
            "chunk_selector_gain": "Gain", "chunk_enable_gain": True,
            "chunk_selector_timestamp": "Timestamp", "chunk_enable_timestamp": True,
            **trigger_parameters,
        }], remappings=[
            ("~/image_raw", "/camera/image_raw"),
            ("~/camera_info", "/camera/camera_info"),
        ],
    )
    if value("camera_only").lower() == "true":
        return [RegisterEventHandler(OnProcessExit(
            target_action=camera,
            on_exit=[EmitEvent(event=Shutdown(reason="Camera preview driver exited"))],
        )), camera]
    lidar = Node(
        package="livox_ros_driver2", executable="livox_ros_driver2_node",
        prefix=(["strace --kill-on-exit -f -e trace=bind -s 160"]
                if value("trace_bind").lower() == "true" else []),
        name="livox_lidar_publisher", output="screen", parameters=[{
            "xfer_format": 1, "multi_topic": 0, "data_src": 0,
            "publish_freq": 10.0, "output_data_type": 0,
            "frame_id": "livox_frame", "user_config_path": value("lidar_config"),
            "cmdline_input_bd_code": "livox0000000001",
        }],
    )
    bridge = Node(
        package="livox_pointcloud_bridge", executable="custom_to_pointcloud2",
        name="custom_to_pointcloud2", output="screen", parameters=[{
            "input_topic": "/livox/lidar", "output_topic": "/livox/points",
        }],
    )
    nodes = [lidar, bridge] if value("lidar_only").lower() == "true" else [camera, lidar, bridge]
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason="Acquisition driver exited"))],
    )) for node in nodes]
    # A failed SDK initialization is detected before the camera opens, avoiding
    # a shutdown in the middle of the Spinnaker constructor.
    if value("lidar_only").lower() == "true":
        return handlers + [lidar, bridge]
    return handlers + [lidar, bridge, TimerAction(period=3.0, actions=[camera])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera_serial", default_value="25465415"),
        DeclareLaunchArgument("camera_info"),
        DeclareLaunchArgument("lidar_config", default_value=""),
        DeclareLaunchArgument("camera_only", default_value="false"),
        DeclareLaunchArgument("lidar_only", default_value="false"),
        DeclareLaunchArgument("hardware_trigger", default_value="false"),
        DeclareLaunchArgument("exposure_us", default_value="10000.0"),
        DeclareLaunchArgument("gain_db", default_value="12.0"),
        DeclareLaunchArgument("trace_bind", default_value="false"),
        OpaqueFunction(function=setup),
    ])
