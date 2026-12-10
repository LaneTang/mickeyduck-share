import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def components(context):
    share = Path(get_package_share_directory("duck_bringup"))
    mode = LaunchConfiguration("device_mode").perform(context)
    model = LaunchConfiguration("policy_path").perform(context)
    if not model and mode == "fake":
        model = yaml.safe_load((share / "config/policy.yaml").read_text())["fake_model"]
    if not model or not Path(model).is_file():
        raise ValueError("supply policy_path pointing to a verified local mouth-v1 ONNX file")
    return [
        Node(package="duck_bringup", executable="fast_container", output="screen",
             additional_env={"DUCK_DEVICE_MODE": mode,
                             "PYTHONPATH": os.pathsep.join(("/ws", os.environ.get("PYTHONPATH", "")))}, parameters=[{"policy_path": model}],
             on_exit=Shutdown(reason="fast control container exited")),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(share / "launch/console_bridge.launch.xml")),
                                 launch_arguments={"port": LaunchConfiguration("port")}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device_mode", default_value="fake", choices=["fake", "hardware"]),
        DeclareLaunchArgument("policy_path", default_value=""),
        DeclareLaunchArgument("port", default_value="9090"),
        OpaqueFunction(function=components),
    ])
