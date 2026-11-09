"""Launch the dice detector, optionally together with the RealSense camera.

  ros2 launch dice_detector dice_detector.launch.py
  ros2 launch dice_detector dice_detector.launch.py launch_camera:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("dice_detector"),
                                  "config", "dice_detector.yaml")

    launch_camera = LaunchConfiguration("launch_camera")
    params_file = LaunchConfiguration("params_file")

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py")),
        launch_arguments={
            "align_depth.enable": "true",
            "enable_sync": "true",
            "rgb_camera.color_profile": "1280,720,15",
            "depth_module.depth_profile": "1280,720,15",
            "pointcloud.enable": "false",
        }.items(),
        condition=IfCondition(launch_camera),
    )

    detector = Node(
        package="dice_detector",
        executable="dice_detector_node",
        name="dice_detector",
        output="screen",
        parameters=[params_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument("launch_camera", default_value="false",
                              description="Also start realsense2_camera with aligned depth"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        camera,
        detector,
    ])
