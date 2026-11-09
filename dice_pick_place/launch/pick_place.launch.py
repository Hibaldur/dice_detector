"""Start the dice detector and the pick-and-place loop.

Requires the arm driver + MoveIt to be running already:
  ros2 launch rebotarm_bringup driver.launch.py
  ros2 launch rebotarm_moveit_config hardware.launch.py
and the RealSense camera (or pass launch_camera:=true).

  ros2 launch dice_pick_place pick_place.launch.py
  ros2 launch dice_pick_place pick_place.launch.py speed:=0.5
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pick_place_node(context):
    from dice_pick_place.logic import load_params_file
    # Loaded leniently (integers -> floats) so pasted values like [0, -0.74, ...] work.
    params = [load_params_file(LaunchConfiguration("params_file").perform(context))]
    speed = LaunchConfiguration("speed").perform(context)
    if speed:
        params.append({"speed": float(speed)})
    return [Node(package="dice_pick_place", executable="pick_place_node",
                 name="dice_pick_place", output="screen", parameters=params)]


def generate_launch_description():
    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("dice_detector"), "launch", "dice_detector.launch.py")),
        launch_arguments={"launch_camera": LaunchConfiguration("launch_camera")}.items(),
        condition=IfCondition(LaunchConfiguration("launch_detector")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=os.path.join(
            get_package_share_directory("dice_pick_place"), "config", "pick_place.yaml")),
        DeclareLaunchArgument("speed", default_value="",
                              description="0.05-1.0, overrides SPEED in pick_place_node.py"),
        DeclareLaunchArgument("launch_detector", default_value="true"),
        DeclareLaunchArgument("launch_camera", default_value="false"),
        detector,
        OpaqueFunction(function=_pick_place_node),
    ])
