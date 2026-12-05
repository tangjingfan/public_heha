"""Exploration planner of the whole team, and the converter from its routes to waypoints.

Start the simulator first, see heha_simulator.

ros2 launch heha_planner planner.launch.py
ros2 launch heha_planner planner.launch.py drive:=false   # only plan and show the routes
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("heha_planner"), "config", "building.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="true", choices=["true", "false"]),
        Node(package="heha_planner", executable="planner_node", name="planner_node",
             output="screen",
             parameters=[config, {
                 "drive": ParameterValue(LaunchConfiguration("drive"), value_type=bool)}]),
        Node(package="heha_planner", executable="waypoint_converter", name="waypoint_converter",
             output="screen", parameters=[config],
             condition=IfCondition(LaunchConfiguration("drive"))),
    ])
