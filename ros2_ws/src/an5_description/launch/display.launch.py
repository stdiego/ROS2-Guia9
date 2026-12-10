"""Visualiza el modelo del AN5 en RViz SIN robot real.

Mueve las articulaciones con los deslizadores de joint_state_publisher_gui.
Uso:  ros2 launch an5_description display.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('an5_description')
    with open(os.path.join(share, 'urdf', 'fr5v6.urdf'), 'r') as f:
        robot_description = f.read()

    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Muestra los deslizadores de articulaciones'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'an5.rviz')]),
    ])
