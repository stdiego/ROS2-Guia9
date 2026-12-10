"""Arranque completo del AN5 REAL.

    ros2 launch an5_bringup an5_real.launch.py            # con RViz
    ros2 launch an5_bringup an5_real.launch.py rviz:=false

Levanta:
  1. fr_ros2/ros2_cmd_server  driver Fairino (TCP a 192.168.58.2). Si no logra
     conectar se cierra; respawn lo reintenta cada 5 s.
  2. an5_bridge/puente        interfaz segura /an5/... (ver an5_seguridad.yaml)
  3. robot_state_publisher    TF del robot a partir de /joint_states
  4. rviz2                    (opcional)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('an5_description')
    bringup = get_package_share_directory('an5_bringup')
    with open(os.path.join(desc, 'urdf', 'fr5v6.urdf'), 'r') as f:
        robot_description = f.read()

    seguridad = LaunchConfiguration('seguridad')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'seguridad', default_value=os.path.join(bringup, 'config', 'an5_seguridad.yaml'),
            description='YAML con los límites del puente'),

        Node(package='fr_ros2', executable='ros2_cmd_server', name='FR_ROS_API_node',
             output='screen', respawn=True, respawn_delay=5.0,
             # -1: cada MoveJ/MoveL va a su punto sin esperar al siguiente (sin
             # suavizado). Con suavizado (>0) el controlador retiene el último
             # movimiento hasta conocer el próximo y el robot "se queda corto".
             parameters=[{'MoveJ_blendT': -1.0, 'MoveL_blendR': -1.0}]),

        Node(package='an5_bridge', executable='puente', name='an5_puente',
             output='screen', parameters=[seguridad]),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(desc, 'rviz', 'an5.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
