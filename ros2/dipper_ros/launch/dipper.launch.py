"""Çalışan simülasyona (./scripts/calistir.sh) ROS 2 tarafını bağlar.

    ros2 launch dipper_ros dipper.launch.py [kamera:=false] [fcu_url:=tcp://127.0.0.1:5762]
5760 portu görev programınındır; MAVROS ikinci portu (5762) kullanır.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mavros = get_package_share_directory('mavros')
    kopru = os.path.join(get_package_share_directory('dipper_ros'), 'config', 'kamera_koprusu.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='tcp://127.0.0.1:5762'),
        DeclareLaunchArgument('kamera', default_value='true', description='Gazebo kameralarını ROS 2 ye aktar'),
        Node(package='mavros', executable='mavros_node', namespace='mavros', output='screen',
             parameters=[os.path.join(mavros, 'launch', 'apm_pluginlists.yaml'),
                         os.path.join(mavros, 'launch', 'apm_config.yaml'),
                         {'fcu_url': LaunchConfiguration('fcu_url'), 'gcs_url': '', 'tgt_system': 1, 'tgt_component': 1}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='kamera_koprusu', namespace='dipper',
             parameters=[{'config_file': kopru}], condition=IfCondition(LaunchConfiguration('kamera'))),
        Node(package='dipper_ros', executable='durum', name='durum', namespace='dipper', output='screen'),
    ])
