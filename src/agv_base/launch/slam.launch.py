"""建图：静态 TF(base_link→laser) + slam_toolbox 在线异步建图。

用法：
    ros2 launch agv_base slam.launch.py
参数：
    laser_z:=0.20   雷达相对底盘的安装高度（m）
    laser_x:=0.0    雷达前后偏移（m）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('agv_base'), 'config', 'slam_params.yaml')

    laser_x = LaunchConfiguration('laser_x', default='0.0')
    laser_y = LaunchConfiguration('laser_y', default='0.0')
    laser_z = LaunchConfiguration('laser_z', default='0.20')

    return LaunchDescription([
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.20'),

        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'base_link'}],
        ),
        Node(
            package='agv_base',
            executable='scan_align',
            name='scan_align',
            output='screen',
            parameters=[{'max_points': 120, 'iters': 5}],
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params],
        ),
    ])
