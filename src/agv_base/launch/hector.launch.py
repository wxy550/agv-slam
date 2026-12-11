"""Hector SLAM 建图（ROS2 移植版，对应雷达官方教程流程）。

启动内容：
  1. n10_lidar        发布 /scan
  2. 静态 TF          odom_combined → base_footprint → laser
  3. hector_slam      纯激光扫描匹配建图（不需要里程计）
     - 发布 /map
     - 发布 TF map → odom_combined
     - 发布 /poseupdate（带协方差的位姿）

查看：Foxglove 连 ws://<板子IP>:8765，3D 面板显示 /map（固定参考系 map）
重置：ros2 topic pub --once /syscommand std_msgs/String "{data: reset}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('agv_base'),
                          'config', 'hector_params.yaml')

    return LaunchDescription([
        # 雷达
        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'laser'}],
        ),
        # base_link → laser（雷达安装高度 0.2 m）
        # 这样整棵树是连续的：map → odom(hector) → base_link(底盘) → laser
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['0', '0', '0.2', '0', '0', '0', 'base_link', 'laser'],
        ),
        # Hector 建图
        Node(
            package='hector_mapping',
            executable='hector_mapping_node',
            name='hector_slam',
            output='screen',
            parameters=[params],
        ),
    ])
