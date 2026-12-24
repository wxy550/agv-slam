"""AGV 全栈：底盘 + 网页 + 雷达 + 扫描预处理 + SLAM 建图。

所有节点放在同一个 launch 里，避免跨 systemd 服务的 DDS 发现不稳定问题。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('agv_base')
    slam_params = os.path.join(pkg, 'config', 'slam_params.yaml')

    return LaunchDescription([
        # ---------- 底盘 ----------
        Node(
            package='agv_base',
            executable='chassis_node',
            name='chassis_node',
            output='screen',
            parameters=[{
                'i2c_bus': 5, 'i2c_addr': 0x34,
                'wheel_radius': 0.034, 'track_width': 0.130,
                'ticks_per_rev': 600.0,
                'wheel_signs': [1, -1, -1, 1],
                'left_ch': [0, 1], 'right_ch': [2, 3],
                'speed_per_ms': 18.3, 'max_speed_units': 23.0, 'min_unit': 0.8,
                'max_linear': 0.25, 'max_angular': 1.6,
                'left_gain': 1.0, 'right_gain': 0.97,
                'min_voltage_mv': 6800,
                'publish_rate': 25.0,
                'turn_boost': 0.0,
                'rotate_kp': 8.0, 'rotate_max_rate': 1.6,
            }],
        ),
        # ---------- 网页控制 ----------
        Node(
            package='agv_base',
            executable='web_control',
            name='web_control',
            output='screen',
            parameters=[{'port': 8080, 'max_linear': 0.25,
                         'turn_rate': 0.8, 'spin_rate': 1.4}],
        ),
        # ---------- 雷达安装偏角：base_link→laser 静态 TF ----------
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['0', '0', '0', '-2.407', '0', '0', 'base_link', 'laser'],
            output='screen',
        ),
        # ---------- 雷达（直接输出 base_link 坐标系，省掉静态 TF） ----------
        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'laser',
                          'topic': '/scan_raw'}],
        ),
        # ---------- 扫描预处理（去畸变 + 相关扫描匹配） + 建图前配准 ----------
        Node(
            package='agv_base',
            executable='scan_align',
            name='scan_align',
            output='screen',
            parameters=[{
                'search_translation': 0.20, 'search_rotation': 0.16,
                'coarse_translation_step': 0.05, 'coarse_rotation_step': 0.04,
                'fine_translation_step': 0.01, 'fine_rotation_step': 0.01,
                'likelihood_sigma': 0.10, 'minimum_score': 0.32,
                'minimum_valid_fraction': 0.45, 'prior_weight': 0.025,
                'correction_gain': 0.35, 'minimum_points': 25, 'maximum_points': 160,
                'use_match': True,
            }],
        ),
        # ---------- SLAM 建图 ----------
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params],
        ),
    ])
