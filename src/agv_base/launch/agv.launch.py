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
                'i2c_bus': 1, 'i2c_addr': 0x34,
                'wheel_radius': 0.034, 'track_width': 0.130,
                'ticks_per_rev': 2112.0,
                'wheel_signs': [1, -1, -1, 1],
                'left_ch': [0, 1], 'right_ch': [2, 3],
                'speed_per_ms': 86.0, 'max_speed_units': 23.0, 'min_unit': 4.0,
                'max_linear': 0.25, 'max_angular': 1.6,
                'left_gain': 1.0, 'right_gain': 0.97,
                'min_voltage_mv': 6800,
                'publish_rate': 25.0,
                'turn_boost': 0.0,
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
        # ---------- 雷达（直接输出 base_link 坐标系，省掉静态 TF） ----------
        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'base_link'}],
        ),
        # ---------- 扫描预处理 + 建图前配准 ----------
        Node(
            package='agv_base',
            executable='scan_align',
            name='scan_align',
            output='screen',
            parameters=[{'max_points': 120, 'iters': 5, 'max_corr': 0.30, 'max_rot': 0.30}],
        ),
        # ---------- Foxglove 桥（与节点同进程组，避免跨服务 DDS 发现不全） ----------
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'topic_whitelist': ['^/(scan|scan_pre|map|map_metadata|tf|tf_static|odom|cmd_vel)$'],
                'sysinfo': False,
                'qos_overrides./map.subscription.durability': 'volatile',
                'qos_overrides./map.subscription.reliability': 'reliable',
                'qos_overrides./scan_pre.subscription.durability': 'volatile',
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
