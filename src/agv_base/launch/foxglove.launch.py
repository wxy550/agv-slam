"""Foxglove bridge（精简版）：只转发控制/建图需要的话题，避免 slam 调试点云占满 CPU。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'topic_whitelist': [
                    '^/(scan|scan_pre|map|map_metadata|tf|tf_static|odom|cmd_vel)$'
                ],
                'sysinfo': False,
                'send_buffer_limit': 20000000,
                # Hector 的 /map 是 volatile，Foxglove 默认要 transient_local，
                # 会报 QoS 不兼容 → 这里强制按 volatile 订阅
                'qos_overrides./map.subscription.durability': 'volatile',
                'qos_overrides./map.subscription.reliability': 'reliable',
            }],
        ),
    ])
