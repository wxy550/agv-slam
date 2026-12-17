"""AGV 导航模式：静态地图 + AMCL 定位 + Nav2 规划/避障。

与建图模式（agv.launch.py）的区别：
    - 不启动 slam_toolbox / scan_align（不用实时建图）
    - map_server 加载保存好的导航地图（默认 ~/maps/nav_map.yaml）
    - AMCL 做定位（map→odom），Nav2 做全局/局部规划、避障与恢复行为
    - web_control 以 drive_enabled=False 启动：不抢 /cmd_vel，网页按钮只做导航目标
    - nav_goal 把 /goal_pose 转成 navigate_to_pose action

建图 → 导航切换用 ~/switch_mode.sh nav|map。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_share = get_package_share_directory('nav2_bringup')
    pkg = get_package_share_directory('agv_base')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    default_map = os.path.expanduser('~/maps/nav_map.yaml')
    map_yaml = LaunchConfiguration('map', default=default_map)

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),

        # ---------- 底盘（与建图模式相同的参数） ----------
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
        # ---------- 网页控制（导航模式：不发布 /cmd_vel，只做导航目标） ----------
        Node(
            package='agv_base',
            executable='web_control',
            name='web_control',
            output='screen',
            parameters=[{'port': 8080, 'max_linear': 0.25,
                         'turn_rate': 0.8, 'spin_rate': 1.4,
                         'drive_enabled': False}],
        ),
        # ---------- 雷达（原始扫描 → AMCL / 代价地图） ----------
        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'base_link',
                          'topic': '/scan_raw'}],
        ),
        # ---------- 扫描预处理（建图时的去畸变 + ICP 对齐，导航模式保留） ----------
        Node(
            package='agv_base',
            executable='scan_align',
            name='scan_align',
            output='screen',
            parameters=[{'max_points': 80, 'iters': 4, 'max_corr': 0.30, 'max_rot': 0.30,
                          'use_icp': True}],
        ),
        # ---------- 导航目标桥（/goal_pose → navigate_to_pose） ----------
        Node(
            package='agv_base',
            executable='nav_goal',
            name='nav_goal',
            output='screen',
        ),
        # ---------- Foxglove（导航模式自带；/map 不强制 volatile，这样能收到 map_server 的 latched map） ----------
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'topic_whitelist': [
                    '^/(map|map_metadata|scan|scan_raw|tf|tf_static|odom|cmd_vel|plan|amcl_pose|particle_cloud|initialpose|goal_pose|nav_status|local_costmap/costmap|local_costmap/costmap_raw|local_costmap/published_footprint|global_costmap/costmap|global_costmap/costmap_raw|global_costmap/published_footprint)$'
                ],
                'sysinfo': False,
                'send_buffer_limit': 20000000,
            }],
        ),
        # ---------- Nav2（map_server + AMCL + 规划 + 控制 + 恢复行为） ----------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': map_yaml,
                'params_file': params,
                'use_sim_time': 'false',
                'autostart': 'true',
                'use_composition': 'False',
            }.items(),
        ),
    ])
