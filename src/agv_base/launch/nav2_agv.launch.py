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
        # ---------- 雷达安装偏角：base_link→laser 静态 TF ----------
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['0', '0', '0', '-2.407', '0', '0', 'base_link', 'laser'],
            output='screen',
        ),
        # ---------- 雷达（原始扫描 → AMCL / 代价地图） ----------
        Node(
            package='agv_base',
            executable='n10_lidar',
            name='n10_lidar',
            output='screen',
            parameters=[{'port': '/dev/wheeltec_lidar', 'frame_id': 'laser',
                          'topic': '/scan_raw'}],
        ),
        # ---------- 扫描预处理（去畸变 + 相关扫描匹配，导航模式定位） ----------
        Node(
            package='agv_base',
            executable='scan_align',
            name='scan_align',
            output='screen',
            parameters=[{
                'search_translation': 0.15, 'search_rotation': 0.15,
                'coarse_translation_step': 0.05, 'coarse_rotation_step': 0.03,
                'fine_translation_step': 0.01, 'fine_rotation_step': 0.01,
                'likelihood_sigma': 0.15, 'minimum_score': 0.55,
                'minimum_valid_fraction': 0.45, 'prior_weight': 0.025,
                'correction_gain': 0.55, 'minimum_points': 20, 'maximum_points': 150,
                'use_match': True, 'process_hz': 0.0,
                'publish_map_to_odom': True, 'auto_reloc_idle_s': 1.5, 'auto_reloc_interval_s': 5.0, 'lidar_yaw': -2.407,
                'initial_x': 0.854, 'initial_y': -0.679, 'initial_yaw': 1.805,
            }],
        ),
        # ---------- 导航目标桥（/goal_pose → navigate_to_pose） ----------
        Node(
            package='agv_base',
            executable='nav_goal',
            name='nav_goal',
            output='screen',
            parameters=[{'align_retries': 1, 'prealign_threshold_deg': 90.0, 'prealign_margin_deg': 20.0}],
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
