from setuptools import setup

package_name = 'agv_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/agv.launch.py', 'launch/slam.launch.py', 'launch/foxglove.launch.py', 'launch/hector.launch.py', 'launch/nav2_agv.launch.py']),
        ('share/' + package_name + '/config', ['config/slam_params.yaml', 'config/hector_params.yaml', 'config/nav2_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wxy',
    maintainer_email='wxy@local',
    description='四驱底盘 ROS2 驱动',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'chassis_node = agv_base.chassis_node:main',
            'emm_check = agv_base.emm_check:main',
            'web_control = agv_base.web_control:main',
            'n10_lidar = agv_base.n10_lidar:main',
            'mpu6050_node = agv_base.mpu6050_node:main',
            'map_filter = agv_base.map_filter:main',
            'scan_preprocess = agv_base.scan_preprocess:main',
            'scan_align = agv_base.scan_align:main',
            'nav_goal = agv_base.nav_goal:main',
            'pose_feed = agv_base.pose_feed:main',
        ],
    },
)
