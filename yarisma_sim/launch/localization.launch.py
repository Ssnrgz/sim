"""
EKF odometry (wheel + IMU, optionally rf2o laser odometry) instead of the plugin's TF.

    ros2 launch yarisma_sim sim.launch.py odom_tf:=false
    ros2 launch yarisma_sim localization.launch.py            # + rf2o:=true if installed

rf2o_laser_odometry is not released for Humble: build it from sim.repos.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('yarisma_sim')
    return LaunchDescription([
        DeclareLaunchArgument('rf2o', default_value='false'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             parameters=[os.path.join(share, 'config', 'ekf.yaml'), {'use_sim_time': True}]),
        # Kept from the original scenario: rf2o on /scan, no TF, own odom frame.
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', condition=IfCondition(LaunchConfiguration('rf2o')),
             parameters=[{'laser_scan_topic': '/scan', 'odom_topic': '/odom_rf2o',
                          'publish_tf': False, 'base_frame_id': 'base_footprint',
                          'odom_frame_id': 'odom_rf2o', 'init_pose_from_topic': '',
                          'freq': 10.0, 'use_sim_time': True}]),
    ])
