"""
Map the track with slam_toolbox (online async) while driving.

    ros2 launch yarisma_sim sim.launch.py
    ros2 launch yarisma_sim slam.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard     # drive around
    ros2 run nav2_map_server map_saver_cli -f ~/yaris_slam

maps/yaris_tunel.* is generated from the world instead (scripts/world_to_map);
SLAM is for tracks that only exist as recordings or for comparing the two.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('yarisma_sim')
    return LaunchDescription([
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', output='screen',
             parameters=[os.path.join(share, 'config', 'slam_toolbox.yaml'),
                         {'use_sim_time': True}]),
    ])
