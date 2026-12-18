"""
LIO-SAM 3D LiDAR-inertial SLAM on the race vehicle (optional, build LIO-SAM from sim.repos).

    ros2 launch yarisma_sim sim.launch.py odom_tf:=false
    ros2 launch yarisma_sim lio_sam.launch.py

Only the four LIO-SAM nodes are started: LIO-SAM's own run.launch.py would also
start a robot_state_publisher with LIO-SAM's demo URDF, which conflicts with
this vehicle's description.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = [os.path.join(get_package_share_directory('yarisma_sim'), 'config',
                           'lio_sam.yaml'), {'use_sim_time': True}]
    nodes = ['imuPreintegration', 'imageProjection', 'featureExtraction', 'mapOptimization']
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': True}]),
        *[Node(package='lio_sam', executable=f'lio_sam_{n}', name=f'lio_sam_{n}',
               parameters=params, output='screen') for n in nodes],
    ])
