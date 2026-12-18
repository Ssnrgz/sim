"""
Gazebo race track + vehicle + LiDAR-to-scan conversion.

    ros2 launch yarisma_sim sim.launch.py                    # GUI, start pose on the track
    ros2 launch yarisma_sim sim.launch.py gui:=false rviz:=true
    ros2 launch yarisma_sim sim.launch.py odom_tf:=false     # EKF provides odom TF
                                                             # (localization.launch.py)

Topics: /cmd_vel (in), /odom, /velodyne_points, /scan, /imu/data, /gps/fix,
/zed2/left/{image_raw,depth/image_raw,points}, /zed2/right/image_raw.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'yarisma_sim'

# Start of the track: the pose used in the original scenario (niagara car).
START = {'x': '28.10', 'y': '-18.88', 'z': '0.35', 'yaw': '1.6008'}


def generate_launch_description():
    share = get_package_share_directory(PKG)
    gazebo_ros = get_package_share_directory('gazebo_ros')
    arg = LaunchConfiguration

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'arac.urdf.xacro'),
                 ' publish_odom_tf:=', arg('odom_tf')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds',
                                                                  'yaris_tunel.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='Drive plugin publishes odom->base_footprint'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in START.items()],

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch',
                                                       'gzserver.launch.py')),
            launch_arguments={'world': arg('world')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch',
                                                       'gzclient.launch.py')),
            condition=IfCondition(arg('gui'))),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'yarisma_araci', '-topic', 'robot_description',
                        '-x', arg('x'), '-y', arg('y'), '-z', arg('z'), '-Y', arg('yaw')]),

        # /cmd_vel (yaw rate) -> /ackermann_cmd (steering angle) + command timeout.
        Node(package=PKG, executable='twist_to_ackermann', parameters=[{'use_sim_time': True}]),

        # VLP-16 cloud -> 2D /scan for slam_toolbox, AMCL and the costmaps.
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='pointcloud_to_laserscan',
             remappings=[('cloud_in', '/velodyne_points'), ('scan', '/scan')],
             parameters=[os.path.join(share, 'config', 'pointcloud_to_laserscan.yaml'),
                         {'use_sim_time': True}]),

        Node(package='rviz2', executable='rviz2', condition=IfCondition(arg('rviz')),
             arguments=['-d', os.path.join(share, 'rviz', 'yarisma.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
