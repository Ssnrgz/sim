"""
Add a traffic light to the running track (optional, build it from sim.repos).

    ros2 launch yarisma_sim traffic_light.launch.py x:=0 y:=0 yaw:=0   # pose of the original scenario

The light cycles green 10 s / yellow 4 s / red 10 s and publishes its state as
std_msgs/String on /traffic_light_state. Its robot_description lives in the
traffic_light namespace so it does not replace the vehicle's /robot_description
(the original scenario launched both on the same topic).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('traffic_light_urdf'), 'urdf',
                              'standalone_model.urdf.xacro')
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.15'),  # top of the track pad
        DeclareLaunchArgument('yaw', default_value='0.0'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='traffic_light',
             parameters=[{'use_sim_time': True,
                          'robot_description': ParameterValue(
                              Command(['xacro ', xacro_file]), value_type=str)}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'traffic_light', '-topic', '/traffic_light/robot_description',
                        '-x', arg('x'), '-y', arg('y'), '-z', arg('z'), '-Y', arg('yaw')]),
    ])
