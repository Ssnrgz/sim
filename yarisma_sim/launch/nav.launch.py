"""
Nav2 on the race track: map_server + AMCL + SmacPlannerHybrid + Regulated Pure Pursuit.

Start the simulation first (sim.launch.py). AMCL starts at the track start
pose, so a goal can be sent right away (RViz "2D Goal Pose" or
`ros2 action send_goal /navigate_to_pose ...`).

    ros2 launch yarisma_sim nav.launch.py
    ros2 launch yarisma_sim nav.launch.py map:=/path/to/map.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('yarisma_sim')
    bringup = get_package_share_directory('nav2_bringup')

    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'default_nav_to_pose_bt_xml': os.path.join(
                share, 'config', 'behavior_trees', 'navigate_ackermann.xml'),
            'default_nav_through_poses_bt_xml': os.path.join(
                share, 'config', 'behavior_trees', 'navigate_through_poses_ackermann.xml')},
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps',
                                                                'yaris_tunel.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            share, 'config', 'nav2_params.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch',
                                                       'bringup_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'),
                              'params_file': params,
                              'use_sim_time': 'true',
                              'slam': 'False',
                              'autostart': 'true',
                              'use_composition': 'False'}.items()),
    ])
