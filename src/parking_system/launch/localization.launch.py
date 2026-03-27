#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav2_pkg_share = get_package_share_directory('nav2_bringup')
    sim_pkg_share = get_package_share_directory('sim_pkg')
    parking_share = get_package_share_directory('parking_system')

    map_file = os.path.join(parking_share, 'maps', 'lab_track.yaml')
    params_file = os.path.join(sim_pkg_share, 'config', 'params', 'nav2_params_parking.yaml')
    ekf_config_file = os.path.join(sim_pkg_share, 'config', 'ekf_nav2.yaml')

    ekf_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_local',
        output='screen',
        parameters=[ekf_config_file, {'use_sim_time': True}],
        remappings=[('odometry/filtered', 'odometry/local')]
    )

    ekf_global = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_global',
        output='screen',
        parameters=[ekf_config_file, {'use_sim_time': True}],
        remappings=[('odometry/filtered', 'odometry/global')]
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': map_file,
        }],
    )

    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    navigation = TimerAction(
        period=1.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_pkg_share, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'autostart': 'true',
                    'params_file': params_file,
                }.items()
            )
        ]
    )

    return LaunchDescription([
        ekf_local,
        ekf_global,
        map_server,
        lifecycle_manager_localization,
        navigation,
    ])
