# Copyright 2018 Open Source Robotics Foundation, Inc.
# Copyright 2019 Samsung Research America
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import os
import launch.actions
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("robot_localization"),
        'params',
        'ekf.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='EKF parameter file',
        ),
        DeclareLaunchArgument(
            'start_replace_imu',
            default_value='false',
            description='Start planning/replace_imu.py to republish D455 IMU as /imu_base',
        ),
        DeclareLaunchArgument(
            'imu1_topic',
            default_value='/d455f/d455f/imu',
            description='imu1 topic override for ekf_node',
        ),
        launch_ros.actions.Node(
            package='planning',
            executable='replace_imu.py',
            name='imu_to_base_link',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_replace_imu')),
        ),
        launch_ros.actions.Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'imu1': LaunchConfiguration('imu1_topic')},
                {'qos_overrides./odometry/filtered.publisher.reliability': 'best_effort'},
            ],
           ),
])
