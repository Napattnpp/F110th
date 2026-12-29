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
import yaml
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
import pathlib
import launch.actions
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    pkg_state_estimation = get_package_share_directory('state_estimation')

    ekf_config_la = DeclareLaunchArgument(
        'ekf_config',
        default_value=os.path.join(pkg_state_estimation, 'config', 'ekf.yaml'),
        description='Descriptions for EKF configurations'
    )
    use_sim_time_la = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Use simulation clock'
    )

    lidar_odom_node = launch_ros.actions.Node(
        package='state_estimation',
        executable='lidar_odom_node',
        name='lidar_odom_node',
        output='screen',
        parameters=[{'laser_offset_x': 0.165, 'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    ekf_node = launch_ros.actions.Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[LaunchConfiguration('ekf_config')],
        remappings=[('/odometry/filtered', '/early_fusion/odom')]
    )

    return LaunchDescription([
        ekf_config_la,
        use_sim_time_la,
        lidar_odom_node,
        ekf_node
    ])
