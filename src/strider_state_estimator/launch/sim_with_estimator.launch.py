# Copyright 2026 strider_ws authors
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

"""Launch simulation, fault injector, and ESKF state estimator together."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Return the launch description for sim + fault injector + ESKF."""
    pkg_fault = get_package_share_directory('strider_fault_injector')
    pkg_est = get_package_share_directory('strider_state_estimator')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    est_config = os.path.join(pkg_est, 'config', 'state_estimator.yaml')

    sim_faults_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_fault, 'launch', 'sim_with_faults.launch.py')
        ),
        launch_arguments={
            'headless': headless,
            'rviz': rviz,
            'rviz_config': rviz_config,
        }.items(),
    )

    estimator_node = Node(
        package='strider_state_estimator',
        executable='state_estimator_node',
        name='strider_state_estimator',
        output='screen',
        parameters=[est_config],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        sim_faults_launch,
        estimator_node,
    ])
